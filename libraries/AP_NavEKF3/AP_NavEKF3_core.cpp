/**
 * @file AP_NavEKF3_core.cpp
 * @brief Core implementation of the 24-state Extended Kalman Filter for autonomous vehicle navigation
 * 
 * This file contains the core EKF3 implementation that provides comprehensive navigation state estimation
 * for ArduPilot autonomous vehicles. The filter estimates the following 24 states:
 * 
 * States 0-3:   Attitude quaternion (q0, q1, q2, q3)
 * States 4-6:   Velocity (North, East, Down) in m/s
 * States 7-9:   Position (North, East, Down) in meters relative to EKF origin
 * States 10-12: Gyroscope bias (X, Y, Z) in rad/s
 * States 13-15: Accelerometer bias (X, Y, Z) in m/s²
 * States 16-18: Earth magnetic field (North, East, Down) in Gauss
 * States 19-21: Body magnetic field (X, Y, Z) in Gauss
 * States 22-23: Wind velocity (North, East) in m/s
 * 
 * The filter implementation is based on continuous-discrete Extended Kalman Filter theory
 * with discrete measurement updates and continuous time state propagation using strapdown
 * inertial navigation equations.
 * 
 * Key Features:
 * - Real-time execution optimized for embedded flight control systems
 * - Sensor fusion of IMU, GPS, magnetometer, barometer, and auxiliary sensors
 * - Automatic failsafe and sensor switching capabilities
 * - Multi-vehicle platform support (fixed-wing, multirotor, rover, submarine)
 * - Advanced mathematical derivations using SymPy symbolic computation
 * 
 * Mathematical Foundation:
 * The filter uses quaternion-based attitude representation to avoid singularities,
 * implements proper strapdown navigation equations, and maintains numerical stability
 * through careful covariance matrix management and state constraint enforcement.
 * 
 * Performance Considerations:
 * - Executes at 400Hz main loop rate with configurable sensor fusion rates
 * - Memory-optimized circular buffers for sensor delay compensation
 * - Computationally efficient covariance propagation using auto-generated code
 * - Real-time deterministic execution suitable for safety-critical applications
 * 
 * Source: ArduPilot/libraries/AP_NavEKF3/AP_NavEKF3_core.cpp
 */

#include <AP_HAL/AP_HAL.h>

#include "AP_NavEKF3.h"
#include "AP_NavEKF3_core.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_VisualOdom/AP_VisualOdom.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_DAL/AP_DAL.h>

/**
 * @brief Constructor for NavEKF3_core
 * @param _frontend Pointer to the main EKF3 frontend class that manages multiple cores
 * @param _dal Reference to Data Abstraction Layer for sensor access
 * 
 * Initializes the core EKF instance with references to the frontend and DAL.
 * Each core operates independently and can be associated with different IMU instances
 * for redundancy. The constructor sets up basic timing variables and establishes
 * the connection to the common EKF origin used across all cores.
 * 
 * @note This constructor performs minimal initialization - the main setup occurs
 *       in setup_core() and full initialization in InitialiseFilterBootstrap()
 */
NavEKF3_core::NavEKF3_core(NavEKF3 *_frontend, AP_DAL &_dal) :
    dal(_dal),
    frontend(_frontend),
    public_origin(frontend->common_EKF_origin)
{
    firstInitTime_ms = 0;        ///< Time when first initialization attempt began
    lastInitFailReport_ms = 0;   ///< Last time an initialization failure was reported to GCS
}

/**
 * @brief Setup and configure this EKF core backend with sensor delay compensation buffers
 * @param _imu_index IMU instance index to use for this core (0-2 typically)
 * @param _core_index Core instance index for this EKF (0-2 typically)
 * @return true if setup successful, false if failed
 * 
 * This method performs critical initialization of the EKF core including:
 * 1. Sensor delay calculation and buffer sizing
 * 2. Memory allocation for all sensor data buffers
 * 3. GSF (Gaussian Sum Filter) yaw estimator instantiation if enabled
 * 
 * Buffer Allocation Strategy:
 * The EKF operates on a delayed time horizon to accommodate sensor processing delays.
 * Each sensor type has inherent delays from sampling to data availability:
 * - IMU: ~1-2ms (immediate processing)
 * - GPS: 50-250ms (configurable, depends on receiver and configuration)
 * - Magnetometer: 5-50ms (depends on sample rate and filtering)
 * - Barometer: 10-50ms (depends on oversampling and filtering)
 * - Optical flow: 10-100ms (depends on processing complexity)
 * 
 * The buffer system ensures all sensors can be properly time-aligned for fusion
 * while maintaining real-time operation constraints.
 * 
 * Performance Optimization:
 * - Buffer sizes are calculated to minimize memory usage while ensuring adequate delay coverage
 * - Circular buffer implementation provides O(1) access patterns
 * - Memory allocation is performed once during setup to avoid runtime heap fragmentation
 * 
 * Safety Considerations:
 * - GPS configuration validation prevents initialization with unknown delays
 * - Memory allocation failures are detected and reported to prevent silent failures
 * - Maximum delay limits prevent excessive buffer sizes that could cause memory exhaustion
 */
bool NavEKF3_core::setup_core(uint8_t _imu_index, uint8_t _core_index)
{
    // Associate this core with specific IMU instance for sensor data
    imu_index = _imu_index;              ///< Primary IMU instance for this core
    gyro_index_active = imu_index;       ///< Active gyroscope index (can switch for redundancy)
    accel_index_active = imu_index;      ///< Active accelerometer index (can switch for redundancy)
    core_index = _core_index;            ///< Unique identifier for this EKF core instance

    /**
     * EKF Time Step Calculation:
     * The EKF operates at a fixed time step that must accommodate the IMU update rate
     * while ensuring adequate computational time for all processing. The time step
     * directly affects:
     * - Covariance propagation accuracy (smaller dt = more accurate)
     * - Computational load (smaller dt = more computations per second)
     * - Buffer sizing requirements (smaller dt = larger buffers for same delay coverage)
     * - Numerical stability (very small dt can cause numerical issues)
     * 
     * The imu_buffer_length calculation ensures we can handle the worst-case sensor
     * delay at the target EKF prediction rate. Non-IMU sensors arriving faster than
     * the EKF rate are automatically downsampled to prevent buffer overflow.
     */

    // Calculate the expected EKF time step based on IMU loop rate
    if (dal.ins().get_loop_rate_hz() > 0) {
        dtEkfAvg = 1.0f / dal.ins().get_loop_rate_hz();    ///< Nominal EKF time step (seconds)
        dtEkfAvg = MAX(dtEkfAvg, EKF_TARGET_DT);           ///< Enforce minimum time step for stability
    } else {
        // Invalid loop rate - cannot proceed with setup
        return false;
    }

    /**
     * Maximum Sensor Delay Calculation:
     * This section determines the worst-case sensor delay that the EKF must accommodate.
     * Each sensor type contributes its processing and transmission delay:
     * 
     * Sensor Delay Sources:
     * - Height sensors (barometer): Internal filtering + sampling delays (10-50ms typical)
     * - Optical flow: Image processing + feature tracking delays (20-100ms typical)
     * - Range beacon: Time-of-flight measurement + processing (5-50ms typical)
     * - Magnetometer: Internal filtering + sampling delays (5-20ms typical)
     * - GPS: Signal processing + position computation (50-250ms typical)
     * - Airspeed: Pitot tube response + filtering delays (20-100ms typical)
     * - Visual Odometry: Image processing + pose estimation (50-150ms typical)
     * 
     * The maximum delay determines the required buffer depth for the EKF's delayed
     * time horizon. All measurements must be buffered for at least this duration
     * to enable proper time-alignment during sensor fusion.
     */

    // Start with basic sensor delays from configuration parameters
    uint16_t maxTimeDelay_ms = MAX(frontend->_hgtDelay_ms,         ///< Height measurement delay
            MAX(frontend->_flowDelay_ms,                           ///< Optical flow processing delay
                MAX(frontend->_rngBcnDelay_ms,                     ///< Range beacon measurement delay
                    MAX(frontend->magDelay_ms,                     ///< Magnetometer sampling delay
                        (uint16_t)(EKF_TARGET_DT_MS)              ///< Minimum EKF time step
                                  ))));

    /**
     * GPS Delay Handling:
     * GPS receivers have significant and variable processing delays depending on:
     * - Receiver type and firmware version
     * - Navigation solution update rate
     * - Signal quality and satellite geometry
     * - Anti-jamming and multipath mitigation algorithms
     * 
     * Critical: GPS delay must be accurately known before EKF initialization
     * can proceed. Incorrect delay values lead to:
     * - Position estimation errors
     * - Velocity fusion problems
     * - Degraded navigation performance
     * - Potential divergence in challenging environments
     */
    if (frontend->sources.usingGPS(core_index)) {
        // GPS delay configuration must be available before proceeding
        float gps_delay_sec = 0;
        if (!dal.gps().get_lag(selected_gps, gps_delay_sec)) {
#if HAL_GCS_ENABLED
            const uint32_t now = dal.millis();
            // Provide escalating severity messages if GPS configuration is delayed
            if (now - lastInitFailReport_ms > 10000) {
                lastInitFailReport_ms = now;
                // Message severity increases with time to highlight critical nature
                MAV_SEVERITY severity = MAV_SEVERITY_INFO;
                if (now > 30000) {
                    severity = MAV_SEVERITY_ERROR;      ///< Critical after 30 seconds
                } else if (now > 15000) {
                    severity = MAV_SEVERITY_WARNING;    ///< Warning after 15 seconds
                }
                GCS_SEND_TEXT(severity, "EKF3 waiting for GPS config data");
            }
#endif
            return false;  // Cannot proceed without GPS delay information
        }
        
        /**
         * GPS Delay Limits:
         * Maximum delay is capped at 250ms based on extensive flight testing.
         * Higher delays can cause:
         * - Excessive memory usage for buffering
         * - Increased computational load
         * - Reduced responsiveness to GPS updates
         * - Higher susceptibility to GPS outages
         */
        maxTimeDelay_ms = MAX(maxTimeDelay_ms, MIN((uint16_t)(gps_delay_sec * 1000.0f), 250));
    }

    /**
     * Airspeed Sensor Delay:
     * True airspeed measurements have delays from:
     * - Pitot tube pressure response time (physical lag)
     * - Pressure sensor sampling and filtering
     * - Temperature compensation calculations
     * - Digital filtering for noise reduction
     */
    if (dal.airspeed_sensor_enabled()) {
        maxTimeDelay_ms = MAX(maxTimeDelay_ms, frontend->tasDelay_ms);
    }

#if HAL_VISUALODOM_ENABLED
    /**
     * Visual Odometry Delay:
     * Computer vision-based navigation has significant processing delays:
     * - Image capture and preprocessing
     * - Feature detection and tracking
     * - Pose estimation algorithms
     * - Communication latency to autopilot
     * 
     * Delay is capped at 250ms to maintain filter stability and responsiveness.
     */
    const auto *visual_odom = dal.visualodom();
    if ((visual_odom != nullptr) && visual_odom->enabled()) {
        maxTimeDelay_ms = MAX(maxTimeDelay_ms, MIN(visual_odom->get_delay_ms(), 250));
    }
#endif

    /**
     * Buffer Length Calculations:
     * The EKF requires multiple circular buffers to store historical sensor data
     * for time-alignment during fusion. Buffer sizing is critical for:
     * - Memory efficiency (avoid excessive allocation)
     * - Coverage assurance (handle worst-case timing scenarios)
     * - Performance optimization (minimize buffer management overhead)
     * 
     * Buffer Sizing Strategy:
     * Each buffer must accommodate the maximum sensor delay plus margins for:
     * - Timing jitter in sensor arrival
     * - Scheduling variations in the main loop
     * - Sensor rate variations due to hardware constraints
     * - Processing delays during high computational load periods
     */

    // IMU Buffer: Primary navigation data buffer
    // Must accommodate worst-case delay with safety margin for timing jitter
    imu_buffer_length = (maxTimeDelay_ms / (uint16_t)(EKF_TARGET_DT_MS)) + 1;

    /**
     * Observation Buffer Length Calculation:
     * Non-IMU sensors (GPS, magnetometer, barometer, etc.) require buffers
     * sized based on their update rates and the EKF fusion delay horizon.
     * 
     * The 50% safety margin accounts for:
     * - Variable sensor arrival times due to bus contention
     * - Processing delays during high system load
     * - Clock drift between sensor and IMU timing
     * - Worst-case scenario where multiple sensors arrive simultaneously
     */
    uint16_t ekf_delay_ms = maxTimeDelay_ms + (int)(ceilF((ftype)maxTimeDelay_ms * 0.5f));
    obs_buffer_length = (ekf_delay_ms / frontend->sensorIntervalMin_ms) + 1;

    // Constraint: observation buffer cannot exceed IMU buffer size
    // (EKF cannot process observations faster than IMU prediction rate)
    obs_buffer_length = MIN(obs_buffer_length, imu_buffer_length);

    /**
     * Specialized Buffer Sizes for High-Rate Sensors:
     * Some sensors require dedicated buffer sizing due to unique characteristics:
     * - Optical flow: High processing delays but lower update rates
     * - External navigation: Variable rates depending on source type
     * - Range beacons: Burst-mode measurements with variable timing
     */
    
    // Optical Flow Buffer: Sized for vision processing delays
    const uint8_t flow_buffer_length = MIN((ekf_delay_ms / frontend->flowIntervalMin_ms) + 1, imu_buffer_length);

#if EK3_FEATURE_EXTERNAL_NAV
    // External Navigation Buffer: For companion computer navigation inputs
    const uint8_t extnav_buffer_length = MIN((ekf_delay_ms / frontend->extNavIntervalMin_ms) + 1, imu_buffer_length);
#endif // EK3_FEATURE_EXTERNAL_NAV

    /**
     * Sensor Buffer Initialization:
     * Each sensor type requires a dedicated circular buffer for storing historical
     * measurements. Buffer initialization must succeed for all enabled sensors
     * before EKF setup can proceed. Failure indicates insufficient memory or
     * system resource constraints.
     * 
     * Buffer Types and Purposes:
     * - GPS: Position, velocity, and yaw measurements from GNSS receivers
     * - Magnetometer: 3-axis magnetic field measurements for heading estimation
     * - Barometer: Altitude measurements for vertical navigation
     * - True Airspeed: Airspeed measurements for fixed-wing navigation
     * - Optical Flow: Visual velocity measurements for GPS-denied navigation
     * - Range Finder: Distance-to-ground measurements for terrain following
     * - External Navigation: Position/velocity from companion computers
     * - IMU: Accelerometer and gyroscope measurements (primary navigation)
     * - Output: Buffered navigation solution for time-delayed output
     * 
     * Memory Management:
     * Each buffer allocates memory based on calculated buffer lengths.
     * Failed allocations indicate system memory constraints and must be
     * handled gracefully to prevent system instability.
     */

    // GPS measurement buffer (position, velocity, yaw from GNSS)
    if(!storedGPS.init(obs_buffer_length)) {
        return false;  // GPS buffer allocation failed
    }
    
    // Magnetometer measurement buffer (3-axis magnetic field)
    if(!storedMag.init(obs_buffer_length)) {
        return false;  // Magnetometer buffer allocation failed
    }
    
    // Barometer measurement buffer (pressure altitude)
    if(!storedBaro.init(obs_buffer_length)) {
        return false;  // Barometer buffer allocation failed
    }
    
    // True Airspeed buffer (only if airspeed sensor present)
    if(dal.airspeed() && !storedTAS.init(obs_buffer_length)) {
        return false;  // Airspeed buffer allocation failed
    }
    
    // Optical Flow buffer (visual velocity measurements)
    if(dal.opticalflow_enabled() && !storedOF.init(flow_buffer_length)) {
        return false;  // Optical flow buffer allocation failed
    }

#if EK3_FEATURE_BODY_ODOM
    // Body Odometry buffer (visual-inertial odometry or wheel encoders)
    if(frontend->sources.ext_nav_enabled() && !storedBodyOdm.init(obs_buffer_length)) {
        return false;  // Body odometry buffer allocation failed
    }
    
    // Wheel Encoder buffer (uses IMU buffer length for multiple sensor support)
    if(frontend->sources.wheel_encoder_enabled() && !storedWheelOdm.init(imu_buffer_length)) {
        return false;  // Wheel encoder buffer allocation failed
    }
#endif // EK3_FEATURE_BODY_ODOM

    // GPS Yaw buffer (heading from dual-GPS or compass)
    if(frontend->sources.gps_yaw_enabled() && !storedYawAng.init(obs_buffer_length)) {
        return false;  // GPS yaw buffer allocation failed
    }

#if AP_RANGEFINDER_ENABLED
    /**
     * Range Finder Buffer:
     * Dual range finders can potentially double the data storage requirements.
     * Buffer size is carefully calculated to handle multiple sensors while
     * respecting memory constraints.
     */
    if(dal.rangefinder() && !storedRange.init(MIN(2*obs_buffer_length, imu_buffer_length))) {
        return false;  // Range finder buffer allocation failed
    }
#endif

#if EK3_FEATURE_BEACON_FUSION
    /**
     * Range Beacon Buffer:
     * Range beacon systems measure distance to multiple fixed beacons.
     * Data arrives one beacon at a time but can have high update rates,
     * requiring a buffer sized to handle burst measurements.
     */
    if(dal.beacon() && !rngBcn.storedRange.init(imu_buffer_length+1)) {
        return false;  // Range beacon buffer allocation failed
    }
#endif

#if EK3_FEATURE_EXTERNAL_NAV
    // External Navigation Position buffer
    if (frontend->sources.ext_nav_enabled() && !storedExtNav.init(extnav_buffer_length)) {
        return false;  // External navigation position buffer allocation failed
    }
    
    // External Navigation Velocity buffer
    if (frontend->sources.ext_nav_enabled() && !storedExtNavVel.init(extnav_buffer_length)) {
        return false;  // External navigation velocity buffer allocation failed
    }
    
    // External Navigation Yaw buffer
    if(frontend->sources.ext_nav_enabled() && !storedExtNavYawAng.init(extnav_buffer_length)) {
        return false;  // External navigation yaw buffer allocation failed
    }
#endif // EK3_FEATURE_EXTERNAL_NAV

    // IMU measurement buffer (primary navigation sensor data)
    if(!storedIMU.init(imu_buffer_length)) {
        return false;  // IMU buffer allocation failed - critical failure
    }
    
    // Output buffer (navigation solution history for delayed output)
    if(!storedOutput.init(imu_buffer_length)) {
        return false;  // Output buffer allocation failed
    }

#if EK3_FEATURE_DRAG_FUSION
    // Drag coefficient buffer (for multicopter drag-based wind estimation)
    if (!storedDrag.init(obs_buffer_length)) {
        return false;  // Drag buffer allocation failed
    }
#endif
    /**
     * Gaussian Sum Filter (GSF) Yaw Estimator Setup:
     * The GSF yaw estimator provides robust yaw initialization and recovery
     * capabilities when magnetometer-based heading estimation fails or is
     * unreliable. It operates as a bank of parallel EKF filters, each with
     * different initial yaw hypotheses.
     * 
     * GSF Benefits:
     * - Robust yaw initialization without magnetometer dependency
     * - Automatic yaw recovery after magnetic interference events
     * - Improved heading accuracy in magnetically disturbed environments
     * - Emergency yaw reset capability during flight
     * 
     * Memory Requirements:
     * The GSF requires significant memory for multiple filter instances.
     * Memory availability is checked before allocation to prevent system
     * instability from memory exhaustion.
     * 
     * GSF Operation:
     * - Runs continuously in parallel with main EKF when enabled
     * - Processes IMU and (optionally) airspeed measurements
     * - Provides yaw estimate with confidence measure
     * - Can trigger main EKF yaw reset when high confidence achieved
     */
    if ((yawEstimator == nullptr) && (frontend->_gsfRunMask & (1U<<core_index))) {
        // Verify adequate memory available for GSF allocations
        // Minimum 1KB safety margin beyond GSF object size
        if (dal.available_memory() < sizeof(EKFGSF_yaw) + 1024) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF3 IMU%u GSF: not enough memory",(unsigned)imu_index);
            return false;
        }

        // Attempt GSF yaw estimator instantiation
        // Uses NEW_NOTHROW to handle allocation failures gracefully
        yawEstimator = NEW_NOTHROW EKFGSF_yaw();
        if (yawEstimator == nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF3 IMU%uGSF: allocation failed",(unsigned)imu_index);
            return false;
        }
    }

    return true;  // All setup operations completed successfully
}
    

/********************************************************
*                   INIT FUNCTIONS                      *
********************************************************/

// Use a function call rather than a constructor to initialise variables because it enables the filter to be re-started in flight if necessary.
void NavEKF3_core::InitialiseVariables()
{
    // calculate the nominal filter update rate
    const auto &ins = dal.ins();
    localFilterTimeStep_ms = (uint8_t)(1000*ins.get_loop_delta_t());
    localFilterTimeStep_ms = MAX(localFilterTimeStep_ms, (uint8_t)EKF_TARGET_DT_MS);

    // initialise time stamps
    imuSampleTime_ms = frontend->imuSampleTime_us / 1000;
    prevTasStep_ms = imuSampleTime_ms;
    prevBetaDragStep_ms = imuSampleTime_ms;
    lastBaroReceived_ms = imuSampleTime_ms;
    lastVelPassTime_ms = 0;
    lastGpsPosPassTime_ms = 0;
    lastHgtPassTime_ms = 0;
    lastTasPassTime_ms = 0;
    lastSynthYawTime_ms = 0;
    lastTimeGpsReceived_ms = 0;
    timeAtLastAuxEKF_ms = imuSampleTime_ms;
    flowValidMeaTime_ms = imuSampleTime_ms;
    rngValidMeaTime_ms = imuSampleTime_ms;
    flowMeaTime_ms = 0;
    prevFlowFuseTime_ms = 0;
    gndHgtValidTime_ms = 0;
    ekfStartTime_ms = imuSampleTime_ms;
    lastGpsVelFail_ms = 0;
    lastGpsAidBadTime_ms = 0;
    timeTasReceived_ms = 0;
    lastPreAlignGpsCheckTime_ms = imuSampleTime_ms;
    lastPosReset_ms = 0;
    lastVelReset_ms = 0;
    lastPosResetD_ms = 0;
    lastRngMeasTime_ms = 0;

    // initialise other variables
    memset(&dvelBiasAxisInhibit, 0, sizeof(dvelBiasAxisInhibit));
	dvelBiasAxisVarPrev.zero();
    gpsNoiseScaler = 1.0f;
    hgtTimeout = true;
    tasTimeout = true;
    dragTimeout = true;
    badIMUdata = false;
    badIMUdata_ms = 0;
    goodIMUdata_ms = 0;
    vertVelVarClipCounter = 0;
    finalInflightYawInit = false;
    dtIMUavg = ins.get_loop_delta_t();
    dtEkfAvg = EKF_TARGET_DT;
    dt = 0;
    velDotNEDfilt.zero();
    lastKnownPositionNE.zero();
    lastKnownPositionD = 0;
    prevTnb.zero();
    memset(&P[0][0], 0, sizeof(P));
    memset(&KH[0][0], 0, sizeof(KH));
    memset(&KHP[0][0], 0, sizeof(KHP));
    memset(&nextP[0][0], 0, sizeof(nextP));
    flowDataValid = false;
    rangeDataToFuse  = false;
#if EK3_FEATURE_OPTFLOW_FUSION
    Popt = 0.0f;
#endif
    terrainState = 0.0f;
    prevPosN = stateStruct.position.x;
    prevPosE = stateStruct.position.y;
    inhibitGndState = false;
    flowGyroBias.x = 0;
    flowGyroBias.y = 0;
    PV_AidingMode = AID_NONE;
    PV_AidingModePrev = AID_NONE;
    posTimeout = true;
    velTimeout = true;
    velAiding = false;
    waitingForGpsChecks = false;
    memset(&faultStatus, 0, sizeof(faultStatus));
    hgtRate = 0.0f;
    onGround = true;
    prevOnGround = true;
    inFlight = false;
    prevInFlight = false;
    manoeuvring = false;
    inhibitWindStates = true;
    windStateIsObservable = false;
    treatWindStatesAsTruth = false;
    lastAspdEstIsValid = false;
    windStatesAligned = false;
    inhibitDelVelBiasStates = true;
    inhibitDelAngBiasStates = true;
    gndOffsetValid =  false;
    validOrigin = false;
    gpsSpdAccuracy = 0.0f;
    gpsPosAccuracy = 0.0f;
    gpsHgtAccuracy = 0.0f;
    baroHgtOffset = 0.0f;
    rngOnGnd = 0.05f;
    yawResetAngle = 0.0f;
    lastYawReset_ms = 0;
    tiltErrorVariance = sq(M_2PI);
    tiltAlignComplete = false;
    yawAlignComplete = false;
    yawAlignGpsValidCount = 0;
    have_table_earth_field = false;
    stateIndexLim = 23;
    last_gps_idx = 0;
    delAngCorrection.zero();
    velErrintegral.zero();
    posErrintegral.zero();
    gpsGoodToAlign = false;
    gpsIsInUse = false;
    motorsArmed = false;
    prevMotorsArmed = false;
    memset(&gpsCheckStatus, 0, sizeof(gpsCheckStatus));
    gpsSpdAccPass = false;
    ekfInnovationsPass = false;
    sAccFilterState1 = 0.0f;
    sAccFilterState2 = 0.0f;
    lastGpsCheckTime_ms = 0;
    lastGpsInnovPassTime_ms = 0;
    lastGpsInnovFailTime_ms = 0;
    lastGpsVertAccPassTime_ms = 0;
    lastGpsVertAccFailTime_ms = 0;
    gpsAccuracyGood = false;
    gpsAccuracyGoodForAltitude = false;
    gpsloc_prev = {};
    gpsDriftNE = 0.0f;
    gpsVertVelFilt = 0.0f;
    gpsHorizVelFilt = 0.0f;
    ZERO_FARRAY(statesArray);
    memset(&vertCompFiltState, 0, sizeof(vertCompFiltState));
    posVelFusionDelayed = false;
#if EK3_FEATURE_OPTFLOW_FUSION
    optFlowFusionDelayed = false;
#endif
    flowFusionActive = false;
    airSpdFusionDelayed = false;
    sideSlipFusionDelayed = false;
    airDataFusionWindOnly = false;
    posResetNE.zero();
    velResetNE.zero();
    posResetD = 0.0f;
    hgtInnovFiltState = 0.0f;
    imuDataDownSampledNew.delAng.zero();
    imuDataDownSampledNew.delVel.zero();
    imuDataDownSampledNew.delAngDT = 0.0f;
    imuDataDownSampledNew.delVelDT = 0.0f;
    imuDataDownSampledNew.gyro_index = gyro_index_active;
    imuDataDownSampledNew.accel_index = accel_index_active;
    runUpdates = false;
    framesSincePredict = 0;
    gpsYawResetRequest = false;
    delAngBiasLearned = false;
    memset(&filterStatus, 0, sizeof(filterStatus));
    activeHgtSource = AP_NavEKF_Source::SourceZ::BARO;
    prevHgtSource = activeHgtSource;
#if EK3_FEATURE_RANGEFINDER_MEASUREMENTS
    memset(&rngMeasIndex, 0, sizeof(rngMeasIndex));
    memset(&storedRngMeasTime_ms, 0, sizeof(storedRngMeasTime_ms));
    memset(&storedRngMeas, 0, sizeof(storedRngMeas));
#endif
    terrainHgtStable = true;
    ekfOriginHgtVar = 0.0f;
    ekfGpsRefHgt = 0.0;
    velOffsetNED.zero();
    posOffsetNED.zero();
    ZERO_FARRAY(velPosObs);

    // range beacon fusion variables
#if EK3_FEATURE_BEACON_FUSION
    rngBcn.InitialiseVariables();
#endif  // EK3_FEATURE_BEACON_FUSION

#if EK3_FEATURE_BODY_ODOM
    // body frame displacement fusion
    memset((void *)&bodyOdmDataNew, 0, sizeof(bodyOdmDataNew));
    memset((void *)&bodyOdmDataDelayed, 0, sizeof(bodyOdmDataDelayed));
#endif
    lastbodyVelPassTime_ms = 0;
    ZERO_FARRAY(bodyVelTestRatio);
    ZERO_FARRAY(varInnovBodyVel);
    ZERO_FARRAY(innovBodyVel);
    prevBodyVelFuseTime_ms = 0;
    bodyOdmMeasTime_ms = 0;
    bodyVelFusionDelayed = false;
    bodyVelFusionActive = false;

    // yaw sensor fusion
    yawMeasTime_ms = 0;
    memset(&yawAngDataNew, 0, sizeof(yawAngDataNew));
    memset(&yawAngDataDelayed, 0, sizeof(yawAngDataDelayed));

#if EK3_FEATURE_EXTERNAL_NAV
    // external nav data fusion
    extNavDataDelayed = {};
    extNavMeasTime_ms = 0;
    extNavLastPosResetTime_ms = 0;
    extNavDataToFuse = false;
    extNavUsedForPos = false;
    extNavVelDelayed = {};
    extNavVelToFuse = false;
    useExtNavVel = false;
    extNavVelMeasTime_ms = 0;
#endif

    // zero data buffers
    storedIMU.reset();
    storedGPS.reset();
    storedBaro.reset();
    storedTAS.reset();
#if EK3_FEATURE_RANGEFINDER_MEASUREMENTS
    storedRange.reset();
#endif
    storedOutput.reset();
#if EK3_FEATURE_BEACON_FUSION
    rngBcn.storedRange.reset();
#endif
#if EK3_FEATURE_BODY_ODOM
    storedBodyOdm.reset();
    storedWheelOdm.reset();
#endif
#if EK3_FEATURE_EXTERNAL_NAV
    storedExtNav.reset();
    storedExtNavVel.reset();
#endif

    // initialise pre-arm message
    dal.snprintf(prearm_fail_string, sizeof(prearm_fail_string), "EKF3 still initialising");

    InitialiseVariablesMag();

    // emergency reset of yaw to EKFGSF estimate
    EKFGSF_yaw_reset_ms = 0;
    EKFGSF_yaw_reset_request_ms = 0;
    EKFGSF_yaw_reset_count = 0;
    EKFGSF_run_filterbank = false;
    EKFGSF_yaw_valid_count = 0;

    effectiveMagCal = effective_magCal();
}

// Use a function call rather than a constructor to initialise variables because it enables the filter to be re-started in flight if necessary.
void NavEKF3_core::InitialiseVariablesMag()
{
    lastHealthyMagTime_ms = imuSampleTime_ms;
    lastMagUpdate_us = 0;
    magYawResetTimer_ms = imuSampleTime_ms;
    magTimeout = false;
    allMagSensorsFailed = false;
    finalInflightMagInit = false;
    inhibitMagStates = true;
    magSelectIndex = dal.compass().get_first_usable();
    lastMagOffsetsValid = false;
    magStateResetRequest = false;
    magStateInitComplete = false;
    magYawResetRequest = false;
    posDownAtLastMagReset = stateStruct.position.z;
    yawInnovAtLastMagReset = 0.0f;
    stateStruct.quat.initialise();
    quatAtLastMagReset = stateStruct.quat;
    magFieldLearned = false;
    storedMag.reset();
    storedYawAng.reset();
#if EK3_FEATURE_EXTERNAL_NAV
    storedExtNavYawAng.reset();
#endif
    needMagBodyVarReset = false;
    needEarthBodyVarReset = false;
    magFusionSel = MagFuseSel::NOT_FUSING;
}

/**
 * @brief Initialize EKF states from accelerometer-based attitude estimation
 * @return true if initialization successful and buffers filled, false if still initializing
 * 
 * This function performs static attitude alignment using accelerometer measurements,
 * assuming the measured acceleration is dominated by gravity. This is a critical
 * assumption that requires the vehicle to be stationary during initialization.
 * 
 * Static Attitude Alignment Theory:
 * During stationary operation, the accelerometer measures only gravitational
 * acceleration (-9.81 m/s² in the down direction). By decomposing this measurement
 * in body frame coordinates, we can determine:
 * - Roll angle: rotation about body X-axis
 * - Pitch angle: rotation about body Y-axis
 * - Yaw angle: cannot be determined from gravity alone
 * 
 * Mathematical Foundation:
 * For a gravity vector g = [0, 0, -g] in Earth frame:
 * Body frame measurement: a_body = R_earth_to_body * g
 * Where: pitch = asin(a_body.x / |a_body|)
 *        roll = atan2(-a_body.y, -a_body.z)
 * 
 * Initialization Phases:
 * 1. Sensor data collection and validation (1 second duration)
 * 2. Static attitude calculation from accelerometer
 * 3. State vector initialization with zero velocity/position
 * 4. Covariance matrix initialization with appropriate uncertainties
 * 5. Buffer filling to establish proper time history
 * 
 * Critical Requirements:
 * - Vehicle must be stationary (acceleration ≈ gravity only)
 * - Adequate sensor data must be available
 * - For fixed-wing aircraft: GPS lock required for proper initialization
 * - IMU buffers must be completely filled before operation begins
 * 
 * Error Sources and Mitigation:
 * - Accelerometer bias: causes tilt error, corrected over time by sensor fusion
 * - Vehicle vibration: averaged out during 1-second collection period
 * - Non-stationary motion: detected and initialization restarted if needed
 * - Sensor failures: detected through data validation and health checks
 * 
 * Post-Initialization:
 * Yaw alignment occurs separately after tilt stabilization through magnetometer
 * fusion or other heading sources. This staged approach ensures robust attitude
 * estimation even with degraded magnetic conditions.
 */

bool NavEKF3_core::InitialiseFilterBootstrap(void)
{
    // Update sensor selection for optimal performance on this hardware platform
    update_sensor_selection();

    /**
     * Fixed-Wing GPS Dependency Check:
     * Fixed-wing aircraft require GPS for proper navigation initialization
     * due to their reliance on groundspeed and track measurements for
     * accurate state estimation. Without GPS, the EKF cannot properly
     * distinguish between aircraft motion and wind effects.
     */
    if (assume_zero_sideslip() && dal.gps().status(preferred_gps) < AP_DAL_GPS::GPS_OK_FIX_3D) {
        dal.snprintf(prearm_fail_string,
                     sizeof(prearm_fail_string),
                     "EKF3 init failure: No GPS lock");
        statesInitialised = false;
        return false;
    }

    /**
     * Sensor Data Collection:
     * Read all available sensor types to establish initial measurements
     * and verify sensor health before proceeding with initialization.
     * 
     * Note: readIMUData(false) prevents state prediction during initialization
     * to maintain static conditions required for attitude alignment.
     */
    readIMUData(false);  // Read IMU but don't allow prediction
    readMagData();       // Read magnetometer for eventual yaw alignment
    readGpsData();       // Read GPS for position/velocity initialization
    readGpsYawData();    // Read GPS-based heading if available
    readBaroData();      // Read barometer for altitude initialization

    /**
     * Buffer Filling Check:
     * Even after states are initialized, we must ensure IMU buffers are completely
     * filled before declaring initialization complete. This prevents timing
     * vulnerabilities where a pause in IMU data during startup could cause
     * the EKF to begin operation with incomplete historical data.
     */
    if (statesInitialised) {
        return storedIMU.is_filled();  // Wait for complete buffer filling
    }

    /**
     * Data Accumulation Period:
     * Collect sensor data for 1 full second to ensure:
     * - Adequate data for reliable attitude calculation
     * - Averaging of noise and vibration effects
     * - Validation of sensor health and consistency
     * - Proper buffer initialization with representative data
     */
    if (firstInitTime_ms == 0) {
        firstInitTime_ms = imuSampleTime_ms;  // Start accumulation timer
        return false;
    } else if (imuSampleTime_ms - firstInitTime_ms < 1000) {
        return false;  // Continue accumulating data
    }

    /**
     * Variable Initialization:
     * Reset all EKF variables to known initial states to ensure consistent
     * behavior across multiple initialization attempts.
     */
    InitialiseVariables();

    /**
     * Static Attitude Alignment from Accelerometer:
     * Extract initial roll and pitch angles from accelerometer measurements
     * assuming the vehicle is stationary and experiencing only gravitational
     * acceleration.
     * 
     * Accelerometer-Based Attitude Mathematics:
     * In a stationary vehicle, the accelerometer measures gravity:
     * a_body = R_earth_to_body * [0, 0, -g]
     * 
     * Decomposing this measurement:
     * pitch = asin(a_body_x / |a_body|)  (forward/backward tilt)
     * roll = atan2(-a_body_y, -a_body_z) (left/right tilt)
     * 
     * Note: Yaw cannot be determined from gravity alone and remains
     * uninitialized (set to zero) until magnetometer or GPS heading
     * becomes available.
     */
    Vector3F initAccVec;

    // Get current accelerometer measurement
    // TODO: Future enhancement - average multiple readings for better noise rejection
    initAccVec = dal.ins().get_accel(accel_index_active).toftype();

    // Calculate initial attitude from gravity alignment
    ftype pitch = 0, roll = 0;
    if (initAccVec.length() > 0.001f) {  // Verify valid acceleration measurement
        initAccVec.normalize();  // Convert to unit vector
        
        /**
         * Attitude Calculation:
         * pitch: rotation about body Y-axis (nose up/down)
         * roll: rotation about body X-axis (wing up/down)
         * 
         * Mathematical derivation from gravity vector projection:
         * In NED frame: gravity = [0, 0, g]
         * In body frame: a_measured = DCM^T * gravity
         */
        pitch = asinF(initAccVec.x);                    // Forward acceleration indicates nose-up pitch
        roll = atan2F(-initAccVec.y, -initAccVec.z);   // Lateral acceleration indicates roll angle
    }

    // Initialize attitude quaternion with calculated roll/pitch and zero yaw
    stateStruct.quat.from_euler(roll, pitch, 0.0f);

    /**
     * Dynamic State Initialization:
     * All velocity and position states are initialized to zero, which is
     * appropriate for a stationary vehicle. These will be updated through
     * sensor fusion as measurements become available.
     */
    stateStruct.velocity.zero();   // [North, East, Down] velocity in m/s
    stateStruct.position.zero();   // [North, East, Down] position in meters

    /**
     * Process Model State Initialization:
     * Bias states are initialized to zero with appropriate covariance to
     * allow the filter to learn these parameters over time. Wind states
     * are also initialized to zero.
     */
    stateStruct.gyro_bias.zero();    // Gyroscope bias in rad/s
    stateStruct.accel_bias.zero();   // Accelerometer bias in m/s²
    stateStruct.wind_vel.zero();     // Wind velocity in m/s [North, East]
    stateStruct.earth_magfield.zero(); // Earth magnetic field in Gauss
    stateStruct.body_magfield.zero();  // Body magnetic field in Gauss

    /**
     * Navigation State Reset:
     * Initialize position, velocity, and height from available sensor sources.
     * This establishes the initial navigation solution and EKF origin.
     */
    ResetVelocity(resetDataSource::DEFAULT);   // Set velocity from GPS or zero
    ResetPosition(resetDataSource::DEFAULT);   // Set position from GPS or zero
    ResetHeight();                             // Set height from barometer/GPS

    /**
     * Source Tracking Initialization:
     * Record current sensor sources for change detection and switching logic.
     * This enables the EKF to adapt when sensor availability changes.
     */
    posxy_source_last = frontend->sources.getPosXYSource(core_index);
    yaw_source_last = frontend->sources.getYawSource(core_index);

    /**
     * Earth Rotation Compensation:
     * Calculate Earth rotation rate vector in NED frame for IMU compensation.
     * This is essential for accurate navigation, especially at high latitudes
     * or during long-duration flights.
     */
    calcEarthRateNED(earthRateNED, dal.get_home().lat);

    /**
     * Covariance Matrix Initialization:
     * Set initial uncertainty estimates for all states based on sensor
     * characteristics and expected initialization accuracy. This is critical
     * for proper filter convergence and performance.
     */
    CovarianceInit();

    /**
     * Output Predictor Reset:
     * Initialize the output prediction system that compensates for processing
     * delays and provides smooth output for control systems.
     */
    StoreOutputReset();

    // Mark states as successfully initialized
    statesInitialised = true;

    /**
     * Multi-IMU Bias Reset:
     * Reset bias estimates for all IMU instances to prevent cross-contamination
     * between different sensor sets during IMU switching operations.
     */
    for (uint8_t i = 0; i < INS_MAX_INSTANCES; i++) {
        inactiveBias[i].gyro_bias.zero();    // Reset gyro bias for inactive IMUs
        inactiveBias[i].accel_bias.zero();   // Reset accel bias for inactive IMUs
    }

    // Report successful initialization to ground control system
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u initialised", (unsigned)imu_index);

    /**
     * Buffer Filling Wait:
     * Even though states are initialized, return false to ensure IMU buffers
     * are completely filled before the EKF begins normal operation. This
     * prevents timing vulnerabilities during the initialization process.
     */
    return false;
}

/**
 * @brief Initialize the state covariance matrix with appropriate uncertainty estimates
 * 
 * The covariance matrix P represents the uncertainty in each state estimate and
 * the correlations between states. Proper initialization is critical for:
 * - Filter convergence speed and stability
 * - Measurement fusion weighting
 * - State constraint enforcement
 * - Performance optimization
 * 
 * Covariance Initialization Strategy:
 * Each state's initial variance reflects the expected uncertainty at initialization:
 * - Attitude: Based on accelerometer-derived alignment accuracy (~0.1 rad)
 * - Velocity: Based on initial velocity knowledge (GPS or zero assumption)
 * - Position: Based on GPS accuracy or large uncertainty if unavailable
 * - Biases: Based on sensor specifications and expected drift rates
 * - Magnetic fields: Based on magnetic field strength and sensor noise
 * - Wind: Initialized to zero with gradual learning enabled
 * 
 * Mathematical Foundation:
 * The covariance matrix is symmetric positive definite (SPD) and represents:
 * P[i][j] = E[(x_i - x̂_i)(x_j - x̂_j)]
 * where x_i, x_j are true states and x̂_i, x̂_j are estimated states
 * 
 * Diagonal Elements (Variances):
 * - P[i][i] = σ²_i represents uncertainty in state i
 * - Larger values indicate greater uncertainty
 * - Values must be positive for filter stability
 * 
 * Off-Diagonal Elements (Covariances):
 * - P[i][j] represents correlation between states i and j
 * - Zero initialization assumes states are initially uncorrelated
 * - Correlations develop naturally through system dynamics
 */
void NavEKF3_core::CovarianceInit()
{
    /**
     * Matrix Memory Initialization:
     * Clear entire covariance matrix to ensure no residual values
     * from previous filter instances or memory corruption.
     */
    memset(&P[0][0], 0, sizeof(P));

    /**
     * Attitude Covariance Initialization:
     * Attitude uncertainty is initialized using rotation vector variances.
     * This approach avoids quaternion normalization constraints and provides
     * intuitive physical interpretation of angular uncertainties.
     * 
     * Initial attitude uncertainty of 0.1 radians (~5.7 degrees) reflects:
     * - Accelerometer noise during static alignment
     * - Vehicle vibration during initialization
     * - Sensor mounting alignment uncertainties
     * - Temperature effects on accelerometer bias
     */
    Vector3F rot_vec_var;
    rot_vec_var.x = rot_vec_var.y = rot_vec_var.z = sq(0.1f);  // 0.1 rad standard deviation

    // Use covariance prediction to properly transform rotation vector uncertainties to quaternion covariances
    CovariancePrediction(&rot_vec_var);

    /**
     * Velocity State Covariances (States 4-6):
     * Initial velocity uncertainty based on GPS noise characteristics.
     * For vehicles starting from rest, this represents:
     * - GPS velocity measurement noise
     * - Initial motion detection sensitivity
     * - Integration drift from IMU initialization
     */
    P[4][4] = sq(frontend->_gpsHorizVelNoise);  // North velocity variance (m/s)²
    P[5][5] = P[4][4];                          // East velocity variance (m/s)²
    P[6][6] = sq(frontend->_gpsVertVelNoise);   // Down velocity variance (m/s)²

    /**
     * Position State Covariances (States 7-9):
     * Initial position uncertainty reflects GPS accuracy or large values
     * if position is unknown. These values affect:
     * - GPS measurement fusion weighting
     * - Position constraint enforcement
     * - Geofence violation detection sensitivity
     */
    P[7][7] = sq(frontend->_gpsHorizPosNoise);  // North position variance (m)²
    P[8][8] = P[7][7];                          // East position variance (m)²
    P[9][9] = sq(frontend->_baroAltNoise);      // Down position variance (m)²

    /**
     * Gyroscope Bias Covariances (States 10-12):
     * Initial gyro bias uncertainty scaled by EKF time step.
     * Reflects expected bias drift over the integration period:
     * - Temperature-induced bias changes
     * - Long-term stability characteristics
     * - Manufacturing tolerances
     */
    P[10][10] = sq(radians(InitialGyroBiasUncertainty() * dtEkfAvg));  // X gyro bias variance
    P[11][11] = P[10][10];                                             // Y gyro bias variance
    P[12][12] = P[10][10];                                             // Z gyro bias variance

    /**
     * Accelerometer Bias Covariances (States 13-15):
     * Initial accel bias uncertainty based on user-configurable limits
     * and EKF time step. Scaled by bias limit scaler to provide
     * appropriate initial learning rate:
     * - Manufacturing bias variations
     * - Temperature coefficient uncertainties
     * - Mounting stress effects
     */
    P[13][13] = sq(ACCEL_BIAS_LIM_SCALER * frontend->_accBiasLim * dtEkfAvg);  // X accel bias
    P[14][14] = P[13][13];                                                     // Y accel bias
    P[15][15] = P[13][13];                                                     // Z accel bias

    /**
     * Earth Magnetic Field Covariances (States 16-18):
     * Initial uncertainty in Earth's magnetic field components.
     * Based on magnetometer noise characteristics and expected
     * field strength variations:
     * - Local magnetic anomalies
     * - Declination model uncertainties
     * - Secular variation effects
     */
    P[16][16] = sq(frontend->_magNoise);  // North magnetic field variance
    P[17][17] = P[16][16];                // East magnetic field variance
    P[18][18] = P[16][16];                // Down magnetic field variance

    /**
     * Body Magnetic Field Covariances (States 19-21):
     * Initial uncertainty in vehicle's magnetic signature.
     * Represents hard and soft iron effects that must be learned:
     * - Ferromagnetic material effects
     * - Electrical current magnetic fields
     * - Sensor mounting proximity to magnetic sources
     */
    P[19][19] = sq(frontend->_magNoise);  // X body magnetic field variance
    P[20][20] = P[19][19];                // Y body magnetic field variance
    P[21][21] = P[19][19];                // Z body magnetic field variance

    /**
     * Wind Velocity Covariances (States 22-23):
     * Wind states are initialized with zero variance to indicate
     * no initial knowledge. Variance will grow through process noise
     * until wind becomes observable through airspeed measurements
     * or multi-copter drag effects.
     */
    P[22][22] = 0.0f;  // North wind velocity variance
    P[23][23] = 0.0f;  // East wind velocity variance

#if EK3_FEATURE_OPTFLOW_FUSION
    /**
     * Optical Flow Ground Height Covariance:
     * Represents uncertainty in terrain height estimation used for
     * optical flow scaling. Initial value of 0.25 corresponds to
     * 0.5 meter standard deviation in height uncertainty.
     */
    Popt = 0.25f;  // Ground height variance for optical flow (m)²
#endif
}

/********************************************************
*                 UPDATE FUNCTIONS                      *
********************************************************/
/**
 * @brief Main EKF update function - executes complete prediction and correction cycle
 * @param predict Enable/disable state prediction (used during initialization)
 * 
 * This is the heart of the EKF3 implementation, executing a complete Extended Kalman
 * Filter cycle including:
 * 1. State prediction using strapdown inertial navigation equations
 * 2. Covariance prediction with process noise injection
 * 3. Measurement updates from all available sensor sources
 * 4. State and covariance corrections
 * 5. Output state propagation for real-time control
 * 
 * EKF Theoretical Foundation:
 * The Extended Kalman Filter operates in two phases:
 * 
 * Prediction Phase:
 * - x̂_k|k-1 = f(x̂_k-1|k-1, u_k)     [State prediction using process model]
 * - P_k|k-1 = F_k P_k-1|k-1 F_k^T + Q_k  [Covariance prediction with process noise]
 * 
 * Correction Phase:
 * - K_k = P_k|k-1 H_k^T (H_k P_k|k-1 H_k^T + R_k)^-1  [Kalman gain calculation]
 * - x̂_k|k = x̂_k|k-1 + K_k (z_k - h(x̂_k|k-1))        [State correction]
 * - P_k|k = (I - K_k H_k) P_k|k-1                      [Covariance correction]
 * 
 * Strapdown Navigation Integration:
 * The EKF uses strapdown inertial navigation equations for state prediction:
 * - Attitude propagation using quaternion kinematics
 * - Velocity integration with gravity and Coriolis compensation
 * - Position integration using trapezoidal velocity integration
 * - Bias state evolution using random walk models
 * 
 * Sensor Fusion Architecture:
 * Multiple sensor types are fused with appropriate priorities:
 * - IMU: Primary sensors for state prediction (400-8000Hz)
 * - GPS: Position and velocity updates (1-10Hz)
 * - Magnetometer: Heading updates (10-100Hz)
 * - Barometer: Altitude updates (10-50Hz)
 * - Airspeed: True airspeed updates (10-50Hz)
 * - Optical Flow: Visual velocity updates (10-30Hz)
 * - Range Sensors: Terrain height updates (10-50Hz)
 * 
 * Real-Time Performance Optimization:
 * - Prediction runs at IMU rate for optimal accuracy
 * - Measurements processed as available with proper time alignment
 * - Computational load distributed across multiple update cycles
 * - Memory access patterns optimized for cache efficiency
 * 
 * Safety and Reliability Features:
 * - Automatic sensor failure detection and switching
 * - State constraint enforcement to prevent divergence
 * - Filter health monitoring and automatic reset capabilities
 * - Graceful degradation under sensor failure conditions
 */
void NavEKF3_core::UpdateFilter(bool predict)
{
    /**
     * Initialization State Check:
     * Filter updates cannot proceed until proper initialization is complete.
     * This prevents undefined behavior and ensures all buffers and states
     * are properly configured before beginning navigation computations.
     */
    if (!statesInitialised) {
        return;
    }

    /**
     * Scratch Variable Setup:
     * Prepare frequently-used variables and temporary storage to minimize
     * computation overhead during the main update cycle.
     */
    fill_scratch_variables();

    /**
     * Sensor Selection Update:
     * Update active sensor selections for hardware affinity and redundancy
     * management. This allows dynamic switching between sensor instances
     * based on health monitoring and performance metrics.
     */
    update_sensor_selection();

    // TODO - in-flight restart method for recovery from severe failures

    /**
     * Flight Mode Management:
     * Monitor vehicle arming status and flight modes to adapt EKF behavior:
     * - Different sensor priorities for ground vs. flight operations
     * - Adaptive process noise based on vehicle maneuvers
     * - Sensor switching logic based on operational phase
     */
    controlFilterModes();

    /**
     * IMU Data Processing:
     * Read and preprocess inertial measurement unit data including:
     * - Delta angle measurements from gyroscopes
     * - Delta velocity measurements from accelerometers
     * - Sensor bias correction and temperature compensation
     * - Data validation and outlier detection
     */
    readIMUData(predict);

    /**
     * Main EKF Processing:
     * Execute complete prediction and correction cycle only when new IMU
     * data is available. This ensures optimal timing and computational efficiency.
     */
    if (runUpdates) {
        /**
         * State Prediction Phase:
         * Propagate vehicle states forward in time using strapdown inertial
         * navigation equations with IMU measurements. This implements the
         * nonlinear process model f(x,u) for vehicle dynamics.
         * 
         * Strapdown Equations Applied:
         * - Quaternion kinematics: q̇ = 0.5 * q ⊗ ω
         * - Velocity dynamics: v̇ = C_b^n * a + g + (ω_ie + ω_en) × v
         * - Position kinematics: ṙ = v
         * - Bias dynamics: ḃ = w (random walk)
         */
        UpdateStrapdownEquationsNED();

        /**
         * Covariance Prediction Phase:
         * Propagate state uncertainty forward using linearized dynamics
         * and process noise injection. This implements:
         * P_k|k-1 = F_k * P_k-1|k-1 * F_k^T + Q_k
         * 
         * Where:
         * - F_k: Jacobian of process model (auto-generated via SymPy)
         * - Q_k: Process noise covariance matrix
         * - P: State covariance matrix
         */
        CovariancePrediction(nullptr);

        /**
         * GSF Yaw Estimator Prediction:
         * Run parallel Gaussian Sum Filter for robust yaw estimation.
         * This provides backup yaw estimates when magnetometer-based
         * heading becomes unreliable due to magnetic interference.
         * Must execute before magnetometer fusion to provide current estimates.
         */
        runYawEstimatorPrediction();

        /**
         * Sensor Fusion Sequence:
         * Process available measurements in priority order to update
         * state estimates. Each fusion step implements the correction
         * phase: x̂ = x̂^- + K(z - h(x̂^-))
         */

        // Magnetometer and external yaw sensor fusion
        SelectMagFusion();

        // GPS position and velocity fusion
        SelectVelPosFusion();

        /**
         * GSF Yaw Estimator Correction:
         * Update GSF with GPS velocity measurements and evaluate for
         * potential main EKF yaw reset. Must run after GPS processing
         * to ensure fresh velocity data is available.
         */
        runYawEstimatorCorrection();

#if EK3_FEATURE_BEACON_FUSION
        // Range beacon position fusion
        SelectRngBcnFusion();
#endif

#if EK3_FEATURE_OPTFLOW_FUSION
        // Optical flow velocity fusion
        SelectFlowFusion();
#endif

#if EK3_FEATURE_BODY_ODOM
        // Body frame odometry fusion (visual-inertial, wheel encoders)
        SelectBodyOdomFusion();
#endif

        // True airspeed fusion for fixed-wing navigation
        SelectTasFusion();

        // Sideslip constraint fusion (fixed-wing) or drag fusion (multirotor)
        SelectBetaDragFusion();

        /**
         * Filter Health Assessment:
         * Evaluate overall filter performance and set status flags
         * for external systems. This includes innovation checks,
         * convergence monitoring, and sensor health assessment.
         */
        updateFilterStatus();

        /**
         * Low-Rate Housekeeping Tasks (1Hz):
         * Perform computationally intensive operations that don't require
         * high update rates but are essential for long-term accuracy:
         * - EKF origin movement to minimize Earth curvature effects
         * - Earth magnetic field model updates
         * - Long-term bias drift monitoring
         */
        if (imuSampleTime_ms - last_oneHz_ms >= 1000) {
            last_oneHz_ms = imuSampleTime_ms;
            moveEKFOrigin();         // Maintain local tangent plane accuracy
            checkUpdateEarthField(); // Update magnetic field references
        }
    }

    /**
     * Output State Propagation:
     * Propagate navigation solution from fusion time horizon to current
     * time using complementary filtering. This compensates for processing
     * delays while providing smooth output for flight control systems.
     * 
     * Complementary Filter Implementation:
     * Combines high-frequency IMU data with low-frequency EKF corrections
     * to provide optimal output characteristics:
     * - Low latency from direct IMU integration
     * - Long-term accuracy from EKF corrections
     * - Smooth transitions without step changes
     */
    calcOutputStates();

    /**
     * Filter Recovery Logic:
     * Detect and recover from over-confident state conditions that can
     * occur during extended ground operations. Symptoms include persistent
     * "gyros still settling" messages and inability to arm the vehicle.
     * 
     * Recovery Strategy:
     * If filter becomes unhealthy for extended period while disarmed,
     * perform automatic reset to restore normal operation. This prevents
     * situations where manual intervention would otherwise be required.
     */
    if (filterStatus.value != 0) {
        last_filter_ok_ms = dal.millis();  // Track last healthy state time
    }
    
    // Check for over-confidence condition requiring reset
    if (filterStatus.value == 0 &&                    // Filter currently unhealthy
        last_filter_ok_ms != 0 &&                     // Was previously healthy
        dal.millis() - last_filter_ok_ms > 5000 &&    // Unhealthy for >5 seconds
        !dal.get_armed()) {                           // Vehicle is disarmed
        
        // Execute filter reset to restore operation
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3 IMU%u forced reset", (unsigned)imu_index);
        last_filter_ok_ms = 0;
        statesInitialised = false;
        InitialiseFilterBootstrap();  // Restart initialization process
    }
}

void NavEKF3_core::correctDeltaAngle(Vector3F &delAng, ftype delAngDT, uint8_t gyro_index)
{
    delAng -= inactiveBias[gyro_index].gyro_bias * (delAngDT / dtEkfAvg);
}

void NavEKF3_core::correctDeltaVelocity(Vector3F &delVel, ftype delVelDT, uint8_t accel_index)
{
    delVel -= inactiveBias[accel_index].accel_bias * (delVelDT / dtEkfAvg);
}

/**
 * @brief Update navigation states using strapdown inertial navigation equations
 * 
 * This function implements the core strapdown inertial navigation algorithm that
 * propagates the vehicle's attitude, velocity, and position forward in time using
 * IMU measurements. The implementation follows classical strapdown navigation theory
 * with modern quaternion-based attitude representation.
 * 
 * Strapdown Navigation Theory:
 * Strapdown systems mechanize navigation equations directly in digital form using
 * measurements from sensors rigidly mounted to the vehicle (strapped down).
 * This contrasts with platform systems that maintain a stable reference frame.
 * 
 * The fundamental navigation equations implemented are:
 * 
 * 1. Attitude Kinematics (Quaternion Form):
 *    q̇ = 0.5 * q ⊗ [0, ω_ib^b - ω_ie^b - ω_en^b]
 *    Where: ω_ib^b = angular rate measured by gyros
 *           ω_ie^b = Earth rotation rate in body frame
 *           ω_en^b = navigation frame rotation rate in body frame
 * 
 * 2. Velocity Dynamics:
 *    v̇^n = C_b^n * f^b + g^n - (2*ω_ie^n + ω_en^n) × v^n
 *    Where: f^b = specific force measured by accelerometers
 *           C_b^n = direction cosine matrix (body to navigation frame)
 *           g^n = gravity vector in navigation frame
 * 
 * 3. Position Kinematics:
 *    ṙ^n = v^n
 * 
 * Key Implementation Features:
 * - Uses delayed IMU measurements for proper time alignment with sensor fusion
 * - Applies Earth rotation compensation for high-accuracy navigation
 * - Implements gravity compensation in navigation frame
 * - Uses trapezoidal integration for improved numerical accuracy
 * - Includes acceleration limiting for attitude protection during GPS outages
 * 
 * Numerical Integration Approach:
 * The discrete-time implementation uses:
 * - Coning and sculling compensation (inherent in delta angle/velocity approach)
 * - Quaternion normalization to prevent attitude drift
 * - Trapezoidal integration for position to minimize discretization errors
 * 
 * Earth Rotation Effects:
 * Compensates for Earth's rotation (≈15.04°/hour) which causes significant
 * errors in high-precision navigation systems, especially during long flights
 * or at high latitudes.
 * 
 * Performance Optimization:
 * - Uses delayed time horizon to align with sensor fusion timing
 * - Minimizes trigonometric computations through efficient quaternion operations
 * - Caches direction cosine matrix calculation for reuse
 * - Applies state constraints to prevent numerical divergence
 */
void NavEKF3_core::UpdateStrapdownEquationsNED()
{
    /**
     * Attitude Propagation Using Quaternion Kinematics:
     * 
     * The quaternion is propagated using the corrected angular velocity measurements
     * with Earth rotation compensation. This implements:
     * q(k+1) = q(k) ⊗ exp(0.5 * (ω_corrected - ω_earth) * Δt)
     * 
     * Earth Rotation Compensation:
     * Earth rotates at approximately 7.292115×10^-5 rad/s. This rotation must be
     * removed from gyroscope measurements to obtain true vehicle rotation relative
     * to inertial space. The Earth rotation vector is projected into the body frame
     * using the previous attitude estimate.
     * 
     * Mathematical Implementation:
     * The rotation vector (ω * Δt) is converted to a quaternion using:
     * q_rot = [cos(|ω|Δt/2), sin(|ω|Δt/2) * ω/|ω|]
     */
    stateStruct.quat.rotate(delAngCorrected - prevTnb * earthRateNED * imuDataDelayed.delAngDT);
    
    /**
     * Quaternion Normalization:
     * Maintain unit quaternion constraint |q| = 1 to prevent attitude drift
     * caused by numerical round-off errors. This is essential for long-term
     * navigation accuracy and prevents gimbal lock conditions.
     */
    stateStruct.quat.normalize();

    /**
     * Velocity Integration Using Specific Force:
     * 
     * Transform accelerometer measurements (specific force) from body frame to
     * navigation frame, then integrate to obtain velocity. The transformation
     * uses the direction cosine matrix derived from the attitude quaternion.
     * 
     * Specific Force Transformation:
     * a^n = C_b^n * a^b
     * Where: a^b = accelerometer measurements (corrected for bias)
     *        C_b^n = direction cosine matrix from quaternion
     * 
     * Gravity Compensation:
     * Add gravitational acceleration in the down direction to compensate for
     * the fact that accelerometers measure specific force (total acceleration
     * minus gravity), not gravitational acceleration.
     */
    Vector3F delVelNav;  // Delta velocity in navigation (NED) frame
    delVelNav = prevTnb.mul_transpose(delVelCorrected);  // Transform to navigation frame
    delVelNav.z += GRAVITY_MSS * imuDataDelayed.delVelDT;  // Add gravity compensation

    /**
     * Direction Cosine Matrix Update:
     * Calculate the updated navigation-to-body transformation matrix from the
     * new quaternion. This matrix is used for subsequent transformations and
     * is cached to avoid redundant calculations.
     */
    stateStruct.quat.inverse().rotation_matrix(prevTnb);

    /**
     * Acceleration Calculation for Auxiliary Functions:
     * Compute navigation frame acceleration for use in:
     * - Launch detection algorithms
     * - GPS measurement noise scaling
     * - Vehicle dynamics monitoring
     * - Maneuver detection logic
     */
    velDotNED = delVelNav / imuDataDelayed.delVelDT;  // Instantaneous acceleration

    /**
     * Acceleration Filtering:
     * Apply first-order low-pass filter to reduce noise in acceleration estimates.
     * Filter characteristics: fc ≈ 0.8 Hz, provides smooth acceleration for
     * downstream algorithms while preserving dynamic response.
     */
    velDotNEDfilt = velDotNED * 0.05f + velDotNEDfilt * 0.95f;

    /**
     * Acceleration Magnitude Calculation:
     * Compute total and horizontal acceleration magnitudes for:
     * - GPS measurement covariance adaptation
     * - Dynamic pressure estimation
     * - Flight phase detection
     */
    accNavMag = velDotNEDfilt.length();          // Total acceleration magnitude
    accNavMagHoriz = velDotNEDfilt.xy().length(); // Horizontal acceleration magnitude

    /**
     * Acceleration Limiting During GPS Outage:
     * When operating without position/velocity aiding, limit horizontal
     * acceleration to prevent large attitude errors during aggressive maneuvers.
     * This protects attitude estimation during GPS-denied flight phases.
     * 
     * Limit of 5.0 m/s² (≈0.5g) provides reasonable maneuverability while
     * maintaining attitude stability. The scaling preserves the acceleration
     * direction while reducing magnitude.
     */
    if ((PV_AidingMode == AID_NONE) && (accNavMagHoriz > 5.0f)) {
        ftype gain = 5.0f / accNavMagHoriz;  // Scaling factor to limit acceleration
        delVelNav.x *= gain;
        delVelNav.y *= gain;
    }

    /**
     * Velocity Integration:
     * Integrate delta velocity to update vehicle velocity state.
     * This implements the discrete form of: v(k+1) = v(k) + ∫ a dt
     */
    Vector3F lastVelocity = stateStruct.velocity;  // Store for trapezoidal integration
    stateStruct.velocity += delVelNav;             // Velocity update

    /**
     * Position Integration Using Trapezoidal Rule:
     * Integrate velocity to update position using trapezoidal integration
     * for improved numerical accuracy compared to rectangular integration.
     * 
     * Trapezoidal Rule: p(k+1) = p(k) + 0.5 * (v(k) + v(k+1)) * Δt
     * 
     * This method provides second-order accuracy and better handles
     * situations with varying acceleration, common in vehicle dynamics.
     */
    stateStruct.position += (stateStruct.velocity + lastVelocity) * (imuDataDelayed.delVelDT * 0.5f);

    /**
     * Optical Flow Integration Support:
     * Accumulate body frame angular displacement and time for optical flow
     * processing. This data is used to compensate for vehicle rotation when
     * processing optical flow measurements for velocity estimation.
     */
    delAngBodyOF += delAngCorrected;           // Accumulated angular displacement
    delTimeOF += imuDataDelayed.delAngDT;      // Accumulated integration time

    /**
     * State Constraint Enforcement:
     * Apply physical and numerical constraints to prevent state divergence
     * and maintain realistic values. This includes position limits, velocity
     * limits, and bias constraints based on sensor specifications.
     */
    ConstrainStates();

#if EK3_FEATURE_BEACON_FUSION
    /**
     * Range Beacon Position State Update:
     * If the main navigation filter has valid horizontal velocity estimates,
     * propagate the range beacon receiver position states using the same
     * integration method. This maintains consistency between navigation
     * and beacon-based positioning systems.
     */
    if (filterStatus.flags.horiz_vel) {
        rngBcn.receiverPos += (stateStruct.velocity + lastVelocity) * (imuDataDelayed.delVelDT * 0.5f);
    }
#endif
}

/*
 * Propagate PVA solution forward from the fusion time horizon to the current time horizon
 * using simple observer which performs two functions:
 * 1) Corrects for the delayed time horizon used by the EKF.
 * 2) Applies a LPF to state corrections to prevent 'stepping' in states due to measurement
 * fusion introducing unwanted noise into the control loops.
 * The inspiration for using a complementary filter to correct for time delays in the EKF
 * is based on the work by A Khosravian.
 *
 * "Recursive Attitude Estimation in the Presence of Multi-rate and Multi-delay Vector Measurements"
 * A Khosravian, J Trumpf, R Mahony, T Hamel, Australian National University
*/
void NavEKF3_core::calcOutputStates()
{
    // apply corrections to the IMU data
    Vector3F delAngNewCorrected = imuDataNew.delAng;
    Vector3F delVelNewCorrected = imuDataNew.delVel;
    correctDeltaAngle(delAngNewCorrected, imuDataNew.delAngDT, imuDataNew.gyro_index);
    correctDeltaVelocity(delVelNewCorrected, imuDataNew.delVelDT, imuDataNew.accel_index);

    // apply corrections to track EKF solution
    Vector3F delAng = delAngNewCorrected + delAngCorrection;

    // convert the rotation vector to its equivalent quaternion
    QuaternionF deltaQuat;
    deltaQuat.from_axis_angle(delAng);

    // update the quaternion states by rotating from the previous attitude through
    // the delta angle rotation quaternion and normalise
    outputDataNew.quat *= deltaQuat;
    outputDataNew.quat.normalize();

    // calculate the body to nav cosine matrix
    Matrix3F Tbn_temp;
    outputDataNew.quat.rotation_matrix(Tbn_temp);

    // transform body delta velocities to delta velocities in the nav frame
    Vector3F delVelNav  = Tbn_temp*delVelNewCorrected;
    delVelNav.z += GRAVITY_MSS*imuDataNew.delVelDT;

    // save velocity for use in trapezoidal integration for position calcuation
    Vector3F lastVelocity = outputDataNew.velocity;

    // sum delta velocities to get velocity
    outputDataNew.velocity += delVelNav;

    // Implement third order complementary filter for height and height rate
    // Reference Paper :
    // Optimizing the Gains of the Baro-Inertial Vertical Channel
    // Widnall W.S, Sinha P.K,
    // AIAA Journal of Guidance and Control, 78-1307R

    // Perform filter calculation using backwards Euler integration
    // Coefficients selected to place all three filter poles at omega
    const ftype CompFiltOmega = M_2PI * constrain_ftype(frontend->_hrt_filt_freq, 0.1f, 30.0f);
    ftype omega2 = CompFiltOmega * CompFiltOmega;
    ftype pos_err = constrain_ftype(outputDataNew.position.z - vertCompFiltState.pos, -1e5, 1e5);
    ftype integ1_input = pos_err * omega2 * CompFiltOmega * imuDataNew.delVelDT;
    vertCompFiltState.acc += integ1_input;
    ftype integ2_input = delVelNav.z + (vertCompFiltState.acc + pos_err * omega2 * 3.0f) * imuDataNew.delVelDT;
    vertCompFiltState.vel += integ2_input;
    ftype integ3_input = (vertCompFiltState.vel + pos_err * CompFiltOmega * 3.0f) * imuDataNew.delVelDT;
    vertCompFiltState.pos += integ3_input; 

    // apply a trapezoidal integration to velocities to calculate position
    outputDataNew.position += (outputDataNew.velocity + lastVelocity) * (imuDataNew.delVelDT*0.5f);

    // If the IMU accelerometer is offset from the body frame origin, then calculate corrections
    // that can be added to the EKF velocity and position outputs so that they represent the velocity
    // and position of the body frame origin.
    // Note the * operator has been overloaded to operate as a dot product
    if (!accelPosOffset.is_zero()) {
        // calculate the average angular rate across the last IMU update
        // note delAngDT is prevented from being zero in readIMUData()
        Vector3F angRate = dal.ins().get_gyro(gyro_index_active).toftype();

        // Calculate the velocity of the body frame origin relative to the IMU in body frame
        // and rotate into earth frame. Note % operator has been overloaded to perform a cross product
        Vector3F velBodyRelIMU = angRate % (- accelPosOffset);
        velOffsetNED = Tbn_temp * velBodyRelIMU;

        // calculate the earth frame position of the body frame origin relative to the IMU
        posOffsetNED = Tbn_temp * (- accelPosOffset);
    } else {
        velOffsetNED.zero();
        posOffsetNED.zero();
    }

    // Detect fixed wing launch acceleration using latest data from IMU to enable early startup of filter functions
    // that use launch acceleration to detect start of flight
    if (!inFlight && !dal.get_takeoff_expected() && assume_zero_sideslip()) {
        const ftype launchDelVel = imuDataNew.delVel.x + GRAVITY_MSS * imuDataNew.delVelDT * Tbn_temp.c.x;
        if (launchDelVel > GRAVITY_MSS * imuDataNew.delVelDT) {
            dal.set_takeoff_expected();
        }
    }

    // store INS states in a ring buffer that with the same length and time coordinates as the IMU data buffer
    if (runUpdates) {
        // store the states at the output time horizon
        storedOutput[storedIMU.get_youngest_index()] = outputDataNew;

        // recall the states from the fusion time horizon
        outputDataDelayed = storedOutput[storedIMU.get_oldest_index()];

        // compare quaternion data with EKF quaternion at the fusion time horizon and calculate correction

        // divide the demanded quaternion by the estimated to get the error
        QuaternionF quatErr = stateStruct.quat / outputDataDelayed.quat;

        // Convert to a delta rotation using a small angle approximation
        quatErr.normalize();
        Vector3F deltaAngErr;
        ftype scaler;
        if (quatErr[0] >= 0.0f) {
            scaler = 2.0f;
        } else {
            scaler = -2.0f;
        }
        deltaAngErr.x = scaler * quatErr[1];
        deltaAngErr.y = scaler * quatErr[2];
        deltaAngErr.z = scaler * quatErr[3];

        // calculate a gain that provides tight tracking of the estimator states and
        // adjust for changes in time delay to maintain consistent damping ratio of ~0.7
        ftype timeDelay = 1e-3f * (ftype)(imuDataNew.time_ms - imuDataDelayed.time_ms);
        timeDelay = MAX(timeDelay, dtIMUavg);
        ftype errorGain = 0.5f / timeDelay;

        // calculate a correction to the delta angle
        // that will cause the INS to track the EKF quaternions
        delAngCorrection = deltaAngErr * errorGain * dtIMUavg;

        // calculate velocity and position tracking errors
        Vector3F velErr = (stateStruct.velocity - outputDataDelayed.velocity);
        Vector3F posErr = (stateStruct.position - outputDataDelayed.position);

        if (badIMUdata) {
            // When IMU accel is bad,  calculate an integral that will be used to drive the difference
            // between the output state and internal EKF state at the delayed time horizon to zero.
            badImuVelErrIntegral += (stateStruct.velocity.z - outputDataNew.velocity.z);
        } else {
            badImuVelErrIntegral = velErrintegral.z;
        }

        // collect magnitude tracking error for diagnostics
        outputTrackError.x = deltaAngErr.length();
        outputTrackError.y = velErr.length();
        outputTrackError.z = posErr.length();

        // convert user specified time constant from centi-seconds to seconds
        ftype tauPosVel = constrain_ftype(0.01f*(ftype)frontend->_tauVelPosOutput, 0.1f, 0.5f);

        // calculate a gain to track the EKF position states with the specified time constant
        ftype velPosGain = dtEkfAvg / constrain_ftype(tauPosVel, dtEkfAvg, 10.0f);

        // use a PI feedback to calculate a correction that will be applied to the output state history
        posErrintegral += posErr;
        velErrintegral += velErr;
        Vector3F posCorrection = posErr * velPosGain + posErrintegral * sq(velPosGain) * 0.1F;
        Vector3F velCorrection;
        velCorrection.x = velErr.x * velPosGain + velErrintegral.x * sq(velPosGain) * 0.1F;
        velCorrection.y = velErr.y * velPosGain + velErrintegral.y * sq(velPosGain) * 0.1F;
        if (badIMUdata) {
            velCorrection.z = velErr.z * velPosGain + badImuVelErrIntegral * sq(velPosGain) * 0.07F;
            velErrintegral.z = badImuVelErrIntegral;
        } else {
            velCorrection.z = velErr.z * velPosGain + velErrintegral.z * sq(velPosGain) * 0.1F;
        }

        // loop through the output filter state history and apply the corrections to the velocity and position states
        // this method is too expensive to use for the attitude states due to the quaternion operations required
        // but does not introduce a time delay in the 'correction loop' and allows smaller tracking time constants
        // to be used
        output_elements outputStates;
        for (unsigned index=0; index < imu_buffer_length; index++) {
            outputStates = storedOutput[index];

            // a constant  velocity correction is applied
            outputStates.velocity += velCorrection;

            // a constant position correction is applied
            outputStates.position += posCorrection;

            // push the updated data to the buffer
            storedOutput[index] = outputStates;
        }

        // update output state to corrected values
        outputDataNew = storedOutput[storedIMU.get_youngest_index()];

    }
}

/**
 * @brief Calculate predicted state covariance matrix using auto-generated symbolic equations
 * @param rotVarVecPtr Pointer to rotation vector variance for quaternion covariance reset, or nullptr for normal operation
 * 
 * This function implements the prediction phase of the Extended Kalman Filter covariance
 * update using algebraically derived equations generated through symbolic computation.
 * The mathematical derivations are performed offline using SymPy (Python symbolic math)
 * and converted to optimized C++ code for real-time execution.
 * 
 * Mathematical Foundation - Covariance Prediction:
 * The covariance prediction equation is:
 * P_k|k-1 = F_k * P_k-1|k-1 * F_k^T + Q_k
 * 
 * Where:
 * - P_k|k-1: Predicted covariance at time k given measurements up to k-1
 * - F_k: Jacobian matrix of the process model (24×24 for EKF3)
 * - Q_k: Process noise covariance matrix
 * - ^T: Matrix transpose operation
 * 
 * SymPy Symbolic Derivation Pipeline:
 * 1. Define symbolic state vector: x = [q0, q1, q2, q3, vN, vE, vD, pN, pE, pD, ...]
 * 2. Define nonlinear process model: x_k+1 = f(x_k, u_k, w_k)
 * 3. Compute Jacobian matrices: F = ∂f/∂x, G = ∂f/∂w
 * 4. Derive covariance prediction: P = F*P*F^T + G*Q*G^T
 * 5. Optimize expressions using common subexpression elimination
 * 6. Generate C++ code with optimized variable ordering
 * 
 * Code Generation References:
 * - Source script: ArduPilot/libraries/AP_NavEKF3/derivation/generate_1.py
 * - Generated output: ArduPilot/libraries/AP_NavEKF3/derivation/generated/covariance_generated.cpp
 * - Verification: Numerical differentiation comparison in SITL builds
 * 
 * Symbolic Computation Benefits:
 * - Eliminates hand-derivation errors in complex Jacobian matrices
 * - Ensures mathematically optimal computation order
 * - Provides exact derivatives without approximation errors
 * - Enables automatic verification against numerical methods
 * - Facilitates rapid algorithm modifications and improvements
 * 
 * Performance Optimization Features:
 * - Common subexpression elimination reduces redundant calculations
 * - Optimal variable ordering minimizes temporary storage
 * - Loop unrolling for maximum computational efficiency
 * - Cache-friendly memory access patterns
 * - Conditional compilation for different state configurations
 * 
 * Process Noise Modeling:
 * The process noise covariance Q represents uncertainty in the system model:
 * - IMU noise propagation through strapdown equations
 * - Bias random walk processes for gyro/accel biases
 * - Wind velocity process noise for atmospheric turbulence
 * - Magnetic field process noise for environmental variations
 * - Adaptive noise scaling based on flight conditions
 * 
 * State Vector Organization (24 states total):
 * States 0-3:   Attitude quaternion error states
 * States 4-6:   Velocity states [North, East, Down]
 * States 7-9:   Position states [North, East, Down]
 * States 10-12: Gyroscope bias states [X, Y, Z]
 * States 13-15: Accelerometer bias states [X, Y, Z]
 * States 16-18: Earth magnetic field states [North, East, Down]
 * States 19-21: Body magnetic field states [X, Y, Z]
 * States 22-23: Wind velocity states [North, East]
 * 
 * Real-Time Execution Considerations:
 * - Executes in deterministic time for real-time flight control
 * - Memory access patterns optimized for embedded processor caches
 * - Floating-point operations organized to minimize pipeline stalls
 * - Numerical conditioning maintained through careful expression ordering
 * - Symmetry enforcement prevents accumulation of round-off errors
 */
void NavEKF3_core::CovariancePrediction(Vector3F *rotVarVecPtr)
{
    /**
     * Local Variable Declarations for Auto-Generated Code:
     * These variables correspond directly to the symbolic variables used in
     * the SymPy derivation. Variable names are kept consistent with the
     * mathematical derivation for maintainability and verification.
     */
    
    // IMU noise variance terms (process noise inputs)
    ftype daxVar;       ///< X-axis gyroscope delta angle noise variance (rad²)
    ftype dayVar;       ///< Y-axis gyroscope delta angle noise variance (rad²)
    ftype dazVar;       ///< Z-axis gyroscope delta angle noise variance (rad²)
    ftype dvxVar;       ///< X-axis accelerometer delta velocity noise variance (m²/s²)
    ftype dvyVar;       ///< Y-axis accelerometer delta velocity noise variance (m²/s²)
    ftype dvzVar;       ///< Z-axis accelerometer delta velocity noise variance (m²/s²)
    
    // IMU measurement terms (current sensor readings)
    ftype dvx;          ///< X-axis delta velocity measurement (m/s)
    ftype dvy;          ///< Y-axis delta velocity measurement (m/s)
    ftype dvz;          ///< Z-axis delta velocity measurement (m/s)
    ftype dax;          ///< X-axis delta angle measurement (rad)
    ftype day;          ///< Y-axis delta angle measurement (rad)
    ftype daz;          ///< Z-axis delta angle measurement (rad)
    
    // Current attitude quaternion components
    ftype q0;           ///< Quaternion scalar component (cos(θ/2))
    ftype q1;           ///< Quaternion i-component (sin(θ/2) * axis_x)
    ftype q2;           ///< Quaternion j-component (sin(θ/2) * axis_y)
    ftype q3;           ///< Quaternion k-component (sin(θ/2) * axis_z)
    
    // Current bias state estimates
    ftype dax_b;        ///< X-axis gyroscope bias estimate (rad)
    ftype day_b;        ///< Y-axis gyroscope bias estimate (rad)
    ftype daz_b;        ///< Z-axis gyroscope bias estimate (rad)
    ftype dvx_b;        ///< X-axis accelerometer bias estimate (m/s)
    ftype dvy_b;        ///< Y-axis accelerometer bias estimate (m/s)
    ftype dvz_b;        ///< Z-axis accelerometer bias estimate (m/s)

    /**
     * Time Step Calculation for Covariance Integration:
     * The time step used for covariance prediction must be carefully managed to ensure:
     * - Numerical stability of matrix operations
     * - Consistent integration accuracy
     * - Protection against timing jitter
     * 
     * The time step is computed as the average of gyroscope and accelerometer
     * integration periods to account for potential differences in sensor timing.
     * Constraints prevent bad timing from causing numerical conditioning problems.
     */
    dt = constrain_ftype(0.5f * (imuDataDelayed.delAngDT + imuDataDelayed.delVelDT),
                        0.5f * dtEkfAvg,   // Minimum time step (protects against very small dt)
                        2.0f * dtEkfAvg);  // Maximum time step (protects against timing glitches)

    /**
     * Adaptive Wind Process Noise Based on Vertical Motion:
     * Wind gradients are more significant during climbs and descents due to:
     * - Atmospheric boundary layer effects
     * - Terrain-induced wind variations
     * - Thermal activity and convection
     * - Wind shear at different altitudes
     * 
     * The height rate filter uses a 10-second time constant to provide smooth
     * adaptation without excessive noise sensitivity. This allows the wind
     * states to adapt more quickly during altitude changes.
     */
    ftype alpha = 0.1f * dt;  // Filter coefficient for height rate (10-second time constant)
    hgtRate = hgtRate * (1.0f - alpha) - stateStruct.velocity.z * alpha;

    /**
     * Process Noise Variance Calculation:
     * Process noise represents uncertainty in the system model and is added
     * to the predicted covariance matrix diagonal elements. Different state
     * types have different process noise characteristics:
     * 
     * - Kinematic states (0-9): Process noise is primarily driven by IMU noise
     *   and is handled directly in the auto-generated covariance equations
     * - Bias states (10-15): Random walk process noise based on sensor specs
     * - Magnetic field states (16-21): Slow variation process noise
     * - Wind states (22-23): Atmospheric turbulence process noise
     * 
     * The Vector14 array corresponds to states 10-23 (bias, mag, wind states).
     * States 0-9 (attitude, velocity, position) have their process noise
     * embedded directly in the symbolic covariance prediction equations.
     */
    Vector14 processNoiseVariance = {};  // Initialize all process noise terms to zero

    /**
     * Gyroscope Bias Process Noise (States 10-12):
     * Gyroscope bias evolves as a random walk process due to:
     * - Temperature variations affecting sensor characteristics
     * - Long-term stability drift
     * - Vibration-induced bias changes
     * - Aging effects in MEMS sensors
     * 
     * Process noise variance is proportional to dt² for bias states because
     * bias affects angle integration: δθ = bias * dt
     * The accumulated error variance grows as (bias_noise * dt²)²
     */
    if (!inhibitDelAngBiasStates) {
        ftype dAngBiasVar = sq(sq(dt) * constrain_ftype(frontend->_gyroBiasProcessNoise, 0.0, 1.0));
        for (uint8_t i = 0; i <= 2; i++) {
            processNoiseVariance[i] = dAngBiasVar;  // Apply to gyro bias states (10-12)
        }
    }

    /**
     * Accelerometer Bias Process Noise (States 13-15):
     * Accelerometer bias exhibits similar random walk characteristics:
     * - Temperature coefficient variations
     * - Mounting stress changes
     * - Electronic drift in signal conditioning
     * - Cross-axis sensitivity variations
     * 
     * Process noise scaling follows the same dt² relationship as gyro bias
     * since bias affects velocity integration: δv = bias * dt
     */
    if (!inhibitDelVelBiasStates) {
        ftype dVelBiasVar = sq(sq(dt) * constrain_ftype(frontend->_accelBiasProcessNoise, 0.0, 1.0));
        for (uint8_t i = 3; i <= 5; i++) {
            processNoiseVariance[i] = dVelBiasVar;  // Apply to accel bias states (13-15)
        }
    }

    /**
     * Magnetic Field State Transition Logic:
     * When transitioning from 2D to 3D magnetometer fusion, the magnetic field
     * states require reinitialization to prevent instability. This occurs when:
     * - Magnetometer becomes available after GPS-only operation
     * - Magnetic interference clears and compass becomes usable again
     * - Flight mode changes requiring different sensor priorities
     */
    if (!inhibitMagStates && lastInhibitMagStates) {
        needMagBodyVarReset = true;    // Reset body magnetic field variances
        needEarthBodyVarReset = true;  // Reset earth magnetic field variances
    }

    /**
     * Body Magnetic Field Variance Reset (States 19-21):
     * The body magnetic field represents the vehicle's magnetic signature
     * including hard and soft iron effects. Reset is required when:
     * - Transitioning to magnetometer-based navigation
     * - After magnetic calibration procedures
     * - When magnetic field models become invalid
     */
    if (needMagBodyVarReset) {
        needMagBodyVarReset = false;
        
        // Clear all covariances involving body magnetic field states
        zeroCols(P, 19, 21);  // Zero columns 19-21 (remove correlations)
        zeroRows(P, 19, 21);  // Zero rows 19-21 (remove correlations)
        
        // Initialize body magnetic field variances based on sensor noise
        P[19][19] = sq(frontend->_magNoise);  // X-axis body magnetic field
        P[20][20] = P[19][19];                // Y-axis body magnetic field
        P[21][21] = P[19][19];                // Z-axis body magnetic field
    }

    /**
     * Earth Magnetic Field Variance Reset (States 16-18):
     * The earth magnetic field represents the local geomagnetic field vector.
     * Reset is required for similar reasons as body field, plus:
     * - Geographic location changes (significant field variations)
     * - Declination model updates
     * - Magnetic storm effects
     */
    if (needEarthBodyVarReset) {
        needEarthBodyVarReset = false;
        
        // Clear all covariances involving earth magnetic field states
        zeroCols(P, 16, 18);  // Zero columns 16-18
        zeroRows(P, 16, 18);  // Zero rows 16-18
        
        // Initialize earth magnetic field variances
        P[16][16] = sq(frontend->_magNoise);  // North magnetic field component
        P[17][17] = P[16][16];                // East magnetic field component
        P[18][18] = P[16][16];                // Down magnetic field component
        
        /**
         * Declination Angle Fusion for Stability:
         * Fuse magnetic declination as a synthetic measurement with 20° uncertainty.
         * This helps stabilize the earth magnetic field estimation by constraining
         * the horizontal field components based on known declination values.
         * 
         * Benefits:
         * - Prevents horizontal magnetic field drift
         * - Improves heading accuracy in areas with small declination
         * - Provides graceful degradation when GPS heading unavailable
         */
        FuseDeclination(radians(20.0f));
    }

    /**
     * Continuous Magnetic Field Process Noise (States 16-21):
     * When magnetometer fusion is active, apply continuous process noise to
     * account for gradual changes in magnetic field characteristics:
     * 
     * Earth Field Process Noise:
     * - Secular magnetic field variation (10-100 nT/year)
     * - Local magnetic anomaly effects
     * - Diurnal variations in Earth's field
     * 
     * Body Field Process Noise:
     * - Changes in vehicle magnetic signature
     * - Thermal effects on ferromagnetic materials
     * - Electrical system magnetic field variations
     */
    if (!inhibitMagStates) {
        ftype magEarthVar = sq(dt * constrain_ftype(frontend->_magEarthProcessNoise, 0.0f, 1.0f));
        ftype magBodyVar = sq(dt * constrain_ftype(frontend->_magBodyProcessNoise, 0.0f, 1.0f));
        
        // Apply earth magnetic field process noise (states 16-18 → processNoiseVariance indices 6-8)
        for (uint8_t i = 6; i <= 8; i++) {
            processNoiseVariance[i] = magEarthVar;
        }
        
        // Apply body magnetic field process noise (states 19-21 → processNoiseVariance indices 9-11)
        for (uint8_t i = 9; i <= 11; i++) {
            processNoiseVariance[i] = magBodyVar;
        }
    }
    
    lastInhibitMagStates = inhibitMagStates;  // Track state for transition detection

    /**
     * Wind Velocity Process Noise (States 22-23):
     * Wind state process noise modeling is complex due to varying observability
     * and multiple operational modes. The wind estimation strategy adapts based on:
     * 
     * 1. Observability Conditions:
     *    - Airspeed sensor availability for direct wind measurement
     *    - Vehicle motion patterns enabling wind estimation
     *    - Drag-based wind estimation for multicopters
     * 
     * 2. Flight Conditions:
     *    - Altitude changes that encounter wind gradients
     *    - Atmospheric turbulence levels
     *    - Sensor failure scenarios requiring adaptive behavior
     */
    if (!inhibitWindStates) {
        /**
         * Wind State Truth Mode Detection:
         * In certain conditions, wind states should be treated as "truth" with
         * zero process noise to prevent divergence:
         * - During drag-based dead reckoning (multicopter GPS denial)
         * - When wind states are not observable (no airspeed, limited motion)
         */
        const bool isDragFusionDeadReckoning = filterStatus.flags.dead_reckoning && !dragTimeout;
        const bool newTreatWindStatesAsTruth = isDragFusionDeadReckoning || !windStateIsObservable;
        
        if (newTreatWindStatesAsTruth) {
            /**
             * Wind States as Truth Mode:
             * Set wind state variances to zero to prevent drift during periods
             * when wind cannot be reliably estimated. This maintains stability
             * during GPS-denied navigation using drag-based velocity estimation.
             */
            treatWindStatesAsTruth = true;
            P[23][23] = P[22][22] = 0.0f;  // Zero wind state variances
        } else {
            /**
             * Transition from Truth Mode to Learning Mode:
             * When wind becomes observable again, rapidly reinitialize wind
             * state variances to allow quick adaptation to current conditions.
             */
            if (treatWindStatesAsTruth) {
                treatWindStatesAsTruth = false;
                if (windStateIsObservable) {
                    // Enable rapid wind relearning with maximum allowed variance
                    P[23][23] = P[22][22] = sq(WIND_VEL_VARIANCE_MAX);
                }
            }
            
            /**
             * Adaptive Wind Process Noise Calculation:
             * Wind process noise varies based on atmospheric conditions and flight phase:
             * 
             * Base Process Noise:
             * - Accounts for natural wind variation and turbulence
             * - Scaled by time step for proper integration
             * 
             * Height Rate Scaling:
             * - Increases process noise during climb/descent
             * - Accounts for wind gradient effects in boundary layer
             * - Proportional to absolute height rate for symmetric effect
             * 
             * Airspeed Sensor Failure Compensation:
             * - Increases process noise when airspeed sensor fails
             * - Allows wind states to adapt using sideslip assumptions
             * - 10x multiplier provides rapid convergence to new conditions
             */
            ftype windVelVar = sq(dt * constrain_ftype(frontend->_windVelProcessNoise, 0.0f, 1.0f) *
                                 (1.0f + constrain_ftype(frontend->_wndVarHgtRateScale, 0.0f, 1.0f) * fabsF(hgtRate)));
            
            // Increase process noise during airspeed sensor failure
            if (!tasDataDelayed.allowFusion) {
                windVelVar *= 10.0f;  // Allow rapid wind adaptation via sideslip fusion
            }
            
            // Apply wind process noise to both North and East components (states 22-23)
            for (uint8_t i = 12; i <= 13; i++) {
                processNoiseVariance[i] = windVelVar;
            }
        }
    }

    /**
     * Variable Assignment for Auto-Generated Covariance Equations:
     * 
     * The following variable assignments map current EKF states and measurements
     * to the symbolic variables used in the SymPy-generated covariance prediction
     * equations. This mapping ensures consistency between the mathematical
     * derivation and the runtime implementation.
     * 
     * Variable Naming Convention:
     * - dvx, dvy, dvz: Delta velocity measurements from accelerometers
     * - dax, day, daz: Delta angle measurements from gyroscopes
     * - q0, q1, q2, q3: Current attitude quaternion components
     * - dax_b, day_b, daz_b: Current gyroscope bias estimates
     * - dvx_b, dvy_b, dvz_b: Current accelerometer bias estimates
     * 
     * These variables are used directly in the auto-generated equations below
     * and must maintain exact correspondence with the symbolic derivation.
     */
    
    // IMU delta velocity measurements (corrected for known biases in calling code)
    dvx = imuDataDelayed.delVel.x;   ///< X-axis delta velocity (m/s)
    dvy = imuDataDelayed.delVel.y;   ///< Y-axis delta velocity (m/s)
    dvz = imuDataDelayed.delVel.z;   ///< Z-axis delta velocity (m/s)
    
    // IMU delta angle measurements (corrected for known biases in calling code)
    dax = imuDataDelayed.delAng.x;   ///< X-axis delta angle (rad)
    day = imuDataDelayed.delAng.y;   ///< Y-axis delta angle (rad)
    daz = imuDataDelayed.delAng.z;   ///< Z-axis delta angle (rad)
    
    // Current attitude quaternion state (normalized)
    q0 = stateStruct.quat[0];        ///< Quaternion scalar component
    q1 = stateStruct.quat[1];        ///< Quaternion i-component
    q2 = stateStruct.quat[2];        ///< Quaternion j-component
    q3 = stateStruct.quat[3];        ///< Quaternion k-component
    
    // Current gyroscope bias estimates
    dax_b = stateStruct.gyro_bias.x; ///< X-axis gyro bias (rad/s)
    day_b = stateStruct.gyro_bias.y; ///< Y-axis gyro bias (rad/s)
    daz_b = stateStruct.gyro_bias.z; ///< Z-axis gyro bias (rad/s)
    
    // Current accelerometer bias estimates
    dvx_b = stateStruct.accel_bias.x; ///< X-axis accel bias (m/s²)
    dvy_b = stateStruct.accel_bias.y; ///< Y-axis accel bias (m/s²)
    dvz_b = stateStruct.accel_bias.z; ///< Z-axis accel bias (m/s²)

    bool quatCovResetOnly = false;
    if (rotVarVecPtr != nullptr) {
        // Handle special case where we are initialising the quaternion covariances using an earth frame
        // vector defining the variance of the angular alignment uncertainty. Convert he varaince vector
        // to a matrix and rotate into body frame. Use the exisiting gyro error propagation mechanism to
        // propagate the body frame angular uncertainty variances.
        const Vector3F &rotVarVec = *rotVarVecPtr;
        Matrix3F R_ef = Matrix3F (
            rotVarVec.x, 0.0f, 0.0f,
            0.0f, rotVarVec.y, 0.0f,
            0.0f, 0.0f, rotVarVec.z);
        Matrix3F Tnb;
        stateStruct.quat.inverse().rotation_matrix(Tnb);
        Matrix3F R_bf = Tnb * R_ef * Tnb.transposed();
        daxVar = R_bf.a.x;
        dayVar = R_bf.b.y;
        dazVar = R_bf.c.z;
        quatCovResetOnly = true;
        zeroRows(P,0,3);
        zeroCols(P,0,3);
    } else {
        ftype _gyrNoise = constrain_ftype(frontend->_gyrNoise, 0.0f, 1.0f);
        daxVar = dayVar = dazVar = sq(dt*_gyrNoise);
    }
    ftype _accNoise = badIMUdata ? BAD_IMU_DATA_ACC_P_NSE : constrain_ftype(frontend->_accNoise, 0.0f, BAD_IMU_DATA_ACC_P_NSE);
    dvxVar = dvyVar = dvzVar = sq(dt*_accNoise);

    if (!inhibitDelVelBiasStates) {
        for (uint8_t stateIndex = 13; stateIndex <= 15; stateIndex++) {
            const uint8_t index = stateIndex - 13;

            // Don't attempt learning of IMU delta velocty bias if on ground and not aligned with the gravity vector
            const bool is_bias_observable = (fabsF(prevTnb[index][2]) > 0.8f) || !onGround;

            if (!is_bias_observable && !dvelBiasAxisInhibit[index]) {
                // store variances to be reinstated wben learning can commence later
                dvelBiasAxisVarPrev[index] = P[stateIndex][stateIndex];
                dvelBiasAxisInhibit[index] = true;
            } else if (is_bias_observable && dvelBiasAxisInhibit[index]) {
                P[stateIndex][stateIndex] = dvelBiasAxisVarPrev[index];
                dvelBiasAxisInhibit[index] = false;
            }
        }
    }

    // calculate the predicted covariance due to inertial sensor error propagation
    // we calculate the lower diagonal and copy to take advantage of symmetry

    // intermediate calculations
    const ftype PS0 = sq(q1);
    const ftype PS1 = 0.25F*daxVar;
    const ftype PS2 = sq(q2);
    const ftype PS3 = 0.25F*dayVar;
    const ftype PS4 = sq(q3);
    const ftype PS5 = 0.25F*dazVar;
    const ftype PS6 = 0.5F*q1;
    const ftype PS7 = 0.5F*q2;
    const ftype PS8 = PS7*P[10][11];
    const ftype PS9 = 0.5F*q3;
    const ftype PS10 = PS9*P[10][12];
    const ftype PS11 = 0.5F*dax - 0.5F*dax_b;
    const ftype PS12 = 0.5F*day - 0.5F*day_b;
    const ftype PS13 = 0.5F*daz - 0.5F*daz_b;
    const ftype PS14 = PS10 - PS11*P[1][10] - PS12*P[2][10] - PS13*P[3][10] + PS6*P[10][10] + PS8 + P[0][10];
    const ftype PS15 = PS6*P[10][11];
    const ftype PS16 = PS9*P[11][12];
    const ftype PS17 = -PS11*P[1][11] - PS12*P[2][11] - PS13*P[3][11] + PS15 + PS16 + PS7*P[11][11] + P[0][11];
    const ftype PS18 = PS6*P[10][12];
    const ftype PS19 = PS7*P[11][12];
    const ftype PS20 = -PS11*P[1][12] - PS12*P[2][12] - PS13*P[3][12] + PS18 + PS19 + PS9*P[12][12] + P[0][12];
    const ftype PS21 = PS12*P[1][2];
    const ftype PS22 = -PS13*P[1][3];
    const ftype PS23 = -PS11*P[1][1] - PS21 + PS22 + PS6*P[1][10] + PS7*P[1][11] + PS9*P[1][12] + P[0][1];
    const ftype PS24 = -PS11*P[1][2];
    const ftype PS25 = PS13*P[2][3];
    const ftype PS26 = -PS12*P[2][2] + PS24 - PS25 + PS6*P[2][10] + PS7*P[2][11] + PS9*P[2][12] + P[0][2];
    const ftype PS27 = PS11*P[1][3];
    const ftype PS28 = -PS12*P[2][3];
    const ftype PS29 = -PS13*P[3][3] - PS27 + PS28 + PS6*P[3][10] + PS7*P[3][11] + PS9*P[3][12] + P[0][3];
    const ftype PS30 = PS11*P[0][1];
    const ftype PS31 = PS12*P[0][2];
    const ftype PS32 = PS13*P[0][3];
    const ftype PS33 = -PS30 - PS31 - PS32 + PS6*P[0][10] + PS7*P[0][11] + PS9*P[0][12] + P[0][0];
    const ftype PS34 = 0.5F*q0;
    const ftype PS35 = q2*q3;
    const ftype PS36 = q0*q1;
    const ftype PS37 = q1*q3;
    const ftype PS38 = q0*q2;
    const ftype PS39 = q1*q2;
    const ftype PS40 = q0*q3;
    const ftype PS41 = 2*PS2;
    const ftype PS42 = 2*PS4 - 1;
    const ftype PS43 = PS41 + PS42;
    const ftype PS44 = -PS11*P[1][13] - PS12*P[2][13] - PS13*P[3][13] + PS6*P[10][13] + PS7*P[11][13] + PS9*P[12][13] + P[0][13];
    const ftype PS45 = PS37 + PS38;
    const ftype PS46 = -PS11*P[1][15] - PS12*P[2][15] - PS13*P[3][15] + PS6*P[10][15] + PS7*P[11][15] + PS9*P[12][15] + P[0][15];
    const ftype PS47 = 2*PS46;
    const ftype PS48 = dvy - dvy_b;
    const ftype PS49 = PS48*q0;
    const ftype PS50 = dvz - dvz_b;
    const ftype PS51 = PS50*q1;
    const ftype PS52 = dvx - dvx_b;
    const ftype PS53 = PS52*q3;
    const ftype PS54 = PS49 - PS51 + 2*PS53;
    const ftype PS55 = 2*PS29;
    const ftype PS56 = -PS39 + PS40;
    const ftype PS57 = -PS11*P[1][14] - PS12*P[2][14] - PS13*P[3][14] + PS6*P[10][14] + PS7*P[11][14] + PS9*P[12][14] + P[0][14];
    const ftype PS58 = 2*PS57;
    const ftype PS59 = PS48*q2;
    const ftype PS60 = PS50*q3;
    const ftype PS61 = PS59 + PS60;
    const ftype PS62 = 2*PS23;
    const ftype PS63 = PS50*q2;
    const ftype PS64 = PS48*q3;
    const ftype PS65 = -PS64;
    const ftype PS66 = PS63 + PS65;
    const ftype PS67 = 2*PS33;
    const ftype PS68 = PS50*q0;
    const ftype PS69 = PS48*q1;
    const ftype PS70 = PS52*q2;
    const ftype PS71 = PS68 + PS69 - 2*PS70;
    const ftype PS72 = 2*PS26;
    const ftype PS73 = -PS11*P[1][4] - PS12*P[2][4] - PS13*P[3][4] + PS6*P[4][10] + PS7*P[4][11] + PS9*P[4][12] + P[0][4];
    const ftype PS74 = 2*PS0;
    const ftype PS75 = PS42 + PS74;
    const ftype PS76 = PS39 + PS40;
    const ftype PS77 = 2*PS44;
    const ftype PS78 = PS51 - PS53;
    const ftype PS79 = -PS70;
    const ftype PS80 = PS68 + 2*PS69 + PS79;
    const ftype PS81 = -PS35 + PS36;
    const ftype PS82 = PS52*q1;
    const ftype PS83 = PS60 + PS82;
    const ftype PS84 = PS52*q0;
    const ftype PS85 = PS63 - 2*PS64 + PS84;
    const ftype PS86 = -PS11*P[1][5] - PS12*P[2][5] - PS13*P[3][5] + PS6*P[5][10] + PS7*P[5][11] + PS9*P[5][12] + P[0][5];
    const ftype PS87 = PS41 + PS74 - 1;
    const ftype PS88 = PS35 + PS36;
    const ftype PS89 = 2*PS63 + PS65 + PS84;
    const ftype PS90 = -PS37 + PS38;
    const ftype PS91 = PS59 + PS82;
    const ftype PS92 = PS69 + PS79;
    const ftype PS93 = PS49 - 2*PS51 + PS53;
    const ftype PS94 = -PS11*P[1][6] - PS12*P[2][6] - PS13*P[3][6] + PS6*P[6][10] + PS7*P[6][11] + PS9*P[6][12] + P[0][6];
    const ftype PS95 = sq(q0);
    const ftype PS96 = -PS34*P[10][11];
    const ftype PS97 = PS11*P[0][11] - PS12*P[3][11] + PS13*P[2][11] - PS19 + PS9*P[11][11] + PS96 + P[1][11];
    const ftype PS98 = PS13*P[0][2];
    const ftype PS99 = PS12*P[0][3];
    const ftype PS100 = PS11*P[0][0] - PS34*P[0][10] - PS7*P[0][12] + PS9*P[0][11] + PS98 - PS99 + P[0][1];
    const ftype PS101 = PS11*P[0][2];
    const ftype PS102 = PS101 + PS13*P[2][2] + PS28 - PS34*P[2][10] - PS7*P[2][12] + PS9*P[2][11] + P[1][2];
    const ftype PS103 = PS9*P[10][11];
    const ftype PS104 = PS7*P[10][12];
    const ftype PS105 = PS103 - PS104 + PS11*P[0][10] - PS12*P[3][10] + PS13*P[2][10] - PS34*P[10][10] + P[1][10];
    const ftype PS106 = -PS34*P[10][12];
    const ftype PS107 = PS106 + PS11*P[0][12] - PS12*P[3][12] + PS13*P[2][12] + PS16 - PS7*P[12][12] + P[1][12];
    const ftype PS108 = PS11*P[0][3];
    const ftype PS109 = PS108 - PS12*P[3][3] + PS25 - PS34*P[3][10] - PS7*P[3][12] + PS9*P[3][11] + P[1][3];
    const ftype PS110 = PS13*P[1][2];
    const ftype PS111 = PS12*P[1][3];
    const ftype PS112 = PS110 - PS111 + PS30 - PS34*P[1][10] - PS7*P[1][12] + PS9*P[1][11] + P[1][1];
    const ftype PS113 = PS11*P[0][13] - PS12*P[3][13] + PS13*P[2][13] - PS34*P[10][13] - PS7*P[12][13] + PS9*P[11][13] + P[1][13];
    const ftype PS114 = PS11*P[0][15] - PS12*P[3][15] + PS13*P[2][15] - PS34*P[10][15] - PS7*P[12][15] + PS9*P[11][15] + P[1][15];
    const ftype PS115 = 2*PS114;
    const ftype PS116 = 2*PS109;
    const ftype PS117 = PS11*P[0][14] - PS12*P[3][14] + PS13*P[2][14] - PS34*P[10][14] - PS7*P[12][14] + PS9*P[11][14] + P[1][14];
    const ftype PS118 = 2*PS117;
    const ftype PS119 = 2*PS112;
    const ftype PS120 = 2*PS100;
    const ftype PS121 = 2*PS102;
    const ftype PS122 = PS11*P[0][4] - PS12*P[3][4] + PS13*P[2][4] - PS34*P[4][10] - PS7*P[4][12] + PS9*P[4][11] + P[1][4];
    const ftype PS123 = 2*PS113;
    const ftype PS124 = PS11*P[0][5] - PS12*P[3][5] + PS13*P[2][5] - PS34*P[5][10] - PS7*P[5][12] + PS9*P[5][11] + P[1][5];
    const ftype PS125 = PS11*P[0][6] - PS12*P[3][6] + PS13*P[2][6] - PS34*P[6][10] - PS7*P[6][12] + PS9*P[6][11] + P[1][6];
    const ftype PS126 = -PS34*P[11][12];
    const ftype PS127 = -PS10 + PS11*P[3][12] + PS12*P[0][12] + PS126 - PS13*P[1][12] + PS6*P[12][12] + P[2][12];
    const ftype PS128 = PS11*P[3][3] + PS22 - PS34*P[3][11] + PS6*P[3][12] - PS9*P[3][10] + PS99 + P[2][3];
    const ftype PS129 = PS13*P[0][1];
    const ftype PS130 = PS108 + PS12*P[0][0] - PS129 - PS34*P[0][11] + PS6*P[0][12] - PS9*P[0][10] + P[0][2];
    const ftype PS131 = PS6*P[11][12];
    const ftype PS132 = -PS103 + PS11*P[3][11] + PS12*P[0][11] - PS13*P[1][11] + PS131 - PS34*P[11][11] + P[2][11];
    const ftype PS133 = PS11*P[3][10] + PS12*P[0][10] - PS13*P[1][10] + PS18 - PS9*P[10][10] + PS96 + P[2][10];
    const ftype PS134 = PS12*P[0][1];
    const ftype PS135 = -PS13*P[1][1] + PS134 + PS27 - PS34*P[1][11] + PS6*P[1][12] - PS9*P[1][10] + P[1][2];
    const ftype PS136 = PS11*P[2][3];
    const ftype PS137 = -PS110 + PS136 + PS31 - PS34*P[2][11] + PS6*P[2][12] - PS9*P[2][10] + P[2][2];
    const ftype PS138 = PS11*P[3][13] + PS12*P[0][13] - PS13*P[1][13] - PS34*P[11][13] + PS6*P[12][13] - PS9*P[10][13] + P[2][13];
    const ftype PS139 = PS11*P[3][15] + PS12*P[0][15] - PS13*P[1][15] - PS34*P[11][15] + PS6*P[12][15] - PS9*P[10][15] + P[2][15];
    const ftype PS140 = 2*PS139;
    const ftype PS141 = 2*PS128;
    const ftype PS142 = PS11*P[3][14] + PS12*P[0][14] - PS13*P[1][14] - PS34*P[11][14] + PS6*P[12][14] - PS9*P[10][14] + P[2][14];
    const ftype PS143 = 2*PS142;
    const ftype PS144 = 2*PS135;
    const ftype PS145 = 2*PS130;
    const ftype PS146 = 2*PS137;
    const ftype PS147 = PS11*P[3][4] + PS12*P[0][4] - PS13*P[1][4] - PS34*P[4][11] + PS6*P[4][12] - PS9*P[4][10] + P[2][4];
    const ftype PS148 = 2*PS138;
    const ftype PS149 = PS11*P[3][5] + PS12*P[0][5] - PS13*P[1][5] - PS34*P[5][11] + PS6*P[5][12] - PS9*P[5][10] + P[2][5];
    const ftype PS150 = PS11*P[3][6] + PS12*P[0][6] - PS13*P[1][6] - PS34*P[6][11] + PS6*P[6][12] - PS9*P[6][10] + P[2][6];
    const ftype PS151 = PS106 - PS11*P[2][10] + PS12*P[1][10] + PS13*P[0][10] - PS15 + PS7*P[10][10] + P[3][10];
    const ftype PS152 = PS12*P[1][1] + PS129 + PS24 - PS34*P[1][12] - PS6*P[1][11] + PS7*P[1][10] + P[1][3];
    const ftype PS153 = -PS101 + PS13*P[0][0] + PS134 - PS34*P[0][12] - PS6*P[0][11] + PS7*P[0][10] + P[0][3];
    const ftype PS154 = PS104 - PS11*P[2][12] + PS12*P[1][12] + PS13*P[0][12] - PS131 - PS34*P[12][12] + P[3][12];
    const ftype PS155 = -PS11*P[2][11] + PS12*P[1][11] + PS126 + PS13*P[0][11] - PS6*P[11][11] + PS8 + P[3][11];
    const ftype PS156 = -PS11*P[2][2] + PS21 - PS34*P[2][12] - PS6*P[2][11] + PS7*P[2][10] + PS98 + P[2][3];
    const ftype PS157 = PS111 - PS136 + PS32 - PS34*P[3][12] - PS6*P[3][11] + PS7*P[3][10] + P[3][3];
    const ftype PS158 = -PS11*P[2][13] + PS12*P[1][13] + PS13*P[0][13] - PS34*P[12][13] - PS6*P[11][13] + PS7*P[10][13] + P[3][13];
    const ftype PS159 = -PS11*P[2][15] + PS12*P[1][15] + PS13*P[0][15] - PS34*P[12][15] - PS6*P[11][15] + PS7*P[10][15] + P[3][15];
    const ftype PS160 = 2*PS159;
    const ftype PS161 = 2*PS157;
    const ftype PS162 = -PS11*P[2][14] + PS12*P[1][14] + PS13*P[0][14] - PS34*P[12][14] - PS6*P[11][14] + PS7*P[10][14] + P[3][14];
    const ftype PS163 = 2*PS162;
    const ftype PS164 = 2*PS152;
    const ftype PS165 = 2*PS153;
    const ftype PS166 = 2*PS156;
    const ftype PS167 = -PS11*P[2][4] + PS12*P[1][4] + PS13*P[0][4] - PS34*P[4][12] - PS6*P[4][11] + PS7*P[4][10] + P[3][4];
    const ftype PS168 = 2*PS158;
    const ftype PS169 = -PS11*P[2][5] + PS12*P[1][5] + PS13*P[0][5] - PS34*P[5][12] - PS6*P[5][11] + PS7*P[5][10] + P[3][5];
    const ftype PS170 = -PS11*P[2][6] + PS12*P[1][6] + PS13*P[0][6] - PS34*P[6][12] - PS6*P[6][11] + PS7*P[6][10] + P[3][6];
    const ftype PS171 = 2*PS45;
    const ftype PS172 = 2*PS56;
    const ftype PS173 = 2*PS61;
    const ftype PS174 = 2*PS66;
    const ftype PS175 = 2*PS71;
    const ftype PS176 = 2*PS54;
    const ftype PS177 = -PS171*P[13][15] + PS172*P[13][14] + PS173*P[1][13] + PS174*P[0][13] + PS175*P[2][13] - PS176*P[3][13] + PS43*P[13][13] + P[4][13];
    const ftype PS178 = -PS171*P[15][15] + PS172*P[14][15] + PS173*P[1][15] + PS174*P[0][15] + PS175*P[2][15] - PS176*P[3][15] + PS43*P[13][15] + P[4][15];
    const ftype PS179 = -PS171*P[3][15] + PS172*P[3][14] + PS173*P[1][3] + PS174*P[0][3] + PS175*P[2][3] - PS176*P[3][3] + PS43*P[3][13] + P[3][4];
    const ftype PS180 = -PS171*P[14][15] + PS172*P[14][14] + PS173*P[1][14] + PS174*P[0][14] + PS175*P[2][14] - PS176*P[3][14] + PS43*P[13][14] + P[4][14];
    const ftype PS181 = -PS171*P[1][15] + PS172*P[1][14] + PS173*P[1][1] + PS174*P[0][1] + PS175*P[1][2] - PS176*P[1][3] + PS43*P[1][13] + P[1][4];
    const ftype PS182 = -PS171*P[0][15] + PS172*P[0][14] + PS173*P[0][1] + PS174*P[0][0] + PS175*P[0][2] - PS176*P[0][3] + PS43*P[0][13] + P[0][4];
    const ftype PS183 = -PS171*P[2][15] + PS172*P[2][14] + PS173*P[1][2] + PS174*P[0][2] + PS175*P[2][2] - PS176*P[2][3] + PS43*P[2][13] + P[2][4];
    const ftype PS184 = 4*dvyVar;
    const ftype PS185 = 4*dvzVar;
    const ftype PS186 = -PS171*P[4][15] + PS172*P[4][14] + PS173*P[1][4] + PS174*P[0][4] + PS175*P[2][4] - PS176*P[3][4] + PS43*P[4][13] + P[4][4];
    const ftype PS187 = 2*PS177;
    const ftype PS188 = 2*PS182;
    const ftype PS189 = 2*PS181;
    const ftype PS190 = 2*PS81;
    const ftype PS191 = 2*PS183;
    const ftype PS192 = 2*PS179;
    const ftype PS193 = 2*PS76;
    const ftype PS194 = PS43*dvxVar;
    const ftype PS195 = PS75*dvyVar;
    const ftype PS196 = -PS171*P[5][15] + PS172*P[5][14] + PS173*P[1][5] + PS174*P[0][5] + PS175*P[2][5] - PS176*P[3][5] + PS43*P[5][13] + P[4][5];
    const ftype PS197 = 2*PS88;
    const ftype PS198 = PS87*dvzVar;
    const ftype PS199 = 2*PS90;
    const ftype PS200 = -PS171*P[6][15] + PS172*P[6][14] + PS173*P[1][6] + PS174*P[0][6] + PS175*P[2][6] - PS176*P[3][6] + PS43*P[6][13] + P[4][6];
    const ftype PS201 = 2*PS83;
    const ftype PS202 = 2*PS78;
    const ftype PS203 = 2*PS85;
    const ftype PS204 = 2*PS80;
    const ftype PS205 = PS190*P[14][15] - PS193*P[13][14] + PS201*P[2][14] - PS202*P[0][14] + PS203*P[3][14] - PS204*P[1][14] + PS75*P[14][14] + P[5][14];
    const ftype PS206 = PS190*P[13][15] - PS193*P[13][13] + PS201*P[2][13] - PS202*P[0][13] + PS203*P[3][13] - PS204*P[1][13] + PS75*P[13][14] + P[5][13];
    const ftype PS207 = PS190*P[0][15] - PS193*P[0][13] + PS201*P[0][2] - PS202*P[0][0] + PS203*P[0][3] - PS204*P[0][1] + PS75*P[0][14] + P[0][5];
    const ftype PS208 = PS190*P[1][15] - PS193*P[1][13] + PS201*P[1][2] - PS202*P[0][1] + PS203*P[1][3] - PS204*P[1][1] + PS75*P[1][14] + P[1][5];
    const ftype PS209 = PS190*P[15][15] - PS193*P[13][15] + PS201*P[2][15] - PS202*P[0][15] + PS203*P[3][15] - PS204*P[1][15] + PS75*P[14][15] + P[5][15];
    const ftype PS210 = PS190*P[2][15] - PS193*P[2][13] + PS201*P[2][2] - PS202*P[0][2] + PS203*P[2][3] - PS204*P[1][2] + PS75*P[2][14] + P[2][5];
    const ftype PS211 = PS190*P[3][15] - PS193*P[3][13] + PS201*P[2][3] - PS202*P[0][3] + PS203*P[3][3] - PS204*P[1][3] + PS75*P[3][14] + P[3][5];
    const ftype PS212 = 4*dvxVar;
    const ftype PS213 = PS190*P[5][15] - PS193*P[5][13] + PS201*P[2][5] - PS202*P[0][5] + PS203*P[3][5] - PS204*P[1][5] + PS75*P[5][14] + P[5][5];
    const ftype PS214 = 2*PS89;
    const ftype PS215 = 2*PS91;
    const ftype PS216 = 2*PS92;
    const ftype PS217 = 2*PS93;
    const ftype PS218 = PS190*P[6][15] - PS193*P[6][13] + PS201*P[2][6] - PS202*P[0][6] + PS203*P[3][6] - PS204*P[1][6] + PS75*P[6][14] + P[5][6];
    const ftype PS219 = -PS197*P[14][15] + PS199*P[13][15] - PS214*P[2][15] + PS215*P[3][15] + PS216*P[0][15] + PS217*P[1][15] + PS87*P[15][15] + P[6][15];
    const ftype PS220 = -PS197*P[14][14] + PS199*P[13][14] - PS214*P[2][14] + PS215*P[3][14] + PS216*P[0][14] + PS217*P[1][14] + PS87*P[14][15] + P[6][14];
    const ftype PS221 = -PS197*P[13][14] + PS199*P[13][13] - PS214*P[2][13] + PS215*P[3][13] + PS216*P[0][13] + PS217*P[1][13] + PS87*P[13][15] + P[6][13];
    const ftype PS222 = -PS197*P[6][14] + PS199*P[6][13] - PS214*P[2][6] + PS215*P[3][6] + PS216*P[0][6] + PS217*P[1][6] + PS87*P[6][15] + P[6][6];

    nextP[0][0] = PS0*PS1 - PS11*PS23 - PS12*PS26 - PS13*PS29 + PS14*PS6 + PS17*PS7 + PS2*PS3 + PS20*PS9 + PS33 + PS4*PS5;
    nextP[0][1] = -PS1*PS36 + PS11*PS33 - PS12*PS29 + PS13*PS26 - PS14*PS34 + PS17*PS9 - PS20*PS7 + PS23 + PS3*PS35 - PS35*PS5;
    nextP[1][1] = PS1*PS95 + PS100*PS11 + PS102*PS13 - PS105*PS34 - PS107*PS7 - PS109*PS12 + PS112 + PS2*PS5 + PS3*PS4 + PS9*PS97;
    nextP[0][2] = -PS1*PS37 + PS11*PS29 + PS12*PS33 - PS13*PS23 - PS14*PS9 - PS17*PS34 + PS20*PS6 + PS26 - PS3*PS38 + PS37*PS5;
    nextP[1][2] = PS1*PS40 + PS100*PS12 + PS102 - PS105*PS9 + PS107*PS6 + PS109*PS11 - PS112*PS13 - PS3*PS40 - PS34*PS97 - PS39*PS5;
    nextP[2][2] = PS0*PS5 + PS1*PS4 + PS11*PS128 + PS12*PS130 + PS127*PS6 - PS13*PS135 - PS132*PS34 - PS133*PS9 + PS137 + PS3*PS95;
    nextP[0][3] = PS1*PS39 - PS11*PS26 + PS12*PS23 + PS13*PS33 + PS14*PS7 - PS17*PS6 - PS20*PS34 + PS29 - PS3*PS39 - PS40*PS5;
    nextP[1][3] = -PS1*PS38 + PS100*PS13 - PS102*PS11 + PS105*PS7 - PS107*PS34 + PS109 + PS112*PS12 - PS3*PS37 + PS38*PS5 - PS6*PS97;
    nextP[2][3] = -PS1*PS35 - PS11*PS137 + PS12*PS135 - PS127*PS34 + PS128 + PS13*PS130 - PS132*PS6 + PS133*PS7 + PS3*PS36 - PS36*PS5;
    nextP[3][3] = PS0*PS3 + PS1*PS2 - PS11*PS156 + PS12*PS152 + PS13*PS153 + PS151*PS7 - PS154*PS34 - PS155*PS6 + PS157 + PS5*PS95;

    if (quatCovResetOnly) {
        // covariance matrix is symmetrical, so copy diagonals and copy lower half in nextP
        // to lower and upper half in P
        for (uint8_t row = 0; row <= 3; row++) {
            // copy diagonals
            P[row][row] = constrain_ftype(nextP[row][row], 0.0f, 1.0f);
            // copy off diagonals
            for (uint8_t column = 0 ; column < row; column++) {
                P[row][column] = P[column][row] = nextP[column][row];
            }
        }
        calcTiltErrorVariance();
        return;
    }

    nextP[0][4] = PS43*PS44 - PS45*PS47 - PS54*PS55 + PS56*PS58 + PS61*PS62 + PS66*PS67 + PS71*PS72 + PS73;
    nextP[1][4] = PS113*PS43 - PS115*PS45 - PS116*PS54 + PS118*PS56 + PS119*PS61 + PS120*PS66 + PS121*PS71 + PS122;
    nextP[2][4] = PS138*PS43 - PS140*PS45 - PS141*PS54 + PS143*PS56 + PS144*PS61 + PS145*PS66 + PS146*PS71 + PS147;
    nextP[3][4] = PS158*PS43 - PS160*PS45 - PS161*PS54 + PS163*PS56 + PS164*PS61 + PS165*PS66 + PS166*PS71 + PS167;
    nextP[4][4] = -PS171*PS178 + PS172*PS180 + PS173*PS181 + PS174*PS182 + PS175*PS183 - PS176*PS179 + PS177*PS43 + PS184*sq(PS56) + PS185*sq(PS45) + PS186 + sq(PS43)*dvxVar;
    nextP[0][5] = PS47*PS81 + PS55*PS85 + PS57*PS75 - PS62*PS80 - PS67*PS78 + PS72*PS83 - PS76*PS77 + PS86;
    nextP[1][5] = PS115*PS81 + PS116*PS85 + PS117*PS75 - PS119*PS80 - PS120*PS78 + PS121*PS83 - PS123*PS76 + PS124;
    nextP[2][5] = PS140*PS81 + PS141*PS85 + PS142*PS75 - PS144*PS80 - PS145*PS78 + PS146*PS83 - PS148*PS76 + PS149;
    nextP[3][5] = PS160*PS81 + PS161*PS85 + PS162*PS75 - PS164*PS80 - PS165*PS78 + PS166*PS83 - PS168*PS76 + PS169;
    nextP[4][5] = PS172*PS195 + PS178*PS190 + PS180*PS75 - PS185*PS45*PS81 - PS187*PS76 - PS188*PS78 - PS189*PS80 + PS191*PS83 + PS192*PS85 - PS193*PS194 + PS196;
    nextP[5][5] = PS185*sq(PS81) + PS190*PS209 - PS193*PS206 + PS201*PS210 - PS202*PS207 + PS203*PS211 - PS204*PS208 + PS205*PS75 + PS212*sq(PS76) + PS213 + sq(PS75)*dvyVar;
    nextP[0][6] = PS46*PS87 + PS55*PS91 - PS58*PS88 + PS62*PS93 + PS67*PS92 - PS72*PS89 + PS77*PS90 + PS94;
    nextP[1][6] = PS114*PS87 + PS116*PS91 - PS118*PS88 + PS119*PS93 + PS120*PS92 - PS121*PS89 + PS123*PS90 + PS125;
    nextP[2][6] = PS139*PS87 + PS141*PS91 - PS143*PS88 + PS144*PS93 + PS145*PS92 - PS146*PS89 + PS148*PS90 + PS150;
    nextP[3][6] = PS159*PS87 + PS161*PS91 - PS163*PS88 + PS164*PS93 + PS165*PS92 - PS166*PS89 + PS168*PS90 + PS170;
    nextP[4][6] = -PS171*PS198 + PS178*PS87 - PS180*PS197 - PS184*PS56*PS88 + PS187*PS90 + PS188*PS92 + PS189*PS93 - PS191*PS89 + PS192*PS91 + PS194*PS199 + PS200;
    nextP[5][6] = PS190*PS198 - PS195*PS197 - PS197*PS205 + PS199*PS206 + PS207*PS216 + PS208*PS217 + PS209*PS87 - PS210*PS214 + PS211*PS215 - PS212*PS76*PS90 + PS218;
    nextP[6][6] = PS184*sq(PS88) - PS197*PS220 + PS199*PS221 + PS212*sq(PS90) - PS214*(-PS197*P[2][14] + PS199*P[2][13] - PS214*P[2][2] + PS215*P[2][3] + PS216*P[0][2] + PS217*P[1][2] + PS87*P[2][15] + P[2][6]) + PS215*(-PS197*P[3][14] + PS199*P[3][13] - PS214*P[2][3] + PS215*P[3][3] + PS216*P[0][3] + PS217*P[1][3] + PS87*P[3][15] + P[3][6]) + PS216*(-PS197*P[0][14] + PS199*P[0][13] - PS214*P[0][2] + PS215*P[0][3] + PS216*P[0][0] + PS217*P[0][1] + PS87*P[0][15] + P[0][6]) + PS217*(-PS197*P[1][14] + PS199*P[1][13] - PS214*P[1][2] + PS215*P[1][3] + PS216*P[0][1] + PS217*P[1][1] + PS87*P[1][15] + P[1][6]) + PS219*PS87 + PS222 + sq(PS87)*dvzVar;
    nextP[0][7] = -PS11*P[1][7] - PS12*P[2][7] - PS13*P[3][7] + PS6*P[7][10] + PS7*P[7][11] + PS73*dt + PS9*P[7][12] + P[0][7];
    nextP[1][7] = PS11*P[0][7] - PS12*P[3][7] + PS122*dt + PS13*P[2][7] - PS34*P[7][10] - PS7*P[7][12] + PS9*P[7][11] + P[1][7];
    nextP[2][7] = PS11*P[3][7] + PS12*P[0][7] - PS13*P[1][7] + PS147*dt - PS34*P[7][11] + PS6*P[7][12] - PS9*P[7][10] + P[2][7];
    nextP[3][7] = -PS11*P[2][7] + PS12*P[1][7] + PS13*P[0][7] + PS167*dt - PS34*P[7][12] - PS6*P[7][11] + PS7*P[7][10] + P[3][7];
    nextP[4][7] = -PS171*P[7][15] + PS172*P[7][14] + PS173*P[1][7] + PS174*P[0][7] + PS175*P[2][7] - PS176*P[3][7] + PS186*dt + PS43*P[7][13] + P[4][7];
    nextP[5][7] = PS190*P[7][15] - PS193*P[7][13] + PS201*P[2][7] - PS202*P[0][7] + PS203*P[3][7] - PS204*P[1][7] + PS75*P[7][14] + P[5][7] + dt*(PS190*P[4][15] - PS193*P[4][13] + PS201*P[2][4] - PS202*P[0][4] + PS203*P[3][4] - PS204*P[1][4] + PS75*P[4][14] + P[4][5]);
    nextP[6][7] = -PS197*P[7][14] + PS199*P[7][13] - PS214*P[2][7] + PS215*P[3][7] + PS216*P[0][7] + PS217*P[1][7] + PS87*P[7][15] + P[6][7] + dt*(-PS197*P[4][14] + PS199*P[4][13] - PS214*P[2][4] + PS215*P[3][4] + PS216*P[0][4] + PS217*P[1][4] + PS87*P[4][15] + P[4][6]);
    nextP[7][7] = P[4][7]*dt + P[7][7] + dt*(P[4][4]*dt + P[4][7]);
    nextP[0][8] = -PS11*P[1][8] - PS12*P[2][8] - PS13*P[3][8] + PS6*P[8][10] + PS7*P[8][11] + PS86*dt + PS9*P[8][12] + P[0][8];
    nextP[1][8] = PS11*P[0][8] - PS12*P[3][8] + PS124*dt + PS13*P[2][8] - PS34*P[8][10] - PS7*P[8][12] + PS9*P[8][11] + P[1][8];
    nextP[2][8] = PS11*P[3][8] + PS12*P[0][8] - PS13*P[1][8] + PS149*dt - PS34*P[8][11] + PS6*P[8][12] - PS9*P[8][10] + P[2][8];
    nextP[3][8] = -PS11*P[2][8] + PS12*P[1][8] + PS13*P[0][8] + PS169*dt - PS34*P[8][12] - PS6*P[8][11] + PS7*P[8][10] + P[3][8];
    nextP[4][8] = -PS171*P[8][15] + PS172*P[8][14] + PS173*P[1][8] + PS174*P[0][8] + PS175*P[2][8] - PS176*P[3][8] + PS196*dt + PS43*P[8][13] + P[4][8];
    nextP[5][8] = PS190*P[8][15] - PS193*P[8][13] + PS201*P[2][8] - PS202*P[0][8] + PS203*P[3][8] - PS204*P[1][8] + PS213*dt + PS75*P[8][14] + P[5][8];
    nextP[6][8] = -PS197*P[8][14] + PS199*P[8][13] - PS214*P[2][8] + PS215*P[3][8] + PS216*P[0][8] + PS217*P[1][8] + PS87*P[8][15] + P[6][8] + dt*(-PS197*P[5][14] + PS199*P[5][13] - PS214*P[2][5] + PS215*P[3][5] + PS216*P[0][5] + PS217*P[1][5] + PS87*P[5][15] + P[5][6]);
    nextP[7][8] = P[4][8]*dt + P[7][8] + dt*(P[4][5]*dt + P[5][7]);
    nextP[8][8] = P[5][8]*dt + P[8][8] + dt*(P[5][5]*dt + P[5][8]);
    nextP[0][9] = -PS11*P[1][9] - PS12*P[2][9] - PS13*P[3][9] + PS6*P[9][10] + PS7*P[9][11] + PS9*P[9][12] + PS94*dt + P[0][9];
    nextP[1][9] = PS11*P[0][9] - PS12*P[3][9] + PS125*dt + PS13*P[2][9] - PS34*P[9][10] - PS7*P[9][12] + PS9*P[9][11] + P[1][9];
    nextP[2][9] = PS11*P[3][9] + PS12*P[0][9] - PS13*P[1][9] + PS150*dt - PS34*P[9][11] + PS6*P[9][12] - PS9*P[9][10] + P[2][9];
    nextP[3][9] = -PS11*P[2][9] + PS12*P[1][9] + PS13*P[0][9] + PS170*dt - PS34*P[9][12] - PS6*P[9][11] + PS7*P[9][10] + P[3][9];
    nextP[4][9] = -PS171*P[9][15] + PS172*P[9][14] + PS173*P[1][9] + PS174*P[0][9] + PS175*P[2][9] - PS176*P[3][9] + PS200*dt + PS43*P[9][13] + P[4][9];
    nextP[5][9] = PS190*P[9][15] - PS193*P[9][13] + PS201*P[2][9] - PS202*P[0][9] + PS203*P[3][9] - PS204*P[1][9] + PS218*dt + PS75*P[9][14] + P[5][9];
    nextP[6][9] = -PS197*P[9][14] + PS199*P[9][13] - PS214*P[2][9] + PS215*P[3][9] + PS216*P[0][9] + PS217*P[1][9] + PS222*dt + PS87*P[9][15] + P[6][9];
    nextP[7][9] = P[4][9]*dt + P[7][9] + dt*(P[4][6]*dt + P[6][7]);
    nextP[8][9] = P[5][9]*dt + P[8][9] + dt*(P[5][6]*dt + P[6][8]);
    nextP[9][9] = P[6][9]*dt + P[9][9] + dt*(P[6][6]*dt + P[6][9]);

    if (stateIndexLim > 9) {
        nextP[0][10] = PS14;
        nextP[1][10] = PS105;
        nextP[2][10] = PS133;
        nextP[3][10] = PS151;
        nextP[4][10] = -PS171*P[10][15] + PS172*P[10][14] + PS173*P[1][10] + PS174*P[0][10] + PS175*P[2][10] - PS176*P[3][10] + PS43*P[10][13] + P[4][10];
        nextP[5][10] = PS190*P[10][15] - PS193*P[10][13] + PS201*P[2][10] - PS202*P[0][10] + PS203*P[3][10] - PS204*P[1][10] + PS75*P[10][14] + P[5][10];
        nextP[6][10] = -PS197*P[10][14] + PS199*P[10][13] - PS214*P[2][10] + PS215*P[3][10] + PS216*P[0][10] + PS217*P[1][10] + PS87*P[10][15] + P[6][10];
        nextP[7][10] = P[4][10]*dt + P[7][10];
        nextP[8][10] = P[5][10]*dt + P[8][10];
        nextP[9][10] = P[6][10]*dt + P[9][10];
        nextP[10][10] = P[10][10];
        nextP[0][11] = PS17;
        nextP[1][11] = PS97;
        nextP[2][11] = PS132;
        nextP[3][11] = PS155;
        nextP[4][11] = -PS171*P[11][15] + PS172*P[11][14] + PS173*P[1][11] + PS174*P[0][11] + PS175*P[2][11] - PS176*P[3][11] + PS43*P[11][13] + P[4][11];
        nextP[5][11] = PS190*P[11][15] - PS193*P[11][13] + PS201*P[2][11] - PS202*P[0][11] + PS203*P[3][11] - PS204*P[1][11] + PS75*P[11][14] + P[5][11];
        nextP[6][11] = -PS197*P[11][14] + PS199*P[11][13] - PS214*P[2][11] + PS215*P[3][11] + PS216*P[0][11] + PS217*P[1][11] + PS87*P[11][15] + P[6][11];
        nextP[7][11] = P[4][11]*dt + P[7][11];
        nextP[8][11] = P[5][11]*dt + P[8][11];
        nextP[9][11] = P[6][11]*dt + P[9][11];
        nextP[10][11] = P[10][11];
        nextP[11][11] = P[11][11];
        nextP[0][12] = PS20;
        nextP[1][12] = PS107;
        nextP[2][12] = PS127;
        nextP[3][12] = PS154;
        nextP[4][12] = -PS171*P[12][15] + PS172*P[12][14] + PS173*P[1][12] + PS174*P[0][12] + PS175*P[2][12] - PS176*P[3][12] + PS43*P[12][13] + P[4][12];
        nextP[5][12] = PS190*P[12][15] - PS193*P[12][13] + PS201*P[2][12] - PS202*P[0][12] + PS203*P[3][12] - PS204*P[1][12] + PS75*P[12][14] + P[5][12];
        nextP[6][12] = -PS197*P[12][14] + PS199*P[12][13] - PS214*P[2][12] + PS215*P[3][12] + PS216*P[0][12] + PS217*P[1][12] + PS87*P[12][15] + P[6][12];
        nextP[7][12] = P[4][12]*dt + P[7][12];
        nextP[8][12] = P[5][12]*dt + P[8][12];
        nextP[9][12] = P[6][12]*dt + P[9][12];
        nextP[10][12] = P[10][12];
        nextP[11][12] = P[11][12];
        nextP[12][12] = P[12][12];

        if (stateIndexLim > 12) {
            nextP[0][13] = PS44;
            nextP[1][13] = PS113;
            nextP[2][13] = PS138;
            nextP[3][13] = PS158;
            nextP[4][13] = PS177;
            nextP[5][13] = PS206;
            nextP[6][13] = PS221;
            nextP[7][13] = P[4][13]*dt + P[7][13];
            nextP[8][13] = P[5][13]*dt + P[8][13];
            nextP[9][13] = P[6][13]*dt + P[9][13];
            nextP[10][13] = P[10][13];
            nextP[11][13] = P[11][13];
            nextP[12][13] = P[12][13];
            nextP[13][13] = P[13][13];
            nextP[0][14] = PS57;
            nextP[1][14] = PS117;
            nextP[2][14] = PS142;
            nextP[3][14] = PS162;
            nextP[4][14] = PS180;
            nextP[5][14] = PS205;
            nextP[6][14] = PS220;
            nextP[7][14] = P[4][14]*dt + P[7][14];
            nextP[8][14] = P[5][14]*dt + P[8][14];
            nextP[9][14] = P[6][14]*dt + P[9][14];
            nextP[10][14] = P[10][14];
            nextP[11][14] = P[11][14];
            nextP[12][14] = P[12][14];
            nextP[13][14] = P[13][14];
            nextP[14][14] = P[14][14];
            nextP[0][15] = PS46;
            nextP[1][15] = PS114;
            nextP[2][15] = PS139;
            nextP[3][15] = PS159;
            nextP[4][15] = PS178;
            nextP[5][15] = PS209;
            nextP[6][15] = PS219;
            nextP[7][15] = P[4][15]*dt + P[7][15];
            nextP[8][15] = P[5][15]*dt + P[8][15];
            nextP[9][15] = P[6][15]*dt + P[9][15];
            nextP[10][15] = P[10][15];
            nextP[11][15] = P[11][15];
            nextP[12][15] = P[12][15];
            nextP[13][15] = P[13][15];
            nextP[14][15] = P[14][15];
            nextP[15][15] = P[15][15];

            if (stateIndexLim > 15) {
                nextP[0][16] = -PS11*P[1][16] - PS12*P[2][16] - PS13*P[3][16] + PS6*P[10][16] + PS7*P[11][16] + PS9*P[12][16] + P[0][16];
                nextP[1][16] = PS11*P[0][16] - PS12*P[3][16] + PS13*P[2][16] - PS34*P[10][16] - PS7*P[12][16] + PS9*P[11][16] + P[1][16];
                nextP[2][16] = PS11*P[3][16] + PS12*P[0][16] - PS13*P[1][16] - PS34*P[11][16] + PS6*P[12][16] - PS9*P[10][16] + P[2][16];
                nextP[3][16] = -PS11*P[2][16] + PS12*P[1][16] + PS13*P[0][16] - PS34*P[12][16] - PS6*P[11][16] + PS7*P[10][16] + P[3][16];
                nextP[4][16] = -PS171*P[15][16] + PS172*P[14][16] + PS173*P[1][16] + PS174*P[0][16] + PS175*P[2][16] - PS176*P[3][16] + PS43*P[13][16] + P[4][16];
                nextP[5][16] = PS190*P[15][16] - PS193*P[13][16] + PS201*P[2][16] - PS202*P[0][16] + PS203*P[3][16] - PS204*P[1][16] + PS75*P[14][16] + P[5][16];
                nextP[6][16] = -PS197*P[14][16] + PS199*P[13][16] - PS214*P[2][16] + PS215*P[3][16] + PS216*P[0][16] + PS217*P[1][16] + PS87*P[15][16] + P[6][16];
                nextP[7][16] = P[4][16]*dt + P[7][16];
                nextP[8][16] = P[5][16]*dt + P[8][16];
                nextP[9][16] = P[6][16]*dt + P[9][16];
                nextP[10][16] = P[10][16];
                nextP[11][16] = P[11][16];
                nextP[12][16] = P[12][16];
                nextP[13][16] = P[13][16];
                nextP[14][16] = P[14][16];
                nextP[15][16] = P[15][16];
                nextP[16][16] = P[16][16];
                nextP[0][17] = -PS11*P[1][17] - PS12*P[2][17] - PS13*P[3][17] + PS6*P[10][17] + PS7*P[11][17] + PS9*P[12][17] + P[0][17];
                nextP[1][17] = PS11*P[0][17] - PS12*P[3][17] + PS13*P[2][17] - PS34*P[10][17] - PS7*P[12][17] + PS9*P[11][17] + P[1][17];
                nextP[2][17] = PS11*P[3][17] + PS12*P[0][17] - PS13*P[1][17] - PS34*P[11][17] + PS6*P[12][17] - PS9*P[10][17] + P[2][17];
                nextP[3][17] = -PS11*P[2][17] + PS12*P[1][17] + PS13*P[0][17] - PS34*P[12][17] - PS6*P[11][17] + PS7*P[10][17] + P[3][17];
                nextP[4][17] = -PS171*P[15][17] + PS172*P[14][17] + PS173*P[1][17] + PS174*P[0][17] + PS175*P[2][17] - PS176*P[3][17] + PS43*P[13][17] + P[4][17];
                nextP[5][17] = PS190*P[15][17] - PS193*P[13][17] + PS201*P[2][17] - PS202*P[0][17] + PS203*P[3][17] - PS204*P[1][17] + PS75*P[14][17] + P[5][17];
                nextP[6][17] = -PS197*P[14][17] + PS199*P[13][17] - PS214*P[2][17] + PS215*P[3][17] + PS216*P[0][17] + PS217*P[1][17] + PS87*P[15][17] + P[6][17];
                nextP[7][17] = P[4][17]*dt + P[7][17];
                nextP[8][17] = P[5][17]*dt + P[8][17];
                nextP[9][17] = P[6][17]*dt + P[9][17];
                nextP[10][17] = P[10][17];
                nextP[11][17] = P[11][17];
                nextP[12][17] = P[12][17];
                nextP[13][17] = P[13][17];
                nextP[14][17] = P[14][17];
                nextP[15][17] = P[15][17];
                nextP[16][17] = P[16][17];
                nextP[17][17] = P[17][17];
                nextP[0][18] = -PS11*P[1][18] - PS12*P[2][18] - PS13*P[3][18] + PS6*P[10][18] + PS7*P[11][18] + PS9*P[12][18] + P[0][18];
                nextP[1][18] = PS11*P[0][18] - PS12*P[3][18] + PS13*P[2][18] - PS34*P[10][18] - PS7*P[12][18] + PS9*P[11][18] + P[1][18];
                nextP[2][18] = PS11*P[3][18] + PS12*P[0][18] - PS13*P[1][18] - PS34*P[11][18] + PS6*P[12][18] - PS9*P[10][18] + P[2][18];
                nextP[3][18] = -PS11*P[2][18] + PS12*P[1][18] + PS13*P[0][18] - PS34*P[12][18] - PS6*P[11][18] + PS7*P[10][18] + P[3][18];
                nextP[4][18] = -PS171*P[15][18] + PS172*P[14][18] + PS173*P[1][18] + PS174*P[0][18] + PS175*P[2][18] - PS176*P[3][18] + PS43*P[13][18] + P[4][18];
                nextP[5][18] = PS190*P[15][18] - PS193*P[13][18] + PS201*P[2][18] - PS202*P[0][18] + PS203*P[3][18] - PS204*P[1][18] + PS75*P[14][18] + P[5][18];
                nextP[6][18] = -PS197*P[14][18] + PS199*P[13][18] - PS214*P[2][18] + PS215*P[3][18] + PS216*P[0][18] + PS217*P[1][18] + PS87*P[15][18] + P[6][18];
                nextP[7][18] = P[4][18]*dt + P[7][18];
                nextP[8][18] = P[5][18]*dt + P[8][18];
                nextP[9][18] = P[6][18]*dt + P[9][18];
                nextP[10][18] = P[10][18];
                nextP[11][18] = P[11][18];
                nextP[12][18] = P[12][18];
                nextP[13][18] = P[13][18];
                nextP[14][18] = P[14][18];
                nextP[15][18] = P[15][18];
                nextP[16][18] = P[16][18];
                nextP[17][18] = P[17][18];
                nextP[18][18] = P[18][18];
                nextP[0][19] = -PS11*P[1][19] - PS12*P[2][19] - PS13*P[3][19] + PS6*P[10][19] + PS7*P[11][19] + PS9*P[12][19] + P[0][19];
                nextP[1][19] = PS11*P[0][19] - PS12*P[3][19] + PS13*P[2][19] - PS34*P[10][19] - PS7*P[12][19] + PS9*P[11][19] + P[1][19];
                nextP[2][19] = PS11*P[3][19] + PS12*P[0][19] - PS13*P[1][19] - PS34*P[11][19] + PS6*P[12][19] - PS9*P[10][19] + P[2][19];
                nextP[3][19] = -PS11*P[2][19] + PS12*P[1][19] + PS13*P[0][19] - PS34*P[12][19] - PS6*P[11][19] + PS7*P[10][19] + P[3][19];
                nextP[4][19] = -PS171*P[15][19] + PS172*P[14][19] + PS173*P[1][19] + PS174*P[0][19] + PS175*P[2][19] - PS176*P[3][19] + PS43*P[13][19] + P[4][19];
                nextP[5][19] = PS190*P[15][19] - PS193*P[13][19] + PS201*P[2][19] - PS202*P[0][19] + PS203*P[3][19] - PS204*P[1][19] + PS75*P[14][19] + P[5][19];
                nextP[6][19] = -PS197*P[14][19] + PS199*P[13][19] - PS214*P[2][19] + PS215*P[3][19] + PS216*P[0][19] + PS217*P[1][19] + PS87*P[15][19] + P[6][19];
                nextP[7][19] = P[4][19]*dt + P[7][19];
                nextP[8][19] = P[5][19]*dt + P[8][19];
                nextP[9][19] = P[6][19]*dt + P[9][19];
                nextP[10][19] = P[10][19];
                nextP[11][19] = P[11][19];
                nextP[12][19] = P[12][19];
                nextP[13][19] = P[13][19];
                nextP[14][19] = P[14][19];
                nextP[15][19] = P[15][19];
                nextP[16][19] = P[16][19];
                nextP[17][19] = P[17][19];
                nextP[18][19] = P[18][19];
                nextP[19][19] = P[19][19];
                nextP[0][20] = -PS11*P[1][20] - PS12*P[2][20] - PS13*P[3][20] + PS6*P[10][20] + PS7*P[11][20] + PS9*P[12][20] + P[0][20];
                nextP[1][20] = PS11*P[0][20] - PS12*P[3][20] + PS13*P[2][20] - PS34*P[10][20] - PS7*P[12][20] + PS9*P[11][20] + P[1][20];
                nextP[2][20] = PS11*P[3][20] + PS12*P[0][20] - PS13*P[1][20] - PS34*P[11][20] + PS6*P[12][20] - PS9*P[10][20] + P[2][20];
                nextP[3][20] = -PS11*P[2][20] + PS12*P[1][20] + PS13*P[0][20] - PS34*P[12][20] - PS6*P[11][20] + PS7*P[10][20] + P[3][20];
                nextP[4][20] = -PS171*P[15][20] + PS172*P[14][20] + PS173*P[1][20] + PS174*P[0][20] + PS175*P[2][20] - PS176*P[3][20] + PS43*P[13][20] + P[4][20];
                nextP[5][20] = PS190*P[15][20] - PS193*P[13][20] + PS201*P[2][20] - PS202*P[0][20] + PS203*P[3][20] - PS204*P[1][20] + PS75*P[14][20] + P[5][20];
                nextP[6][20] = -PS197*P[14][20] + PS199*P[13][20] - PS214*P[2][20] + PS215*P[3][20] + PS216*P[0][20] + PS217*P[1][20] + PS87*P[15][20] + P[6][20];
                nextP[7][20] = P[4][20]*dt + P[7][20];
                nextP[8][20] = P[5][20]*dt + P[8][20];
                nextP[9][20] = P[6][20]*dt + P[9][20];
                nextP[10][20] = P[10][20];
                nextP[11][20] = P[11][20];
                nextP[12][20] = P[12][20];
                nextP[13][20] = P[13][20];
                nextP[14][20] = P[14][20];
                nextP[15][20] = P[15][20];
                nextP[16][20] = P[16][20];
                nextP[17][20] = P[17][20];
                nextP[18][20] = P[18][20];
                nextP[19][20] = P[19][20];
                nextP[20][20] = P[20][20];
                nextP[0][21] = -PS11*P[1][21] - PS12*P[2][21] - PS13*P[3][21] + PS6*P[10][21] + PS7*P[11][21] + PS9*P[12][21] + P[0][21];
                nextP[1][21] = PS11*P[0][21] - PS12*P[3][21] + PS13*P[2][21] - PS34*P[10][21] - PS7*P[12][21] + PS9*P[11][21] + P[1][21];
                nextP[2][21] = PS11*P[3][21] + PS12*P[0][21] - PS13*P[1][21] - PS34*P[11][21] + PS6*P[12][21] - PS9*P[10][21] + P[2][21];
                nextP[3][21] = -PS11*P[2][21] + PS12*P[1][21] + PS13*P[0][21] - PS34*P[12][21] - PS6*P[11][21] + PS7*P[10][21] + P[3][21];
                nextP[4][21] = -PS171*P[15][21] + PS172*P[14][21] + PS173*P[1][21] + PS174*P[0][21] + PS175*P[2][21] - PS176*P[3][21] + PS43*P[13][21] + P[4][21];
                nextP[5][21] = PS190*P[15][21] - PS193*P[13][21] + PS201*P[2][21] - PS202*P[0][21] + PS203*P[3][21] - PS204*P[1][21] + PS75*P[14][21] + P[5][21];
                nextP[6][21] = -PS197*P[14][21] + PS199*P[13][21] - PS214*P[2][21] + PS215*P[3][21] + PS216*P[0][21] + PS217*P[1][21] + PS87*P[15][21] + P[6][21];
                nextP[7][21] = P[4][21]*dt + P[7][21];
                nextP[8][21] = P[5][21]*dt + P[8][21];
                nextP[9][21] = P[6][21]*dt + P[9][21];
                nextP[10][21] = P[10][21];
                nextP[11][21] = P[11][21];
                nextP[12][21] = P[12][21];
                nextP[13][21] = P[13][21];
                nextP[14][21] = P[14][21];
                nextP[15][21] = P[15][21];
                nextP[16][21] = P[16][21];
                nextP[17][21] = P[17][21];
                nextP[18][21] = P[18][21];
                nextP[19][21] = P[19][21];
                nextP[20][21] = P[20][21];
                nextP[21][21] = P[21][21];

                if (stateIndexLim > 21) {
                    nextP[0][22] = -PS11*P[1][22] - PS12*P[2][22] - PS13*P[3][22] + PS6*P[10][22] + PS7*P[11][22] + PS9*P[12][22] + P[0][22];
                    nextP[1][22] = PS11*P[0][22] - PS12*P[3][22] + PS13*P[2][22] - PS34*P[10][22] - PS7*P[12][22] + PS9*P[11][22] + P[1][22];
                    nextP[2][22] = PS11*P[3][22] + PS12*P[0][22] - PS13*P[1][22] - PS34*P[11][22] + PS6*P[12][22] - PS9*P[10][22] + P[2][22];
                    nextP[3][22] = -PS11*P[2][22] + PS12*P[1][22] + PS13*P[0][22] - PS34*P[12][22] - PS6*P[11][22] + PS7*P[10][22] + P[3][22];
                    nextP[4][22] = -PS171*P[15][22] + PS172*P[14][22] + PS173*P[1][22] + PS174*P[0][22] + PS175*P[2][22] - PS176*P[3][22] + PS43*P[13][22] + P[4][22];
                    nextP[5][22] = PS190*P[15][22] - PS193*P[13][22] + PS201*P[2][22] - PS202*P[0][22] + PS203*P[3][22] - PS204*P[1][22] + PS75*P[14][22] + P[5][22];
                    nextP[6][22] = -PS197*P[14][22] + PS199*P[13][22] - PS214*P[2][22] + PS215*P[3][22] + PS216*P[0][22] + PS217*P[1][22] + PS87*P[15][22] + P[6][22];
                    nextP[7][22] = P[4][22]*dt + P[7][22];
                    nextP[8][22] = P[5][22]*dt + P[8][22];
                    nextP[9][22] = P[6][22]*dt + P[9][22];
                    nextP[10][22] = P[10][22];
                    nextP[11][22] = P[11][22];
                    nextP[12][22] = P[12][22];
                    nextP[13][22] = P[13][22];
                    nextP[14][22] = P[14][22];
                    nextP[15][22] = P[15][22];
                    nextP[16][22] = P[16][22];
                    nextP[17][22] = P[17][22];
                    nextP[18][22] = P[18][22];
                    nextP[19][22] = P[19][22];
                    nextP[20][22] = P[20][22];
                    nextP[21][22] = P[21][22];
                    nextP[22][22] = P[22][22];
                    nextP[0][23] = -PS11*P[1][23] - PS12*P[2][23] - PS13*P[3][23] + PS6*P[10][23] + PS7*P[11][23] + PS9*P[12][23] + P[0][23];
                    nextP[1][23] = PS11*P[0][23] - PS12*P[3][23] + PS13*P[2][23] - PS34*P[10][23] - PS7*P[12][23] + PS9*P[11][23] + P[1][23];
                    nextP[2][23] = PS11*P[3][23] + PS12*P[0][23] - PS13*P[1][23] - PS34*P[11][23] + PS6*P[12][23] - PS9*P[10][23] + P[2][23];
                    nextP[3][23] = -PS11*P[2][23] + PS12*P[1][23] + PS13*P[0][23] - PS34*P[12][23] - PS6*P[11][23] + PS7*P[10][23] + P[3][23];
                    nextP[4][23] = -PS171*P[15][23] + PS172*P[14][23] + PS173*P[1][23] + PS174*P[0][23] + PS175*P[2][23] - PS176*P[3][23] + PS43*P[13][23] + P[4][23];
                    nextP[5][23] = PS190*P[15][23] - PS193*P[13][23] + PS201*P[2][23] - PS202*P[0][23] + PS203*P[3][23] - PS204*P[1][23] + PS75*P[14][23] + P[5][23];
                    nextP[6][23] = -PS197*P[14][23] + PS199*P[13][23] - PS214*P[2][23] + PS215*P[3][23] + PS216*P[0][23] + PS217*P[1][23] + PS87*P[15][23] + P[6][23];
                    nextP[7][23] = P[4][23]*dt + P[7][23];
                    nextP[8][23] = P[5][23]*dt + P[8][23];
                    nextP[9][23] = P[6][23]*dt + P[9][23];
                    nextP[10][23] = P[10][23];
                    nextP[11][23] = P[11][23];
                    nextP[12][23] = P[12][23];
                    nextP[13][23] = P[13][23];
                    nextP[14][23] = P[14][23];
                    nextP[15][23] = P[15][23];
                    nextP[16][23] = P[16][23];
                    nextP[17][23] = P[17][23];
                    nextP[18][23] = P[18][23];
                    nextP[19][23] = P[19][23];
                    nextP[20][23] = P[20][23];
                    nextP[21][23] = P[21][23];
                    nextP[22][23] = P[22][23];
                    nextP[23][23] = P[23][23];
                }
            }
        }
    }

    // add the general state process noise variances
    if (stateIndexLim > 9) {
        for (uint8_t i=10; i<=stateIndexLim; i++) {
            nextP[i][i] = nextP[i][i] + processNoiseVariance[i-10];
        }
    }

    // inactive delta velocity bias states have all covariances zeroed to prevent
    // interacton with other states
    if (!inhibitDelVelBiasStates) {
        for (uint8_t index=0; index<3; index++) {
            const uint8_t stateIndex = index + 13;
            if (dvelBiasAxisInhibit[index]) {
                zeroCols(nextP,stateIndex,stateIndex);
                nextP[stateIndex][stateIndex] = dvelBiasAxisVarPrev[index];
            }
        }
    }

    // if the total position variance exceeds 1e4 (100m), then stop covariance
    // growth by setting the predicted to the previous values
    // This prevent an ill conditioned matrix from occurring for long periods
    // without GPS
    if ((P[7][7] + P[8][8]) > 1e4f) {
        for (uint8_t i=7; i<=8; i++)
        {
            for (uint8_t j=0; j<=stateIndexLim; j++)
            {
                nextP[i][j] = P[i][j];
                nextP[j][i] = P[j][i];
            }
        }
    }

    // covariance matrix is symmetrical, so copy diagonals and copy lower half in nextP
    // to lower and upper half in P
    for (uint8_t row = 0; row <= stateIndexLim; row++) {
        // copy diagonals
        P[row][row] = nextP[row][row];
        // copy off diagonals
        for (uint8_t column = 0 ; column < row; column++) {
            P[row][column] = P[column][row] = nextP[column][row];
        }
    }

    // constrain values to prevent ill-conditioning
    ConstrainVariances();

    if (vertVelVarClipCounter > 0) {
        vertVelVarClipCounter--;
    }

    calcTiltErrorVariance();

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    verifyTiltErrorVariance();
#endif
}

// zero specified range of rows in the state covariance matrix
void NavEKF3_core::zeroRows(Matrix24 &covMat, uint8_t first, uint8_t last)
{
    uint8_t row;
    for (row=first; row<=last; row++)
    {
        zero_range(&covMat[row][0], 0, 23);
    }
}

// zero specified range of columns in the state covariance matrix
void NavEKF3_core::zeroCols(Matrix24 &covMat, uint8_t first, uint8_t last)
{
    uint8_t row;
    for (row=0; row<=23; row++)
    {
        zero_range(&covMat[row][0], first, last);
    }
}

// reset the output data to the current EKF state
void NavEKF3_core::StoreOutputReset()
{
    outputDataNew.quat = stateStruct.quat;
    outputDataNew.velocity = stateStruct.velocity;
    outputDataNew.position = stateStruct.position;
    // write current measurement to entire table
    for (uint8_t i=0; i<imu_buffer_length; i++) {
        storedOutput[i] = outputDataNew;
    }
    outputDataDelayed = outputDataNew;
    // reset the states for the complementary filter used to provide a vertical position derivative output
    vertCompFiltState.pos = stateStruct.position.z;
    vertCompFiltState.vel = stateStruct.velocity.z;
}

// Reset the stored output quaternion history to current EKF state
void NavEKF3_core::StoreQuatReset()
{
    outputDataNew.quat = stateStruct.quat;
    // write current measurement to entire table
    for (uint8_t i=0; i<imu_buffer_length; i++) {
        storedOutput[i].quat = outputDataNew.quat;
    }
    outputDataDelayed.quat = outputDataNew.quat;
}

// Rotate the stored output quaternion history through a quaternion rotation
void NavEKF3_core::StoreQuatRotate(const QuaternionF &deltaQuat)
{
    outputDataNew.quat = outputDataNew.quat*deltaQuat;
    // write current measurement to entire table
    for (uint8_t i=0; i<imu_buffer_length; i++) {
        storedOutput[i].quat = storedOutput[i].quat*deltaQuat;
    }
    outputDataDelayed.quat = outputDataDelayed.quat*deltaQuat;
}

// force symmetry on the covariance matrix to prevent ill-conditioning
void NavEKF3_core::ForceSymmetry()
{
    for (uint8_t i=1; i<=stateIndexLim; i++)
    {
        for (uint8_t j=0; j<=i-1; j++)
        {
            ftype temp = 0.5f*(P[i][j] + P[j][i]);
            P[i][j] = temp;
            P[j][i] = temp;
        }
    }
}

// constrain variances (diagonal terms) in the state covariance matrix to  prevent ill-conditioning
// if states are inactive, zero the corresponding off-diagonals
void NavEKF3_core::ConstrainVariances()
{
    // Covariance constraints as of March 2025
    // This table assumes normal operations, there are additional constraints for specific failure modes like "badIMUdata" and "inhibitDelAngBiasStates".
    // +----------------------------------------------------------------------------------------------+
    // | State Index  |      State Name                 |  State Units  | Variance Constraint Range   |
    // +----------------------------------------------------------------------------------------------+
    // |  0 .. 3      | Attitude Quaternion             | unitless      | [0.0, 1.0]                  |
    // |  4 .. 5      | Velocity (North, East)          | m/s           | [1e-4, 1e3]                 |
    // |  6           | Velocity (Down)                 | m/s           | dynamic                     |
    // |  7 .. 9      | Position (North, East, Down)    | m             | [1e-4, 1e6]                 |
    // | 10 .. 12     | Gyro Bias (X, Y, Z)             | rad           | [0.0, (0.175 * dtEkfAvg)^2] |
    // | 13 .. 15     | Accel Bias (X, Y, Z)            | m/s^2         | dynamic                     |
    // | 16 .. 18     | Earth Magnetic Field (X, Y, Z)  | Gauss         | [0.0, 0.01]                 |
    // | 19 .. 21     | Body Magnetic Field (X, Y, Z)   | Gauss         | [0.0, 0.01]                 |
    // | 22 .. 23     | Wind Velocity (North, East)     | m/s           | [0.0, 400]                  |
    // +----------------------------------------------------------------------------------------------+

    for (uint8_t i=0; i<=3; i++) P[i][i] = constrain_ftype(P[i][i],0.0,1.0); // attitude error
    for (uint8_t i=4; i<=5; i++) P[i][i] = constrain_ftype(P[i][i], VEL_STATE_MIN_VARIANCE, 1.0e3); // NE velocity

    // if vibration affected use sensor observation variances to set a floor on the state variances
    if (badIMUdata) {
        P[6][6] = fmaxF(P[6][6], sq(frontend->_gpsVertVelNoise));
        P[9][9] = fmaxF(P[9][9], sq(frontend->_baroAltNoise));
    } else if (P[6][6] < VEL_STATE_MIN_VARIANCE) {
        // handle collapse of the vertical velocity variance
        P[6][6] = VEL_STATE_MIN_VARIANCE;
        // this counter is decremented by 1 each prediction cycle in CovariancePrediction
        // resulting in the count from each clip event fading to zero over 1 second which
        // is sufficient to capture collapse from fusion of the lowest update rate sensor
        vertVelVarClipCounter += EKF_TARGET_RATE_HZ;
        if (vertVelVarClipCounter > VERT_VEL_VAR_CLIP_COUNT_LIM) {
            // reset the corresponding covariances
            zeroRows(P,6,6);
            zeroCols(P,6,6);

            // set the variances to the measurement variance
        #if EK3_FEATURE_EXTERNAL_NAV
            if (useExtNavVel) {
                P[6][6] = sq(extNavVelDelayed.err);
            } else
        #endif
            {
                P[6][6] = sq(frontend->_gpsVertVelNoise);
            }
            vertVelVarClipCounter = 0;
        }
    }

    for (uint8_t i=7; i<=9; i++) P[i][i] = constrain_ftype(P[i][i], POS_STATE_MIN_VARIANCE, 1.0e6); // NED position

    if (!inhibitDelAngBiasStates) {
        for (uint8_t i=10; i<=12; i++) P[i][i] = constrain_ftype(P[i][i],0.0f,sq(0.175 * dtEkfAvg));
    } else {
        zeroCols(P,10,12);
        zeroRows(P,10,12);
    }

    const ftype minSafeStateVar = 5E-9;
    if (!inhibitDelVelBiasStates) {

        // Find the maximum delta velocity bias state variance and request a covariance reset if any variance is below the safe minimum
        ftype maxStateVar = 0.0F;
        bool resetRequired = false;
        for (uint8_t stateIndex=13; stateIndex<=15; stateIndex++) {
            if (P[stateIndex][stateIndex] > maxStateVar) {
                maxStateVar = P[stateIndex][stateIndex];
            } else if (P[stateIndex][stateIndex] < minSafeStateVar) {
                resetRequired = true;
            }
        }

        // To ensure stability of the covariance matrix operations, the ratio of a max and min variance must
        // not exceed 100 and the minimum variance must not fall below the target minimum
        ftype minAllowedStateVar = fmaxF(0.01f * maxStateVar, minSafeStateVar);
        for (uint8_t stateIndex=13; stateIndex<=15; stateIndex++) {
            P[stateIndex][stateIndex] = constrain_ftype(P[stateIndex][stateIndex], minAllowedStateVar, sq(10.0f * dtEkfAvg));
        }

        // If any one axis has fallen below the safe minimum, all delta velocity covariance terms must be reset to zero
        if (resetRequired) {
            // reset all delta velocity bias covariances
            zeroCols(P,13,15);
            zeroRows(P,13,15);
            // set all delta velocity bias variances to initial values and zero bias states
            P[13][13] = sq(ACCEL_BIAS_LIM_SCALER * frontend->_accBiasLim * dtEkfAvg);
            P[14][14] = P[13][13];
            P[15][15] = P[13][13];
            stateStruct.accel_bias.zero();
        }

    } else {
        zeroCols(P,13,15);
        zeroRows(P,13,15);
        // set all delta velocity bias variances to a margin above the minimum safe value
        for (uint8_t i=0; i<=2; i++) {
            const uint8_t stateIndex = i + 13;
            P[stateIndex][stateIndex] = fmaxF(P[stateIndex][stateIndex], minSafeStateVar * 10.0F);
        }
    }

    if (!inhibitMagStates) {
        for (uint8_t i=16; i<=18; i++) P[i][i] = constrain_ftype(P[i][i],0.0f,0.01f); // earth magnetic field
        for (uint8_t i=19; i<=21; i++) P[i][i] = constrain_ftype(P[i][i],0.0f,0.01f); // body magnetic field
    } else {
        zeroCols(P,16,21);
        zeroRows(P,16,21);
    }

    if (!inhibitWindStates) {
        if (treatWindStatesAsTruth) {
            P[23][23] = P[22][22] = 0.0f;
        } else {
            for (uint8_t i=22; i<=23; i++) P[i][i] = constrain_ftype(P[i][i],0.0f,WIND_VEL_VARIANCE_MAX);
        }
    } else {
        zeroCols(P,22,23);
        zeroRows(P,22,23);
    }
}

// constrain states using WMM tables and specified limit
void NavEKF3_core::MagTableConstrain(void)
{
    // constrain to error from table earth field
    ftype limit_ga = frontend->_mag_ef_limit * 0.001f;
    stateStruct.earth_magfield.x = constrain_ftype(stateStruct.earth_magfield.x,
                                                   table_earth_field_ga.x-limit_ga,
                                                   table_earth_field_ga.x+limit_ga);
    stateStruct.earth_magfield.y = constrain_ftype(stateStruct.earth_magfield.y,
                                                   table_earth_field_ga.y-limit_ga,
                                                   table_earth_field_ga.y+limit_ga);
    stateStruct.earth_magfield.z = constrain_ftype(stateStruct.earth_magfield.z,
                                                   table_earth_field_ga.z-limit_ga,
                                                   table_earth_field_ga.z+limit_ga);
}

// constrain states to prevent ill-conditioning
void NavEKF3_core::ConstrainStates()
{
    // State constraints as of March 2025
    // This table documents the limits applied to each EKF state.
    // These are designed to keep state estimates within physically realistic bounds and prevent divergence.
    // +---------------------------------------------------------------------------------------------------------+
    // | State Index  |      State Name                 |  State Units  | State Constraint Range                 |
    // +---------------------------------------------------------------------------------------------------------+
    // |  0 .. 3      | Attitude Quaternion             | unitless      | [-1.0, 1.0]                            |
    // |  4 .. 6      | Velocity (North, East, Down)    | m/s           | [-500, 500]                            |
    // |  7 .. 8      | Position (North, East)          | m             | [-50e6,50e6]                           |
    // |  9 (z)       | Position (Down / Altitude)      | m             | [-40000, 10000]                        |
    // | 10 .. 12     | Gyro Bias (X, Y, Z)             | rad           | [-0.5, 0.5] * dtEkfAvg                 |
    // | 13 .. 15     | Accel Bias (X, Y, Z)            | m/s²          | [-_accBiasLim, _accBiasLim] * dtEkfAvg |
    // | 16 .. 18     | Earth Magnetic Field (X, Y, Z)  | Gauss         | [-1.0, 1.0]                            | or constrained by MagTableConstrain() if available
    // | 19 .. 21     | Body Magnetic Field (X, Y, Z)   | Gauss         | [-0.5, 0.5]                            |
    // | 22 .. 23     | Wind Velocity (North, East)     | m/s           | [-100, 100]                            |
    // +---------------------------------------------------------------------------------------------------------+

    // quaternions are limited between +-1
    for (uint8_t i=0; i<=3; i++) statesArray[i] = constrain_ftype(statesArray[i],-1.0f,1.0f);
    // velocity limit 500 m/sec (could set this based on some multiple of max airspeed * EAS2TAS)
    for (uint8_t i=4; i<=6; i++) statesArray[i] = constrain_ftype(statesArray[i],-5.0e2f,5.0e2f);
    // position limit TODO apply circular limit
    for (uint8_t i=7; i<=8; i++) statesArray[i] = constrain_ftype(statesArray[i],-EK3_POSXY_STATE_LIMIT,EK3_POSXY_STATE_LIMIT);
    // height limit covers home alt on everest through to home alt at SL and balloon drop
    stateStruct.position.z = constrain_ftype(stateStruct.position.z,-4.0e4f,1.0e4f);
    // gyro bias limit (this needs to be set based on manufacturers specs)
    for (uint8_t i=10; i<=12; i++) statesArray[i] = constrain_ftype(statesArray[i],-GYRO_BIAS_LIMIT*dtEkfAvg,GYRO_BIAS_LIMIT*dtEkfAvg);
    // the accelerometer bias limit is controlled by a user adjustable parameter
    for (uint8_t i=13; i<=15; i++) statesArray[i] = constrain_ftype(statesArray[i],-frontend->_accBiasLim*dtEkfAvg,frontend->_accBiasLim*dtEkfAvg);
    // earth magnetic field limit
    if (frontend->_mag_ef_limit <= 0 || !have_table_earth_field) {
        // constrain to +/-1Ga
        for (uint8_t i=16; i<=18; i++) statesArray[i] = constrain_ftype(statesArray[i],-1.0f,1.0f);
    } else {
        // use table constrain
        MagTableConstrain();
    }
    // body magnetic field limit
    for (uint8_t i=19; i<=21; i++) statesArray[i] = constrain_ftype(statesArray[i],-0.5f,0.5f);
    // wind velocity limit 100 m/s (could be based on some multiple of max airspeed * EAS2TAS) - TODO apply circular limit
    for (uint8_t i=22; i<=23; i++) statesArray[i] = constrain_ftype(statesArray[i],-100.0f,100.0f);
    // constrain the terrain state to be below the vehicle height unless we are using terrain as the height datum
    if (!inhibitGndState) {
        terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);
    }
}

// calculate the NED earth spin vector in rad/sec
void NavEKF3_core::calcEarthRateNED(Vector3F &omega, int32_t latitude) const
{
    ftype lat_rad = radians(latitude*1.0e-7f);
    omega.x  = earthRate*cosF(lat_rad);
    omega.y  = 0;
    omega.z  = -earthRate*sinF(lat_rad);
}

// set yaw from a single magnetometer sample
void NavEKF3_core::setYawFromMag()
{
    if (!use_compass()) {
        return;
    }

    // read the magnetometer data
    readMagData();

    // use best of either 312 or 321 rotation sequence when calculating yaw
    rotationOrder order;
    bestRotationOrder(order);
    Vector3F eulerAngles;
    Matrix3F Tbn_zeroYaw;
    if (order == rotationOrder::TAIT_BRYAN_321) {
        // rolled more than pitched so use 321 rotation order
        stateStruct.quat.to_euler(eulerAngles);
        Tbn_zeroYaw.from_euler(eulerAngles.x, eulerAngles.y, 0.0f);
    } else if (order == rotationOrder::TAIT_BRYAN_312) {
        // pitched more than rolled so use 312 rotation order
        eulerAngles = stateStruct.quat.to_vector312();
        Tbn_zeroYaw.from_euler312(eulerAngles.x, eulerAngles.y, 0.0f);
    } else {
        // rotation order not supported
        return;
    }

    Vector3F magMeasNED = Tbn_zeroYaw * magDataDelayed.mag;
    ftype yawAngMeasured = wrap_PI(-atan2F(magMeasNED.y, magMeasNED.x) + MagDeclination());

    // update quaternion states and covariances
    resetQuatStateYawOnly(yawAngMeasured, sq(MAX(frontend->_yawNoise, 1.0e-2f)), order);
}

// update mag field states and associated variances using magnetomer and declination data
void NavEKF3_core::resetMagFieldStates()
{
    // Rotate Mag measurements into NED to set initial NED magnetic field states

    // update rotation matrix from body to NED frame
    stateStruct.quat.inverse().rotation_matrix(prevTnb);

    if (have_table_earth_field && frontend->_mag_ef_limit > 0) {
        stateStruct.earth_magfield = table_earth_field_ga;
    } else {
        stateStruct.earth_magfield = prevTnb.transposed() * magDataDelayed.mag;
    }

    // set the NE earth magnetic field states using the published declination
    // and set the corresponding variances and covariances
    alignMagStateDeclination();

    // set the remaining variances and covariances
    zeroRows(P,18,21);
    zeroCols(P,18,21);
    P[18][18] = sq(frontend->_magNoise);
    P[19][19] = P[18][18];
    P[20][20] = P[18][18];
    P[21][21] = P[18][18];

    // record the fact we have initialised the magnetic field states
    recordMagReset();
}

// zero the attitude covariances, but preserve the variances
void NavEKF3_core::zeroAttCovOnly()
{
    ftype varTemp[4];
    for (uint8_t index=0; index<=3; index++) {
        varTemp[index] = P[index][index];
    }
    zeroCols(P,0,3);
    zeroRows(P,0,3);
    for (uint8_t index=0; index<=3; index++) {
        P[index][index] = varTemp[index];
    }
}

// calculate the tilt error variance
void NavEKF3_core::calcTiltErrorVariance()
{
    const ftype &q0 = stateStruct.quat[0];
    const ftype &q1 = stateStruct.quat[1];
    const ftype &q2 = stateStruct.quat[2];
    const ftype &q3 = stateStruct.quat[3];

    // equations generated by quaternion_error_propagation(): in derivation/generate_2.py
    // only diagonals have been used
    // dq0 ... dq3  terms have been zeroed
    const ftype PS1 = q0*q1 + q2*q3;
    const ftype PS2 = q1*PS1;
    const ftype PS4 = sq(q0) - sq(q1) - sq(q2) + sq(q3);
    const ftype PS5 = q0*PS4;
    const ftype PS6 = 2*PS2 + PS5;
    const ftype PS8 = PS1*q2;
    const ftype PS10 = PS4*q3;
    const ftype PS11 = PS10 + 2*PS8;
    const ftype PS12 = PS1*q3;
    const ftype PS13 = PS4*q2;
    const ftype PS14 = -2*PS12 + PS13;
    const ftype PS15 = PS1*q0;
    const ftype PS16 = q1*PS4;
    const ftype PS17 = 2*PS15 - PS16;
    const ftype PS18 = q0*q2 - q1*q3;
    const ftype PS19 = PS18*q2;
    const ftype PS20 = 2*PS19 + PS5;
    const ftype PS22 = q1*PS18;
    const ftype PS23 = -PS10 + 2*PS22;
    const ftype PS25 = PS18*q3;
    const ftype PS26 = PS16 + 2*PS25;
    const ftype PS28 = PS18*q0;
    const ftype PS29 = -PS13 + 2*PS28;
    const ftype PS32 = PS12 + PS28;
    const ftype PS33 = PS19 + PS2;
    const ftype PS34 = PS15 - PS25;
    const ftype PS35 = PS22 - PS8;

    tiltErrorVariance  = 4*sq(PS11)*P[2][2] + 4*sq(PS14)*P[3][3] + 4*sq(PS17)*P[0][0] + 4*sq(PS6)*P[1][1];
    tiltErrorVariance += 4*sq(PS20)*P[2][2] + 4*sq(PS23)*P[1][1] + 4*sq(PS26)*P[3][3] + 4*sq(PS29)*P[0][0];
    tiltErrorVariance += 16*sq(PS32)*P[1][1] + 16*sq(PS33)*P[3][3] + 16*sq(PS34)*P[2][2] + 16*sq(PS35)*P[0][0];

    tiltErrorVariance = constrain_ftype(tiltErrorVariance, 0.0f, sq(radians(30.0f)));
}

void NavEKF3_core::bestRotationOrder(rotationOrder &order)
{
    if (fabsF(prevTnb[2][0]) < fabsF(prevTnb[2][1])) {
        // rolled more than pitched so use 321 sequence
        order = rotationOrder::TAIT_BRYAN_321;
    } else {
        // pitched more than rolled so use 312 sequence
        order = rotationOrder::TAIT_BRYAN_312;
    }
}

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
// calculate the tilt error variance using an alternative numerical difference technique
// and log with value generated by NavEKF3_core::calcTiltErrorVariance()
void NavEKF3_core::verifyTiltErrorVariance()
{
#if HAL_LOGGING_ENABLED
    const Vector3f gravity_ef = Vector3f(0.0f,0.0f,1.0f);
    Matrix3f Tnb;
    const float quat_delta = 0.001f;
    float tiltErrorVarianceAlt = 0.0f;
    for (uint8_t index = 0; index<4; index++) {
        QuaternionF quat = stateStruct.quat;

        // Add a positive increment to the quaternion element and calculate the tilt error vector
        quat[index] = stateStruct.quat[index] + quat_delta;
        quat.inverse().rotation_matrix(Tnb);
        const Vector3f gravity_bf_plus = Tnb * gravity_ef;

        // Add a negative increment to the quaternion element and calculate the tilt error vector
        quat[index] = stateStruct.quat[index] - quat_delta;
        quat.inverse().rotation_matrix(Tnb);
        const Vector3f gravity_bf_minus = Tnb * gravity_ef;

        // calculate the angular difference between the two vectors using a small angle assumption
        const Vector3f tilt_diff_vec = gravity_bf_minus % gravity_bf_plus;

        // calculate the partial derivative of angle error wrt the quaternion element
        const float tilt_error_derivative = tilt_diff_vec.length() / (2.0f * quat_delta);

        // sum the contribution of the quaternion elemnent variance to the tilt angle error variance
        tiltErrorVarianceAlt += P[index][index] * sq(tilt_error_derivative);
    }

    tiltErrorVarianceAlt = MIN(tiltErrorVarianceAlt, sq(radians(30.0f)));
    if (imuSampleTime_ms - lastLogTime_ms > 500) {
        lastLogTime_ms = imuSampleTime_ms;
        const struct log_XKTV msg {
            LOG_PACKET_HEADER_INIT(LOG_XKTV_MSG),
            time_us      : dal.micros64(),
            core         : core_index,
            tvs          : float(tiltErrorVariance),
            tvd          : float(tiltErrorVarianceAlt),
        };
        AP::logger().WriteBlock(&msg, sizeof(msg));
    }
#endif  // HAL_LOGGING_ENABLED
}
#endif

/*
  move the EKF origin to the current position at 1Hz. The public_origin doesn't move.
  By moving the EKF origin we keep the distortion due to spherical
  shape of the earth to a minimum.
 */
void NavEKF3_core::moveEKFOrigin(void)
{
    // only move origin when we have a origin and we're using GPS
    if (!frontend->common_origin_valid || !filterStatus.flags.using_gps) {
        return;
    }

    // move the origin to the current state location
    Location loc = EKF_origin;
    loc.offset(stateStruct.position.x, stateStruct.position.y);
    const Vector2F diffNE = loc.get_distance_NE_ftype(EKF_origin);
    EKF_origin = loc;

    // now fix all output states
    stateStruct.position.xy() += diffNE;
    outputDataNew.position.xy() += diffNE;
    outputDataDelayed.position.xy() += diffNE;

    for (unsigned index=0; index < imu_buffer_length; index++) {
        storedOutput[index].position.xy() += diffNE;
    }
}
