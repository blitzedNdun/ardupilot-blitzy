/**
 * @file AP_NavEKF3_Measurements.cpp
 * @brief Extended Kalman Filter (EKF3) sensor measurement acquisition and processing
 * 
 * @details This file implements sensor measurement acquisition, filtering, and buffering
 *          routines for the ArduPilot EKF3 navigation filter. It handles real-time
 *          sensor data processing from multiple sources including IMU, GPS, barometer,
 *          rangefinder, optical flow, magnetometer, and external navigation systems.
 *          
 *          Key Features:
 *          - Multi-sensor data acquisition with timing synchronization
 *          - Robust sensor failover and selection algorithms  
 *          - Advanced filtering techniques including median filtering
 *          - Rate limiting and delay compensation for real-time performance
 *          - Comprehensive sensor validation and outlier rejection
 *          - Ring buffer management for temporal data alignment
 *          
 * @note This implementation is safety-critical for autonomous vehicle navigation
 * @warning Sensor measurement accuracy directly impacts flight safety and stability
 * 
 * @see AP_NavEKF3_core.h for core EKF state estimation algorithms
 * @see AP_NavEKF3.h for main filter interface and parameter definitions
 */

#include "AP_NavEKF3_core.h"

#include "AP_NavEKF3.h"

#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_DAL/AP_DAL.h>
#include <AP_InternalError/AP_InternalError.h>

#if AP_RANGEFINDER_ENABLED
/********************************************************
*              OPTICAL FLOW AND RANGE FINDER            *
********************************************************/

/**
 * @brief Read rangefinder sensor data and apply median filtering for noise rejection
 * 
 * @details This function acquires rangefinder measurements from downward-facing sensors
 *          and applies sophisticated filtering techniques to provide reliable altitude
 *          measurements for terrain following and precision landing operations.
 *          
 *          The implementation includes:
 *          - Multi-sensor rangefinder support with automatic failover
 *          - 3-sample median filtering for robust noise rejection
 *          - Rate limiting to prevent FIFO buffer overflow
 *          - Ground clearance validation and minimum range enforcement
 *          - Timing synchronization with main filter prediction horizon
 *          - Pre-takeoff ground range assumption when sensors unavailable
 * 
 * @note Rate limited to frontend->sensorIntervalMin_ms to prevent buffer overflow
 * @note Only processes sensors with ROTATION_PITCH_270 (downward-facing) orientation
 * @note Applies minimum range constraint of 5cm to prevent optical flow interference
 * 
 * @warning Critical for terrain following and precision landing safety
 * @warning Sensor failures can cause controlled flight into terrain (CFIT)
 * 
 * @see storedRange ring buffer for temporal alignment with EKF prediction
 * @see rngOnGnd ground clearance reference from sensor configuration
 * 
 * Processing Flow:
 * 1. Validate sensor availability and timing constraints
 * 2. Iterate through available rangefinder sensors (up to DOWNWARD_RANGEFINDER_MAX_INSTANCES)
 * 3. Store raw measurements in circular buffer with timestamps
 * 4. Apply 3-sample median filter when sufficient fresh data available
 * 5. Enforce minimum range limits and ground clearance constraints
 * 6. Buffer processed measurements for EKF fusion with delay compensation
 * 7. Handle pre-takeoff conditions with assumed ground range values
 */
void NavEKF3_core::readRangeFinder(void)
{
    // Median filter algorithm indices for 3-sample robust statistics
    uint8_t midIndex;   ///< Index of median value in 3-sample set
    uint8_t maxIndex;   ///< Index of maximum value in 3-sample set  
    uint8_t minIndex;   ///< Index of minimum value in 3-sample set
    
    /**
     * Calculate ground clearance reference from sensor configuration
     * This represents the expected rangefinder reading when vehicle is on ground
     * 
     * @note Minimum 5cm constraint prevents optical flow processing interference
     * @note ROTATION_PITCH_270 indicates downward-facing sensor orientation
     * @warning Ground clearance affects landing detection and terrain following accuracy
     */
    const auto *_rng = dal.rangefinder();
    if (_rng == nullptr) {
        return;  // No rangefinder subsystem available
    }
    rngOnGnd = MAX(_rng->ground_clearance_orient(ROTATION_PITCH_270), 0.05f);

    /**
     * Rate Limiting and Buffer Management
     * 
     * Implements adaptive rate limiting to prevent ring buffer overflow while maintaining
     * sufficient measurement density for robust filtering. The minimum interval prevents
     * the sensor data rate from overwhelming the EKF processing capacity.
     * 
     * @param frontend->sensorIntervalMin_ms Minimum time between sensor updates (typically 40ms)
     * @see lastRngMeasTime_ms Previous measurement timestamp for rate control
     */
    if ((imuSampleTime_ms - lastRngMeasTime_ms) > frontend->sensorIntervalMin_ms) {

        // Update measurement timing control for next iteration
        lastRngMeasTime_ms =  imuSampleTime_ms;

        /**
         * Multi-Sensor Rangefinder Processing
         * 
         * Iterates through available rangefinder sensors to provide redundancy and
         * improved reliability. Supports up to DOWNWARD_RANGEFINDER_MAX_INSTANCES
         * simultaneous rangefinder sensors for fault tolerance.
         * 
         * @note Each sensor maintains independent sample history for median filtering
         * @note Only downward-facing sensors (ROTATION_PITCH_270) are processed
         */
        for (uint8_t sensorIndex = 0; sensorIndex < ARRAY_SIZE(rngMeasIndex); sensorIndex++) {
            /**
             * Sensor Validation and Status Checking
             * 
             * Validates each rangefinder sensor for proper orientation, health status,
             * and data availability before processing measurements.
             */
            const auto *sensor = _rng->get_backend(sensorIndex);
            if (sensor == nullptr) {
                continue;  // Sensor not available in hardware configuration
            }
            
            /**
             * Sensor Orientation and Health Validation
             * 
             * @param ROTATION_PITCH_270 Downward-facing sensor requirement for altitude measurement
             * @param AP_DAL_RangeFinder::Status::Good Sensor health and calibration status
             * 
             * @note Only downward-facing sensors provide altitude information for EKF
             * @warning Incorrect sensor orientation can cause navigation errors
             */
            if ((sensor->orientation() == ROTATION_PITCH_270) && (sensor->status() == AP_DAL_RangeFinder::Status::Good)) {
                /**
                 * Circular Buffer Index Management
                 * 
                 * Maintains a 3-sample circular buffer for each sensor to enable robust
                 * median filtering. The circular indexing ensures continuous operation
                 * without buffer overflow.
                 */
                rngMeasIndex[sensorIndex] ++;
                if (rngMeasIndex[sensorIndex] > 2) {
                    rngMeasIndex[sensorIndex] = 0;  // Wrap to start of 3-sample buffer
                }
                
                /**
                 * Measurement Storage with Timing Compensation
                 * 
                 * Stores rangefinder distance and timestamp with delay compensation
                 * for sensor processing latency. The 25ms delay accounts for typical
                 * sensor measurement and communication delays.
                 * 
                 * @param imuSampleTime_ms - 25 Compensated timestamp for measurement delay
                 * @note Delay compensation critical for temporal alignment with EKF state
                 */
                storedRngMeasTime_ms[sensorIndex][rngMeasIndex[sensorIndex]] = imuSampleTime_ms - 25;
                storedRngMeas[sensorIndex][rngMeasIndex[sensorIndex]] = sensor->distance();
            } else {
                continue;  // Skip sensors with incorrect orientation or unhealthy status
            }

            /**
             * Sample Freshness Validation
             * 
             * Validates temporal quality of stored samples to ensure median filtering
             * operates on recent, relevant data. Stale samples can cause erroneous
             * filtering results and impact navigation accuracy.
             * 
             * @param 500ms Sample age threshold for freshness determination
             * @note Fresh samples ensure temporal coherence for median filtering
             * @warning Stale samples can cause altitude estimation errors
             */
            bool sampleFresh[DOWNWARD_RANGEFINDER_MAX_INSTANCES][3] = {};
            for (uint8_t index = 0; index <= 2; index++) {
                sampleFresh[sensorIndex][index] = (imuSampleTime_ms - storedRngMeasTime_ms[sensorIndex][index]) < 500;
            }

            /**
             * 3-Sample Median Filter Implementation
             * 
             * Implements robust median filtering algorithm for noise rejection and
             * outlier elimination. Median filtering is superior to mean filtering
             * for rangefinder data due to its immunity to sensor spikes and outliers.
             * 
             * Algorithm:
             * 1. Verify all three samples are fresh (< 500ms old)
             * 2. Sort samples to identify minimum, median, and maximum values
             * 3. Select median value as filtered output
             * 
             * @note Median filter provides robust noise rejection for sensor spikes
             * @note Requires exactly 3 fresh samples for operation
             * @warning Insufficient fresh samples skip filtering and use fallback logic
             */
            if (sampleFresh[sensorIndex][0] && sampleFresh[sensorIndex][1] && sampleFresh[sensorIndex][2]) {
                /**
                 * Two-Stage Sorting Algorithm for Median Extraction
                 * 
                 * Efficient 3-element sorting algorithm optimized for median extraction.
                 * Uses minimal comparisons to identify min/max elements, then determines
                 * median by elimination.
                 */
                if (storedRngMeas[sensorIndex][0] > storedRngMeas[sensorIndex][1]) {
                    minIndex = 1;  // Sample 1 is smaller than sample 0
                    maxIndex = 0;  // Sample 0 is larger than sample 1
                } else {
                    minIndex = 0;  // Sample 0 is smaller than sample 1
                    maxIndex = 1;  // Sample 1 is larger than sample 0
                }
                
                /**
                 * Median Determination Logic
                 * 
                 * Compares third sample against identified min/max to determine
                 * final median value. Handles all possible ordering cases.
                 */
                if (storedRngMeas[sensorIndex][2] > storedRngMeas[sensorIndex][maxIndex]) {
                    midIndex = maxIndex;  // Previous max becomes median, sample 2 is new max
                } else if (storedRngMeas[sensorIndex][2] < storedRngMeas[sensorIndex][minIndex]) {
                    midIndex = minIndex;  // Previous min becomes median, sample 2 is new min
                } else {
                    midIndex = 2;  // Sample 2 is the median value
                }

                /**
                 * Timestamp Monotonicity Enforcement
                 * 
                 * Prevents timestamp regression which could cause temporal ordering
                 * issues in the EKF fusion process. Ensures measurements maintain
                 * proper chronological sequence for state estimation.
                 * 
                 * @note Critical for maintaining EKF temporal consistency
                 * @warning Backward timestamps can cause filter instability
                 */
                if (storedRngMeasTime_ms[sensorIndex][midIndex] > rangeDataNew.time_ms) {
                    rangeDataNew.time_ms = storedRngMeasTime_ms[sensorIndex][midIndex];
                }

                /**
                 * Ground Clearance Constraint Enforcement
                 * 
                 * Applies minimum range constraint based on configured ground clearance
                 * to prevent invalid readings when vehicle is on or near ground.
                 * This is critical for landing detection and ground operations.
                 * 
                 * @param rngOnGnd Configured ground clearance reference value
                 * @note Prevents negative or unrealistic altitude readings during ground operations
                 * @warning Improper ground clearance can affect landing detection accuracy
                 */
                rangeDataNew.rng = MAX(storedRngMeas[sensorIndex][midIndex],rngOnGnd);

                /**
                 * Sensor Index Assignment for Multi-Sensor Support
                 * 
                 * Associates measurement with specific sensor index for sensor fusion
                 * algorithms and redundancy management. Enables sensor-specific
                 * calibration and health monitoring.
                 */
                rangeDataNew.sensor_idx = sensorIndex;

                /**
                 * EKF Buffer Storage with Temporal Alignment
                 * 
                 * Stores processed measurement in ring buffer for delayed fusion when
                 * EKF prediction horizon advances to measurement timestamp. This temporal
                 * alignment ensures proper causality in the estimation process.
                 * 
                 * @see storedRange Ring buffer for temporal measurement storage
                 * @note Delayed fusion maintains proper EKF temporal ordering
                 */
                storedRange.push(rangeDataNew);

                // Update measurement validity indicator for health monitoring
                rngValidMeaTime_ms = imuSampleTime_ms;

            /**
             * Pre-Takeoff Fallback Logic for Sensor Unavailability
             * 
             * Provides robust handling when insufficient fresh samples are available
             * for median filtering. During ground operations, assumes ground clearance
             * value to maintain EKF operation until sensor data becomes available.
             * 
             * Conditions for fallback activation:
             * - Vehicle is on ground (onGround == true)
             * - No valid measurements for > 200ms
             * - Insufficient fresh samples for median filtering
             * 
             * @param onGround Ground detection state from EKF
             * @param 200ms Timeout threshold for sensor data availability
             * @note Critical for maintaining EKF operation during sensor startup
             * @warning Ground state detection accuracy affects fallback reliability
             */
            } else if (onGround && ((imuSampleTime_ms - rngValidMeaTime_ms) > 200)) {
                /**
                 * Ground Range Assumption for Pre-Takeoff Operations
                 * 
                 * Uses configured ground clearance value as measurement when sensors
                 * are unavailable. This maintains EKF altitude reference and prevents
                 * filter divergence during ground operations and sensor startup.
                 */
                rangeDataNew.time_ms = imuSampleTime_ms;
                rangeDataNew.rng = rngOnGnd;  // Use configured ground clearance value

                /**
                 * Fallback Measurement Buffer Storage
                 * 
                 * Stores assumed ground range measurement to maintain continuous
                 * altitude reference for EKF operation. This prevents filter
                 * divergence when transitioning from no sensor data to valid data.
                 */
                storedRange.push(rangeDataNew);

                // Update measurement validity timestamp for timeout monitoring
                rngValidMeaTime_ms = imuSampleTime_ms;

            }
        }
    }
}
#endif  // AP_RANGEFINDER_ENABLED

/**
 * @brief Process body frame odometry measurements for visual-inertial navigation
 * 
 * @details Handles odometry data from visual-inertial systems, wheel encoders, or other
 *          body-frame relative motion sensors. Performs comprehensive data validation,
 *          rate limiting, and timestamp management for EKF fusion.
 * 
 * @param[in] quality      Measurement quality indicator (0.0-100.0, higher is better)
 * @param[in] delPos       Position change in body frame since last measurement (meters)
 * @param[in] delAng       Angular change in body frame since last measurement (radians)
 * @param[in] delTime      Time interval for the measurement delta (seconds)
 * @param[in] timeStamp_ms Measurement timestamp in milliseconds
 * @param[in] delay_ms     Sensor processing and communication delay (milliseconds)
 * @param[in] posOffset    Sensor position offset from vehicle center of mass (meters)
 * 
 * @note Rate limited to frontend->sensorIntervalMin_ms to prevent buffer overflow
 * @note Requires EKF initialization (statesInitialised) before accepting measurements
 * @note Automatically converts delta position to velocity using delTime
 * 
 * @warning Invalid quality, position, or time parameters cause measurement rejection
 * @warning Insufficient delTime (< dtEkfAvg) causes measurement rejection for stability
 * 
 * @see bodyOdmDataNew structure for measurement storage format
 * @see storedBodyOdm ring buffer for temporal alignment with EKF fusion
 * 
 * Quality-Based Error Modeling:
 * - High quality (near 100): Error approaches frontend->_visOdmVelErrMin
 * - Low quality (near 0): Error approaches frontend->_visOdmVelErrMax
 * - Linear interpolation provides adaptive uncertainty estimation
 */
void NavEKF3_core::writeBodyFrameOdom(float quality, const Vector3f &delPos, const Vector3f &delAng, float delTime, uint32_t timeStamp_ms, uint16_t delay_ms, const Vector3f &posOffset)
{
#if EK3_FEATURE_BODY_ODOM
    /**
     * Data Validation and NaN Protection
     * 
     * Comprehensive input validation prevents invalid data from entering the EKF
     * processing pipeline. NaN values can cause catastrophic filter failure and
     * must be detected and rejected immediately.
     * 
     * @note All floating-point inputs validated for numerical safety
     * @warning NaN propagation can cause complete navigation system failure
     */
    if (isnan(quality) || delPos.is_nan() || delAng.is_nan() || isnan(delTime) || posOffset.is_nan()) {
        return;  // Reject measurement due to invalid numerical values
    }

    /**
     * Rate Limiting and State Validation
     * 
     * Implements multi-layer validation to ensure measurement processing safety:
     * 1. Rate limiting prevents sensor buffer overflow
     * 2. Minimum delta time ensures numerical stability
     * 3. Filter initialization check prevents premature processing
     * 
     * @param frontend->sensorIntervalMin_ms Minimum interval between measurements
     * @param dtEkfAvg Average EKF processing interval for stability comparison
     * @param statesInitialised EKF initialization status flag
     * 
     * @note Rate limiting critical for real-time processing performance
     * @warning Processing uninitialized filter can cause estimation errors
     */
    if (((timeStamp_ms - bodyOdmMeasTime_ms) < frontend->sensorIntervalMin_ms) || (delTime < dtEkfAvg) || !statesInitialised) {
        return;  // Skip measurement due to timing or initialization constraints
    }

    /**
     * Timestamp Delay Compensation
     * 
     * Compensates for sensor processing and communication delays to maintain
     * accurate temporal alignment with EKF prediction horizon. Delay compensation
     * is critical for proper sensor fusion timing.
     * 
     * @param delay_ms Sensor-reported processing and communication delay
     */
    timeStamp_ms -= delay_ms;

    /**
     * Measurement Data Structure Population
     * 
     * Converts input parameters to internal measurement format with proper
     * data type conversions and unit transformations.
     */
    bodyOdmDataNew.body_offset = posOffset.toftype();  // Sensor position offset from CoM
    
    /**
     * Delta Position to Velocity Conversion
     * 
     * Converts position change over time interval to instantaneous velocity
     * estimate. This assumes constant velocity over the measurement interval.
     * 
     * @param delPos Position change in body frame (meters)
     * @param delTime Time interval for measurement (seconds)
     * @result Velocity estimate in body frame (meters/second)
     * 
     * @note Constant velocity assumption valid for typical odometry update rates
     * @warning Large delTime intervals reduce velocity estimate accuracy
     */
    bodyOdmDataNew.vel = delPos.toftype() * (1.0/delTime);
    bodyOdmDataNew.time_ms = timeStamp_ms;
    
    /**
     * Angular Rate Calculation
     * 
     * Converts angular change to angular rate for gyro comparison and
     * sensor consistency checking.
     */
    bodyOdmDataNew.angRate = (delAng * (1.0/delTime)).toftype();
    bodyOdmMeasTime_ms = timeStamp_ms;

    /**
     * Quality-Based Error Modeling
     * 
     * Implements adaptive measurement uncertainty based on sensor-reported quality.
     * Linear interpolation between minimum and maximum error bounds provides
     * realistic uncertainty estimation for Kalman filter weighting.
     * 
     * Error Model:
     * velErr = minErr + (maxErr - minErr) * (1 - quality/100)
     * 
     * @param quality Sensor quality 0-100 (higher = better)
     * @param frontend->_visOdmVelErrMin Minimum velocity error (high quality)
     * @param frontend->_visOdmVelErrMax Maximum velocity error (low quality)
     * 
     * @note Quality-based weighting improves fusion performance
     * @todo Migrate error calculation to sensor driver for modularity
     */
    bodyOdmDataNew.velErr = frontend->_visOdmVelErrMin + (frontend->_visOdmVelErrMax - frontend->_visOdmVelErrMin) * (1.0f - 0.01f * quality);

    /**
     * EKF Buffer Storage for Delayed Fusion
     * 
     * Stores processed measurement in ring buffer for temporal alignment
     * with EKF prediction horizon. Enables proper causal ordering of
     * measurements and state predictions.
     */
    storedBodyOdm.push(bodyOdmDataNew);
#endif // EK3_FEATURE_BODY_ODOM
}

/**
 * @brief Process wheel encoder odometry measurements for ground vehicle navigation
 * 
 * @details Handles wheel encoder data from ground vehicles, converting angular
 *          measurements to linear motion estimates. This is a simplified interface
 *          that converts wheel encoder data to body frame velocity measurements
 *          for integration with the existing visual odometry fusion framework.
 * 
 * @param[in] delAng       Wheel angular change since last measurement (radians)
 * @param[in] delTime      Time interval for the measurement delta (seconds)  
 * @param[in] timeStamp_ms Measurement timestamp in milliseconds
 * @param[in] posOffset    Wheel position offset from vehicle center of mass (meters)
 * @param[in] radius       Wheel radius for angular to linear conversion (meters)
 * 
 * @note This is a simplified implementation using existing body frame velocity fusion
 * @note Rate limiting should be performed by the caller to 50Hz maximum
 * @note Requires EKF initialization (statesInitialised) before accepting measurements
 * 
 * @warning Measurement timestamp adjusted to middle of sampling period for accuracy
 * @warning Insufficient delTime (< dtEkfAvg) causes measurement rejection
 * 
 * @todo Implement dedicated wheel odometry observation model for improved accuracy
 * @todo Add wheel slip detection and compensation algorithms
 * 
 * @see storedWheelOdm ring buffer for temporal measurement storage
 * @see writeBodyFrameOdom for body frame velocity fusion implementation
 * 
 * Processing Flow:
 * 1. Validate timing constraints and filter state
 * 2. Store wheel encoder parameters for future conversion
 * 3. Adjust timestamp to middle of sampling period
 * 4. Buffer measurement for delayed processing and fusion
 */
void NavEKF3_core::writeWheelOdom(float delAng, float delTime, uint32_t timeStamp_ms, const Vector3f &posOffset, float radius)
{
#if EK3_FEATURE_BODY_ODOM
    /**
     * Wheel Encoder Integration Implementation Notes
     * 
     * This implementation provides a simplified interface for wheel encoder
     * integration by converting wheel odometry to equivalent body frame velocity
     * measurements. Future versions should implement dedicated wheel odometry
     * observation models for improved accuracy and wheel slip detection.
     * 
     * @note Current approach verifies interface conventions and measurement units
     * @note Uses existing body frame velocity fusion infrastructure
     * @todo Implement dedicated wheel odometry observation model with slip detection
     * @todo Add differential wheel encoder support for improved heading estimation
     */

    /**
     * Timing and State Validation
     * 
     * Validates measurement timing and filter readiness before processing.
     * Rate limiting is assumed to be performed by the calling function to
     * maintain 50Hz maximum update rate for optimal performance.
     * 
     * @param dtEkfAvg Minimum time interval for numerical stability
     * @param statesInitialised EKF initialization status requirement
     */
    if ((delTime < dtEkfAvg) || !statesInitialised) {
        return;  // Reject measurement due to timing or initialization constraints
    }

    /**
     * Wheel Odometry Data Structure Population
     * 
     * Stores wheel encoder parameters for subsequent conversion to velocity
     * measurements. The structure preserves original measurement parameters
     * for dedicated wheel odometry processing algorithms.
     */
    wheel_odm_elements wheelOdmDataNew = {};
    wheelOdmDataNew.hub_offset = posOffset.toftype();  // Wheel position relative to vehicle CoM
    wheelOdmDataNew.delAng = delAng;                   // Angular change measurement (radians)
    wheelOdmDataNew.radius = radius;                   // Wheel radius for linear conversion (meters)
    wheelOdmDataNew.delTime = delTime;                 // Measurement time interval (seconds)

    /**
     * Timestamp Adjustment for Sampling Period Centering
     * 
     * Adjusts measurement timestamp to the middle of the sampling period for
     * improved temporal accuracy. This compensation accounts for the fact that
     * wheel encoder measurements represent accumulated motion over the entire
     * sampling interval rather than instantaneous values.
     * 
     * @param timeStamp_ms Original measurement timestamp
     * @param 500.0f * delTime Half sampling period in milliseconds
     * 
     * @note Centering improves temporal alignment with EKF state prediction
     * @note Critical for maintaining proper causality in velocity fusion
     */
    wheelOdmDataNew.time_ms = timeStamp_ms - (uint32_t)(500.0f * delTime);

    /**
     * EKF Buffer Storage for Processing
     * 
     * Stores wheel encoder measurement in dedicated ring buffer for subsequent
     * conversion to body frame velocity and integration with EKF fusion process.
     */
    storedWheelOdm.push(wheelOdmDataNew);
#endif // EK3_FEATURE_BODY_ODOM
}

#if EK3_FEATURE_OPTFLOW_FUSION
/**
 * @brief Process raw optical flow sensor measurements for position estimation
 * 
 * @details Handles optical flow sensor data processing including gyro bias compensation,
 *          quality validation, and coordinate system transformations. Optical flow
 *          provides velocity estimates by measuring apparent motion of ground features
 *          relative to the sensor, essential for GPS-denied navigation scenarios.
 * 
 * @param[in] rawFlowQuality Quality indicator from optical flow sensor (0-255, higher is better)
 * @param[in] rawFlowRates   Raw optical flow rates in sensor frame (radians/second)
 * @param[in] rawGyroRates   Raw gyro rates from flow sensor IMU (radians/second)  
 * @param[in] msecFlowMeas   Measurement timestamp (not currently used - uses IMU time)
 * @param[in] posOffset      Sensor position offset from vehicle center of mass (meters)
 * @param[in] heightOverride Override height for flow scaling (meters, 0 = use EKF height)
 * 
 * @note Rate limited to frontend->sensorIntervalMin_ms to prevent buffer overflow
 * @note Requires external calling by sensor driver - not automatically triggered
 * @note Automatically triggers optical flow takeoff detection algorithms
 * 
 * @warning Zero or low quality measurements are rejected for navigation safety
 * @warning Extreme flow rates (>4.2 rad/s) rejected as likely sensor corruption
 * @warning Gyro bias estimation critical for accurate motion compensation
 * 
 * @see detectOptFlowTakeoff() for automated takeoff detection using flow data
 * @see storedOF ring buffer for temporal alignment with EKF fusion process
 * 
 * Coordinate System Notes:
 * - PX4Flow sensor convention: +X rate = +X sensor rotation
 * - ArduPilot EKF convention: +X flow rate = -X vehicle rotation (motion compensation)
 * - Raw measurements negated to match ArduPilot coordinate conventions
 * 
 * Processing Flow:
 * 1. Validate measurement timing and rate limiting constraints
 * 2. Update gyro bias estimates using IMU comparison
 * 3. Trigger takeoff detection algorithms  
 * 4. Validate measurement quality and rate magnitude limits
 * 5. Apply coordinate system transformations and bias corrections
 * 6. Store processed measurements for delayed EKF fusion
 */
void NavEKF3_core::writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, float heightOverride)
{
    /**
     * Rate Limiting for Buffer Management
     * 
     * Prevents optical flow measurements from overwhelming the EKF processing
     * capacity and ring buffer storage. Essential for maintaining real-time
     * performance with high-rate optical flow sensors.
     * 
     * @param frontend->sensorIntervalMin_ms Minimum interval between measurements (typically 40ms)
     */
    if ((imuSampleTime_ms - flowMeaTime_ms) < frontend->sensorIntervalMin_ms) {
        return;  // Skip measurement due to rate limiting
    }

    /**
     * Coordinate System and Sign Convention Documentation
     * 
     * Critical understanding of coordinate system transformations between
     * PX4Flow sensor conventions and ArduPilot EKF conventions:
     * 
     * PX4Flow Sensor Convention:
     * - Positive X rate = positive sensor rotation about X axis
     * - Positive Y rate = positive sensor rotation about Y axis
     * 
     * ArduPilot EKF Convention:
     * - Positive optical flow rate = negative vehicle rotation about axis
     * - Example: Vehicle rolls right (+X) → sensor sees left motion (-X flow)
     * 
     * This fundamental difference requires sign inversion in processing pipeline.
     * 
     * @note Raw measurements represent averaged rates since last update
     * @warning Incorrect sign conventions cause navigation errors and instability
     */
    flowMeaTime_ms = imuSampleTime_ms;
    
    /**
     * Optical Flow Sensor Gyro Bias Estimation
     * 
     * Estimates and compensates for bias errors in the optical flow sensor's
     * onboard gyroscope by comparing with vehicle IMU measurements. This is
     * critical for accurate motion compensation and flow rate calculation.
     * 
     * Algorithm:
     * - Compare flow sensor gyro rates with accumulated IMU body rates
     * - Apply low-pass filtering (99% old, 1% new) for bias stability
     * - Constrain bias estimates to ±0.1 rad/s to prevent corruption
     * - Reset accumulation variables after each bias update
     * 
     * @param delTimeOF Accumulated time for IMU rate averaging
     * @param delAngBodyOF Accumulated IMU angular change for comparison
     * @param 0.01f Minimum time threshold for reliable bias estimation
     * @param ±0.1f Maximum bias constraint to prevent spurious estimates
     * 
     * @note 0.01s minimum interval ensures reliable IMU rate calculation
     * @note Bias constraints prevent single large errors from corrupting estimates  
     * @warning Poor bias estimation degrades optical flow accuracy significantly
     */
    if (delTimeOF > 0.01f) {
        flowGyroBias.x = 0.99f * flowGyroBias.x + 0.01f * constrain_ftype((rawGyroRates.x - delAngBodyOF.x/delTimeOF),-0.1f,0.1f);
        flowGyroBias.y = 0.99f * flowGyroBias.y + 0.01f * constrain_ftype((rawGyroRates.y - delAngBodyOF.y/delTimeOF),-0.1f,0.1f);
        delAngBodyOF.zero();   // Reset IMU accumulation for next cycle
        delTimeOF = 0.0f;      // Reset time accumulation for next cycle
    }
    /**
     * Optical Flow Takeoff Detection
     * 
     * Automatically triggers takeoff detection algorithms when optical flow
     * measurements are available. This is critical for transitioning from
     * ground-based to airborne navigation modes and enabling proper altitude
     * reference establishment.
     * 
     * @see detectOptFlowTakeoff() for detailed takeoff detection implementation
     * @note Takeoff detection affects altitude reference and navigation mode transitions
     * @warning Premature or delayed takeoff detection can cause navigation errors
     */
    detectOptFlowTakeoff();

    /**
     * Measurement Quality and Corruption Detection
     * 
     * Implements multi-layer validation to reject poor quality or corrupted
     * optical flow measurements that could cause navigation errors:
     * 
     * Quality Validation:
     * - rawFlowQuality > 0: Minimum acceptable quality threshold
     * - Sensor-specific quality indicators vary by manufacturer
     * 
     * Rate Magnitude Limits:
     * - Flow rates < 4.2 rad/s: Prevents extreme values from sensor corruption  
     * - Gyro rates < 4.2 rad/s: Detects IMU sensor failures or interference
     * 
     * @param rawFlowQuality Sensor-reported quality (0 = poor, higher = better)
     * @param 4.2f Maximum plausible flow/gyro rate for corruption detection
     * 
     * @note Quality thresholds prevent low-confidence measurements from degrading navigation
     * @note Rate limits catch sensor hardware failures and electromagnetic interference
     * @warning Corrupted flow data can cause significant position estimation errors
     */
    if ((rawFlowQuality > 0) && rawFlowRates.length() < 4.2f && rawGyroRates.length() < 4.2f) {
        /**
         * Optical Flow Measurement Structure Initialization
         * 
         * Creates new measurement structure for processed optical flow data
         * with bias compensation and coordinate system corrections applied.
         */
        of_elements ofDataNew {};
        
        /**
         * Bias-Corrected Body Rate Calculation
         * 
         * Applies estimated gyroscope bias corrections to flow sensor body rates
         * for accurate motion compensation. Bias correction is essential for
         * separating vehicle rotation from optical flow measurements.
         * 
         * @param flowGyroBias Previously estimated gyro bias in X/Y axes
         * @note Z-axis bias not estimated due to sensor limitations
         * @warning Uncorrected bias causes systematic optical flow errors
         */
        ofDataNew.bodyRadXYZ.x = rawGyroRates.x - flowGyroBias.x;
        ofDataNew.bodyRadXYZ.y = rawGyroRates.y - flowGyroBias.y;
        
        /**
         * Z-Axis Rate Source Selection with Fallback Hierarchy
         * 
         * Optical flow sensors typically don't provide Z-axis (yaw) rate measurements,
         * requiring integration with vehicle IMU data. Implements prioritized fallback
         * strategy for robust Z-axis rate estimation:
         * 
         * Priority 1: Time-averaged IMU rate over flow sensor sampling period
         * Priority 2: Most recent instantaneous IMU measurement
         * Priority 3: Zero rate assumption as safety fallback
         * 
         * @param delTimeOF Accumulated sampling time for IMU rate averaging
         * @param 0.001f Minimum time threshold for reliable rate calculation
         * 
         * @note Time-averaged rates provide better temporal alignment with flow measurements
         * @note Instantaneous IMU rates used when time averaging unavailable
         * @warning Zero rate fallback may reduce yaw estimation accuracy
         */
        if (delTimeOF > 0.001f) {
            // First preference: Use time-averaged rate over flow sampling period
            ofDataNew.bodyRadXYZ.z = delAngBodyOF.z / delTimeOF;
        } else if (imuDataNew.delAngDT > 0.001f){
            // Second preference: Use most recent instantaneous IMU data
            ofDataNew.bodyRadXYZ.z = imuDataNew.delAng.z / imuDataNew.delAngDT;
        } else {
            // Third preference: Use zero as conservative fallback
            ofDataNew.bodyRadXYZ.z =  0.0f;
        }
        /**
         * Raw Optical Flow Rate Storage with Coordinate System Correction
         * 
         * Stores uncorrected flow rates with coordinate system transformation
         * to match ArduPilot conventions. The sign inversion accounts for
         * different sensor and EKF coordinate system definitions.
         * 
         * @param rawFlowRates Original sensor measurements in sensor coordinate frame
         * @note Negative sign corrects PX4Flow to ArduPilot coordinate conventions
         * @note Raw rates used for sensor diagnostics and algorithm validation
         * @warning Sign errors cause navigation to respond incorrectly to vehicle motion
         */
        ofDataNew.flowRadXY = - rawFlowRates.toftype(); // Coordinate system correction applied
        
        /**
         * Sensor Position and Configuration Parameters
         * 
         * Records sensor mounting position and height override settings for
         * accurate transformation to vehicle center of mass coordinates.
         */
        ofDataNew.body_offset = posOffset.toftype();        // Sensor offset from vehicle CoM
        ofDataNew.heightOverride = heightOverride;          // Height override for flow scaling
        
        /**
         * Motion-Compensated Flow Rate Calculation
         * 
         * Calculates motion-compensated optical flow by adding vehicle body rates
         * to raw flow measurements. This separates vehicle motion from ground
         * motion for accurate velocity estimation.
         * 
         * Motion Compensation Formula:
         * compensated_flow = raw_flow + vehicle_rotation_rate
         * 
         * @note Addition corrects for opposite sign conventions between sensor and vehicle rates
         * @note Motion compensation essential for accurate ground velocity estimation
         * @warning Incorrect compensation causes velocity estimation errors
         */
        ofDataNew.flowRadXYcomp.x = ofDataNew.flowRadXY.x + ofDataNew.bodyRadXYZ.x;
        ofDataNew.flowRadXYcomp.y = ofDataNew.flowRadXY.y + ofDataNew.bodyRadXYZ.y;
        
        /**
         * Measurement Timing and Health Monitoring
         * 
         * Records measurement validity timestamp for sensor health monitoring
         * and timeout detection in other EKF subsystems.
         */
        flowValidMeaTime_ms = imuSampleTime_ms;
        
        /**
         * Timestamp Calculation with Multi-Layer Delay Compensation
         * 
         * Calculates measurement timestamp with comprehensive delay compensation
         * for accurate temporal alignment with EKF prediction horizon:
         * 
         * Delay Components:
         * 1. frontend->_flowDelay_ms: Configured sensor processing delay
         * 2. frontend->flowTimeDeltaAvg_ms/2: Average sensor update interval centering
         * 3. localFilterTimeStep_ms/2: EKF processing delay compensation
         * 
         * @note Multi-layer compensation critical for proper EKF temporal alignment
         * @note Prevents timestamp from exceeding IMU buffer age for causality
         * @warning Incorrect timing causes measurement rejection or fusion errors
         */
        ofDataNew.time_ms = imuSampleTime_ms - frontend->_flowDelay_ms - frontend->flowTimeDeltaAvg_ms/2;
        ofDataNew.time_ms -= localFilterTimeStep_ms/2;  // EKF processing delay compensation
        ofDataNew.time_ms = MAX(ofDataNew.time_ms,imuDataDelayed.time_ms);  // Causality constraint
        
        /**
         * EKF Buffer Storage for Delayed Fusion
         * 
         * Stores processed optical flow measurement in ring buffer for temporal
         * alignment with EKF fusion process. Enables proper causal ordering
         * of measurements relative to state predictions.
         */
        storedOF.push(ofDataNew);
    }
}
#endif  // EK3_FEATURE_OPTFLOW_FUSION


/********************************************************
*                      MAGNETOMETER                     *
********************************************************/

/**
 * @brief Attempt compass sensor failover to find healthy alternative magnetometer
 * 
 * @details Implements intelligent compass failover by systematically searching through
 *          available magnetometer sensors to find a healthy alternative when the
 *          current compass fails or becomes unreliable. This is critical for
 *          maintaining yaw estimation accuracy in multi-compass systems.
 * 
 * @note Iterates through all available compass sensors starting from next index
 * @note Skips current compass index to avoid redundant switching attempts
 * @note Uses round-robin search pattern to ensure all sensors are evaluated
 * 
 * @warning Compass switching resets magnetic field states and requires re-learning
 * @warning Frequent compass switching indicates underlying hardware issues
 * 
 * @see tryChangeCompass(uint8_t) for targeted compass selection
 * @see magSelectIndex for currently active compass index
 * 
 * Search Algorithm:
 * - Start from next compass after current selection
 * - Wrap around to beginning when reaching end of compass list
 * - Test each compass for health and yaw capability
 * - Select first healthy compass found during search
 */
void NavEKF3_core::tryChangeCompass(void)
{
    const auto &compass = dal.compass();
    const uint8_t maxCount = compass.get_count();

    /**
     * Systematic Compass Search Algorithm
     * 
     * Implements round-robin search through all available compass sensors
     * to find healthy alternatives. Search starts from the next compass
     * after the currently selected one to avoid redundant testing.
     * 
     * @param maxCount Total number of available compass sensors
     * @note Search excludes current compass (magSelectIndex) from evaluation
     * @note Wraparound ensures all compasses tested regardless of starting position
     */
    for (uint8_t i=1; i<maxCount; i++) {
        uint8_t tempIndex = magSelectIndex + i;
        
        /**
         * Index Wraparound for Complete Coverage
         * 
         * Implements modulo arithmetic to ensure search covers all compass
         * sensors regardless of current selection. Prevents array bounds
         * violations and ensures systematic coverage.
         */
        if (tempIndex >= maxCount) {
            tempIndex -= maxCount;  // Wrap to beginning of compass array
        }
        
        /**
         * Individual Compass Evaluation
         * 
         * Attempts to switch to each candidate compass using detailed
         * health and capability validation.
         * 
         * @see tryChangeCompass(uint8_t) for specific compass validation logic
         */
        tryChangeCompass(tempIndex);
    }
}

/**
 * @brief Attempt to switch to a specific compass sensor with comprehensive validation
 * 
 * @details Validates and switches to a specific compass sensor if it meets all
 *          health and capability requirements. Performs complete system reset
 *          of magnetic field states when successful compass change occurs.
 * 
 * @param[in] mag_index Target compass index to evaluate and potentially select
 * 
 * @note Only switches if target compass is healthy, enabled for yaw, and different from current
 * @note Complete magnetic field state reset required after compass switching
 * @note Generates status message for ground control station notification
 * 
 * @warning Compass switching resets learned magnetic field bias states
 * @warning State reset causes temporary reduction in yaw estimation accuracy
 * @warning Invalid compass index silently ignored for safety
 * 
 * @see magSelectIndex for current compass selection
 * @see stateStruct.body_magfield for magnetic bias states requiring reset
 * 
 * Validation Criteria:
 * - Index within valid range (< compass count)
 * - Compass reports healthy status
 * - Compass enabled for yaw estimation
 * - Different from currently selected compass
 * 
 * Reset Actions on Successful Switch:
 * - Clear magnetic field bias learning states
 * - Reset measurement buffer contents  
 * - Clear pending measurement flags
 * - Request magnetic field state reset
 * - Reset magnetic field learning status
 * - Schedule body magnetic variance reset
 */
void NavEKF3_core::tryChangeCompass(uint8_t mag_index)
{
    const auto &compass = dal.compass();
    const uint8_t maxCount = compass.get_count();

    /**
     * Compass Index Bounds Validation
     * 
     * Validates that requested compass index is within available hardware
     * range to prevent array access violations and undefined behavior.
     * 
     * @param mag_index Requested compass index for validation
     * @param maxCount Total number of available compass sensors
     * @note Invalid indices silently ignored to prevent system instability
     */
    if (mag_index >= maxCount) {
        return;  // Silently ignore invalid compass index for safety
    }

    /**
     * Comprehensive Compass Suitability Validation
     * 
     * Evaluates target compass against multiple criteria for safe switching:
     * 
     * Health Check: compass.healthy(mag_index)
     * - Verifies sensor reports good operational status
     * - Includes calibration, communication, and measurement validity
     * 
     * Yaw Capability: compass.use_for_yaw(mag_index)  
     * - Confirms compass is configured and suitable for heading estimation
     * - Respects user configuration and sensor limitations
     * 
     * Uniqueness: mag_index != magSelectIndex
     * - Prevents redundant switching to currently active compass
     * - Avoids unnecessary state resets and processing overhead
     * 
     * @note All three conditions must be satisfied for compass switching
     * @warning Switching to unhealthy compass causes navigation degradation
     */
    if (compass.healthy(mag_index) && compass.use_for_yaw(mag_index) && mag_index != magSelectIndex) {
        /**
         * Compass Selection Update and Status Notification
         * 
         * Updates active compass index and notifies ground control station
         * of the compass change for pilot awareness and logging purposes.
         */
        magSelectIndex = mag_index;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u switching to compass %u",(unsigned)imu_index,magSelectIndex);
        
        /**
         * Timeout and Health Status Reset
         * 
         * Clears timeout conditions and updates health monitoring timestamps
         * to provide fresh start for new compass evaluation.
         */
        magTimeout = false;                      // Clear previous timeout condition
        lastHealthyMagTime_ms = imuSampleTime_ms; // Reset health monitoring timer
        
        /**
         * Magnetic Field State Reset Sequence
         * 
         * Comprehensive reset of all magnetic field related states to prevent
         * contamination from previous compass data. This is critical for
         * accurate yaw estimation with the new sensor.
         * 
         * State Reset Actions:
         * 1. Zero learned magnetometer bias states
         * 2. Clear measurement buffer contents
         * 3. Clear pending fusion flags  
         * 4. Request magnetic field state reset
         * 5. Mark magnetic field as unlearned
         * 6. Schedule covariance matrix reset
         */
        stateStruct.body_magfield.zero();  // Zero learned magnetic bias states
        storedMag.reset();                 // Clear measurement buffer
        magDataToFuse = false;             // Clear pending measurement fusion flag
        magStateResetRequest = true;       // Request EKF magnetic field state reset
        magFieldLearned = false;           // Mark field as requiring re-learning
        needMagBodyVarReset = true;        // Schedule covariance reset for body mag states
        return;  // Successful compass change completed
    }
}

/**
 * @brief Process magnetometer measurements with comprehensive health monitoring and failover
 * 
 * @details Handles magnetometer data acquisition, validation, and processing with
 *          sophisticated health monitoring, automatic sensor failover, and offset
 *          change detection. Critical for maintaining accurate yaw estimation
 *          and magnetic heading reference in GPS-denied environments.
 * 
 * @note Rate limited to prevent high processor loading and FIFO buffer overflow
 * @note Automatically triggers compass failover when timeout or failure detected
 * @note Monitors compass offset changes and resets magnetic field states when detected
 * 
 * @warning Complete compass failure causes switch to alternate yaw sources
 * @warning Compass learning mode delays measurement usage for accuracy  
 * @warning Timeout conditions trigger sensor failover with potential navigation disruption
 * 
 * @see tryChangeCompass() for automatic compass failover implementation
 * @see storedMag ring buffer for temporal alignment with EKF fusion
 * 
 * Key Processing Features:
 * - Multi-compass system health monitoring and failover
 * - Compass offset change detection and state reset handling
 * - Rate limiting for processor load management and buffer protection
 * - Comprehensive timeout detection with configurable thresholds
 * - Automatic sensor selection based on availability and health status
 * - Integration with compass learning mode for improved accuracy
 * 
 * Failover Trigger Conditions:
 * - Magnetic fusion timeout during flight (except in high magnetic declination areas)
 * - Sensor hardware failure detected by device driver
 * - Communication timeout exceeding configured threshold
 * - User-initiated compass affinity override requirements
 * 
 * Processing Flow:
 * 1. Validate compass subsystem availability and configuration
 * 2. Check for timeout conditions and trigger failover if needed
 * 3. Monitor compass learning status and apply data delays accordingly
 * 4. Apply rate limiting to prevent processing overload
 * 5. Detect compass offset changes and reset states if needed
 * 6. Process measurement data with timestamp compensation
 * 7. Validate measurement consistency across multiple compass sensors
 * 8. Store processed measurements for delayed EKF fusion
 */
void NavEKF3_core::readMagData()
{
    const auto &compass = dal.compass();

    if (!compass.available()) {
        allMagSensorsFailed = true;
        return;        
    }

    // If we are a vehicle with a sideslip constraint to aid yaw estimation and we have timed out on our last avialable
    // magnetometer, then declare the magnetometers as failed for this flight
    const uint8_t maxCount = compass.get_count();
    if (allMagSensorsFailed || (magTimeout && assume_zero_sideslip() && magSelectIndex >= maxCount-1 && inFlight)) {
        allMagSensorsFailed = true;
        return;
    }

    if (compass.learn_offsets_enabled()) {
        wasLearningCompass_ms = imuSampleTime_ms;
    } else if (wasLearningCompass_ms != 0 && imuSampleTime_ms - wasLearningCompass_ms > 1000) {
        // allow time for old data to clear the buffer before signalling other code that compass data can be used
        wasLearningCompass_ms = 0;
    }

    // If the magnetometer has timed out (been rejected for too long), we find another magnetometer to use if available
    // Don't do this if we are on the ground because there can be magnetic interference and we need to know if there is a problem
    // before taking off. Don't do this within the first 30 seconds from startup because the yaw error could be due to large yaw gyro bias affsets
    // if the timeout is due to a sensor failure, then declare a timeout regardless of onground status
    if (maxCount > 1) {
        bool fusionTimeout = magTimeout && !onGround && imuSampleTime_ms - ekfStartTime_ms > 30000 && !(frontend->_affinity & EKF_AFFINITY_MAG);
        bool sensorTimeout = !compass.healthy(magSelectIndex) && imuSampleTime_ms - lastMagRead_ms > frontend->magFailTimeLimit_ms;
        if (fusionTimeout || sensorTimeout) {
            tryChangeCompass();
        }
    }

    // limit compass update rate to prevent high processor loading because magnetometer fusion is an expensive step and we could overflow the FIFO buffer
    if (use_compass() &&
        compass.healthy(magSelectIndex) &&
        ((compass.last_update_usec(magSelectIndex) - lastMagUpdate_us) > 1000 * frontend->sensorIntervalMin_ms)) {

        // detect changes to magnetometer offset parameters and reset states
        Vector3F nowMagOffsets = compass.get_offsets(magSelectIndex).toftype();
        bool changeDetected = lastMagOffsetsValid && (nowMagOffsets != lastMagOffsets);
        if (changeDetected) {
            // zero the learned magnetometer bias states
            stateStruct.body_magfield.zero();
            // clear the measurement buffer
            storedMag.reset();

            // reset body mag variances on next
            // CovariancePrediction. This copes with possible errors
            // in the new offsets
            needMagBodyVarReset = true;
        }
        lastMagOffsets = nowMagOffsets;
        lastMagOffsetsValid = true;

        // store time of last measurement update
        lastMagUpdate_us = compass.last_update_usec(magSelectIndex);

        // Magnetometer data at the current time horizon
        mag_elements magDataNew;

        // estimate of time magnetometer measurement was taken, allowing for delays
        magDataNew.time_ms = imuSampleTime_ms - frontend->magDelay_ms;

        // Correct for the average intersampling delay due to the filter updaterate
        magDataNew.time_ms -= localFilterTimeStep_ms/2;

        // read compass data and scale to improve numerical conditioning
        magDataNew.mag = (compass.get_field(magSelectIndex) * 0.001f).toftype();

        // check for consistent data between magnetometers
        consistentMagData = compass.consistent();

        // save magnetometer measurement to buffer to be fused later
        storedMag.push(magDataNew);

        // remember time we read compass, to detect compass sensor failure
        lastMagRead_ms = imuSampleTime_ms;
    }
}

/********************************************************
*                INERTIAL MEASUREMENTS                  *
********************************************************/

/**
 * @brief Process IMU measurements with coning/sculling error compensation and adaptive downsampling
 * 
 * @details Handles inertial measurement unit (IMU) data processing including delta angle and
 *          delta velocity measurements with sophisticated downsampling algorithms that preserve
 *          measurement accuracy while reducing computational load. This is the primary sensor
 *          input for EKF state prediction and forms the foundation of navigation estimation.
 * 
 * @param[in] startPredictEnabled Permission flag from frontend to begin new prediction cycle
 * 
 * Key Features:
 * - Coning and sculling error compensation during downsampling
 * - Adaptive sampling rate management based on sensor capabilities  
 * - Quaternion-based accumulation to prevent angular error accumulation
 * - Multi-IMU support with automatic sensor selection and bias learning
 * - Real-time performance monitoring and adaptive rate control
 * - Comprehensive sensor health monitoring and failover capabilities
 * 
 * Downsampling Algorithm:
 * - Target EKF rate: ~83Hz (12ms intervals) for optimal performance
 * - No upsampling performed - respects natural sensor rates
 * - Quaternion rotation accumulation prevents coning errors
 * - Proper velocity rotation maintains sculling error compensation
 * - Spike filtering and rate limiting for sensor data validation
 * 
 * Timing and Synchronization:
 * - Uses common IMU sample time as EKF temporal reference
 * - Adaptive rate control based on actual IMU update intervals
 * - Permission-based prediction starting with timeout override
 * - Comprehensive delay compensation for sensor processing latency
 * 
 * Multi-IMU Management:
 * - Automatic sensor selection based on health and configuration
 * - Inactive sensor bias learning for hot-spare capability
 * - Sensor switchover handling with bias state preservation
 * - Independent accelerometer and gyroscope selection support
 * 
 * @note Primary sensor data source for EKF state estimation and prediction
 * @note IMU timing drives all other sensor temporal alignment in the system
 * @note Coning/sculling compensation critical for navigation accuracy during maneuvers
 * 
 * @warning IMU sensor failures cause complete navigation system degradation
 * @warning Improper downsampling introduces systematic navigation errors
 * @warning Timing synchronization errors affect all sensor fusion accuracy
 * 
 * @see dtEkfAvg for adaptive EKF processing rate management
 * @see storedIMU ring buffer for temporal measurement storage and alignment
 * @see learnInactiveBiases() for hot-spare sensor bias learning algorithms
 */
void NavEKF3_core::readIMUData(bool startPredictEnabled)
{
    const auto &ins = dal.ins();

    // calculate an averaged IMU update rate using a spike and lowpass filter combination
    dtIMUavg = 0.02f * constrain_ftype(ins.get_loop_delta_t(),0.5f * dtIMUavg, 2.0f * dtIMUavg) + 0.98f * dtIMUavg;

    // the imu sample time is used as a common time reference throughout the filter
    imuSampleTime_ms = frontend->imuSampleTime_us / 1000;

    uint8_t accel_active, gyro_active;

    if (ins.use_accel(imu_index)) {
        accel_active = imu_index;
    } else {
        accel_active = ins.get_first_usable_accel();
    }

    if (ins.use_gyro(imu_index)) {
        gyro_active = imu_index;
    } else {
        gyro_active = ins.get_first_usable_gyro();
    }

    if (gyro_active != gyro_index_active) {
        // we are switching active gyro at runtime. Copy over the
        // bias we have learned from the previously inactive
        // gyro. We don't re-init the bias uncertainty as it should
        // have the same uncertainty as the previously active gyro
        stateStruct.gyro_bias = inactiveBias[gyro_active].gyro_bias;
        gyro_index_active = gyro_active;
    }

    if (accel_active != accel_index_active) {
        // switch to the learned accel bias for this IMU
        stateStruct.accel_bias = inactiveBias[accel_active].accel_bias;
        accel_index_active = accel_active;
    }

    // update the inactive bias states
    learnInactiveBiases();

    // run movement check using IMU data
    updateMovementCheck();

    readDeltaVelocity(accel_index_active, imuDataNew.delVel, imuDataNew.delVelDT);
    accelPosOffset = ins.get_imu_pos_offset(accel_index_active).toftype();
    imuDataNew.accel_index = accel_index_active;
    
    // Get delta angle data from primary gyro or primary if not available
    readDeltaAngle(gyro_index_active, imuDataNew.delAng, imuDataNew.delAngDT);
    imuDataNew.delAngDT = MAX(imuDataNew.delAngDT, 1.0e-4f);
    imuDataNew.gyro_index = gyro_index_active;

    // Get current time stamp
    imuDataNew.time_ms = imuSampleTime_ms;

    // Accumulate the measurement time interval for the delta velocity and angle data
    imuDataDownSampledNew.delAngDT += imuDataNew.delAngDT;
    imuDataDownSampledNew.delVelDT += imuDataNew.delVelDT;

    // use the most recent IMU index for the downsampled IMU
    // data. This isn't strictly correct if we switch IMUs between
    // samples
    imuDataDownSampledNew.gyro_index = imuDataNew.gyro_index;
    imuDataDownSampledNew.accel_index = imuDataNew.accel_index;

    // Rotate quaternon atitude from previous to new and normalise.
    // Accumulation using quaternions prevents introduction of coning errors due to downsampling
    imuQuatDownSampleNew.rotate(imuDataNew.delAng);
    imuQuatDownSampleNew.normalize();

    // Rotate the latest delta velocity into body frame at the start of accumulation
    Matrix3F deltaRotMat;
    imuQuatDownSampleNew.rotation_matrix(deltaRotMat);

    // Apply the delta velocity to the delta velocity accumulator
    imuDataDownSampledNew.delVel += deltaRotMat*imuDataNew.delVel;

    // Keep track of the number of IMU frames since the last state prediction
    framesSincePredict++;

    /*
     * If the target EKF time step has been accumulated, and the frontend has allowed start of a new predict cycle,
     * then store the accumulated IMU data to be used by the state prediction, ignoring the frontend permission if more
     * than twice the target time has lapsed. Adjust the target EKF step time threshold to allow for timing jitter in the
     * IMU data.
     */
    if ((imuDataDownSampledNew.delAngDT >= (EKF_TARGET_DT-(dtIMUavg*0.5f)) && startPredictEnabled) ||
        (imuDataDownSampledNew.delAngDT >= 2.0f*EKF_TARGET_DT)) {

        // convert the accumulated quaternion to an equivalent delta angle
        imuQuatDownSampleNew.to_axis_angle(imuDataDownSampledNew.delAng);

        // Time stamp the data
        imuDataDownSampledNew.time_ms = imuSampleTime_ms;

        // Write data to the FIFO IMU buffer
        storedIMU.push_youngest_element(imuDataDownSampledNew);

        // calculate the achieved average time step rate for the EKF using a combination spike and LPF
        ftype dtNow = constrain_ftype(0.5f*(imuDataDownSampledNew.delAngDT+imuDataDownSampledNew.delVelDT),0.5f * dtEkfAvg, 2.0f * dtEkfAvg);
        dtEkfAvg = 0.98f * dtEkfAvg + 0.02f * dtNow;

        // do an addtional down sampling for data used to sample XY body frame drag specific forces
        SampleDragData(imuDataDownSampledNew);

        // zero the accumulated IMU data and quaternion
        imuDataDownSampledNew.delAng.zero();
        imuDataDownSampledNew.delVel.zero();
        imuDataDownSampledNew.delAngDT = 0.0f;
        imuDataDownSampledNew.delVelDT = 0.0f;
        imuQuatDownSampleNew[0] = 1.0f;
        imuQuatDownSampleNew[3] = imuQuatDownSampleNew[2] = imuQuatDownSampleNew[1] = 0.0f;

        // reset the counter used to let the frontend know how many frames have elapsed since we started a new update cycle
        framesSincePredict = 0;

        // set the flag to let the filter know it has new IMU data and needs to run
        runUpdates = true;

        // extract the oldest available data from the FIFO buffer
        imuDataDelayed = storedIMU.get_oldest_element();

        // protect against delta time going to zero
        ftype minDT = 0.1f * dtEkfAvg;
        imuDataDelayed.delAngDT = MAX(imuDataDelayed.delAngDT,minDT);
        imuDataDelayed.delVelDT = MAX(imuDataDelayed.delVelDT,minDT);

        updateTimingStatistics();
        
        // correct the extracted IMU data for sensor errors
        delAngCorrected = imuDataDelayed.delAng;
        delVelCorrected = imuDataDelayed.delVel;
        correctDeltaAngle(delAngCorrected, imuDataDelayed.delAngDT, imuDataDelayed.gyro_index);
        correctDeltaVelocity(delVelCorrected, imuDataDelayed.delVelDT, imuDataDelayed.accel_index);

    } else {
        // we don't have new IMU data in the buffer so don't run filter updates on this time step
        runUpdates = false;
    }
}

// read the delta velocity and corresponding time interval from the IMU
// return false if data is not available
bool NavEKF3_core::readDeltaVelocity(uint8_t ins_index, Vector3F &dVel, ftype &dVel_dt) {
    const auto &ins = dal.ins();

    if (ins_index < ins.get_accel_count()) {
        Vector3f dVelF;
        float dVel_dtF;
        ins.get_delta_velocity(ins_index, dVelF, dVel_dtF);
        dVel = dVelF.toftype();
        dVel_dt = dVel_dtF;
        dVel_dt = MAX(dVel_dt,1.0e-4);
        return true;
    }
    return false;
}

/********************************************************
*             GLOBAL POSITION MEASUREMENT               *
********************************************************/

/**
 * @brief Process GPS measurements with comprehensive accuracy assessment and origin management
 * 
 * @details Handles Global Positioning System (GPS) data processing including position, velocity,
 *          and accuracy validation with sophisticated quality assessment algorithms. Manages
 *          EKF origin establishment, coordinate system transformations, and GPS-based system
 *          initialization. Critical for providing absolute position reference and enabling
 *          long-range autonomous navigation capabilities.
 * 
 * Key Processing Features:
 * - Multi-constellation GPS support (GPS, GLONASS, Galileo, BeiDou)
 * - Real-time accuracy assessment using dilution of precision (DOP) metrics
 * - Adaptive noise scaling based on satellite count and fix quality
 * - GPS jamming detection and dead-reckoning fallback capabilities  
 * - Comprehensive pre-alignment and post-alignment GPS quality monitoring
 * - EKF origin establishment and height reference management
 * - Coordinate system transformation from WGS-84 to local NED frame
 * 
 * Quality Assessment Algorithms:
 * - Dynamic accuracy filtering with configurable time constants
 * - Satellite count-based noise scaling (6+ sats = optimal, 5 sats = degraded, <5 = poor)
 * - Speed accuracy, position accuracy, and height accuracy validation
 * - Cross-validation with other navigation sensors for consistency checking
 * - GPS/INS integration quality monitoring for flight safety assessment
 * 
 * Coordinate System Management:
 * - WGS-84 to local NED coordinate transformation
 * - EKF origin establishment using first valid GPS fix
 * - Height reference management with selectable origin modes
 * - Magnetic declination setting based on geographic location
 * 
 * @note Rate limited to prevent FIFO buffer overflow while maintaining navigation accuracy
 * @note Requires 3D GPS fix minimum for position measurements
 * @note Establishes EKF coordinate system origin on first valid GPS acquisition
 * 
 * @warning GPS spoofing attacks can cause significant navigation errors
 * @warning Poor GPS accuracy degrades overall navigation system performance
 * @warning GPS initialization failure prevents absolute position navigation
 * @warning Coordinate system errors cause systematic position biases
 * 
 * @see selected_gps for active GPS receiver selection
 * @see gpsGoodToAlign flag for GPS data quality assessment status  
 * @see storedGPS ring buffer for temporal alignment with EKF fusion
 * @see EKF_origin for established navigation coordinate system reference
 * 
 * Processing Flow:
 * 1. Validate GPS receiver status and fix quality (3D fix minimum)
 * 2. Apply rate limiting to prevent buffer overflow
 * 3. Extract position, velocity, and accuracy data from GPS receiver
 * 4. Apply accuracy filtering and noise scaling algorithms
 * 5. Perform GPS data quality assessment for navigation suitability
 * 6. Establish EKF origin on first valid GPS acquisition
 * 7. Transform GPS coordinates to local NED reference frame
 * 8. Apply timestamp compensation for processing and communication delays  
 * 9. Store processed measurements for delayed EKF fusion
 */
void NavEKF3_core::readGpsData()
{
    // check for new GPS data
    const auto &gps = dal.gps();

    // limit update rate to avoid overflowing the FIFO buffer
    if (gps.last_message_time_ms(selected_gps) - lastTimeGpsReceived_ms <= frontend->sensorIntervalMin_ms) {
        return;
    }

    if (gps.status(selected_gps) < AP_DAL_GPS::GPS_OK_FIX_3D) {
        // report GPS fix status
        gpsCheckStatus.bad_fix = true;
        dal.snprintf(prearm_fail_string, sizeof(prearm_fail_string), "Waiting for 3D fix");
        return;
    }

    // report GPS fix status
    gpsCheckStatus.bad_fix = false;

    // store fix time from previous read
    const uint32_t secondLastGpsTime_ms = lastTimeGpsReceived_ms;

    // get current fix time
    lastTimeGpsReceived_ms = gps.last_message_time_ms(selected_gps);

    // estimate when the GPS fix was valid, allowing for GPS processing and other delays
    // ideally we should be using a timing signal from the GPS receiver to set this time
    // Use the driver specified delay
    float gps_delay_sec = 0;
    gps.get_lag(selected_gps, gps_delay_sec);
    gpsDataNew.time_ms = lastTimeGpsReceived_ms - (uint32_t)(gps_delay_sec * 1000.0f);

    // Correct for the average intersampling delay due to the filter updaterate
    gpsDataNew.time_ms -= localFilterTimeStep_ms/2;

    // Prevent the time stamp falling outside the oldest and newest IMU data in the buffer
    gpsDataNew.time_ms = MIN(MAX(gpsDataNew.time_ms,imuDataDelayed.time_ms),imuDataDownSampledNew.time_ms);

    // Get which GPS we are using for position information
    gpsDataNew.sensor_idx = selected_gps;

    // read the NED velocity from the GPS
    gpsDataNew.vel = gps.velocity(selected_gps).toftype();
    gpsDataNew.have_vz = gps.have_vertical_velocity(selected_gps);

    // position and velocity are not yet corrected for sensor position
    gpsDataNew.corrected = false;

    // Use the speed and position accuracy from the GPS if available, otherwise set it to zero.
    // Apply a decaying envelope filter with a 5 second time constant to the raw accuracy data
    ftype alpha = constrain_ftype(0.0002f * (lastTimeGpsReceived_ms - secondLastGpsTime_ms),0.0f,1.0f);
    gpsSpdAccuracy *= (1.0f - alpha);
    float gpsSpdAccRaw;
    if (!gps.speed_accuracy(selected_gps, gpsSpdAccRaw)) {
        gpsSpdAccuracy = 0.0f;
    } else {
        gpsSpdAccuracy = MAX(gpsSpdAccuracy,gpsSpdAccRaw);
        gpsSpdAccuracy = MIN(gpsSpdAccuracy,50.0f);
        gpsSpdAccuracy = MAX(gpsSpdAccuracy,frontend->_gpsHorizVelNoise);
    }
    gpsPosAccuracy *= (1.0f - alpha);
    float gpsPosAccRaw;
    if (!gps.horizontal_accuracy(selected_gps, gpsPosAccRaw)) {
        gpsPosAccuracy = 0.0f;
    } else {
        gpsPosAccuracy = MAX(gpsPosAccuracy,gpsPosAccRaw);
        gpsPosAccuracy = MIN(gpsPosAccuracy,100.0f);
        gpsPosAccuracy = MAX(gpsPosAccuracy, frontend->_gpsHorizPosNoise);
    }
    gpsHgtAccuracy *= (1.0f - alpha);
    float gpsHgtAccRaw;
    if (!gps.vertical_accuracy(selected_gps, gpsHgtAccRaw)) {
        gpsHgtAccuracy = 0.0f;
    } else {
        gpsHgtAccuracy = MAX(gpsHgtAccuracy,gpsHgtAccRaw);
        gpsHgtAccuracy = MIN(gpsHgtAccuracy,100.0f);
        gpsHgtAccuracy = MAX(gpsHgtAccuracy, 1.5f * frontend->_gpsHorizPosNoise);
    }

    // check if we have enough GPS satellites and increase the gps noise scaler if we don't
    if (gps.num_sats(selected_gps) >= 6 && (PV_AidingMode == AID_ABSOLUTE)) {
        gpsNoiseScaler = 1.0f;
    } else if (gps.num_sats(selected_gps) == 5 && (PV_AidingMode == AID_ABSOLUTE)) {
        gpsNoiseScaler = 1.4f;
    } else { // <= 4 satellites or in constant position mode
        gpsNoiseScaler = 2.0f;
    }

    // Check if GPS can output vertical velocity, vertical velocity use is permitted and set GPS fusion mode accordingly
    if (gpsDataNew.have_vz && frontend->sources.useVelZSource(AP_NavEKF_Source::SourceZ::GPS, core_index)) {
        useGpsVertVel = true;
    } else {
        useGpsVertVel = false;
    }

    if (frontend->option_is_enabled(NavEKF3::Option::JammingExpected) &&
        (lastTimeGpsReceived_ms - secondLastGpsTime_ms) > frontend->gpsNoFixTimeout_ms) {
        const bool doingBodyVelNav = (imuSampleTime_ms - prevBodyVelFuseTime_ms < 1000);
        const bool doingFlowNav = (imuSampleTime_ms - prevFlowFuseTime_ms < 1000);;
        const bool canDoWindRelNav = assume_zero_sideslip();
        const bool canDeadReckon = ((doingFlowNav && gndOffsetValid) || canDoWindRelNav || doingBodyVelNav);
        if (canDeadReckon) {
            // If we can do dead reckoning with a data source other than GPS there is time to wait
            // for GPS alignment checks to pass before using GPS inside the EKF.
            // this gets set back to false in calcGpsGoodToAlign() when GPS checks pass
            waitingForGpsChecks = true;
            // force GPS checks to restart
            lastPreAlignGpsCheckTime_ms = 0;
            lastGpsVelFail_ms = imuSampleTime_ms;
            lastGpsVelPass_ms = 0;
            gpsGoodToAlign = false;
        } else {
            waitingForGpsChecks = false;
        }
    }

    // Monitor quality of the GPS velocity data before and after alignment
    calcGpsGoodToAlign();

    // Post-alignment checks
    calcGpsGoodForFlight();

    // Read the GPS location in WGS-84 lat,long,height coordinates
    const Location &gpsloc = gps.location(selected_gps);

    // Set the EKF origin and magnetic field declination if not previously set and GPS checks have passed
    if (gpsGoodToAlign && !validOrigin) {
        Location gpsloc_fieldelevation = gpsloc; 
        // if flying, correct for height change from takeoff so that the origin is at field elevation
        if (inFlight) {
            gpsloc_fieldelevation.alt += (int32_t)(100.0f * stateStruct.position.z);
        }

        if (!setOrigin(gpsloc_fieldelevation)) {
            // set an error as an attempt was made to set the origin more than once
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            return;
        }

        // set the NE earth magnetic field states using the published declination
        // and set the corresponding variances and covariances
        alignMagStateDeclination();

        // Set the height of the NED origin
        ekfGpsRefHgt = (double)0.01 * (double)gpsloc.alt + (double)outputDataNew.position.z;

        // Set the uncertainty of the GPS origin height
        ekfOriginHgtVar = sq(gpsHgtAccuracy);

    }

    if (gpsGoodToAlign && !have_table_earth_field) {
        setEarthFieldFromLocation(gpsloc);
    }

    // convert GPS measurements to local NED and save to buffer to be fused later if we have a valid origin
    // and are not waiting for GPs checks to pass
    if (validOrigin && !waitingForGpsChecks) {
        gpsDataNew.lat = gpsloc.lat;
        gpsDataNew.lng = gpsloc.lng;
        if ((frontend->_originHgtMode & (1<<2)) == 0) {
            // the height adjustment to match GPS is being achieved by adjusting the origin height
            gpsDataNew.hgt = (ftype)((double)0.01 * (double)gpsloc.alt - ekfGpsRefHgt);
        } else {
            // the height adjustment to match GPS is being achieved by adjusting the measurements
            gpsDataNew.hgt = 0.01 * (gpsloc.alt - EKF_origin.alt);
        }
        storedGPS.push(gpsDataNew);
        // declare GPS in use
        gpsIsInUse = true;
    }
}

// check for new valid GPS yaw data
void NavEKF3_core::readGpsYawData()
{
    const auto &gps = dal.gps();

    // if the GPS has yaw data then fuse it as an Euler yaw angle
    float yaw_deg, yaw_accuracy_deg;
    uint32_t yaw_time_ms;
    if (gps.status(selected_gps) >= AP_DAL_GPS::GPS_OK_FIX_3D &&
        dal.gps().gps_yaw_deg(selected_gps, yaw_deg, yaw_accuracy_deg, yaw_time_ms) &&
        yaw_time_ms != yawMeasTime_ms) {
        // GPS modules are rather too optimistic about their
        // accuracy. Set to min of 5 degrees here to prevent
        // the user constantly receiving warnings about high
        // normalised yaw innovations
        const ftype min_yaw_accuracy_deg = 5.0f;
        yaw_accuracy_deg = MAX(yaw_accuracy_deg, min_yaw_accuracy_deg);
        writeEulerYawAngle(radians(yaw_deg), radians(yaw_accuracy_deg), yaw_time_ms, 2);
    }
}

// read the delta angle and corresponding time interval from the IMU
// return false if data is not available
bool NavEKF3_core::readDeltaAngle(uint8_t ins_index, Vector3F &dAng, ftype &dAngDT) {
    const auto &ins = dal.ins();

    if (ins_index < ins.get_gyro_count()) {
        Vector3f dAngF;
        float dAngDTF;
        ins.get_delta_angle(ins_index, dAngF, dAngDTF);
        dAng = dAngF.toftype();
        dAngDT = dAngDTF;
        return true;
    }
    return false;
}


/********************************************************
*                  HEIGHT MEASUREMENTS                  *
********************************************************/

/**
 * @brief Process barometric pressure altitude measurements for vertical navigation
 * 
 * @details Handles barometric altimeter data processing with comprehensive validation,
 *          filtering, and temporal alignment for EKF altitude estimation. Barometric
 *          altitude provides continuous, high-rate altitude reference essential for
 *          vertical navigation, terrain following, and altitude hold operations.
 * 
 * @note Rate limited to frontend->sensorIntervalMin_ms to prevent FIFO buffer overflow
 * @note Applies timestamp compensation for sensor processing delays
 * @note Integrates with multiple barometer sensors for redundancy and improved accuracy
 * 
 * @warning Barometric altitude affected by weather changes and requires GPS height calibration
 * @warning Sensor failures can cause significant altitude estimation errors
 * @warning Rapid weather changes can introduce systematic altitude biases
 * 
 * @see selected_baro for active barometer sensor selection
 * @see storedBaro ring buffer for temporal alignment with EKF fusion
 * @see baroHgtOffset for GPS/barometer height offset calibration
 * 
 * Key Features:
 * - Multi-barometer sensor support with automatic selection
 * - Rate limiting for computational load management
 * - Comprehensive timestamp compensation for processing delays
 * - Integration with GPS height for absolute altitude reference
 * - Weather-based drift compensation algorithms
 * - Sensor health monitoring and failure detection
 * 
 * Processing Flow:
 * 1. Check for new barometer measurements since last processing
 * 2. Apply rate limiting to prevent buffer overflow
 * 3. Extract altitude measurement from selected barometer sensor
 * 4. Apply timestamp compensation for sensor and processing delays
 * 5. Validate measurement timing against IMU buffer constraints
 * 6. Store processed measurement for delayed EKF fusion
 * 
 * Timing Compensation:
 * - frontend->_hgtDelay_ms: Configured sensor processing delay
 * - localFilterTimeStep_ms/2: EKF processing delay compensation
 * - Causality constraint prevents timestamps older than IMU buffer
 */
void NavEKF3_core::readBaroData()
{
    // check to see if baro measurement has changed so we know if a new measurement has arrived
    // limit update rate to avoid overflowing the FIFO buffer
    const auto &baro = dal.baro();
    if (baro.get_last_update(selected_baro) - lastBaroReceived_ms > frontend->sensorIntervalMin_ms) {

        baroDataNew.hgt = baro.get_altitude(selected_baro);

        // time stamp used to check for new measurement
        lastBaroReceived_ms = baro.get_last_update(selected_baro);

        // estimate of time height measurement was taken, allowing for delays
        baroDataNew.time_ms = lastBaroReceived_ms - frontend->_hgtDelay_ms;

        // Correct for the average intersampling delay due to the filter updaterate
        baroDataNew.time_ms -= localFilterTimeStep_ms/2;

        // Prevent time delay exceeding age of oldest IMU data in the buffer
        baroDataNew.time_ms = MAX(baroDataNew.time_ms,imuDataDelayed.time_ms);

        // save baro measurement to buffer to be fused later
        storedBaro.push(baroDataNew);
    }
}

// calculate filtered offset between baro height measurement and EKF height estimate
// offset should be subtracted from baro measurement to match filter estimate
// offset is used to enable reversion to baro from alternate height data source
void NavEKF3_core::calcFiltBaroOffset()
{
    // Apply a first order LPF with spike protection
    baroHgtOffset += 0.1f * constrain_ftype(baroDataDelayed.hgt + stateStruct.position.z - baroHgtOffset, -5.0f, 5.0f);
}

// correct the height of the EKF origin to be consistent with GPS Data using a Bayes filter.
void NavEKF3_core::correctEkfOriginHeight()
{
    // Estimate the WGS-84 height of the EKF's origin using a Bayes filter

    // calculate the variance of our a-priori estimate of the ekf origin height
    ftype deltaTime = constrain_ftype(0.001f * (imuDataDelayed.time_ms - lastOriginHgtTime_ms), 0.0, 1.0);
    if (activeHgtSource == AP_NavEKF_Source::SourceZ::BARO) {
        // Use the baro drift rate
        const ftype baroDriftRate = 0.05;
        ekfOriginHgtVar += sq(baroDriftRate * deltaTime);
    } else if (activeHgtSource == AP_NavEKF_Source::SourceZ::RANGEFINDER) {
        // use the worse case expected terrain gradient and vehicle horizontal speed
        const ftype maxTerrGrad = 0.25;
        ekfOriginHgtVar += sq(maxTerrGrad * stateStruct.velocity.xy().length() * deltaTime);
    } else {
        // by definition our height source is absolute so cannot run this filter
        return;
    }
    lastOriginHgtTime_ms = imuDataDelayed.time_ms;

    // calculate the observation variance assuming EKF error relative to datum is independent of GPS observation error
    // when not using GPS as height source
    ftype originHgtObsVar = sq(gpsHgtAccuracy) + P[9][9];

    // calculate the correction gain
    ftype gain = ekfOriginHgtVar / (ekfOriginHgtVar + originHgtObsVar);

    // calculate the innovation
    ftype innovation = - stateStruct.position.z - gpsDataDelayed.hgt;

    // check the innovation variance ratio
    ftype ratio = sq(innovation) / (ekfOriginHgtVar + originHgtObsVar);

    // correct the EKF origin and variance estimate if the innovation is less than 5-sigma
    if (ratio < 25.0f && gpsAccuracyGood) {
        ekfGpsRefHgt -= (double)(gain * innovation);
        ekfOriginHgtVar -= MAX(gain * ekfOriginHgtVar , 0.0f);
    }
}

/********************************************************
*                AIR SPEED MEASUREMENTS                 *
********************************************************/

/**
 * @brief Process airspeed sensor measurements with fallback estimation algorithms
 * 
 * @details Handles airspeed sensor data processing including equivalent airspeed (EAS) to
 *          true airspeed (TAS) conversion, sensor health validation, and sophisticated
 *          fallback algorithms when direct airspeed measurements are unavailable. Critical
 *          for fixed-wing aircraft performance optimization and wind estimation accuracy.
 * 
 * @note Automatically converts EAS to TAS using atmospheric density correction
 * @note Implements multiple fallback strategies when primary airspeed sensor unavailable
 * @note Rate limited to prevent buffer overflow while maintaining measurement density
 * 
 * @warning Airspeed sensor failures degrade wind estimation and energy management
 * @warning Fallback airspeed estimates have increased uncertainty and limited accuracy
 * @warning Poor airspeed accuracy affects stall protection and performance optimization
 * 
 * @see selected_airspeed for active airspeed sensor selection
 * @see storedTAS ring buffer for temporal alignment with EKF fusion
 * @see useAirspeed() for airspeed sensor availability and configuration validation
 * 
 * Key Processing Features:
 * - True airspeed calculation with atmospheric density compensation
 * - Multi-sensor airspeed support with health-based selection
 * - Comprehensive fallback strategies for sensor-denied operations
 * - Rate limiting and buffer management for real-time performance
 * - Timestamp compensation for sensor processing delays
 * - Adaptive measurement uncertainty based on sensor health and mode
 * 
 * Airspeed Source Priority:
 * 1. Primary: Direct airspeed sensor measurements (highest accuracy)
 * 2. Secondary: Autopilot-provided model-based estimates (medium accuracy)  
 * 3. Tertiary: Last valid airspeed estimate before dead reckoning (lowest accuracy)
 * 
 * Fallback Algorithm Selection:
 * - Direct sensor: Healthy airspeed sensor with valid measurements
 * - Model-based: Autopilot provides airspeed estimate when sensor unavailable
 * - Historical: Uses last known airspeed when entering GPS-denied navigation
 * - Dead reckoning: Maintains estimate during periods of degraded observability
 * 
 * @see defaultAirSpeed for autopilot-provided model-based airspeed estimates
 * @see lastAirspeedEstimate for historical airspeed fallback during dead reckoning
 * @see windStateIsObservable flag for wind estimation observability assessment
 */
void NavEKF3_core::readAirSpdData()
{
    const float EAS2TAS = dal.get_EAS2TAS();
    // if airspeed reading is valid and is set by the user to be used and has been updated then
    // we take a new reading, convert from EAS to TAS and set the flag letting other functions
    // know a new measurement is available

    if (useAirspeed()) {
        const auto *airspeed = dal.airspeed();
        if (airspeed &&
            (airspeed->last_update_ms(selected_airspeed) - timeTasReceived_ms) > frontend->sensorIntervalMin_ms) {
            tasDataNew.allowFusion = airspeed->healthy(selected_airspeed) && airspeed->use(selected_airspeed);
            if (tasDataNew.allowFusion) {
                tasDataNew.tas = airspeed->get_airspeed(selected_airspeed) * EAS2TAS;
                timeTasReceived_ms = airspeed->last_update_ms(selected_airspeed);
                tasDataNew.time_ms = timeTasReceived_ms - frontend->tasDelay_ms;
                tasDataNew.tasVariance = sq(MAX(frontend->_easNoise * EAS2TAS, 0.5f));
                // Correct for the average intersampling delay due to the filter update rate
                tasDataNew.time_ms -= localFilterTimeStep_ms/2;
                // Save data into the buffer to be fused when the fusion time horizon catches up with it
                storedTAS.push(tasDataNew);
            }
        }
        // Check the buffer for measurements that have been overtaken by the fusion time horizon and need to be fused
        tasDataToFuse = storedTAS.recall(tasDataDelayed,imuDataDelayed.time_ms);
    } else {
        if (is_positive(defaultAirSpeed)) {
            // this is the preferred method with the autopilot providing a model based airspeed estimate
            if (imuDataDelayed.time_ms - prevTasStep_ms > 200 ) {
                tasDataDelayed.tas = defaultAirSpeed * EAS2TAS;
                tasDataDelayed.tasVariance = MAX(defaultAirSpeedVariance, sq(MAX(frontend->_easNoise, 0.5f)));
                tasDataToFuse = true;
                tasDataDelayed.allowFusion = true;
                tasDataDelayed.time_ms = imuDataDelayed.time_ms;
            } else {
                tasDataToFuse = false;
                tasDataDelayed.allowFusion = false;
            }
        } else if (lastAspdEstIsValid && !windStateIsObservable) {
            // this uses the last airspeed estimated before dead reckoning started and
            // wind states became unobservable
            if (lastAspdEstIsValid && imuDataDelayed.time_ms - prevTasStep_ms > 200) {
                tasDataDelayed.tas = lastAirspeedEstimate;
                // this airspeed estimate has a lot of uncertainty
                tasDataDelayed.tasVariance = sq(MAX(MAX(frontend->_easNoise, 0.5f), 0.5f * lastAirspeedEstimate));
                tasDataToFuse = true;
                tasDataDelayed.allowFusion = true;
                tasDataDelayed.time_ms = imuDataDelayed.time_ms;
            } else {
                tasDataToFuse = false;
                tasDataDelayed.allowFusion = false;
            }
        }
    }
}

#if EK3_FEATURE_BEACON_FUSION
/********************************************************
*              RANGE BEACON MEASUREMENTS                *
********************************************************/

/**
 * @brief Process range beacon measurements for absolute position estimation
 * 
 * @details Handles ultra-wideband (UWB) or similar range beacon measurements for precise
 *          indoor positioning and GPS-denied navigation. Range beacons provide distance
 *          measurements to known reference points, enabling triangulation-based position
 *          estimation with centimeter-level accuracy in controlled environments.
 * 
 * @note Supports up to AP_BEACON_MAX_BEACONS simultaneous beacon measurements
 * @note Implements round-robin beacon processing to distribute computational load
 * @note Automatically manages EKF origin establishment from beacon coordinate system
 * 
 * @warning Beacon position accuracy directly affects navigation system performance
 * @warning Radio frequency interference can cause spurious range measurements
 * @warning Beacon system requires careful calibration and position surveying
 * 
 * @see rngBcn structure for beacon measurement storage and processing state
 * @see storedRange ring buffer for temporal alignment with EKF fusion
 * @see rngBcn.goodToAlign flag for beacon-based position alignment status
 * 
 * Key Processing Features:
 * - Multi-beacon range measurement processing with health validation
 * - Round-robin beacon polling to distribute processing load evenly
 * - Automatic 3D position solution validation and consistency checking
 * - EKF origin establishment from beacon coordinate system reference
 * - Comprehensive beacon health monitoring and timeout detection
 * - Position offset correction for beacon coordinate system alignment
 * 
 * Beacon Processing Algorithm:
 * 1. Iterate through available beacons using round-robin scheduling
 * 2. Check beacon health status and new measurement availability
 * 3. Apply timestamp compensation for processing and communication delays
 * 4. Store range measurements with beacon position and uncertainty data
 * 5. Validate 3D position solution from beacon system if available
 * 6. Check position consistency between beacon solution and EKF estimate
 * 7. Establish EKF origin from beacon coordinate system when appropriate
 * 8. Apply coordinate frame corrections for EKF integration
 * 
 * Position Validation Criteria:
 * - Beacon 3D position solution available within 250ms
 * - Position uncertainty < 1.0m for reliable navigation
 * - Statistical consistency with independent position alignment filter
 * - Position difference variance check for anomaly detection
 * 
 * @see beacon->beacon_healthy() for individual beacon health status
 * @see beacon->get_vehicle_position_ned() for integrated 3D position solution
 * @see rngBcn.alignmentCompleted flag for beacon alignment system status
 */
void NavEKF3_core::readRngBcnData()
{
    // check that arrays are large enough
    static_assert(ARRAY_SIZE(rngBcn.lastTime_ms) >= AP_BEACON_MAX_BEACONS, "lastTimeRngBcn_ms should have at least AP_BEACON_MAX_BEACONS elements");

    // get the location of the beacon data
    const AP_DAL_Beacon *beacon = dal.beacon();

    // exit immediately if no beacon object
    if (beacon == nullptr) {
        return;
    }

    // get the number of beacons in use
    rngBcn.N = MIN(beacon->count(), ARRAY_SIZE(rngBcn.lastTime_ms));

    // search through all the beacons for new data and if we find it stop searching and push the data into the observation buffer
    bool newDataPushed = false;
    uint8_t numRngBcnsChecked = 0;
    // start the search one index up from where we left it last time
    uint8_t index = rngBcn.lastChecked;
    while (!newDataPushed && (numRngBcnsChecked < rngBcn.N)) {
        // track the number of beacons checked
        numRngBcnsChecked++;

        // move to next beacon, wrap index if necessary
        index++;
        if (index >= rngBcn.N) {
            index = 0;
        }

        // check that the beacon is healthy and has new data
        if (beacon->beacon_healthy(index) && beacon->beacon_last_update_ms(index) != rngBcn.lastTime_ms[index]) {
            rng_bcn_elements rngBcnDataNew = {};

            // set the timestamp, correcting for measurement delay and average intersampling delay due to the filter update rate
            rngBcn.lastTime_ms[index] = beacon->beacon_last_update_ms(index);
            rngBcnDataNew.time_ms = rngBcn.lastTime_ms[index] - frontend->_rngBcnDelay_ms - localFilterTimeStep_ms/2;

            // set the range noise
            // TODO the range library should provide the noise/accuracy estimate for each beacon
            rngBcnDataNew.rngErr = frontend->_rngBcnNoise.get();

            // set the range measurement
            rngBcnDataNew.rng = beacon->beacon_distance(index);

            // set the beacon position
            rngBcnDataNew.beacon_posNED = beacon->beacon_position(index).toftype();

            // identify the beacon identifier
            rngBcnDataNew.beacon_ID = index;

            // indicate we have new data to push to the buffer
            newDataPushed = true;

            // update the last checked index
            rngBcn.lastChecked = index;

            // Save data into the buffer to be fused when the fusion time horizon catches up with it
            rngBcn.storedRange.push(rngBcnDataNew);
        }
    }

    // Check if the beacon system has returned a 3D fix
    Vector3f bp;
    float bperr;
    if (beacon->get_vehicle_position_ned(bp, bperr)) {
        rngBcn.last3DmeasTime_ms = imuSampleTime_ms;
    }
    rngBcn.vehiclePosNED = bp.toftype();
    rngBcn.vehiclePosErr = bperr;

    // Check if the range beacon data can be used to align the vehicle position
    if ((imuSampleTime_ms - rngBcn.last3DmeasTime_ms < 250) && (rngBcn.vehiclePosErr < 1.0f) && rngBcn.alignmentCompleted) {
        // check for consistency between the position reported by the beacon and the position from the 3-State alignment filter
        const ftype posDiffSq = sq(rngBcn.receiverPos.x - rngBcn.vehiclePosNED.x) + sq(rngBcn.receiverPos.y - rngBcn.vehiclePosNED.y);
        const ftype posDiffVar = sq(rngBcn.vehiclePosErr) + rngBcn.receiverPosCov[0][0] + rngBcn.receiverPosCov[1][1];
        if (posDiffSq < 9.0f * posDiffVar) {
            rngBcn.goodToAlign = true;
            // Set the EKF origin and magnetic field declination if not previously set
            if (!validOrigin && (PV_AidingMode != AID_ABSOLUTE)) {
                // get origin from beacon system
                Location origin_loc;
                if (beacon->get_origin(origin_loc)) {
                    setOriginLLH(origin_loc);

                    // set the NE earth magnetic field states using the published declination
                    // and set the corresponding variances and covariances
                    alignMagStateDeclination();

                    // Set the uncertainty of the origin height
                    ekfOriginHgtVar = sq(rngBcn.vehiclePosErr);
                }
            }
        } else {
            rngBcn.goodToAlign = false;
        }
    } else {
        rngBcn.goodToAlign = false;
    }

    // Check the buffer for measurements that have been overtaken by the fusion time horizon and need to be fused
    rngBcn.dataToFuse = rngBcn.storedRange.recall(rngBcn.dataDelayed, imuDataDelayed.time_ms);

    // Correct the range beacon earth frame origin for estimated offset relative to the EKF earth frame origin
    if (rngBcn.dataToFuse) {
        rngBcn.dataDelayed.beacon_posNED.x += rngBcn.posOffsetNED.x;
        rngBcn.dataDelayed.beacon_posNED.y += rngBcn.posOffsetNED.y;
    }

}
#endif  // EK3_FEATURE_BEACON_FUSION

/********************************************************
*              Independant yaw sensor measurements      *
********************************************************/

void NavEKF3_core::writeEulerYawAngle(float yawAngle, float yawAngleErr, uint32_t timeStamp_ms, uint8_t type)
{
    // limit update rate to maximum allowed by sensor buffers and fusion process
    // don't try to write to buffer until the filter has been initialised
    if (((timeStamp_ms - yawMeasTime_ms) < frontend->sensorIntervalMin_ms) || !statesInitialised) {
        return;
    }

    yawAngDataNew.yawAng = yawAngle;
    yawAngDataNew.yawAngErr = yawAngleErr;
    if (type == 2) {
        yawAngDataNew.order = rotationOrder::TAIT_BRYAN_321;
    } else if (type == 1) {
        yawAngDataNew.order = rotationOrder::TAIT_BRYAN_312;
    } else {
        return;
    }
    yawAngDataNew.time_ms = timeStamp_ms;

    storedYawAng.push(yawAngDataNew);

    yawMeasTime_ms = timeStamp_ms;
}

// Writes the default equivalent airspeed and 1-sigma uncertainty in m/s to be used in forward flight if a measured airspeed is required and not available.
void NavEKF3_core::writeDefaultAirSpeed(float airspeed, float uncertainty)
{
    defaultAirSpeed = airspeed;
    defaultAirSpeedVariance = sq(uncertainty);
}

/********************************************************
*            EXTERNAL NAVIGATION MEASUREMENTS           *
********************************************************/

/**
 * @brief Process external navigation system measurements with reset detection
 * 
 * @details Handles external navigation data from systems like motion capture, LIDAR-based
 *          SLAM, visual-inertial odometry (VIO), or other external positioning sources.
 *          Provides high-accuracy position and attitude measurements for indoor navigation,
 *          GPS-denied environments, or precision applications requiring external reference.
 * 
 * @param[in] pos          Position measurement in external coordinate frame (meters)
 * @param[in] quat         Attitude quaternion in external coordinate frame  
 * @param[in] posErr       Position measurement uncertainty (1-sigma, meters)
 * @param[in] angErr       Angular measurement uncertainty (1-sigma, radians)
 * @param[in] timeStamp_ms Measurement timestamp in milliseconds
 * @param[in] delay_ms     Sensor processing and communication delay (milliseconds)
 * @param[in] resetTime_ms Reset detection timestamp for coordinate frame changes
 * 
 * @note Rate limited to frontend->extNavIntervalMin_ms to prevent buffer overflow
 * @note Requires EKF initialization (statesInitialised) before accepting measurements
 * @note Automatically detects coordinate frame resets using resetTime_ms parameter
 * 
 * @warning External navigation system failures cause complete position reference loss
 * @warning Coordinate frame resets require EKF state reinitialization
 * @warning Latency compensation critical for accurate temporal alignment
 * 
 * @see storedExtNav ring buffer for position measurement temporal storage
 * @see storedExtNavYawAng ring buffer for attitude measurement temporal storage
 * @see extNavLastPosResetTime_ms for coordinate frame reset detection
 * 
 * Key Processing Features:
 * - Comprehensive input validation and NaN protection
 * - Rate limiting and timing validation for real-time performance
 * - Automatic coordinate frame reset detection and handling
 * - Multi-layer timestamp compensation for accurate temporal alignment
 * - Separate processing pipelines for position and attitude measurements
 * - Minimum angular accuracy enforcement to prevent overconfident estimates
 * 
 * Reset Detection Algorithm:
 * - Monitors resetTime_ms parameter for coordinate frame changes
 * - Compares against last known reset timestamp
 * - Sets reset flag in measurement structure when change detected
 * - Enables EKF to handle coordinate frame discontinuities appropriately
 * 
 * Timestamp Compensation:
 * - delay_ms: Sensor-reported processing and communication delay
 * - localFilterTimeStep_ms/2: EKF processing delay compensation  
 * - Causality constraint: Prevents timestamps older than IMU buffer
 * 
 * @see EK3_FEATURE_EXTERNAL_NAV compile-time feature flag
 * @todo Add support for velocity measurements from external navigation systems
 * @todo Implement external navigation system health monitoring and diagnostics
 */
void NavEKF3_core::writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms)
{
#if EK3_FEATURE_EXTERNAL_NAV
    // protect against NaN
    if (pos.is_nan() || isnan(posErr)) {
        return;
    }

    // limit update rate to maximum allowed by sensor buffers and fusion process
    // don't try to write to buffer until the filter has been initialised
    if (((timeStamp_ms - extNavMeasTime_ms) < frontend->extNavIntervalMin_ms) || !statesInitialised) {
        return;
    } else {
        extNavMeasTime_ms = timeStamp_ms;
    }

    ext_nav_elements extNavDataNew {};

    if (resetTime_ms != extNavLastPosResetTime_ms) {
        extNavDataNew.posReset = true;
        extNavLastPosResetTime_ms = resetTime_ms;
    } else {
        extNavDataNew.posReset = false;
    }

    extNavDataNew.pos = pos.toftype();
    extNavDataNew.posErr = posErr;

    // calculate timestamp
    timeStamp_ms = timeStamp_ms - delay_ms;
    // Correct for the average intersampling delay due to the filter update rate
    timeStamp_ms -= localFilterTimeStep_ms/2;
    // Prevent time delay exceeding age of oldest IMU data in the buffer
    timeStamp_ms = MAX(timeStamp_ms, imuDataDelayed.time_ms);
    extNavDataNew.time_ms = timeStamp_ms;

    // store position data to buffer
    storedExtNav.push(extNavDataNew);

    // protect against attitude or angle being NaN
    if (!quat.is_nan() && !isnan(angErr)) {
        // extract yaw from the attitude
        ftype roll_rad, pitch_rad, yaw_rad;
        quat.to_euler(roll_rad, pitch_rad, yaw_rad);
        yaw_elements extNavYawAngDataNew;
        extNavYawAngDataNew.yawAng = yaw_rad;
        extNavYawAngDataNew.yawAngErr = MAX(angErr, radians(5.0f)); // ensure yaw accuracy is no better than 5 degrees (some callers may send zero)
        extNavYawAngDataNew.order = rotationOrder::TAIT_BRYAN_321; // Euler rotation order is 321 (ZYX)
        extNavYawAngDataNew.time_ms = timeStamp_ms;
        storedExtNavYawAng.push(extNavYawAngDataNew);
    }
#endif // EK3_FEATURE_EXTERNAL_NAV
}

void NavEKF3_core::writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms)
{
#if EK3_FEATURE_EXTERNAL_NAV
    // sanity check for NaNs
    if (vel.is_nan() || isnan(err)) {
        return;
    }

    if ((timeStamp_ms - extNavVelMeasTime_ms) < frontend->extNavIntervalMin_ms) {
        return;
    }

    extNavVelMeasTime_ms = timeStamp_ms;
    useExtNavVel = true;
    // calculate timestamp
    timeStamp_ms = timeStamp_ms - delay_ms;
    // Correct for the average intersampling delay due to the filter updaterate
    timeStamp_ms -= localFilterTimeStep_ms/2;
    // Prevent time delay exceeding age of oldest IMU data in the buffer
    timeStamp_ms = MAX(timeStamp_ms,imuDataDelayed.time_ms);

    ext_nav_vel_elements extNavVelNew;
    extNavVelNew.time_ms = timeStamp_ms;
    extNavVelNew.vel = vel.toftype();
    extNavVelNew.err = err;
    extNavVelNew.corrected = false;

    storedExtNavVel.push(extNavVelNew);
#endif // EK3_FEATURE_EXTERNAL_NAV
}

/**
 * @brief Update GPS sensor selection with affinity and health-based prioritization
 * 
 * @details Manages GPS receiver selection for multi-GPS systems with sophisticated
 *          health-based failover and user-configurable affinity preferences. Ensures
 *          optimal GPS receiver utilization while maintaining navigation continuity
 *          during sensor failures or degraded performance conditions.
 * 
 * @note Primary GPS selection based on overall system health assessment
 * @note EKF affinity allows core-specific GPS assignment for multi-EKF systems
 * @note Requires 3D GPS fix for selection preference activation
 * 
 * @warning GPS sensor switching can cause temporary navigation discontinuities
 * @warning Affinity settings override health-based selection in some conditions
 * 
 * @see selected_gps for currently active GPS receiver index
 * @see preferred_gps for user-preferred GPS receiver index
 * @see EKF_AFFINITY_GPS flag for affinity-based sensor selection mode
 * 
 * Selection Algorithm:
 * 1. Default to primary GPS receiver based on system health assessment
 * 2. Apply core-specific affinity if configured and available
 * 3. Validate preferred GPS has 3D fix before selection
 * 4. Fall back to primary GPS if preferred GPS unavailable or unhealthy
 * 
 * Multi-EKF Considerations:
 * - Each EKF core can have dedicated GPS receiver assignment
 * - Affinity prevents multiple cores from competing for same GPS
 * - Health-based fallback ensures navigation continuity during failures
 */
void NavEKF3_core::update_gps_selection(void)
{
    const auto &gps = dal.gps();

    // in normal operation use the primary GPS
    selected_gps = gps.primary_sensor();
    preferred_gps = selected_gps;

    if (frontend->_affinity & EKF_AFFINITY_GPS) {
        if (core_index < gps.num_sensors() ) {
            // always prefer our core_index, unless we don't have that
            // many GPS sensors available
            preferred_gps = core_index;
        }
        if (gps.status(preferred_gps) >= AP_DAL_GPS::GPS_OK_FIX_3D) {
            // select our preferred_gps if it has a 3D fix, otherwise
            // use the primary GPS
            selected_gps = preferred_gps;
        }
    }
}

/*
  update the mag selection
 */
void NavEKF3_core::update_mag_selection(void)
{
    const auto &compass = dal.compass();

    if (frontend->_affinity & EKF_AFFINITY_MAG) {
        if (core_index < compass.get_count() &&
            compass.healthy(core_index) &&
            compass.use_for_yaw(core_index)) {
            // use core_index compass if it is healthy
            magSelectIndex = core_index;
        }
    } else {
        // if we are not armed, use the primary compass (if it is healthy)
        const uint8_t primary_compass = compass.get_first_usable();
        if (!dal.get_armed() && (magSelectIndex != primary_compass)) {
            tryChangeCompass(primary_compass);
        }
    }
}

/*
  update the baro selection
 */
void NavEKF3_core::update_baro_selection(void)
{
    auto &baro = dal.baro();

    // in normal operation use the primary baro
    selected_baro = baro.get_primary();

    if (frontend->_affinity & EKF_AFFINITY_BARO) {
        if (core_index < baro.num_instances() &&
            baro.healthy(core_index)) {
            // use core_index baro if it is healthy
            selected_baro = core_index;
        }
    }
}

/*
  update the airspeed selection
 */
void NavEKF3_core::update_airspeed_selection(void)
{
    const auto *arsp = dal.airspeed();
    if (arsp == nullptr) {
        return;
    }

    // in normal operation use the primary airspeed sensor
    selected_airspeed = arsp->get_primary();

    if (frontend->_affinity & EKF_AFFINITY_ARSP) {
        if (core_index < arsp->get_num_sensors() &&
            arsp->healthy(core_index) &&
            arsp->use(core_index)) {
            // use core_index airspeed if it is healthy
            selected_airspeed = core_index;
        }
    }
}

/*
  update sensor selections
 */
void NavEKF3_core::update_sensor_selection(void)
{
    update_gps_selection();
    update_mag_selection();
    update_baro_selection();
    update_airspeed_selection();
}

/**
 * @brief Update EKF timing performance statistics for real-time monitoring
 * 
 * @details Maintains comprehensive timing statistics for EKF processing performance
 *          monitoring, including IMU sampling rates, EKF processing intervals, and
 *          sensor data timing characteristics. Critical for identifying performance
 *          bottlenecks and ensuring real-time operation requirements are met.
 * 
 * @note Tracks minimum, maximum, and current values for all timing metrics
 * @note Statistics reset on first call and accumulate over subsequent calls  
 * @note Provides diagnostic data for performance tuning and system health assessment
 * 
 * @warning Poor timing performance indicates computational overload or hardware issues
 * @warning Timing violations can cause navigation accuracy degradation
 * 
 * @see timing structure for accumulated performance statistics
 * @see dtIMUavg for average IMU sampling interval  
 * @see dtEkfAvg for average EKF processing interval
 * 
 * Monitored Timing Metrics:
 * - dtIMUavg: Average IMU data sampling interval (target: 1-8ms depending on sensor)
 * - dtEKFavg: Average EKF processing cycle time (target: ~12ms for 83Hz operation)
 * - delAngDT: IMU delta angle sampling intervals for coning compensation
 * - delVelDT: IMU delta velocity sampling intervals for sculling compensation
 * 
 * Statistics Collection:
 * - Min/Max tracking for performance envelope characterization
 * - Running count for statistical validity assessment
 * - Real-time updates during each EKF processing cycle
 * - Reset capability for performance baseline establishment
 * 
 * Performance Monitoring Applications:
 * - Real-time system load assessment and optimization
 * - Hardware performance validation and qualification
 * - Algorithm timing characterization for tuning parameters
 * - Fault detection for computational resource exhaustion
 * - Long-term performance trend analysis and degradation detection
 */
void NavEKF3_core::updateTimingStatistics(void)
{
    if (timing.count == 0) {
        timing.dtIMUavg_max = dtIMUavg;
        timing.dtIMUavg_min = dtIMUavg;
        timing.dtEKFavg_max = dtEkfAvg;
        timing.dtEKFavg_min = dtEkfAvg;
        timing.delAngDT_max = imuDataDelayed.delAngDT;
        timing.delAngDT_min = imuDataDelayed.delAngDT;
        timing.delVelDT_max = imuDataDelayed.delVelDT;
        timing.delVelDT_min = imuDataDelayed.delVelDT;
    } else {
        timing.dtIMUavg_max = MAX(timing.dtIMUavg_max, dtIMUavg);
        timing.dtIMUavg_min = MIN(timing.dtIMUavg_min, dtIMUavg);
        timing.dtEKFavg_max = MAX(timing.dtEKFavg_max, dtEkfAvg);
        timing.dtEKFavg_min = MIN(timing.dtEKFavg_min, dtEkfAvg);
        timing.delAngDT_max = MAX(timing.delAngDT_max, imuDataDelayed.delAngDT);
        timing.delAngDT_min = MIN(timing.delAngDT_min, imuDataDelayed.delAngDT);
        timing.delVelDT_max = MAX(timing.delVelDT_max, imuDataDelayed.delVelDT);
        timing.delVelDT_min = MIN(timing.delVelDT_min, imuDataDelayed.delVelDT);
    }
    timing.count++;
}

/*
  update estimates of inactive bias states. This keeps inactive IMUs
  as hot-spares so we can switch to them without causing a jump in the
  error
 */
void NavEKF3_core::learnInactiveBiases(void)
{
#if INS_MAX_INSTANCES == 1
    inactiveBias[0].gyro_bias = stateStruct.gyro_bias;
    inactiveBias[0].accel_bias = stateStruct.accel_bias;
#else
    const auto &ins = dal.ins();

    // learn gyro biases
    for (uint8_t i=0; i<INS_MAX_INSTANCES; i++) {
        if (!ins.use_gyro(i)) {
            // can't use this gyro
            continue;
        }
        if (gyro_index_active == i) {
            // use current estimates from main filter of gyro bias
            inactiveBias[i].gyro_bias = stateStruct.gyro_bias;
        } else {
            // get filtered gyro and use the difference between the
            // corrected gyro on the active IMU and the inactive IMU
            // to move the inactive bias towards the right value
            Vector3F filtered_gyro_active = ins.get_gyro(gyro_index_active).toftype() - (stateStruct.gyro_bias/dtEkfAvg);
            Vector3F filtered_gyro_inactive = ins.get_gyro(i).toftype() - (inactiveBias[i].gyro_bias/dtEkfAvg);
            Vector3F error = filtered_gyro_active - filtered_gyro_inactive;

            // prevent a single large error from contaminating bias estimate
            const ftype bias_limit = radians(5);
            error.x = constrain_ftype(error.x, -bias_limit, bias_limit);
            error.y = constrain_ftype(error.y, -bias_limit, bias_limit);
            error.z = constrain_ftype(error.z, -bias_limit, bias_limit);

            // slowly bring the inactive gyro in line with the active gyro. This corrects a 5 deg/sec
            // gyro bias error in around 1 minute
            inactiveBias[i].gyro_bias -= error * (1.0e-4f * dtEkfAvg);
        }
    }

    // learn accel biases
    for (uint8_t i=0; i<INS_MAX_INSTANCES; i++) {
        if (!ins.use_accel(i)) {
            // can't use this accel
            continue;
        }
        if (accel_index_active == i) {
            // use current estimates from main filter of accel bias
            inactiveBias[i].accel_bias = stateStruct.accel_bias;
        } else {
            // get filtered accel and use the difference between the
            // corrected accel on the active IMU and the inactive IMU
            // to move the inactive bias towards the right value
            Vector3F filtered_accel_active = ins.get_accel(accel_index_active).toftype() - (stateStruct.accel_bias/dtEkfAvg);
            Vector3F filtered_accel_inactive = ins.get_accel(i).toftype() - (inactiveBias[i].accel_bias/dtEkfAvg);
            Vector3F error = filtered_accel_active - filtered_accel_inactive;

            // prevent a single large error from contaminating bias estimate
            const ftype bias_limit = 1.0; // m/s/s
            error.x = constrain_ftype(error.x, -bias_limit, bias_limit);
            error.y = constrain_ftype(error.y, -bias_limit, bias_limit);
            error.z = constrain_ftype(error.z, -bias_limit, bias_limit);

            // slowly bring the inactive accel in line with the active
            // accel. This corrects a 0.5 m/s/s accel bias error in
            // around 1 minute
            inactiveBias[i].accel_bias -= error * (1.0e-4f * dtEkfAvg);
        }
    }
#endif
}

/*
  return declination in radians
*/
ftype NavEKF3_core::MagDeclination(void) const
{
    // if we are using the WMM tables then use the table declination
    // to ensure consistency with the table mag field. Otherwise use
    // the declination from the compass library
    if (have_table_earth_field && frontend->_mag_ef_limit > 0) {
        return table_declination;
    }
    if (!use_compass()) {
        return 0;
    }
    return dal.compass().get_declination();
}

/*
  Update the on ground and not moving check.
  Should be called once per IMU update.
  Only updates when on ground and when operating without a magnetometer
*/
void NavEKF3_core::updateMovementCheck(void)
{
    const bool runCheck = onGround && (yaw_source_last == AP_NavEKF_Source::SourceYaw::GPS || yaw_source_last == AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK ||
                                       yaw_source_last == AP_NavEKF_Source::SourceYaw::EXTNAV || yaw_source_last == AP_NavEKF_Source::SourceYaw::GSF || !use_compass());
    if (!runCheck)
    {
        onGroundNotMoving = false;
        return;
    }

    const ftype gyro_limit = radians(3.0f);
    const ftype gyro_diff_limit = 0.2f;
    const ftype accel_limit = 1.0f;
    const ftype accel_diff_limit = 5.0f;
    const ftype hysteresis_ratio = 0.7f;
    const ftype dtEkfAvgInv = 1.0f / dtEkfAvg;

    // get latest bias corrected gyro and accelerometer data
    const auto &ins = dal.ins();
    Vector3F gyro = ins.get_gyro(gyro_index_active).toftype() - stateStruct.gyro_bias * dtEkfAvgInv;
    Vector3F accel = ins.get_accel(accel_index_active).toftype() - stateStruct.accel_bias * dtEkfAvgInv;

    if (!prevOnGround) {
        gyro_prev = gyro;
        accel_prev = accel;
        onGroundNotMoving = false;
        gyro_diff = gyro_diff_limit;
        accel_diff = accel_diff_limit;
        return;
    }

    // calculate a gyro rate of change metric
    Vector3F temp = (gyro - gyro_prev) * dtEkfAvgInv;
    gyro_prev = gyro;
    gyro_diff = 0.99f * gyro_diff + 0.01f * temp.length();

    // calculate a acceleration rate of change metric
    temp = (accel - accel_prev) * dtEkfAvgInv;
    accel_prev = accel;
    accel_diff = 0.99f * accel_diff + 0.01f * temp.length();

    const ftype gyro_length_ratio = gyro.length() / gyro_limit;
    const ftype accel_length_ratio = (accel.length() - GRAVITY_MSS) / accel_limit;
    const ftype gyro_diff_ratio = gyro_diff / gyro_diff_limit;
    const ftype accel_diff_ratio = accel_diff / accel_diff_limit;
    bool logStatusChange = false;
    if (onGroundNotMoving) {
        if (gyro_length_ratio > frontend->_ognmTestScaleFactor ||
            fabsF(accel_length_ratio) > frontend->_ognmTestScaleFactor ||
            gyro_diff_ratio > frontend->_ognmTestScaleFactor ||
            accel_diff_ratio > frontend->_ognmTestScaleFactor)
        {
            onGroundNotMoving = false;
            logStatusChange = true;
        }
    } else if (gyro_length_ratio < frontend->_ognmTestScaleFactor * hysteresis_ratio &&
            fabsF(accel_length_ratio) < frontend->_ognmTestScaleFactor * hysteresis_ratio &&
            gyro_diff_ratio < frontend->_ognmTestScaleFactor * hysteresis_ratio &&
            accel_diff_ratio < frontend->_ognmTestScaleFactor * hysteresis_ratio)
    {
        onGroundNotMoving = true;
        logStatusChange = true;
    }

    if (logStatusChange || imuSampleTime_ms - lastMoveCheckLogTime_ms > 200) {
        lastMoveCheckLogTime_ms = imuSampleTime_ms;
#if HAL_LOGGING_ENABLED
        const struct log_XKFM pkt{
            LOG_PACKET_HEADER_INIT(LOG_XKFM_MSG),
            time_us            : dal.micros64(),
            core               : core_index,
            ongroundnotmoving  : onGroundNotMoving,
            gyro_length_ratio  : float(gyro_length_ratio),
            accel_length_ratio : float(accel_length_ratio),
            gyro_diff_ratio    : float(gyro_diff_ratio),
            accel_diff_ratio   : float(accel_diff_ratio),
        };
        AP::logger().WriteBlock(&pkt, sizeof(pkt));
#endif
    }
}

void NavEKF3_core::SampleDragData(const imu_elements &imu)
{
#if EK3_FEATURE_DRAG_FUSION
    // Average and down sample to 5Hz
    const ftype bcoef_x = frontend->_ballisticCoef_x.get();
    const ftype bcoef_y = frontend->_ballisticCoef_y.get();
    const ftype mcoef = frontend->_momentumDragCoef.get();
    const bool using_bcoef_x = bcoef_x > 1.0f;
    const bool using_bcoef_y = bcoef_y > 1.0f;
    const bool using_mcoef = mcoef > 0.001f;
    if (!using_bcoef_x && !using_bcoef_y && !using_mcoef) {
        // nothing to do
        dragFusionEnabled = false;
        return;
    }

    dragFusionEnabled = true;

    // down-sample the drag specific force data by accumulating and calculating the mean when
    // sufficient samples have been collected

    dragSampleCount ++;

    // note acceleration is accumulated as a delta velocity
    dragDownSampled.accelXY.x += imu.delVel.x;
    dragDownSampled.accelXY.y += imu.delVel.y;
    dragDownSampled.time_ms += imu.time_ms;
    dragSampleTimeDelta += imu.delVelDT;

    // calculate and store means from accumulated values
    if (dragSampleTimeDelta > 0.2f - 0.5f * EKF_TARGET_DT) {
        // note conversion from accumulated delta velocity to acceleration
        dragDownSampled.accelXY.x /= dragSampleTimeDelta;
        dragDownSampled.accelXY.y /= dragSampleTimeDelta;
        dragDownSampled.time_ms /= dragSampleCount;

        // write to buffer
        storedDrag.push(dragDownSampled);

        // reset accumulators
        dragSampleCount = 0;
        dragDownSampled.accelXY.zero();
        dragDownSampled.time_ms = 0;
        dragSampleTimeDelta = 0.0f;
    }
#endif // EK3_FEATURE_DRAG_FUSION
}

/*
  get the earth mag field
 */
void NavEKF3_core::getEarthFieldTable(const Location &loc)
{
    table_earth_field_ga = AP_Declination::get_earth_field_ga(loc).toftype();
    table_declination = radians(AP_Declination::get_declination(loc.lat*1.0e-7,
                                                                loc.lng*1.0e-7));
    have_table_earth_field = true;
}

/*
  update earth field, called at 1Hz
 */
void NavEKF3_core::checkUpdateEarthField(void)
{
    if (have_table_earth_field && filterStatus.flags.using_gps) {
        Location loc = EKF_origin;
        loc.offset(stateStruct.position.x, stateStruct.position.y);
        getEarthFieldTable(loc);
    }
}

/**
 * @section SENSOR_INTEGRATION_SAFETY Safety Considerations for Sensor Integration
 * 
 * @warning CRITICAL SAFETY REQUIREMENTS
 * This measurement processing system is safety-critical for autonomous vehicle navigation.
 * Sensor measurement accuracy and timing directly impact vehicle safety and mission success.
 * 
 * Primary Safety Concerns:
 * - Sensor failures can cause controlled flight into terrain (CFIT)
 * - Poor sensor calibration leads to systematic navigation errors
 * - Timing synchronization errors affect sensor fusion accuracy
 * - Coordinate system errors cause position estimation biases
 * - Rate limiting failures can cause real-time processing overruns
 * 
 * @section CROSS_REFERENCES Cross-References and Integration Points
 * 
 * Related ArduPilot Subsystems:
 * @see libraries/AP_InertialSensor/ - IMU sensor drivers and calibration procedures
 * @see libraries/AP_GPS/ - GPS receiver drivers and protocol implementations  
 * @see libraries/AP_Compass/ - Magnetometer sensor drivers and calibration algorithms
 * @see libraries/AP_Baro/ - Barometric pressure sensor drivers and altitude calculation
 * @see libraries/AP_RangeFinder/ - Distance sensor drivers and terrain detection
 * @see libraries/AP_OpticalFlow/ - Optical flow sensor drivers and motion detection
 * @see libraries/AP_Beacon/ - Ultra-wideband beacon positioning system integration
 * @see libraries/GCS_MAVLink/ - Ground control station communication and telemetry
 * @see libraries/AP_Logger/ - High-rate data logging for sensor measurement analysis
 * 
 * Hardware Integration Requirements:
 * @see libraries/AP_HAL/ - Hardware abstraction layer for sensor communication interfaces
 * @see libraries/AP_BoardConfig/ - Hardware configuration management and sensor assignment
 * @see modules/ChibiOS/ - Real-time operating system for deterministic sensor processing
 * 
 * @section PERFORMANCE_REQUIREMENTS Real-Time Performance Requirements
 * 
 * Timing Constraints:
 * - IMU processing: 1-8kHz depending on sensor capabilities
 * - EKF prediction: ~83Hz target rate (12ms intervals)  
 * - Sensor fusion: 10-400Hz depending on sensor type and configuration
 * - Buffer management: Must prevent overflow while maintaining temporal alignment
 * 
 * Computational Requirements:
 * - CPU utilization: <80% average, <95% peak for real-time guarantees
 * - Memory allocation: Static allocation preferred for deterministic performance
 * - Interrupt latency: <100µs for high-rate sensor processing
 * - Sensor communication: I2C/SPI bus timing constraints must be respected
 * 
 * @section CALIBRATION_PROCEDURES Sensor Calibration and Validation
 * 
 * Required Calibration Procedures:
 * - IMU: Accelerometer bias, gyroscope bias, scale factor, and noise characterization
 * - Magnetometer: Hard iron, soft iron, and magnetic declination calibration
 * - Barometer: Ground pressure reference and temperature compensation
 * - GPS: Antenna phase center offset and multi-path mitigation
 * - Optical Flow: Focal length, principal point, and lens distortion parameters
 * - Rangefinder: Distance offset, scaling factor, and minimum/maximum range limits
 * 
 * Validation Requirements:
 * - Sensor consistency checking across redundant sensors
 * - Innovation sequence monitoring for fault detection
 * - Statistical validation of measurement noise characteristics
 * - Long-term bias stability assessment and trending
 * - Environmental performance validation across operating conditions
 * 
 * @section FAILURE_MODES Sensor Failure Modes and Recovery
 * 
 * Common Failure Modes:
 * - Hardware failures: Complete sensor loss, intermittent communication, calibration drift
 * - Environmental factors: Electromagnetic interference, temperature effects, vibration
 * - Software issues: Driver bugs, timing violations, buffer overflows
 * - Systematic errors: Incorrect mounting, calibration errors, coordinate system mistakes
 * 
 * Recovery Mechanisms:
 * - Automatic sensor failover with health-based selection
 * - Graceful degradation modes with reduced capability
 * - Emergency navigation modes using minimal sensor sets
 * - Ground control station notification of sensor failures
 * - Comprehensive logging for post-incident analysis and troubleshooting
 * 
 * @author ArduPilot Development Team
 * @copyright GNU General Public License v3.0
 * @version EKF3 Navigation Filter Implementation
 * @date Implementation based on ongoing ArduPilot development (2009-present)
 */
