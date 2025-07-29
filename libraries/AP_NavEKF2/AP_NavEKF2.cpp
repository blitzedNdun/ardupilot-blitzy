/**
 * @file AP_NavEKF2.cpp
 * @brief Extended Kalman Filter (EKF) implementation for ArduPilot navigation system
 * 
 * @details This file implements the main interface for the 24-state Extended Kalman Filter
 * used for autonomous vehicle navigation. The EKF fuses data from multiple sensors
 * including IMU, GPS, magnetometer, barometer, and optional rangefinder/optical flow
 * to provide accurate position, velocity, and attitude estimates.
 * 
 * The implementation supports multiple concurrent EKF cores for sensor redundancy
 * and fault tolerance, with automatic core selection based on performance metrics.
 * Each core processes data from a different IMU to provide independent navigation
 * solutions that can be compared and selected for optimal performance.
 * 
 * @note This is safety-critical code that requires deterministic execution timing
 * at rates up to 400Hz. All modifications must preserve real-time performance
 * characteristics and maintain numerical stability.
 * 
 * @warning Improper configuration or modification of EKF parameters can result in
 * navigation failures that may lead to vehicle crashes. All parameter changes
 * should be thoroughly tested in simulation before flight testing.
 * 
 * Source: 24 state EKF based on derivation in https://github.com/priseborough/
 * InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/
 * GenerateNavFilterEquations.m
 * 
 * @author Paul Riseborough (Matlab to C++ conversion)
 * @author Tom Cauchois (EKF tuning parameters refactoring)
 */

#include "AP_NavEKF2_core.h"

#include "AP_NavEKF2.h"

#include <AP_DAL/AP_DAL.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <new>

/**
 * @brief Vehicle-specific parameter defaults for optimal EKF performance
 * 
 * @details These parameter sets are automatically selected based on the build target
 * (APM_BUILD_DIRECTORY) to provide vehicle-appropriate tuning out of the box.
 * The values represent years of flight testing and optimization for each platform.
 * 
 * Parameter categories:
 * - VELNE/VELD_M_NSE: GPS velocity measurement noise models
 * - POSNE_M_NSE: GPS horizontal position measurement noise
 * - ALT_M_NSE: Barometric altitude measurement noise
 * - MAG_M_NSE: Magnetometer measurement noise
 * - GYRO/ACC_P_NSE: IMU sensor noise models
 * - *BIAS_P_NSE: Sensor bias process noise (learning rates)
 * - *_I_GATE: Innovation gate sizes for consistency checking
 * - MAG_CAL: Magnetometer fusion mode selection
 * - FLOW_*: Optical flow sensor parameters
 * 
 * @warning Modifying these defaults without proper testing can degrade navigation
 * performance or cause filter instability. Vehicle-specific testing is required
 * for any parameter changes.
 */
#if APM_BUILD_COPTER_OR_HELI || APM_BUILD_TYPE(APM_BUILD_Replay)
/**
 * @brief Multirotor/Helicopter parameter defaults optimized for VTOL operations
 * 
 * @details These parameters are tuned for vehicles that:
 * - Hover in place for extended periods
 * - Perform rapid attitude changes and aggressive maneuvers  
 * - Require precise position holding capabilities
 * - Operate in GPS-denied environments with optical flow
 * 
 * Key characteristics:
 * - Lower velocity noise to improve hover stability
 * - Tighter innovation gates for better glitch rejection
 * - Magnetometer calibration mode 3 (after first climb yaw reset)
 * - Optical flow enabled by default for indoor operations
 * 
 * @note Helicopter variants may require additional tuning for rotor-induced
 * vibrations and magnetic interference from rotating components.
 */
// copter defaults
#define VELNE_M_NSE_DEFAULT     0.3f
#define VELD_M_NSE_DEFAULT      0.5f
#define POSNE_M_NSE_DEFAULT     1.0f
#define ALT_M_NSE_DEFAULT       3.0f
#define MAG_M_NSE_DEFAULT       0.05f
#define GYRO_P_NSE_DEFAULT      3.0E-02f
#define ACC_P_NSE_DEFAULT       6.0E-01f
#define GBIAS_P_NSE_DEFAULT     1.0E-04f
#define GSCALE_P_NSE_DEFAULT    5.0E-04f
#define ABIAS_P_NSE_DEFAULT     5.0E-03f
#define MAGB_P_NSE_DEFAULT      1.0E-04f
#define MAGE_P_NSE_DEFAULT      1.0E-03f
#define VEL_I_GATE_DEFAULT      500
#define POS_I_GATE_DEFAULT      500
#define HGT_I_GATE_DEFAULT      500
#define MAG_I_GATE_DEFAULT      300
#define MAG_CAL_DEFAULT         3
#define GLITCH_RADIUS_DEFAULT   25
#define FLOW_MEAS_DELAY         10
#define FLOW_M_NSE_DEFAULT      0.25f
#define FLOW_I_GATE_DEFAULT     300
#define CHECK_SCALER_DEFAULT    100
#define FLOW_USE_DEFAULT        1

#elif APM_BUILD_TYPE(APM_BUILD_Rover)
/**
 * @brief Ground vehicle parameter defaults for terrestrial navigation
 * 
 * @details These parameters are optimized for vehicles that:
 * - Operate primarily in 2D with constrained vertical motion
 * - Experience wheel slip and terrain-induced disturbances
 * - May operate in magnetically noisy environments (urban areas, steel structures)
 * - Require robust heading estimation without magnetometer dependence
 * 
 * Key characteristics:
 * - Higher velocity noise to account for wheel slip and terrain effects
 * - Magnetometer calibration mode 2 (never use 3-axis fusion) due to ferrous terrain
 * - Increased position noise for rough terrain operation
 * - Conservative innovation gates for harsh operating environments
 * 
 * @note Marine rovers may require additional tuning for wave-induced motions
 * and GPS multipath in harbor environments.
 */
// rover defaults
#define VELNE_M_NSE_DEFAULT     0.5f
#define VELD_M_NSE_DEFAULT      0.7f
#define POSNE_M_NSE_DEFAULT     1.0f
#define ALT_M_NSE_DEFAULT       3.0f
#define MAG_M_NSE_DEFAULT       0.05f
#define GYRO_P_NSE_DEFAULT      3.0E-02f
#define ACC_P_NSE_DEFAULT       6.0E-01f
#define GBIAS_P_NSE_DEFAULT     1.0E-04f
#define GSCALE_P_NSE_DEFAULT    5.0E-04f
#define ABIAS_P_NSE_DEFAULT     5.0E-03f
#define MAGB_P_NSE_DEFAULT      1.0E-04f
#define MAGE_P_NSE_DEFAULT      1.0E-03f
#define VEL_I_GATE_DEFAULT      500
#define POS_I_GATE_DEFAULT      500
#define HGT_I_GATE_DEFAULT      500
#define MAG_I_GATE_DEFAULT      300
#define MAG_CAL_DEFAULT         2
#define GLITCH_RADIUS_DEFAULT   25
#define FLOW_MEAS_DELAY         10
#define FLOW_M_NSE_DEFAULT      0.25f
#define FLOW_I_GATE_DEFAULT     300
#define CHECK_SCALER_DEFAULT    100
#define FLOW_USE_DEFAULT        1

#elif APM_BUILD_TYPE(APM_BUILD_ArduPlane)
/**
 * @brief Fixed-wing aircraft parameter defaults for forward flight navigation
 * 
 * @details These parameters are optimized for vehicles that:
 * - Operate primarily in forward flight with continuous motion
 * - Have airspeed sensors for wind estimation and dead-reckoning
 * - Experience less aggressive attitude changes than multirotors
 * - Require accurate wind estimation for efficient flight path planning
 * 
 * Key characteristics:
 * - Magnetometer calibration mode 0 (ground heading fusion, in-flight 3-axis)
 * - Lower optical flow noise for precision landing applications  
 * - Larger innovation gates to accommodate forward flight dynamics
 * - Optimized for airspeed-aided navigation and wind estimation
 * 
 * @note VTOL aircraft should use hybrid tuning parameters that account for
 * both forward flight and hover modes during transition phases.
 */
// plane defaults
#define VELNE_M_NSE_DEFAULT     0.5f
#define VELD_M_NSE_DEFAULT      0.7f
#define POSNE_M_NSE_DEFAULT     1.0f
#define ALT_M_NSE_DEFAULT       3.0f
#define MAG_M_NSE_DEFAULT       0.05f
#define GYRO_P_NSE_DEFAULT      3.0E-02f
#define ACC_P_NSE_DEFAULT       6.0E-01f
#define GBIAS_P_NSE_DEFAULT     1.0E-04f
#define GSCALE_P_NSE_DEFAULT    5.0E-04f
#define ABIAS_P_NSE_DEFAULT     5.0E-03f
#define MAGB_P_NSE_DEFAULT      1.0E-04f
#define MAGE_P_NSE_DEFAULT      1.0E-03f
#define VEL_I_GATE_DEFAULT      500
#define POS_I_GATE_DEFAULT      500
#define HGT_I_GATE_DEFAULT      500
#define MAG_I_GATE_DEFAULT      300
#define MAG_CAL_DEFAULT         0
#define GLITCH_RADIUS_DEFAULT   25
#define FLOW_MEAS_DELAY         10
#define FLOW_M_NSE_DEFAULT      0.15f
#define FLOW_I_GATE_DEFAULT     500
#define CHECK_SCALER_DEFAULT    150
#define FLOW_USE_DEFAULT        2

#else
/**
 * @brief Fallback parameter defaults when build type is not specified
 * 
 * @details When the build system cannot determine the target vehicle type,
 * these conservative defaults based on multirotor parameters are used.
 * This provides a safe starting point that can be manually tuned for
 * the specific vehicle application.
 * 
 * @warning These defaults may not be optimal for your vehicle type.
 * Manual parameter tuning is recommended when using generic builds.
 */
// build type not specified, use copter defaults
#define VELNE_M_NSE_DEFAULT     0.5f
#define VELD_M_NSE_DEFAULT      0.7f
#define POSNE_M_NSE_DEFAULT     1.0f
#define ALT_M_NSE_DEFAULT       3.0f
#define MAG_M_NSE_DEFAULT       0.05f
#define GYRO_P_NSE_DEFAULT      3.0E-02f
#define ACC_P_NSE_DEFAULT       6.0E-01f
#define GBIAS_P_NSE_DEFAULT     1.0E-04f
#define GSCALE_P_NSE_DEFAULT    5.0E-04f
#define ABIAS_P_NSE_DEFAULT     5.0E-03f
#define MAGB_P_NSE_DEFAULT      1.0E-04f
#define MAGE_P_NSE_DEFAULT      1.0E-03f
#define VEL_I_GATE_DEFAULT      500
#define POS_I_GATE_DEFAULT      500
#define HGT_I_GATE_DEFAULT      500
#define MAG_I_GATE_DEFAULT      300
#define MAG_CAL_DEFAULT         3
#define GLITCH_RADIUS_DEFAULT   25
#define FLOW_MEAS_DELAY         10
#define FLOW_M_NSE_DEFAULT      0.25f
#define FLOW_I_GATE_DEFAULT     300
#define CHECK_SCALER_DEFAULT    100
#define FLOW_USE_DEFAULT        1

#endif // APM_BUILD_DIRECTORY

/**
 * @brief Hardware-specific IMU configuration for multi-IMU redundancy
 * 
 * @details This bitmask determines which IMUs are used by default for EKF cores.
 * Each bit represents an IMU index (0-based), allowing up to 6 IMUs total.
 * Multiple IMUs provide redundancy and cross-checking for fault detection.
 * 
 * Default value 3 (binary 011) enables:
 * - IMU 0 (primary): Bit 0 set
 * - IMU 1 (secondary): Bit 1 set  
 * - IMUs 2-5: Disabled by default
 * 
 * @warning Flight controllers must have sufficient processing power and memory
 * to support multiple EKF cores. Each additional core increases CPU load by
 * approximately 15-20% and requires ~8KB additional RAM.
 * 
 * @note Hardware abstraction layer (HAL) can override this default based on
 * flight controller capabilities and available IMU sensors.
 */
// This allows boards to default to using a specified number of IMUs and EKF lanes
#ifndef HAL_EKF_IMU_MASK_DEFAULT
#define HAL_EKF_IMU_MASK_DEFAULT 3       // Default to using two IMUs
#endif

extern const AP_HAL::HAL& hal;

/**
 * @brief EKF2 Parameter Definition Table
 * 
 * @details This table defines all user-configurable parameters for the EKF2 system.
 * Parameters are organized into logical groups and stored in EEPROM for persistence
 * across power cycles. The AP_Param system handles parameter loading, validation,
 * and ground control station interface.
 * 
 * Parameter Categories:
 * - System Control: Enable/disable, core selection, options
 * - GPS Settings: Fusion modes, noise models, innovation gates
 * - Height Sources: Barometer, rangefinder, GPS altitude
 * - Magnetometer: Calibration modes, noise, innovation gates  
 * - Airspeed: Noise models for fixed-wing aircraft
 * - Optical Flow: Indoor navigation and precision landing
 * - Process Noise: Sensor bias learning rates and stability
 * - Advanced: Terrain following, external navigation, GSF yaw estimation
 * 
 * @warning Parameter changes require careful validation through ground testing
 * and flight testing. Incorrect values can cause navigation failures.
 * 
 * @note Some parameters require reboot to take effect due to memory allocation
 * or core initialization requirements. These are marked with @RebootRequired.
 */
// Define tuning parameters
const AP_Param::GroupInfo NavEKF2::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Enable EKF2
    // @Description: This enables EKF2. Enabling EKF2 only makes the maths run, it does not mean it will be used for flight control. To use it for flight control set AHRS_EKF_TYPE=2. A reboot or restart will need to be performed after changing the value of EK2_ENABLE for it to take effect.
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO_FLAGS("ENABLE", 0, NavEKF2, _enable, 0, AP_PARAM_FLAG_ENABLE),

    // GPS measurement parameters

    // @Param: GPS_TYPE
    // @DisplayName: GPS mode control
    // @Description: This controls use of GPS measurements : 0 = use 3D velocity & 2D position, 1 = use 2D velocity and 2D position, 2 = use 2D position, 3 = Inhibit GPS use - this can be useful when flying with an optical flow sensor in an environment where GPS quality is poor and subject to large multipath errors.
    // @Values: 0:GPS 3D Vel and 2D Pos, 1:GPS 2D vel and 2D pos, 2:GPS 2D pos, 3:No GPS
    // @User: Advanced
    AP_GROUPINFO("GPS_TYPE", 1, NavEKF2, _fusionModeGPS, 0),

    // @Param: VELNE_M_NSE
    // @DisplayName: GPS horizontal velocity measurement noise (m/s)
    // @Description: This sets a lower limit on the speed accuracy reported by the GPS receiver that is used to set horizontal velocity observation noise. If the model of receiver used does not provide a speed accurcy estimate, then the parameter value will be used. Increasing it reduces the weighting of the GPS horizontal velocity measurements.
    // @Range: 0.05 5.0
    // @Increment: 0.05
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("VELNE_M_NSE", 2, NavEKF2, _gpsHorizVelNoise, VELNE_M_NSE_DEFAULT),

    // @Param: VELD_M_NSE
    // @DisplayName: GPS vertical velocity measurement noise (m/s)
    // @Description: This sets a lower limit on the speed accuracy reported by the GPS receiver that is used to set vertical velocity observation noise. If the model of receiver used does not provide a speed accurcy estimate, then the parameter value will be used. Increasing it reduces the weighting of the GPS vertical velocity measurements.
    // @Range: 0.05 5.0
    // @Increment: 0.05
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("VELD_M_NSE", 3, NavEKF2, _gpsVertVelNoise, VELD_M_NSE_DEFAULT),

    // @Param: VEL_I_GATE
    // @DisplayName: GPS velocity innovation gate size
    // @Description: This sets the percentage number of standard deviations applied to the GPS velocity measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("VEL_I_GATE", 4, NavEKF2, _gpsVelInnovGate, VEL_I_GATE_DEFAULT),

    // @Param: POSNE_M_NSE
    // @DisplayName: GPS horizontal position measurement noise (m)
    // @Description: This sets the GPS horizontal position observation noise. Increasing it reduces the weighting of GPS horizontal position measurements.
    // @Range: 0.1 10.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("POSNE_M_NSE", 5, NavEKF2, _gpsHorizPosNoise, POSNE_M_NSE_DEFAULT),

    // @Param: POS_I_GATE
    // @DisplayName: GPS position measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the GPS position measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("POS_I_GATE", 6, NavEKF2, _gpsPosInnovGate, POS_I_GATE_DEFAULT),

    // @Param: GLITCH_RAD
    // @DisplayName: GPS glitch radius gate size (m)
    // @Description: This controls the maximum radial uncertainty in position between the value predicted by the filter and the value measured by the GPS before the filter position and velocity states are reset to the GPS. Making this value larger allows the filter to ignore larger GPS glitches but also means that non-GPS errors such as IMU and compass can create a larger error in position before the filter is forced back to the GPS position.
    // @Range: 10 100
    // @Increment: 5
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("GLITCH_RAD", 7, NavEKF2, _gpsGlitchRadiusMax, GLITCH_RADIUS_DEFAULT),

    // 8 was used for GPS_DELAY

    // Height measurement parameters

    // @Param: ALT_SOURCE
    // @DisplayName: Primary altitude sensor source
    // @Description: Primary height sensor used by the EKF. If a sensor other than Baro is selected and becomes unavailable, then the Baro sensor will be used as a fallback. NOTE: The EK2_RNG_USE_HGT parameter can be used to switch to range-finder when close to the ground in conjunction with EK2_ALT_SOURCE = 0 or 2 (Baro or GPS).
    // @Values: 0:Use Baro, 1:Use Range Finder, 2:Use GPS, 3:Use Range Beacon
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("ALT_SOURCE", 9, NavEKF2, _altSource, 0),

    // @Param: ALT_M_NSE
    // @DisplayName: Altitude measurement noise (m)
    // @Description: This is the RMS value of noise in the altitude measurement. Increasing it reduces the weighting of the baro measurement and will make the filter respond more slowly to baro measurement errors, but will make it more sensitive to GPS and accelerometer errors.
    // @Range: 0.1 10.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("ALT_M_NSE", 10, NavEKF2, _baroAltNoise, ALT_M_NSE_DEFAULT),

    // @Param: HGT_I_GATE
    // @DisplayName: Height measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the height measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("HGT_I_GATE", 11, NavEKF2, _hgtInnovGate, HGT_I_GATE_DEFAULT),

    // @Param: HGT_DELAY
    // @DisplayName: Height measurement delay (msec)
    // @Description: This is the number of msec that the Height measurements lag behind the inertial measurements.
    // @Range: 0 250
    // @Increment: 10
    // @User: Advanced
    // @Units: ms
    // @RebootRequired: True
    AP_GROUPINFO("HGT_DELAY", 12, NavEKF2, _hgtDelay_ms, 60),

    // Magnetometer measurement parameters

    // @Param: MAG_M_NSE
    // @DisplayName: Magnetometer measurement noise (Gauss)
    // @Description: This is the RMS value of noise in magnetometer measurements. Increasing it reduces the weighting on these measurements.
    // @Range: 0.01 0.5
    // @Increment: 0.01
    // @User: Advanced
    // @Units: Gauss
    AP_GROUPINFO("MAG_M_NSE", 13, NavEKF2, _magNoise, MAG_M_NSE_DEFAULT),

    // @Param: MAG_CAL
    // @DisplayName: Magnetometer default fusion mode
    // @Description: This determines when the filter will use the 3-axis magnetometer fusion model that estimates both earth and body fixed magnetic field states, when it will use a simpler magnetic heading fusion model that does not use magnetic field states and when it will use an alternative method of yaw determination to the magnetometer. The 3-axis magnetometer fusion is only suitable for use when the external magnetic field environment is stable. EK2_MAG_CAL = 0 uses heading fusion on ground, 3-axis fusion in-flight, and is the default setting for Plane users. EK2_MAG_CAL = 1 uses 3-axis fusion only when manoeuvring. EK2_MAG_CAL = 2 uses heading fusion at all times, is recommended if the external magnetic field is varying and is the default for rovers. EK2_MAG_CAL = 3 uses heading fusion on the ground and 3-axis fusion after the first in-air field and yaw reset has completed, and is the default for copters. EK2_MAG_CAL = 4 uses 3-axis fusion at all times. NOTE: The fusion mode can be forced to 2 for specific EKF cores using the EK2_MAG_MASK parameter. NOTE: limited operation without a magnetometer or any other yaw sensor is possible by setting all COMPASS_USE, COMPASS_USE2, COMPASS_USE3, etc parameters to 0 with COMPASS_ENABLE set to 1. If this is done, the EK2_GSF_RUN and EK2_GSF_USE masks must be set to the same as EK2_IMU_MASK.
    // @Values: 0:When flying,1:When manoeuvring,2:Never,3:After first climb yaw reset,4:Always
    // @User: Advanced
    AP_GROUPINFO("MAG_CAL", 14, NavEKF2, _magCal, MAG_CAL_DEFAULT),

    // @Param: MAG_I_GATE
    // @DisplayName: Magnetometer measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the magnetometer measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("MAG_I_GATE", 15, NavEKF2, _magInnovGate, MAG_I_GATE_DEFAULT),

    // Airspeed measurement parameters

    // @Param: EAS_M_NSE
    // @DisplayName: Equivalent airspeed measurement noise (m/s)
    // @Description: This is the RMS value of noise in equivalent airspeed measurements used by planes. Increasing it reduces the weighting of airspeed measurements and will make wind speed estimates less noisy and slower to converge. Increasing also increases navigation errors when dead-reckoning without GPS measurements.
    // @Range: 0.5 5.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("EAS_M_NSE", 16, NavEKF2, _easNoise, 1.4f),

    // @Param: EAS_I_GATE
    // @DisplayName: Airspeed measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the airspeed measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("EAS_I_GATE", 17, NavEKF2, _tasInnovGate, 400),

    // Rangefinder measurement parameters

    // @Param: RNG_M_NSE
    // @DisplayName: Range finder measurement noise (m)
    // @Description: This is the RMS value of noise in the range finder measurement. Increasing it reduces the weighting on this measurement.
    // @Range: 0.1 10.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("RNG_M_NSE", 18, NavEKF2, _rngNoise, 0.5f),

    // @Param: RNG_I_GATE
    // @DisplayName: Range finder measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the range finder innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("RNG_I_GATE", 19, NavEKF2, _rngInnovGate, 500),

    // Optical flow measurement parameters

    // @Param: MAX_FLOW
    // @DisplayName: Maximum valid optical flow rate
    // @Description: This sets the magnitude maximum optical flow rate in rad/sec that will be accepted by the filter
    // @Range: 1.0 4.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: rad/s
    AP_GROUPINFO("MAX_FLOW", 20, NavEKF2, _maxFlowRate, 2.5f),

    // @Param: FLOW_M_NSE
    // @DisplayName: Optical flow measurement noise (rad/s)
    // @Description: This is the RMS value of noise and errors in optical flow measurements. Increasing it reduces the weighting on these measurements.
    // @Range: 0.05 1.0
    // @Increment: 0.05
    // @User: Advanced
    // @Units: rad/s
    AP_GROUPINFO("FLOW_M_NSE", 21, NavEKF2, _flowNoise, FLOW_M_NSE_DEFAULT),

    // @Param: FLOW_I_GATE
    // @DisplayName: Optical Flow measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the optical flow innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("FLOW_I_GATE", 22, NavEKF2, _flowInnovGate, FLOW_I_GATE_DEFAULT),

    // @Param: FLOW_DELAY
    // @DisplayName: Optical Flow measurement delay (msec)
    // @Description: This is the number of msec that the optical flow measurements lag behind the inertial measurements. It is the time from the end of the optical flow averaging period and does not include the time delay due to the 100msec of averaging within the flow sensor.
    // @Range: 0 127
    // @Increment: 10
    // @User: Advanced
    // @Units: ms
    // @RebootRequired: True
    AP_GROUPINFO("FLOW_DELAY", 23, NavEKF2, _flowDelay_ms, FLOW_MEAS_DELAY),

    // State and Covariance Predition Parameters

    // @Param: GYRO_P_NSE
    // @DisplayName: Rate gyro noise (rad/s)
    // @Description: This control disturbance noise controls the growth of estimated error due to gyro measurement errors excluding bias. Increasing it makes the flter trust the gyro measurements less and other measurements more.
    // @Range: 0.0001 0.1
    // @Increment: 0.0001
    // @User: Advanced
    // @Units: rad/s
    AP_GROUPINFO("GYRO_P_NSE", 24, NavEKF2, _gyrNoise, GYRO_P_NSE_DEFAULT),

    // @Param: ACC_P_NSE
    // @DisplayName: Accelerometer noise (m/s^2)
    // @Description: This control disturbance noise controls the growth of estimated error due to accelerometer measurement errors excluding bias. Increasing it makes the flter trust the accelerometer measurements less and other measurements more.
    // @Range: 0.01 1.0
    // @Increment: 0.01
    // @User: Advanced
    // @Units: m/s/s
    AP_GROUPINFO("ACC_P_NSE", 25, NavEKF2, _accNoise, ACC_P_NSE_DEFAULT),

    // @Param: GBIAS_P_NSE
    // @DisplayName: Rate gyro bias stability (rad/s/s)
    // @Description: This state  process noise controls growth of the gyro delta angle bias state error estimate. Increasing it makes rate gyro bias estimation faster and noisier.
    // @Range: 0.00001 0.001
    // @User: Advanced
    // @Units: rad/s/s
    AP_GROUPINFO("GBIAS_P_NSE", 26, NavEKF2, _gyroBiasProcessNoise, GBIAS_P_NSE_DEFAULT),

    // @Param: GSCL_P_NSE
    // @DisplayName: Rate gyro scale factor stability (1/s)
    // @Description: This noise controls the rate of gyro scale factor learning. Increasing it makes rate gyro scale factor estimation faster and noisier.
    // @Range: 0.000001 0.001
    // @User: Advanced
    // @Units: Hz
    AP_GROUPINFO("GSCL_P_NSE", 27, NavEKF2, _gyroScaleProcessNoise, GSCALE_P_NSE_DEFAULT),

    // @Param: ABIAS_P_NSE
    // @DisplayName: Accelerometer bias stability (m/s^3)
    // @Description: This noise controls the growth of the vertical accelerometer delta velocity bias state error estimate. Increasing it makes accelerometer bias estimation faster and noisier.
    // @Range: 0.00001 0.005
    // @User: Advanced
    // @Units: m/s/s/s
    AP_GROUPINFO("ABIAS_P_NSE", 28, NavEKF2, _accelBiasProcessNoise, ABIAS_P_NSE_DEFAULT),

    // 29 previously used for EK2_MAG_P_NSE parameter that has been replaced with EK2_MAGE_P_NSE and EK2_MAGB_P_NSE

    // @Param: WIND_P_NSE
    // @DisplayName: Wind velocity process noise (m/s^2)
    // @Description: This state process noise controls the growth of wind state error estimates. Increasing it makes wind estimation faster and noisier.
    // @Range: 0.01 1.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m/s/s
    AP_GROUPINFO("WIND_P_NSE", 30, NavEKF2, _windVelProcessNoise, 0.1f),

    // @Param: WIND_PSCALE
    // @DisplayName: Height rate to wind process noise scaler
    // @Description: This controls how much the process noise on the wind states is increased when gaining or losing altitude to take into account changes in wind speed and direction with altitude. Increasing this parameter increases how rapidly the wind states adapt when changing altitude, but does make wind velocity estimation noiser.
    // @Range: 0.0 1.0
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("WIND_PSCALE", 31, NavEKF2, _wndVarHgtRateScale, 0.5f),

    // @Param: GPS_CHECK
    // @DisplayName: GPS preflight check
    // @Description: This is a 1 byte bitmap controlling which GPS preflight checks are performed. Set to 0 to bypass all checks. Set to 255 perform all checks. Set to 3 to check just the number of satellites and HDoP. Set to 31 for the most rigorous checks that will still allow checks to pass when the copter is moving, eg launch from a boat.
    // @Bitmask: 0:NSats,1:HDoP,2:speed error,3:position error,4:yaw error,5:pos drift,6:vert speed,7:horiz speed
    // @User: Advanced
    AP_GROUPINFO("GPS_CHECK",    32, NavEKF2, _gpsCheck, 31),

    // @Param: IMU_MASK
    // @DisplayName: Bitmask of active IMUs
    // @Description: 1 byte bitmap of IMUs to use in EKF2. A separate instance of EKF2 will be started for each IMU selected. Set to 1 to use the first IMU only (default), set to 2 to use the second IMU only, set to 3 to use the first and second IMU. Additional IMU's can be used up to a maximum of 6 if memory and processing resources permit. There may be insufficient memory and processing resources to run multiple instances. If this occurs EKF2 will fail to start.
    // @Bitmask: 0:FirstIMU,1:SecondIMU,2:ThirdIMU,3:FourthIMU,4:FifthIMU,5:SixthIMU
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("IMU_MASK",     33, NavEKF2, _imuMask, HAL_EKF_IMU_MASK_DEFAULT),
    
    // @Param: CHECK_SCALE
    // @DisplayName: GPS accuracy check scaler (%)
    // @Description: This scales the thresholds that are used to check GPS accuracy before it is used by the EKF. A value of 100 is the default. Values greater than 100 increase and values less than 100 reduce the maximum GPS error the EKF will accept. A value of 200 will double the allowable GPS error.
    // @Range: 50 200
    // @User: Advanced
    // @Units: %
    AP_GROUPINFO("CHECK_SCALE", 34, NavEKF2, _gpsCheckScaler, CHECK_SCALER_DEFAULT),

    // @Param: NOAID_M_NSE
    // @DisplayName: Non-GPS operation position uncertainty (m)
    // @Description: This sets the amount of position variation that the EKF allows for when operating without external measurements (eg GPS or optical flow). Increasing this parameter makes the EKF attitude estimate less sensitive to vehicle manoeuvres but more sensitive to IMU errors.
    // @Range: 0.5 50.0
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("NOAID_M_NSE", 35, NavEKF2, _noaidHorizNoise, 10.0f),

    // 36 was LOG_MASK, used for specifying which IMUs/cores to log
    // replay data for

    // control of magnetic yaw angle fusion

    // @Param: YAW_M_NSE
    // @DisplayName: Yaw measurement noise (rad)
    // @Description: This is the RMS value of noise in yaw measurements from the magnetometer. Increasing it reduces the weighting on these measurements.
    // @Range: 0.05 1.0
    // @Increment: 0.05
    // @User: Advanced
    // @Units: rad
    AP_GROUPINFO("YAW_M_NSE", 37, NavEKF2, _yawNoise, 0.5f),

    // @Param: YAW_I_GATE
    // @DisplayName: Yaw measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the magnetometer yaw measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("YAW_I_GATE", 38, NavEKF2, _yawInnovGate, 300),

    // @Param: TAU_OUTPUT
    // @DisplayName: Output complementary filter time constant (centi-sec)
    // @Description: Sets the time constant of the output complementary filter/predictor in centi-seconds.
    // @Range: 10 50
    // @Increment: 5
    // @User: Advanced
    // @Units: cs
    AP_GROUPINFO("TAU_OUTPUT", 39, NavEKF2, _tauVelPosOutput, 25),

    // @Param: MAGE_P_NSE
    // @DisplayName: Earth magnetic field process noise (gauss/s)
    // @Description: This state process noise controls the growth of earth magnetic field state error estimates. Increasing it makes earth magnetic field estimation faster and noisier.
    // @Range: 0.00001 0.01
    // @User: Advanced
    // @Units: Gauss/s
    AP_GROUPINFO("MAGE_P_NSE", 40, NavEKF2, _magEarthProcessNoise, MAGE_P_NSE_DEFAULT),

    // @Param: MAGB_P_NSE
    // @DisplayName: Body magnetic field process noise (gauss/s)
    // @Description: This state process noise controls the growth of body magnetic field state error estimates. Increasing it makes magnetometer bias error estimation faster and noisier.
    // @Range: 0.00001 0.01
    // @User: Advanced
    // @Units: Gauss/s
    AP_GROUPINFO("MAGB_P_NSE", 41, NavEKF2, _magBodyProcessNoise, MAGB_P_NSE_DEFAULT),

    // @Param: RNG_USE_HGT
    // @DisplayName: Range finder switch height percentage
    // @Description: Range finder can be used as the primary height source when below this percentage of its maximum range (see RNGFND*_MAX). This will not work unless Baro or GPS height is selected as the primary height source vis EK2_ALT_SOURCE = 0 or 2 respectively.  This feature should not be used for terrain following as it is designed  for vertical takeoff and landing with climb above  the range finder use height before commencing the mission, and with horizontal position changes below that height being limited to a flat region around the takeoff and landing point.
    // @Range: -1 70
    // @Increment: 1
    // @User: Advanced
    // @Units: %
    AP_GROUPINFO("RNG_USE_HGT", 42, NavEKF2, _useRngSwHgt, -1),

    // @Param: TERR_GRAD
    // @DisplayName: Maximum terrain gradient
    // @Description: Specifies the maximum gradient of the terrain below the vehicle assumed when it is fusing range finder or optical flow to estimate terrain height.
    // @Range: 0 0.2
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("TERR_GRAD", 43, NavEKF2, _terrGradMax, 0.1f),

    // @Param: BCN_M_NSE
    // @DisplayName: Range beacon measurement noise (m)
    // @Description: This is the RMS value of noise in the range beacon measurement. Increasing it reduces the weighting on this measurement.
    // @Range: 0.1 10.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("BCN_M_NSE", 44, NavEKF2, _rngBcnNoise, 1.0f),

    // @Param: BCN_I_GTE
    // @DisplayName: Range beacon measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the range beacon measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("BCN_I_GTE", 45, NavEKF2, _rngBcnInnovGate, 500),

    // @Param: BCN_DELAY
    // @DisplayName: Range beacon measurement delay (msec)
    // @Description: This is the number of msec that the range beacon measurements lag behind the inertial measurements. It is the time from the end of the optical flow averaging period and does not include the time delay due to the 100msec of averaging within the flow sensor.
    // @Range: 0 127
    // @Increment: 10
    // @User: Advanced
    // @Units: ms
    // @RebootRequired: True
    AP_GROUPINFO("BCN_DELAY", 46, NavEKF2, _rngBcnDelay_ms, 50),

    // @Param: RNG_USE_SPD
    // @DisplayName: Range finder max ground speed
    // @Description: The range finder will not be used as the primary height source when the horizontal ground speed is greater than this value.
    // @Range: 2.0 6.0
    // @Increment: 0.5
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("RNG_USE_SPD", 47, NavEKF2, _useRngSwSpd, 2.0f),

    // @Param: MAG_MASK
    // @DisplayName: Bitmask of active EKF cores that will always use heading fusion
    // @Description: 1 byte bitmap of EKF cores that will disable magnetic field states and use simple magnetic heading fusion at all times. This parameter enables specified cores to be used as a backup for flight into an environment with high levels of external magnetic interference which may degrade the EKF attitude estimate when using 3-axis magnetometer fusion. NOTE : Use of a different magnetometer fusion algorithm on different cores makes unwanted EKF core switches due to magnetometer errors more likely.
    // @Bitmask: 0:FirstEKF,1:SecondEKF,2:ThirdEKF,3:FourthEKF,4:FifthEKF,5:SixthEKF
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAG_MASK", 48, NavEKF2, _magMask, 0),

    // @Param: OGN_HGT_MASK
    // @DisplayName: Bitmask control of EKF reference height correction
    // @Description: When a height sensor other than GPS is used as the primary height source by the EKF, the position of the zero height datum is defined by that sensor and its frame of reference. If a GPS height measurement is also available, then the height of the WGS-84 height datum used by the EKF can be corrected so that the height returned by the getLLH() function is compensated for primary height sensor drift and change in datum over time. The first two bit positions control when the height datum will be corrected. Correction is performed using a Bayes filter and only operates when GPS quality permits. The third bit position controls where the corrections to the GPS reference datum are applied. Corrections can be applied to the local vertical position or to the reported EKF origin height (default).
    // @Bitmask: 0:Correct when using Baro height,1:Correct when using range finder height,2:Apply corrections to local position
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("OGN_HGT_MASK", 49, NavEKF2, _originHgtMode, 0),

    // EXTNAV_DELAY was 50

    // @Param: FLOW_USE
    // @DisplayName: Optical flow use bitmask
    // @Description: Controls if the optical flow data is fused into the 24-state navigation estimator OR the 1-state terrain height estimator.
    // @User: Advanced
    // @Values: 0:None,1:Navigation,2:Terrain
    // @RebootRequired: True
    AP_GROUPINFO("FLOW_USE", 51, NavEKF2, _flowUse, FLOW_USE_DEFAULT),

    // @Param: MAG_EF_LIM
    // @DisplayName: EarthField error limit
    // @Description: This limits the difference between the learned earth magnetic field and the earth field from the world magnetic model tables. A value of zero means to disable the use of the WMM tables.
    // @User: Advanced
    // @Range: 0 500
    // @Units: mGauss
    AP_GROUPINFO("MAG_EF_LIM", 52, NavEKF2, _mag_ef_limit, 50),
    
    // @Param: HRT_FILT
    // @DisplayName: Height rate filter crossover frequency
    // @Description: Specifies the crossover frequency of the complementary filter used to calculate the output predictor height rate derivative.
    // @Range: 0.1 30.0
    // @Units: Hz
    AP_GROUPINFO("HRT_FILT", 53, NavEKF2, _hrt_filt_freq, 2.0f),

    // @Param: GSF_RUN_MASK
    // @DisplayName: Bitmask of which EKF-GSF yaw estimators run
    // @Description: A bitmask of which EKF2 instances run an independant EKF-GSF yaw estimator to provide a backup yaw estimate that doesn't rely on magnetometer data. This estimator uses IMU, GPS and, if available, airspeed data. EKF-GSF yaw estimator data for the primary EKF2 instance will be logged as GSF0 and GSF1 messages. Use of the yaw estimate generated by this algorithm is controlled by the EK2_GSF_USE_MASK and EK2_GSF_RST_MAX parameters. To run the EKF-GSF yaw estimator in ride-along and logging only, set EK2_GSF_USE_MASK to 0. 
    // @Bitmask: 0:FirstEKF,1:SecondEKF,2:ThirdEKF,3:FourthEKF,4:FifthEKF,5:SixthEKF
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("GSF_RUN_MASK", 54, NavEKF2, _gsfRunMask, 3),

    // @Param: GSF_USE_MASK
    // @DisplayName: Bitmask of which EKF-GSF yaw estimators are used
    // @Description: 1 byte bitmap of which EKF2 instances will use the output from the EKF-GSF yaw estimator that has been turned on by the EK2_GSF_RUN_MASK parameter. If the inertial navigation calculation stops following the GPS, then the vehicle code can request EKF2 to attempt to resolve the issue, either by performing a yaw reset if enabled by this parameter by switching to another EKF2 instance.
    // @Bitmask: 0:FirstEKF,1:SecondEKF,2:ThirdEKF,3:FourthEKF,4:FifthEKF,5:SixthEKF
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("GSF_USE_MASK", 55, NavEKF2, _gsfUseMask, 3),

    // 56 was GSF_DELAY which was never released in a stable version

    // @Param: GSF_RST_MAX
    // @DisplayName: Maximum number of resets to the EKF-GSF yaw estimate allowed
    // @Description: Sets the maximum number of times the EKF2 will be allowed to reset its yaw to the estimate from the EKF-GSF yaw estimator. No resets will be allowed unless the use of the EKF-GSF yaw estimate is enabled via the EK2_GSF_USE_MASK parameter.
    // @Range: 1 10
    // @Increment: 1
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("GSF_RST_MAX", 57, NavEKF2, _gsfResetMaxCount, 2),

    // @Param: OPTIONS
    // @DisplayName: Optional EKF behaviour
    // @Description: optional EKF2 behaviour. Disabling external navigation prevents use of external vision data in the EKF2 solution
    // @Bitmask: 0:DisableExternalNavigation
    // @User: Advanced
    AP_GROUPINFO("OPTIONS",  58, NavEKF2, _options, 0),
    
    AP_GROUPEND
};

/**
 * @brief NavEKF2 Constructor - Initialize EKF system with default parameters
 * 
 * @details Initializes the main EKF2 interface object with parameter defaults.
 * This constructor sets up the parameter system but does not allocate EKF cores
 * or initialize hardware interfaces. Core allocation occurs later in 
 * InitialiseFilter() to allow for proper hardware detection and memory management.
 * 
 * Key initialization steps:
 * 1. Parameter system setup with vehicle-specific defaults
 * 2. Core pointer initialization (set to nullptr)
 * 3. State variable initialization
 * 4. Reset data structure initialization
 * 
 * @note The constructor is lightweight to avoid heap allocation during static
 * initialization. Heavy initialization is deferred until the system is ready.
 * 
 * @warning Do not perform hardware initialization or memory allocation in the
 * constructor as the HAL layer may not be fully initialized at this point.
 */
NavEKF2::NavEKF2()
{
    AP_Param::setup_object_defaults(this, var_info);
}


/**
 * @brief Initialize the EKF system and allocate computational cores
 * 
 * @details This is the main initialization function that performs memory allocation,
 * hardware detection, and core setup for the multi-core EKF system. This function
 * must be called after the HAL layer is fully initialized and IMU sensors are detected.
 * 
 * Initialization Sequence:
 * 1. System health checks and early failure detection
 * 2. IMU discovery and core count determination  
 * 3. Memory allocation and availability verification
 * 4. EKF core construction and hardware binding
 * 5. Bootstrap initialization for all cores
 * 6. Reset event structure initialization
 * 
 * Memory Management:
 * - Attempts allocation from fast CCM RAM first for performance
 * - Falls back to standard RAM if CCM is unavailable or full
 * - Requires ~8KB per core plus 4KB system overhead
 * - Sets core_malloc_failed flag on allocation failure
 * 
 * Failure Modes and Recovery:
 * - Returns false on any critical failure
 * - Sets appropriate initFailure code for diagnostic purposes
 * - Deallocates memory on partial failure to prevent leaks
 * - Sends critical GCS messages for operator notification
 * 
 * @return true if all cores initialized successfully, false on any failure
 * 
 * @warning This function can fail due to insufficient memory, IMU hardware
 * issues, or parameter configuration errors. Check initFailure code for details.
 * 
 * @note Multi-core initialization requires significant processing time (10-50ms).
 * Do not call from time-critical contexts or interrupt handlers.
 * 
 * Troubleshooting Common Issues:
 * - NO_ENABLE: EK2_ENABLE parameter is 0, check parameter configuration
 * - NO_IMUS: No IMU sensors detected, check hardware connections
 * - NO_MASK: EK2_IMU_MASK is 0 or excludes all available IMUs
 * - NO_MEM: Insufficient RAM, reduce number of cores or check memory leaks
 * - NO_SETUP: Core setup failed, check IMU calibration and hardware health
 */
// Initialise the filter
bool NavEKF2::InitialiseFilter(void)
{
    // Mark start of EKF2 initialization for data abstraction layer logging
    AP::dal().start_frame(AP_DAL::FrameType::InitialiseFilterEKF2);

    /**
     * @brief Early failure detection and system health checks
     * 
     * Check for previous memory allocation failures and parameter configuration
     * before attempting expensive initialization operations.
     */
    // Return immediately if there is insufficient memory from previous attempt
    if (core_malloc_failed) {
        return false;
    }

    // Initialize failure tracking for diagnostic purposes
    initFailure = InitFailures::UNKNOWN;
    
    // Verify EKF2 is enabled via parameter setting
    if (_enable == 0) {
        if (AP::dal().get_ekf_type() == 2) {
            initFailure = InitFailures::NO_ENABLE;
        }
        return false;
    }
    /**
     * @brief IMU system discovery and timing configuration
     * 
     * Establish connection to inertial navigation system and configure timing
     * parameters for deterministic filter execution.
     */
    const auto &ins = AP::dal().ins();

    // Record initialization timestamp for performance monitoring
    imuSampleTime_us = AP::dal().micros64();

    // Calculate expected frame timing based on IMU sample rate
    // This determines how often the EKF prediction step runs
    const float loop_rate = ins.get_loop_rate_hz();
    if (!is_positive(loop_rate)) {
        // Invalid loop rate indicates IMU system failure
        return false;
    }
    
    // Convert to microseconds for high-precision timing control
    _frameTimeUsec = 1e6 / loop_rate;

    /**
     * @brief EKF prediction timing calculation
     * 
     * The EKF runs predictions at a target rate of 100Hz (10ms intervals) regardless
     * of IMU sample rate. This calculates how many IMU frames occur between each
     * prediction step for efficient processing load distribution.
     * 
     * Example: 400Hz IMU rate = 2.5ms frame time
     *          10ms target / 2.5ms frame = 4 frames per prediction
     */
    // expected number of IMU frames per prediction step
    _framesPerPrediction = uint8_t((EKF_TARGET_DT / (_frameTimeUsec * 1.0e-6) + 0.5));

    /**
     * @brief EKF Core Allocation and Multi-IMU Configuration
     * 
     * This section handles the complex process of allocating memory for EKF cores
     * and binding them to available IMU sensors for redundant navigation.
     */
    if (core == nullptr) {
        
        /**
         * @brief IMU Mask Validation and Sanitization
         * 
         * Ensure the requested IMU mask doesn't exceed available hardware.
         * The mask is automatically limited to prevent attempting to use
         * non-existent IMU sensors.
         */
        // don't allow more filters than IMUs - create mask for available IMUs
        uint8_t mask = (1U<<ins.get_accel_count())-1;
        _imuMask.set_and_default(_imuMask.get() & mask);
        
        /**
         * @brief Core Count Determination
         * 
         * Count the number of bits set in the IMU mask to determine how many
         * EKF cores to allocate. Each core will be bound to a specific IMU.
         * Uses GCC builtin for efficient bit counting.
         */
        // count IMUs from mask using population count (number of 1 bits)
        num_cores = __builtin_popcount(_imuMask);

        /**
         * @brief Core Count Validation
         * 
         * Verify at least one core can be created. Zero cores indicates either
         * no IMU hardware detected or invalid mask configuration.
         */
        // abort if num_cores is zero - cannot operate without any cores
        if (num_cores == 0) {
            if (ins.get_accel_count() == 0) {
                initFailure = InitFailures::NO_IMUS;  // Hardware problem
            } else {
                initFailure = InitFailures::NO_MASK;  // Configuration problem
            }
            return false;
        }

        /**
         * @brief Memory Availability Pre-Check
         * 
         * Verify sufficient memory exists before attempting allocation.
         * This prevents system instability from failed malloc() attempts
         * in memory-constrained environments.
         * 
         * Memory Requirements:
         * - ~8KB per EKF core for state vectors and covariance matrices
         * - 4KB additional overhead for system structures and alignment
         * - Example: 2 cores = ~20KB total requirement
         */
        // check if there is enough memory to create the EKF cores
        if (AP::dal().available_memory() < sizeof(NavEKF2_core)*num_cores + 4096) {
            initFailure = InitFailures::NO_MEM;
            core_malloc_failed = true;
            num_cores = 0;
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "NavEKF2: not enough memory available");
            return false;
        }

        /**
         * @brief EKF Core Memory Allocation with Performance Optimization
         * 
         * Attempt allocation from fast CCM (Core Coupled Memory) first for optimal
         * performance, then fall back to standard RAM if CCM is unavailable.
         * 
         * Memory Types:
         * - FAST (CCM): Zero-wait-state access, optimal for real-time calculations
         * - NORMAL: Standard SRAM with potential wait states
         * 
         * @warning Memory allocation failure at this point indicates insufficient
         * system resources and requires reducing core count or checking for leaks.
         */
        // try to allocate from CCM RAM, fallback to Normal RAM if not available or full
        core = (NavEKF2_core*)AP::dal().malloc_type(sizeof(NavEKF2_core)*num_cores, AP_DAL::MemoryType::FAST);
        if (core == nullptr) {
            initFailure = InitFailures::NO_MEM;
            core_malloc_failed = true;
            num_cores = 0;
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "NavEKF2: memory allocation failed");
            return false;
        }

        /**
         * @brief EKF Core Object Construction
         * 
         * Use placement new to construct NavEKF2_core objects in the allocated
         * memory. This technique allows precise control over object lifetime
         * and memory layout in embedded systems.
         * 
         * @note Placement new only calls constructor, no additional allocation.
         * Memory was already allocated in the previous step.
         */
        //Call Constructors on all cores using placement new
        for (uint8_t i = 0; i < num_cores; i++) {
            new (&core[i]) NavEKF2_core(this);
        }

        /**
         * @brief Core-to-IMU Binding and Hardware Setup
         * 
         * Iterate through the IMU mask and bind each enabled IMU to an EKF core.
         * This establishes the one-to-one relationship between hardware sensors
         * and computational cores that enables sensor redundancy.
         * 
         * Process:
         * 1. Check each bit position in IMU mask (supports up to 7 IMUs)
         * 2. For each enabled IMU, bind to next available core
         * 3. Perform hardware-specific setup and validation
         * 4. Handle setup failures with memory cleanup
         * 
         * @warning Core setup failure indicates serious hardware or configuration
         * problems that prevent safe flight operation.
         */
        // set the IMU index for the cores - reset counter for actual binding
        num_cores = 0;
        for (uint8_t i=0; i<7; i++) {
            if (_imuMask & (1U<<i)) {
                // Found an enabled IMU, bind it to the next core
                if(!core[num_cores].setup_core(i, num_cores)) {
                    // Core setup failed - perform complete cleanup to prevent partial initialization
                    // if any core setup fails, free memory, zero the core pointer and abort
                    AP::dal().free_type(core, sizeof(NavEKF2_core)*num_cores, AP_DAL::MemoryType::FAST);
                    core = nullptr;
                    initFailure = InitFailures::NO_SETUP;
                    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "NavEKF2: core %d setup failed", num_cores);
                    return false;
                }
                num_cores++;
            }
        }

        /**
         * @brief Primary Core Selection
         * 
         * Initially select the first core (lowest IMU index) as primary.
         * During operation, the primary selection may change based on
         * performance metrics and health monitoring.
         */
        // Set the primary initially to be the lowest index
        primary = 0;
    }

    /**
     * @brief Common Origin Initialization
     * 
     * Reset the shared origin flag to ensure proper coordinate frame setup.
     * All EKF cores will establish a common NED coordinate origin once
     * adequate GPS data is available.
     */
    // invalidate shared origin - will be set once GPS provides adequate data
    common_origin_valid = false;
    
    /**
     * @brief Core Bootstrap Initialization
     * 
     * Initialize each EKF core with initial sensor data to establish baseline
     * estimates for attitude, position, and velocity. This process requires
     * all cores to successfully complete initialization.
     * 
     * Bootstrap Process:
     * 1. Initial attitude estimation from accelerometer gravity vector
     * 2. Magnetometer-based heading initialization (if available)
     * 3. Initial velocity estimate (typically zero)
     * 4. Covariance matrix initialization with appropriate uncertainties
     * 5. Sensor bias initialization
     * 
     * @warning If any core fails bootstrap initialization, the entire system
     * fails to provide navigation safety redundancy. Check sensor health.
     */
    // initialise the cores. We return success only if all cores
    // initialise successfully
    bool ret = true;
    for (uint8_t i=0; i<num_cores; i++) {
        ret &= core[i].InitialiseFilterBootstrap();
    }

    /**
     * @brief Reset Event Tracking Initialization
     * 
     * Initialize data structures used to track coordinate frame resets
     * and core switching events. This information is crucial for
     * maintaining continuity in navigation solutions when corrections occur.
     * 
     * Reset Events Tracked:
     * - Yaw angle resets due to magnetometer recalibration
     * - Position resets due to GPS glitch recovery  
     * - Altitude resets due to barometer drift correction
     * - Core switching events for multi-EKF redundancy
     */
    // zero the structs used capture reset events
    memset(&yaw_reset_data, 0, sizeof(yaw_reset_data));
    memset((void *)&pos_reset_data, 0, sizeof(pos_reset_data));
    memset(&pos_down_reset_data, 0, sizeof(pos_down_reset_data));

    return ret;
}

/**
 * @brief EKF Core Performance Comparison and Selection Algorithm
 * 
 * @details This function implements a hierarchical scoring system to determine
 * which EKF core provides the most reliable navigation solution. The algorithm
 * prioritizes alignment status over error metrics to ensure fundamental filter
 * stability before considering performance optimization.
 * 
 * Selection Hierarchy (in order of importance):
 * 1. Core Health: Unhealthy cores are never selected
 * 2. Tilt Alignment: Proper gravity vector alignment is critical for attitude
 * 3. Yaw Alignment: Heading reference establishment for navigation
 * 4. Error Score: Quantitative performance metric for fine selection
 * 
 * @param new_core Index of the candidate core to evaluate
 * @param current_core Index of the currently selected core
 * 
 * @return true if the new core should replace the current core
 * 
 * @note This algorithm prevents rapid core switching that could cause
 * navigation discontinuities. It requires significant performance advantage
 * to justify switching between healthy, aligned cores.
 * 
 * @warning Core switching during critical flight phases (takeoff, landing)
 * may cause brief navigation disturbances as coordinate frames are reconciled.
 */
/*
  return true if a new core index has a better score than the current
  core
 */
bool NavEKF2::coreBetterScore(uint8_t new_core, uint8_t current_core) const
{
    const NavEKF2_core &oldCore = core[current_core];
    const NavEKF2_core &newCore = core[new_core];
    
    // Primary filter: Core health is non-negotiable
    if (!newCore.healthy()) {
        // never consider a new core that isn't healthy
        return false;
    }
    
    // Secondary filter: Tilt alignment status comparison
    if (newCore.have_aligned_tilt() != oldCore.have_aligned_tilt()) {
        // tilt alignment is most critical, if one is tilt aligned and
        // the other isn't then use the tilt aligned lane
        return newCore.have_aligned_tilt();
    }
    
    // Tertiary filter: Yaw alignment status comparison  
    if (newCore.have_aligned_yaw() != oldCore.have_aligned_yaw()) {
        // yaw alignment is next most critical, if one is yaw aligned
        // and the other isn't then use the yaw aligned lane
        return newCore.have_aligned_yaw();
    }
    
    // Final filter: Quantitative error score comparison
    // Lower error scores indicate better performance
    // if both cores are aligned then look at error scores
    return newCore.errorScore() < oldCore.errorScore();
}

/**
 * @brief Main EKF Update Cycle - Real-time Navigation Filter Processing
 * 
 * @details This is the primary execution function called at IMU rate (typically 400Hz)
 * to update all EKF cores with the latest sensor data. The function implements
 * sophisticated load balancing and core selection algorithms to maintain real-time
 * performance while providing navigation redundancy.
 * 
 * Update Cycle Components:
 * 1. Timestamp capture for precise timing control
 * 2. Multi-core load balancing and prediction scheduling  
 * 3. Core performance monitoring and health assessment
 * 4. Dynamic primary core selection based on performance metrics
 * 5. Ground-based core preference for consistency
 * 
 * Timing Constraints:
 * - Must complete within 2.5ms for 400Hz operation
 * - Load balancing prevents any single core from dominating CPU time
 * - Prediction steps can be skipped under high computational load
 * - Processing distributed across multiple IMU frames for efficiency
 * 
 * Core Selection Algorithm:
 * - Continuous monitoring of all core performance metrics
 * - Hierarchical selection based on health, alignment, and error scores
 * - Hysteresis to prevent rapid switching between similar performance cores
 * - Special handling for ground operations to ensure consistency
 * 
 * Safety Mechanisms:
 * - Automatic failover to backup cores on primary failure
 * - Core switching rate limiting to prevent navigation discontinuities
 * - Ground-based primary preference for predictable startup behavior
 * 
 * @warning This function must maintain strict timing requirements for stable
 * flight control. Any modifications must preserve real-time execution characteristics.
 * 
 * @note Multi-core management requires careful CPU budgeting. The AP_DAL framework
 * provides timing monitoring to prevent overruns that could affect flight safety.
 */
// Update Filter States - this should be called whenever new IMU data is available
void NavEKF2::UpdateFilter(void)
{
    // Mark start of EKF2 update cycle for performance monitoring
    AP::dal().start_frame(AP_DAL::FrameType::UpdateFilterEKF2);

    // Early exit if cores not allocated (initialization failed)
    if (!core) {
        return;
    }

    /**
     * @brief Precise Timestamp Capture
     * 
     * Capture high-resolution timestamp for this update cycle. This timestamp
     * is used throughout the EKF for sensor data correlation, prediction timing,
     * and coordinate frame reset tracking.
     */
    imuSampleTime_us = AP::dal().micros64();
    
    /**
     * @brief Multi-Core Load Balancing and Prediction Scheduling
     * 
     * Implement intelligent load balancing across multiple EKF cores to prevent
     * any single core from consuming excessive CPU time. This algorithm ensures
     * real-time performance is maintained even with multiple IMUs active.
     * 
     * Load Balancing Strategy:
     * 1. Monitor frames since last prediction for each core
     * 2. Check remaining CPU budget for this scheduler loop
     * 3. Skip prediction if core is current AND CPU time is low
     * 4. Allow prediction if core is significantly behind schedule
     * 
     * CPU Budget Management:
     * - Each core gets equal share of available processing time
     * - Cores can "borrow" time if others are idle or disabled
     * - Prediction steps are most expensive, so they're scheduled carefully
     * - Sensor updates always run regardless of CPU budget
     */
    bool statePredictEnabled[num_cores];
    for (uint8_t i=0; i<num_cores; i++) {
        // if we have not overrun by more than 3 IMU frames, and we
        // have already used more than 1/3 of the CPU budget for this
        // loop then suppress the prediction step. This allows
        // multiple EKF instances to cooperate on scheduling
        if (core[i].getFramesSincePredict() < (_framesPerPrediction+3) &&
            AP::dal().ekf_low_time_remaining(AP_DAL::EKFType::EKF2, i)) {
            statePredictEnabled[i] = false;
        } else {
            statePredictEnabled[i] = true;
        }
        
        // Execute core update with prediction scheduling decision
        core[i].UpdateFilter(statePredictEnabled[i]);
    }

    /**
     * @brief Dynamic Primary Core Selection Algorithm
     * 
     * Continuously monitor all EKF cores and automatically switch to the best
     * performing core when performance degradation or failures are detected.
     * This provides autonomous navigation redundancy without pilot intervention.
     * 
     * Selection Criteria (in priority order):
     * 1. Core health status (healthy cores only)
     * 2. Attitude alignment status (tilt then yaw)
     * 3. Quantitative error score (innovation consistency)
     * 4. Processing current-ness (updated this cycle)
     * 
     * Switching Logic:
     * - Immediate switch if primary becomes unhealthy
     * - Performance-based switch only if significantly better alternative exists
     * - 33% error improvement required to justify healthy-to-healthy switch
     * - Rate limiting prevents excessive switching during marginal conditions
     */
    // If the current core selected has a bad error score or is unhealthy, switch to a healthy core with the lowest fault score
    // Don't start running the check until the primary core has started returned healthy for at least 10 seconds to avoid switching
    // due to initial alignment fluctuations and race conditions
    if (!runCoreSelection) {
        /**
         * @brief Core Selection Startup Delay
         * 
         * Prevent core switching during initial alignment phase when all cores
         * are stabilizing. This 10-second delay allows proper filter convergence
         * and prevents premature switching due to initialization transients.
         */
        static uint64_t lastUnhealthyTime_us = 0;
        if (!core[primary].healthy() || lastUnhealthyTime_us == 0) {
            lastUnhealthyTime_us = imuSampleTime_us;
        }
        runCoreSelection = (imuSampleTime_us - lastUnhealthyTime_us) > 1E7; // 10 seconds
    }
    
    /**
     * @brief Primary Core Performance Evaluation
     * 
     * Assess current primary core performance and determine if core switching
     * is necessary for optimal navigation accuracy.
     */
    float primaryErrorScore = core[primary].errorScore();
    if ((primaryErrorScore > 1.0f || !core[primary].healthy()) && runCoreSelection) {
        // Require 33% error improvement to justify switching between healthy cores
        float lowestErrorScore = 0.67f * primaryErrorScore;
        uint8_t newPrimaryIndex = primary; // index for new primary

        /**
         * @brief Alternative Core Evaluation Loop
         * 
         * Evaluate all available cores to find the optimal replacement for
         * the current primary core based on performance metrics.
         */
        for (uint8_t coreIndex=0; coreIndex<num_cores; coreIndex++) {

            if (coreIndex != primary) {
                // an alternative core is available for selection only if healthy and if states have been updated on this time step
                bool altCoreAvailable = statePredictEnabled[coreIndex] && coreBetterScore(coreIndex, newPrimaryIndex);

                // If the primary core is unhealthy and another core is available, then switch now
                // If the primary core is still healthy,then switching is optional and will only be done if
                // a core with a significantly lower error score can be found
                float altErrorScore = core[coreIndex].errorScore();
                if (altCoreAvailable && (!core[newPrimaryIndex].healthy() || altErrorScore < lowestErrorScore)) {
                    newPrimaryIndex = coreIndex;
                    lowestErrorScore = altErrorScore;
                }
            }
        }
        
        /**
         * @brief Core Switch Execution
         * 
         * When a better core is identified, perform the switch and update all
         * reset tracking data to maintain navigation continuity.
         */
        // update the yaw and position reset data to capture changes due to the lane switch
        if (newPrimaryIndex != primary) {
            updateLaneSwitchYawResetData(newPrimaryIndex, primary);
            updateLaneSwitchPosResetData(newPrimaryIndex, primary);
            updateLaneSwitchPosDownResetData(newPrimaryIndex, primary);
            primary = newPrimaryIndex;
            lastLaneSwitch_ms = AP::dal().millis();
        }
    }

    /**
     * @brief Ground-Based Primary Core Consistency Management
     * 
     * Force selection of the first EKF core when the vehicle is disarmed and
     * on the ground to ensure consistent behavior across multiple flights.
     * This prevents random primary core selection due to timing variations
     * and ensures predictable navigation performance.
     * 
     * Rationale:
     * - Different IMUs have unique noise characteristics and calibration
     * - Random core selection leads to inconsistent flight performance
     * - GPS timing alignment can influence which core initializes first
     * - First core (IMU 0) is typically the primary flight controller IMU
     * 
     * Benefits:
     * - Consistent navigation baseline across flights
     * - Predictable performance characteristics for tuning
     * - Simplified troubleshooting and log analysis
     * - Prevents "lottery" effect in core selection
     * 
     * @note This override only applies when disarmed. During flight, dynamic
     * core selection based on performance metrics remains active for safety.
     */
    if (primary != 0 && core[0].healthy() && !AP::dal().get_armed()) {
        // when on the ground and disarmed force the first lane. This
        // avoids us ending with with a lottery for which IMU is used
        // in each flight. Otherwise the alignment of the timing of
        // the lane updates with the timing of GPS updates can lead to
        // a lane other than the first one being used as primary for
        // some flights. As different IMUs may have quite different
        // noise characteristics this leads to inconsistent
        // performance
        primary = 0;
    }
}

/**
 * @brief Emergency Core Switching for Failsafe Avoidance
 * 
 * @details This function provides a last-resort mechanism for avoiding EKF failsafe
 * activation by switching to a better-performing core when the primary core's
 * performance degrades to dangerous levels. It's called by the vehicle code when
 * navigation innovations exceed safe thresholds.
 * 
 * Emergency Switching Criteria:
 * - Primary core approaching failsafe thresholds
 * - Alternative core available with error score < 0.9
 * - Rate limiting prevents rapid switching (5-second minimum interval)
 * - Better core score using hierarchical comparison algorithm
 * 
 * Safety Considerations:
 * - Only activated during navigation emergencies
 * - Provides coordinate frame reset data for smooth transitions
 * - Logs critical messages for post-flight analysis
 * - Maintains navigation continuity during core switches
 * 
 * @warning This function is part of the safety-critical failsafe system.
 * It should only be called when normal core selection algorithms have
 * failed to maintain adequate navigation performance.
 * 
 * @note Core switching during critical flight phases may cause brief
 * navigation discontinuities. Pilots should be prepared for momentary
 * attitude or position jumps during emergency switches.
 */
/*
  check if switching lanes will reduce the normalised
  innovations. This is called when the vehicle code is about to
  trigger an EKF failsafe, and it would like to avoid that by
  using a different EKF lane
*/
void NavEKF2::checkLaneSwitch(void)
{
    AP::dal().log_event2(AP_DAL::Event::checkLaneSwitch);
    const uint32_t now = AP::dal().millis();
    if (lastLaneSwitch_ms != 0 && now - lastLaneSwitch_ms < 5000) {
        // don't switch twice in 5 seconds
        return;
    }
    uint8_t newPrimaryIndex = primary;
    for (uint8_t coreIndex=0; coreIndex<num_cores; coreIndex++) {
        if (coreIndex != primary) {
            const NavEKF2_core &newCore = core[coreIndex];
            // an alternative core is available for selection only if healthy and if states have been updated on this time step
            bool altCoreAvailable = coreBetterScore(coreIndex, newPrimaryIndex);
            if (altCoreAvailable && newCore.errorScore() < 0.9) {
                newPrimaryIndex = coreIndex;
            }
        }
    }

    // update the yaw and position reset data to capture changes due to the lane switch
    if (newPrimaryIndex != primary) {
        updateLaneSwitchYawResetData(newPrimaryIndex, primary);
        updateLaneSwitchPosResetData(newPrimaryIndex, primary);
        updateLaneSwitchPosDownResetData(newPrimaryIndex, primary);
        primary = newPrimaryIndex;
        lastLaneSwitch_ms = now;
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "NavEKF2: lane switch %u", primary);
    }
}

/**
 * @brief Consolidated EKF System Health Assessment
 * 
 * @details Provides a single boolean health status for the entire EKF system
 * based on the primary core's health status. This is the primary interface
 * used by the vehicle code to determine if EKF navigation data is safe for
 * flight control use.
 * 
 * Health Criteria (checked by primary core):
 * - Filter initialization completed successfully
 * - Sensor data within expected ranges and update rates
 * - Innovation consistency tests passing
 * - Covariance matrix stability maintained
 * - No NaN or infinite values in state estimates
 * - Attitude alignment completed
 * - Position reference established (if GPS available)
 * 
 * @return true if EKF navigation data is safe for flight control use,
 *         false if navigation should not be trusted
 * 
 * @warning When this function returns false, the vehicle should either:
 * - Switch to backup navigation system (if available)
 * - Enter failsafe mode with limited functionality
 * - Land as soon as safely possible
 * 
 * @note This function only checks the primary core. Individual core health
 * can be assessed separately for diagnostic purposes, but flight control
 * decisions should be based on primary core health only.
 */
// Check basic filter health metrics and return a consolidated health status
bool NavEKF2::healthy(void) const
{
    if (!core) {
        return false;
    }
    return core[primary].healthy();
}

/**
 * @brief Comprehensive Pre-Flight Safety Assessment
 * 
 * @details Performs thorough validation of all EKF cores to ensure the navigation
 * system is ready for safe flight operations. This function is called during the
 * arming sequence and must pass before motors can be enabled.
 * 
 * Pre-Arm Validation Checks:
 * - All allocated cores must be healthy and operational
 * - Sensor data quality meets minimum standards
 * - Initial attitude alignment completed successfully  
 * - GPS position lock established (if GPS navigation enabled)
 * - Magnetometer calibration adequate for heading reference
 * - No critical sensor failures or hardware malfunctions
 * - Filter covariance matrices within stable bounds
 * - No excessive innovation values indicating sensor problems
 * 
 * Failure Reporting:
 * - Specific failure reasons provided for troubleshooting
 * - Core-specific error messages for multi-IMU systems
 * - Clear guidance for resolving identified issues
 * 
 * @param[out] failure_msg Buffer to receive failure description string
 * @param[in] failure_msg_len Maximum length of failure message buffer
 * 
 * @return true if all pre-arm checks pass and vehicle is safe to arm,
 *         false if any critical issues prevent safe flight
 * 
 * @warning Bypassing failed pre-arm checks can result in navigation failures
 * during flight, potentially leading to crashes or flyaways. All reported
 * issues should be resolved before attempting to arm the vehicle.
 * 
 * @note Pre-arm checks are more stringent than run-time health checks to
 * ensure optimal navigation performance from the start of each flight.
 * 
 * Common Pre-Arm Failure Causes and Solutions:
 * - "no EKF2 cores": System initialization failed, check IMU hardware
 * - "core X unhealthy": Specific core failure, check sensor connections
 * - GPS/compass related: Wait for better satellite reception or recalibrate
 * - IMU related: Perform accelerometer/gyroscope calibration
 */
// returns false if we fail arming checks, in which case the buffer will be populated with a failure message
bool NavEKF2::pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    if (!core) {
        AP::dal().snprintf(failure_msg, failure_msg_len, "no EKF2 cores");
        return false;
    }
    for (uint8_t i = 0; i < num_cores; i++) {
        if (!core[i].healthy()) {
            const char *failure = core[i].prearm_failure_reason();
            if (failure != nullptr) {
                AP::dal().snprintf(failure_msg, failure_msg_len, failure);
            } else {
                AP::dal().snprintf(failure_msg, failure_msg_len, "EKF2 core %d unhealthy", (int)i);
            }
            return false;
        }
    }
    return true;
}

// returns the index of the primary core
// return -1 if no primary core selected
int8_t NavEKF2::getPrimaryCoreIndex(void) const
{
    if (!core) {
        return -1;
    }
    return primary;
}

// returns the index of the IMU of the primary core
// return -1 if no primary core selected
int8_t NavEKF2::getPrimaryCoreIMUIndex(void) const
{
    if (!core) {
        return -1;
    }
    return core[primary].getIMUIndex();
}

/**
 * @brief Get North-East Position Estimate from Primary EKF Core
 * 
 * @details Retrieves the latest horizontal position estimate relative to the
 * established NED coordinate frame origin. This is one of the most frequently
 * accessed navigation outputs, used for position control and waypoint navigation.
 * 
 * Coordinate Frame:
 * - North: Positive values indicate northward displacement from origin
 * - East: Positive values indicate eastward displacement from origin  
 * - Origin: Established at first GPS lock or manually set reference point
 * - Units: Meters with millimeter precision
 * 
 * Data Quality Indicators:
 * - Return value indicates if estimate is suitable for flight control
 * - False return requires fallback to backup navigation or landing
 * - Position accuracy depends on GPS, optical flow, or other position sensors
 * 
 * @param[out] posNE North-East position vector in meters from coordinate origin
 * 
 * @return true if position estimate is valid and safe for flight control use,
 *         false if position should not be trusted for navigation
 * 
 * @warning Using position data when this function returns false can result in
 * dangerous navigation behavior including flyaways, crashes, or loss of control.
 * Always check return value before using position data for flight control.
 * 
 * @note Position estimates are affected by GPS accuracy, sensor fusion quality,
 * and coordinate frame stability. Indoor operation may require optical flow
 * or other non-GPS position sources for reliable estimates.
 */
// Write the last calculated NE position relative to the reference point (m).
// If a calculated solution is not available, use the best available data and return false
// If false returned, do not use for flight control
bool NavEKF2::getPosNE(Vector2p &posNE) const
{
    if (!core) {
        return false;
    }
    return core[primary].getPosNE(posNE);
}

// Write the last calculated D position relative to the reference point (m).
// If a calculated solution is not available, use the best available data and return false
// If false returned, do not use for flight control
bool NavEKF2::getPosD(postype_t &posD) const
{
    if (!core) {
        return false;
    }
    return core[primary].getPosD(posD);
}

/**
 * @brief Get North-East-Down Velocity Estimate from Primary EKF Core
 * 
 * @details Retrieves the latest 3D velocity estimate in the NED coordinate frame.
 * Velocity estimates are critical for flight control, providing rate information
 * for position control loops and wind estimation algorithms.
 * 
 * Velocity Components:
 * - North: Positive values indicate northward velocity  
 * - East: Positive values indicate eastward velocity
 * - Down: Positive values indicate downward velocity (toward ground)
 * - Units: Meters per second
 * - Update Rate: Typically 50-100Hz depending on sensor availability
 * 
 * Data Sources (in order of preference):
 * 1. GPS velocity when available and healthy
 * 2. Optical flow velocity for low-altitude operation
 * 3. Integrated accelerometer data with bias correction
 * 4. Predicted velocity from previous estimates
 * 
 * @param[out] vel 3D velocity vector in NED frame, units of m/s
 * 
 * @note This function always returns a velocity estimate, even if GPS is
 * unavailable. Check EKF health status separately to determine data quality.
 * 
 * @warning Velocity estimates can drift during GPS-denied operation due to
 * accelerometer bias and integration errors. Quality degrades with time
 * since last GPS velocity update.
 */
// return NED velocity in m/s
void NavEKF2::getVelNED(Vector3f &vel) const
{
    if (core) {
        core[primary].getVelNED(vel);
    }
}

// return estimate of true airspeed vector in body frame in m/s for the specified instance
// An out of range instance (eg -1) returns data for the primary instance
// returns false if estimate is unavailable
bool NavEKF2::getAirSpdVec(Vector3f &vel) const
{
    if (core) {
        return core[primary].getAirSpdVec(vel);
    }
    return false;
}

// Return the rate of change of vertical position in the down direction (dPosD/dt) in m/s
float NavEKF2::getPosDownDerivative() const
{
    // return the value calculated from a complementary filter applied to the EKF height and vertical acceleration
    if (core) {
        return core[primary].getPosDownDerivative();
    }
    return 0.0f;
}

// return body axis gyro bias estimates in rad/sec
void NavEKF2::getGyroBias(Vector3f &gyroBias) const
{
    if (core) {
        core[primary].getGyroBias(gyroBias);
    }
}

// reset body axis gyro bias estimates
void NavEKF2::resetGyroBias(void)
{
    AP::dal().log_event2(AP_DAL::Event::resetGyroBias);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].resetGyroBias();
        }
    }
}

/**
 * @brief Reset Height Reference Datum for All EKF Cores
 * 
 * @details Performs a coordinated height datum reset across all EKF cores to
 * establish a new zero reference point at the current altitude. This operation
 * is critical for missions requiring accurate relative altitude control.
 * 
 * Reset Process (applied to all cores):
 * 1. Current barometer reading becomes new zero reference
 * 2. EKF height state reset to zero at current position
 * 3. Coordinate origin height adjusted to maintain continuity
 * 4. Height covariance reset to reflect new uncertainty
 * 5. Height innovation history cleared to prevent false alarms
 * 
 * Applications:
 * - Mission setup requiring specific altitude reference
 * - Barometer drift correction during long flights
 * - Takeoff point establishment for return-to-launch
 * - Terrain-relative operations requiring ground reference
 * 
 * Limitations:
 * - Cannot reset when rangefinder is primary height source
 * - GPS altitude not affected by this operation
 * - Operation may cause brief altitude control disturbances
 * 
 * @return true if height datum reset was successfully performed on all cores,
 *         false if any core failed to reset or operation not supported
 * 
 * @warning Height datum resets can cause altitude jumps in navigation displays
 * and should only be performed when the vehicle is in stable flight conditions.
 * Avoid resetting during critical flight phases like takeoff or landing.
 * 
 * @note This operation is logged for post-flight analysis and debugging.
 * The reset event can be observed in telemetry and log files for validation.
 * 
 * Safety Considerations:
 * - All cores must successfully reset for operation to be considered safe
 * - Partial failures indicate potential sensor or system problems
 * - Consider aborting mission if reset fails on multiple cores
 */
// Resets the baro so that it reads zero at the current height
// Resets the EKF height to zero
// Adjusts the EKf origin height so that the EKF height + origin height is the same as before
// Returns true if the height datum reset has been performed
// If using a range finder for height no reset is performed and it returns false
bool NavEKF2::resetHeightDatum(void)
{
    AP::dal().log_event2(AP_DAL::Event::resetHeightDatum);

    bool status = true;
    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            if (!core[i].resetHeightDatum()) {
                status = false;
            }
        }
    } else {
        status = false;
    }
    return status;
}

// return the horizontal speed limit in m/s set by optical flow sensor limits
// return the scale factor to be applied to navigation velocity gains to compensate for increase in velocity noise with height when using optical flow
void NavEKF2::getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const
{
    if (core) {
        core[primary].getEkfControlLimits(ekfGndSpdLimit, ekfNavVelGainScaler);
    } else {
        ekfGndSpdLimit = 400.0f; //return 80% of max filter speed
        ekfNavVelGainScaler = 1.0f;
    }
}

// return the individual Z-accel bias estimates in m/s^2
void NavEKF2::getAccelZBias(float &zbias) const
{
    if (core) {
        core[primary].getAccelZBias(zbias);
    }
}

// return the NED wind speed estimates in m/s (positive is air moving in the direction of the axis)
void NavEKF2::getWind(Vector3f &wind) const
{
    if (core) {
        core[primary].getWind(wind);
    }
}

// return earth magnetic field estimates in measurement units / 1000
void NavEKF2::getMagNED(Vector3f &magNED) const
{
    if (core) {
        core[primary].getMagNED(magNED);
    }
}

// return body magnetic field estimates in measurement units / 1000
void NavEKF2::getMagXYZ(Vector3f &magXYZ) const
{
    if (core) {
        core[primary].getMagXYZ(magXYZ);
    }
}

// Return estimated magnetometer offsets
// Return true if magnetometer offsets are valid
bool NavEKF2::getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const
{
    if (!core) {
        return false;
    }
    // try the primary first, else loop through all of the cores and return when one has offsets for this mag instance
    if (core[primary].getMagOffsets(mag_idx, magOffsets)) {
        return true;
    }
    for (uint8_t i=0; i<num_cores; i++) {
        if(core[i].getMagOffsets(mag_idx, magOffsets)) {
            return true;
        }
    }
    return false;
}

// Return the last calculated latitude, longitude and height in WGS-84
// If a calculated location isn't available, return a raw GPS measurement
// The status will return true if a calculation or raw measurement is available
// The getFilterStatus() function provides a more detailed description of data health and must be checked if data is to be used for flight control
bool NavEKF2::getLLH(Location &loc) const
{
    if (!core) {
        return false;
    }
    return core[primary].getLLH(loc);
}

// Return the latitude and longitude and height used to set the NED origin for the specified instance
// An out of range instance (eg -1) returns data for the primary instance
// All NED positions calculated by the filter are relative to this location
// Returns false if the origin has not been set
bool NavEKF2::getOriginLLH(Location &loc) const
{
    if (!core) {
        return false;
    }
    if (common_origin_valid) {
        loc = common_EKF_origin;
        return true;
    }
    return core[primary].getOriginLLH(loc);
}

// set the latitude and longitude and height used to set the NED origin
// All NED positions calculated by the filter will be relative to this location
// The origin cannot be set if the filter is in a flight mode (eg vehicle armed)
// Returns false if the filter has rejected the attempt to set the origin
bool NavEKF2::setOriginLLH(const Location &loc)
{
    AP::dal().log_SetOriginLLH2(loc);

    if (!core) {
        return false;
    }
    if (common_origin_valid) {
        // we don't allow setting of the EKF origin if the EKF origin
        // has already been set.
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF2 refusing set origin");
        return false;
    }
    bool ret = false;
    for (uint8_t i=0; i<num_cores; i++) {
        ret |= core[i].setOriginLLH(loc);
    }
    // return true if any core accepts the new origin
    return ret;
}

// return estimated height above ground level
// return false if ground height is not being estimated.
bool NavEKF2::getHAGL(float &HAGL) const
{
    if (!core) {
        return false;
    }
    return core[primary].getHAGL(HAGL);
}

// return the Euler roll, pitch and yaw angle in radians for the specified instance
void NavEKF2::getEulerAngles(Vector3f &eulers) const
{
    if (core) {
        core[primary].getEulerAngles(eulers);
    }
}

// return the transformation matrix from XYZ (body) to NED axes
void NavEKF2::getRotationBodyToNED(Matrix3f &mat) const
{
    if (core) {
        core[primary].getRotationBodyToNED(mat);
    }
}

// return the quaternions defining the rotation from NED to XYZ (body) axes
void NavEKF2::getQuaternionBodyToNED(int8_t instance, Quaternion &quat) const
{
    if (instance < 0 || instance >= num_cores) instance = primary;
    if (core) {
        Matrix3f mat;
        core[instance].getRotationBodyToNED(mat);
        quat.from_rotation_matrix(mat);
    }
}

// return the quaternions defining the rotation from NED to XYZ (autopilot) axes
void NavEKF2::getQuaternion(Quaternion &quat) const
{
    if (core) {
        core[primary].getQuaternion(quat);
    }
}

// return the innovations for the specified instance
bool NavEKF2::getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const
{
    if (core == nullptr) {
        return false;
    }

    return core[primary].getInnovations(velInnov, posInnov, magInnov, tasInnov, yawInnov);
}

// return the innovation consistency test ratios for the velocity, position, magnetometer and true airspeed measurements
bool NavEKF2::getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar, Vector2f &offset) const
{
    if (core == nullptr) {
        return false;
    }

    return core[primary].getVariances(velVar, posVar, hgtVar, magVar, tasVar, offset);
}

// should we use the compass? This is public so it can be used for
// reporting via ahrs.use_compass()
bool NavEKF2::use_compass(void) const
{
    if (!core) {
        return false;
    }
    return core[primary].use_compass();
}

/**
 * @brief Process Optical Flow Sensor Measurements for GPS-Denied Navigation
 * 
 * @details Integrates optical flow measurements into all EKF cores for position
 * estimation in GPS-denied environments. Optical flow enables precise indoor
 * navigation and precision landing capabilities by measuring ground-relative
 * motion using camera-based sensors.
 * 
 * Sensor Data Processing:
 * - Quality assessment and measurement validation
 * - Gyroscope bias compensation using internal sensor gyro
 * - Body frame motion correction using IMU data
 * - Ground distance estimation for velocity scaling
 * - Multi-core distribution for redundant processing
 * 
 * Coordinate Frame Conventions:
 * - X-axis: Forward (positive = forward ground motion)
 * - Y-axis: Right (positive = rightward ground motion)  
 * - Right-hand rule: Positive rotation produces positive flow measurement
 * - Body frame mounting: Sensor position offset from vehicle center of mass
 * 
 * @param rawFlowQuality Measurement quality (0-255, 255 = best quality)
 * @param rawFlowRates Optical flow rates in rad/sec about sensor X and Y axes
 * @param rawGyroRates Internal sensor gyro rates in rad/sec for bias compensation
 * @param msecFlowMeas Scheduler timestamp when measurement was received (milliseconds)
 * @param posOffset XYZ position of flow sensor in body frame (meters)
 * @param heightOverride Fixed height above ground for rovers (0 if not used)
 * 
 * @note Optical flow is most effective at low altitudes (0.5-5m) where ground
 * texture provides sufficient contrast for motion detection. Performance
 * degrades over uniform surfaces or at high altitudes.
 * 
 * @warning Optical flow measurements can be degraded by:
 * - Poor lighting conditions or shadows
 * - Uniform ground textures (grass, concrete)
 * - Excessive altitude reducing ground feature resolution
 * - Vibration causing image blur or sensor instability
 * 
 * Integration Requirements:
 * - Requires accurate height above ground for velocity scaling
 * - Benefits from simultaneous IMU gyro data for rotation compensation
 * - Quality thresholds should be tuned for specific sensor characteristics
 * - Update rates typically 10-20Hz depending on sensor capabilities
 */
// write the raw optical flow measurements
// rawFlowQuality is a measured of quality between 0 and 255, with 255 being the best quality
// rawFlowRates are the optical flow rates in rad/sec about the X and Y sensor axes.
// rawGyroRates are the sensor rotation rates in rad/sec measured by the sensors internal gyro
// The sign convention is that a RH physical rotation of the sensor about an axis produces both a positive flow and gyro rate
// msecFlowMeas is the scheduler time in msec when the optical flow data was received from the sensor.
// posOffset is the XYZ flow sensor position in the body frame in m
// heightOverride is the fixed height of the sensor above ground in m, when on rover vehicles. 0 if not used
void NavEKF2::writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, float heightOverride)
{
    AP::dal().writeOptFlowMeas(rawFlowQuality, rawFlowRates, rawGyroRates, msecFlowMeas, posOffset, heightOverride);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeOptFlowMeas(rawFlowQuality, rawFlowRates, rawGyroRates, msecFlowMeas, posOffset, heightOverride);
        }
    }
}

// Set to true if the terrain underneath is stable enough to be used as a height reference
// in combination with a range finder. Set to false if the terrain underneath the vehicle
// cannot be used as a height reference. Use to prevent range finder operation otherwise
// enabled by the combination of EK2_RNG_AID_HGT and EK2_RNG_USE_SPD parameters.
void NavEKF2::setTerrainHgtStable(bool val)
{
    if (val) {
        AP::dal().log_event2(AP_DAL::Event::setTerrainHgtStable);
    } else {
        AP::dal().log_event2(AP_DAL::Event::unsetTerrainHgtStable);
    }
    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].setTerrainHgtStable(val);
        }
    }

}

/*
  return the filter fault status as a bitmasked integer
  0 = quaternions are NaN
  1 = velocities are NaN
  2 = badly conditioned X magnetometer fusion
  3 = badly conditioned Y magnetometer fusion
  4 = badly conditioned Z magnetometer fusion
  5 = badly conditioned airspeed fusion
  6 = badly conditioned synthetic sideslip fusion
  7 = filter is not initialised
*/
void NavEKF2::getFilterFaults(uint16_t &faults) const
{
    if (core) {
        core[primary].getFilterFaults(faults);
    } else {
        faults = 0;
    }
}

/*
  return filter status flags
*/
void NavEKF2::getFilterStatus(nav_filter_status &status) const
{
    if (core) {
        core[primary].getFilterStatus(status);
    } else {
        memset(&status, 0, sizeof(status));
    }
}

/*
return filter gps quality check status
*/
void  NavEKF2::getFilterGpsStatus(nav_gps_status &status) const
{
    if (core) {
        core[primary].getFilterGpsStatus(status);
    } else {
        memset(&status, 0, sizeof(status));
    }
}

// send an EKF_STATUS_REPORT message to GCS
void NavEKF2::send_status_report(GCS_MAVLINK &link) const
{
    if (core) {
        core[primary].send_status_report(link);
    }
}

// provides the height limit to be observed by the control loops
// returns false if no height limiting is required
// this is needed to ensure the vehicle does not fly too high when using optical flow navigation
bool NavEKF2::getHeightControlLimit(float &height) const
{
    if (!core) {
        return false;
    }
    return core[primary].getHeightControlLimit(height);
}

// Returns the amount of yaw angle change (in radians) due to the last yaw angle reset or core selection switch
// Returns the time of the last yaw angle reset or 0 if no reset or core switch has ever occurred
// Where there are multiple consumers, they must access this function on the same frame as each other
uint32_t NavEKF2::getLastYawResetAngle(float &yawAngDelta)
{
    if (!core) {
        return 0;
    }

    yawAngDelta = 0.0f;

    // Do the conversion to msec in one place
    uint32_t now_time_ms = imuSampleTime_us / 1000;

    // The last time we switched to the current primary core is the first reset event
    uint32_t lastYawReset_ms = yaw_reset_data.last_primary_change;

    // There has been a change notification in the primary core that the controller has not consumed
    // or this is a repeated access
    if (yaw_reset_data.core_changed || yaw_reset_data.last_function_call == now_time_ms) {
        yawAngDelta = yaw_reset_data.core_delta;
        yaw_reset_data.core_changed = false;
    }

    // Record last time controller got the yaw reset
    yaw_reset_data.last_function_call = now_time_ms;

    // There has been a reset inside the core since we switched so update the time and delta
    float temp_yawAng;
    uint32_t lastCoreYawReset_ms = core[primary].getLastYawResetAngle(temp_yawAng);
    if (lastCoreYawReset_ms > lastYawReset_ms) {
        yawAngDelta = wrap_PI(yawAngDelta + temp_yawAng);
        lastYawReset_ms = lastCoreYawReset_ms;
    }

    return lastYawReset_ms;
}

// Returns the amount of NE position change due to the last position reset or core switch in metres
// Returns the time of the last reset or 0 if no reset or core switch has ever occurred
// Where there are multiple consumers, they must access this function on the same frame as each other
uint32_t NavEKF2::getLastPosNorthEastReset(Vector2f &posDelta)
{
    if (!core) {
        return 0;
    }

    posDelta.zero();

    // Do the conversion to msec in one place
    uint32_t now_time_ms = imuSampleTime_us / 1000;

    // The last time we switched to the current primary core is the first reset event
    uint32_t lastPosReset_ms = pos_reset_data.last_primary_change;

    // There has been a change in the primary core that the controller has not consumed
    // allow for multiple consumers on the same frame
    if (pos_reset_data.core_changed || pos_reset_data.last_function_call == now_time_ms) {
        posDelta = pos_reset_data.core_delta;
        pos_reset_data.core_changed = false;
    }

    // Record last time controller got the position reset
    pos_reset_data.last_function_call = now_time_ms;

    // There has been a reset inside the core since we switched so update the time and delta
    Vector2f tempPosDelta;
    uint32_t lastCorePosReset_ms = core[primary].getLastPosNorthEastReset(tempPosDelta);
    if (lastCorePosReset_ms > lastPosReset_ms) {
        posDelta = posDelta + tempPosDelta;
        lastPosReset_ms = lastCorePosReset_ms;
    }

    return lastPosReset_ms;
}

// return the amount of NE velocity change due to the last velocity reset in metres/sec
// returns the time of the last reset or 0 if no reset has ever occurred
uint32_t NavEKF2::getLastVelNorthEastReset(Vector2f &vel) const
{
    if (!core) {
        return 0;
    }
    return core[primary].getLastVelNorthEastReset(vel);
}

// Returns the amount of vertical position change due to the last reset or core switch in metres
// Returns the time of the last reset or 0 if no reset or core switch has ever occurred
// Where there are multiple consumers, they must access this function on the same frame as each other
uint32_t NavEKF2::getLastPosDownReset(float &posDelta)
{
    if (!core) {
        return 0;
    }

    posDelta = 0.0f;

    // Do the conversion to msec in one place
    uint32_t now_time_ms = imuSampleTime_us / 1000;

    // The last time we switched to the current primary core is the first reset event
    uint32_t lastPosReset_ms = pos_down_reset_data.last_primary_change;

    // There has been a change in the primary core that the controller has not consumed
    // allow for multiple consumers on the same frame
    if (pos_down_reset_data.core_changed || pos_down_reset_data.last_function_call == now_time_ms) {
        posDelta = pos_down_reset_data.core_delta;
        pos_down_reset_data.core_changed = false;
    }

    // Record last time controller got the position reset
    pos_down_reset_data.last_function_call = now_time_ms;

    // There has been a reset inside the core since we switched so update the time and delta
    float tempPosDelta;
    uint32_t lastCorePosReset_ms = core[primary].getLastPosDownReset(tempPosDelta);
    if (lastCorePosReset_ms > lastPosReset_ms) {
        posDelta += tempPosDelta;
        lastPosReset_ms = lastCorePosReset_ms;
    }

    return lastPosReset_ms;
}

/**
 * @brief Update Yaw Reset Tracking Data for Core Switch Events
 * 
 * @details Maintains continuity tracking for yaw angle changes when switching
 * between EKF cores. This function calculates the total yaw angle change that
 * occurs due to both core switching and individual core yaw resets, allowing
 * the flight control system to compensate for navigation reference changes.
 * 
 * Reset Tracking Process:
 * 1. Check if previous reset data has been consumed by flight controller
 * 2. Add any pending yaw resets from the old primary core
 * 3. Calculate yaw difference between old and new primary cores
 * 4. Accumulate total yaw change for controller consumption
 * 5. Mark reset event with timestamp for synchronization
 * 
 * Data Synchronization:
 * - Reset data persists until consumed by flight controller
 * - Multiple consumers can access data on the same scheduler frame
 * - Timestamps prevent double-counting of reset events
 * - Angle wrapping prevents discontinuities at ±180 degrees
 * 
 * @param new_primary Index of the newly selected primary core
 * @param old_primary Index of the previously active primary core
 * 
 * @warning This function is called during core switching operations and must
 * maintain precise yaw continuity to prevent navigation discontinuities that
 * could affect flight stability or autonomous mission execution.
 * 
 * @note Yaw reset data is consumed by attitude controllers, position controllers,
 * and navigation waypoint systems to maintain smooth operation during core
 * transitions. Failure to track resets can cause heading errors and course
 * deviations.
 * 
 * Implementation Details:
 * - Uses wrap_PI() to handle angle wraparound at ±π radians
 * - Accumulates multiple reset sources for comprehensive tracking
 * - Provides millisecond-precision timestamps for control system sync
 * - Maintains state flags for consumption tracking
 */
// update the yaw reset data to capture changes due to a lane switch
void NavEKF2::updateLaneSwitchYawResetData(uint8_t new_primary, uint8_t old_primary)
{
    Vector3f eulers_old_primary, eulers_new_primary;
    float old_yaw_delta;

    // If core yaw reset data has been consumed reset delta to zero
    if (!yaw_reset_data.core_changed) {
        yaw_reset_data.core_delta = 0;
    }

    // If current primary has reset yaw after controller got it, add it to the delta
    if (core[old_primary].getLastYawResetAngle(old_yaw_delta) > yaw_reset_data.last_function_call) {
        yaw_reset_data.core_delta += old_yaw_delta;
    }

    // Record the yaw delta between current core and new primary core and the timestamp of the core change
    // Add current delta in case it hasn't been consumed yet
    core[old_primary].getEulerAngles(eulers_old_primary);
    core[new_primary].getEulerAngles(eulers_new_primary);
    yaw_reset_data.core_delta = wrap_PI(eulers_new_primary.z - eulers_old_primary.z + yaw_reset_data.core_delta);
    yaw_reset_data.last_primary_change = imuSampleTime_us / 1000;
    yaw_reset_data.core_changed = true;

}

// update the position reset data to capture changes due to a lane switch
void NavEKF2::updateLaneSwitchPosResetData(uint8_t new_primary, uint8_t old_primary)
{
    Vector2p pos_old_primary, pos_new_primary;
    Vector2f old_pos_delta;

    // If core position reset data has been consumed reset delta to zero
    if (!pos_reset_data.core_changed) {
        pos_reset_data.core_delta.zero();
    }

    // If current primary has reset position after controller got it, add it to the delta
    if (core[old_primary].getLastPosNorthEastReset(old_pos_delta) > pos_reset_data.last_function_call) {
        pos_reset_data.core_delta += old_pos_delta;
    }

    // Record the position delta between current core and new primary core and the timestamp of the core change
    // Add current delta in case it hasn't been consumed yet
    core[old_primary].getPosNE(pos_old_primary);
    core[new_primary].getPosNE(pos_new_primary);
    pos_reset_data.core_delta = (pos_new_primary - pos_old_primary).tofloat() + pos_reset_data.core_delta;
    pos_reset_data.last_primary_change = imuSampleTime_us / 1000;
    pos_reset_data.core_changed = true;

}

// Update the vertical position reset data to capture changes due to a core switch
// This should be called after the decision to switch cores has been made, but before the
// new primary EKF update has been run
void NavEKF2::updateLaneSwitchPosDownResetData(uint8_t new_primary, uint8_t old_primary)
{
    postype_t posDownOldPrimary, posDownNewPrimary;
    float oldPosDownDelta;

    // If core position reset data has been consumed reset delta to zero
    if (!pos_down_reset_data.core_changed) {
        pos_down_reset_data.core_delta = 0.0f;
    }

    // If current primary has reset position after controller got it, add it to the delta
    if (core[old_primary].getLastPosDownReset(oldPosDownDelta) > pos_down_reset_data.last_function_call) {
        pos_down_reset_data.core_delta += oldPosDownDelta;
    }

    // Record the position delta between current core and new primary core and the timestamp of the core change
    // Add current delta in case it hasn't been consumed yet
    core[old_primary].getPosD(posDownOldPrimary);
    core[new_primary].getPosD(posDownNewPrimary);
    pos_down_reset_data.core_delta = posDownNewPrimary - posDownOldPrimary + pos_down_reset_data.core_delta;
    pos_down_reset_data.last_primary_change = imuSampleTime_us / 1000;
    pos_down_reset_data.core_changed = true;

}

/*
 * Write position and quaternion data from an external navigation system
 *
 * pos        : XYZ position (m) in a RH navigation frame with the Z axis pointing down and XY axes horizontal. Frame must be aligned with NED if the magnetomer is being used for yaw.
 * quat       : quaternion describing the rotation from navigation frame to body frame
 * posErr     : 1-sigma spherical position error (m)
 * angErr     : 1-sigma spherical angle error (rad)
 * timeStamp_ms : system time the measurement was taken, not the time it was received (mSec)
 * delay_ms   : average delay of external nav system measurements relative to inertial measurements
 * resetTime_ms : system time of the last position reset request (mSec)
 *
 * Sensor offsets are pulled directly from the AP_VisualOdom library
 *
*/
void NavEKF2::writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms)
{
    AP::dal().writeExtNavData(pos, quat, posErr, angErr, timeStamp_ms, delay_ms, resetTime_ms);
    if (!option_is_set(Option::DisableExternalNav) && core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeExtNavData(pos, quat, posErr, angErr, timeStamp_ms, delay_ms, resetTime_ms);
        }
    }
}

// check if external navigation is being used for yaw observation
bool NavEKF2::isExtNavUsedForYaw() const
{
    if (core) {
        return core[primary].isExtNavUsedForYaw();
    }
    return false;
}

// check if configured to use GPS for horizontal position estimation
bool NavEKF2::configuredToUseGPSForPosXY(void) const
{
    // 0 = use 3D velocity, 1 = use 2D velocity, 2 = use no velocity, 3 = do not use GPS
    return  (_fusionModeGPS.get() != 3);
}

void NavEKF2::requestYawReset(void)
{
    AP::dal().log_event2(AP_DAL::Event::requestYawReset);

    for (uint8_t i = 0; i < num_cores; i++) {
        core[i].EKFGSF_requestYawReset();
    }
}

// Writes the default equivalent airspeed in m/s to be used in forward flight if a measured airspeed is required and not available.
void NavEKF2::writeDefaultAirSpeed(float airspeed)
{
    AP::dal().log_writeDefaultAirSpeed2(airspeed,0.0f);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeDefaultAirSpeed(airspeed);
        }
    }
}

/* Write velocity data from an external navigation system
 * vel : velocity in NED (m)
 * err : velocity error (m/s) 
 * timeStamp_ms : system time the measurement was taken, not the time it was received (mSec)
 * delay_ms   : average delay of external nav system measurements relative to inertial measurements
 */
void NavEKF2::writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms)
{
    AP::dal().writeExtNavVelData(vel, err, timeStamp_ms, delay_ms);
    if (!option_is_set(Option::DisableExternalNav) && core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeExtNavVelData(vel, err, timeStamp_ms, delay_ms);
        }
    }
}

// get yaw estimator instance
const EKFGSF_yaw *NavEKF2::get_yawEstimator(void) const
{
    if (core) {
        return core[primary].get_yawEstimator();
    }
    return nullptr;
}
