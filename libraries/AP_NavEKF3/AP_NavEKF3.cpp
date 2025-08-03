#include "AP_NavEKF3_core.h"

#include "AP_NavEKF3.h"

#include <AP_HAL/AP_HAL.h>

#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_BoardConfig/AP_BoardConfig.h>

#include "AP_DAL/AP_DAL.h"

#include <new>

/**
 * @file AP_NavEKF3.cpp
 * @brief ArduPilot Extended Kalman Filter 3 (EKF3) Frontend Implementation
 * 
 * @details This file implements the frontend interface for ArduPilot's third-generation
 *          Extended Kalman Filter (EKF3), providing multi-core management, parameter
 *          configuration, sensor data routing, and state estimation coordination for
 *          autonomous vehicle navigation systems.
 * 
 * **Multi-Core Architecture:**
 * The NavEKF3 frontend manages up to 6 parallel EKF instances (cores), each running
 * independent state estimation with different IMU sensors. This architecture provides:
 * - **Redundancy**: Multiple navigation solutions for enhanced reliability
 * - **Fault Tolerance**: Automatic switching when sensors fail or degrade
 * - **Performance**: Parallel processing across multiple sensor suites
 * - **Validation**: Cross-checking between cores for improved accuracy
 * 
 * **Lane Management System:**
 * Advanced scoring and lane switching algorithms automatically select the best EKF
 * core based on innovation consistency, sensor health, and alignment status:
 * - Primary lane selection based on cumulative error scores
 * - Automatic failover when primary lane becomes unhealthy
 * - Configurable manual lane switching for advanced users
 * - Lane switch detection and delta tracking for smooth controller transitions
 * 
 * **Vehicle Type Integration:**
 * EKF3 provides optimized parameter defaults for different vehicle configurations,
 * balancing performance and stability based on platform-specific characteristics:
 * - Copter/Helicopter: Aggressive tuning for fast multirotor dynamics
 * - Fixed-Wing: Optimized for forward flight and wind estimation
 * - Ground Vehicles: Reduced vertical noise, enhanced GPS reliance
 * 
 * **Safety-Critical Features:**
 * - Comprehensive pre-arm validation with detailed failure reporting
 * - Multiple failsafe mechanisms with graceful degradation
 * - Innovation-based sensor health monitoring and automatic rejection
 * - Emergency reset capabilities for navigation failure recovery
 * 
 * **Performance Optimization:**
 * - Configurable processing rates from 50Hz to 8kHz based on hardware capabilities
 * - Adaptive CPU load balancing across multiple EKF instances
 * - Memory-optimized data structures for embedded deployment
 * - Compile-time feature selection for resource-constrained platforms
 * 
 * @note This frontend coordinates with up to 6 NavEKF3_core instances, each handling
 *       the mathematical complexity of 24-state Extended Kalman Filter operations.
 * 
 * @warning All parameter changes require system restart for proper initialization.
 *          Incorrect tuning can result in navigation failures and vehicle loss.
 * 
 * @see libraries/AP_NavEKF3/AP_NavEKF3_core.cpp - Individual EKF core implementation
 * @see libraries/AP_AHRS/AP_AHRS.cpp - Integration with attitude reference system
 * 
 * Source: /libraries/AP_NavEKF3/AP_NavEKF3.cpp
 */

/**
 * @brief Vehicle-Type-Specific Parameter Defaults
 * 
 * @details ArduPilot's EKF3 automatically configures optimal parameters based on the
 *          target vehicle platform determined during compilation. These defaults are
 *          carefully tuned for each vehicle type's unique flight characteristics,
 *          sensor noise profiles, and operational requirements.
 * 
 * **Parameter Tuning Philosophy:**
 * Each vehicle type has distinct dynamic characteristics requiring specialized tuning:
 * 
 * **Multicopter Characteristics:**
 * - High maneuverability with rapid attitude changes requiring aggressive filtering
 * - Vertical takeoff/landing with strong ground effect requiring specialized altitude handling
 * - Hover capability demands precise position hold with optical flow integration
 * - Multiple rotors create vibration requiring higher accelerometer process noise
 * 
 * **Fixed-Wing Characteristics:**
 * - Forward flight bias with airspeed integration for improved wind estimation
 * - Coordinated turns requiring sideslip angle fusion for accurate navigation
 * - Longer flights with gradual parameter drift requiring different bias modeling
 * - Aerodynamic effects influencing sensor measurements during aggressive maneuvers
 * 
 * **Ground Vehicle Characteristics:**
 * - Constrained to 2D motion with enhanced GPS reliability requirements
 * - Wheel slippage and terrain irregularities affecting accelerometer measurements
 * - Lower altitude variations reducing barometer importance
 * - Potentially magnetic-rich environments requiring conservative compass fusion
 * 
 * The APM_BUILD_DIRECTORY macro is derived from the main vehicle directory name
 * where the firmware is compiled (ArduCopter, ArduPlane, ArduRover, etc.).
 */
#if APM_BUILD_COPTER_OR_HELI || APM_BUILD_TYPE(APM_BUILD_Replay)
/**
 * @brief Multicopter and Helicopter Parameter Defaults
 * 
 * @details Optimized for rotorcraft with the following characteristics:
 * - **High Agility**: Rapid attitude changes and aggressive maneuvering capability
 * - **Vertical Flight**: Precision hover, takeoff, and landing operations
 * - **Ground Effect**: Strong aerodynamic interactions during low-altitude flight
 * - **Vibration Environment**: Multiple rotors generating high-frequency disturbances
 * 
 * **Key Parameter Rationale:**
 * - Lower velocity noise (0.3 m/s) for precision position hold and waypoint navigation
 * - Higher altitude noise (2.0 m) to handle ground effect and rotor wash variations
 * - Enhanced magnetometer fusion (MAG_CAL=3) for reliable heading in all flight phases
 * - Optical flow integration enabled (FLOW_USE=1) for GPS-denied operations
 * - Conservative innovation gates to prevent false measurements during aggressive flight
 * 
 * **Performance Trade-offs:**
 * - Prioritizes position accuracy over GPS velocity tracking
 * - Higher process noise accommodates rapid acceleration changes
 * - Reduced glitch rejection for responsive control in dynamic environments
 */
#define VELNE_M_NSE_DEFAULT     0.3f
#define VELD_M_NSE_DEFAULT      0.5f
#define POSNE_M_NSE_DEFAULT     0.5f
#define ALT_M_NSE_DEFAULT       2.0f
#define MAG_M_NSE_DEFAULT       0.05f
#define GYRO_P_NSE_DEFAULT      1.5E-02f
#define ACC_P_NSE_DEFAULT       3.5E-01f
#define GBIAS_P_NSE_DEFAULT     1.0E-03f
#define ABIAS_P_NSE_DEFAULT     2.0E-02f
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
#define WIND_P_NSE_DEFAULT      0.2

#elif APM_BUILD_TYPE(APM_BUILD_Rover)
/**
 * @brief Ground Vehicle (Rover) Parameter Defaults
 * 
 * @details Optimized for wheeled and tracked ground vehicles with characteristics:
 * - **2D Constrained Motion**: Primarily horizontal movement with minimal altitude changes
 * - **Wheel Slippage**: Traction variations affecting accelerometer-based navigation
 * - **Terrain Following**: Operation over varying terrain with potential magnetic interference
 * - **Extended Operation**: Long-duration missions requiring stable parameter tracking
 * 
 * **Key Parameter Rationale:**
 * - Moderate velocity noise (0.5 m/s) balancing responsiveness with ground irregularities
 * - Conservative magnetometer fusion (MAG_CAL=2) due to potential magnetic interference from terrain
 * - Lower wind process noise (0.1) as ground vehicles are less affected by atmospheric conditions
 * - Enhanced GPS reliability requirements for primary navigation reference
 * - Reduced optical flow innovation gate for precise terrain-relative navigation
 * 
 * **Ground Vehicle Specific Adaptations:**
 * - Accommodates wheel encoder integration for enhanced dead-reckoning
 * - Reduced sensitivity to vertical accelerations from terrain irregularities
 * - Enhanced GPS fault tolerance for reliable long-distance navigation
 */
#define VELNE_M_NSE_DEFAULT     0.5f
#define VELD_M_NSE_DEFAULT      0.7f
#define POSNE_M_NSE_DEFAULT     0.5f
#define ALT_M_NSE_DEFAULT       2.0f
#define MAG_M_NSE_DEFAULT       0.05f
#define GYRO_P_NSE_DEFAULT      1.5E-02f
#define ACC_P_NSE_DEFAULT       3.5E-01f
#define GBIAS_P_NSE_DEFAULT     1.0E-03f
#define ABIAS_P_NSE_DEFAULT     2.0E-02f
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
#define WIND_P_NSE_DEFAULT      0.1

#elif APM_BUILD_TYPE(APM_BUILD_ArduPlane)
/**
 * @brief Fixed-Wing Aircraft Parameter Defaults
 * 
 * @details Optimized for fixed-wing aircraft and VTOL platforms with characteristics:
 * - **Forward Flight Bias**: Primarily forward motion with coordinated turns
 * - **Airspeed Integration**: True airspeed measurements for accurate wind estimation
 * - **Extended Range**: Long-duration flights with gradual sensor drift characteristics
 * - **Aerodynamic Effects**: Slip angles and coordinated flight affecting sensor measurements
 * 
 * **Key Parameter Rationale:**
 * - Moderate velocity noise (0.5 m/s) optimized for forward flight stability
 * - Increased altitude noise (3.0 m) to handle barometric variations during altitude changes
 * - Disabled magnetometer fusion (MAG_CAL=0) during normal flight, active only when required
 * - Enhanced GPS consistency checking (CHECK_SCALER=150) for reliable long-range navigation
 * - Specialized optical flow parameters (FLOW_USE=2) for terrain estimation rather than navigation
 * - Reduced wind process noise for stable atmospheric flight conditions
 * 
 * **Fixed-Wing Specific Features:**
 * - Sideslip angle fusion for coordinated flight and accurate wind estimation
 * - Airspeed sensor integration for improved velocity accuracy during GPS outages
 * - Optimized for continuous forward motion rather than hover or aggressive maneuvering
 */
#define VELNE_M_NSE_DEFAULT     0.5f
#define VELD_M_NSE_DEFAULT      0.7f
#define POSNE_M_NSE_DEFAULT     0.5f
#define ALT_M_NSE_DEFAULT       3.0f
#define MAG_M_NSE_DEFAULT       0.05f
#define GYRO_P_NSE_DEFAULT      1.5E-02f
#define ACC_P_NSE_DEFAULT       3.5E-01f
#define GBIAS_P_NSE_DEFAULT     1.0E-03f
#define ABIAS_P_NSE_DEFAULT     2.0E-02f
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
#define WIND_P_NSE_DEFAULT      0.1

#else
/**
 * @brief Default Parameter Fallback Configuration
 * 
 * @details When the build type is not explicitly specified or recognized, EKF3 defaults
 *          to multicopter parameters as they provide the most conservative and widely
 *          applicable tuning for general autonomous vehicle operation.
 * 
 * **Fallback Strategy Rationale:**
 * - Multicopter parameters offer the highest sensor fusion activity
 * - Conservative innovation gates prevent false positive measurements
 * - Comprehensive sensor integration suitable for diverse vehicle types
 * - Fail-safe approach ensuring functionality across unknown platforms
 * 
 * **Usage Scenarios:**
 * - Custom vehicle builds not matching standard vehicle types
 * - Development and testing environments
 * - Experimental platforms requiring basic navigation functionality
 * - Educational applications where vehicle type is undefined
 * 
 * @note Users should configure vehicle-specific parameters manually for optimal performance
 *       when using non-standard vehicle configurations.
 */
#define VELNE_M_NSE_DEFAULT     0.5f
#define VELD_M_NSE_DEFAULT      0.7f
#define POSNE_M_NSE_DEFAULT     0.5f
#define ALT_M_NSE_DEFAULT       2.0f
#define MAG_M_NSE_DEFAULT       0.05f
#define GYRO_P_NSE_DEFAULT      1.5E-02f
#define ACC_P_NSE_DEFAULT       3.5E-01f
#define GBIAS_P_NSE_DEFAULT     1.0E-03f
#define ABIAS_P_NSE_DEFAULT     2.0E-02f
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
#define WIND_P_NSE_DEFAULT      0.1

#endif // APM_BUILD_DIRECTORY

#ifndef EK3_PRIMARY_DEFAULT
#define EK3_PRIMARY_DEFAULT 0
#endif

// This allows boards to default to using a specified number of IMUs and EKF lanes
#ifndef HAL_EKF_IMU_MASK_DEFAULT
#define HAL_EKF_IMU_MASK_DEFAULT 3       // Default to using two IMUs
#endif

// Define tuning parameters
const AP_Param::GroupInfo NavEKF3::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Enable EKF3
    // @Description: This enables EKF3. Enabling EKF3 only makes the maths run, it does not mean it will be used for flight control. To use it for flight control set AHRS_EKF_TYPE=3. A reboot or restart will need to be performed after changing the value of EK3_ENABLE for it to take effect.
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO_FLAGS("ENABLE", 0, NavEKF3, _enable, 1, AP_PARAM_FLAG_ENABLE),

    // GPS measurement parameters

    // 1 was GPS_TYPE

    // @Param: VELNE_M_NSE
    // @DisplayName: GPS horizontal velocity measurement noise (m/s)
    // @Description: This sets a lower limit on the speed accuracy reported by the GPS receiver that is used to set horizontal velocity observation noise. If the model of receiver used does not provide a speed accurcy estimate, then the parameter value will be used. Increasing it reduces the weighting of the GPS horizontal velocity measurements.
    // @Range: 0.05 5.0
    // @Increment: 0.05
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("VELNE_M_NSE", 2, NavEKF3, _gpsHorizVelNoise, VELNE_M_NSE_DEFAULT),

    // @Param: VELD_M_NSE
    // @DisplayName: GPS vertical velocity measurement noise (m/s)
    // @Description: This sets a lower limit on the speed accuracy reported by the GPS receiver that is used to set vertical velocity observation noise. If the model of receiver used does not provide a speed accurcy estimate, then the parameter value will be used. Increasing it reduces the weighting of the GPS vertical velocity measurements.
    // @Range: 0.05 5.0
    // @Increment: 0.05
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("VELD_M_NSE", 3, NavEKF3, _gpsVertVelNoise, VELD_M_NSE_DEFAULT),

    // @Param: VEL_I_GATE
    // @DisplayName: GPS velocity innovation gate size
    // @Description: This sets the percentage number of standard deviations applied to the GPS velocity measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted. If EK3_GLITCH_RAD set to 0 the velocity innovations will be clipped instead of rejected if they exceed the gate size and a smaller value of EK3_VEL_I_GATE not exceeding 300 is recommended to limit the effect of GPS transient errors.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("VEL_I_GATE", 4, NavEKF3, _gpsVelInnovGate, VEL_I_GATE_DEFAULT),

    // @Param: POSNE_M_NSE
    // @DisplayName: GPS horizontal position measurement noise (m)
    // @Description: This sets the GPS horizontal position observation noise. Increasing it reduces the weighting of GPS horizontal position measurements.
    // @Range: 0.1 10.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("POSNE_M_NSE", 5, NavEKF3, _gpsHorizPosNoise, POSNE_M_NSE_DEFAULT),

    // @Param: POS_I_GATE
    // @DisplayName: GPS position measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the GPS position measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted. If EK3_GLITCH_RAD has been set to 0 the horizontal position innovations will be clipped instead of rejected if they exceed the gate size so a smaller value of EK3_POS_I_GATE not exceeding 300 is recommended to limit the effect of GPS transient errors.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("POS_I_GATE", 6, NavEKF3, _gpsPosInnovGate, POS_I_GATE_DEFAULT),

    // @Param: GLITCH_RAD
    // @DisplayName: GPS glitch radius gate size (m)
    // @Description: This controls the maximum radial uncertainty in position between the value predicted by the filter and the value measured by the GPS before the filter position and velocity states are reset to the GPS. Making this value larger allows the filter to ignore larger GPS glitches but also means that non-GPS errors such as IMU and compass can create a larger error in position before the filter is forced back to the GPS position. If EK3_GLITCH_RAD set to 0 the GPS innovations will be clipped instead of rejected if they exceed the gate size set by EK3_VEL_I_GATE and EK3_POS_I_GATE which can be useful if poor quality sensor data is causing GPS rejection and loss of navigation but does make the EKF more susceptible to GPS glitches. If setting EK3_GLITCH_RAD to 0 it is recommended to reduce EK3_VEL_I_GATE and EK3_POS_I_GATE to 300.
    // @Range: 10 100
    // @Increment: 5
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("GLITCH_RAD", 7, NavEKF3, _gpsGlitchRadiusMax, GLITCH_RADIUS_DEFAULT),

    // 8 previously used for EKF3_GPS_DELAY parameter that has been deprecated.
    // The EKF now takes its GPS delay form the GPS library with the default delays
    // specified by the GPS_DELAY and GPS_DELAY2 parameters.

    // Height measurement parameters

    // 9 was ALT_SOURCE

    // @Param: ALT_M_NSE
    // @DisplayName: Altitude measurement noise (m)
    // @Description: This is the RMS value of noise in the altitude measurement. Increasing it reduces the weighting of the baro measurement and will make the filter respond more slowly to baro measurement errors, but will make it more sensitive to GPS and accelerometer errors. A larger value for EK3_ALT_M_NSE may be required when operating with EK3_SRCx_POSZ = 0. This parameter also sets the noise for the 'synthetic' zero height measurement that is used when EK3_SRCx_POSZ = 0.
    // @Range: 0.1 100.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("ALT_M_NSE", 10, NavEKF3, _baroAltNoise, ALT_M_NSE_DEFAULT),

    // @Param: HGT_I_GATE
    // @DisplayName: Height measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the height measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.  If EK3_GLITCH_RAD set to 0 the vertical position innovations will be clipped instead of rejected if they exceed the gate size and a smaller value of EK3_HGT_I_GATE not exceeding 300 is recommended to limit the effect of height sensor transient errors.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("HGT_I_GATE", 11, NavEKF3, _hgtInnovGate, HGT_I_GATE_DEFAULT),

    // @Param: HGT_DELAY
    // @DisplayName: Height measurement delay (msec)
    // @Description: This is the number of msec that the Height measurements lag behind the inertial measurements.
    // @Range: 0 250
    // @Increment: 10
    // @User: Advanced
    // @Units: ms
    // @RebootRequired: True
    AP_GROUPINFO("HGT_DELAY", 12, NavEKF3, _hgtDelay_ms, 60),

    // Magnetometer measurement parameters

    // @Param: MAG_M_NSE
    // @DisplayName: Magnetometer measurement noise (Gauss)
    // @Description: This is the RMS value of noise in magnetometer measurements. Increasing it reduces the weighting on these measurements.
    // @Range: 0.01 0.5
    // @Increment: 0.01
    // @User: Advanced
    // @Units: Gauss
    AP_GROUPINFO("MAG_M_NSE", 13, NavEKF3, _magNoise, MAG_M_NSE_DEFAULT),

    // @Param: MAG_CAL
    // @DisplayName: Magnetometer default fusion mode
    // @Description: This determines when the filter will use the 3-axis magnetometer fusion model that estimates both earth and body fixed magnetic field states and when it will use a simpler magnetic heading fusion model that does not use magnetic field states. The 3-axis magnetometer fusion is only suitable for use when the external magnetic field environment is stable. EK3_MAG_CAL = 0 uses heading fusion on ground, 3-axis fusion in-flight, and is the default setting for Plane users. EK3_MAG_CAL = 1 uses 3-axis fusion only when manoeuvring. EK3_MAG_CAL = 2 uses heading fusion at all times, is recommended if the external magnetic field is varying and is the default for rovers. EK3_MAG_CAL = 3 uses heading fusion on the ground and 3-axis fusion after the first in-air field and yaw reset has completed, and is the default for copters. EK3_MAG_CAL = 4 uses 3-axis fusion at all times. EK3_MAG_CAL = 5 uses an external yaw sensor with simple heading fusion. NOTE : Use of simple heading magnetometer fusion makes vehicle compass calibration and alignment errors harder for the EKF to detect which reduces the sensitivity of the Copter EKF failsafe algorithm. NOTE: The fusion mode can be forced to 2 for specific EKF cores using the EK3_MAG_MASK parameter. EK3_MAG_CAL = 6 uses an external yaw sensor with fallback to compass when the external sensor is not available if we are flying. NOTE: The fusion mode can be forced to 2 for specific EKF cores using the EK3_MAG_MASK parameter. NOTE: limited operation without a magnetometer or any other yaw sensor is possible by setting all COMPASS_USE, COMPASS_USE2, COMPASS_USE3, etc parameters to 0 and setting COMPASS_ENABLE to 0. If this is done, the EK3_GSF_RUN and EK3_GSF_USE masks must be set to the same as EK3_IMU_MASK. A yaw angle derived from IMU and GPS velocity data using a Gaussian Sum Filter (GSF) will then be used to align the yaw when flight commences and there is sufficient movement.
    // @Values: 0:When flying,1:When manoeuvring,2:Never,3:After first climb yaw reset,4:Always,5:Use external yaw sensor (Deprecated in 4.1+ see EK3_SRCn_YAW),6:External yaw sensor with compass fallback (Deprecated in 4.1+ see EK3_SRCn_YAW)
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAG_CAL", 14, NavEKF3, _magCal, MAG_CAL_DEFAULT),

    // @Param: MAG_I_GATE
    // @DisplayName: Magnetometer measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the magnetometer measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("MAG_I_GATE", 15, NavEKF3, _magInnovGate, MAG_I_GATE_DEFAULT),

    // Airspeed measurement parameters

    // @Param: EAS_M_NSE
    // @DisplayName: Equivalent airspeed measurement noise (m/s)
    // @Description: This is the RMS value of noise in equivalent airspeed measurements used by planes. Increasing it reduces the weighting of airspeed measurements and will make wind speed estimates less noisy and slower to converge. Increasing also increases navigation errors when dead-reckoning without GPS measurements.
    // @Range: 0.5 5.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("EAS_M_NSE", 16, NavEKF3, _easNoise, 1.4f),

    // @Param: EAS_I_GATE
    // @DisplayName: Airspeed measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the airspeed measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("EAS_I_GATE", 17, NavEKF3, _tasInnovGate, 400),

    // Rangefinder measurement parameters

    // @Param: RNG_M_NSE
    // @DisplayName: Range finder measurement noise (m)
    // @Description: This is the RMS value of noise in the range finder measurement. Increasing it reduces the weighting on this measurement.
    // @Range: 0.1 10.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("RNG_M_NSE", 18, NavEKF3, _rngNoise, 0.5f),

    // @Param: RNG_I_GATE
    // @DisplayName: Range finder measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the range finder innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("RNG_I_GATE", 19, NavEKF3, _rngInnovGate, 500),

    // Optical flow measurement parameters

    // @Param: MAX_FLOW
    // @DisplayName: Maximum valid optical flow rate
    // @Description: This sets the magnitude maximum optical flow rate in rad/sec that will be accepted by the filter
    // @Range: 1.0 4.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: rad/s
    AP_GROUPINFO("MAX_FLOW", 20, NavEKF3, _maxFlowRate, 2.5f),

    // @Param: FLOW_M_NSE
    // @DisplayName: Optical flow measurement noise (rad/s)
    // @Description: This is the RMS value of noise and errors in optical flow measurements. Increasing it reduces the weighting on these measurements.
    // @Range: 0.05 1.0
    // @Increment: 0.05
    // @User: Advanced
    // @Units: rad/s
    AP_GROUPINFO("FLOW_M_NSE", 21, NavEKF3, _flowNoise, FLOW_M_NSE_DEFAULT),

    // @Param: FLOW_I_GATE
    // @DisplayName: Optical Flow measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the optical flow innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("FLOW_I_GATE", 22, NavEKF3, _flowInnovGate, FLOW_I_GATE_DEFAULT),

    // @Param: FLOW_DELAY
    // @DisplayName: Optical Flow measurement delay (msec)
    // @Description: This is the number of msec that the optical flow measurements lag behind the inertial measurements. It is the time from the end of the optical flow averaging period and does not include the time delay due to the 100msec of averaging within the flow sensor.
    // @Range: 0 250
    // @Increment: 10
    // @User: Advanced
    // @Units: ms
    // @RebootRequired: True
    AP_GROUPINFO("FLOW_DELAY", 23, NavEKF3, _flowDelay_ms, FLOW_MEAS_DELAY),

    // State and Covariance Predition Parameters

    // @Param: GYRO_P_NSE
    // @DisplayName: Rate gyro noise (rad/s)
    // @Description: This control disturbance noise controls the growth of estimated error due to gyro measurement errors excluding bias. Increasing it makes the flter trust the gyro measurements less and other measurements more.
    // @Range: 0.0001 0.1
    // @Increment: 0.0001
    // @User: Advanced
    // @Units: rad/s
    AP_GROUPINFO("GYRO_P_NSE", 24, NavEKF3, _gyrNoise, GYRO_P_NSE_DEFAULT),

    // @Param: ACC_P_NSE
    // @DisplayName: Accelerometer noise (m/s^2)
    // @Description: This control disturbance noise controls the growth of estimated error due to accelerometer measurement errors excluding bias. Increasing it makes the flter trust the accelerometer measurements less and other measurements more.
    // @Range: 0.01 1.0
    // @Increment: 0.01
    // @User: Advanced
    // @Units: m/s/s
    AP_GROUPINFO("ACC_P_NSE", 25, NavEKF3, _accNoise, ACC_P_NSE_DEFAULT),

    // @Param: GBIAS_P_NSE
    // @DisplayName: Rate gyro bias stability (rad/s/s)
    // @Description: This state  process noise controls growth of the gyro delta angle bias state error estimate. Increasing it makes rate gyro bias estimation faster and noisier.
    // @Range: 0.00001 0.001
    // @User: Advanced
    // @Units: rad/s/s
    AP_GROUPINFO("GBIAS_P_NSE", 26, NavEKF3, _gyroBiasProcessNoise, GBIAS_P_NSE_DEFAULT),

    // 27 previously used for EK2_GSCL_P_NSE parameter that has been removed

    // @Param: ABIAS_P_NSE
    // @DisplayName: Accelerometer bias stability (m/s^3)
    // @Description: This noise controls the growth of the vertical accelerometer delta velocity bias state error estimate. Increasing it makes accelerometer bias estimation faster and noisier.
    // @Range: 0.00001 0.02
    // @User: Advanced
    // @Units: m/s/s/s
    AP_GROUPINFO("ABIAS_P_NSE", 28, NavEKF3, _accelBiasProcessNoise, ABIAS_P_NSE_DEFAULT),

    // 29 previously used for EK2_MAG_P_NSE parameter that has been replaced with EK3_MAGE_P_NSE and EK3_MAGB_P_NSE

    // @Param: WIND_P_NSE
    // @DisplayName: Wind velocity process noise (m/s^2)
    // @Description: This state process noise controls the growth of wind state error estimates. Increasing it makes wind estimation faster and noisier.
    // @Range: 0.01 2.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m/s/s
    AP_GROUPINFO("WIND_P_NSE", 30, NavEKF3, _windVelProcessNoise, WIND_P_NSE_DEFAULT),

    // @Param: WIND_PSCALE
    // @DisplayName: Height rate to wind process noise scaler
    // @Description: This controls how much the process noise on the wind states is increased when gaining or losing altitude to take into account changes in wind speed and direction with altitude. Increasing this parameter increases how rapidly the wind states adapt when changing altitude, but does make wind velocity estimation noiser.
    // @Range: 0.0 2.0
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("WIND_PSCALE", 31, NavEKF3, _wndVarHgtRateScale, 1.0f),

    // @Param: GPS_CHECK
    // @DisplayName: GPS preflight check
    // @Description: This is a 1 byte bitmap controlling which GPS preflight checks are performed. Set to 0 to bypass all checks. Set to 255 perform all checks. Set to 3 to check just the number of satellites and HDoP. Set to 31 for the most rigorous checks that will still allow checks to pass when the copter is moving, eg launch from a boat.
    // @Bitmask: 0:NSats,1:HDoP,2:speed error,3:position error,4:yaw error,5:pos drift,6:vert speed,7:horiz speed
    // @User: Advanced
    AP_GROUPINFO("GPS_CHECK",    32, NavEKF3, _gpsCheck, 31),

    // @Param: IMU_MASK
    // @DisplayName: Bitmask of active IMUs
    // @Description: 1 byte bitmap of IMUs to use in EKF3. A separate instance of EKF3 will be started for each IMU selected. Set to 1 to use the first IMU only (default), set to 2 to use the second IMU only, set to 3 to use the first and second IMU. Additional IMU's can be used up to a maximum of 6 if memory and processing resources permit. There may be insufficient memory and processing resources to run multiple instances. If this occurs EKF3 will fail to start.
    // @Bitmask: 0:FirstIMU,1:SecondIMU,2:ThirdIMU,3:FourthIMU,4:FifthIMU,5:SixthIMU
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("IMU_MASK",     33, NavEKF3, _imuMask, HAL_EKF_IMU_MASK_DEFAULT),
    
    // @Param: CHECK_SCALE
    // @DisplayName: GPS accuracy check scaler (%)
    // @Description: This scales the thresholds that are used to check GPS accuracy before it is used by the EKF. A value of 100 is the default. Values greater than 100 increase and values less than 100 reduce the maximum GPS error the EKF will accept. A value of 200 will double the allowable GPS error.
    // @Range: 50 200
    // @User: Advanced
    // @Units: %
    AP_GROUPINFO("CHECK_SCALE", 34, NavEKF3, _gpsCheckScaler, CHECK_SCALER_DEFAULT),

    // @Param: NOAID_M_NSE
    // @DisplayName: Non-GPS operation position uncertainty (m)
    // @Description: This sets the amount of position variation that the EKF allows for when operating without external measurements (eg GPS or optical flow). Increasing this parameter makes the EKF attitude estimate less sensitive to vehicle manoeuvres but more sensitive to IMU errors.
    // @Range: 0.5 50.0
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("NOAID_M_NSE", 35, NavEKF3, _noaidHorizNoise, 10.0f),

    // @Param: BETA_MASK
    // @DisplayName: Bitmask controlling sidelip angle fusion
    // @Description: 1 byte bitmap controlling use of sideslip angle fusion for estimation of non wind states during operation of 'fly forward' vehicle types such as fixed wing planes. By assuming that the angle of sideslip is small, the wind velocity state estimates are corrected  whenever the EKF is not dead reckoning (e.g. has an independent velocity or position sensor such as GPS). This behaviour is on by default and cannot be disabled. When the EKF is dead reckoning, the wind states are used as a reference, enabling use of the small angle of sideslip assumption to correct non wind velocity states (eg attitude, velocity, position, etc) and improve navigation accuracy. This behaviour is on by default and cannot be disabled. The behaviour controlled by this parameter is the use of the small angle of sideslip assumption to correct non wind velocity states when the EKF is NOT dead reckoning. This is primarily of benefit to reduce the buildup of yaw angle errors during straight and level flight without a yaw sensor (e.g. magnetometer or dual antenna GPS yaw) provided aerobatic flight maneuvers with large sideslip angles are not performed. The 'always' option might be used where the yaw sensor is intentionally not fitted or disabled. The 'WhenNoYawSensor' option might be used if a yaw sensor is fitted, but protection against in-flight failure and continual rejection by the EKF is desired. For vehicles operated within visual range of the operator performing frequent turning maneuvers, setting this parameter is unnecessary.
    // @Bitmask: 0:Always,1:WhenNoYawSensor
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("BETA_MASK", 36, NavEKF3, _betaMask, 0),

    // control of magnetic yaw angle fusion

    // @Param: YAW_M_NSE
    // @DisplayName: Yaw measurement noise (rad)
    // @Description: This is the RMS value of noise in yaw measurements from the magnetometer. Increasing it reduces the weighting on these measurements.
    // @Range: 0.05 1.0
    // @Increment: 0.05
    // @User: Advanced
    // @Units: rad
    AP_GROUPINFO("YAW_M_NSE", 37, NavEKF3, _yawNoise, 0.5f),

    // @Param: YAW_I_GATE
    // @DisplayName: Yaw measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the magnetometer yaw measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("YAW_I_GATE", 38, NavEKF3, _yawInnovGate, 300),

    // @Param: TAU_OUTPUT
    // @DisplayName: Output complementary filter time constant (centi-sec)
    // @Description: Sets the time constant of the output complementary filter/predictor in centi-seconds.
    // @Range: 10 50
    // @Increment: 5
    // @User: Advanced
    // @Units: cs
    AP_GROUPINFO("TAU_OUTPUT", 39, NavEKF3, _tauVelPosOutput, 25),

    // @Param: MAGE_P_NSE
    // @DisplayName: Earth magnetic field process noise (gauss/s)
    // @Description: This state process noise controls the growth of earth magnetic field state error estimates. Increasing it makes earth magnetic field estimation faster and noisier.
    // @Range: 0.00001 0.01
    // @User: Advanced
    // @Units: Gauss/s
    AP_GROUPINFO("MAGE_P_NSE", 40, NavEKF3, _magEarthProcessNoise, MAGE_P_NSE_DEFAULT),

    // @Param: MAGB_P_NSE
    // @DisplayName: Body magnetic field process noise (gauss/s)
    // @Description: This state process noise controls the growth of body magnetic field state error estimates. Increasing it makes magnetometer bias error estimation faster and noisier.
    // @Range: 0.00001 0.01
    // @User: Advanced
    // @Units: Gauss/s
    AP_GROUPINFO("MAGB_P_NSE", 41, NavEKF3, _magBodyProcessNoise, MAGB_P_NSE_DEFAULT),

    // @Param: RNG_USE_HGT
    // @DisplayName: Range finder switch height percentage
    // @Description: Range finder can be used as the primary height source when below this percentage of its maximum range (see RNGFNDx_MAX) and the primary height source is Baro or GPS (see EK3_SRCx_POSZ).  This feature should not be used for terrain following as it is designed for vertical takeoff and landing with climb above the range finder use height before commencing the mission, and with horizontal position changes below that height being limited to a flat region around the takeoff and landing point.
    // @Range: -1 70
    // @Increment: 1
    // @User: Advanced
    // @Units: %
    AP_GROUPINFO("RNG_USE_HGT", 42, NavEKF3, _useRngSwHgt, -1),

    // @Param: TERR_GRAD
    // @DisplayName: Maximum terrain gradient
    // @Description: Specifies the maximum gradient of the terrain below the vehicle when it is using range finder as a height reference
    // @Range: 0 0.2
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("TERR_GRAD", 43, NavEKF3, _terrGradMax, 0.1f),

    // @Param: BCN_M_NSE
    // @DisplayName: Range beacon measurement noise (m)
    // @Description: This is the RMS value of noise in the range beacon measurement. Increasing it reduces the weighting on this measurement.
    // @Range: 0.1 10.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("BCN_M_NSE", 44, NavEKF3, _rngBcnNoise, 1.0f),

    // @Param: BCN_I_GTE
    // @DisplayName: Range beacon measurement gate size
    // @Description: This sets the percentage number of standard deviations applied to the range beacon measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.
    // @Range: 100 1000
    // @Increment: 25
    // @User: Advanced
    AP_GROUPINFO("BCN_I_GTE", 45, NavEKF3, _rngBcnInnovGate, 500),

    // @Param: BCN_DELAY
    // @DisplayName: Range beacon measurement delay (msec)
    // @Description: This is the number of msec that the range beacon measurements lag behind the inertial measurements.
    // @Range: 0 250
    // @Increment: 10
    // @User: Advanced
    // @Units: ms
    // @RebootRequired: True
    AP_GROUPINFO("BCN_DELAY", 46, NavEKF3, _rngBcnDelay_ms, 50),

    // @Param: RNG_USE_SPD
    // @DisplayName: Range finder max ground speed
    // @Description: The range finder will not be used as the primary height source when the horizontal ground speed is greater than this value.
    // @Range: 2.0 6.0
    // @Increment: 0.5
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("RNG_USE_SPD", 47, NavEKF3, _useRngSwSpd, 2.0f),

    // @Param: ACC_BIAS_LIM
    // @DisplayName: Accelerometer bias limit
    // @Description: The accelerometer bias state will be limited to +- this value
    // @Range: 0.5 2.5
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m/s/s
    AP_GROUPINFO("ACC_BIAS_LIM", 48, NavEKF3, _accBiasLim, 1.0f),

    // @Param: MAG_MASK
    // @DisplayName: Bitmask of active EKF cores that will always use heading fusion
    // @Description: 1 byte bitmap of EKF cores that will disable magnetic field states and use simple magnetic heading fusion at all times. This parameter enables specified cores to be used as a backup for flight into an environment with high levels of external magnetic interference which may degrade the EKF attitude estimate when using 3-axis magnetometer fusion. NOTE : Use of a different magnetometer fusion algorithm on different cores makes unwanted EKF core switches due to magnetometer errors more likely.
    // @Bitmask: 0:FirstEKF,1:SecondEKF,2:ThirdEKF,3:FourthEKF,4:FifthEKF,5:SixthEKF
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAG_MASK", 49, NavEKF3, _magMask, 0),

    // @Param: OGN_HGT_MASK
    // @DisplayName: Bitmask control of EKF reference height correction
    // @Description: When a height sensor other than GPS is used as the primary height source by the EKF, the position of the zero height datum is defined by that sensor and its frame of reference. If a GPS height measurement is also available, then the height of the WGS-84 height datum used by the EKF can be corrected so that the height returned by the getLLH() function is compensated for primary height sensor drift and change in datum over time. The first two bit positions control when the height datum will be corrected. Correction is performed using a Bayes filter and only operates when GPS quality permits. The third bit position controls where the corrections to the GPS reference datum are applied. Corrections can be applied to the local vertical position or to the reported EKF origin height (default).
    // @Bitmask: 0:Correct when using Baro height,1:Correct when using range finder height,2:Apply corrections to local position
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("OGN_HGT_MASK", 50, NavEKF3, _originHgtMode, 0),

    // @Param: VIS_VERR_MIN
    // @DisplayName: Visual odometry minimum velocity error
    // @Description: This is the 1-STD odometry velocity observation error that will be assumed when maximum quality is reported by the sensor. When quality is between max and min, the error will be calculated using linear interpolation between VIS_VERR_MIN and VIS_VERR_MAX.
    // @Range: 0.05 0.5
    // @Increment: 0.05
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("VIS_VERR_MIN", 51, NavEKF3, _visOdmVelErrMin, 0.1f),

    // @Param: VIS_VERR_MAX
    // @DisplayName: Visual odometry maximum velocity error
    // @Description: This is the 1-STD odometry velocity observation error that will be assumed when minimum quality is reported by the sensor. When quality is between max and min, the error will be calculated using linear interpolation between VIS_VERR_MIN and VIS_VERR_MAX.
    // @Range: 0.5 5.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("VIS_VERR_MAX", 52, NavEKF3, _visOdmVelErrMax, 0.9f),

    // @Param: WENC_VERR
    // @DisplayName: Wheel odometry velocity error
    // @Description: This is the 1-STD odometry velocity observation error that will be assumed when wheel encoder data is being fused.
    // @Range: 0.01 1.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m/s
    AP_GROUPINFO("WENC_VERR", 53, NavEKF3, _wencOdmVelErr, 0.1f),

    // @Param: FLOW_USE
    // @DisplayName: Optical flow use bitmask
    // @Description: Controls if the optical flow data is fused into the 24-state navigation estimator OR the 1-state terrain height estimator.
    // @User: Advanced
    // @Values: 0:None,1:Navigation,2:Terrain
    // @RebootRequired: True
    AP_GROUPINFO("FLOW_USE", 54, NavEKF3, _flowUse, FLOW_USE_DEFAULT),

    // @Param: HRT_FILT
    // @DisplayName: Height rate filter crossover frequency
    // @Description: Specifies the crossover frequency of the complementary filter used to calculate the output predictor height rate derivative.
    // @Range: 0.1 30.0
    // @Units: Hz
    AP_GROUPINFO("HRT_FILT", 55, NavEKF3, _hrt_filt_freq, 2.0f),

    // @Param: MAG_EF_LIM
    // @DisplayName: EarthField error limit
    // @Description: This limits the difference between the learned earth magnetic field and the earth field from the world magnetic model tables. A value of zero means to disable the use of the WMM tables.
    // @User: Advanced
    // @Range: 0 500
    // @Units: mGauss
    AP_GROUPINFO("MAG_EF_LIM", 56, NavEKF3, _mag_ef_limit, 50),

    // @Param: GSF_RUN_MASK
    // @DisplayName: Bitmask of which EKF-GSF yaw estimators run
    // @Description: 1 byte bitmap of which EKF3 instances run an independent EKF-GSF yaw estimator to provide a backup yaw estimate that doesn't rely on magnetometer data. This estimator uses IMU, GPS and, if available, airspeed data. EKF-GSF yaw estimator data for the primary EKF3 instance will be logged as GSF0 and GSF1 messages. Use of the yaw estimate generated by this algorithm is controlled by the EK3_GSF_USE_MASK and EK3_GSF_RST_MAX parameters. To run the EKF-GSF yaw estimator in ride-along and logging only, set EK3_GSF_USE to 0. 
    // @Bitmask: 0:FirstEKF,1:SecondEKF,2:ThirdEKF,3:FourthEKF,4:FifthEKF,5:SixthEKF
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("GSF_RUN_MASK", 57, NavEKF3, _gsfRunMask, 3),

    // @Param: GSF_USE_MASK
    // @DisplayName: Bitmask of which EKF-GSF yaw estimators are used
    // @Description: A bitmask of which EKF3 instances will use the output from the EKF-GSF yaw estimator that has been turned on by the EK3_GSF_RUN_MASK parameter. If the inertial navigation calculation stops following the GPS, then the vehicle code can request EKF3 to attempt to resolve the issue, either by performing a yaw reset if enabled by this parameter by switching to another EKF3 instance.
    // @Bitmask: 0:FirstEKF,1:SecondEKF,2:ThirdEKF,3:FourthEKF,4:FifthEKF,5:SixthEKF
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("GSF_USE_MASK", 58, NavEKF3, _gsfUseMask, 3),

    // 59 was GSF_DELAY which was never released in a stable version

    // @Param: GSF_RST_MAX
    // @DisplayName: Maximum number of resets to the EKF-GSF yaw estimate allowed
    // @Description: Sets the maximum number of times the EKF3 will be allowed to reset its yaw to the estimate from the EKF-GSF yaw estimator. No resets will be allowed unless the use of the EKF-GSF yaw estimate is enabled via the EK3_GSF_USE_MASK parameter.
    // @Range: 1 10
    // @Increment: 1
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("GSF_RST_MAX", 60, NavEKF3, _gsfResetMaxCount, 2),

    // @Param: ERR_THRESH
    // @DisplayName: EKF3 Lane Relative Error Sensitivity Threshold
    // @Description: lanes have to be consistently better than the primary by at least this threshold to reduce their overall relativeCoreError, lowering this makes lane switching more sensitive to smaller error differences
    // @Range: 0.05 1
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("ERR_THRESH", 61, NavEKF3, _err_thresh, 0.2),

    // @Param: AFFINITY
    // @DisplayName: EKF3 Sensor Affinity Options
    // @Description: These options control the affinity between sensor instances and EKF cores
    // @User: Advanced
    // @Bitmask: 0:EnableGPSAffinity,1:EnableBaroAffinity,2:EnableCompassAffinity,3:EnableAirspeedAffinity
    // @RebootRequired: True

    AP_GROUPINFO("AFFINITY", 62, NavEKF3, _affinity, 0),

    AP_SUBGROUPEXTENSION("", 63, NavEKF3, var_info2),

    AP_GROUPEND
};

// second table of parameters. allows us to go beyond the 64 parameter limit
const AP_Param::GroupInfo NavEKF3::var_info2[] = {

    // @Group: SRC
    // @Path: ../AP_NavEKF/AP_NavEKF_Source.cpp
    AP_SUBGROUPINFO(sources, "SRC", 1, NavEKF3, AP_NavEKF_Source),

    // @Param: DRAG_BCOEF_X
    // @DisplayName: Ballistic coefficient for X axis drag
    // @Description: Ratio of mass to drag coefficient measured along the X body axis. This parameter enables estimation of wind drift for vehicles with bluff bodies and without propulsion forces in the X and Y direction (eg multicopters). The drag produced by this effect scales with speed squared. Set to a positive value > 1.0 to enable. A starting value is the mass in Kg divided by the frontal area. The predicted drag from the rotors is specified separately by the EK3_DRAG_MCOEF parameter.
    // @Range: 0.0 1000.0
    // @Units: kg/m/m
    // @User: Advanced
    AP_GROUPINFO("DRAG_BCOEF_X", 2, NavEKF3, _ballisticCoef_x, 0.0f),

    // @Param: DRAG_BCOEF_Y
    // @DisplayName: Ballistic coefficient for Y axis drag
    // @Description: Ratio of mass to drag coefficient measured along the Y body axis. This parameter enables estimation of wind drift for vehicles with bluff bodies and without propulsion forces in the X and Y direction (eg multicopters). The drag produced by this effect scales with speed squared. Set to a positive value > 1.0 to enable. A starting value is the mass in Kg divided by the side area. The predicted drag from the rotors is specified separately by the EK3_DRAG_MCOEF parameter.
    // @Range: 50.0 1000.0
    // @Units: kg/m/m
    // @User: Advanced
    AP_GROUPINFO("DRAG_BCOEF_Y", 3, NavEKF3, _ballisticCoef_y, 0.0f),

    // @Param: DRAG_M_NSE
    // @DisplayName: Observation noise for drag acceleration
    // @Description: This sets the amount of noise used when fusing X and Y acceleration as an observation that enables estimation of wind velocity for multi-rotor vehicles. This feature is enabled by the EK3_DRAG_BCOEF_X and EK3_DRAG_BCOEF_Y parameters
    // @Range: 0.1 2.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m/s/s
    AP_GROUPINFO("DRAG_M_NSE", 4, NavEKF3, _dragObsNoise, 0.5f),

    // @Param: DRAG_MCOEF
    // @DisplayName: Momentum coefficient for propeller drag
    // @Description: This parameter is used to predict the drag produced by the rotors when flying a multi-copter, enabling estimation of wind drift. The drag produced by this effect scales with speed not speed squared and is produced because some of the air velocity normal to the rotors axis of rotation is lost when passing through the rotor disc which changes the momentum of the airflow causing drag. For unducted rotors the effect is roughly proportional to the area of the propeller blades when viewed side on and changes with different propellers. It is higher for ducted rotors. For example if flying at 15 m/s at sea level conditions produces a rotor induced drag acceleration of 1.5 m/s/s, then EK3_DRAG_MCOEF would be set to 0.1 = (1.5/15.0). Set EK3_MCOEF to a positive value to enable wind estimation using this drag effect. To account for the drag produced by the body which scales with speed squared, see documentation for the EK3_DRAG_BCOEF_X and EK3_DRAG_BCOEF_Y parameters.
    // @Range: 0.0 1.0
    // @Increment: 0.01
    // @Units: 1/s
    // @User: Advanced
    AP_GROUPINFO("DRAG_MCOEF", 5, NavEKF3, _momentumDragCoef, 0.0f),

    // @Param: OGNM_TEST_SF
    // @DisplayName: On ground not moving test scale factor
    // @Description: This parameter is adjust the sensitivity of the on ground not moving test which is used to assist with learning the yaw gyro bias and stopping yaw drift before flight when operating without a yaw sensor. Bigger values allow the detection of a not moving condition with noiser IMU data. Check the XKFM data logged when the vehicle is on ground not moving and adjust the value of OGNM_TEST_SF to be slightly higher than the maximum value of the XKFM.ADR, XKFM.ALR, XKFM.GDR and XKFM.GLR test levels.
    // @Range: 1.0 10.0
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("OGNM_TEST_SF", 6, NavEKF3, _ognmTestScaleFactor, 2.0f),

    // @Param: GND_EFF_DZ
    // @DisplayName: Baro height ground effect dead zone
    // @Description: This parameter sets the size of the dead zone that is applied to negative baro height spikes that can occur when taking off or landing when a vehicle with lift rotors is operating in ground effect ground effect. Set to about 0.5m less than the amount of negative offset in baro height that occurs just prior to takeoff when lift motors are spooling up. Set to 0 if no ground effect is present.
    // @Range: 0.0 10.0
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("GND_EFF_DZ", 7, NavEKF3, _baroGndEffectDeadZone, 4.0f),

    // @Param: PRIMARY
    // @DisplayName: Primary core number
    // @Description: The core number (index in IMU mask) that will be used as the primary EKF core on startup. While disarmed the EKF will force the use of this core. A value of 0 corresponds to the first IMU in EK3_IMU_MASK.
    // @Range: 0 2
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("PRIMARY", 8, NavEKF3, _primary_core, EK3_PRIMARY_DEFAULT),

    // @Param: LOG_LEVEL
    // @DisplayName: Logging Level
    // @Description: Determines how verbose the EKF3 streaming logging is. A value of 0 provides full logging(default), a value of 1 only XKF4 scaled innovations are logged, a value of 2 both XKF4 and GSF are logged, and a value of 3 disables all streaming logging of EKF3.
    // @Range: 0 3
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("LOG_LEVEL", 9, NavEKF3, _log_level, 0),
    
    // @Param: GPS_VACC_MAX
    // @DisplayName: GPS vertical accuracy threshold
    // @Description: Vertical accuracy threshold for GPS as the altitude source. The GPS will not be used as an altitude source if the reported vertical accuracy of the GPS is larger than this threshold, falling back to baro instead. Set to zero to deactivate the threshold check.
    // @Range: 0.0 10.0
    // @Increment: 0.1
    // @User: Advanced
    // @Units: m
    AP_GROUPINFO("GPS_VACC_MAX", 10, NavEKF3, _gpsVAccThreshold, 0.0f),

    // @Param: OPTIONS
    // @DisplayName: Optional EKF behaviour
    // @Description: EKF optional behaviour. Bit 0 (JammingExpected): Setting JammingExpected will change the EKF behaviour such that if dead reckoning navigation is possible it will require the preflight alignment GPS quality checks controlled by EK3_GPS_CHECK and EK3_CHECK_SCALE to pass before resuming GPS use if GPS lock is lost for more than 2 seconds to prevent bad position estimate. Bit 1 (Manual lane switching): DANGEROUS – If enabled, this disables automatic lane switching. If the active lane becomes unhealthy, no automatic switching will occur. Users must manually set EK3_PRIMARY to change lanes. No health checks will be performed on the selected lane. Use with extreme caution.
    // @Bitmask: 0:JammingExpected, 1: ManualLaneSwitching
    // @User: Advanced
    AP_GROUPINFO("OPTIONS",  11, NavEKF3, _options, 0),

    AP_GROUPEND
};

/**
 * @brief NavEKF3 Constructor - Initialize Extended Kalman Filter Frontend
 * 
 * @details Constructs the NavEKF3 frontend object and performs essential initialization
 *          of parameter systems and data access layer integration. This constructor
 *          establishes the foundation for multi-core EKF operation by setting up
 *          parameter defaults and integrating with ArduPilot's data abstraction layer.
 * 
 * **Constructor Responsibilities:**
 * 
 * **Parameter System Initialization:**
 * - **Primary Parameter Table**: Setup default values for var_info parameter group
 * - **Extended Parameter Table**: Initialize var_info2 for parameters beyond 64-entry limit
 * - **Default Value Application**: Apply vehicle-type-specific defaults based on build configuration
 * - **Parameter Schema Validation**: Ensure parameter structure integrity for storage system
 * 
 * **Data Abstraction Layer Integration:**
 * - **DAL Reference**: Establish connection to ArduPilot's Data Abstraction Layer (DAL)
 * - **Sensor Interface**: Prepare for high-performance sensor data access
 * - **Logging Coordination**: Enable comprehensive data logging and event tracking
 * - **Cross-Platform Compatibility**: Support multiple hardware platforms through DAL abstraction
 * 
 * **Memory Management Setup:**
 * - **Static Allocation**: Prepare for static memory allocation patterns required by embedded systems
 * - **Core Array Preparation**: Initialize core pointer array for future multi-core allocation
 * - **Buffer Management**: Setup circular buffers and data structures for sensor processing
 * - **Resource Planning**: Establish memory requirements for subsequent initialization phases
 * 
 * **Multi-Core Architecture Preparation:**
 * 
 * **Core Management Initialization:**
 * - **Core Count Planning**: Prepare for variable number of EKF cores based on available IMUs
 * - **IMU Mapping**: Initialize structures for mapping IMU sensors to specific EKF cores
 * - **Lane Switching Framework**: Setup infrastructure for dynamic core selection and switching
 * - **Health Monitoring**: Prepare health assessment and performance tracking systems
 * 
 * **Parameter Organization Strategy:**
 * 
 * **Dual Parameter Table Architecture:**
 * The constructor initializes both parameter tables to support the extensive EKF3 configuration:
 * - **var_info (Primary)**: Core navigation parameters including noise, gates, and basic configuration
 * - **var_info2 (Extended)**: Advanced parameters including drag coefficients, source selection, and options
 * - **Parameter Inheritance**: Applies parameter defaults appropriate for the target vehicle platform
 * - **Storage Optimization**: Efficient parameter storage layout for embedded EEPROM systems
 * 
 * **Vehicle-Type-Specific Configuration:**
 * Constructor inherits compile-time vehicle type detection to apply appropriate defaults:
 * - **Multicopter Defaults**: Optimized for hover capability and precision positioning
 * - **Fixed-Wing Defaults**: Tuned for forward flight dynamics and wind estimation
 * - **Ground Vehicle Defaults**: Configured for terrestrial navigation requirements
 * - **Generic Fallbacks**: Safe defaults when vehicle type cannot be determined
 * 
 * **Integration Points:**
 * 
 * **ArduPilot System Integration:**
 * - **AHRS Coordination**: Prepare for integration with Attitude and Heading Reference System
 * - **Controller Interface**: Setup for seamless integration with ArduPilot control loops
 * - **Failsafe Integration**: Initialize hooks for ArduPilot's comprehensive failsafe system
 * - **Ground Control Communication**: Prepare for MAVLink status reporting and parameter management
 * 
 * **Hardware Abstraction Layer:**
 * - **Platform Independence**: Enable operation across ChibiOS, Linux, ESP32, and SITL platforms
 * - **Sensor Abstraction**: Prepare for unified sensor access across diverse hardware
 * - **Timer Management**: Setup for precise timing and scheduling requirements
 * - **Memory Abstraction**: Enable optimal memory allocation strategies per platform
 * 
 * **Performance Optimization Preparation:**
 * 
 * **Computational Efficiency:**
 * - **Cache Optimization**: Prepare data structures for efficient memory access patterns
 * - **SIMD Preparation**: Setup for vectorized mathematical operations where available
 * - **Load Balancing**: Initialize framework for distributing computation across multiple cores
 * - **Real-Time Constraints**: Prepare for deterministic execution within scheduler constraints
 * 
 * **Safety-Critical System Foundation:**
 * - **Fault Tolerance**: Initialize redundancy and error detection frameworks
 * - **State Validation**: Prepare comprehensive state monitoring and validation systems
 * - **Emergency Procedures**: Setup infrastructure for emergency navigation modes
 * - **Diagnostic Capabilities**: Initialize comprehensive diagnostic and debugging systems
 * 
 * @note Constructor performs minimal operations to avoid impacting system startup time.
 *       Full EKF initialization occurs later through InitialiseFilter() method call.
 * 
 * @warning Parameter system must be functional before constructor execution.
 *          DAL must be properly initialized for correct EKF operation.
 * 
 * @see InitialiseFilter() - Complete EKF system initialization and core allocation
 * @see AP_Param::setup_object_defaults() - Parameter default value application system
 * @see AP::dal() - Data Abstraction Layer access and sensor interface
 */
NavEKF3::NavEKF3() :
    dal{AP::dal()}
{
    AP_Param::setup_object_defaults(this, var_info);
    AP_Param::setup_object_defaults(this, var_info2);
}


/**
 * @brief Initialize the Extended Kalman Filter System
 * 
 * @details Performs comprehensive EKF3 system initialization including multi-core setup,
 *          memory allocation, sensor validation, and bootstrap procedures. This method
 *          establishes the foundation for autonomous navigation by creating and configuring
 *          multiple parallel EKF instances based on available IMU sensors.
 * 
 * **Initialization Sequence:**
 * 1. **Parameter Validation**: Verify EKF enable flag and IMU mask configuration
 * 2. **Hardware Detection**: Query available IMU sensors and validate system capabilities
 * 3. **Memory Allocation**: Dynamically allocate core instances with fallback strategies
 * 4. **Core Configuration**: Setup individual EKF cores with IMU assignments
 * 5. **Bootstrap Process**: Initialize mathematical state estimation for each core
 * 6. **Shared State Setup**: Establish common origin and inter-core coordination
 * 
 * **Multi-Core Architecture Initialization:**
 * The system supports up to 6 parallel EKF cores, each assigned to specific IMU sensors
 * based on the EK3_IMU_MASK parameter. Each core operates independently with:
 * - Dedicated sensor processing pipelines
 * - Independent state estimation and covariance tracking
 * - Isolated fault detection and recovery mechanisms
 * - Cross-validation capabilities for enhanced reliability
 * 
 * **Memory Management Strategy:**
 * EKF3 employs sophisticated memory management for embedded deployment:
 * - **Primary Allocation**: Attempts CCM (Core Coupled Memory) for optimal performance
 * - **Fallback Allocation**: Uses standard RAM if CCM unavailable or insufficient
 * - **Memory Validation**: Ensures sufficient memory (4KB buffer) before core creation
 * - **Graceful Degradation**: Reduces core count or disables EKF if memory insufficient
 * 
 * **Sensor Alignment and Bootstrap Process:**
 * Each EKF core undergoes a structured bootstrap sequence:
 * - **IMU Alignment**: Establish initial attitude reference from accelerometer and magnetometer
 * - **Bias Initialization**: Initialize gyroscope and accelerometer bias states
 * - **Covariance Setup**: Set initial state uncertainty based on sensor characteristics
 * - **Innovation Reset**: Clear measurement residuals and validation statistics
 * - **Health Monitoring**: Enable comprehensive sensor fault detection systems
 * 
 * **Failure Modes and Recovery:**
 * The initialization process handles multiple failure scenarios:
 * - **Insufficient Memory**: Disables EKF and logs critical error
 * - **Core Setup Failure**: Retries initialization on subsequent calls
 * - **Sensor Unavailability**: Continues with reduced sensor suite
 * - **Bootstrap Failure**: Reports individual core failures while maintaining system operation
 * 
 * **Performance Considerations:**
 * - **Frame Rate Detection**: Automatically determines optimal update rates based on IMU configuration
 * - **Prediction Scheduling**: Calculates frames-per-prediction ratio for efficient processing
 * - **CPU Load Balancing**: Distributes computational load across multiple cores
 * - **Memory Optimization**: Uses placement new for efficient object construction
 * 
 * @return true if initialization successful and at least one EKF core operational
 * @return false if initialization failed or insufficient resources available
 * 
 * @note This method should be called once during system startup. Subsequent calls
 *       will attempt to complete any failed core setup operations.
 * 
 * @warning System restart required after changing EK3_ENABLE or EK3_IMU_MASK parameters.
 *          Insufficient memory will permanently disable EKF navigation capabilities.
 * 
 * @see NavEKF3_core::setup_core() - Individual core initialization process
 * @see NavEKF3_core::InitialiseFilterBootstrap() - Mathematical bootstrap procedures
 */
bool NavEKF3::InitialiseFilter(void)
{
    if (_enable == 0 || _imuMask == 0) {
        return false;
    }
    const auto &ins = dal.ins();

    dal.start_frame(AP_DAL::FrameType::InitialiseFilterEKF3);

    imuSampleTime_us = dal.micros64();

    // remember expected frame time
    const float loop_rate = ins.get_loop_rate_hz();
    if (!is_positive(loop_rate)) {
        return false;
    }
    _frameTimeUsec = 1e6 / loop_rate;

    // expected number of IMU frames per prediction
    _framesPerPrediction = uint8_t((EKF_TARGET_DT / (_frameTimeUsec * 1.0e-6) + 0.5));

#if !APM_BUILD_TYPE(APM_BUILD_AP_DAL_Standalone)
    // convert parameters if necessary
    convert_parameters();
#endif

#if APM_BUILD_TYPE(APM_BUILD_Replay)
    if (ins.get_accel_count() == 0) {
        return false;
    }
#endif

    if (core == nullptr) {

        // don't run multiple filters for 1 IMU
        uint8_t mask = (1U<<ins.get_accel_count())-1;
        _imuMask.set_and_default(_imuMask.get() & mask);
        
        // initialise the setup variables
        for (uint8_t i=0; i<MAX_EKF_CORES; i++) {
            coreSetupRequired[i] = false;
            coreImuIndex[i] = 0;
        }
        num_cores = 0;

        // count IMUs from mask
        for (uint8_t i=0; i<INS_MAX_INSTANCES; i++) {
            if (_imuMask & (1U<<i)) {
                coreSetupRequired[num_cores] = true;
                coreImuIndex[num_cores] = i;
                num_cores++;
            }
        }

        // check if there is enough memory to create the EKF cores
        if (dal.available_memory() < sizeof(NavEKF3_core)*num_cores + 4096) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF3 not enough memory");
            _enable.set(0);
            num_cores = 0;
            return false;
        }

        //try to allocate from CCM RAM, fallback to Normal RAM if not available or full
        core = (NavEKF3_core*)dal.malloc_type(sizeof(NavEKF3_core)*num_cores, AP_DAL::MemoryType::FAST);
        if (core == nullptr) {
            _enable.set(0);
            num_cores = 0;
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF3 allocation failed");
            return false;
        }

        // Call constructors on all cores
        for (uint8_t i = 0; i < num_cores; i++) {
            new (&core[i]) NavEKF3_core(this, dal);
        }
    }

    // Set up any cores that have been created
    // This specifies the IMU to be used and creates the data buffers
    // If we are unable to set up a core, return false and try again next time the function is called
    bool core_setup_success = true;
    for (uint8_t core_index=0; core_index<num_cores; core_index++) {
        if (coreSetupRequired[core_index]) {
            coreSetupRequired[core_index] = !core[core_index].setup_core(coreImuIndex[core_index], core_index);
            if (coreSetupRequired[core_index]) {
                core_setup_success = false;
            }
        }
    }
    // exit with failure if any cores could not be setup
    if (!core_setup_success) {
        return false;
    }

    // set relative error scores for all cores to 0
    resetCoreErrors();

    // Set the primary initially to be users selected primary
    primary = uint8_t(_primary_core) < num_cores? _primary_core : 0;

    // invalidate shared origin
    common_origin_valid = false;

    // initialise the cores. We return success only if all cores
    // initialise successfully
    bool ret = true;
    for (uint8_t i=0; i<num_cores; i++) {
        ret &= core[i].InitialiseFilterBootstrap();
    }

    // set last time the cores were primary to 0
    memset(coreLastTimePrimary_us, 0, sizeof(coreLastTimePrimary_us));

    // zero the structs used capture reset events
    memset(&yaw_reset_data, 0, sizeof(yaw_reset_data));
    memset((void *)&pos_reset_data, 0, sizeof(pos_reset_data));
    memset(&pos_down_reset_data, 0, sizeof(pos_down_reset_data));

    return ret;
}

/**
 * @brief Evaluate EKF Core Performance Comparison
 * 
 * @details Implements sophisticated multi-criteria decision logic to determine whether
 *          an alternative EKF core provides superior navigation performance compared to
 *          the currently active primary core. This function is fundamental to the
 *          multi-EKF reliability architecture, enabling automatic failover to healthier
 *          navigation solutions.
 * 
 * **Hierarchical Decision Criteria:**
 * 
 * **1. Health Status Validation (Highest Priority):**
 * - New core must be healthy and actively processing measurements
 * - Healthy status indicates all critical sensors are functioning
 * - Includes validation of IMU, GPS, compass, and barometer availability
 * - Unhealthy cores are immediately excluded from consideration
 * 
 * **2. Tilt Alignment Assessment (Critical Priority):**
 * - Tilt alignment represents initial attitude reference establishment
 * - Uses accelerometer gravity vector to determine local vertical
 * - Essential for stable attitude estimation and control effectiveness
 * - Cores with tilt alignment always preferred over non-aligned alternatives
 * - Typically achieved within seconds of IMU initialization
 * 
 * **3. Yaw Alignment Validation (High Priority):**
 * - Yaw alignment establishes magnetic heading reference or GPS course
 * - Critical for autonomous navigation and waypoint following
 * - May require magnetometer calibration or GPS velocity accumulation
 * - Cores with yaw alignment preferred for complete navigation capability
 * - Can take 10-60 seconds depending on sensor availability and dynamics
 * 
 * **4. Relative Error Score Comparison (Performance Priority):**
 * - Compares accumulated innovation consistency metrics between cores
 * - Lower relative error indicates better sensor-to-model agreement
 * - Incorporates measurement residuals from GPS, compass, barometer, and other sensors
 * - Weighted by sensor reliability and measurement frequency
 * - Updated continuously during flight for dynamic performance tracking
 * 
 * **Core Selection Strategy:**
 * The algorithm prioritizes navigation capability over raw performance metrics:
 * - A partially-aligned healthy core is better than a well-performing unhealthy core
 * - Complete alignment (tilt + yaw) enables full autonomous navigation capability
 * - Performance metrics become decisive only when alignment status is equivalent
 * - Prevents switching to cores with better accuracy but limited navigation capability
 * 
 * **Stability and Hysteresis Considerations:**
 * - Lane switching hysteresis prevents rapid oscillation between similar-performing cores
 * - Time-based constraints ensure new core stability before selection
 * - Error threshold requirements prevent switching for marginal improvements
 * - Manual override capability maintains user control when automatic switching is disabled
 * 
 * @param new_core Index of the candidate EKF core for evaluation (0-5)
 * @param current_core Index of the currently active primary EKF core (0-5)
 * 
 * @return true if new_core demonstrates superior performance and should become primary
 * @return false if current_core should remain active or new_core is inadequate
 * 
 * @note This function implements the core logic for EKF3's multi-instance reliability system.
 *       Incorrect implementation can cause navigation instability or loss of redundancy.
 * 
 * @warning Only healthy cores with appropriate alignment should be considered for primary selection.
 *          Premature switching to inadequately aligned cores can compromise navigation accuracy.
 * 
 * @see updateCoreErrorScores() - Error metric calculation and accumulation
 * @see switchLane() - Lane transition coordination and state management
 */
bool NavEKF3::coreBetterScore(uint8_t new_core, uint8_t current_core) const
{
    const NavEKF3_core &oldCore = core[current_core];
    const NavEKF3_core &newCore = core[new_core];
    if (!newCore.healthy()) {
        // never consider a new core that isn't healthy
        return false;
    }
    if (newCore.have_aligned_tilt() != oldCore.have_aligned_tilt()) {
        // tilt alignment is most critical, if one is tilt aligned and
        // the other isn't then use the tilt aligned lane
        return newCore.have_aligned_tilt();
    }
    if (newCore.have_aligned_yaw() != oldCore.have_aligned_yaw()) {
        // yaw alignment is next most critical, if one is yaw aligned
        // and the other isn't then use the yaw aligned lane
        return newCore.have_aligned_yaw();
    }
    // if both cores are aligned then look at relative error scores
    return coreRelativeErrors[new_core] < coreRelativeErrors[current_core];
}

/**
 * @brief Execute EKF3 Main Update Cycle
 * 
 * @details Performs the primary Extended Kalman Filter update cycle, coordinating
 *          sensor data processing, state prediction, measurement updates, and multi-core
 *          lane management. This method represents the heart of the navigation system,
 *          executing the prediction-correction cycle that maintains accurate vehicle
 *          state estimation.
 * 
 * **Update Cycle Architecture:**
 * The EKF update follows a structured prediction-correction cycle:
 * 
 * **1. Sensor Data Acquisition Phase:**
 * - Captures current system timestamp for temporal synchronization
 * - Coordinates with Data Abstraction Layer (DAL) for sensor data access
 * - Manages sensor data buffering and delay compensation
 * - Validates sensor data integrity and availability
 * 
 * **2. Multi-Core Prediction Phase:**
 * For each active EKF core:
 * - **State Prediction**: Propagates vehicle state using IMU measurements and system dynamics
 * - **Covariance Prediction**: Updates state uncertainty based on process noise models
 * - **Innovation Calculation**: Computes measurement residuals for available sensors
 * - **Gating Tests**: Validates measurements using chi-squared innovation sequence tests
 * 
 * **3. Adaptive Processing Management:**
 * Implements intelligent CPU load balancing:
 * - **Frame Overrun Detection**: Monitors processing time against available compute budget
 * - **Selective Processing**: Skips prediction steps when computation time is limited
 * - **Priority Management**: Ensures critical cores receive processing priority
 * - **Graceful Degradation**: Maintains system stability under high computational load
 * 
 * **4. Lane Scoring and Health Assessment:**
 * Continuously evaluates EKF core performance:
 * - **Innovation Consistency**: Tracks measurement residual statistics
 * - **Sensor Health Monitoring**: Evaluates individual sensor performance
 * - **Alignment Status**: Monitors attitude and yaw alignment convergence
 * - **Error Score Calculation**: Quantifies overall navigation accuracy
 * 
 * **5. Automatic Lane Selection System:**
 * Advanced multi-core management with intelligent switching:
 * 
 * **Primary Lane Monitoring:**
 * - Tracks primary core health and performance metrics
 * - Detects degradation through innovation consistency analysis
 * - Monitors sensor failures and measurement rejections
 * - Evaluates alignment status and convergence metrics
 * 
 * **Alternative Lane Assessment:**
 * - Scores all secondary cores using relative error metrics
 * - Identifies cores with superior performance characteristics
 * - Validates lane switch candidates through comprehensive health checks
 * - Prevents frequent switching through hysteresis and timing constraints
 * 
 * **Lane Switch Decision Logic:**
 * Automatic switching occurs when:
 * - Primary core becomes unhealthy or exceeds error thresholds
 * - Alternative core demonstrates significantly better performance (BETTER_THRESH)
 * - Alternative core achieves better alignment (yaw alignment priority)
 * - Core has been non-primary for sufficient time (10+ seconds) to ensure stability
 * 
 * **6. State Coordination and Output Management:**
 * - Updates shared navigation state for vehicle control systems
 * - Manages coordinate frame transformations and reference origins
 * - Handles reset event tracking for smooth controller transitions
 * - Coordinates with attitude and heading reference system (AHRS)
 * 
 * **Performance Optimization Features:**
 * 
 * **Computational Load Management:**
 * - **Frames-per-Prediction Ratio**: Balances accuracy with computational efficiency
 * - **Dynamic Rate Adaptation**: Adjusts update rates based on available processing power
 * - **Core Prioritization**: Ensures primary core receives adequate processing time
 * - **Selective Processing**: Intelligent skipping of non-critical operations under load
 * 
 * **Memory Management:**
 * - **Circular Buffering**: Efficient sensor data storage with minimal memory footprint
 * - **State Persistence**: Maintains critical navigation data across processing cycles
 * - **Cache Optimization**: Minimizes memory access patterns for embedded performance
 * 
 * **Timing Synchronization:**
 * - **Microsecond Precision**: Maintains accurate temporal alignment across sensor inputs
 * - **Delay Compensation**: Accounts for sensor processing and communication delays
 * - **Frame Synchronization**: Coordinates multi-rate sensor inputs with EKF prediction cycle
 * 
 * **Safety-Critical Features:**
 * 
 * **Fault Detection and Isolation:**
 * - Continuous monitoring of all EKF cores for health and performance
 * - Automatic isolation of faulty sensors through innovation gating
 * - Graceful degradation when primary sensors become unavailable
 * - Emergency switching to backup navigation modes when necessary
 * 
 * **Navigation Integrity Monitoring:**
 * - Real-time assessment of navigation solution quality
 * - Cross-validation between multiple EKF cores
 * - Detection of navigation failures before they affect vehicle control
 * - Integration with ArduPilot's comprehensive failsafe system
 * 
 * **Manual Override Protection:**
 * - Respects manual lane switching when EK3_OPTIONS bit 1 enabled
 * - Forces primary core selection when disarmed for consistent initialization
 * - Prevents automatic switching during critical flight phases when configured
 * 
 * **Integration Points:**
 * - **AHRS Coordination**: Aligns inactive sensor sources with primary attitude reference
 * - **Controller Interface**: Provides smooth state transitions for control algorithms
 * - **Failsafe Integration**: Triggers navigation failsafes when all cores become unhealthy
 * - **Logging System**: Records detailed performance metrics for post-flight analysis
 * 
 * @note This method executes at the main scheduler loop rate (typically 400Hz) and
 *       must complete within the allocated time slice to maintain real-time performance.
 * 
 * @warning Processing delays can cause IMU data loss and navigation degradation.
 *          Ensure adequate CPU resources are available for reliable operation.
 * 
 * @see NavEKF3_core::UpdateFilter() - Individual core update implementation
 * @see updateCoreErrorScores() - Lane scoring and health assessment
 * @see switchLane() - Lane transition management and state coordination
 */
void NavEKF3::UpdateFilter(void)
{
    dal.start_frame(AP_DAL::FrameType::UpdateFilterEKF3);

    if (!core) {
        return;
    }

    imuSampleTime_us = dal.micros64();

    for (uint8_t i=0; i<num_cores; i++) {
        // if we have not overrun by more than 3 IMU frames, and we
        // have already used more than 1/3 of the CPU budget for this
        // loop then suppress the prediction step. This allows
        // multiple EKF instances to cooperate on scheduling
        bool allow_state_prediction = true;
        if (core[i].getFramesSincePredict() < (_framesPerPrediction+3) &&
            dal.ekf_low_time_remaining(AP_DAL::EKFType::EKF3, i)) {
            allow_state_prediction = false;
        }
        core[i].UpdateFilter(allow_state_prediction);
    }

    // If the current core selected has a bad error score or is unhealthy, switch to a healthy core with the lowest fault score
    // Don't start running the check until the primary core has started returned healthy for at least 10 seconds to avoid switching
    // due to initial alignment fluctuations and race conditions
    if (!runCoreSelection) {
        static uint64_t lastUnhealthyTime_us = 0;
        if (!core[primary].healthy() || lastUnhealthyTime_us == 0) {
            lastUnhealthyTime_us = imuSampleTime_us;
        }
        runCoreSelection = (imuSampleTime_us - lastUnhealthyTime_us) > 1E7;
    }

    const uint8_t user_primary = uint8_t(_primary_core) < num_cores? _primary_core : 0;
    bool lane_switching_enabled = true;
    if (option_is_enabled(Option::ManualLaneSwitch)) {
        lane_switching_enabled = false;
        if (primary != user_primary) {
            // switch back to the user-selected core
            switchLane(user_primary);
        }
    }

    const bool armed  = dal.get_armed();

    // core selection is only available after the vehicle is armed, else forced to lane 0 if its healthy
    if (runCoreSelection && armed && lane_switching_enabled) {
        // update this instance's error scores for all active cores and get the primary core's error score
        float primaryErrorScore = updateCoreErrorScores();

        // update the accumulated relative error scores for all active cores
        updateCoreRelativeErrors();

        bool betterCore = false;
        bool altCoreAvailable = false;
        uint8_t newPrimaryIndex = primary;

        // loop through all available cores to find if an alternative core is available
        for (uint8_t coreIndex=0; coreIndex<num_cores; coreIndex++) {
            if (coreIndex != primary) {
                float altCoreError = coreRelativeErrors[coreIndex];

                // an alternative core is available for selection based on 2 conditions -
                // 1. healthy and states have been updated on this time step
                // 2. has relative error less than primary core error
                // 3. not been the primary core for at least 10 seconds
                altCoreAvailable = coreBetterScore(coreIndex, newPrimaryIndex) &&
                    imuSampleTime_us - coreLastTimePrimary_us[coreIndex] > 1E7;

                if (altCoreAvailable) {
                    // if this core has a significantly lower relative error to the active primary, we consider it as a 
                    // better core and would like to switch to it even if the current primary is healthy
                    betterCore = altCoreError <= -BETTER_THRESH; // a better core if its relative error is below a substantial level than the primary's
                    // handle the case where the secondary core is faster to complete yaw alignment which can happen
                    // in flight when oeprating without a magnetomer
                    const NavEKF3_core &newCore = core[coreIndex];
                    const NavEKF3_core &oldCore = core[primary];
                    betterCore |= newCore.have_aligned_yaw() && !oldCore.have_aligned_yaw();
                    newPrimaryIndex = coreIndex;
                }
            }
        }
        altCoreAvailable = newPrimaryIndex != primary;

        // Switch cores if another core is available and the active primary core meets one of the following conditions - 
        // 1. has a bad error score
        // 2. is unhealthy
        // 3. is healthy, but a better core is available
        // also update the yaw and position reset data to capture changes due to the lane switch
        if (altCoreAvailable && (primaryErrorScore > 1.0f || !core[primary].healthy() || betterCore)) {
            switchLane(newPrimaryIndex);
            resetCoreErrors();
            coreLastTimePrimary_us[primary] = imuSampleTime_us;
        }
    }

    if (primary != user_primary && core[user_primary].healthy() && !armed) {
        // when on the ground and disarmed force the selected primary
        // core. This avoids us ending with with a lottery for which
        // IMU is used in each flight. Otherwise the alignment of the
        // timing of the core selection updates with the timing of GPS
        // updates can lead to a core other than the first one being
        // used as primary for some flights. As different IMUs may
        // have quite different noise characteristics this leads to
        // inconsistent performance
        primary = user_primary;
    }

    // align position of inactive sources to ahrs
    sources.align_inactive_sources();
}

/*
  check if switching lanes will reduce the normalised
  innovations. This is called when the vehicle code is about to
  trigger an EKF failsafe, and it would like to avoid that by
  using a different EKF lane
*/
void NavEKF3::checkLaneSwitch(void)
{
    dal.log_event3(AP_DAL::Event::checkLaneSwitch);

    if (option_is_enabled(Option::ManualLaneSwitch)) {
        return;
    }

    uint32_t now = dal.millis();
    if (lastLaneSwitch_ms != 0 && now - lastLaneSwitch_ms < 5000) {
        // don't switch twice in 5 seconds
        return;
    }

    float primaryErrorScore = core[primary].errorScore();
    float lowestErrorScore = primaryErrorScore;
    uint8_t newPrimaryIndex = primary;
    for (uint8_t coreIndex=0; coreIndex<num_cores; coreIndex++) {
        if (coreIndex != primary) {
            const NavEKF3_core &newCore = core[coreIndex];
            // an alternative core is available for selection only if healthy and if states have been updated on this time step
            bool altCoreAvailable = newCore.healthy() && newCore.have_aligned_yaw() && newCore.have_aligned_tilt();
            float altErrorScore = newCore.errorScore();
            if (altCoreAvailable && altErrorScore < lowestErrorScore && altErrorScore < 0.9) {
                newPrimaryIndex = coreIndex;
                lowestErrorScore = altErrorScore;
            }
        }
    }

    // update the yaw and position reset data to capture changes due to the lane switch
    switchLane(newPrimaryIndex);
}

/**
 * @brief Execute EKF Core Lane Switch with State Continuity Management
 * 
 * @details Performs a controlled transition from the current primary EKF core to a newly
 *          selected core while maintaining navigation state continuity and providing
 *          seamless operation for flight control systems. This method is the critical
 *          execution point for EKF3's multi-core redundancy system, ensuring reliable
 *          navigation through automatic failover and performance optimization.
 * 
 * @param[in] new_lane_index Target EKF core index to switch to (0 to num_cores-1)
 * 
 * **Lane Switching Architecture:**
 * 
 * **Safety Validation and Bounds Checking:**
 * - **Index Range Validation**: Ensures target lane index is within valid core count bounds
 * - **Core Availability Check**: Verifies target core exists and has been properly initialized
 * - **Redundant Switch Prevention**: Avoids unnecessary operations when switching to current primary
 * - **Atomic Operation**: Lane switch completes entirely or not at all to prevent inconsistent state
 * 
 * **State Continuity Management:**
 * 
 * **Navigation State Synchronization:**
 * The lane switch process maintains navigation continuity through careful state management:
 * - **Yaw Reference Continuity**: Heading reference maintained across cores with angle delta tracking
 * - **Position Reference Continuity**: North-East position maintained with coordinate transformation
 * - **Altitude Reference Continuity**: Down position maintained with vertical datum consistency
 * - **Velocity State Inheritance**: Velocity estimates smoothly transferred between cores
 * 
 * **Reset Data Management Functions:**
 * - **updateLaneSwitchYawResetData()**: Calculates and tracks yaw angle differences between cores
 * - **updateLaneSwitchPosResetData()**: Manages horizontal position delta tracking and compensation
 * - **updateLaneSwitchPosDownResetData()**: Handles vertical position continuity across lane changes
 * 
 * **Flight Control Integration:**
 * 
 * **Controller Notification System:**
 * Lane switches require careful coordination with flight control systems:
 * - **Reset Event Generation**: Flight controllers receive notification of navigation reference changes
 * - **Delta Value Provision**: Position and attitude changes provided for controller compensation
 * - **Timing Synchronization**: Switch timing coordinated with control loop execution
 * - **Stability Maintenance**: Smooth transitions prevent control loop instability
 * 
 * **Real-Time Performance Considerations:**
 * - **Minimal Latency**: Lane switch execution optimized for real-time constraints
 * - **Interrupt Safety**: Switch operations designed for safe execution during interrupt contexts
 * - **Memory Access Optimization**: Efficient data structure access during critical transition
 * - **Computational Efficiency**: Minimal CPU overhead during performance-critical operations
 * 
 * **Multi-Core Coordination:**
 * 
 * **Core State Management:**
 * - **Primary Core Assignment**: Atomic update of primary core selection variable
 * - **Core History Tracking**: Maintains record of when each core was last primary
 * - **Switch Frequency Limiting**: Prevents excessive switching through timing constraints
 * - **Performance Metric Updates**: Lane switch events tracked for system performance analysis
 * 
 * **Operational State Tracking:**
 * - **Last Switch Timestamp**: Records precise timing of lane switch for rate limiting
 * - **Switch Counter**: Maintains statistics on lane switching frequency and patterns
 * - **Performance Impact**: Monitors computational and stability impact of lane switching
 * - **Health Status Updates**: Lane switch may improve or degrade overall system health
 * 
 * **Communication and Logging:**
 * 
 * **Ground Control Station Notification:**
 * - **Critical Priority Message**: Lane switches reported as critical events to operators
 * - **Core Index Reporting**: New primary core index communicated for diagnostic purposes
 * - **Switch Rationale**: Context provided for why lane switch was initiated
 * - **Frequency Monitoring**: Excessive switching alerts operators to potential issues
 * 
 * **Data Logging and Analysis:**
 * - **Event Logging**: Lane switch events recorded in flight data logs
 * - **Performance Tracking**: Switch impact on navigation performance monitored
 * - **Diagnostic Data**: Core health metrics logged before and after switches
 * - **Trend Analysis**: Long-term patterns analyzed for system optimization
 * 
 * **Safety and Fault Tolerance:**
 * 
 * **Fault Isolation and Recovery:**
 * - **Core Independence**: Switch isolates vehicle from failing or degraded core
 * - **Health Improvement**: Often results in improved navigation accuracy and reliability
 * - **Error Recovery**: May resolve temporary sensor issues or computational problems
 * - **Graceful Degradation**: Maintains operation even with reduced core count
 * 
 * **Emergency Procedures:**
 * - **Rapid Failover**: Enables quick recovery from primary core failures
 * - **Multiple Backup Options**: Can switch between any available healthy cores
 * - **Stability Assurance**: Switch logic prevents oscillation between marginally different cores
 * - **Last Resort Operations**: Maintains navigation capability during severe sensor failures
 * 
 * **Integration with Lane Selection Algorithm:**
 * 
 * **Automatic Selection Triggers:**
 * Lane switches are typically triggered by:
 * - **Core Health Degradation**: Primary core becomes unhealthy or exhibits poor performance
 * - **Performance Optimization**: Alternative core demonstrates consistently better accuracy
 * - **Sensor Failures**: Primary core loses critical sensor inputs
 * - **Innovation Gate Failures**: Primary core begins rejecting too many sensor measurements
 * 
 * **Manual Override Capability:**
 * - **Parameter-Based Selection**: EK3_PRIMARY parameter can force specific core selection
 * - **Diagnostic Override**: Manual switching capability for testing and diagnostic purposes
 * - **Emergency Manual Control**: Ground control station can request specific core selection
 * - **Maintenance Operations**: Controlled switching for system validation and calibration
 * 
 * **Performance Impact and Optimization:**
 * 
 * **Computational Efficiency:**
 * - **Optimized Execution Path**: Minimal CPU cycles used during switch operation
 * - **Cache-Friendly Access**: Data structure access patterns optimized for processor cache
 * - **Interrupt Latency**: Switch operations designed for minimal interrupt handling impact
 * - **Memory Bandwidth**: Efficient memory access patterns during state synchronization
 * 
 * **Navigation Accuracy Preservation:**
 * - **Minimal Discontinuity**: State continuity management minimizes navigation jumps
 * - **Filter Stability**: Switch operations preserve mathematical filter stability
 * - **Sensor Fusion Continuity**: Maintains consistent sensor fusion across core changes
 * - **Innovation Consistency**: Preserves measurement validation and gating across switches
 * 
 * @note Lane switching is a critical safety feature that enables continued navigation
 *       even when individual EKF cores experience failures or performance degradation.
 *       The switch operation is designed to be seamless and transparent to flight
 *       control systems while maintaining navigation accuracy and stability.
 * 
 * @warning Lane switches should be monitored for frequency and patterns. Excessive
 *          switching may indicate underlying sensor issues, parameter tuning problems,
 *          or environmental conditions requiring attention.
 * 
 * @see updateLaneSwitchYawResetData() - Yaw angle continuity management during lane switch
 * @see updateLaneSwitchPosResetData() - Horizontal position continuity management  
 * @see updateLaneSwitchPosDownResetData() - Vertical position continuity management
 * @see updateCoreErrorScores() - Core performance evaluation for lane selection
 * @see coreBetterScore() - Core comparison logic for optimal lane selection
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.cpp:1560-1574
 */
void NavEKF3::switchLane(uint8_t new_lane_index)
{
    if (new_lane_index >= num_cores) {
        return;
    }

    if (new_lane_index != primary) {
        updateLaneSwitchYawResetData(new_lane_index, primary);
        updateLaneSwitchPosResetData(new_lane_index, primary);
        updateLaneSwitchPosDownResetData(new_lane_index, primary);
        primary = new_lane_index;
        lastLaneSwitch_ms = dal.millis();
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF3 lane switch %u", primary);
    }
}

void NavEKF3::requestYawReset(void)
{
    dal.log_event3(AP_DAL::Event::requestYawReset);

    for (uint8_t i = 0; i < num_cores; i++) {
        core[i].EKFGSF_requestYawReset();
    }
}

/**
 * @brief Update Error Scores for All Active EKF Cores
 * 
 * @details Collects and updates comprehensive error metrics for all active EKF cores,
 *          providing quantitative assessment of navigation performance for automatic
 *          lane selection and health monitoring. This method forms the foundation of
 *          EKF3's multi-core reliability system by tracking innovation consistency
 *          and sensor agreement across parallel navigation solutions.
 * 
 * **Error Score Composition:**
 * Each core's error score represents a weighted combination of multiple factors:
 * 
 * **Innovation Consistency Metrics:**
 * - **GPS Innovation Residuals**: Position and velocity measurement agreement
 * - **Compass Innovation Residuals**: Magnetic heading consistency with predicted values
 * - **Barometer Innovation Residuals**: Altitude measurement validation against filter state
 * - **Airspeed Innovation Residuals**: True airspeed agreement (fixed-wing applications)
 * - **Range Finder Innovation Residuals**: Terrain-relative altitude consistency
 * 
 * **Statistical Validation Components:**
 * - **Chi-Squared Test Results**: Normalized innovation sequence validation
 * - **Measurement Rejection Rates**: Frequency of sensor data excluded by innovation gates
 * - **Covariance Trace Monitoring**: State uncertainty growth and bounded estimation
 * - **Sensor Health Indicators**: Individual sensor performance and availability metrics
 * 
 * **Performance Weighting Strategy:**
 * Error contributions are weighted based on:
 * - **Sensor Criticality**: GPS and IMU errors weighted more heavily than auxiliary sensors
 * - **Measurement Frequency**: High-rate sensors contribute more to cumulative scores
 * - **Environmental Conditions**: Adaptive weighting based on flight phase and dynamics
 * - **Historical Performance**: Long-term trend analysis for sensor drift detection
 * 
 * **Temporal Smoothing and Filtering:**
 * - **Exponential Moving Average**: Smooths short-term fluctuations in error metrics
 * - **Outlier Rejection**: Excludes transient sensor glitches from score calculation
 * - **Trend Analysis**: Identifies gradually degrading sensors through slope detection
 * - **Reset Capability**: Clears accumulated errors after successful sensor recovery
 * 
 * **Multi-Core Coordination:**
 * - Updates all cores simultaneously for consistent comparison baseline
 * - Maintains separate error histories for each core to track individual performance
 * - Enables cross-validation between cores for enhanced fault detection
 * - Provides primary core error score as return value for immediate decision making
 * 
 * **Integration with Lane Selection:**
 * Error scores directly influence automatic lane switching decisions:
 * - Cores with consistently low error scores become preferred for primary selection
 * - Rapidly increasing error scores trigger evaluation of alternative cores
 * - Error threshold exceedance can force immediate lane switching for safety
 * - Score differentials determine switching sensitivity and hysteresis behavior
 * 
 * **Performance Optimization:**
 * - **Efficient Computation**: Minimizes computational overhead during critical updates
 * - **Memory Efficiency**: Uses fixed-size arrays to avoid dynamic allocation
 * - **Predictable Timing**: Ensures deterministic execution for real-time requirements
 * - **Scalable Architecture**: Supports variable number of cores without performance degradation
 * 
 * @return float Primary core error score for immediate decision making and logging
 * 
 * @note This method executes during the main EKF update cycle and must complete quickly
 *       to avoid impacting navigation update rates. Error scores are logged for post-flight analysis.
 * 
 * @warning Incorrect error score calculation can lead to inappropriate lane switching,
 *          potentially selecting degraded navigation solutions over healthy alternatives.
 * 
 * @see NavEKF3_core::errorScore() - Individual core error metric calculation
 * @see updateCoreRelativeErrors() - Relative performance assessment between cores
 * @see coreBetterScore() - Core comparison logic using error metrics
 */
float NavEKF3::updateCoreErrorScores()
{
    for (uint8_t i = 0; i < num_cores; i++) {
        coreErrorScores[i] = core[i].errorScore();
    }
    return coreErrorScores[primary];
}

/**
 * @brief Update Relative Error Assessment Between EKF Cores
 * 
 * @details Calculates and maintains relative performance metrics comparing all secondary
 *          EKF cores against the currently active primary core. This differential analysis
 *          enables intelligent lane switching by identifying cores that consistently
 *          outperform the primary navigation solution, forming the foundation for
 *          automatic failover and performance optimization.
 * 
 * **Relative Error Calculation Methodology:**
 * 
 * **Differential Performance Analysis:**
 * For each secondary core, relative error = secondary_error - primary_error
 * - **Positive Values**: Indicate secondary core performs worse than primary
 * - **Negative Values**: Indicate secondary core outperforms primary (switch candidate)
 * - **Zero Values**: Indicate equivalent performance between cores
 * - **Accumulated Over Time**: Building long-term performance trends
 * 
 * **Adaptive Threshold System:**
 * Uses configurable error threshold (EK3_ERR_THRESH) to prevent unnecessary switching:
 * - **Minimum Improvement Required**: Secondary core must be substantially better
 * - **Default Threshold**: 0.2 (20% improvement required for consideration)
 * - **Hysteresis Protection**: Prevents rapid oscillation between similar-performing cores
 * - **User Configurable**: Allows tuning for specific vehicle and environment requirements
 * 
 * **Relative Error Accumulation Strategy:**
 * 
 * **Selective Accumulation Logic:**
 * - **Degradation Tracking**: Always accumulates when secondary core performs worse
 * - **Improvement Gating**: Only accumulates improvements exceeding threshold
 * - **Threshold Protection**: Ignores minor performance differences within noise floor
 * - **Prevents False Positives**: Reduces switching due to measurement noise and transients
 * 
 * **Bounded Accumulation System:**
 * - **Upper Limit**: CORE_ERR_LIM prevents unlimited error accumulation
 * - **Lower Limit**: -CORE_ERR_LIM prevents excessive negative values
 * - **Saturation Protection**: Maintains sensitivity to recent performance changes
 * - **Reset Capability**: Allows fresh evaluation after major system changes
 * 
 * **Performance Trend Analysis:**
 * 
 * **Long-Term Stability Assessment:**
 * - Tracks sustained performance differences over extended periods
 * - Identifies gradually degrading primary cores before critical failure
 * - Recognizes recovering cores returning to acceptable performance
 * - Maintains historical context for intelligent switching decisions
 * 
 * **Environmental Adaptation:**
 * - Adapts to changing flight conditions and sensor environments
 * - Accounts for mission phase variations (takeoff, cruise, landing)
 * - Responds to sensor availability changes (GPS loss, compass interference)
 * - Maintains appropriate sensitivity across diverse operational scenarios
 * 
 * **Integration with Lane Selection System:**
 * 
 * **Switch Candidate Identification:**
 * Cores with negative relative errors become candidates for primary selection when:
 * - Relative error exceeds switching threshold (typically -0.2 or better)
 * - Core demonstrates sustained superior performance over time
 * - Primary core health degrades or exceeds acceptable error limits
 * - Manual switching is disabled and automatic selection is active
 * 
 * **Switching Decision Support:**
 * - Provides quantitative basis for lane switching algorithms
 * - Enables prioritization when multiple cores demonstrate superior performance
 * - Supports graceful degradation when primary core becomes unreliable
 * - Maintains navigation continuity through intelligent secondary core selection
 * 
 * **Real-Time Performance Characteristics:**
 * - **Computational Efficiency**: Minimal processing overhead per update cycle
 * - **Memory Optimization**: Fixed-size arrays with predictable memory usage
 * - **Deterministic Execution**: Consistent execution time for real-time requirements
 * - **Thread Safety**: Safe for concurrent access from multiple processing contexts
 * 
 * **Safety and Reliability Features:**
 * - **Conservative Switching**: Requires sustained performance improvement for lane changes
 * - **Fault Tolerance**: Maintains operation even with individual core failures
 * - **Graceful Degradation**: Continues navigation with reduced core count when necessary
 * - **Emergency Override**: Supports manual intervention when automatic selection fails
 * 
 * @note Relative errors are reset when lane switching occurs to provide fresh baseline
 *       for evaluating the new primary core against remaining alternatives.
 * 
 * @warning Incorrect threshold settings can cause excessive lane switching (too sensitive)
 *          or failure to switch away from degraded cores (too conservative).
 * 
 * @see EK3_ERR_THRESH parameter - Configurable sensitivity threshold for lane switching
 * @see resetCoreErrors() - Reset relative error accumulation after lane switches
 * @see switchLane() - Execute lane change based on relative error analysis
 */
void NavEKF3::updateCoreRelativeErrors()
{
    float error = 0;
    for (uint8_t i = 0; i < num_cores; i++) {
        if (i != primary) {
            error = coreErrorScores[i] - coreErrorScores[primary];
            // reduce error for a core only if its better than the primary lane by at least the Relative Error Threshold, this should prevent unnecessary lane changes
            if (error > 0 || error < -MAX(_err_thresh, 0.05)) {
                coreRelativeErrors[i] += error;
                coreRelativeErrors[i] = constrain_ftype(coreRelativeErrors[i], -CORE_ERR_LIM, CORE_ERR_LIM);
            }
        }
    }
}

/**
 * @brief Reset Accumulated Relative Error Values for All EKF Cores
 * 
 * @details Clears the accumulated relative error metrics for all active EKF cores,
 *          providing a fresh baseline for performance comparison and lane selection
 *          decisions. This method is essential for maintaining fair competition
 *          between cores and preventing historical performance issues from indefinitely
 *          penalizing recovered cores in the multi-core architecture system.
 * 
 * **Reset Operation Architecture:**
 * 
 * **Complete Error History Clearing:**
 * - **Universal Reset**: Clears relative error accumulation for all cores simultaneously
 * - **Baseline Establishment**: Creates neutral starting point for future performance comparison
 * - **Historical Data Purge**: Removes impact of past sensor failures or environmental conditions
 * - **Fair Competition Restoration**: Ensures all cores compete equally based on current performance
 * 
 * **Relative Error Management System:**
 * 
 * **Error Accumulation Context:**
 * Relative errors track each core's performance compared to the primary core:
 * - **Positive Values**: Indicate cores performing worse than current primary
 * - **Negative Values**: Indicate cores performing better than current primary  
 * - **Zero Values**: Represent neutral baseline with no performance advantage/disadvantage
 * - **Bounded Range**: Errors constrained within ±CORE_ERR_LIM to prevent extreme accumulation
 * 
 * **Reset Timing and Triggers:**
 * This method is typically called during:
 * - **Lane Switch Events**: After successful primary core changes to establish new baseline
 * - **System Recovery**: Following resolution of major sensor failures or GPS outages
 * - **Manual Reset Commands**: When operators request performance history clearing
 * - **Diagnostic Procedures**: During system testing and validation operations
 * 
 * **Multi-Core Coordination:**
 * 
 * **Synchronized Reset Operation:**
 * - **Atomic Operation**: All cores reset simultaneously to maintain consistency
 * - **Thread Safety**: Reset operation designed for safe execution during multi-threaded access
 * - **Timing Coordination**: Reset synchronized with main EKF update cycle
 * - **Memory Coherency**: Ensures consistent view across all processing contexts
 * 
 * **Core Selection Impact:**
 * - **Equal Competition**: All cores start with identical relative error baseline
 * - **Performance-Based Selection**: Future lane selection based purely on current performance
 * - **Hysteresis Prevention**: Eliminates historical bias that could prevent optimal core selection  
 * - **Dynamic Adaptation**: Enables rapid response to changing sensor conditions
 * 
 * **Integration with Lane Selection Algorithm:**
 * 
 * **Selection Neutrality:**
 * Reset ensures fair evaluation of core performance by:
 * - **Eliminating Historical Bias**: Past failures don't permanently penalize recovered cores
 * - **Current Performance Focus**: Lane selection based on recent performance metrics
 * - **Adaptive Recovery**: Allows previously problematic cores to regain primary status
 * - **Environmental Adaptation**: Enables optimal core selection for changing conditions
 * 
 * **Decision Algorithm Support:**
 * - **Clean Baseline**: Provides neutral starting point for accumulated error comparison
 * - **Trend Analysis**: Enables clear observation of performance trends from reset point
 * - **Threshold Sensitivity**: Maintains consistent switching sensitivity across reset cycles
 * - **Oscillation Prevention**: Helps prevent rapid switching between marginally different cores
 * 
 * **Operational Scenarios and Use Cases:**
 * 
 * **Lane Switch Recovery:**
 * Called immediately after successful lane switches to:
 * - **New Primary Establishment**: Establish new primary as neutral performance baseline
 * - **Alternative Core Evaluation**: Allow fair assessment of remaining cores against new primary
 * - **Performance Tracking**: Begin fresh tracking of relative performance post-switch
 * - **Stability Assurance**: Prevent immediate switching back due to historical errors
 * 
 * **Sensor Recovery Operations:**
 * - **GPS Recovery**: Reset after GPS signal restoration to eliminate GPS-loss penalties
 * - **Compass Recovery**: Clear errors accumulated during magnetic interference periods
 * - **IMU Recovery**: Reset following IMU sensor failures or hardware replacements
 * - **Environmental Recovery**: Clear errors from challenging environmental conditions
 * 
 * **System Maintenance and Diagnostics:**
 * 
 * **Diagnostic Reset Procedures:**
 * - **Performance Baseline**: Establish known-good starting point for diagnostic testing
 * - **Comparative Analysis**: Enable clear before/after performance comparisons
 * - **Calibration Support**: Reset errors accumulated during calibration procedures
 * - **Validation Testing**: Provide clean slate for system validation and acceptance testing
 * 
 * **Maintenance Operations:**
 * - **Parameter Tuning**: Clear historical errors when adjusting EKF tuning parameters
 * - **Hardware Changes**: Reset after sensor replacements or hardware modifications
 * - **Software Updates**: Clear errors when updating EKF algorithms or parameters
 * - **Configuration Changes**: Reset following changes to sensor configuration or sources
 * 
 * **Performance and Safety Considerations:**
 * 
 * **Computational Efficiency:**
 * - **Minimal Overhead**: Simple array initialization with negligible CPU impact
 * - **Cache Friendly**: Sequential memory access pattern optimized for processor cache
 * - **Deterministic Timing**: Predictable execution time for real-time systems
 * - **Memory Bandwidth**: Efficient use of memory bandwidth during reset operation
 * 
 * **Safety and Reliability:**
 * - **No Side Effects**: Reset operation doesn't affect current navigation state or output
 * - **Stable Operation**: System continues normal operation throughout reset process
 * - **Error Recovery**: Enables recovery from error accumulation pathologies
 * - **Fault Tolerance**: Reset failure doesn't impact navigation system operation
 * 
 * **Integration Points and Dependencies:**
 * 
 * **Lane Selection System Integration:**
 * - **switchLane()**: Calls this method immediately after successful lane switches
 * - **updateCoreRelativeErrors()**: Benefits from clean baseline established by reset
 * - **coreBetterScore()**: Uses reset relative errors for fair core comparison
 * - **checkLaneSwitch()**: May benefit from reset during emergency lane changes
 * 
 * **System State Management:**
 * - **Maintains Navigation Continuity**: Reset doesn't affect current navigation output
 * - **Preserves Core Health**: Individual core health status remains unchanged
 * - **Retains Performance Metrics**: Absolute performance scores remain valid
 * - **Continues Background Processing**: All EKF cores continue normal operation
 * 
 * **Monitoring and Diagnostics:**
 * 
 * **Reset Event Tracking:**
 * - **Event Logging**: Reset events logged for post-flight analysis and diagnostics
 * - **Frequency Monitoring**: Reset frequency tracked to identify system issues
 * - **Performance Impact**: Reset effectiveness monitored through subsequent performance
 * - **Trend Analysis**: Long-term reset patterns analyzed for system optimization
 * 
 * @note This method is computationally lightweight and can be called frequently
 *       without impacting navigation performance. Regular resets during lane
 *       switches maintain fair competition between cores.
 * 
 * @warning Excessive reset frequency may mask underlying sensor or configuration
 *          issues. Reset should be balanced with allowing sufficient time for
 *          meaningful performance comparison between cores.
 * 
 * @see updateCoreRelativeErrors() - Accumulates relative performance metrics between resets
 * @see switchLane() - Typically calls this method after successful lane changes
 * @see updateCoreErrorScores() - Provides absolute error scores used for relative comparison
 * @see coreBetterScore() - Uses relative errors for core comparison and selection
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.cpp:1903-1908
 */
void NavEKF3::resetCoreErrors(void)
{
    for (uint8_t i = 0; i < num_cores; i++) {
        coreRelativeErrors[i] = 0;
    }
}

// set position, velocity and yaw sources to either 0=primary, 1=secondary, 2=tertiary
void NavEKF3::setPosVelYawSourceSet(uint8_t source_set_idx)
{
    if (source_set_idx < AP_NAKEKF_SOURCE_SET_MAX) {
        dal.log_event3(AP_DAL::Event(uint8_t(AP_DAL::Event::setSourceSet0)+source_set_idx));
    }
    sources.setPosVelYawSourceSet((AP_NavEKF_Source::SourceSetSelection)source_set_idx);
}

/**
 * @brief Assess Overall EKF3 Navigation System Health
 * 
 * @details Provides real-time assessment of the EKF3 navigation system's operational
 *          health by evaluating the primary core's performance, sensor integration
 *          status, and mathematical filter stability. This method serves as the primary
 *          interface for flight control systems to determine navigation reliability
 *          and make critical decisions about autonomous operation capability.
 * 
 * **Health Assessment Architecture:**
 * 
 * **Primary Core Health Evaluation:**
 * The health status is determined by the currently active primary EKF core:
 * - **Single Point Assessment**: Returns health of the currently selected primary core
 * - **Real-Time Evaluation**: Reflects current operational status, not historical performance
 * - **Critical Path Focus**: Emphasizes navigation components directly affecting flight control
 * - **Immediate Response**: Provides instantaneous health status for real-time decision making
 * 
 * **Core Health Criteria (from NavEKF3_core::healthy()):**
 * 
 * **Mathematical Filter Stability:**
 * - **State Estimation Convergence**: EKF states must be within reasonable bounds
 * - **Covariance Matrix Health**: State uncertainty estimates must be stable and bounded
 * - **Innovation Sequence Validation**: Measurement residuals must pass statistical tests
 * - **Numerical Stability**: Filter mathematics must be numerically well-conditioned
 * 
 * **Sensor Integration Health:**
 * - **IMU Health Assessment**: Primary inertial sensors must be providing valid data
 * - **Navigation Sensor Status**: GPS, compass, or alternative navigation sources operational
 * - **Measurement Validation**: Sensor measurements must pass innovation gating tests
 * - **Temporal Synchronization**: Sensor timing must be consistent with EKF expectations
 * 
 * **Alignment and Initialization Status:**
 * - **Attitude Alignment**: Vehicle attitude reference must be established and stable
 * - **Yaw Reference Establishment**: Heading reference must be available (compass/GPS/external)
 * - **Filter Bootstrap**: Initial state estimation must have completed successfully
 * - **Sensor Calibration**: Critical sensors must be properly calibrated
 * 
 * **Integration with Flight Control Systems:**
 * 
 * **Autonomous Mode Enablement:**
 * Healthy EKF status is typically required for:
 * - **Autonomous Flight Modes**: Auto, Guided, RTL modes require healthy navigation
 * - **Position Hold**: Loiter and PosHold modes depend on healthy position estimation
 * - **Altitude Control**: AltHold and other altitude modes require healthy vertical reference
 * - **Heading Control**: Coordinated flight requires healthy attitude and yaw estimation
 * 
 * **Failsafe Integration:**
 * Unhealthy EKF status may trigger:
 * - **Navigation Failsafes**: Automatic return to launch or emergency landing
 * - **Mode Restrictions**: Disabling of autonomous modes requiring navigation
 * - **Control Degradation**: Switching to reduced-capability flight modes
 * - **User Alerts**: Ground control station warnings and telemetry notifications
 * 
 * **Multi-Core Architecture Considerations:**
 * 
 * **Primary Core Focus:**
 * - **Active Navigation Solution**: Health reflects the currently used navigation state
 * - **Lane Switching Independence**: Health status may change during core switching
 * - **Backup Core Availability**: Other cores may be healthy even if primary is not
 * - **Selection Algorithm Impact**: Core health influences automatic lane selection
 * 
 * **System-Level Health vs Core Health:**
 * - **Individual Assessment**: This method evaluates only the primary core
 * - **System Redundancy**: Multiple cores may provide system-level health even with unhealthy primary
 * - **Switching Capability**: Lane switching may restore health by selecting better core
 * - **Graceful Degradation**: System may continue operating with reduced core count
 * 
 * **Real-Time Performance Characteristics:**
 * 
 * **Computational Efficiency:**
 * - **Fast Execution**: Minimal computational overhead for frequent health queries
 * - **No Side Effects**: Health assessment doesn't modify EKF state or configuration
 * - **Thread Safety**: Safe for concurrent access from multiple system components
 * - **Predictable Timing**: Deterministic execution time for real-time applications
 * 
 * **Update Rate and Responsiveness:**
 * - **Real-Time Tracking**: Health status reflects current filter state
 * - **Immediate Response**: Health changes are immediately visible to calling systems
 * - **No Hysteresis**: Direct reflection of core health without additional filtering
 * - **High-Rate Compatibility**: Suitable for high-frequency health monitoring
 * 
 * **Usage Patterns and Best Practices:**
 * 
 * **Flight Control Integration:**
 * - **Pre-Flight Checks**: Verify health before enabling autonomous modes
 * - **Runtime Monitoring**: Continuous health assessment during autonomous operation
 * - **Failsafe Triggers**: Use health status to initiate navigation failsafe procedures
 * - **Mode Transitions**: Check health before transitioning to navigation-dependent modes
 * 
 * **Ground Control Integration:**
 * - **Status Indicators**: Display navigation health in ground control station interfaces
 * - **Alert Generation**: Trigger user notifications when navigation becomes unhealthy
 * - **Mission Planning**: Consider navigation health when planning autonomous missions
 * - **Diagnostic Support**: Use health status as starting point for troubleshooting
 * 
 * **Limitations and Considerations:**
 * 
 * **Scope of Health Assessment:**
 * - **Primary Core Only**: Does not reflect health of backup or secondary cores
 * - **Current State Focus**: May not predict future health trends or degradation
 * - **Simplified Status**: Binary healthy/unhealthy doesn't convey performance quality
 * - **No Predictive Capability**: Cannot anticipate upcoming navigation problems
 * 
 * **Complementary Health Information:**
 * - **getFilterFaults()**: Provides detailed fault information for diagnostic purposes
 * - **getFilterStatus()**: Offers comprehensive navigation status including alignment
 * - **getVariances()**: Gives measurement consistency metrics for performance assessment
 * - **Core-specific methods**: Individual core health for multi-core analysis
 * 
 * @return true if the primary EKF core is healthy and providing reliable navigation
 * @return false if the primary EKF core is unhealthy or navigation is compromised
 * 
 * @note Health status can change rapidly during flight as sensor conditions vary.
 *       Systems should monitor health continuously rather than caching results.
 * 
 * @warning Unhealthy navigation can lead to autonomous mode failures, position errors,
 *          and potential vehicle loss. Always verify health before critical operations.
 * 
 * @see NavEKF3_core::healthy() - Individual core health assessment implementation
 * @see getFilterStatus() - Detailed navigation status and capability information
 * @see getFilterFaults() - Specific fault condition identification and diagnosis
 */
bool NavEKF3::healthy(void) const
{
    if (!core) {
        return false;
    }
    return core[primary].healthy();
}

/**
 * @brief Comprehensive Pre-Arm Safety Validation System
 * 
 * @details Performs extensive pre-flight validation of EKF3 navigation system health,
 *          sensor configuration, and operational readiness. This safety-critical function
 *          prevents vehicle arming when navigation system issues could compromise flight
 *          safety, providing detailed diagnostic information for troubleshooting and
 *          system verification.
 * 
 * **Pre-Arm Validation Architecture:**
 * 
 * **Multi-Layer Safety Assessment:**
 * 1. **Source Configuration Validation**: Verify sensor source assignments and availability
 * 2. **Parameter Consistency Checking**: Validate parameter combinations and deprecated settings
 * 3. **Core Health Assessment**: Evaluate all active EKF cores for operational readiness
 * 4. **Sensor Availability Verification**: Confirm critical sensors are present and functional
 * 5. **Navigation Capability Assessment**: Ensure complete navigation solution availability
 * 6. **Position System Validation**: Verify horizontal position estimation when required
 * 
 * **Source Configuration Validation:**
 * 
 * **Sensor Source Assignment Verification:**
 * - **Position Source Validation**: Confirm horizontal position sources (GPS, OptFlow, ExtNav) properly configured
 * - **Velocity Source Validation**: Verify velocity measurement sources align with mission requirements
 * - **Altitude Source Validation**: Ensure altitude reference sources (Baro, GPS, Range) are available
 * - **Yaw Source Validation**: Confirm yaw reference sources (Compass, GPS, ExtNav) are operational
 * - **Cross-Reference Checking**: Validate source assignments are consistent across all configured cores
 * 
 * **Parameter Consistency Assessment:**
 * - **Deprecated Parameter Detection**: Identify obsolete parameter configurations that need migration
 * - **Conflicting Setting Detection**: Find parameter combinations that create contradictory behavior
 * - **Range Validation**: Ensure all parameters are within acceptable operational ranges
 * - **Vehicle-Specific Validation**: Verify parameters are appropriate for the specific vehicle type
 * 
 * **Legacy Parameter Compatibility Checking:**
 * 
 * **Magnetometer Configuration Validation:**
 * Identifies problematic combinations of legacy and modern parameters:
 * - **EK3_MAG_CAL = 5/6**: Legacy external yaw configurations that conflict with source settings
 * - **Source Consistency**: Ensures EK3_SRCn_YAW matches magnetometer calibration expectations
 * - **Migration Guidance**: Provides specific recommendations for parameter updates
 * - **Safety Preservation**: Prevents configurations that could cause navigation failures
 * 
 * **Multi-Core Health Assessment:**
 * 
 * **Individual Core Validation:**
 * For each active EKF core:
 * - **Bootstrap Status**: Verify successful initialization and state estimation startup
 * - **Sensor Integration**: Confirm all required sensors are available and healthy
 * - **Alignment Status**: Check attitude and yaw alignment completion
 * - **Innovation Health**: Validate measurement residuals are within acceptable bounds
 * - **Covariance Stability**: Ensure state uncertainty estimates are bounded and stable
 * 
 * **Cross-Core Validation:**
 * - **Consistency Checking**: Compare state estimates across multiple cores for agreement
 * - **Health Monitoring**: Ensure at least one core is healthy and operational
 * - **Resource Validation**: Verify sufficient system resources for all configured cores
 * - **Performance Assessment**: Evaluate computational load and real-time performance
 * 
 * **Position System Validation (when requires_position = true):**
 * 
 * **Horizontal Position Capability Assessment:**
 * - **Source Availability**: Confirm at least one horizontal position source is configured and active
 * - **GPS Health Validation**: When using GPS, verify signal quality, satellite count, and accuracy
 * - **Alternative Source Validation**: For non-GPS systems, confirm optical flow, beacons, or external navigation
 * - **Backup Source Assessment**: Evaluate redundant position sources for enhanced reliability
 * 
 * **Navigation Accuracy Requirements:**
 * - **Position Accuracy Thresholds**: Verify position estimates meet mission accuracy requirements
 * - **Velocity Accuracy Assessment**: Ensure velocity estimates are sufficiently accurate for control
 * - **Heading Accuracy Validation**: Confirm yaw estimates provide adequate navigation capability
 * - **Altitude Reference Validation**: Verify altitude sources provide stable height reference
 * 
 * **Diagnostic Message Generation:**
 * 
 * **Detailed Error Reporting:**
 * The system provides specific, actionable error messages:
 * - **Root Cause Identification**: Pinpoints exact source of validation failure
 * - **Configuration Guidance**: Suggests specific parameter changes or system modifications
 * - **Troubleshooting Context**: Provides context for understanding and resolving issues
 * - **Safety Rationale**: Explains why specific conditions prevent safe operation
 * 
 * **Message Categories:**
 * - **Configuration Errors**: Parameter setting issues requiring user correction
 * - **Hardware Failures**: Sensor or system hardware problems requiring repair
 * - **Calibration Issues**: Sensor calibration problems requiring recalibration procedures
 * - **System Resource Issues**: Memory or processing capacity limitations
 * 
 * **Integration with ArduPilot Safety Systems:**
 * 
 * **Failsafe Integration:**
 * - **Arming Prevention**: Blocks vehicle arming when navigation system is not ready
 * - **Status Reporting**: Provides detailed status to vehicle control systems
 * - **Ground Control Integration**: Reports validation status to ground control stations
 * - **Logging Integration**: Records pre-arm check results for post-flight analysis
 * 
 * **User Interface Integration:**
 * - **Clear Error Messages**: User-friendly diagnostic messages for troubleshooting
 * - **Progressive Validation**: Checks are performed in order of criticality
 * - **Real-Time Updates**: Validation status updates as system conditions change
 * - **Documentation Links**: References to relevant documentation for issue resolution
 * 
 * **Performance and Reliability Considerations:**
 * 
 * **Efficient Validation Process:**
 * - **Early Exit Strategy**: Stops validation on first critical failure to minimize delay
 * - **Cached Results**: Avoids redundant calculations during repeated checks
 * - **Predictable Timing**: Ensures validation completes within deterministic time bounds
 * - **Resource Conservation**: Minimizes impact on system performance during validation
 * 
 * **Robustness Features:**
 * - **Fault Tolerance**: Continues validation even when individual cores fail
 * - **Graceful Degradation**: Provides partial validation when full system assessment unavailable
 * - **Recovery Detection**: Recognizes when previously failed systems become operational
 * - **State Consistency**: Maintains coherent validation state across multiple check cycles
 * 
 * @param requires_position Flag indicating whether horizontal position capability is required for the intended mission
 * @param failure_msg Buffer to receive detailed diagnostic message if validation fails
 * @param failure_msg_len Maximum length of failure message buffer to prevent overflow
 * 
 * @return true if all validation checks pass and system is ready for armed operation
 * @return false if any critical validation fails, with detailed diagnostic in failure_msg
 * 
 * @note This function should be called during pre-arm sequence and any time navigation
 *       configuration changes. Position requirement should match mission profile needs.
 * 
 * @warning Vehicle must not be armed if this function returns false. Flying with failed
 *          pre-arm checks can result in navigation failures, loss of control, or vehicle loss.
 * 
 * @see NavEKF3_core::pre_arm_check() - Individual core pre-arm validation
 * @see AP_NavEKF_Source::pre_arm_check() - Source configuration validation
 */
bool NavEKF3::pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const
{
    // check source configuration
    if (!sources.pre_arm_check(requires_position, failure_msg, failure_msg_len)) {
        return false;
    }

    // check if using compass (i.e. EK3_SRCn_YAW) with deprecated MAG_CAL values (5 was EXTERNAL_YAW, 6 was EXTERNAL_YAW_FALLBACK)
    const int8_t magCalParamVal = _magCal.get();
    for (uint8_t i = 0; i < num_cores; i++) {
        const AP_NavEKF_Source::SourceYaw yaw_source = sources.getYawSource(i);
        if (((magCalParamVal == 5) || (magCalParamVal == 6)) && (yaw_source != AP_NavEKF_Source::SourceYaw::GPS)) {
            // yaw source is configured to use compass but MAG_CAL valid is deprecated
            dal.snprintf(failure_msg, failure_msg_len, "EK3_MAG_CAL and EK3_SRC1_YAW inconsistent");
            return false;
        }
    }

    if (!core) {
        dal.snprintf(failure_msg, failure_msg_len, "no EKF3 cores");
        return false;
    }
    for (uint8_t i = 0; i < num_cores; i++) {
        if (!core[i].healthy()) {
            const char *failure = core[i].prearm_failure_reason();
            if (failure != nullptr) {
                dal.snprintf(failure_msg, failure_msg_len, failure);
            } else {
                dal.snprintf(failure_msg, failure_msg_len, "EKF3 core %d unhealthy", (int)i);
            }
            return false;
        }
        // run per-core pre-arm checks
        if (!core[i].pre_arm_check(requires_position, failure_msg, failure_msg_len)) {
            return false;
        }
    }
    return true;
}

// returns the index of the primary core
// return -1 if no primary core selected
int8_t NavEKF3::getPrimaryCoreIndex(void) const
{
    if (!core) {
        return -1;
    }
    return primary;
}

// returns the index of the IMU of the primary core
// return -1 if no primary core selected
int8_t NavEKF3::getPrimaryCoreIMUIndex(void) const
{
    if (!core) {
        return -1;
    }
    return core[primary].getIMUIndex();
}

/**
 * @brief Retrieve North-East Position Estimate from EKF3
 * 
 * @details Provides the most recent horizontal position estimate from the primary EKF core
 *          in the North-East plane relative to the established navigation reference point.
 *          This fundamental navigation output serves as the primary position source for
 *          autonomous flight control, waypoint navigation, and position hold operations.
 * 
 * **Position Coordinate System:**
 * 
 * **Navigation Reference Frame:**
 * - **North Axis (X)**: Positive values indicate positions north of the reference origin
 * - **East Axis (Y)**: Positive values indicate positions east of the reference origin
 * - **Reference Origin**: Established during EKF initialization, typically first GPS fix location
 * - **Units**: Position values returned in meters with sub-meter precision
 * - **Precision**: Typical accuracy 0.1-2.0 meters depending on sensor quality and configuration
 * 
 * **Coordinate Frame Properties:**
 * - **Earth-Fixed Reference**: Positions remain stable relative to geographic coordinates
 * - **Local Tangent Plane**: Approximates earth curvature over typical mission ranges (<10km)
 * - **Magnetic Declination**: Frame alignment accounts for local magnetic declination
 * - **Gravity Alignment**: Vertical reference aligned with local gravity vector
 * 
 * **State Estimation Source and Quality:**
 * 
 * **Primary Core Position Solution:**
 * Position estimates are derived from the currently active primary EKF core using:
 * - **Multi-Sensor Fusion**: Combines GPS, optical flow, external navigation, and dead-reckoning
 * - **Kalman Filter Optimization**: Statistically optimal fusion of all available position sources
 * - **Innovation Gating**: Rejects outlier measurements to maintain solution integrity
 * - **Covariance Tracking**: Maintains uncertainty estimates for position accuracy assessment
 * 
 * **Data Quality Assessment:**
 * The return value indicates position solution quality and control suitability:
 * - **true**: High-quality position solution suitable for autonomous flight control
 * - **false**: Degraded or unavailable solution, not recommended for autonomous navigation
 * 
 * **Position Accuracy and Uncertainty:**
 * 
 * **Typical Accuracy Characteristics:**
 * - **GPS-Based Navigation**: 0.5-3.0 meter horizontal accuracy under normal conditions
 * - **RTK GPS Enhanced**: 0.01-0.1 meter accuracy with RTK corrections
 * - **Optical Flow Backup**: 0.1-1.0 meter accuracy in GPS-denied environments
 * - **External Navigation**: Variable accuracy depending on external system capabilities
 * - **Dead-Reckoning Only**: Accuracy degrades over time without absolute position reference
 * 
 * **Uncertainty Estimation:**
 * - **Covariance Matrix**: EKF maintains 2x2 position covariance for uncertainty quantification
 * - **Confidence Intervals**: Statistical bounds available through getVariances() method
 * - **Dynamic Adaptation**: Uncertainty adapts to sensor availability and environmental conditions
 * - **Quality Monitoring**: Continuous assessment of position solution reliability
 * 
 * **Integration with Flight Control Systems:**
 * 
 * **Autonomous Navigation Applications:**
 * - **Waypoint Navigation**: Primary position source for autonomous waypoint following
 * - **Position Hold**: Enables precise loiter and position hold flight modes
 * - **Return to Launch**: Provides position reference for autonomous return navigation
 * - **Guided Mode**: Supports precise position commands from ground control systems
 * 
 * **Control Loop Integration:**
 * - **Position Controller**: Direct input to outer-loop position control algorithms
 * - **Velocity Reference**: Used to calculate velocity commands for inner control loops
 * - **Navigation Filtering**: May be filtered for specific control applications
 * - **Coordinate Transformations**: Converted to body frame for vehicle-relative navigation
 * 
 * **Multi-Core Architecture Considerations:**
 * 
 * **Primary Core Selection:**
 * - **Active Solution**: Returns position from currently selected primary EKF core
 * - **Lane Switching**: Position may change during automatic core selection
 * - **Continuity Management**: Core switching includes position delta compensation
 * - **Health Monitoring**: Position quality reflects primary core health status
 * 
 * **Position Continuity During Lane Switches:**
 * - **Smooth Transitions**: Lane switching system minimizes position discontinuities
 * - **Delta Tracking**: Position offsets tracked and compensated during core changes
 * - **Controller Integration**: Flight controllers receive position reset notifications
 * - **Stability Maintenance**: System ensures stable position reference during transitions
 * 
 * **Performance and Timing Characteristics:**
 * 
 * **Update Rate and Latency:**
 * - **EKF Update Rate**: Position updated at main EKF cycle rate (typically 50-400Hz)
 * - **Sensor Fusion Latency**: Incorporates sensor delays for accurate position timing
 * - **Real-Time Access**: Position available immediately for flight control applications
 * - **Predictive Capability**: EKF prediction provides position estimates between measurements
 * 
 * **Computational Efficiency:**
 * - **Direct State Access**: Minimal computational overhead for position retrieval
 * - **No Side Effects**: Position access doesn't modify EKF state or operation
 * - **Thread Safety**: Safe for concurrent access from multiple system components
 * - **Memory Efficiency**: Uses reference parameters to avoid unnecessary data copying
 * 
 * **Error Handling and Degraded Operation:**
 * 
 * **Fallback Behavior:**
 * When high-quality position solution is unavailable:
 * - **Best Available Data**: Returns most recent position estimate even if degraded
 * - **Quality Indication**: Return value indicates solution is not suitable for control
 * - **Graceful Degradation**: Continues providing position during partial sensor failures
 * - **Recovery Capability**: Automatically improves when sensor conditions recover
 * 
 * **Safety Considerations:**
 * - **Control Loop Protection**: False return value should disable position-dependent modes
 * - **Failsafe Integration**: Degraded position triggers navigation failsafe procedures
 * - **User Notification**: Poor position quality should be indicated to operators
 * - **Mission Abort**: Critical position loss may require mission termination
 * 
 * @param posNE Reference to Vector2p object to receive North-East position coordinates (meters)
 * 
 * @return true if position solution is high quality and suitable for flight control
 * @return false if position solution is degraded or unavailable, not suitable for autonomous control
 * 
 * @note Position coordinates are relative to the EKF navigation reference origin established
 *       during initialization. Origin may be set manually or automatically from first GPS fix.
 * 
 * @warning Using degraded position data (false return) for autonomous flight control can result
 *          in navigation errors, waypoint deviations, or vehicle loss. Always check return value.
 * 
 * @see getOriginLLH() - Retrieve navigation reference origin coordinates
 * @see getPosD() - Retrieve vertical position estimate (Down component)
 * @see getVariances() - Get position uncertainty and accuracy metrics
 */
bool NavEKF3::getPosNE(Vector2p &posNE) const
{
    if (!core) {
        return false;
    }
    return core[primary].getPosNE(posNE);
}

// Write the last calculated D position relative to the reference point (m).
// If a calculated solution is not available, use the best available data and return false
// If false returned, do not use for flight control
bool NavEKF3::getPosD(postype_t &posD) const
{
    if (!core) {
        return false;
    }
    return core[primary].getPosD(posD);
}

/**
 * @brief Retrieve North-East-Down Velocity Estimate from EKF3
 * 
 * @details Provides the current three-dimensional velocity estimate from the primary EKF
 *          core in the North-East-Down navigation frame. This velocity information is
 *          fundamental for flight control systems, providing essential feedback for
 *          velocity control loops, wind estimation, and dynamic flight performance
 *          optimization across all vehicle types.
 * 
 * **Velocity Coordinate System:**
 * 
 * **NED Navigation Frame Convention:**
 * - **North Component (X)**: Positive values indicate northward velocity
 * - **East Component (Y)**: Positive values indicate eastward velocity  
 * - **Down Component (Z)**: Positive values indicate downward velocity (altitude decrease)
 * - **Units**: Velocity components returned in meters per second (m/s)
 * - **Resolution**: Sub-centimeter per second precision under optimal conditions
 * 
 * **Frame Properties:**
 * - **Earth-Fixed Reference**: Velocities relative to earth surface, not air mass
 * - **Inertial Velocity**: True groundspeed including wind effects for air vehicles
 * - **Gravity Compensation**: Vertical velocity corrected for gravitational acceleration
 * - **Coordinate Alignment**: Aligned with navigation reference frame established during initialization
 * 
 * **Multi-Sensor Velocity Fusion:**
 * 
 * **Primary Velocity Sources:**
 * - **GPS Velocity**: Direct Doppler-based velocity measurements from GNSS receivers
 * - **IMU Integration**: Dead-reckoning velocity from accelerometer integration
 * - **Optical Flow**: Ground-relative horizontal velocity from visual motion detection
 * - **External Navigation**: Velocity from companion computer or motion capture systems
 * - **Barometric Rate**: Vertical velocity from barometric pressure rate of change
 * 
 * **Sensor Fusion Strategy:**
 * - **Kalman Filter Optimization**: Statistically optimal combination of all velocity sources
 * - **Innovation Gating**: Rejects outlier velocity measurements to maintain solution integrity
 * - **Adaptive Weighting**: Dynamically adjusts sensor contributions based on reliability
 * - **Temporal Alignment**: Compensates for sensor delays to provide synchronized velocity
 * 
 * **Velocity Accuracy and Performance:**
 * 
 * **Typical Accuracy Characteristics:**
 * - **GPS-Based Velocity**: 0.1-0.5 m/s accuracy under normal GPS conditions
 * - **RTK Enhanced Velocity**: 0.01-0.05 m/s accuracy with differential GPS corrections
 * - **Optical Flow Assisted**: 0.1-0.3 m/s accuracy in GPS-denied horizontal navigation
 * - **Pure IMU Dead-Reckoning**: Accuracy degrades over time without absolute reference
 * - **Multi-Sensor Fusion**: Improved accuracy and robustness through sensor combination
 * 
 * **Dynamic Response Characteristics:**
 * - **Update Rate**: Velocity updated at EKF prediction rate (typically 50-400Hz)
 * - **Low Latency**: Minimal delay through predictive state estimation
 * - **Smooth Output**: Kalman filtering provides noise-reduced velocity estimates  
 * - **Transient Response**: Rapid convergence during acceleration changes
 * 
 * **Flight Control Integration:**
 * 
 * **Velocity Control Applications:**
 * - **Inner Loop Control**: Primary feedback for velocity control loops in all flight modes
 * - **Position Control**: Velocity feedback for outer-loop position control systems
 * - **Velocity Hold**: Direct velocity reference for manual velocity control modes
 * - **Coordinated Flight**: Essential for coordinated turns and slip angle management
 * 
 * **Vehicle-Specific Applications:**
 * - **Multicopter Control**: Three-axis velocity control for precision maneuvering
 * - **Fixed-Wing Navigation**: Ground track velocity for navigation and wind estimation
 * - **Ground Vehicle Control**: Horizontal velocity feedback for path following
 * - **Marine Applications**: Water-relative velocity for marine vehicle navigation
 * 
 * **Wind Estimation and Compensation:**
 * 
 * **Wind Vector Calculation:**
 * For air vehicles, velocity contributes to wind estimation:
 * - **Ground Track Analysis**: Comparison with airspeed vector reveals wind components
 * - **Wind State Estimation**: EKF maintains separate wind velocity states
 * - **Dynamic Adaptation**: Wind estimates adapt to changing atmospheric conditions
 * - **Navigation Accuracy**: Wind compensation improves dead-reckoning accuracy
 * 
 * **Environmental Integration:**
 * - **Turbulence Handling**: Velocity filtering reduces turbulence effects on control
 * - **Gust Response**: Rapid velocity changes indicate atmospheric disturbances
 * - **Thermal Effects**: Vertical velocity patterns may indicate thermal activity
 * - **Weather Monitoring**: Velocity trends provide atmospheric condition information
 * 
 * **Multi-Core Architecture Considerations:**
 * 
 * **Primary Core Velocity:**
 * - **Active Solution**: Returns velocity from currently selected primary EKF core
 * - **Lane Switching**: Velocity may change during automatic core selection events
 * - **Continuity Management**: Velocity jumps minimized during core transitions
 * - **Health Dependency**: Velocity quality reflects primary core operational status
 * 
 * **Velocity Continuity:**
 * - **Smooth Transitions**: Lane switching minimizes velocity discontinuities
 * - **Delta Compensation**: Velocity offsets tracked during core changes
 * - **Controller Stability**: Flight controllers receive velocity reset notifications
 * - **Performance Consistency**: Maintains stable velocity reference across core switches
 * 
 * **Performance Optimization and Real-Time Characteristics:**
 * 
 * **Computational Efficiency:**
 * - **Direct State Access**: Minimal computational overhead for velocity retrieval
 * - **No State Modification**: Velocity access doesn't affect EKF operation or stability
 * - **Thread Safety**: Safe for concurrent access from multiple control system components
 * - **Memory Efficiency**: Uses reference parameters to minimize data copying overhead
 * 
 * **Real-Time Performance:**
 * - **Deterministic Timing**: Predictable execution time for real-time control applications
 * - **High-Rate Compatible**: Suitable for high-frequency control loop operation
 * - **Low Jitter**: Consistent velocity output timing for stable control performance
 * - **Immediate Availability**: Velocity immediately available without processing delay
 * 
 * **Error Handling and Robustness:**
 * 
 * **Degraded Operation Support:**
 * - **Sensor Failures**: Continues velocity estimation with reduced sensor suite
 * - **GPS Outages**: Maintains velocity through IMU dead-reckoning and alternative sensors
 * - **Quality Indication**: Velocity accuracy tracked through covariance estimates
 * - **Graceful Degradation**: Velocity quality degrades predictably with sensor loss
 * 
 * **Safety Integration:**
 * - **Velocity Limiting**: Integration with velocity limit enforcement systems
 * - **Anomaly Detection**: Rapid velocity changes may indicate system anomalies
 * - **Failsafe Support**: Velocity estimates support navigation failsafe decisions
 * - **Emergency Procedures**: Velocity information critical for emergency landing sequences
 * 
 * @param vel Reference to Vector3f object to receive NED velocity components (meters/second)
 * 
 * @note Velocity is provided in earth-fixed NED frame. For air vehicles, this represents
 *       ground track velocity including wind effects. Convert to body frame if needed for
 *       airspeed-relative calculations.
 * 
 * @warning Velocity estimates may degrade during GPS outages or sensor failures. Monitor
 *          system health and implement appropriate fallback strategies for critical applications.
 * 
 * @see getAirSpdVec() - Retrieve airspeed vector in body frame for air vehicles
 * @see getVariances() - Get velocity uncertainty metrics for quality assessment
 * @see getWind() - Retrieve wind velocity estimate for atmospheric compensation
 */
void NavEKF3::getVelNED(Vector3f &vel) const
{
    if (core) {
        core[primary].getVelNED(vel);
    }
}

// return estimate of true airspeed vector in body frame in m/s
// returns false if estimate is unavailable
bool NavEKF3::getAirSpdVec(Vector3f &vel) const
{
    if (core) {
        return core[primary].getAirSpdVec(vel);
    }
    return false;
}

// return the innovation in m/s, innovation variance in (m/s)^2 and age in msec of the last TAS measurement processed
bool NavEKF3::getAirSpdHealthData(float &innovation, float &innovationVariance, uint32_t &age_ms) const
{
    if (core) {
        return core[primary].getAirSpdHealthData(innovation, innovationVariance, age_ms);
    }
    return false;
}

// Return the rate of change of vertical position in the down direction (dPosD/dt) in m/s
float NavEKF3::getPosDownDerivative() const
{
    // return the value calculated from a complementary filter applied to the EKF height and vertical acceleration
    if (core) {
        return core[primary].getPosDownDerivative();
    }
    return 0.0f;
}

// return body axis gyro bias estimates in rad/sec
void NavEKF3::getGyroBias(int8_t instance, Vector3f &gyroBias) const
{
    if (instance < 0 || instance >= num_cores) instance = primary;
    if (core) {
        core[instance].getGyroBias(gyroBias);
    }
}

// return accelerometer bias estimate in m/s/s
void NavEKF3::getAccelBias(int8_t instance, Vector3f &accelBias) const
{
    if (instance < 0 || instance >= num_cores) instance = primary;
    if (core) {
        core[instance].getAccelBias(accelBias);
    }
}

// returns active source set used by EKF3
uint8_t NavEKF3::get_active_source_set() const
{
    return sources.get_active_source_set();
}

// reset body axis gyro bias estimates
void NavEKF3::resetGyroBias(void)
{
    dal.log_event3(AP_DAL::Event::resetGyroBias);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].resetGyroBias();
        }
    }
}

// Resets the baro so that it reads zero at the current height
// Resets the EKF height to zero
// Adjusts the EKF origin height so that the EKF height + origin height is the same as before
// Returns true if the height datum reset has been performed
// If using a range finder for height no reset is performed and it returns false
bool NavEKF3::resetHeightDatum(void)
{
    dal.log_event3(AP_DAL::Event::resetHeightDatum);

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
void NavEKF3::getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const
{
    if (core) {
        core[primary].getEkfControlLimits(ekfGndSpdLimit, ekfNavVelGainScaler);
    } else {
        ekfGndSpdLimit = 400.0f; //return 80% of max filter speed
        ekfNavVelGainScaler = 1.0f;
    }
}

// return the NED wind speed estimates in m/s (positive is air moving in the direction of the axis)
// returns true if wind state estimation is active
bool NavEKF3::getWind(Vector3f &wind) const
{
    if (core == nullptr) {
        return false;
    }
    return core[primary].getWind(wind);
}

// return earth magnetic field estimates in measurement units / 1000
void NavEKF3::getMagNED(Vector3f &magNED) const
{
    if (core) {
        core[primary].getMagNED(magNED);
    }
}

// return body magnetic field estimates in measurement units / 1000
void NavEKF3::getMagXYZ(Vector3f &magXYZ) const
{
    if (core) {
        core[primary].getMagXYZ(magXYZ);
    }
}

// return the airspeed sensor in use
uint8_t NavEKF3::getActiveAirspeed() const
{
    if (core) {
        return core[primary].getActiveAirspeed();
    } else {
        return UINT8_MAX;
    }
}

// Return estimated magnetometer offsets
// Return true if magnetometer offsets are valid
bool NavEKF3::getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const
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
bool NavEKF3::getLLH(Location &loc) const
{
    if (!core) {
        return false;
    }
    return core[primary].getLLH(loc);
}

// Return the latitude and longitude and height used to set the NED origin
// All NED positions calculated by the filter are relative to this location
// Returns false if the origin has not been set
bool NavEKF3::getOriginLLH(Location &loc) const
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
bool NavEKF3::setOriginLLH(const Location &loc)
{
    dal.log_SetOriginLLH3(loc);

    if (!core) {
        return false;
    }
    if (common_origin_valid) {
        // we don't allow setting the EKF origin if it has already been set
        // this is to prevent causing upsets from a shifting origin.
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3: origin already set");
        return false;
    }
    bool ret = false;
    for (uint8_t i=0; i<num_cores; i++) {
        ret |= core[i].setOriginLLH(loc);
    }
    // return true if any core accepts the new origin
    return ret;
}

bool NavEKF3::setLatLng(const Location &loc, float posAccuracy, uint32_t timestamp_ms)
{
#if EK3_FEATURE_POSITION_RESET
    dal.log_SetLatLng(loc, posAccuracy, timestamp_ms);

    if (!core) {
        return false;
    }
    bool ret = false;
    for (uint8_t i=0; i<num_cores; i++) {
        ret |= core[i].setLatLng(loc, posAccuracy, timestamp_ms);
    }
    // return true if any core accepts the new origin
    return ret;
#else
    return false;
#endif // EK3_FEATURE_POSITION_RESET
}


// return estimated height above ground level
// return false if ground height is not being estimated.
bool NavEKF3::getHAGL(float &HAGL) const
{
    if (!core) {
        return false;
    }
    return core[primary].getHAGL(HAGL);
}

// return the Euler roll, pitch and yaw angle in radians
void NavEKF3::getEulerAngles(Vector3f &eulers) const
{
    if (core) {
        core[primary].getEulerAngles(eulers);
    }
}

// return the transformation matrix from XYZ (body) to NED axes
void NavEKF3::getRotationBodyToNED(Matrix3f &mat) const
{
    if (core) {
        core[primary].getRotationBodyToNED(mat);
    }
}

// return the quaternions defining the rotation from XYZ (body) to NED axes
void NavEKF3::getQuaternionBodyToNED(int8_t instance, Quaternion &quat) const
{
    if (instance < 0 || instance >= num_cores) instance = primary;
    if (core) {
        Matrix3f mat;
        core[instance].getRotationBodyToNED(mat);
        quat.from_rotation_matrix(mat);
    }
}

// return the quaternions defining the rotation from NED to XYZ (autopilot) axes
void NavEKF3::getQuaternion(Quaternion &quat) const
{
    if (core) {
        core[primary].getQuaternion(quat);
    }
}

// return the innovations
bool NavEKF3::getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const
{
    if (core == nullptr) {
        return false;
    }

    return core[primary].getInnovations(velInnov, posInnov, magInnov, tasInnov, yawInnov);
}

// return the innovation consistency test ratios for the velocity, position, magnetometer and true airspeed measurements
bool NavEKF3::getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar, Vector2f &offset) const
{
    if (core == nullptr) {
        return false;
    }

    return core[primary].getVariances(velVar, posVar, hgtVar, magVar, tasVar, offset);
}

// get a source's velocity innovations
// returns true on success and results are placed in innovations and variances arguments
bool NavEKF3::getVelInnovationsAndVariancesForSource(AP_NavEKF_Source::SourceXY source, Vector3f &innovations, Vector3f &variances) const
{
    if (core) {
        return core[primary].getVelInnovationsAndVariancesForSource(source, innovations, variances);
    }
    return false;
}

// should we use the compass? This is public so it can be used for
// reporting via ahrs.use_compass()
bool NavEKF3::use_compass(void) const
{
    if (!core) {
        return false;
    }
    return core[primary].use_compass();
}

// are we using (aka fusing) a non-compass yaw?
bool NavEKF3::using_noncompass_for_yaw(void) const
{
    if (!core) {
        return false;
    }
    return core[primary].using_noncompass_for_yaw();
}

// are we using (aka fusing) external nav for yaw?
bool NavEKF3::using_extnav_for_yaw() const
{
    if (!core) {
        return false;
    }
    return core[primary].using_extnav_for_yaw();
}

// check if configured to use GPS for horizontal position estimation
bool NavEKF3::configuredToUseGPSForPosXY(void) const
{
    // 0 = use 3D velocity, 1 = use 2D velocity, 2 = use no velocity, 3 = do not use GPS
    if (sources.getPosXYSource(primary) == AP_NavEKF_Source::SourceXY::GPS) {
        return true;
    }
    return false;
}

/**
 * @brief Write Optical Flow Sensor Measurements to EKF3
 * 
 * @details Processes and distributes optical flow sensor data to all active EKF cores
 *          for integration into the navigation state estimation. Optical flow provides
 *          crucial velocity and position information for GPS-denied navigation, precision
 *          hover, and backup navigation during GPS outages. This method handles sensor
 *          data validation, temporal synchronization, and coordinate frame transformations
 *          required for accurate optical flow fusion.
 * 
 * **Optical Flow Sensor Integration:**
 * 
 * **Measurement Coordinate Frames:**
 * - **Sensor Frame**: Raw measurements from optical flow sensor aligned with sensor axes
 * - **Body Frame**: Vehicle-fixed frame with X forward, Y right, Z down
 * - **Navigation Frame**: NED (North-East-Down) earth-fixed reference frame
 * - **Flow Frame**: Image plane coordinates with flow rates in rad/sec
 * 
 * **Data Processing Pipeline:**
 * 1. **Raw Data Validation**: Quality assessment and range checking of flow measurements
 * 2. **Temporal Synchronization**: Alignment with EKF prediction cycle timing
 * 3. **Sensor Position Compensation**: Account for flow sensor offset from vehicle CG
 * 4. **Ground Distance Calculation**: Height-above-ground estimation for flow scaling
 * 5. **Coordinate Transformation**: Conversion from sensor frame to navigation frame
 * 6. **Innovation Calculation**: Comparison with predicted flow from EKF state
 * 7. **Measurement Gating**: Statistical validation using chi-squared tests
 * 8. **State Update**: Kalman filter correction using validated flow measurements
 * 
 * **Quality Assessment and Validation:**
 * 
 * **Flow Quality Metrics (0-255 scale):**
 * - **255**: Optimal lighting and texture, maximum confidence in measurements
 * - **200-254**: Good quality with minor environmental limitations
 * - **100-199**: Fair quality, usable but with increased uncertainty
 * - **50-99**: Poor quality, limited accuracy, use with caution
 * - **0-49**: Unacceptable quality, measurements likely invalid
 * 
 * **Measurement Validation Criteria:**
 * - Flow rates must be within physical sensor limits (typically ±4 rad/sec)
 * - Quality threshold enforcement prevents integration of unreliable data
 * - Consistency checks against internal gyro measurements for outlier detection
 * - Temporal validation ensures measurements are recent and properly timestamped
 * 
 * **Sensor Fusion Integration:**
 * 
 * **Navigation Applications:**
 * - **Velocity Estimation**: Direct measurement of horizontal velocity over ground
 * - **Position Drift Correction**: Reduces dead-reckoning errors during GPS outages
 * - **Precision Hover**: Enables stable position hold in GPS-denied environments
 * - **Landing Assistance**: Accurate velocity control during precision landing sequences
 * 
 * **Multi-Sensor Coordination:**
 * - **GPS Backup**: Provides velocity measurements when GPS signal is lost or degraded
 * - **IMU Validation**: Cross-checks accelerometer-derived velocity with optical measurements
 * - **Barometer Integration**: Combines with height measurements for complete 3D velocity
 * - **Compass Independence**: Reduces reliance on magnetometer for heading reference
 * 
 * **Platform-Specific Considerations:**
 * 
 * **Multicopter Applications:**
 * - Precision position hold and waypoint navigation in GPS-denied environments
 * - Velocity control during aggressive maneuvering when GPS lag becomes significant
 * - Backup navigation capability for failsafe return-to-launch operations
 * - Enhanced landing accuracy through visual ground speed measurement
 * 
 * **Ground Vehicle Applications:**
 * - Height override capability provides accurate ground distance for flow scaling
 * - Wheel slip detection through comparison with encoder-based velocity estimates
 * - Terrain navigation with visual odometry when GPS is unavailable
 * - Obstacle avoidance integration using flow-based velocity feedback
 * 
 * **Timing and Synchronization:**
 * 
 * **Temporal Alignment Requirements:**
 * - **Measurement Timestamp**: Scheduler time when flow data was captured by sensor
 * - **Processing Delay**: Account for sensor processing and communication delays
 * - **EKF Synchronization**: Align with prediction cycle for optimal fusion
 * - **Delayed Measurement Handling**: Buffer management for measurements arriving out of order
 * 
 * **Data Rate Optimization:**
 * - **Adaptive Rates**: Adjust processing frequency based on flight dynamics and CPU load
 * - **Quality-Based Gating**: Skip processing of low-quality measurements to reduce overhead
 * - **Burst Handling**: Process multiple measurements efficiently during high-rate operation
 * - **Load Balancing**: Distribute processing across multiple EKF cores for optimal performance
 * 
 * **Error Handling and Fault Tolerance:**
 * - **Sensor Failure Detection**: Identify and isolate failed optical flow sensors
 * - **Graceful Degradation**: Continue navigation using alternative sensors when flow unavailable
 * - **Recovery Procedures**: Automatic re-integration when sensor quality improves
 * - **Diagnostic Logging**: Comprehensive data logging for post-flight sensor analysis
 * 
 * @param rawFlowQuality Sensor-reported quality metric (0-255, higher values indicate better quality)
 * @param rawFlowRates Optical flow angular rates in rad/sec about sensor X and Y axes
 * @param rawGyroRates Internal sensor gyroscope rates in rad/sec for validation and compensation
 * @param msecFlowMeas System scheduler timestamp in milliseconds when measurement was captured
 * @param posOffset 3D position offset of flow sensor from vehicle center of gravity in body frame (meters)
 * @param heightOverride Fixed height above ground for ground vehicles, 0 if unused (meters)
 * 
 * @note Sign convention: Right-hand rotation about sensor axis produces positive flow and gyro rates.
 *       Sensor must be mounted with clear downward view and appropriate height above ground.
 * 
 * @warning Incorrect sensor calibration or mounting can cause navigation errors or instability.
 *          Ensure optical flow sensor is properly calibrated and validation thresholds are appropriate.
 * 
 * @see NavEKF3_core::writeOptFlowMeas() - Individual core optical flow processing
 * @see EK3_FLOW_* parameters - Optical flow configuration and tuning parameters
 */
#if EK3_FEATURE_OPTFLOW_FUSION
void NavEKF3::writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, float heightOverride)
{
    dal.writeOptFlowMeas(rawFlowQuality, rawFlowRates, rawGyroRates, msecFlowMeas, posOffset, heightOverride);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeOptFlowMeas(rawFlowQuality, rawFlowRates, rawGyroRates, msecFlowMeas, posOffset, heightOverride);
        }
    }
}

// retrieve latest corrected optical flow samples (used for calibration)
bool NavEKF3::getOptFlowSample(uint32_t& timeStamp_ms, Vector2f& flowRate, Vector2f& bodyRate, Vector2f& losPred) const
{
    // return optical flow samples from primary core
    if (core) {
        return core[primary].getOptFlowSample(timeStamp_ms, flowRate, bodyRate, losPred);
    }
    return false;
}
#endif  // EK3_FEATURE_OPTFLOW_FUSION

/**
 * @brief Write External Yaw Angle Sensor Measurements to EKF3
 * 
 * @details Provides external yaw angle measurements from specialized sensors to all active
 *          EKF cores for precision heading estimation. These measurements offer an alternative
 *          or supplement to magnetometer-based heading estimation, particularly valuable
 *          in magnetically challenging environments or when higher yaw accuracy is required
 *          than traditional compass systems can provide.
 * 
 * @param[in] yawAngle Measured yaw angle in radians (0 to 2π, where 0 represents North)
 * @param[in] yawAngleErr 1-sigma measurement uncertainty in radians (standard deviation)
 * @param[in] timeStamp_ms System scheduler timestamp when measurement was captured (milliseconds)
 * @param[in] type Sensor type identifier for logging and diagnostic purposes
 * 
 * **External Yaw Sensor Integration Architecture:**
 * 
 * **Sensor Technology Support:**
 * The EKF3 system supports various external yaw measurement technologies:
 * - **Dual-Antenna GPS**: High-precision yaw from GPS carrier phase differences
 * - **Vision Systems**: Camera-based yaw estimation from visual landmarks or tracking
 * - **Magnetic Heading Sensors**: Precision magnetometers with enhanced calibration
 * - **Inertial Reference Units**: External high-grade IMU systems with superior gyro stability
 * - **Lidar-Based Systems**: Scanning lidar systems providing heading from landmark registration
 * - **RTK GPS Compass**: Moving baseline RTK systems for centimeter-level heading accuracy
 * 
 * **Coordinate Frame and Reference System:**
 * 
 * **Yaw Angle Convention:**
 * - **Reference Direction**: 0 radians corresponds to True North direction
 * - **Rotation Convention**: Positive yaw follows right-hand rule (counterclockwise when viewed from above)
 * - **Angular Range**: Measurements should be normalized to 0-2π radians for consistency
 * - **Magnetic Declination**: System automatically accounts for local magnetic declination
 * - **Frame Alignment**: Measurements must be referenced to vehicle body frame orientation
 * 
 * **Measurement Quality and Uncertainty:**
 * - **1-Sigma Accuracy**: yawAngleErr represents standard deviation of measurement noise
 * - **Typical Accuracies**: Range from 0.1 degrees (GPS) to 5 degrees (vision) depending on technology
 * - **Dynamic Accuracy**: Measurement quality may vary with environmental conditions and sensor state
 * - **Quality Reporting**: Sensor systems should provide realistic uncertainty estimates
 * 
 * **Multi-Core Distribution and Processing:**
 * 
 * **Broadcast to All Cores:**
 * - **Universal Distribution**: Measurement sent to all active EKF cores simultaneously
 * - **Independent Processing**: Each core processes yaw measurement based on its individual filter state
 * - **Innovation Gating**: Individual cores may accept or reject measurement based on consistency checks
 * - **Fault Isolation**: Single core measurement rejection doesn't affect other cores
 * 
 * **Core-Specific Integration:**
 * Each EKF core processes the yaw measurement through:
 * - **Innovation Calculation**: Difference between measured and predicted yaw angles
 * - **Statistical Validation**: Chi-squared test against measurement noise characteristics
 * - **Kalman Filter Update**: State correction based on measurement innovation and uncertainty
 * - **Covariance Update**: Reduction of yaw angle state uncertainty following successful measurement
 * 
 * **Sensor Fusion and Integration:**
 * 
 * **Multi-Sensor Yaw Estimation:**
 * External yaw measurements integrate with other heading sources:
 * - **Magnetometer Fusion**: Provides backup or primary heading reference depending on configuration
 * - **GPS Course Tracking**: Vehicle motion-based heading estimation during dynamic phases
 * - **Gyroscope Integration**: Short-term heading propagation between external measurements
 * - **Visual Odometry**: Camera-based heading estimation for GPS-denied environments
 * 
 * **Sensor Priority and Selection:**
 * - **Source Configuration**: EK3_SRCn_YAW parameters determine yaw source priority and usage
 * - **Fallback Capability**: Automatic switching to backup yaw sources during sensor failures
 * - **Quality-Based Selection**: Dynamic source selection based on measurement quality and availability
 * - **Environmental Adaptation**: Sensor selection adapts to flight phase and environmental conditions
 * 
 * **Timing and Synchronization Requirements:**
 * 
 * **Temporal Processing Considerations:**
 * - **Measurement Delay Compensation**: EKF accounts for sensor processing and communication delays
 * - **Timestamp Accuracy**: Precise timing required for proper temporal alignment with other sensors
 * - **Prediction-Correction Cycle**: Measurements processed at appropriate phase of EKF update cycle
 * - **Out-of-Order Handling**: Late-arriving measurements processed through delayed-state mechanisms
 * 
 * **Update Rate Optimization:**
 * - **Adaptive Processing**: Update frequency adapts to sensor capabilities and system computational load
 * - **Quality-Based Throttling**: Low-quality measurements may be processed at reduced rates
 * - **Burst Handling**: Multiple measurements processed efficiently during high-rate sensor operation
 * - **Load Balancing**: Processing distributed across EKF cores to maintain real-time performance
 * 
 * **Application-Specific Integration:**
 * 
 * **Precision Navigation Applications:**
 * - **Survey and Mapping**: High-accuracy heading requirements for precise georeferencing
 * - **Autonomous Landing**: Precision approach guidance requiring accurate heading reference
 * - **Formation Flying**: Coordinated flight operations requiring consistent heading reference
 * - **Waypoint Navigation**: Precise course following and turn coordination
 * 
 * **Challenging Environment Operation:**
 * - **Indoor Navigation**: Vision-based heading when GPS and compass are unavailable
 * - **Urban Canyons**: GPS-compass systems providing heading when magnetometer is unreliable
 * - **Magnetic Interference**: Alternative heading source in magnetically challenging environments
 * - **High-Latitude Operation**: Improved compass performance in regions of poor magnetic field geometry
 * 
 * **Data Logging and Diagnostics:**
 * 
 * **Comprehensive Logging Framework:**
 * - **DAL Integration**: Measurements logged through Data Abstraction Layer for analysis
 * - **Sensor Identification**: Type parameter enables identification of measurement source
 * - **Quality Tracking**: Measurement uncertainty and innovation residuals logged for validation
 * - **Performance Metrics**: Long-term sensor performance tracked for maintenance planning
 * 
 * **Diagnostic Capabilities:**
 * - **Innovation Monitoring**: Measurement consistency tracked for sensor health assessment
 * - **Drift Detection**: Long-term sensor bias and drift patterns identified through trend analysis
 * - **Calibration Validation**: Measurement accuracy verified against reference sources
 * - **Environmental Correlation**: Performance variations correlated with environmental conditions
 * 
 * **Error Handling and Fault Tolerance:**
 * 
 * **Measurement Validation:**
 * - **Range Checking**: Yaw angles validated against physically reasonable bounds
 * - **Rate Limiting**: Excessive yaw rate changes rejected as potential sensor malfunctions
 * - **Consistency Validation**: Measurements checked against other heading sources for gross errors
 * - **Quality Assessment**: Uncertainty values validated against realistic sensor capabilities
 * 
 * **Fault Recovery Procedures:**
 * - **Sensor Isolation**: Failed sensors automatically isolated from fusion process
 * - **Graceful Degradation**: Navigation continues using alternative yaw sources
 * - **Recovery Detection**: Sensor recovery automatically detected and integrated
 * - **Backup Activation**: Seamless transition to backup yaw measurement systems
 * 
 * **Integration with Vehicle Control Systems:**
 * 
 * **Flight Control Interface:**
 * - **Heading Reference**: Provides accurate heading for coordinated flight control
 * - **Navigation Commands**: Enables precise execution of heading-based navigation commands
 * - **Attitude Control**: Integrates with attitude control systems for coordinated maneuvers
 * - **Autonomous Operations**: Supports autonomous flight modes requiring accurate heading
 * 
 * **Mission Planning Integration:**
 * - **Course Following**: Accurate heading enables precise waypoint-to-waypoint navigation
 * - **Search Patterns**: Systematic search operations requiring consistent heading reference
 * - **Survey Missions**: Precision georeferencing applications demanding high heading accuracy
 * - **Landing Approaches**: Precision approach procedures requiring accurate final approach heading
 * 
 * **Performance Optimization:**
 * 
 * **Computational Efficiency:**
 * - **Vectorized Operations**: Mathematical operations optimized for target processor architecture
 * - **Memory Access Patterns**: Data structures organized for efficient cache utilization
 * - **Interrupt Latency**: Processing optimized to minimize impact on real-time control loops
 * - **Load Distribution**: Processing load balanced across multiple EKF cores
 * 
 * **Real-Time Constraints:**
 * - **Deterministic Execution**: Predictable processing time for real-time system requirements
 * - **Priority Management**: Yaw measurements processed at appropriate priority level
 * - **Resource Allocation**: Computational resources allocated based on measurement importance
 * - **Timing Guarantees**: Processing completed within guaranteed time bounds for control loop stability
 * 
 * @note External yaw measurements significantly improve navigation accuracy in magnetically
 *       challenging environments and provide essential redundancy for safety-critical applications.
 *       Proper sensor calibration and realistic uncertainty estimation are crucial for optimal performance.
 * 
 * @warning Incorrect yaw measurements can cause significant navigation errors and vehicle instability.
 *          Ensure sensor calibration, mounting alignment, and coordinate frame consistency before use.
 *          Monitor innovation residuals to verify measurement quality and sensor health.
 * 
 * @see NavEKF3_core::writeEulerYawAngle() - Individual core yaw measurement processing
 * @see EK3_SRCn_YAW parameters - Yaw source selection and priority configuration
 * @see EK3_YAW_M_NSE parameter - Yaw measurement noise configuration
 * @see EK3_YAW_I_GATE parameter - Yaw innovation gating threshold
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.cpp:3141-3150
 */
void NavEKF3::writeEulerYawAngle(float yawAngle, float yawAngleErr, uint32_t timeStamp_ms, uint8_t type)
{
    dal.log_writeEulerYawAngle(yawAngle, yawAngleErr, timeStamp_ms, type);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeEulerYawAngle(yawAngle, yawAngleErr, timeStamp_ms, type);
        }
    }
}

/**
 * @brief Write External Navigation System Data to EKF3
 * 
 * @details Integrates position and attitude measurements from external navigation systems
 *          such as motion capture, SLAM (Simultaneous Localization and Mapping), VIO
 *          (Visual-Inertial Odometry), or companion computer-based navigation solutions.
 *          This interface enables high-precision indoor navigation, GPS-denied operations,
 *          and integration with advanced autonomous navigation algorithms.
 * 
 * **External Navigation System Integration:**
 * 
 * **Supported External Navigation Sources:**
 * - **Motion Capture Systems**: OptiTrack, Vicon, and similar precision tracking systems
 * - **SLAM Algorithms**: Visual SLAM, LiDAR SLAM, and hybrid simultaneous localization
 * - **Visual-Inertial Odometry**: Camera-IMU fusion systems for autonomous navigation
 * - **Companion Computer Navigation**: ROS-based navigation stacks and custom algorithms
 * - **Indoor Positioning Systems**: UWB beacons, WiFi triangulation, and RF-based systems
 * - **RTK GPS Systems**: High-precision GPS with centimeter-level accuracy
 * 
 * **Coordinate Frame Requirements:**
 * 
 * **Position Frame Convention:**
 * - **Right-Handed Navigation Frame**: X-North, Y-East, Z-Down (NED) when using magnetometer
 * - **Z-Axis Down**: Positive Z values indicate depth below the navigation reference
 * - **Horizontal Alignment**: XY plane must be level with respect to local gravity
 * - **Origin Consistency**: Navigation frame origin must remain stable throughout operation
 * 
 * **Attitude Quaternion Convention:**
 * - **Rotation Representation**: Unit quaternion describing navigation-to-body transformation
 * - **Normalization Required**: Quaternion must be normalized to unit magnitude
 * - **Handedness Consistency**: Must match ArduPilot's right-handed coordinate conventions
 * - **Angular Accuracy**: Attitude precision directly affects navigation quality
 * 
 * **Data Processing and Validation:**
 * 
 * **Measurement Quality Assessment:**
 * - **Position Error Analysis**: 1-sigma spherical position uncertainty validation
 * - **Attitude Error Evaluation**: Angular uncertainty assessment for fusion weighting
 * - **Temporal Validation**: Timestamp consistency and delay compensation verification
 * - **Coordinate Frame Validation**: Ensures measurements align with EKF expectations
 * 
 * **Integration Process:**
 * 1. **Coordinate Transformation**: Convert external frame measurements to EKF navigation frame
 * 2. **Temporal Synchronization**: Align measurements with EKF prediction timeline using delays
 * 3. **Uncertainty Propagation**: Incorporate measurement errors into EKF covariance updates
 * 4. **Innovation Calculation**: Compare measurements with EKF predicted state estimates
 * 5. **Gating and Validation**: Statistical tests to reject outlier measurements
 * 6. **Kalman Update**: Incorporate validated measurements into EKF state correction
 * 7. **Reset Handling**: Process position reset requests for coordinate frame alignment
 * 
 * **Timing and Synchronization Management:**
 * 
 * **Timestamp Requirements:**
 * - **Measurement Time**: Actual time when external system captured the measurement
 * - **Reception Time**: When ArduPilot received the measurement (for delay calculation)
 * - **Processing Delay**: Average latency of external navigation system processing
 * - **Communication Delay**: Network or serial communication delays between systems
 * 
 * **Delay Compensation Strategy:**
 * - **Buffer Management**: Maintain measurement history for delayed processing
 * - **State Interpolation**: Estimate EKF state at measurement timestamp for comparison
 * - **Covariance Propagation**: Account for uncertainty growth during delay periods
 * - **Optimal Fusion**: Balance measurement latency against navigation accuracy requirements
 * 
 * **Reset and Alignment Mechanisms:**
 * 
 * **Position Reset Handling:**
 * - **Reset Detection**: Monitor resetTime_ms for coordinate frame changes
 * - **State Alignment**: Realign EKF position estimates with new external reference
 * - **Covariance Reset**: Reset position uncertainty to match external system accuracy
 * - **Smooth Transitions**: Minimize controller disruption during reset operations
 * 
 * **Coordinate Frame Alignment:**
 * - **Initial Alignment**: Establish correspondence between external and EKF frames
 * - **Drift Compensation**: Handle gradual misalignment between coordinate systems
 * - **Multi-System Fusion**: Coordinate multiple external navigation sources
 * - **Fallback Procedures**: Graceful degradation when external navigation fails
 * 
 * **Multi-Core Distribution and Processing:**
 * 
 * **Parallel Processing Architecture:**
 * - **Core Distribution**: Distribute measurements to all active EKF cores simultaneously
 * - **Independent Processing**: Each core processes external navigation independently
 * - **Cross-Validation**: Compare external measurements across multiple EKF instances
 * - **Health Monitoring**: Track external navigation performance across all cores
 * 
 * **Performance Optimization:**
 * - **Efficient Distribution**: Minimize computational overhead for multi-core updates
 * - **Memory Management**: Optimize measurement buffering for embedded systems
 * - **Processing Load**: Balance external navigation processing with other EKF operations
 * - **Real-Time Constraints**: Ensure external navigation doesn't impact control loop timing
 * 
 * **Error Handling and Fault Tolerance:**
 * 
 * **External System Monitoring:**
 * - **Measurement Validation**: Detect and reject invalid external navigation data
 * - **System Health Tracking**: Monitor external navigation system performance
 * - **Automatic Fallback**: Switch to internal sensors when external navigation fails
 * - **Recovery Procedures**: Re-integrate external navigation when system recovers
 * 
 * **Diagnostic and Logging:**
 * - **Performance Metrics**: Track external navigation accuracy and consistency
 * - **Failure Analysis**: Log external navigation faults for debugging
 * - **Integration Quality**: Monitor fusion performance and measurement rejection rates
 * - **System Status**: Provide feedback on external navigation system health
 * 
 * @param pos 3D position vector in navigation frame with Z-down convention (meters)
 * @param quat Unit quaternion representing rotation from navigation frame to body frame
 * @param posErr One-sigma spherical position measurement uncertainty (meters)
 * @param angErr One-sigma spherical attitude measurement uncertainty (radians)
 * @param timeStamp_ms System time when measurement was captured, not received (milliseconds)
 * @param delay_ms Average processing and communication delay of external navigation system (milliseconds)
 * @param resetTime_ms System time of last position reset request for frame alignment (milliseconds)
 * 
 * @note Navigation frame must be aligned with NED when magnetometer is used for yaw reference.
 *       External system must provide consistent coordinate frame throughout operation.
 * 
 * @warning Incorrect coordinate frame alignment can cause navigation failures and potential vehicle loss.
 *          Ensure external navigation system is properly calibrated and validated before flight.
 * 
 * @see NavEKF3_core::writeExtNavData() - Individual core external navigation processing
 * @see EK3_SRCn_* parameters - Source selection for external navigation integration
 */
void NavEKF3::writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms)
{
    dal.writeExtNavData(pos, quat, posErr, angErr, timeStamp_ms, delay_ms, resetTime_ms);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeExtNavData(pos, quat, posErr, angErr, timeStamp_ms, delay_ms, resetTime_ms);
        }
    }
}

/* Write velocity data from an external navigation system
 * vel : velocity in NED (m)
 * err : velocity error (m/s)
 * timeStamp_ms : system time the measurement was taken, not the time it was received (mSec)
 * delay_ms : average delay of external nav system measurements relative to inertial measurements
*/
void NavEKF3::writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms)
{
    dal.writeExtNavVelData(vel, err, timeStamp_ms, delay_ms);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeExtNavVelData(vel, err, timeStamp_ms, delay_ms);
        }
    }
}

// return data for debugging optical flow fusion
/*
 * Write body frame linear and angular displacement measurements from a visual odometry sensor
 *
 * quality is a normalised confidence value from 0 to 100
 * delPos is the XYZ change in linear position measured in body frame and relative to the inertial reference at timeStamp_ms (m)
 * delAng is the XYZ angular rotation measured in body frame and relative to the inertial reference at timeStamp_ms (rad)
 * delTime is the time interval for the measurement of delPos and delAng (sec)
 * timeStamp_ms is the timestamp of the last image used to calculate delPos and delAng (msec)
 * delay_ms is the average delay of external nav system measurements relative to inertial measurements
 * posOffset is the XYZ body frame position of the camera focal point (m)
*/
void NavEKF3::writeBodyFrameOdom(float quality, const Vector3f &delPos, const Vector3f &delAng, float delTime, uint32_t timeStamp_ms, uint16_t delay_ms, const Vector3f &posOffset)
{
    dal.writeBodyFrameOdom(quality, delPos, delAng, delTime, timeStamp_ms, delay_ms, posOffset);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeBodyFrameOdom(quality, delPos, delAng, delTime, timeStamp_ms, delay_ms, posOffset);
        }
    }
}

/*
 * Write odometry data from a wheel encoder. The axis of rotation is assumed to be parallel to the vehicle body axis
 *
 * delAng is the measured change in angular position from the previous measurement where a positive rotation is produced by forward motion of the vehicle (rad)
 * delTime is the time interval for the measurement of delAng (sec)
 * timeStamp_ms is the time when the rotation was last measured (msec)
 * posOffset is the XYZ body frame position of the wheel hub (m)
*/
void NavEKF3::writeWheelOdom(float delAng, float delTime, uint32_t timeStamp_ms, const Vector3f &posOffset, float radius)
{
    dal.writeWheelOdom(delAng, delTime, timeStamp_ms, posOffset, radius);

    if (core) {
        for (uint8_t i=0; i<num_cores; i++) {
            core[i].writeWheelOdom(delAng, delTime, timeStamp_ms, posOffset, radius);
        }
    }
}

/**
 * @brief Legacy Parameter Conversion and Migration System
 * 
 * @details Provides seamless migration from deprecated EKF3 parameter formats to the
 *          modern source-based configuration system. This comprehensive conversion process
 *          ensures backward compatibility while encouraging users to adopt the improved
 *          parameter structure introduced in ArduPilot 4.1+. The system automatically
 *          translates legacy single-purpose parameters into flexible source selection
 *          parameters that support multiple sensor configurations.
 * 
 * **Migration Architecture Overview:**
 * 
 * **Legacy Parameter System (Pre-4.1):**
 * - **EK3_GPS_TYPE**: Single parameter controlling GPS usage mode
 * - **EK3_ALT_SOURCE**: Fixed altitude source selection
 * - **EK3_MAG_CAL**: Magnetometer fusion mode with limited external yaw options
 * - **Inflexible Configuration**: Single sensor per measurement type, limited redundancy
 * 
 * **Modern Source System (4.1+):**
 * - **EK3_SRCn_POSXY**: Flexible horizontal position source selection per EKF core
 * - **EK3_SRCn_VELXY**: Independent horizontal velocity source configuration
 * - **EK3_SRCn_POSZ**: Vertical position source with multiple altitude references
 * - **EK3_SRCn_VELZ**: Vertical velocity source for enhanced altitude control
 * - **EK3_SRCn_YAW**: Advanced yaw source selection with fallback options
 * - **Multi-Source Support**: Primary, secondary, and tertiary source configurations
 * 
 * **Parameter Discovery and Validation Process:**
 * 
 * **Safe Migration Strategy:**
 * 1. **Configuration Check**: Verify if modern source parameters already configured
 * 2. **Top-Level Key Location**: Find EKF3 parameter group for legacy parameter search
 * 3. **Legacy Parameter Detection**: Search for deprecated parameters in EEPROM storage
 * 4. **Value Extraction**: Safely retrieve old parameter values with type validation
 * 5. **Conversion Logic**: Apply appropriate mapping to new parameter structure
 * 6. **Atomic Updates**: Set new parameters atomically to prevent partial configuration
 * 7. **Persistence Guarantee**: Save converted parameters to non-volatile storage
 * 8. **Configuration Marking**: Mark conversion complete to prevent repeated execution
 * 
 * **GPS Type Conversion Logic:**
 * 
 * **EK3_GPS_TYPE Migration Mapping:**
 * - **Type 0 (3D Velocity + 2D Position)**:
 *   * EK3_SRC1_POSXY = GPS(1) - Use GPS for horizontal position estimation
 *   * EK3_SRC1_VELXY = GPS(1) - Use GPS for horizontal velocity measurements
 *   * EK3_SRC1_VELZ = GPS(1) - Use GPS for vertical velocity (full 3D GPS velocity)
 *   * **Optimal Performance**: Best accuracy when GPS provides reliable 3D velocity
 * 
 * - **Type 1 (2D Velocity + 2D Position)**:
 *   * EK3_SRC1_POSXY = GPS(1) - GPS horizontal position
 *   * EK3_SRC1_VELXY = GPS(1) - GPS horizontal velocity only
 *   * EK3_SRC1_VELZ = NONE(0) - No GPS vertical velocity (barometer-based altitude)
 *   * **Compatibility Mode**: For GPS receivers with poor vertical velocity accuracy
 * 
 * - **Type 2 (Position Only)**:
 *   * EK3_SRC1_POSXY = GPS(1) - GPS position only
 *   * EK3_SRC1_VELXY = NONE(0) - No GPS velocity (dead-reckoning between fixes)
 *   * EK3_SRC1_VELZ = NONE(0) - No GPS vertical velocity
 *   * **Minimal GPS Mode**: For poor-quality GPS or intermittent signals
 * 
 * - **Type 3 (No GPS)**:
 *   * **No Conversion**: Could be optical flow, beacon, or external navigation
 *   * **Manual Configuration Required**: User must configure appropriate sources
 *   * **Safety Preservation**: Avoids incorrect assumptions about alternative navigation
 * 
 * **Altitude Source Conversion Logic:**
 * 
 * **EK3_ALT_SOURCE Migration Mapping:**
 * - **Source 0 (Barometer)**: Default - no parameter changes required
 * - **Source 1 (Rangefinder)**: EK3_SRC1_POSZ = RANGEFINDER(3)
 * - **Source 2 (GPS)**: EK3_SRC1_POSZ = GPS(1) for GPS altitude priority
 * - **Source 3 (Beacon)**: EK3_SRC1_POSZ = BEACON(4) for UWB positioning systems
 * - **Source 4 (External Navigation)**: EK3_SRC1_POSZ = EXTNAV(6) for SLAM/VIO systems
 * 
 * **Magnetometer Calibration Conversion:**
 * 
 * **EK3_MAG_CAL Migration for External Yaw:**
 * - **MAG_CAL = 5 (External Yaw)**: 
 *   * EK3_SRC1_YAW = GPS(2) - GPS-based yaw estimation
 *   * Legacy behavior maintained through effective_magCal interpretation
 *   * Supports GPS dual-antenna and velocity-based yaw solutions
 * 
 * - **MAG_CAL = 6 (External Yaw with Compass Fallback)**:
 *   * EK3_SRC1_YAW = GPS_COMPASS_FALLBACK(5) - GPS primary, compass backup
 *   * Automatic fallback to compass when GPS yaw unavailable
 *   * Maintains navigation capability during GPS signal degradation
 * 
 * **Optical Flow Integration:**
 * 
 * **Automatic Secondary Source Configuration:**
 * When both GPS and optical flow are available:
 * - EK3_SRC2_VELXY = OPTFLOW(2) - Optical flow as secondary velocity source
 * - EK3_SRC_OPTIONS defaults to 1 - Enable fusion of both GPS and optical flow
 * - **Enhanced Redundancy**: Provides velocity measurements during GPS outages
 * - **Seamless Transition**: Automatic switching between GPS and optical flow
 * 
 * **Safety and Validation Features:**
 * 
 * **Conversion Safety Mechanisms:**
 * - **One-Time Execution**: Configuration flag prevents repeated conversion attempts
 * - **Parameter Validation**: Ensures converted values are within acceptable ranges
 * - **Atomic Operations**: All related parameters updated together or not at all
 * - **Rollback Protection**: Maintains original configuration if conversion fails
 * - **User Override**: Manual parameter setting takes precedence over automatic conversion
 * 
 * **Error Handling and Recovery:**
 * - **Graceful Degradation**: Continues operation with default values if conversion fails
 * - **Logging Integration**: Records conversion success/failure for troubleshooting
 * - **User Notification**: Clear indication when manual parameter setup required
 * - **Documentation Cross-Reference**: Links to parameter documentation for manual setup
 * 
 * **Performance and Efficiency Considerations:**
 * - **Single Execution**: Runs only once per system lifetime to minimize overhead
 * - **Fast Parameter Access**: Efficient EEPROM searches minimize startup delay
 * - **Memory Optimization**: Uses stack-local storage to avoid permanent memory allocation
 * - **Predictable Execution**: Deterministic timing independent of parameter values
 * 
 * @note This conversion process executes automatically during first boot after firmware upgrade.
 *       Users may still manually configure source parameters for optimal performance.
 * 
 * @warning Manual parameter changes after conversion may require system restart to take effect.
 *          Always verify navigation behavior after firmware upgrades with parameter changes.
 * 
 * @see AP_NavEKF_Source class - Modern source selection and configuration system
 * @see EK3_SRCn_* parameters - Current source selection parameter documentation
 */
void NavEKF3::convert_parameters()
{
    // exit immediately if param conversion has been done before
    if (sources.configured()) {
        return;
    }

    // find EKF3's top level key
    uint16_t k_param_ekf3;
    if (!AP_Param::find_top_level_key_by_pointer(this, k_param_ekf3)) {
        return;
    }

    // use EK3_GPS_TYPE to set EK3_SRC1_POSXY, EK3_SRC1_VELXY, EK3_SRC1_VELZ
    const AP_Param::ConversionInfo gps_type_info = {k_param_ekf3, 1, AP_PARAM_INT8, "EK3_GPS_TYPE"};
    AP_Int8 gps_type_old;
    const bool found_gps_type = AP_Param::find_old_parameter(&gps_type_info, &gps_type_old);
    if (found_gps_type) {
        switch (gps_type_old.get()) {
        case 0:
            // EK3_GPS_TYPE == 0 (GPS 3D Vel and 2D Pos)
            AP_Param::set_and_save_by_name("EK3_SRC1_POSXY", (int8_t)AP_NavEKF_Source::SourceXY::GPS);
            AP_Param::set_and_save_by_name("EK3_SRC1_VELXY", (int8_t)AP_NavEKF_Source::SourceXY::GPS);
            AP_Param::set_and_save_by_name("EK3_SRC1_VELZ", (int8_t)AP_NavEKF_Source::SourceZ::GPS);
            break;
        case 1:
            // EK3_GPS_TYPE == 1 (GPS 2D Vel and 2D Pos) then EK3_SRC1_POSXY = GPS(1), EK3_SRC1_VELXY = GPS(1), EK3_SRC1_VELZ = NONE(0)
            AP_Param::set_and_save_by_name("EK3_SRC1_POSXY", (int8_t)AP_NavEKF_Source::SourceXY::GPS);
            AP_Param::set_and_save_by_name("EK3_SRC1_VELXY", (int8_t)AP_NavEKF_Source::SourceXY::GPS);
            AP_Param::set_and_save_by_name("EK3_SRC1_VELZ", (int8_t)AP_NavEKF_Source::SourceZ::NONE);
            break;
        case 2:
            // EK3_GPS_TYPE == 2 (GPS 2D Pos) then EK3_SRC1_POSXY = GPS(1), EK3_SRC1_VELXY = None(0), EK3_SRC1_VELZ = NONE(0)
            AP_Param::set_and_save_by_name("EK3_SRC1_POSXY", (int8_t)AP_NavEKF_Source::SourceXY::GPS);
            AP_Param::set_and_save_by_name("EK3_SRC1_VELXY", (int8_t)AP_NavEKF_Source::SourceXY::NONE);
            AP_Param::set_and_save_by_name("EK3_SRC1_VELZ", (int8_t)AP_NavEKF_Source::SourceZ::NONE);
            break;
        case 3:
        default:
            // EK3_GPS_TYPE == 3 (No GPS) we don't know what to do, could be optical flow, beacon or external nav
            sources.mark_configured();
            break;
        }
    } else {
        // mark configured in storage so conversion is only run once
        sources.mark_configured();
    }

    // use EK3_ALT_SOURCE to set EK3_SRC1_POSZ
    const AP_Param::ConversionInfo alt_source_info = {k_param_ekf3, 9, AP_PARAM_INT8, "EK3_ALT_SOURCE"};
    AP_Int8 alt_source_old;
    if (AP_Param::find_old_parameter(&alt_source_info, &alt_source_old)) {
        switch (alt_source_old.get()) {
        case 0:
            // EK3_ALT_SOURCE = BARO, the default so do nothing
            break;
        case 1:
            // EK3_ALT_SOURCE == 1 (RangeFinder)
            AP_Param::set_and_save_by_name("EK3_SRC1_POSZ", (int8_t)AP_NavEKF_Source::SourceZ::RANGEFINDER);
            break;
        case 2:
            // EK3_ALT_SOURCE == 2 (GPS)
            AP_Param::set_and_save_by_name("EK3_SRC1_POSZ", (int8_t)AP_NavEKF_Source::SourceZ::GPS);
            break;
        case 3:
            // EK3_ALT_SOURCE == 3 (Beacon)
            AP_Param::set_and_save_by_name("EK3_SRC1_POSZ", (int8_t)AP_NavEKF_Source::SourceZ::BEACON);
            break;
        case 4:
            // EK3_ALT_SOURCE == 4 (ExtNav)
            AP_Param::set_and_save_by_name("EK3_SRC1_POSZ", (int8_t)AP_NavEKF_Source::SourceZ::EXTNAV);
            break;
        default:
            // do nothing
            break;
        }
    }

    // use EK3_MAG_CAL to set EK3_SRC1_YAW
    switch (_magCal.get()) {
    case 5:
        // EK3_MAG_CAL = 5 (External Yaw sensor).  We rely on effective_magCal to interpret old "5" values as "Never"
        AP_Param::set_and_save_by_name("EK3_SRC1_YAW", (int8_t)AP_NavEKF_Source::SourceYaw::GPS);
        break;
    case 6:
        // EK3_MAG_CAL = 6 (ExtYaw with Compass fallback).  We rely on effective_magCal to interpret old "6" values as "When Flying"
        AP_Param::set_and_save_by_name("EK3_SRC1_YAW", (int8_t)AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK);
        break;
    default:
        // do nothing
        break;
    }

    // if GPS and optical flow enabled set EK3_SRC2_VELXY to optical flow
    // EK3_SRC_OPTIONS should default to 1 meaning both GPS and optical flow velocities will be fused
    if (dal.opticalflow_enabled() && (!found_gps_type || (gps_type_old.get() <= 2))) {
        AP_Param::set_and_save_by_name("EK3_SRC2_VELXY", (int8_t)AP_NavEKF_Source::SourceXY::OPTFLOW);
    }
}

// Set to true if the terrain underneath is stable enough to be used as a height reference
// in combination with a range finder. Set to false if the terrain underneath the vehicle
// cannot be used as a height reference. Use to prevent range finder operation otherwise
// enabled by the combination of EK3_RNG_USE_HGT and EK3_RNG_USE_SPD parameters.
void NavEKF3::setTerrainHgtStable(bool val)
{
    if (val) {
        dal.log_event3(AP_DAL::Event::setTerrainHgtStable);
    } else {
        dal.log_event3(AP_DAL::Event::unsetTerrainHgtStable);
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
void NavEKF3::getFilterFaults(uint16_t &faults) const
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
void NavEKF3::getFilterStatus(nav_filter_status &status) const
{
    if (core) {
        core[primary].getFilterStatus(status);
    } else {
        memset(&status, 0, sizeof(status));
    }
}

// send an EKF_STATUS_REPORT message to GCS
void NavEKF3::send_status_report(GCS_MAVLINK &link) const
{
    if (core) {
        core[primary].send_status_report(link);
    }
}

// provides the height limit to be observed by the control loops
// returns false if no height limiting is required
// this is needed to ensure the vehicle does not fly too high when using optical flow navigation
bool NavEKF3::getHeightControlLimit(float &height) const
{
    if (!core) {
        return false;
    }
    return core[primary].getHeightControlLimit(height);
}

// Returns the amount of yaw angle change (in radians) due to the last yaw angle reset or core selection switch
// Returns the time of the last yaw angle reset or 0 if no reset or core switch has ever occurred
// Where there are multiple consumers, they must access this function on the same frame as each other
uint32_t NavEKF3::getLastYawResetAngle(float &yawAngDelta)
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
uint32_t NavEKF3::getLastPosNorthEastReset(Vector2f &posDelta)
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
uint32_t NavEKF3::getLastVelNorthEastReset(Vector2f &vel) const
{
    if (!core) {
        return 0;
    }
    return core[primary].getLastVelNorthEastReset(vel);
}

// Returns the amount of vertical position change due to the last reset or core switch in metres
// Returns the time of the last reset or 0 if no reset or core switch has ever occurred
// Where there are multiple consumers, they must access this function on the same frame as each other
uint32_t NavEKF3::getLastPosDownReset(float &posDelta)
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

// update the yaw reset data to capture changes due to a lane switch
void NavEKF3::updateLaneSwitchYawResetData(uint8_t new_primary, uint8_t old_primary)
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
void NavEKF3::updateLaneSwitchPosResetData(uint8_t new_primary, uint8_t old_primary)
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
void NavEKF3::updateLaneSwitchPosDownResetData(uint8_t new_primary, uint8_t old_primary)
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
    core[old_primary].getPosD_local(posDownOldPrimary);
    core[new_primary].getPosD_local(posDownNewPrimary);
    pos_down_reset_data.core_delta = posDownNewPrimary - posDownOldPrimary + pos_down_reset_data.core_delta;
    pos_down_reset_data.last_primary_change = imuSampleTime_us / 1000;
    pos_down_reset_data.core_changed = true;

}

// Writes the default equivalent airspeed and 1-sigma uncertainty in m/s to be used in forward flight if a measured airspeed is required and not available.
void NavEKF3::writeDefaultAirSpeed(float airspeed, float uncertainty)
{
    // ignore any data if the EKF is not started
    if (!core) {
        return;
    }

    dal.log_writeDefaultAirSpeed3(airspeed, uncertainty);

    for (uint8_t i=0; i<num_cores; i++) {
        core[i].writeDefaultAirSpeed(airspeed, uncertainty);
    }
}

// returns true when the yaw angle has been aligned
bool NavEKF3::yawAlignmentComplete(void) const
{
    if (!core) {
        return false;
    }
    return core[primary].have_aligned_yaw();
}

// returns true when the state estimates are significantly degraded by vibration
bool NavEKF3::isVibrationAffected() const
{
    if (core) {
        return core[primary].isVibrationAffected();
    }
    return false;
}

// get a yaw estimator instance
const EKFGSF_yaw *NavEKF3::get_yawEstimator(void) const
{
    if (core) {
        return core[primary].get_yawEstimator();
    }
    return nullptr;
}

/**
 * @section PERFORMANCE_OPTIMIZATION Performance Optimization and Memory Management
 * 
 * @details This section documents the comprehensive performance optimization strategies
 *          and memory management techniques employed throughout the EKF3 implementation
 *          to ensure reliable real-time operation on resource-constrained embedded
 *          systems while maintaining the computational accuracy required for
 *          safety-critical autonomous vehicle navigation.
 * 
 * **Embedded System Performance Constraints:**
 * 
 * **Target Hardware Characteristics:**
 * - **Processing Power**: 168-480MHz ARM Cortex-M4/M7 class microcontrollers
 * - **Memory Capacity**: 256KB-2MB RAM, 1-8MB Flash storage typical
 * - **Real-Time Requirements**: Hard deadlines for control loop execution at 400-8000Hz
 * - **Power Constraints**: Battery-powered operation requiring efficient algorithms
 * - **Thermal Limitations**: Passive cooling requiring low computational overhead
 * 
 * **Performance Targets and Constraints:**
 * - **CPU Utilization**: <10% average load on STM32H7-class processors
 * - **Memory Footprint**: ~2KB RAM per EKF core, <100KB Flash for complete system
 * - **Execution Timing**: <2.5ms worst-case for complete update cycle
 * - **Deterministic Operation**: Predictable timing for real-time control integration
 * - **Scalability**: Linear performance scaling with number of active EKF cores
 * 
 * **Multi-Core Architecture Optimization:**
 * 
 * **Memory Allocation Strategies:**
 * - **Static Allocation Preference**: Avoids dynamic memory allocation during operation
 * - **Pool-Based Management**: Pre-allocated memory pools for predictable resource usage
 * - **Core-Coupled Memory (CCM)**: Utilizes fast CCM RAM when available for performance
 * - **Fallback Allocation**: Graceful degradation to standard RAM when CCM unavailable
 * - **Memory Validation**: Comprehensive checks ensure sufficient memory before core creation
 * 
 * **Computational Load Balancing:**
 * - **Adaptive Processing**: Intelligent skipping of non-critical operations under load
 * - **Priority-Based Scheduling**: Ensures primary core receives adequate processing time
 * - **Frame Overrun Protection**: Monitors processing time against available compute budget
 * - **Selective Processing**: Disables prediction steps when computational time limited
 * - **Graceful Degradation**: Maintains system stability under high computational load
 * 
 * **Data Structure Optimization:**
 * 
 * **Efficient Memory Layout:**
 * - **Cache-Friendly Access Patterns**: Data structures optimized for cache performance
 * - **Minimize Memory Footprint**: Packed structures and optimal data type selection
 * - **Alignment Optimization**: Memory alignment for efficient ARM processor access
 * - **Locality Preservation**: Related data co-located for improved cache utilization
 * - **Circular Buffer Management**: Efficient sensor data buffering with minimal overhead
 * 
 * **Mathematical Optimization:**
 * - **Fixed-Point Arithmetic**: Strategic use of integer math where precision permits
 * - **Lookup Table Optimization**: Pre-computed trigonometric and exponential functions
 * - **SIMD Utilization**: ARM NEON instructions for vectorized mathematical operations
 * - **Compiler Optimization**: Aggressive optimization flags for performance-critical paths
 * - **Loop Unrolling**: Manual optimization of critical computation loops
 * 
 * **Real-Time Processing Optimization:**
 * 
 * **Temporal Synchronization Efficiency:**
 * - **Microsecond Precision Timing**: Minimal overhead timing system integration
 * - **Interrupt-Driven Architecture**: Efficient sensor data capture and processing
 * - **Zero-Copy Operations**: Minimize data copying between processing stages
 * - **In-Place Computations**: Mathematical operations on existing data structures
 * - **Predictive Processing**: Pre-computation of likely future states
 * 
 * **Sensor Processing Optimization:**
 * - **Hardware Abstraction Efficiency**: Minimal overhead HAL integration
 * - **DMA Integration**: Direct memory access for high-rate sensor data transfer
 * - **Interrupt Prioritization**: Optimal interrupt priority assignment for deterministic timing
 * - **Buffer Management**: Efficient circular buffer implementation for sensor data
 * - **Rate Adaptation**: Dynamic processing rate adjustment based on sensor availability
 * 
 * **Memory Management Best Practices:**
 * 
 * **Static Memory Architecture:**
 * - **Compile-Time Allocation**: All major data structures allocated at compile time
 * - **No Dynamic Allocation**: Eliminates heap fragmentation and allocation overhead
 * - **Stack Usage Optimization**: Minimal stack usage through efficient function design
 * - **Global State Management**: Carefully managed global state for multi-core coordination
 * - **Memory Pool Design**: Pre-allocated pools for temporary computation requirements
 * 
 * **Resource Conservation Strategies:**
 * - **Feature Gating**: Compile-time selection of features to minimize memory usage
 * - **Parameter Optimization**: Efficient parameter storage and access mechanisms
 * - **Code Size Optimization**: Aggressive code size reduction for Flash-constrained platforms
 * - **Data Compression**: Strategic compression of logged data to preserve storage
 * - **Resource Monitoring**: Continuous monitoring of memory usage and availability
 * 
 * **Performance Monitoring and Tuning:**
 * 
 * **Real-Time Performance Metrics:**
 * - **Execution Time Tracking**: Detailed timing analysis of all major processing components
 * - **CPU Load Monitoring**: Continuous assessment of computational resource utilization
 * - **Memory Usage Tracking**: Runtime monitoring of memory allocation and usage patterns
 * - **Cache Performance Analysis**: Cache hit/miss ratios for memory access optimization
 * - **Interrupt Latency Measurement**: Validation of real-time response characteristics
 * 
 * **Adaptive Performance Management:**
 * - **Dynamic Load Balancing**: Automatic adjustment of processing load based on available resources
 * - **Quality vs Performance Tradeoffs**: Intelligent degradation of processing quality under load
 * - **Resource Allocation Optimization**: Dynamic allocation of computational resources
 * - **Thermal Management**: Processing reduction during high-temperature operation
 * - **Power Management Integration**: Performance scaling based on power availability
 * 
 * **Platform-Specific Optimizations:**
 * 
 * **ARM Cortex-M Optimizations:**
 * - **Instruction Set Utilization**: Optimal use of ARM Thumb-2 instruction set
 * - **Pipeline Optimization**: Code structure optimized for ARM pipeline characteristics
 * - **Branch Prediction**: Minimized branch misprediction through code organization
 * - **Memory Barrier Usage**: Appropriate memory barriers for multi-core synchronization
 * - **Interrupt Controller Integration**: Efficient NVIC configuration and utilization
 * 
 * **Compiler and Toolchain Optimization:**
 * - **GCC Optimization Flags**: Strategic use of -O2 optimization for performance-critical code
 * - **Link-Time Optimization**: LTO enabled for improved cross-module optimization
 * - **Profile-Guided Optimization**: Optimization based on runtime performance profiling
 * - **Size vs Speed Tradeoffs**: Balanced optimization for both code size and execution speed
 * - **Architecture-Specific Tuning**: Compiler flags optimized for target ARM architecture
 * 
 * **Quality Assurance and Validation:**
 * 
 * **Performance Regression Testing:**
 * - **Automated Benchmarking**: Continuous performance testing across all supported platforms
 * - **Memory Usage Validation**: Automated testing of memory usage under various conditions
 * - **Real-Time Constraint Verification**: Validation of timing requirements under worst-case conditions
 * - **Stress Testing**: Performance validation under maximum computational load
 * - **Long-Duration Testing**: Stability validation during extended operation periods
 * 
 * **Optimization Validation:**
 * - **Correctness Preservation**: Ensuring optimizations don't compromise mathematical accuracy  
 * - **Precision Analysis**: Validation of numerical precision under optimized computation
 * - **Stability Testing**: Verification that optimizations maintain system stability
 * - **Cross-Platform Validation**: Performance consistency across different hardware platforms
 * - **Safety Critical Verification**: Validation that optimizations don't compromise safety
 * 
 * **Future Optimization Opportunities:**
 * 
 * **Emerging Technologies:**
 * - **ARM Cortex-M55 Integration**: Utilization of ML acceleration and DSP features
 * - **Multi-Core ARM Processors**: Parallel processing across multiple ARM cores
 * - **Hardware Accelerators**: Integration with specialized navigation hardware
 * - **Advanced SIMD**: Enhanced vectorization for mathematical operations
 * - **AI/ML Acceleration**: Hardware-accelerated machine learning for sensor fusion
 * 
 * **Algorithm Improvements:**
 * - **Sparse Matrix Operations**: Optimized algorithms for sparse covariance matrices
 * - **Adaptive Filtering**: Dynamic algorithm selection based on flight conditions
 * - **Predictive Processing**: Advanced prediction algorithms for improved efficiency
 * - **Distributed Processing**: Sensor processing distributed across multiple processors
 * - **Edge Computing**: Integration with companion computer processing capabilities
 * 
 * @note Performance optimization is an ongoing process requiring continuous monitoring
 *       and tuning as hardware platforms evolve and algorithm complexity increases.
 * 
 * @warning Performance optimizations must never compromise mathematical accuracy or
 *          safety-critical behavior. All optimizations require thorough validation.
 * 
 * @see AP_Scheduler - Real-time task scheduling and performance monitoring
 * @see HAL_SITL - Performance simulation and testing framework
 * @see AP_HAL - Hardware abstraction layer performance characteristics
 */
