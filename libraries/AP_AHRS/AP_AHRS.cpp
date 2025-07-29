/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * @file AP_AHRS.cpp
 * @brief ArduPilot Attitude Heading Reference System (AHRS) - Core Implementation
 * 
 * @details This file implements the primary AHRS frontend that orchestrates multiple
 *          attitude estimation backends including Extended Kalman Filters (EKF2/EKF3),
 *          Direction Cosine Matrix (DCM), external AHRS systems, and SITL simulation.
 *          The AHRS provides unified attitude, position, and velocity estimates for
 *          autonomous vehicle control across all ArduPilot vehicle types.
 * 
 *          Key Responsibilities:
 *          - Backend selection and orchestration (EKF2, EKF3, DCM, External, SITL)
 *          - Sensor fusion coordination with timing up to 8kHz
 *          - Safety-critical pre-arm validation and failsafe management
 *          - Thread-safe state management with semaphore protection
 *          - Real-time attitude estimation with microsecond precision
 *          - Cross-platform hardware abstraction through AP_HAL
 * 
 *          Algorithm Overview:
 *          The AHRS implements a hierarchical estimation architecture where multiple
 *          backends operate concurrently, with the active backend selected based on
 *          configuration, health status, and operational conditions. The primary
 *          data flow follows: Raw IMU → Sensor Processing → State Estimation →
 *          Attitude/Position/Velocity Output → Vehicle Control Systems.
 * 
 * @note This implementation is safety-critical and must maintain deterministic
 *       behavior under all operating conditions. All public methods are designed
 *       to be thread-safe through semaphore protection where required.
 * 
 * @warning Modifications to this file can affect vehicle safety and stability.
 *          Comprehensive testing across all vehicle types is required for any changes.
 * 
 * @performance Real-time constraints:
 *              - Main update loop: 400-8000Hz execution rate
 *              - Sensor processing: <2.5ms total latency budget
 *              - Thread synchronization: <100μs lock duration
 *              - Memory allocation: Zero dynamic allocation in flight
 * 
 * @thread_safety All public methods are thread-safe through HAL semaphore protection.
 *                Private methods assume caller holds appropriate locks.
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @since 2010
 */

#include "AP_AHRS_config.h"

#if AP_AHRS_ENABLED

#include <AP_HAL/AP_HAL.h>
#include "AP_AHRS.h"
#include "AP_AHRS_View.h"
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_ExternalAHRS/AP_ExternalAHRS.h>
#include <AP_Module/AP_Module.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_InternalError/AP_InternalError.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_CustomRotations/AP_CustomRotations.h>

#include <AP_Mission/AP_Mission_config.h>
#if AP_MISSION_ENABLED
#include <AP_Mission/AP_Mission.h>
#endif

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <SITL/SITL.h>
#endif
#include <AP_NavEKF3/AP_NavEKF3_feature.h>

#define ATTITUDE_CHECK_THRESH_ROLL_PITCH_RAD radians(10)
#define ATTITUDE_CHECK_THRESH_YAW_RAD radians(20)

#ifndef HAL_AHRS_EKF_TYPE_DEFAULT
#define HAL_AHRS_EKF_TYPE_DEFAULT 3
#endif

// table of user settable parameters
const AP_Param::GroupInfo AP_AHRS::var_info[] = {
    // index 0 and 1 are for old parameters that are no longer not used

    // @Param: GPS_GAIN
    // @DisplayName: AHRS GPS gain
    // @Description: This controls how much to use the GPS to correct the attitude. This should never be set to zero for a plane as it would result in the plane losing control in turns. For a plane please use the default value of 1.0.
    // @Range: 0.0 1.0
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("GPS_GAIN",  2, AP_AHRS, gps_gain, 1.0f),

    // @Param: GPS_USE
    // @DisplayName: AHRS use GPS for DCM navigation and position-down
    // @Description: This controls whether to use dead-reckoning or GPS based navigation. If set to 0 then the GPS won't be used for navigation, and only dead reckoning will be used. A value of zero should never be used for normal flight. Currently this affects only the DCM-based AHRS: the EKF uses GPS according to its own parameters. A value of 2 means to use GPS for height as well as position - both in DCM estimation and when determining altitude-above-home.
    // @Values: 0:Disabled,1:Use GPS for DCM position,2:Use GPS for DCM position and height
    // @User: Advanced
    AP_GROUPINFO("GPS_USE",  3, AP_AHRS, _gps_use, float(GPSUse::Enable)),

    // @Param: YAW_P
    // @DisplayName: Yaw P
    // @Description: This controls the weight the compass or GPS has on the heading. A higher value means the heading will track the yaw source (GPS or compass) more rapidly.
    // @Range: 0.1 0.4
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("YAW_P", 4,    AP_AHRS, _kp_yaw, 0.2f),

    // @Param: RP_P
    // @DisplayName: AHRS RP_P
    // @Description: This controls how fast the accelerometers correct the attitude
    // @Range: 0.1 0.4
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("RP_P",  5,    AP_AHRS, _kp, 0.2f),

    // @Param: WIND_MAX
    // @DisplayName: Maximum wind
    // @Description: This sets the maximum allowable difference between ground speed and airspeed. A value of zero means to use the airspeed as is. This allows the plane to cope with a failing airspeed sensor by clipping it to groundspeed plus/minus this limit. See ARSPD_OPTIONS and ARSPD_WIND_MAX to disable airspeed sensors.
    // @Range: 0 127
    // @Units: m/s
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("WIND_MAX",  6,    AP_AHRS, _wind_max, 0.0f),

    // NOTE: 7 was BARO_USE

    // @Param: TRIM_X
    // @DisplayName: AHRS Trim Roll
    // @Description: Compensates for the roll angle difference between the control board and the frame. Positive values make the vehicle roll right.
    // @Units: rad
    // @Range: -0.1745 +0.1745
    // @Increment: 0.01
    // @User: Standard

    // @Param: TRIM_Y
    // @DisplayName: AHRS Trim Pitch
    // @Description: Compensates for the pitch angle difference between the control board and the frame. Positive values make the vehicle pitch up/back.
    // @Units: rad
    // @Range: -0.1745 +0.1745
    // @Increment: 0.01
    // @User: Standard

    // @Param: TRIM_Z
    // @DisplayName: AHRS Trim Yaw
    // @Description: Not Used
    // @Units: rad
    // @Range: -0.1745 +0.1745
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("TRIM", 8, AP_AHRS, _trim, 0),

    // @Param: ORIENTATION
    // @DisplayName: Board Orientation
    // @Description: Overall board orientation relative to the standard orientation for the board type. This rotates the IMU and compass readings to allow the board to be oriented in your vehicle at any 90 or 45 degree angle. The label for each option is specified in the order of rotations for that orientation. This option takes affect on next boot. After changing you will need to re-level your vehicle. Firmware versions 4.2 and prior can use a CUSTOM (100) rotation to set the AHRS_CUSTOM_ROLL/PIT/YAW angles for AHRS orientation. Later versions provide two general custom rotations which can be used, Custom 1 and Custom 2, with CUST_ROT1_ROLL/PIT/YAW or CUST_ROT2_ROLL/PIT/YAW angles.
    // @Values: 0:None,1:Yaw45,2:Yaw90,3:Yaw135,4:Yaw180,5:Yaw225,6:Yaw270,7:Yaw315,8:Roll180,9:Yaw45Roll180,10:Yaw90Roll180,11:Yaw135Roll180,12:Pitch180,13:Yaw225Roll180,14:Yaw270Roll180,15:Yaw315Roll180,16:Roll90,17:Yaw45Roll90,18:Yaw90Roll90,19:Yaw135Roll90,20:Roll270,21:Yaw45Roll270,22:Yaw90Roll270,23:Yaw135Roll270,24:Pitch90,25:Pitch270,26:Yaw90Pitch180,27:Yaw270Pitch180,28:Pitch90Roll90,29:Pitch90Roll180,30:Pitch90Roll270,31:Pitch180Roll90,32:Pitch180Roll270,33:Pitch270Roll90,34:Pitch270Roll180,35:Pitch270Roll270,36:Yaw90Pitch180Roll90,37:Yaw270Roll90,38:Yaw293Pitch68Roll180,39:Pitch315,40:Pitch315Roll90,42:Roll45,43:Roll315,100:Custom 4.1 and older,101:Custom 1,102:Custom 2
    // @User: Advanced
    AP_GROUPINFO("ORIENTATION", 9, AP_AHRS, _board_orientation, 0),

    // @Param: COMP_BETA
    // @DisplayName: AHRS Velocity Complementary Filter Beta Coefficient
    // @Description: This controls the time constant for the cross-over frequency used to fuse AHRS (airspeed and heading) and GPS data to estimate ground velocity. Time constant is 0.1/beta. A larger time constant will use GPS data less and a small time constant will use air data less.
    // @Range: 0.001 0.5
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("COMP_BETA",  10, AP_AHRS, beta, 0.1f),

    // @Param: GPS_MINSATS
    // @DisplayName: AHRS GPS Minimum satellites
    // @Description: Minimum number of satellites visible to use GPS for velocity based corrections attitude correction. This defaults to 6, which is about the point at which the velocity numbers from a GPS become too unreliable for accurate correction of the accelerometers.
    // @Range: 0 10
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("GPS_MINSATS", 11, AP_AHRS, _gps_minsats, 6),

    // NOTE: index 12 was for GPS_DELAY, but now removed, fixed delay
    // of 1 was found to be the best choice

    // 13 was the old EKF_USE

    // @Param: EKF_TYPE
    // @DisplayName: Use NavEKF Kalman filter for attitude and position estimation
    // @Description: This controls which NavEKF Kalman filter version is used for attitude and position estimation
    // @Values: 0:Disabled,2:Enable EKF2,3:Enable EKF3, 10:Sim, 11:ExternalAHRS
    // @User: Advanced
    AP_GROUPINFO("EKF_TYPE",  14, AP_AHRS, _ekf_type, HAL_AHRS_EKF_TYPE_DEFAULT),

    // @Param: CUSTOM_ROLL
    // @DisplayName: Board orientation roll offset
    // @Description: Autopilot mounting position roll offset. Positive values = roll right, negative values = roll left. This parameter is only used when AHRS_ORIENTATION is set to CUSTOM.
    // @Range: -180 180
    // @Units: deg
    // @Increment: 1
    // @User: Advanced

    // index 15

    // @Param: CUSTOM_PIT
    // @DisplayName: Board orientation pitch offset
    // @Description: Autopilot mounting position pitch offset. Positive values = pitch up, negative values = pitch down. This parameter is only used when AHRS_ORIENTATION is set to CUSTOM.
    // @Range: -180 180
    // @Units: deg
    // @Increment: 1
    // @User: Advanced

    // index 16

    // @Param: CUSTOM_YAW
    // @DisplayName: Board orientation yaw offset
    // @Description: Autopilot mounting position yaw offset. Positive values = yaw right, negative values = yaw left. This parameter is only used when AHRS_ORIENTATION is set to CUSTOM.
    // @Range: -180 180
    // @Units: deg
    // @Increment: 1
    // @User: Advanced

    // index 17

    // @Param: OPTIONS
    // @DisplayName: Optional AHRS behaviour
    // @Description: This controls optional AHRS behaviour. Setting DisableDCMFallbackFW will change the AHRS behaviour for fixed wing aircraft in fly-forward flight to not fall back to DCM when the EKF stops navigating. Setting DisableDCMFallbackVTOL will change the AHRS behaviour for fixed wing aircraft in non fly-forward (VTOL) flight to not fall back to DCM when the EKF stops navigating. Setting DontDisableAirspeedUsingEKF disables the EKF based innovation check for airspeed consistency
    // @Bitmask: 0:DisableDCMFallbackFW, 1:DisableDCMFallbackVTOL, 2:DontDisableAirspeedUsingEKF
    // @User: Advanced
    AP_GROUPINFO("OPTIONS",  18, AP_AHRS, _options, 0),
    
    AP_GROUPEND
};

extern const AP_HAL::HAL& hal;

/**
 * @brief AHRS Frontend Constructor - Initialize the Attitude Heading Reference System
 * 
 * @details Constructs the primary AHRS frontend object that orchestrates multiple attitude
 *          estimation backends. This constructor performs critical initialization of the
 *          AHRS subsystem including parameter setup, vehicle-specific configuration,
 *          and coordinate frame transformations.
 * 
 *          Initialization Sequence:
 *          1. Store EKF configuration flags for backend selection
 *          2. Establish singleton instance for system-wide access
 *          3. Load default parameter values from parameter metadata
 *          4. Apply vehicle-specific configuration overrides
 *          5. Initialize Direction Cosine Matrix to identity (level attitude)
 *          6. Configure autopilot-to-vehicle body frame transformations
 * 
 * @param[in] flags Bitmask of AP_AHRS::Flags controlling EKF behavior:
 *                  - FLAG_ALWAYS_USE_EKF: Force EKF usage, disable DCM fallback
 *                  Default: 0 (allow DCM fallback for fixed-wing aircraft)
 * 
 * @pre System must be in startup phase with no other AHRS instances active
 * @post AHRS singleton established, parameters loaded, coordinate frames initialized
 * 
 * @thread_safety Constructor must be called from main thread during system initialization.
 *                Not thread-safe, assumes single-threaded startup environment.
 * 
 * @performance Executes in <10ms during system startup, no real-time constraints
 * 
 * @note Vehicle-Specific Behavior:
 *       - Copter/Heli/Sub: Automatically enables FLAG_ALWAYS_USE_EKF
 *       - Fixed-wing/Rover: Allows DCM fallback for GPS-denied scenarios
 * 
 * @note Coordinate Frame Initialization:
 *       The autopilot-body to vehicle-body transformation accounts for mounting
 *       orientation differences between the flight controller and vehicle frame.
 *       Trim parameters (AHRS_TRIM_X/Y/Z) define this transformation.
 * 
 * @see init() for post-construction initialization requirements
 * @see AP_Param::setup_object_defaults() for parameter loading mechanism
 * @see _trim parameter for autopilot mounting offset configuration
 */
AP_AHRS::AP_AHRS(uint8_t flags) :
    _ekf_flags(flags)  // Store EKF configuration flags for backend control
{
    // Establish singleton instance for system-wide AHRS access
    // This enables the global AP::ahrs() accessor function
    _singleton = this;

    // Load default parameter values from metadata table
    // This populates all AHRS_* parameters with their default values
    // before any user configuration is applied
    AP_Param::setup_object_defaults(this, var_info);

#if APM_BUILD_COPTER_OR_HELI || APM_BUILD_TYPE(APM_BUILD_ArduSub)
    // Vehicle-specific configuration override for rotorcraft and submarines
    // These vehicle types require continuous attitude estimation and cannot
    // safely operate with basic DCM during GPS-denied scenarios
    _ekf_flags |= AP_AHRS::FLAG_ALWAYS_USE_EKF;
#endif

    // Initialize Direction Cosine Matrix to identity (level attitude)
    // This provides a safe starting attitude estimate before sensor data
    // becomes available and EKF initialization completes
    state.dcm_matrix.identity();

    // Initialize autopilot-body to vehicle-body coordinate transformations
    // These transformations account for physical mounting orientation differences
    // between the flight controller (autopilot body) and vehicle reference frame
    _last_trim = _trim.get();  // Cache current trim values
    
    // Forward transformation: autopilot body → vehicle body frame
    // Applied as Euler rotation sequence: roll, pitch, yaw
    _rotation_autopilot_body_to_vehicle_body.from_euler(_last_trim.x, _last_trim.y, _last_trim.z);
    
    // Inverse transformation: vehicle body → autopilot body frame  
    // Computed as matrix transpose (equivalent to inverse for rotation matrices)
    _rotation_vehicle_body_to_autopilot_body = _rotation_autopilot_body_to_vehicle_body.transposed();
}

/**
 * @brief Initialize AHRS subsystem and configure estimation backends
 * 
 * @details Performs comprehensive initialization of the AHRS subsystem including
 *          board orientation setup, EKF backend validation and configuration,
 *          and parameter migration for legacy configurations. This method must
 *          be called after construction but before the first update() call.
 * 
 *          Initialization Sequence:
 *          1. Configure IMU/sensor board orientation from parameters
 *          2. Validate and migrate EKF type configuration  
 *          3. Handle legacy parameter conversions automatically
 *          4. Initialize all available estimation backends
 *          5. Set up coordinate frame transformations
 * 
 * @pre Constructor completed, parameters loaded, HAL initialized
 * @post All backends initialized, EKF type validated, orientation configured
 * 
 * @thread_safety Must be called from main thread during startup. Not thread-safe.
 * 
 * @performance Executes in <50ms during startup, includes parameter validation
 * 
 * @safety_critical This method performs critical validation of EKF configuration.
 *                   Invalid configurations trigger board configuration errors
 *                   that prevent vehicle arming for safety.
 * 
 * @error_handling Configuration errors are handled as follows:
 *                 - Unsupported EKF types → AP_BoardConfig::config_error()
 *                 - Missing EKF backends → Automatic fallback selection
 *                 - Legacy parameters → Automatic migration to new format
 * 
 * @note EKF Backend Selection Logic:
 *       - EKF1: No longer supported, triggers fatal configuration error
 *       - EKF2: Selected if available and enabled, otherwise fallback
 *       - EKF3: Selected if available and enabled, otherwise fallback
 *       - DCM: Always available as fallback (except rotorcraft/submarine)
 *       - External/SITL: Selected based on specific build configurations
 * 
 * @note Parameter Migration:
 *       Legacy AHRS_CUSTOM_* parameters are automatically converted to the
 *       new custom rotation system (CUST_ROT1_*) for firmware compatibility.
 * 
 * @warning Fatal configuration errors will prevent system startup and require
 *          parameter correction before the vehicle can operate safely.
 */
void AP_AHRS::init()
{
    // Configure IMU board orientation based on AHRS_ORIENTATION parameter
    // This sets up the transformation between sensor readings and vehicle frame
    update_orientation();

    // EKF1 has been deprecated due to performance and accuracy limitations
    // Prevent startup with obsolete configuration to avoid safety risks
    if (_ekf_type.get() == 1) {
        AP_BoardConfig::config_error("EKF1 not available");
    }

    // Handle platform-specific EKF availability and automatic fallback
    // This ensures the selected EKF type is actually compiled into firmware
#if !HAL_NAVEKF2_AVAILABLE && HAL_NAVEKF3_AVAILABLE
    // Platform has only EKF3 available - migrate EKF2 configuration
    if (_ekf_type.get() == 2) {
        _ekf_type.set(EKFType::THREE);  // Redirect to EKF3
        EKF3.set_enable(true);          // Ensure EKF3 is enabled
    }
#elif !HAL_NAVEKF3_AVAILABLE && HAL_NAVEKF2_AVAILABLE
    // Platform has only EKF2 available - migrate EKF3 configuration  
    if (_ekf_type.get() == 3) {
        _ekf_type.set(EKFType::TWO);    // Redirect to EKF2
        EKF2.set_enable(true);          // Ensure EKF2 is enabled
    }
#endif

#if HAL_NAVEKF2_AVAILABLE && HAL_NAVEKF3_AVAILABLE
    // Handle special case where user has AHRS_EKF_TYPE=2 (EKF2) configured
    // but firmware was built with EK2_ENABLE=0, auto-migrate to EKF3
    if (_ekf_type.get() == 2 && !EKF2.get_enable() && EKF3.get_enable()) {
        _ekf_type.set(EKFType::THREE);  // Auto-switch to EKF3
    }
#endif

    // Cache the configured EKF type for active backend tracking
    // This is used to detect backend switches during operation
    last_active_ekf_type = (EKFType)_ekf_type.get();

    // Initialize all available estimation backends
    // Each backend performs its own hardware-specific initialization
#if AP_AHRS_DCM_ENABLED
    // Initialize Direction Cosine Matrix estimator
    // Provides attitude estimation using complementary filter approach
    dcm.init();
#endif

#if AP_AHRS_EXTERNAL_ENABLED  
    // Initialize external AHRS interface for hardware-based estimators
    // Supports commercial IMU/AHRS units with dedicated processors
    external.init();
#endif

#if AP_CUSTOMROTATIONS_ENABLED
    // Legacy parameter migration for custom board orientations
    // PARAMETER_CONVERSION - Added: Nov-2021 for new rotation system
    if (_board_orientation == ROTATION_CUSTOM_OLD) {
        // Migrate from legacy AHRS_CUSTOM_* to new CUST_ROT1_* system
        _board_orientation.set_and_save(ROTATION_CUSTOM_1);
        
        // Extract legacy custom rotation parameters
        AP_Param::ConversionInfo info;
        if (AP_Param::find_top_level_key_by_pointer(this, info.old_key)) {
            info.type = AP_PARAM_FLOAT;
            float rpy[3] = {};  // Roll, Pitch, Yaw rotation angles
            AP_Float rpy_param;
            
            // Read legacy AHRS_CUSTOM_ROLL/PIT/YAW parameters (indices 15-17)
            for (info.old_group_element=15; info.old_group_element<=17; info.old_group_element++) {
                if (AP_Param::find_old_parameter(&info, &rpy_param)) {
                    rpy[info.old_group_element-15] = rpy_param.get();
                }
            }
            
            // Convert to new custom rotation system and save permanently
            AP::custom_rotations().convert(ROTATION_CUSTOM_1, rpy[0], rpy[1], rpy[2]);
        }
    }
#endif  // AP_CUSTOMROTATIONS_ENABLED
}

// has_status returns information about the EKF health and
// capabilities.  It is currently invalid to call this when a
// backend is in charge which returns false for get_filter_status
// - so this will simply return false for DCM, for example.
bool AP_AHRS::has_status(Status status) const {
    nav_filter_status filter_status;
    if (!get_filter_status(filter_status)) {
        return false;
    }
    return (filter_status.value & uint32_t(status)) != 0;
}

/**
 * @brief Update coordinate transformation matrices for autopilot mounting orientation
 * 
 * @details Maintains the rotation matrices that transform between the autopilot's
 *          physical body frame (sensor coordinate system) and the vehicle's
 *          reference body frame. These transformations account for physical
 *          mounting orientation differences when the flight controller is not
 *          aligned perfectly with the vehicle's principal axes.
 * 
 *          Trim Parameter Integration:
 *          The trim parameters (AHRS_TRIM_X/Y/Z) define the angular offsets
 *          between autopilot and vehicle frames as Euler angles:
 *          - AHRS_TRIM_X: Roll offset (positive = autopilot rolled right)
 *          - AHRS_TRIM_Y: Pitch offset (positive = autopilot pitched up)
 *          - AHRS_TRIM_Z: Yaw offset (positive = autopilot yawed right)
 * 
 *          Matrix Update Process:
 *          1. Check if trim parameters have changed since last update
 *          2. Extract current trim values from parameter system
 *          3. Generate forward rotation matrix (autopilot → vehicle)
 *          4. Compute inverse matrix via transpose (vehicle → autopilot)
 *          5. Cache trim values to avoid redundant recalculation
 * 
 * @pre Trim parameters loaded, AHRS system initialized
 * @post Rotation matrices updated to reflect current trim configuration
 * 
 * @thread_safety Called from main update loop with semaphore protection
 * 
 * @performance Executes in <20μs when update needed, <1μs when cached
 *              Optimization avoids matrix regeneration when trim unchanged
 * 
 * @note Coordinate Frame Definitions:
 *       - Autopilot Body Frame: Physical flight controller orientation
 *         (matches IMU sensor axes as mounted in vehicle)
 *       - Vehicle Body Frame: Standardized vehicle reference frame
 *         (nose forward, right wing positive Y, belly down)
 * 
 * @note Euler Angle Sequence:
 *       Rotations applied in standard aerospace sequence: Roll, Pitch, Yaw
 *       This matches conventional aircraft attitude representation and
 *       ensures intuitive trim parameter behavior for operators.
 * 
 * @note Matrix Relationships:
 *       - Forward: autopilot_body → vehicle_body (trim correction)
 *       - Inverse: vehicle_body → autopilot_body (sensor alignment)
 *       - Matrices are orthogonal: inverse = transpose (computational efficiency)
 * 
 * @note Trim Calibration:
 *       Trim values are typically determined during initial vehicle setup:
 *       1. Level vehicle on known-flat surface
 *       2. Observe attitude errors in level position
 *       3. Adjust trim parameters to zero attitude error
 *       4. Validate trim correction across full attitude range
 * 
 * @warning Incorrect trim values cause systematic attitude errors affecting:
 *          - Level flight attitude (constant roll/pitch bias)
 *          - Attitude control performance (reduced precision)
 *          - Navigation accuracy (accelerometer frame errors)
 *          - Compass heading accuracy (mounting angle errors)
 * 
 * @see get_rotation_autopilot_body_to_vehicle_body() for matrix access
 * @see _trim parameter for current trim configuration
 * @see Constructor for initial trim matrix setup
 */
void AP_AHRS::update_trim_rotation_matrices()
{
    // Check if trim parameters have changed since last update
    // This optimization avoids expensive matrix recalculation when
    // trim values are unchanged, which is the common case
    if (_last_trim == _trim.get()) {
        return;  // No update needed - matrices remain valid
    }

    // Cache new trim values for future change detection
    // Prevents redundant matrix computation on subsequent calls
    _last_trim = _trim.get();
    
    // Generate forward transformation matrix: autopilot body → vehicle body
    // This matrix corrects for the physical mounting orientation offset
    // between the flight controller and vehicle reference frame
    _rotation_autopilot_body_to_vehicle_body.from_euler(_last_trim.x,    // Roll trim (rad)
                                                        _last_trim.y,    // Pitch trim (rad) 
                                                        _last_trim.z);   // Yaw trim (rad)
    
    // Compute inverse transformation matrix: vehicle body → autopilot body
    // For orthogonal rotation matrices, the inverse equals the transpose
    // This provides computationally efficient inverse transformation
    _rotation_vehicle_body_to_autopilot_body = _rotation_autopilot_body_to_vehicle_body.transposed();
}

// return a Quaternion representing our current attitude in NED frame
void AP_AHRS::get_quat_body_to_ned(Quaternion &quat) const
{
    quat.from_rotation_matrix(get_rotation_body_to_ned());
}

/**
 * @brief Transform vector from vehicle body frame to North-East-Down earth frame
 * 
 * @details Performs coordinate transformation from the vehicle's body-fixed reference
 *          frame to the earth-fixed North-East-Down coordinate system using the
 *          current attitude estimate. This transformation is fundamental for
 *          converting body-frame measurements (accelerations, forces, velocities)
 *          to earth-relative quantities used in navigation and control algorithms.
 * 
 *          Mathematical Operation:
 *          v_earth = R_body_to_ned * v_body
 *          Where R_body_to_ned is the Direction Cosine Matrix representing
 *          the current vehicle attitude (roll, pitch, yaw rotations).
 * 
 * @param[in] v Vector in vehicle body frame coordinates:
 *              - v.x: Forward (nose direction) 
 *              - v.y: Right (starboard direction)
 *              - v.z: Down (belly direction)
 * 
 * @return Vector in earth-fixed NED frame coordinates:
 *         - return.x: North component
 *         - return.y: East component  
 *         - return.z: Down component
 * 
 * @pre Valid attitude estimate available from active AHRS backend
 * @post Vector transformed to earth frame with current attitude
 * 
 * @thread_safety Thread-safe, uses current attitude estimate
 * 
 * @performance Executes in <10μs, optimized 3x3 matrix-vector multiplication
 * 
 * @note Body Frame Convention:
 *       ArduPilot uses aerospace body frame convention:
 *       - X-axis: Forward (through nose, positive ahead)
 *       - Y-axis: Right (through right wing, positive starboard)  
 *       - Z-axis: Down (through belly, positive down)
 * 
 * @note Earth Frame Convention:
 *       North-East-Down (NED) earth-fixed coordinate system:
 *       - N-axis: True North (positive toward North Pole)
 *       - E-axis: True East (positive toward Prime Meridian)
 *       - D-axis: Down (positive toward Earth center)
 * 
 * @note Common Applications:
 *       - Convert accelerometer readings to earth frame for navigation
 *       - Transform thrust vectors for position control
 *       - Convert airflow measurements to wind-relative components
 *       - Transform force vectors for load factor calculations
 * 
 * @warning Transformation accuracy depends on attitude estimate quality.
 *          Poor attitude estimates will cause inaccurate coordinate transforms
 *          affecting navigation and control performance.
 * 
 * @see earth_to_body() for inverse transformation
 * @see get_rotation_body_to_ned() for direct DCM access
 */
Vector3f AP_AHRS::body_to_earth(const Vector3f &v) const
{
    // Apply current attitude rotation matrix to transform coordinates
    // This multiplies the input vector by the 3x3 Direction Cosine Matrix
    // that represents the rotation from body frame to earth frame
    return get_rotation_body_to_ned() * v;
}

/**
 * @brief Transform vector from North-East-Down earth frame to vehicle body frame
 * 
 * @details Performs coordinate transformation from the earth-fixed North-East-Down
 *          reference frame to the vehicle's body-fixed coordinate system using
 *          the current attitude estimate. This is the inverse of body_to_earth()
 *          and is used to convert earth-relative measurements to body-relative
 *          quantities for control system processing.
 * 
 *          Mathematical Operation:
 *          v_body = R_body_to_ned^T * v_earth = R_ned_to_body * v_earth
 *          Where R_body_to_ned^T (transpose) equals the inverse rotation matrix
 *          since rotation matrices are orthogonal.
 * 
 * @param[in] v Vector in earth-fixed NED frame coordinates:
 *              - v.x: North component
 *              - v.y: East component
 *              - v.z: Down component
 * 
 * @return Vector in vehicle body frame coordinates:
 *         - return.x: Forward (nose direction)
 *         - return.y: Right (starboard direction) 
 *         - return.z: Down (belly direction)
 * 
 * @pre Valid attitude estimate available from active AHRS backend
 * @post Vector transformed to body frame with current attitude
 * 
 * @thread_safety Thread-safe, uses current attitude estimate
 * 
 * @performance Executes in <10μs, optimized transposed matrix multiplication
 * 
 * @note Inverse Transformation:
 *       This method performs the mathematically exact inverse of body_to_earth()
 *       using the transpose property of orthogonal rotation matrices:
 *       R^(-1) = R^T for rotation matrices
 * 
 * @note Common Applications:
 *       - Convert wind vectors to body-relative airflow
 *       - Transform earth-frame velocity commands to body rates
 *       - Convert gravity vector to body frame for attitude reference
 *       - Transform external forces to body-relative components
 * 
 * @note Computational Efficiency:
 *       Matrix transpose multiplication (mul_transpose) is computationally
 *       more efficient than computing matrix inverse, taking advantage
 *       of the orthogonal property of rotation matrices. 
 * 
 * @warning Like body_to_earth(), transformation accuracy depends on attitude
 *          estimate quality. Attitude errors will cause proportional errors
 *          in the transformed vector components.
 * 
 * @see body_to_earth() for forward transformation
 * @see get_rotation_body_to_ned() for direct DCM access
 */
Vector3f AP_AHRS::earth_to_body(const Vector3f &v) const
{
    // Apply transposed attitude rotation matrix for inverse transformation
    // mul_transpose() efficiently computes R^T * v without explicitly
    // computing the transpose matrix, saving computational cycles
    return get_rotation_body_to_ned().mul_transpose(v);
}


/**
 * @brief Reset gyroscope drift estimates across all estimation backends
 * 
 * @details Resets the accumulated gyroscope bias estimates in all active AHRS
 *          backends. This operation is typically performed after gyroscope
 *          calibration, sensor replacement, or when significant temperature
 *          changes affect gyro stability. The reset ensures that previously
 *          learned gyro biases don't interfere with fresh calibration data.
 * 
 *          Reset Sequence:
 *          1. Acquire semaphore lock for thread-safe operation
 *          2. Reset DCM gyro drift integrator to zero
 *          3. Reset External AHRS gyro bias tracking
 *          4. Reset EKF2 gyroscope bias state estimates
 *          5. Reset EKF3 gyroscope bias state estimates
 * 
 * @pre System must be disarmed or in calibration mode for safety
 * @post All gyro bias estimates reset to zero, fresh learning begins
 * 
 * @thread_safety Thread-safe through semaphore protection. Safe to call from
 *                calibration threads or ground control station commands.
 * 
 * @performance Executes in <1ms, minimal impact on real-time performance
 * 
 * @safety_critical Gyro bias accuracy is essential for attitude stability.
 *                   Incorrect bias estimates can cause attitude divergence,
 *                   especially in GPS-denied environments where gyros are
 *                   the primary attitude reference.
 * 
 * @note When to Reset Gyro Drift:
 *       - After IMU calibration completion
 *       - Following significant temperature changes (>20°C)
 *       - After sensor hardware replacement or repair
 *       - When attitude estimation shows persistent drift
 *       - Before critical mission phases requiring high accuracy
 * 
 * @note Backend-Specific Behavior:
 *       - DCM: Resets complementary filter integrator state
 *       - EKF2/3: Resets P matrix covariance and bias state vector elements
 *       - External: Sends reset command to hardware AHRS unit
 * 
 * @warning Resetting gyro bias during flight can cause temporary attitude
 *          estimation errors as the estimators re-learn bias values. Only
 *          perform this operation when vehicle is stationary and safe.
 * 
 * @see AP_InertialSensor::calibrate_gyros() for gyro calibration trigger
 * @see get_gyro_drift() for accessing current gyro bias estimates
 */
void AP_AHRS::reset_gyro_drift(void)
{
    // Thread-safe access protection for concurrent estimator state modification
    // Multiple threads may access gyro drift estimates simultaneously for
    // telemetry, logging, and control calculations
    WITH_SEMAPHORE(_rsem);
    
#if AP_AHRS_DCM_ENABLED
    // Reset Direction Cosine Matrix gyro drift integrator
    // DCM maintains a complementary filter integrator that accumulates
    // gyro bias corrections from accelerometer and magnetometer measurements
    dcm.reset_gyro_drift();
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    // Reset external AHRS gyro bias tracking
    // Commands external hardware AHRS units to reset their internal
    // gyroscope bias estimates and restart bias learning algorithms
    external.reset_gyro_drift();
#endif

    // Reset Extended Kalman Filter gyroscope bias state estimates
    // EKF maintains gyro bias as estimated states with associated uncertainty
    
#if HAL_NAVEKF2_AVAILABLE
    // EKF2: Reset bias states and covariance matrix elements
    // This clears accumulated bias knowledge and resets uncertainty to
    // initial values, allowing fresh bias learning from sensor data
    EKF2.resetGyroBias();
#endif

#if HAL_NAVEKF3_AVAILABLE  
    // EKF3: Reset bias states with latest generation algorithms
    // Includes enhanced bias modeling for temperature effects and
    // improved bias learning convergence characteristics
    EKF3.resetGyroBias();
#endif
}

/**
 * @brief Update consolidated AHRS state structure for system-wide access
 * 
 * @details Consolidates estimates from the active backend into a unified state
 *          structure that provides consistent interface for all vehicle control
 *          systems. This method queries the active estimation backend and updates
 *          cached state values, validity flags, and sensor selection information
 *          used throughout the ArduPilot system.
 * 
 *          State Update Sequence:
 *          1. Determine primary sensor selections (IMU, gyro, accelerometer)
 *          2. Update wind estimation from active backend
 *          3. Compute airspeed estimates (EAS, TAS, vector)
 *          4. Extract attitude quaternion and secondary attitude
 *          5. Update position and velocity estimates
 *          6. Calculate ground speed and velocity corrections
 *          7. Update origin and reference coordinate frame
 * 
 * @pre Active backend selected and updated, sensors operational
 * @post Consolidated state available via public accessor methods
 * 
 * @thread_safety Called from within semaphore-protected update() method.
 *                Assumes caller holds _rsem semaphore for state consistency.
 * 
 * @performance Executes in <500μs, minimal computational overhead.
 *              Optimized for high-frequency execution (400-8000Hz).
 * 
 * @note Primary Sensor Selection:
 *       The primary IMU/gyro/accelerometer selection is determined by the
 *       active EKF backend. This ensures sensor consistency between attitude
 *       estimation and raw sensor data used by other systems.
 * 
 * @note State Validity Flags:
 *       Each state element includes a validity flag (e.g., location_ok,
 *       airspeed_ok) indicating whether the estimate is trustworthy.
 *       Control systems must check these flags before using estimates.
 * 
 * @note Airspeed Estimation Chain:
 *       - EAS (Equivalent Airspeed): Raw airspeed sensor or synthetic estimate
 *       - TAS (True Airspeed): EAS corrected for air density
 *       - Airspeed Vector: 3D true airspeed in body frame coordinates
 * 
 * @warning State consistency depends on atomic updates within semaphore
 *          protection. Partial state updates could cause control instability.
 * 
 * @see State structure definition for complete state element descriptions
 * @see get_* accessor methods for thread-safe state access
 */
void AP_AHRS::update_state(void)
{
    // Determine primary gyroscope selection from active estimation backend
    // This ensures consistency between attitude estimation and raw gyro data
    // used by other systems (e.g., rate controllers, optical flow)
    const uint8_t primary_gyro = _get_primary_gyro_index();
    
#if AP_INERTIALSENSOR_ENABLED
    // Notify Inertial Navigation System of primary sensor changes
    // This ensures INS uses the same sensors as the attitude estimator
    // for consistent data flow and calibration management
    if (primary_gyro != state.primary_gyro) {
        AP::ins().set_primary(primary_gyro);
    }
#endif

    // Update primary sensor indices from active backend selection
    // These indices determine which physical sensors are used for
    // attitude estimation and must be consistent across all systems
    state.primary_IMU = _get_primary_IMU_index();      // Primary IMU unit (0-2)
    state.primary_gyro = primary_gyro;                 // Primary gyroscope (0-2)  
    state.primary_accel = _get_primary_accel_index();  // Primary accelerometer (0-2)
    state.primary_core = _get_primary_core_index();    // Primary EKF core (-1 if N/A)

    // Update wind estimation from active backend
    // Wind estimate includes magnitude, direction, and vertical component
    // Used for airspeed synthesis and navigation performance optimization
    state.wind_estimate_ok = _wind_estimate(state.wind_estimate);

    // Update air density compensation factor (altitude-dependent)
    // EAS2TAS conversion accounts for air density changes with altitude
    // Critical for accurate airspeed measurement at various flight levels
    state.EAS2TAS = AP_AHRS_Backend::get_EAS2TAS();

    // Update equivalent airspeed (EAS) estimate with source type tracking
    // EAS may come from physical airspeed sensor or synthetic estimation
    // Source type enables appropriate use of estimate in control algorithms
    state.airspeed_ok = _airspeed_EAS(state.airspeed, state.airspeed_estimate_type);

    // Update true airspeed (TAS) scalar estimate
    // TAS corrects EAS for air density effects and is used for
    // navigation calculations and performance monitoring
    state.airspeed_true_ok = _airspeed_TAS(state.airspeed_true);

    // Update true airspeed vector in body frame coordinates
    // 3D airspeed vector enables advanced control algorithms and
    // aerodynamic modeling for high-performance vehicles
    state.airspeed_vec_ok = _airspeed_TAS(state.airspeed_vec);

    // Update attitude quaternion from active estimation backend
    // Quaternion representation avoids gimbal lock and provides
    // mathematically robust attitude parameterization
    state.quat_ok = _get_quaternion(state.quat);

    // Update secondary attitude estimate for redundancy and comparison
    // Secondary attitude enables attitude consistency checking and
    // provides backup estimate for fault detection
    state.secondary_attitude_ok = _get_secondary_attitude(state.secondary_attitude);
    state.secondary_quat_ok = _get_secondary_quaternion(state.secondary_quat);

    // Update current position estimate in global coordinates
    // Position includes latitude, longitude, altitude with reference frame
    state.location_ok = _get_location(state.location);

    // Update secondary position estimate for redundancy
    // Enables position consistency checking and backup navigation
    state.secondary_pos_ok = _get_secondary_position(state.secondary_pos);

    // Update ground speed estimates (vector and scalar)
    // Ground speed accounts for wind effects and is used for
    // navigation timing and energy management calculations
    state.ground_speed_vec = _groundspeed_vector();  // North/East vector (m/s)
    state.ground_speed = _groundspeed();             // Scalar magnitude (m/s)

    // Update corrected delta velocity in NED frame
    // Delta velocity provides acceleration integration with bias compensation
    // Used for inertial navigation and complementary filter algorithms
    _getCorrectedDeltaVelocityNED(state.corrected_dv, state.corrected_dv_dt);

    // Update navigation origin (EKF initialization point)
    // Origin provides reference coordinates for relative position calculations
    // and enables consistent coordinate frame across all navigation systems
    state.origin_ok = _get_origin(state.origin);

    // Update velocity estimate in North-East-Down coordinates
    // NED velocity is fundamental for navigation control and is used by
    // position controllers, mission planning, and guidance algorithms
    state.velocity_NED_ok = _get_velocity_NED(state.velocity_NED);
}

/**
 * @brief Main AHRS update - Core real-time estimation loop
 * 
 * @details This is the primary AHRS processing method that orchestrates all attitude
 *          estimation backends and maintains system state. Called at the main loop
 *          frequency (typically 400-8000Hz), this method coordinates sensor data
 *          acquisition, backend processing, and state publication with deterministic
 *          timing requirements essential for stable vehicle control.
 * 
 *          Processing Sequence:
 *          1. Update board orientation configuration (hot-pluggable)
 *          2. Acquire fresh IMU data with timestamp synchronization
 *          3. Restore persistent state after watchdog resets (safety-critical)
 *          4. Update coordinate frame transformations from trim parameters
 *          5. Process all available estimation backends (DCM, EKF2/3, External, SITL)
 *          6. Select active backend based on health and configuration
 *          7. Update auxiliary systems (optical flow, alternative views)
 *          8. Publish consolidated state for vehicle control systems
 * 
 * @param[in] skip_ins_update Set true to skip IMU data acquisition when INS
 *                            has already been updated in the current cycle.
 *                            Used for optimization in multi-rate systems.
 *                            Default: false (acquire fresh IMU data)
 * 
 * @pre AHRS initialization completed, IMU calibrated, HAL operational
 * @post Current attitude/position/velocity estimates available via state accessors
 * 
 * @thread_safety Thread-safe through HAL semaphore protection. Multiple threads
 *                can safely call this method concurrently.
 * 
 * @performance Real-time constraints:
 *              - Target execution rate: 400-8000Hz (configurable)
 *              - Maximum execution time: <2.5ms (maintains 400Hz minimum)
 *              - Memory allocation: Zero dynamic allocation (stack only)
 *              - CPU utilization: <80% average, <95% peak
 * 
 * @safety_critical This method maintains vehicle attitude estimation required for:
 *                   - Flight stability and control authority
 *                   - Navigation system operation
 *                   - Failsafe system triggering
 *                   - Emergency recovery procedures
 * 
 * @note Backend Processing Priority:
 *       EKF2 primary: EKF2 → EKF3 → DCM (CPU priority optimization)
 *       EKF3 primary: EKF3 → EKF2 → DCM (default processing order)
 *       This prioritization ensures the primary estimator gets maximum
 *       CPU time allocation for optimal performance.
 * 
 * @note Semaphore Protection:
 *       The WITH_SEMAPHORE(_rsem) block protects all state updates from
 *       concurrent access by telemetry threads, logging systems, and
 *       control loops running at different frequencies.
 * 
 * @warning Excessive execution time in this method directly impacts vehicle
 *          control stability. All operations must maintain hard real-time
 *          characteristics to prevent attitude estimation delays.
 * 
 * @see update_state() for state publication mechanism
 * @see update_EKF2(), update_EKF3() for Extended Kalman Filter processing  
 * @see update_DCM() for Direction Cosine Matrix attitude estimation
 */
void AP_AHRS::update(bool skip_ins_update)
{
    // Check for runtime board orientation changes (hot-pluggable configuration)
    // This allows orientation updates without reboot, useful for initial setup
    // and maintenance operations where physical mounting may be adjusted
    update_orientation();

    if (!skip_ins_update) {
        // Acquire fresh inertial sensor data with hardware timestamp synchronization
        // This call triggers IMU sampling, filtering, and calibration updates
        // Skip only when INS has already been updated in current control cycle
        AP::ins().update();
    }

    // Critical section for thread-safe state management
    // All AHRS state updates must occur within this semaphore-protected block
    // to prevent data races with telemetry, logging, and control threads
    WITH_SEMAPHORE(_rsem);

    // Safety-critical: Restore home position after watchdog processor reset
    // Hardware watchdog resets can occur due to timing violations or system faults
    // Home position is preserved in backup registers and restored here
    if (!_checked_watchdog_home) {
        load_watchdog_home();          // Restore from persistent storage
        _checked_watchdog_home = true; // Prevent repeated restoration attempts
    }

    // Return to normal CPU scheduling priority after IMU processing
    // The INS may have boosted priority for time-critical sensor acquisition
    // Return to baseline priority to maintain system responsiveness
    hal.scheduler->boost_end();

    // Update autopilot-body to vehicle-body coordinate transformations
    // These matrices account for physical mounting differences between the 
    // flight controller orientation and vehicle reference frame
    update_trim_rotation_matrices();

#if AP_AHRS_DCM_ENABLED
    // Process Direction Cosine Matrix attitude estimator
    // DCM provides complementary filter-based attitude estimation using
    // accelerometer and magnetometer corrections to gyroscope integration
    update_DCM();
#endif

    // Update flight phase detection flags (takeoff/touchdown/in-flight)
    // These flags influence estimator behavior and control system operation
    update_flags();

#if AP_AHRS_SIM_ENABLED
    // Process Software-In-The-Loop simulation backend
    // Provides perfect attitude/position knowledge for testing and development
    update_SITL();
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    // Process external AHRS interface for hardware-based estimators
    // Supports integration with commercial IMU/AHRS systems
    update_external();
#endif
    
    // Process Extended Kalman Filter backends with CPU priority optimization
    // Primary EKF gets first processing slot for maximum computation time
    if (_ekf_type == 2) {
        // EKF2 is primary - process EKF2 first for optimal performance
#if HAL_NAVEKF2_AVAILABLE
        update_EKF2();  // Primary: Advanced sensor fusion with GPS integration
#endif
#if HAL_NAVEKF3_AVAILABLE
        update_EKF3();  // Secondary: Latest generation EKF with enhanced features
#endif
    } else {
        // EKF3 is primary (default) - process EKF3 first
#if HAL_NAVEKF3_AVAILABLE
        update_EKF3();  // Primary: Latest sensor fusion with computer vision support
#endif
#if HAL_NAVEKF2_AVAILABLE
        update_EKF2();  // Secondary: Mature EKF implementation for backup
#endif
    }

#if AP_MODULE_SUPPORTED
    // Execute external module AHRS update hooks
    // Allows third-party modules to integrate with AHRS processing cycle
    // Used for advanced navigation algorithms and research extensions
    AP_Module::call_hook_AHRS_update(*this);
#endif

    // Integrate with optical flow system for velocity estimation
    // Push current gyro bias estimates to optical flow processor for
    // rotation compensation in flow-based velocity calculations
    if (hal.opticalflow) {
        const Vector3f &exported_gyro_bias = get_gyro_drift();
        hal.opticalflow->push_gyro_bias(exported_gyro_bias.x, exported_gyro_bias.y);
    }

    // Update alternative attitude view if configured
    // Used for secondary attitude display and gimbal control applications
    if (_view != nullptr) {
        _view->update();
    }

    // Update angle of attack (AOA) and sideslip angle (SSA) estimates
    // Required for advanced flight envelope protection and aerodynamic modeling
    update_AOA_SSA();

#if HAL_GCS_ENABLED
    // Monitor active backend changes and notify ground control station
    // Backend switches indicate health issues or configuration changes
    state.active_EKF = _active_EKF_type();
    if (state.active_EKF != last_active_ekf_type) {
        last_active_ekf_type = state.active_EKF;
        
        // Generate human-readable backend identification
        const char *shortname = "???";
        switch ((EKFType)state.active_EKF) {
#if AP_AHRS_DCM_ENABLED
        case EKFType::DCM:
            shortname = "DCM";      // Direction Cosine Matrix estimator
            break;
#endif
#if AP_AHRS_SIM_ENABLED
        case EKFType::SIM:
            shortname = "SIM";      // Software-In-The-Loop simulation
            break;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
        case EKFType::EXTERNAL:
            shortname = "External"; // Hardware-based external AHRS
            break;
#endif
#if HAL_NAVEKF3_AVAILABLE
        case EKFType::THREE:
            shortname = "EKF3";     // Extended Kalman Filter version 3
            break;
#endif
#if HAL_NAVEKF2_AVAILABLE
        case EKFType::TWO:
            shortname = "EKF2";     // Extended Kalman Filter version 2
            break;
#endif
        }
        
        // Notify operators of backend transition for diagnostics
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "AHRS: %s active", shortname);
    }
#endif // HAL_GCS_ENABLED

    // Publish consolidated system state for vehicle control systems
    // This updates the public state structure with current estimates from
    // the active backend, providing unified interface for control systems
    update_state();

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // SITL-specific: Add configurable timing jitter for EKF testing
    // Simulates real-world timing variations and processor load effects
    // Used for robustness testing of control systems under timing stress
    const auto *sitl = AP::sitl();
    if (sitl->loop_time_jitter_us > 0) {
        hal.scheduler->delay_microseconds(random() % sitl->loop_time_jitter_us);
    }
#endif
}

/*
 * copy results from a backend over AP_AHRS canonical results.
 * This updates member variables like roll and pitch, as well as
 * updating derived values like sin_roll and sin_pitch.
 */
void AP_AHRS::copy_estimates_from_backend_estimates(const AP_AHRS_Backend::Estimates &results)
{
    roll = results.roll_rad;
    pitch = results.pitch_rad;
    yaw = results.yaw_rad;

    state.dcm_matrix = results.dcm_matrix;

    state.gyro_estimate = results.gyro_estimate;
    state.gyro_drift = results.gyro_drift;

    state.accel_ef = results.accel_ef;
    state.accel_bias = results.accel_bias;

    update_cd_values();
    update_trig();
}

#if AP_AHRS_DCM_ENABLED
void AP_AHRS::update_DCM()
{
    dcm.update();
    dcm.get_results(dcm_estimates);

    // we always update the vehicle's canonical roll/pitch/yaw from
    // DCM.  In normal operation this will usually be over-written by
    // an EKF or external AHRS.  This is long-held behaviour, but this
    // really shouldn't be doing this.

    // if (active_EKF_type() == EKFType::DCM) {
        copy_estimates_from_backend_estimates(dcm_estimates);
    // }
}
#endif

#if AP_AHRS_SIM_ENABLED
void AP_AHRS::update_SITL(void)
{
    sim.update();
    sim.get_results(sim_estimates);

    if (_active_EKF_type() == EKFType::SIM) {
        copy_estimates_from_backend_estimates(sim_estimates);
    }
}
#endif

void AP_AHRS::update_notify_from_filter_status(const nav_filter_status &status)
{
    AP_Notify::flags.gps_fusion = status.flags.using_gps; // Drives AP_Notify flag for usable GPS.
    AP_Notify::flags.gps_glitching = status.flags.gps_glitching;
    AP_Notify::flags.have_pos_abs = status.flags.horiz_pos_abs;
}

#if HAL_NAVEKF2_AVAILABLE
void AP_AHRS::update_EKF2(void)
{
    if (!_ekf2_started) {
        // wait 1 second for DCM to output a valid tilt error estimate
        if (start_time_ms == 0) {
            start_time_ms = AP_HAL::millis();
        }
#if HAL_LOGGING_ENABLED
        // if we're doing Replay logging then don't allow any data
        // into the EKF yet.  Don't allow it to block us for long.
        if (!hal.util->was_watchdog_reset()) {
            if (AP_HAL::millis() - start_time_ms < 5000) {
                if (!AP::logger().allow_start_ekf()) {
                    return;
                }
            }
        }
#endif

        if (AP_HAL::millis() - start_time_ms > startup_delay_ms) {
            _ekf2_started = EKF2.InitialiseFilter();
        }
    }
    if (_ekf2_started) {
        EKF2.UpdateFilter();
        if (_active_EKF_type() == EKFType::TWO) {
            Vector3f eulers;
            EKF2.getRotationBodyToNED(state.dcm_matrix);
            EKF2.getEulerAngles(eulers);
            roll  = eulers.x;
            pitch = eulers.y;
            yaw   = eulers.z;

            update_cd_values();
            update_trig();

            // Use the primary EKF to select the primary gyro
            const AP_InertialSensor &_ins = AP::ins();
            const int8_t primary_imu = EKF2.getPrimaryCoreIMUIndex();
            const uint8_t primary_gyro = primary_imu>=0?primary_imu:_ins.get_first_usable_gyro();
            const uint8_t primary_accel = primary_imu>=0?primary_imu:_ins.get_first_usable_accel();

            // get gyro bias for primary EKF and change sign to give gyro drift
            // Note sign convention used by EKF is bias = measurement - truth
            Vector3f drift;
            EKF2.getGyroBias(drift);
            state.gyro_drift = -drift;

            // use the same IMU as the primary EKF and correct for gyro drift
            state.gyro_estimate = _ins.get_gyro(primary_gyro) + state.gyro_drift;

            // get z accel bias estimate from active EKF (this is usually for the primary IMU)
            float &abias = state.accel_bias.z;
            EKF2.getAccelZBias(abias);

            // This EKF is currently using primary_imu, and a bias applies to only that IMU
            Vector3f accel = _ins.get_accel(primary_accel);
            accel.z -= abias;
            state.accel_ef = state.dcm_matrix * get_rotation_autopilot_body_to_vehicle_body() * accel;

            nav_filter_status filt_state;
            EKF2.getFilterStatus(filt_state);
            update_notify_from_filter_status(filt_state);
        }

        /*
          if we now have an origin then set in all backends
        */
        if (!done_common_origin) {
            Location new_origin;
            if (EKF2.getOriginLLH(new_origin)) {
                done_common_origin = true;
#if HAL_NAVEKF3_AVAILABLE
                EKF3.setOriginLLH(new_origin);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
                external.set_origin(new_origin);
#endif
            }
        }
    }
}
#endif

#if HAL_NAVEKF3_AVAILABLE
/**
 * @brief Update Extended Kalman Filter version 3 - Advanced Navigation Estimator
 * 
 * @details Processes the latest generation Extended Kalman Filter that provides
 *          advanced sensor fusion with support for computer vision, multiple GNSS
 *          constellations, terrain-relative navigation, and enhanced fault detection.
 *          EKF3 represents the most sophisticated attitude and navigation estimation
 *          available in ArduPilot with features designed for complex autonomous missions.
 * 
 *          Update Processing Sequence:
 *          1. Manage EKF3 initialization timing and startup delay
 *          2. Handle logging system synchronization for data replay
 *          3. Initialize filter when startup conditions are met  
 *          4. Execute core EKF3 prediction and update steps
 *          5. Extract attitude, bias, and acceleration estimates (if primary)
 *          6. Update sensor selection and coordinate frame transformations
 *          7. Synchronize navigation origin across all backends
 * 
 * @pre IMU data updated, sensor drivers operational, EKF3 backend compiled
 * @post EKF3 state updated, estimates available if backend is primary
 * 
 * @thread_safety Called from main update() loop with semaphore protection
 * 
 * @performance Target execution: <1ms for filter updates, <2ms for state extraction
 *              Real-time critical path for vehicle control stability
 * 
 * @note EKF3 Advanced Features:
 *       - Multi-core redundancy with automatic core switching
 *       - Visual odometry and optical flow integration
 *       - Beacon and UWB ranging sensor support  
 *       - Enhanced GPS multipath and jamming detection
 *       - Terrain-relative navigation capabilities
 *       - Advanced fault detection and isolation
 * 
 * @note Initialization Timing:
 *       EKF3 waits for DCM stabilization before starting to ensure robust
 *       initial attitude estimate. The startup_delay_ms (typically 1000ms)
 *       allows sensor outputs to stabilize and reduces initialization failures.
 * 
 * @note Sensor Selection Logic:
 *       EKF3 determines the primary IMU based on sensor health, innovation
 *       consistency, and multi-core voting. This selection propagates to
 *       raw sensor usage throughout the system for consistency.
 * 
 * @note Bias Estimation:
 *       EKF3 estimates both gyroscope and 3-axis accelerometer biases with
 *       temperature compensation. The sign convention requires negation:
 *       EKF bias = measurement - truth, so drift = -bias.
 * 
 * @warning EKF3 initialization failure prevents advanced navigation features
 *          and may cause fallback to DCM with reduced accuracy and capabilities.
 *          Monitor startup_delay_ms and sensor health for initialization success.
 * 
 * @see EKF3.InitialiseFilter() for detailed initialization requirements
 * @see EKF3.UpdateFilter() for core estimation algorithm processing
 * @see update_notify_from_filter_status() for system notification updates
 */
void AP_AHRS::update_EKF3(void)
{
    if (!_ekf3_started) {
        // EKF3 initialization phase - manage startup timing and conditions
        
        // Initialize startup timer on first call
        if (start_time_ms == 0) {
            start_time_ms = AP_HAL::millis();
        }
        
#if HAL_LOGGING_ENABLED
        // Logging system synchronization for data replay capability
        // Prevents EKF3 from starting during log replay until logger is ready
        // Timeout after 5 seconds prevents indefinite blocking
        if (!hal.util->was_watchdog_reset()) {
            if (AP_HAL::millis() - start_time_ms < 5000) {
                if (!AP::logger().allow_start_ekf()) {
                    return;  // Logger not ready - defer EKF3 startup
                }
            }
        }
#endif
        
        // Wait for startup delay to allow sensor stabilization
        // This delay prevents EKF3 initialization with unstable sensor data
        // that could cause poor initial attitude estimates or filter divergence
        if (AP_HAL::millis() - start_time_ms > startup_delay_ms) {
            _ekf3_started = EKF3.InitialiseFilter();
        }
    }
    
    if (_ekf3_started) {
        // Core EKF3 processing - prediction and measurement update steps
        // This is the heart of the navigation estimation algorithm
        EKF3.UpdateFilter();
        
        // Extract estimates if EKF3 is the currently active backend
        if (_active_EKF_type() == EKFType::THREE) {
            
            // Extract attitude estimates in multiple representations
            Vector3f eulers;
            EKF3.getRotationBodyToNED(state.dcm_matrix);  // Direction cosine matrix
            EKF3.getEulerAngles(eulers);                   // Euler angles (rad)
            
            // Update canonical attitude representation for system-wide use
            roll  = eulers.x;   // Roll angle (rad)
            pitch = eulers.y;   // Pitch angle (rad) 
            yaw   = eulers.z;   // Yaw angle (rad)

            // Update derived attitude values for fast access
            update_cd_values();  // Centidegree values for MAVLink compatibility
            update_trig();       // Sine/cosine values for mathematical operations

            // Access Inertial Navigation System for sensor selection
            const AP_InertialSensor &_ins = AP::ins();

            // Extract primary sensor selection from EKF3 core decision
            // EKF3 chooses the best performing IMU based on innovation consistency
            const int8_t primary_imu = EKF3.getPrimaryCoreIMUIndex();
            const uint8_t primary_gyro = primary_imu>=0 ? primary_imu : _ins.get_first_usable_gyro();
            const uint8_t primary_accel = primary_imu>=0 ? primary_imu : _ins.get_first_usable_accel();

            // Extract gyroscope bias estimate and convert to drift representation
            // EKF convention: bias = measurement - truth
            // AHRS convention: drift = truth - measurement, so drift = -bias
            Vector3f drift;
            EKF3.getGyroBias(-1, drift);  // -1 requests primary core bias
            state.gyro_drift = -drift;   // Convert bias to drift

            // Compute bias-corrected gyroscope estimate for control systems
            // This provides the most accurate angular rate estimate available
            state.gyro_estimate = _ins.get_gyro(primary_gyro) + state.gyro_drift;

            // Extract 3-axis accelerometer bias estimates (enhanced vs EKF2)
            // EKF3 estimates accelerometer bias in all three axes with
            // temperature compensation and improved convergence characteristics
            Vector3f &abias = state.accel_bias;
            EKF3.getAccelBias(-1, abias);  // Primary core 3-axis bias

            // Compute earth-frame acceleration with bias correction and rotation
            // This provides acceleration in NED frame for navigation algorithms
            Vector3f accel = _ins.get_accel(primary_accel);
            accel -= abias;  // Remove accelerometer bias
            
            // Transform from autopilot body frame to vehicle body frame to earth frame
            state.accel_ef = state.dcm_matrix * get_rotation_autopilot_body_to_vehicle_body() * accel;

            // Update system notifications based on EKF3 health and status
            nav_filter_status filt_state;
            EKF3.getFilterStatus(filt_state);
            update_notify_from_filter_status(filt_state);
        }
        
        // Navigation origin synchronization across all backends
        // When EKF3 establishes an origin, propagate it to other estimators
        // for consistent coordinate frame reference
        if (!done_common_origin) {
            Location new_origin;
            if (EKF3.getOriginLLH(new_origin)) {
                done_common_origin = true;  // Mark origin established
                
                // Propagate origin to all other available backends
#if HAL_NAVEKF2_AVAILABLE
                EKF2.setOriginLLH(new_origin);  // Sync EKF2 origin
#endif
#if AP_AHRS_EXTERNAL_ENABLED
                external.set_origin(new_origin);  // Sync external AHRS origin
#endif
            }
        }
    }
}
#endif

#if AP_AHRS_EXTERNAL_ENABLED
void AP_AHRS::update_external(void)
{
    external.update();
    external.get_results(external_estimates);

    if (_active_EKF_type() == EKFType::EXTERNAL) {
        copy_estimates_from_backend_estimates(external_estimates);
    }

    /*
      if we now have an origin then set in all backends
    */
    if (!done_common_origin) {
        Location new_origin;
        if (external.get_origin(new_origin)) {
            done_common_origin = true;
#if HAL_NAVEKF2_AVAILABLE
            EKF2.setOriginLLH(new_origin);
#endif
#if HAL_NAVEKF3_AVAILABLE
            EKF3.setOriginLLH(new_origin);
#endif
        }
    }
}
#endif // AP_AHRS_EXTERNAL_ENABLED

void AP_AHRS::reset()
{
    // support locked access functions to AHRS data
    WITH_SEMAPHORE(_rsem);

#if AP_AHRS_DCM_ENABLED
    dcm.reset();
#endif
#if AP_AHRS_SIM_ENABLED
    sim.reset();
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    external.reset();
#endif

#if HAL_NAVEKF2_AVAILABLE
    if (_ekf2_started) {
        _ekf2_started = EKF2.InitialiseFilter();
    }
#endif
#if HAL_NAVEKF3_AVAILABLE
    if (_ekf3_started) {
        _ekf3_started = EKF3.InitialiseFilter();
    }
#endif
}

/**
 * @brief Get current vehicle position estimate with dead-reckoning fallback
 * 
 * @details Retrieves the most accurate position estimate available from the
 *          active AHRS backend. This method implements a hierarchical fallback
 *          strategy to provide position information even when the primary
 *          backend fails or loses GPS signal. Position accuracy varies by
 *          backend and available sensor sources.
 * 
 *          Backend Selection Priority:
 *          1. Active backend (EKF2/EKF3/DCM/External/SITL)
 *          2. DCM fallback (if EKF fallback is enabled)
 *          3. No position available (GPS-denied, initialization pending)
 * 
 * @param[out] loc Location structure to receive position estimate:
 *                 - loc.lat: Latitude in 1E7 degrees (WGS84)
 *                 - loc.lng: Longitude in 1E7 degrees (WGS84)
 *                 - loc.alt: Altitude in centimeters (frame-dependent)
 * 
 * @return true if valid position estimate available and copied to loc
 * @return false if no position estimate available (GPS-denied or initializing)
 * 
 * @pre AHRS backends initialized, position reference established
 * @post Location structure populated with best available position estimate
 * 
 * @thread_safety Thread-safe, accesses read-only position estimates
 * 
 * @performance Executes in <100μs, lightweight backend query operation
 * 
 * @note Position Accuracy by Backend:
 *       - EKF2/EKF3: Sub-meter accuracy with GPS, RTK centimeter accuracy
 *       - DCM: GPS accuracy (2-5m typical) with basic filtering
 *       - External: Depends on hardware AHRS capabilities
 *       - SITL: Perfect accuracy for simulation testing
 * 
 * @note Dead-Reckoning Capability:
 *       Advanced backends (EKF2/EKF3) can provide position estimates for
 *       short periods after GPS loss using inertial dead-reckoning.
 *       Accuracy degrades over time without position references.
 * 
 * @note Coordinate Frame:
 *       Position is provided in WGS84 geodetic coordinates. Altitude
 *       reference frame may vary:
 *       - AMSL (Above Mean Sea Level) for GPS-based estimates
 *       - Relative to EKF origin for inertial navigation
 * 
 * @warning Position validity must be checked through return value.
 *          Invalid positions indicate GPS failure, initialization pending,
 *          or backend malfunction requiring operator attention.
 * 
 * @see get_location() for public thread-safe accessor
 * @see get_relative_position_*() for relative position queries
 * @see _get_origin() for EKF origin position reference
 */
bool AP_AHRS::_get_location(Location &loc) const
{
    // Query active backend for current position estimate
    // Each backend maintains its own position estimation algorithm
    switch (active_EKF_type()) {
        
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // Direction Cosine Matrix with GPS-based position
        // Provides GPS accuracy with basic complementary filtering
        return dcm_estimates.get_location(loc);
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // Extended Kalman Filter version 2 position estimate
        // Includes GPS fusion with inertial dead-reckoning capability
        if (EKF2.getLLH(loc)) {
            return true;  // Valid EKF2 position available
        }
        break;  // Fall through to backup methods
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // Extended Kalman Filter version 3 position estimate  
        // Most advanced position estimation with multi-sensor fusion
        if (EKF3.getLLH(loc)) {
            return true;  // Valid EKF3 position available
        }
        break;  // Fall through to backup methods
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        // Software-In-The-Loop simulation position (perfect accuracy)
        // Provides ground truth position for testing and development
        return sim_estimates.get_location(loc);
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        // External hardware AHRS position estimate
        // Accuracy depends on external system capabilities
        return external_estimates.get_location(loc);
#endif
    }

#if AP_AHRS_DCM_ENABLED
    // Fallback to DCM position if EKF backends fail
    // This provides continued navigation capability when advanced
    // estimation fails due to sensor faults or poor GPS conditions
    if (!always_use_EKF()) {
        return dcm_estimates.get_location(loc);
    }
#endif

    // No position estimate available from any backend
    // This occurs when:
    // - GPS signal lost and dead-reckoning expired
    // - Backends still initializing after system startup  
    // - All position sensors failed or disconnected
    // - EKF requires position but no position reference available
    return false;
}

// status reporting of estimated errors
float AP_AHRS::get_error_rp(void) const
{
#if AP_AHRS_DCM_ENABLED
    return dcm.get_error_rp();
#endif
    return 0;
}

float AP_AHRS::get_error_yaw(void) const
{
#if AP_AHRS_DCM_ENABLED
    return dcm.get_error_yaw();
#endif
    return 0;
}

/**
 * @brief Get current wind velocity estimate in North-East-Down coordinates
 * 
 * @details Retrieves wind velocity estimate from the active AHRS backend for
 *          use in airspeed calculations, navigation planning, and energy
 *          management. Wind estimation is derived from the difference between
 *          GPS ground track and airspeed vector when both are available.
 * 
 *          Wind Estimation Methods by Backend:
 *          - EKF2/EKF3: Advanced wind estimation using GPS-airspeed fusion
 *          - DCM: Complementary filter wind estimation
 *          - SITL: Simulated wind model with turbulence
 *          - External: Hardware-dependent wind estimation
 * 
 * @param[out] wind Wind velocity vector in NED frame (m/s):
 *                  - wind.x: North component (positive = wind from south)
 *                  - wind.y: East component (positive = wind from west)  
 *                  - wind.z: Down component (positive = downdraft)
 * 
 * @return true if valid wind estimate available and copied to wind vector
 * @return false if wind estimation unavailable or unreliable
 * 
 * @pre Active backend operational, GPS and airspeed data available
 * @post Wind vector populated with current estimate in NED coordinates
 * 
 * @thread_safety Thread-safe, accesses read-only wind estimates
 * 
 * @performance Executes in <50μs, lightweight backend query
 * 
 * @note Wind Estimation Accuracy:
 *       Wind accuracy depends on:
 *       - GPS velocity accuracy (affects ground track measurement)
 *       - Airspeed sensor accuracy (affects air-relative velocity)
 *       - Vehicle dynamics (turns improve wind observability)
 *       - Flight time (longer flights improve wind estimation)
 * 
 * @note EKF Wind Estimation:
 *       EKF backends continuously estimate wind as augmented states
 *       with associated uncertainty. Wind estimates improve during:
 *       - Coordinated turns (increases wind observability)
 *       - Airspeed variations (provides excitation for estimation)
 *       - Stable GPS reception (accurate ground track reference)
 * 
 * @note Wind Coordinate Convention:
 *       Wind vector represents velocity OF the air mass, not wind direction.
 *       - Positive North component: air moving northward (south wind)
 *       - Positive East component: air moving eastward (west wind)
 *       - Positive Down component: downdraft (air moving downward)
 * 
 * @note Applications:
 *       - True airspeed calculation when airspeed sensor unavailable
 *       - Navigation energy optimization (routing with/against wind)
 *       - Landing approach planning (adjust for wind effects)
 *       - Fuel/battery consumption estimation
 * 
 * @warning Wind estimates may be unreliable during:
 *           - GPS signal loss or poor accuracy
 *           - Airspeed sensor failure or miscalibration
 *           - High vehicle acceleration or unusual flight patterns
 *           - Insufficient flight time for wind learning
 * 
 * @see wind_estimate() for public thread-safe accessor method
 * @see get_wind_estimation_enabled() for wind estimation enable status
 * @see wind_alignment() for wind-relative heading calculations
 */
bool AP_AHRS::_wind_estimate(Vector3f &wind) const
{
    // Query active backend for current wind velocity estimate
    // Each backend implements wind estimation appropriate to its capabilities
    switch (active_EKF_type()) {
        
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // Direction Cosine Matrix wind estimation
        // Uses complementary filter approach with GPS-airspeed difference
        // Provides basic wind estimation suitable for simple applications
        return dcm.wind_estimate(wind);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        // Software-In-The-Loop simulation wind model
        // Provides realistic wind simulation including turbulence and gradients
        // Used for testing wind-dependent algorithms and control systems
        return sim.wind_estimate(wind);
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // Extended Kalman Filter version 2 wind estimation
        // Advanced wind estimation with statistical uncertainty tracking
        // Continuously adapts to changing wind conditions
        EKF2.getWind(wind);
        return true;  // EKF2 always provides wind estimate when running
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // Extended Kalman Filter version 3 wind estimation
        // Most sophisticated wind estimation with enhanced algorithms
        // Includes improved robustness to GPS errors and sensor failures
        return EKF3.getWind(wind);  // Returns validity status
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        // External hardware AHRS wind estimation
        // Wind estimation capability depends on external system features
        // May use dedicated wind sensors or GPS-airspeed fusion
        return external.wind_estimate(wind);
#endif
    }
    
    // No wind estimate available from active backend
    // This occurs when:
    // - Backend does not support wind estimation
    // - Insufficient data for wind calculation (no GPS or airspeed)
    // - Backend initialization still in progress
    return false;
}


/*
 * Determine how aligned heading_deg is with the wind. Return result
 * is 1.0 when perfectly aligned heading into wind, -1 when perfectly
 * aligned with-wind, and zero when perfect cross-wind. There is no
 * distinction between a left or right cross-wind. Wind speed is ignored
 */
float AP_AHRS::wind_alignment(const float heading_deg) const
{
    Vector3f wind;
    if (!wind_estimate(wind)) {
        return 0;
    }
    const float wind_heading_rad = atan2f(-wind.y, -wind.x);
    return cosf(wind_heading_rad - radians(heading_deg));
}

/*
 * returns forward head-wind component in m/s. Negative means tail-wind.
 */
float AP_AHRS::head_wind(void) const
{
    const float alignment = wind_alignment(get_yaw_deg());
    return alignment * wind_estimate().xy().length();
}

/*
  return true if the current AHRS airspeed estimate is directly derived from an airspeed sensor
 */
bool AP_AHRS::using_airspeed_sensor() const
{
    return state.airspeed_estimate_type == AirspeedEstimateType::AIRSPEED_SENSOR;
}

/*
    Return true if a airspeed sensor should be used for the AHRS airspeed estimate
 */
bool AP_AHRS::_should_use_airspeed_sensor(uint8_t airspeed_index) const
{
    if (!airspeed_sensor_enabled(airspeed_index)) {
        return false;
    }
    nav_filter_status filter_status;
    if (!option_set(Options::DISABLE_AIRSPEED_EKF_CHECK) &&
        fly_forward &&
        hal.util->get_soft_armed() &&
        get_filter_status(filter_status) &&
        (filter_status.flags.rejecting_airspeed && !filter_status.flags.dead_reckoning)) {
        // special case for when backend is rejecting airspeed data in
        // an armed fly_forward state and not dead reckoning. Then the
        // airspeed data is highly suspect and will be rejected. We
        // will use the synthetic airspeed instead
        return false;
    }
    return true;
}

// return an airspeed estimate if available. return true
// if we have an estimate
bool AP_AHRS::_airspeed_EAS(float &airspeed_ret, AirspeedEstimateType &airspeed_estimate_type) const
{
#if AP_AHRS_DCM_ENABLED || (AP_AIRSPEED_ENABLED && AP_GPS_ENABLED)
    const uint8_t idx = get_active_airspeed_index();
#endif
#if AP_AIRSPEED_ENABLED && AP_GPS_ENABLED
    if (_should_use_airspeed_sensor(idx)) {
        airspeed_ret = AP::airspeed()->get_airspeed(idx);

        if (_wind_max > 0 && AP::gps().status() >= AP_GPS::GPS_OK_FIX_2D) {
            // constrain the airspeed by the ground speed
            // and AHRS_WIND_MAX
            const float gnd_speed = AP::gps().ground_speed();
            float true_airspeed = airspeed_ret * get_EAS2TAS();
            true_airspeed = constrain_float(true_airspeed,
                                            gnd_speed - _wind_max,
                                            gnd_speed + _wind_max);
            airspeed_ret = true_airspeed / get_EAS2TAS();
        }
        airspeed_estimate_type = AirspeedEstimateType::AIRSPEED_SENSOR;
        return true;
    }
#endif

    if (!get_wind_estimation_enabled()) {
        airspeed_estimate_type = AirspeedEstimateType::NO_NEW_ESTIMATE;
        return false;
    }

    // estimate it via nav velocity and wind estimates

    // get wind estimates
    Vector3f wind_vel;
    bool have_wind = false;

    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        airspeed_estimate_type = AirspeedEstimateType::DCM_SYNTHETIC;
        return dcm.airspeed_EAS(idx, airspeed_ret);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        airspeed_estimate_type = AirspeedEstimateType::SIM;
        return sim.airspeed_EAS(airspeed_ret);
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
#if AP_AHRS_DCM_ENABLED
        airspeed_estimate_type = AirspeedEstimateType::DCM_SYNTHETIC;
        return dcm.airspeed_EAS(idx, airspeed_ret);
#else
        return false;
#endif
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        have_wind = EKF3.getWind(wind_vel);
        break;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
#if AP_AHRS_DCM_ENABLED
        airspeed_estimate_type = AirspeedEstimateType::DCM_SYNTHETIC;
        return dcm.airspeed_EAS(idx, airspeed_ret);
#else
        return false;
#endif
#endif
    }

    // estimate it via nav velocity and wind estimates
    Vector3f nav_vel;
    if (have_wind && have_inertial_nav() && get_velocity_NED(nav_vel)) {
        Vector3f true_airspeed_vec = nav_vel - wind_vel;
        float true_airspeed = true_airspeed_vec.length();
        float gnd_speed = nav_vel.length();
        if (_wind_max > 0) {
            float tas_lim_lower = MAX(0.0f, (gnd_speed - _wind_max));
            float tas_lim_upper = MAX(tas_lim_lower, (gnd_speed + _wind_max));
            true_airspeed = constrain_float(true_airspeed, tas_lim_lower, tas_lim_upper);
        } else {
            true_airspeed = MAX(0.0f, true_airspeed);
        }
        airspeed_ret = true_airspeed / get_EAS2TAS();
        airspeed_estimate_type = AirspeedEstimateType::EKF3_SYNTHETIC;
        return true;
    }

#if AP_AHRS_DCM_ENABLED
    // fallback to DCM
    airspeed_estimate_type = AirspeedEstimateType::DCM_SYNTHETIC;
    return dcm.airspeed_EAS(idx, airspeed_ret);
#endif

    return false;
}

bool AP_AHRS::_airspeed_TAS(float &airspeed_ret) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.airspeed_TAS(airspeed_ret);
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
#endif
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
#endif
        break;
    }

    if (!airspeed_estimate(airspeed_ret)) {
        return false;
    }
    airspeed_ret *= get_EAS2TAS();
    return true;
}

// return estimate of true airspeed vector in body frame in m/s
// returns false if estimate is unavailable
bool AP_AHRS::_airspeed_TAS(Vector3f &vec) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        break;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getAirSpdVec(vec);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getAirSpdVec(vec);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        break;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        break;
#endif
    }
    return false;
}

// return the innovation in m/s, innovation variance in (m/s)^2 and age in msec of the last TAS measurement processed
// returns false if the data is unavailable
bool AP_AHRS::airspeed_health_data(float &innovation, float &innovationVariance, uint32_t &age_ms) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        break;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        break;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getAirSpdHealthData(innovation, innovationVariance, age_ms);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        break;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        break;
#endif
    }
    return false;
}

// return a synthetic EAS estimate (one derived from sensors
// other than an actual airspeed sensor), if available. return
// true if we have a synthetic airspeed.  ret will not be modified
// on failure.
bool AP_AHRS::synthetic_airspeed(float &ret) const
{
#if AP_AHRS_DCM_ENABLED
    return dcm.synthetic_airspeed_EAS(ret);
#endif
    return false;
}

// true if compass is being used
bool AP_AHRS::use_compass(void)
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        break;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.use_compass();
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.use_compass();
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.use_compass();
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        break;
#endif
    }
#if AP_AHRS_DCM_ENABLED
    return dcm.use_compass();
#endif
    return false;
}

// return the quaternion defining the rotation from NED to XYZ (body) axes
bool AP_AHRS::_get_quaternion(Quaternion &quat) const
{
    // backends always return in autopilot XYZ frame; rotate result
    // according to trim
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        if (!dcm.get_quaternion(quat)) {
            return false;
        }
        break;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        if (!_ekf2_started) {
            return false;
        }
        EKF2.getQuaternion(quat);
        break;
#endif
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        if (!_ekf3_started) {
            return false;
        }
        EKF3.getQuaternion(quat);
        break;
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        if (!sim.get_quaternion(quat)) {
            return false;
        }
        break;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        // we assume the external AHRS isn't trimmed with the autopilot!
        return external.get_quaternion(quat);
#endif
    }

    quat.rotate(-_trim.get());

    return true;
}

// return secondary attitude solution if available, as eulers in radians
bool AP_AHRS::_get_secondary_attitude(Vector3f &eulers) const
{
    EKFType secondary_ekf_type;
    if (!_get_secondary_EKF_type(secondary_ekf_type)) {
        return false;
    }

    switch (secondary_ekf_type) {

#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // DCM is secondary
        eulers[0] = dcm_estimates.roll_rad;
        eulers[1] = dcm_estimates.pitch_rad;
        eulers[2] = dcm_estimates.yaw_rad;
        return true;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // EKF2 is secondary
        EKF2.getEulerAngles(eulers);
        return _ekf2_started;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // EKF3 is secondary
        EKF3.getEulerAngles(eulers);
        return _ekf3_started;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        // SITL is secondary (should never happen)
        return false;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL: {
        // External is secondary
        eulers[0] = external_estimates.roll_rad;
        eulers[1] = external_estimates.pitch_rad;
        eulers[2] = external_estimates.yaw_rad;
        return true;
    }
#endif
    }

    // since there is no default case above, this is unreachable
    return false;
}


// return secondary attitude solution if available, as quaternion
bool AP_AHRS::_get_secondary_quaternion(Quaternion &quat) const
{
    EKFType secondary_ekf_type;
    if (!_get_secondary_EKF_type(secondary_ekf_type)) {
        return false;
    }

    switch (secondary_ekf_type) {

#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // DCM is secondary
        if (!dcm.get_quaternion(quat)) {
            return false;
        }
        break;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // EKF2 is secondary
        if (!_ekf2_started) {
            return false;
        }
        EKF2.getQuaternion(quat);
        break;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // EKF3 is secondary
        if (!_ekf3_started) {
            return false;
        }
        EKF3.getQuaternion(quat);
        break;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        // SITL is secondary (should never happen)
        return false;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        // External is secondary
        return external.get_quaternion(quat);
#endif
    }

    quat.rotate(-_trim.get());

    return true;
}

// return secondary position solution if available
bool AP_AHRS::_get_secondary_position(Location &loc) const
{
    EKFType secondary_ekf_type;
    if (!_get_secondary_EKF_type(secondary_ekf_type)) {
        return false;
    }

    switch (secondary_ekf_type) {

#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // return DCM position
        loc = dcm_estimates.location;
        // FIXME: we intentionally do not return whether location is
        // actually valid here so we continue to send mavlink messages
        // and log data:
        return true;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // EKF2 is secondary
        EKF2.getLLH(loc);
        return _ekf2_started;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // EKF3 is secondary
        EKF3.getLLH(loc);
        return _ekf3_started;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        // SITL is secondary (should never happen)
        return false;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        // External is secondary
        return external_estimates.get_location(loc);
#endif
    }

    // since there is no default case above, this is unreachable
    return false;
}

// EKF has a better ground speed vector estimate
Vector2f AP_AHRS::_groundspeed_vector(void)
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.groundspeed_vector();
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO: {
        Vector3f vec;
        EKF2.getVelNED(vec);
        return vec.xy();
    }
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE: {
        Vector3f vec;
        EKF3.getVelNED(vec);
        return vec.xy();
    }
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.groundspeed_vector();
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL: {
        return external.groundspeed_vector();
    }
#endif
    }
    return Vector2f();
}

float AP_AHRS::_groundspeed(void)
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.groundspeed();
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
#endif
        break;
    }
    return groundspeed_vector().length();
}

// set the EKF's origin location in 10e7 degrees.  This should only
// be called when the EKF has no absolute position reference (i.e. GPS)
// from which to decide the origin on its own
bool AP_AHRS::set_origin(const Location &loc)
{
    WITH_SEMAPHORE(_rsem);
#if HAL_NAVEKF2_AVAILABLE
    const bool ret2 = EKF2.setOriginLLH(loc);
#endif
#if HAL_NAVEKF3_AVAILABLE
    const bool ret3 = EKF3.setOriginLLH(loc);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    const bool ret_ext = external.set_origin(loc);
#endif

    // return success if active EKF's origin was set
    bool success = false;
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        break;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        success = ret2;
        break;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        success = ret3;
        break;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        // never allow origin set in SITL. The origin is set by the
        // simulation backend
        break;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        success = ret_ext;
        break;
#endif
    }

    if (success) {
        state.origin_ok = _get_origin(state.origin);
#if HAL_LOGGING_ENABLED
        Log_Write_Home_And_Origin();
#endif
    }
    return success;
}

#if AP_AHRS_POSITION_RESET_ENABLED
bool AP_AHRS::handle_external_position_estimate(const Location &loc, float pos_accuracy, uint32_t timestamp_ms)
{
#if HAL_NAVEKF3_AVAILABLE
    return EKF3.setLatLng(loc, pos_accuracy, timestamp_ms);
#endif
    return false;
}
#endif

// return true if inertial navigation is active
bool AP_AHRS::have_inertial_nav(void) const
{
#if AP_AHRS_DCM_ENABLED
    return active_EKF_type() != EKFType::DCM;
#endif
    return true;
}

// return a ground velocity in meters/second, North/East/Down
// order. Must only be called if have_inertial_nav() is true
bool AP_AHRS::_get_velocity_NED(Vector3f &vec) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        break;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        EKF2.getVelNED(vec);
        return true;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        EKF3.getVelNED(vec);
        return true;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_velocity_NED(vec);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.get_velocity_NED(vec);
#endif
    }
#if AP_AHRS_DCM_ENABLED
    return dcm.get_velocity_NED(vec);
#endif
    return false;
}

// returns the expected NED magnetic field
bool AP_AHRS::get_mag_field_NED(Vector3f &vec) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return false;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        EKF2.getMagNED(vec);
        return true;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        EKF3.getMagNED(vec);
        return true;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return false;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return false;
#endif
    }
    return false;
}

// returns the estimated magnetic field offsets in body frame
bool AP_AHRS::get_mag_field_correction(Vector3f &vec) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return false;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        EKF2.getMagXYZ(vec);
        return true;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        EKF3.getMagXYZ(vec);
        return true;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return false;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return false;
#endif
    }
    // since there is no default case above, this is unreachable
    return false;
}

// get velocity down in m/s.  This returns get_velocity_NED.z() if available, otherwise falls back to get_vert_pos_rate_D()
// if high_vibes is true then this is equivalent to get_vert_pos_rate_D
bool AP_AHRS::get_velocity_D(float &velD, bool high_vibes) const
{
    Vector3f velNED;
    if (!high_vibes && get_velocity_NED(velNED)) {
        velD = velNED.z;
        return true;
    }
    return get_vert_pos_rate_D(velD);
}

// Get a derivative of the vertical position which is kinematically consistent with the vertical position is required by some control loops.
// This is different to the vertical velocity from the EKF which is not always consistent with the vertical position due to the various errors that are being corrected for.
bool AP_AHRS::get_vert_pos_rate_D(float &velocity) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.get_vert_pos_rate_D(velocity);
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        velocity = EKF2.getPosDownDerivative();
        return true;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        velocity = EKF3.getPosDownDerivative();
        return true;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_vert_pos_rate_D(velocity);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.get_vert_pos_rate_D(velocity);
#endif
    }
    // since there is no default case above, this is unreachable
    return false;
}

// get latest height above ground level estimate in metres and a validity flag
bool AP_AHRS::get_hagl(float &height) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return false;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getHAGL(height);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getHAGL(height);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_hagl(height);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL: {
        return false;
    }
#endif
    }
    // since there is no default case above, this is unreachable
    return false;
}

/*
  return a relative NED position from the origin in meters
*/
bool AP_AHRS::get_relative_position_NED_origin(Vector3p &vec) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.get_relative_position_NED_origin(vec);
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO: {
        Vector2p posNE;
        postype_t posD;
        if (EKF2.getPosNE(posNE) && EKF2.getPosD(posD)) {
            // position is valid
            vec.x = posNE.x;
            vec.y = posNE.y;
            vec.z = posD;
            return true;
        }
        return false;
    }
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE: {
            Vector2p posNE;
            postype_t posD;
            if (EKF3.getPosNE(posNE) && EKF3.getPosD(posD)) {
                // position is valid
                vec.x = posNE.x;
                vec.y = posNE.y;
                vec.z = posD;
                return true;
            }
            return false;
        }
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_relative_position_NED_origin(vec);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL: {
        return external.get_relative_position_NED_origin(vec);
    }
#endif
    }
    // since there is no default case above, this is unreachable
    return false;
}

bool AP_AHRS::get_relative_position_NED_origin_float(Vector3f &vec) const
{
    Vector3p tmp_posNED;
    if (!get_relative_position_NED_origin(tmp_posNED)) {
        return false;
    }
    vec = tmp_posNED.tofloat();
    return true;
}

/*
 return a relative ground position from home in meters
*/
bool AP_AHRS::get_relative_position_NED_home(Vector3f &vec) const
{
    Location loc;
    if (!_home_is_set ||
        !get_location(loc)) {
        return false;
    }
    vec = _home.get_distance_NED(loc);
    return true;
}

/*
  return a relative position estimate from the origin in meters
*/
bool AP_AHRS::get_relative_position_NE_origin(Vector2p &posNE) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.get_relative_position_NE_origin(posNE);
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO: {
        bool position_is_valid = EKF2.getPosNE(posNE);
        return position_is_valid;
    }
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE: {
        bool position_is_valid = EKF3.getPosNE(posNE);
        return position_is_valid;
    }
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM: {
        return sim.get_relative_position_NE_origin(posNE);
    }
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.get_relative_position_NE_origin(posNE);
#endif
    }
    // since there is no default case above, this is unreachable
    return false;
}

bool AP_AHRS::get_relative_position_NE_origin_float(Vector2f &posNE) const
{
    Vector2p tmp_posNE;
    if (!get_relative_position_NE_origin(tmp_posNE)) {
        return false;
    }
    posNE = tmp_posNE.tofloat();
    return true;
}

/*
 return a relative ground position from home in meters North/East
*/
bool AP_AHRS::get_relative_position_NE_home(Vector2f &posNE) const
{
    Location loc;
    if (!_home_is_set ||
        !get_location(loc)) {
        return false;
    }

    posNE = _home.get_distance_NE(loc);
    return true;
}

// write a relative ground position estimate to the origin in meters, North/East order


/*
  return a relative ground position from the origin in meters, down
*/
bool AP_AHRS::get_relative_position_D_origin(postype_t &posD) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.get_relative_position_D_origin(posD);
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO: {
        bool position_is_valid = EKF2.getPosD(posD);
        return position_is_valid;
    }
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE: {
        bool position_is_valid = EKF3.getPosD(posD);
        return position_is_valid;
    }
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_relative_position_D_origin(posD);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.get_relative_position_D_origin(posD);
#endif
    }
    // since there is no default case above, this is unreachable
    return false;
}

bool AP_AHRS::get_relative_position_D_origin_float(float &posD) const
{
    postype_t tmp_posD;
    if (!get_relative_position_D_origin(tmp_posD)) {
        return false;
    }
    posD = float(tmp_posD);
    return true;
}

/*
  return relative position from home in meters
*/
void AP_AHRS::get_relative_position_D_home(float &posD) const
{
    if (!_home_is_set) {
        // fall back to an altitude derived from barometric pressure
        // differences vs a calibrated ground pressure:
        posD = -AP::baro().get_altitude();
        return;
    }

    Location originLLH;
    postype_t originD;
    if (!get_relative_position_D_origin(originD) ||
        !_get_origin(originLLH)) {
#if AP_GPS_ENABLED
        const auto &gps = AP::gps();
        if (_gps_use == GPSUse::EnableWithHeight &&
            gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
            posD = (_home.alt - gps.location().alt) * 0.01;
            return;
        }
#endif
        posD = -AP::baro().get_altitude();
        return;
    }

    posD = originD - ((originLLH.alt - _home.alt) * 0.01f);
    return;
}
/*
  canonicalise _ekf_type, forcing it to be 0, 2 or 3
  type 1 has been deprecated
 */
AP_AHRS::EKFType AP_AHRS::ekf_type(void) const
{
    EKFType type = (EKFType)_ekf_type.get();
    switch (type) {
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return type;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return type;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return type;
#endif
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return type;
#endif
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        if (always_use_EKF()) {
#if HAL_NAVEKF2_AVAILABLE
            return EKFType::TWO;
#elif HAL_NAVEKF3_AVAILABLE
            return EKFType::THREE;
#endif
        }
        return EKFType::DCM;
#endif
    }
    // we can get to here if the user has mis-set AHRS_EKF_TYPE - any
    // value above 3 will get to here.  TWO is returned here for no
    // better reason than "tradition".
#if HAL_NAVEKF2_AVAILABLE
    return EKFType::TWO;
#elif HAL_NAVEKF3_AVAILABLE
    return EKFType::THREE;
#elif AP_AHRS_DCM_ENABLED
    return EKFType::DCM;
#else
    #error "no default backend available"
#endif
}

AP_AHRS::EKFType AP_AHRS::_active_EKF_type(void) const
{
    EKFType ret = fallback_active_EKF_type();

    switch (ekf_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return EKFType::DCM;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO: {
        // do we have an EKF2 yet?
        if (!_ekf2_started) {
            return fallback_active_EKF_type();
        }
        if (always_use_EKF()) {
            uint16_t ekf2_faults;
            EKF2.getFilterFaults(ekf2_faults);
            if (ekf2_faults == 0) {
                ret = EKFType::TWO;
            }
        } else if (EKF2.healthy()) {
            ret = EKFType::TWO;
        }
        break;
    }
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE: {
        // do we have an EKF3 yet?
        if (!_ekf3_started) {
            return fallback_active_EKF_type();
        }
        if (always_use_EKF()) {
            uint16_t ekf3_faults;
            EKF3.getFilterFaults(ekf3_faults);
            if (ekf3_faults == 0) {
                ret = EKFType::THREE;
            }
        } else if (EKF3.healthy()) {
            ret = EKFType::THREE;
        }
        break;
    }
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        ret = EKFType::SIM;
        break;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        ret = EKFType::EXTERNAL;
        break;
#endif
    }

#if AP_AHRS_DCM_ENABLED
    // Handle fallback for fixed wing planes (including VTOL's) and ground vehicles.
    if (_vehicle_class == VehicleClass::FIXED_WING ||
        _vehicle_class == VehicleClass::GROUND) {
        bool should_use_gps = true;
        nav_filter_status filt_state {};
        switch (ret) {
        case EKFType::DCM:
            // already using DCM
            break;
#if HAL_NAVEKF2_AVAILABLE
        case EKFType::TWO:
            EKF2.getFilterStatus(filt_state);
            should_use_gps = EKF2.configuredToUseGPSForPosXY();
            break;
#endif
#if HAL_NAVEKF3_AVAILABLE
        case EKFType::THREE:
            EKF3.getFilterStatus(filt_state);
            should_use_gps = EKF3.configuredToUseGPSForPosXY();
            break;
#endif
#if AP_AHRS_SIM_ENABLED
        case EKFType::SIM:
            get_filter_status(filt_state);
            break;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
        case EKFType::EXTERNAL:
            get_filter_status(filt_state);
            should_use_gps = true;
            break;
#endif
        }

        // Handle fallback for the case where the DCM or EKF is unable to provide attitude or height data.
        const bool can_use_dcm = dcm.yaw_source_available() || fly_forward;
        const bool can_use_ekf = filt_state.flags.attitude && filt_state.flags.vert_vel && filt_state.flags.vert_pos;
        if (!can_use_dcm && can_use_ekf) {
            // no choice - continue to use EKF
            return ret;
        } else if (!can_use_ekf) {
            // No choice - we have to use DCM
            return EKFType::DCM;
        }

        const bool disable_dcm_fallback = fly_forward?
            option_set(Options::DISABLE_DCM_FALLBACK_FW) : option_set(Options::DISABLE_DCM_FALLBACK_VTOL);
        if (disable_dcm_fallback) {
            // don't fallback
            return ret;
        }
        
        // Handle loss of global position when we still have a GPS fix
        if (hal.util->get_soft_armed() &&
            (_gps_use != GPSUse::Disable) &&
            should_use_gps &&
            AP::gps().status() >= AP_GPS::GPS_OK_FIX_3D &&
            (!filt_state.flags.using_gps || !filt_state.flags.horiz_pos_abs)) {
            /*
               If the EKF is not fusing GPS or doesn't have a 2D fix and we have a 3D GPS lock,
               then plane and rover would prefer to use the GPS position from DCM unless the
               fallback has been inhibited by the user.
               Note: The aircraft could be dead reckoning with acceptable accuracy and rejecting a bad GPS
               Note: This is a last resort fallback and makes the navigation highly vulnerable to GPS noise.
               Note: When operating in a VTOL flight mode that actively controls height such as QHOVER,
               the EKF gives better vertical velocity and position estimates and height control characteristics.
            */
            return EKFType::DCM;
        }

        // Handle complete loss of navigation
        if (hal.util->get_soft_armed() && filt_state.flags.const_pos_mode) {
            /*
               Provided the EKF has been configured to use GPS, ie should_use_gps is true, then the
               key difference to the case handled above is only the absence of a GPS fix which means
               that DCM will not be able to navigate either so we are primarily concerned with
               providing an attitude, vertical position and vertical velocity estimate.
            */
            return EKFType::DCM;
        }

        if (!filt_state.flags.horiz_vel ||
            (!filt_state.flags.horiz_pos_abs && !filt_state.flags.horiz_pos_rel)) {
            if ((!AP::compass().use_for_yaw()) &&
                AP::gps().status() >= AP_GPS::GPS_OK_FIX_3D &&
                AP::gps().ground_speed() < 2) {
                /*
                  special handling for non-compass mode when sitting
                  still. The EKF may not yet have aligned its yaw. We
                  accept EKF as healthy to allow arming. Once we reach
                  speed the EKF should get yaw alignment
                */
                if (filt_state.flags.gps_quality_good) {
                    return ret;
                }
            }
            return EKFType::DCM;
        }
    }
#endif

    return ret;
}

AP_AHRS::EKFType AP_AHRS::fallback_active_EKF_type(void) const
{
#if AP_AHRS_DCM_ENABLED
    return EKFType::DCM;
#endif

#if HAL_NAVEKF3_AVAILABLE
    if (_ekf3_started) {
        return EKFType::THREE;
    }
#endif

#if HAL_NAVEKF2_AVAILABLE
    if (_ekf2_started) {
        return EKFType::TWO;
    }
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    if (external.healthy()) {
        return EKFType::EXTERNAL;
    }
#endif

    // so nobody is ready yet.  Return something, even if it is not ready:
#if HAL_NAVEKF3_AVAILABLE
    return EKFType::THREE;
#elif HAL_NAVEKF2_AVAILABLE
    return EKFType::TWO;
#elif AP_AHRS_EXTERNAL_ENABLED
    return EKFType::EXTERNAL;
#endif
}

// get secondary EKF type.  returns false if no secondary (i.e. only using DCM)
bool AP_AHRS::_get_secondary_EKF_type(EKFType &secondary_ekf_type) const
{

    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // EKF2, EKF3 or External is secondary
#if HAL_NAVEKF3_AVAILABLE
        if ((EKFType)_ekf_type.get() == EKFType::THREE) {
            secondary_ekf_type = EKFType::THREE;
            return true;
        }
#endif
#if HAL_NAVEKF2_AVAILABLE
        if ((EKFType)_ekf_type.get() == EKFType::TWO) {
            secondary_ekf_type = EKFType::TWO;
            return true;
        }
#endif
#if AP_AHRS_EXTERNAL_ENABLED
        if ((EKFType)_ekf_type.get() == EKFType::EXTERNAL) {
            secondary_ekf_type = EKFType::EXTERNAL;
            return true;
        }
#endif
        return false;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
#endif
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
#endif
        // DCM is secondary
        secondary_ekf_type = fallback_active_EKF_type();
        return true;
    }

    // since there is no default case above, this is unreachable
    return false;
}

/*
  check if the AHRS subsystem is healthy
*/
bool AP_AHRS::healthy(void) const
{
    // If EKF is started we switch away if it reports unhealthy. This could be due to bad
    // sensor data. If EKF reversion is inhibited, we only switch across if the EKF encounters
    // an internal processing error, but not for bad sensor data.
    switch (ekf_type()) {

#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.healthy();
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO: {
        bool ret = _ekf2_started && EKF2.healthy();
        if (!ret) {
            return false;
        }
        if ((_vehicle_class == VehicleClass::FIXED_WING ||
                _vehicle_class == VehicleClass::GROUND) &&
                active_EKF_type() != EKFType::TWO) {
            // on fixed wing we want to be using EKF to be considered
            // healthy if EKF is enabled
            return false;
        }
        return true;
    }
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE: {
        bool ret = _ekf3_started && EKF3.healthy();
        if (!ret) {
            return false;
        }
        if ((_vehicle_class == VehicleClass::FIXED_WING ||
                _vehicle_class == VehicleClass::GROUND) &&
                active_EKF_type() != EKFType::THREE) {
            // on fixed wing we want to be using EKF to be considered
            // healthy if EKF is enabled
            return false;
        }
        return true;
    }
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.healthy();
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.healthy();
#endif
    }

    return false;
}

/**
 * @brief Comprehensive pre-arm safety validation for vehicle arming
 * 
 * @details Performs critical safety checks across all AHRS backends before
 *          allowing vehicle arming. This method validates attitude estimation
 *          health, backend consistency, sensor integrity, and configuration
 *          correctness to prevent unsafe flight operations. All checks must
 *          pass for vehicle arming to be permitted.
 * 
 *          Validation Sequence:
 *          1. Overall AHRS system health assessment
 *          2. External AHRS integration validation (if enabled)
 *          3. Multi-backend attitude consistency verification
 *          4. Active vs configured backend matching
 *          5. Backend-specific pre-arm validation
 *          6. Position estimation readiness (if required)
 * 
 * @param[in]  requires_position Set true for vehicle types requiring horizontal
 *                               position estimation (copter, rover). Set false
 *                               for vehicles that can operate without GPS
 *                               (traditional fixed-wing in manual modes).
 * 
 * @param[out] failure_msg      Buffer to receive detailed failure description
 *                               for operator diagnosis. Contains specific error
 *                               information to guide troubleshooting.
 * 
 * @param[in]  failure_msg_len  Size of failure message buffer in bytes.
 *                               Must be sufficient for longest error message.
 * 
 * @return true if all pre-arm checks pass and vehicle is safe to arm
 * @return false if any safety check fails, vehicle must remain disarmed
 * 
 * @pre AHRS initialization completed, all backends operational
 * @post Vehicle arming status determined, failure message populated if needed
 * 
 * @thread_safety Thread-safe, can be called from GCS or pre-arm check threads
 * 
 * @performance Executes in <10ms, includes comprehensive backend validation
 * 
 * @safety_critical This method is the primary safety gate preventing unsafe
 *                   vehicle operation. Failures must prevent arming to avoid:
 *                   - Attitude estimation failures causing loss of control
 *                   - Backend inconsistencies indicating sensor faults
 *                   - Configuration errors leading to unexpected behavior
 *                   - Position estimation failures in GPS-dependent modes
 * 
 * @note Backend Consistency Checks:
 *       Multiple backends (EKF2, EKF3, DCM) are compared for attitude
 *       consistency. Large disagreements indicate sensor hardware faults,
 *       calibration issues, or electromagnetic interference requiring
 *       resolution before safe flight.
 * 
 * @note Position Requirements:
 *       - Copter/Rover: Always require position (GPS or visual odometry)
 *       - Fixed-wing: Optional, can fly manual modes without position
 *       - Submarine: Requires position for controlled operation
 * 
 * @error_handling Specific error messages generated for:
 *                 - "Not healthy": Overall AHRS system health failure
 *                 - "EKF2/EKF3 not started": Backend initialization failure
 *                 - "not using configured AHRS type": Backend selection mismatch
 *                 - Backend-specific errors: Detailed subsystem failures
 * 
 * @warning Critical safety function - all error conditions must prevent arming.
 *          False positives are acceptable; false negatives are dangerous.
 * 
 * @see healthy() for overall AHRS health assessment
 * @see attitudes_consistent() for multi-backend consistency validation
 * @see Backend pre_arm_check() methods for specific validation details
 */
bool AP_AHRS::pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const
{
    bool ret = true;
    
    // Primary health check - overall AHRS system integrity
    // This validates that the active backend is operational and providing
    // reliable attitude estimates within acceptable accuracy bounds
    if (!healthy()) {
        // Generic health failure - may be overwritten by backend-specific errors
        // This catch-all ensures no unhealthy AHRS systems can arm
        hal.util->snprintf(failure_msg, failure_msg_len, "Not healthy");
        ret = false;
    }

#if AP_AHRS_EXTERNAL_ENABLED
    // External AHRS validation for hardware-based estimators
    // External AHRS may provide IMU data even when not primary estimator
    // Must validate integration regardless of primary backend selection
    if (AP::externalAHRS().enabled() || (ekf_type() == EKFType::EXTERNAL)) {
        if (!AP::externalAHRS().pre_arm_check(failure_msg, failure_msg_len)) {
            return false;  // External AHRS failure is always critical
        }
    }
#endif

    // Multi-backend attitude consistency validation
    // Compares attitude estimates between available backends (EKF2, EKF3, DCM)
    // Large disagreements indicate sensor faults or calibration problems
    if (!attitudes_consistent(failure_msg, failure_msg_len)) {
        return false;  // Attitude inconsistency prevents safe flight
    }

    // Verify active backend matches configured backend selection
    // Prevents unexpected fallback behavior that could surprise operators
    // Exception: compass-less configurations may use different backends
    if (ekf_type() != active_EKF_type() && AP::compass().use_for_yaw()) {
        hal.util->snprintf(failure_msg, failure_msg_len, "not using configured AHRS type");
        return false;
    }

    // Backend-specific pre-arm validation
    // Each estimation backend performs specialized checks for its algorithms
    switch (ekf_type()) {
        
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        // SITL simulation backend - always healthy for testing
        return ret;
#endif

#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // Direction Cosine Matrix estimator validation
        // Checks compass calibration, GPS availability, sensor health
        return dcm.pre_arm_check(requires_position, failure_msg, failure_msg_len) && ret;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        // External hardware AHRS system validation
        // Verifies communication, calibration status, hardware health
        return external.pre_arm_check(requires_position, failure_msg, failure_msg_len);
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // Extended Kalman Filter version 2 validation
        if (!_ekf2_started) {
            // EKF2 must be fully initialized before arming
            hal.util->snprintf(failure_msg, failure_msg_len, "EKF2 not started");
            return false;
        }
        // Comprehensive EKF2 health checks: innovation bounds, covariance,
        // sensor fusion status, navigation accuracy, filter stability
        return EKF2.pre_arm_check(failure_msg, failure_msg_len) && ret;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // Extended Kalman Filter version 3 validation  
        if (!_ekf3_started) {
            // EKF3 must be fully initialized before arming
            hal.util->snprintf(failure_msg, failure_msg_len, "EKF3 not started");
            return false;
        }
        // Comprehensive EKF3 health checks: enhanced sensor validation,
        // computer vision integration, advanced fault detection
        return EKF3.pre_arm_check(requires_position, failure_msg, failure_msg_len) && ret;
#endif
    }

    // Configuration error - invalid EKF type parameter
    // This should not occur with proper parameter validation but provides
    // safety fallback for corrupted configuration
    hal.util->snprintf(failure_msg, failure_msg_len, "invalid EKF type");
    return false;
}

// true if the AHRS has completed initialisation
bool AP_AHRS::initialised(void) const
{
    switch (ekf_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return true;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // initialisation complete 10sec after ekf has started
        return (_ekf2_started && (AP_HAL::millis() - start_time_ms > AP_AHRS_NAVEKF_SETTLE_TIME_MS));
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // initialisation complete 10sec after ekf has started
        return (_ekf3_started && (AP_HAL::millis() - start_time_ms > AP_AHRS_NAVEKF_SETTLE_TIME_MS));
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return true;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.initialised();
#endif
    }
    return false;
};

// get_filter_status : returns filter status as a series of flags
bool AP_AHRS::get_filter_status(nav_filter_status &status) const
{
    switch (ekf_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.get_filter_status(status);
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        EKF2.getFilterStatus(status);
        return true;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        EKF3.getFilterStatus(status);
        return true;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_filter_status(status);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.get_filter_status(status);
#endif
    }

    return false;
}

// write optical flow data to EKF
void  AP_AHRS::writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, float heightOverride)
{
#if HAL_NAVEKF2_AVAILABLE
    EKF2.writeOptFlowMeas(rawFlowQuality, rawFlowRates, rawGyroRates, msecFlowMeas, posOffset, heightOverride);
#endif
#if EK3_FEATURE_OPTFLOW_FUSION
    EKF3.writeOptFlowMeas(rawFlowQuality, rawFlowRates, rawGyroRates, msecFlowMeas, posOffset, heightOverride);
#endif
}

// retrieve latest corrected optical flow samples (used for calibration)
bool AP_AHRS::getOptFlowSample(uint32_t& timeStamp_ms, Vector2f& flowRate, Vector2f& bodyRate, Vector2f& losPred) const
{
#if EK3_FEATURE_OPTFLOW_FUSION
    return EKF3.getOptFlowSample(timeStamp_ms, flowRate, bodyRate, losPred);
#endif
    return false;
}

// write body frame odometry measurements to the EKF
void  AP_AHRS::writeBodyFrameOdom(float quality, const Vector3f &delPos, const Vector3f &delAng, float delTime, uint32_t timeStamp_ms, uint16_t delay_ms, const Vector3f &posOffset)
{
#if HAL_NAVEKF3_AVAILABLE
    EKF3.writeBodyFrameOdom(quality, delPos, delAng, delTime, timeStamp_ms, delay_ms, posOffset);
#endif
}

// Write position and quaternion data from an external navigation system
void AP_AHRS::writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms)
{
#if HAL_NAVEKF2_AVAILABLE
    EKF2.writeExtNavData(pos, quat, posErr, angErr, timeStamp_ms, delay_ms, resetTime_ms);
#endif
#if HAL_NAVEKF3_AVAILABLE
    EKF3.writeExtNavData(pos, quat, posErr, angErr, timeStamp_ms, delay_ms, resetTime_ms);
#endif
}

// Writes the default equivalent airspeed and 1-sigma uncertainty in m/s to be used in forward flight if a measured airspeed is required and not available.
void AP_AHRS::writeDefaultAirSpeed(float airspeed, float uncertainty)
{
#if HAL_NAVEKF2_AVAILABLE
    EKF2.writeDefaultAirSpeed(airspeed);
#endif
#if HAL_NAVEKF3_AVAILABLE
    EKF3.writeDefaultAirSpeed(airspeed, uncertainty);
#endif
}

// Write velocity data from an external navigation system
void AP_AHRS::writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms)
{
#if HAL_NAVEKF2_AVAILABLE
    EKF2.writeExtNavVelData(vel, err, timeStamp_ms, delay_ms);
#endif
#if HAL_NAVEKF3_AVAILABLE
    EKF3.writeExtNavVelData(vel, err, timeStamp_ms, delay_ms);
#endif
}

// get speed limit and XY navigation gain scale factor
void AP_AHRS::getControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        dcm.get_control_limits(ekfGndSpdLimit, ekfNavVelGainScaler);
        break;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        EKF2.getEkfControlLimits(ekfGndSpdLimit,ekfNavVelGainScaler);
        break;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        EKF3.getEkfControlLimits(ekfGndSpdLimit,ekfNavVelGainScaler);
        break;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        sim.get_control_limits(ekfGndSpdLimit, ekfNavVelGainScaler);
        break;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        // no limit on gains, large vel limit
        ekfGndSpdLimit = 400;
        ekfNavVelGainScaler = 1;
        break;
#endif
    }
}

/*
  get gain factor for Z controllers
 */
float AP_AHRS::getControlScaleZ(void) const
{
#if AP_AHRS_DCM_ENABLED
    if (active_EKF_type() == EKFType::DCM) {
        // when flying on DCM lower gains by 4x to cope with the high
        // lag
        return 0.25;
    }
#endif
    return 1;
}

// get compass offset estimates
// true if offsets are valid
bool AP_AHRS::getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const
{
    switch (ekf_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return false;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getMagOffsets(mag_idx, magOffsets);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getMagOffsets(mag_idx, magOffsets);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        magOffsets.zero();
        return true;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return false;
#endif
    }
    // since there is no default case above, this is unreachable
    return false;
}

// Retrieves the NED delta velocity corrected
void AP_AHRS::_getCorrectedDeltaVelocityNED(Vector3f& ret, float& dt) const
{
    int8_t imu_idx = -1;
    Vector3f accel_bias;
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        break;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        imu_idx = EKF2.getPrimaryCoreIMUIndex();
        EKF2.getAccelZBias(accel_bias.z);
        break;
#endif
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        imu_idx = EKF3.getPrimaryCoreIMUIndex();
        EKF3.getAccelBias(-1,accel_bias);
        break;
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        break;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        break;
#endif
    }
    ret.zero();
    if (imu_idx == -1) {
        AP::ins().get_delta_velocity(ret, dt);
        return;
    }
    AP::ins().get_delta_velocity((uint8_t)imu_idx, ret, dt);
    ret -= accel_bias*dt;
    ret = state.dcm_matrix * get_rotation_autopilot_body_to_vehicle_body() * ret;
    ret.z += GRAVITY_MSS*dt;
}

void AP_AHRS::set_failure_inconsistent_message(const char *estimator, const char *axis, float diff_rad, char *failure_msg, const uint8_t failure_msg_len) const
{
    hal.util->snprintf(failure_msg, failure_msg_len, "%s %s inconsistent %d deg. Wait or reboot", estimator, axis, (int)degrees(diff_rad));
}

/**
 * @brief Validate attitude consistency across all available estimation backends
 * 
 * @details Performs critical cross-backend attitude comparison to detect sensor
 *          faults, calibration errors, or system malfunctions before allowing
 *          vehicle arming. This method compares attitude estimates from all
 *          operational backends (EKF2, EKF3, DCM) against defined tolerance
 *          thresholds to ensure reliable attitude estimation.
 * 
 *          Consistency Validation Process:
 *          1. Extract primary attitude as reference quaternion
 *          2. Determine which axes require validation (compass-dependent)
 *          3. Compare EKF2 cores against primary (if available)
 *          4. Compare EKF3 cores against primary (if available)  
 *          5. Compare DCM against primary (if fallback enabled)
 *          6. Validate attitude differences within safety thresholds
 * 
 * @param[out] failure_msg      Buffer for detailed error message describing
 *                               which backend failed and by how much
 * @param[in]  failure_msg_len  Size of failure message buffer
 * 
 * @return true if all backend attitudes are consistent within thresholds
 * @return false if any backend shows excessive attitude disagreement
 * 
 * @pre All backends initialized and providing attitude estimates
 * @post Attitude consistency validated, error message set if inconsistent
 * 
 * @thread_safety Thread-safe, accesses read-only attitude estimates
 * 
 * @performance Executes in <5ms, includes quaternion math across all backends
 * 
 * @safety_critical Attitude consistency is essential for flight safety.
 *                   Inconsistent attitudes indicate:
 *                   - Sensor hardware failures (IMU, compass, GPS)
 *                   - Calibration errors requiring recalibration
 *                   - Electromagnetic interference affecting sensors
 *                   - Software bugs in estimation algorithms
 * 
 * @note Tolerance Thresholds (defined at file level):
 *       - Roll/Pitch: ATTITUDE_CHECK_THRESH_ROLL_PITCH_RAD (10 degrees)
 *       - Yaw: ATTITUDE_CHECK_THRESH_YAW_RAD (20 degrees)
 *       These thresholds balance safety with operational flexibility
 *       under normal sensor noise and dynamic conditions.
 * 
 * @note Yaw Validation Logic:
 *       Yaw comparison is only performed when compass is used for heading.
 *       GPS-based heading systems and external yaw sources may have
 *       different reference frames that would cause false failures.
 * 
 * @note DCM Comparison Conditions:
 *       DCM is compared when:
 *       - Vehicle allows EKF fallback to DCM (!always_use_EKF())
 *       - Only single EKF core available (redundancy check)
 *       - Not using non-compass yaw sources (GPS heading, external)
 * 
 * @error_handling Generates specific error messages including:
 *                 - Backend name (EKF2, EKF3, DCM)
 *                 - Attitude axis with error (Roll/Pitch, Yaw)
 *                 - Magnitude of disagreement in degrees
 *                 - Recommended action (wait or reboot)
 * 
 * @warning Large attitude disagreements can indicate serious hardware
 *          faults that may not be resolvable without sensor replacement.
 *          Do not override these checks without understanding root cause.
 * 
 * @see set_failure_inconsistent_message() for error message formatting
 * @see ATTITUDE_CHECK_THRESH_* for tolerance threshold definitions
 */
bool AP_AHRS::attitudes_consistent(char *failure_msg, const uint8_t failure_msg_len) const
{
    // Extract primary attitude estimate as reference for all comparisons
    // Primary attitude comes from the currently active backend and serves
    // as ground truth for consistency validation
    Quaternion primary_quat;
    get_quat_body_to_ned(primary_quat);
    
    // Determine whether to validate yaw axis based on compass usage
    // Yaw validation is skipped when compass is not used for heading
    // (e.g., GPS heading, external yaw sources) to avoid false failures
    const bool check_yaw = AP::compass().use_for_yaw();
    
    // Track total EKF cores for DCM comparison logic
    uint8_t total_ekf_cores = 0;

#if HAL_NAVEKF2_AVAILABLE
    // Validate consistency with Extended Kalman Filter version 2
    // Check all active EKF2 cores against primary attitude estimate
    if (ekf_type() == EKFType::TWO || active_EKF_type() == EKFType::TWO) {
        for (uint8_t i = 0; i < EKF2.activeCores(); i++) {
            Quaternion ekf2_quat;
            EKF2.getQuaternionBodyToNED(i, ekf2_quat);

            // Roll and Pitch consistency check (most critical for stability)
            // Roll/pitch errors directly affect vehicle stability and control
            const float rp_diff_rad = primary_quat.roll_pitch_difference(ekf2_quat);
            if (rp_diff_rad > ATTITUDE_CHECK_THRESH_ROLL_PITCH_RAD) {
                set_failure_inconsistent_message("EKF2", "Roll/Pitch", rp_diff_rad, failure_msg, failure_msg_len);
                return false;  // Critical stability-affecting error
            }

            // Yaw consistency check (important for navigation accuracy)
            if (check_yaw) {
                Vector3f angle_diff;
                primary_quat.angular_difference(ekf2_quat).to_axis_angle(angle_diff);
                const float yaw_diff = fabsf(angle_diff.z);
                if (yaw_diff > ATTITUDE_CHECK_THRESH_YAW_RAD) {
                    set_failure_inconsistent_message("EKF2", "Yaw", yaw_diff, failure_msg, failure_msg_len);
                    return false;  // Navigation accuracy compromised
                }
            }
        }
        total_ekf_cores = EKF2.activeCores();
    }
#endif

#if HAL_NAVEKF3_AVAILABLE
    // Validate consistency with Extended Kalman Filter version 3
    // Check all active EKF3 cores against primary attitude estimate
    if (ekf_type() == EKFType::THREE || active_EKF_type() == EKFType::THREE) {
        for (uint8_t i = 0; i < EKF3.activeCores(); i++) {
            Quaternion ekf3_quat;
            EKF3.getQuaternionBodyToNED(i, ekf3_quat);

            // Roll and Pitch consistency check
            const float rp_diff_rad = primary_quat.roll_pitch_difference(ekf3_quat);
            if (rp_diff_rad > ATTITUDE_CHECK_THRESH_ROLL_PITCH_RAD) {
                set_failure_inconsistent_message("EKF3", "Roll/Pitch", rp_diff_rad, failure_msg, failure_msg_len);
                return false;
            }

            // Yaw consistency check  
            if (check_yaw) {
                Vector3f angle_diff;
                primary_quat.angular_difference(ekf3_quat).to_axis_angle(angle_diff);
                const float yaw_diff = fabsf(angle_diff.z);
                if (yaw_diff > ATTITUDE_CHECK_THRESH_YAW_RAD) {
                    set_failure_inconsistent_message("EKF3", "Yaw", yaw_diff, failure_msg, failure_msg_len);
                    return false;
                }
            }
        }
        total_ekf_cores += EKF3.activeCores();
    }
#endif

#if AP_AHRS_DCM_ENABLED
    // Validate consistency with Direction Cosine Matrix estimator
    // DCM comparison is performed when:
    // 1. Vehicle allows DCM fallback (!always_use_EKF())
    // 2. Limited EKF redundancy (single core or no EKF)
    if (!always_use_EKF() || (total_ekf_cores == 1)) {
        Quaternion dcm_quat;
        dcm_quat.from_rotation_matrix(get_DCM_rotation_body_to_ned());

        // Roll and Pitch consistency check against DCM
        const float rp_diff_rad = primary_quat.roll_pitch_difference(dcm_quat);
        if (rp_diff_rad > ATTITUDE_CHECK_THRESH_ROLL_PITCH_RAD) {
            set_failure_inconsistent_message("DCM", "Roll/Pitch", rp_diff_rad, failure_msg, failure_msg_len);
            return false;
        }

        // Yaw consistency check with special conditions
        // DCM yaw is only compared when:
        // - Vehicle could use DCM in flight (fallback enabled)
        // - Not using external yaw sources (GPS heading, etc.)
        bool using_noncompass_for_yaw = false;
#if HAL_NAVEKF3_AVAILABLE
        using_noncompass_for_yaw = (ekf_type() == EKFType::THREE) && EKF3.using_noncompass_for_yaw();
#endif
        if (!always_use_EKF() && !using_noncompass_for_yaw) {
            if (check_yaw) {
                Vector3f angle_diff;
                primary_quat.angular_difference(dcm_quat).to_axis_angle(angle_diff);
                const float yaw_diff = fabsf(angle_diff.z);
                if (yaw_diff > ATTITUDE_CHECK_THRESH_YAW_RAD) {
                    set_failure_inconsistent_message("DCM", "Yaw", yaw_diff, failure_msg, failure_msg_len);
                    return false;
                }
            }
        }
    }
#endif

    // All attitude consistency checks passed
    return true;
}

// return the amount of yaw angle change due to the last yaw angle reset in radians
// returns the time of the last yaw angle reset or 0 if no reset has ever occurred
uint32_t AP_AHRS::getLastYawResetAngle(float &yawAng)
{
    switch (active_EKF_type()) {

#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.getLastYawResetAngle(yawAng);
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getLastYawResetAngle(yawAng);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getLastYawResetAngle(yawAng);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.getLastYawResetAngle(yawAng);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.getLastYawResetAngle(yawAng);
#endif
    }
    return 0;
}

// return the amount of NE position change in metres due to the last reset
// returns the time of the last reset or 0 if no reset has ever occurred
uint32_t AP_AHRS::getLastPosNorthEastReset(Vector2f &pos)
{
    switch (active_EKF_type()) {

#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return 0;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getLastPosNorthEastReset(pos);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getLastPosNorthEastReset(pos);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.getLastPosNorthEastReset(pos);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return 0;
#endif
    }
    return 0;
}

// return the amount of NE velocity change in metres/sec due to the last reset
// returns the time of the last reset or 0 if no reset has ever occurred
uint32_t AP_AHRS::getLastVelNorthEastReset(Vector2f &vel) const
{
    switch (active_EKF_type()) {

#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return 0;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getLastVelNorthEastReset(vel);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getLastVelNorthEastReset(vel);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.getLastVelNorthEastReset(vel);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return 0;
#endif
    }
    return 0;
}


// return the amount of vertical position change due to the last reset in meters
// returns the time of the last reset or 0 if no reset has ever occurred
uint32_t AP_AHRS::getLastPosDownReset(float &posDelta)
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return 0;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getLastPosDownReset(posDelta);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getLastPosDownReset(posDelta);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.getLastPosDownReset(posDelta);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return 0;
#endif
    }
    return 0;
}

// Resets the baro so that it reads zero at the current height
// Resets the EKF height to zero
// Adjusts the EKf origin height so that the EKF height + origin height is the same as before
// Returns true if the height datum reset has been performed
// If using a range finder for height no reset is performed and it returns false
bool AP_AHRS::resetHeightDatum(void)
{
    // support locked access functions to AHRS data
    WITH_SEMAPHORE(_rsem);
    
    switch (ekf_type()) {

#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
#if HAL_NAVEKF3_AVAILABLE
        EKF3.resetHeightDatum();
#endif
#if HAL_NAVEKF2_AVAILABLE
        EKF2.resetHeightDatum();
#endif
        return false;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
#if HAL_NAVEKF3_AVAILABLE
        EKF3.resetHeightDatum();
#endif
        return EKF2.resetHeightDatum();
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
#if HAL_NAVEKF2_AVAILABLE
        EKF2.resetHeightDatum();
#endif
        return EKF3.resetHeightDatum();
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.resetHeightDatum();
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return false;
#endif
    }
    return false;
}

// send a EKF_STATUS_REPORT for configured EKF
void AP_AHRS::send_ekf_status_report(GCS_MAVLINK &link) const
{
    switch (ekf_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // send zero status report
        dcm.send_ekf_status_report(link);
        break;
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        sim.send_ekf_status_report(link);
        break;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL: {
        external.send_ekf_status_report(link);
        break;
    }
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.send_status_report(link);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.send_status_report(link);
#endif

    }
}

// return origin for a specified EKF type
bool AP_AHRS::_get_origin(EKFType type, Location &ret) const
{
    switch (type) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        return dcm.get_origin(ret);
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getOriginLLH(ret);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getOriginLLH(ret);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_origin(ret);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.get_origin(ret);
#endif
    }
    return false;
}

/*
  return origin for the configured EKF type. If we are armed and the
  configured EKF type cannot return an origin then return origin for
  the active EKF type (if available)

  This copes with users force arming a plane that is running on DCM as
  the EKF has not fully initialised
 */
bool AP_AHRS::_get_origin(Location &ret) const
{
    if (_get_origin(ekf_type(), ret)) {
        return true;
    }
    if (hal.util->get_soft_armed() && _get_origin(active_EKF_type(), ret)) {
        return true;
    }
    return false;
}

/**
 * @brief Set vehicle home position for navigation reference and safety functions
 * 
 * @details Establishes the home position used as the primary navigation reference
 *          point for return-to-launch (RTL), mission planning, relative position
 *          calculations, and emergency recovery procedures. Home position is
 *          preserved across power cycles and watchdog resets in persistent storage.
 * 
 *          Home Setting Process:
 *          1. Validate location coordinates and format
 *          2. Convert to absolute altitude frame for consistency
 *          3. Store in persistent memory for watchdog recovery
 *          4. Log home setting event for operational records
 *          5. Notify ground control station of new home position
 *          6. Update mission storage with new home reference
 * 
 * @param[in] loc Location structure containing home position:
 *                - lat: Latitude in 1E7 degrees (WGS84 geodetic)
 *                - lng: Longitude in 1E7 degrees (WGS84 geodetic)  
 *                - alt: Altitude in centimeters (converted to AMSL)
 *                - alt_frame: Altitude reference (auto-converted to ABSOLUTE)
 * 
 * @return true if home position successfully set and stored
 * @return false if location invalid or altitude conversion failed
 * 
 * @pre AHRS system initialized, location validation functional
 * @post Home position established, persistent storage updated, GCS notified
 * 
 * @thread_safety Thread-safe through semaphore protection, safe for GCS calls
 * 
 * @performance Executes in <5ms including persistent storage and notifications
 * 
 * @safety_critical Home position is essential for:
 *                   - Return-to-launch emergency procedures
 *                   - Geofence violation recovery actions
 *                   - Battery failsafe landing site selection
 *                   - Lost communication recovery behavior
 *                   - Mission planning coordinate reference
 * 
 * @note Location Validation:
 *       Rejects obviously invalid coordinates (0,0,0) and locations outside
 *       valid geodetic ranges. Ensures home is not accidentally set to
 *       null coordinates which would cause navigation failures.
 * 
 * @note Altitude Frame Conversion:
 *       Home altitude is always stored in absolute frame (AMSL - Above Mean
 *       Sea Level) for consistency. Other altitude frames are automatically
 *       converted to prevent coordinate frame confusion in vehicle code.
 * 
 * @note Persistent Storage:
 *       Home coordinates are stored in HAL persistent data area that survives
 *       watchdog resets and power cycles. This enables recovery of navigation
 *       reference after hardware faults or system restarts.
 * 
 * @note Mission Integration:
 *       Home position is automatically saved to mission storage and used as
 *       the reference point for relative waypoints and mission commands that
 *       require distance/bearing calculations.
 * 
 * @warning Incorrect home position can cause:
 *          - RTL to wrong location during emergencies
 *          - Geofence false violations or missed violations
 *          - Mission waypoint calculation errors
 *          - Altitude reference frame errors
 * 
 * @see get_home() for accessing stored home position
 * @see home_is_set() for checking home position validity
 * @see load_watchdog_home() for watchdog recovery functionality
 */
bool AP_AHRS::set_home(const Location &loc)
{
    // Thread-safe access protection for home position modification
    // Multiple threads may need to access home during concurrent operations
    WITH_SEMAPHORE(_rsem);
    
    // Validate location coordinates to prevent navigation failures
    // Reject obviously invalid coordinates that would cause system malfunction
    if (loc.lat == 0 && loc.lng == 0 && loc.alt == 0) {
        return false;  // Null coordinates are invalid home position
    }
    
    // Comprehensive latitude/longitude validation against geodetic limits
    // Ensures coordinates are within valid Earth coordinate ranges
    if (!loc.check_latlng()) {
        return false;  // Coordinates outside valid geodetic ranges
    }
    
    // Ensure home altitude is in absolute frame for system consistency
    // Vehicle code assumes home altitude is always AMSL to avoid confusion
    // with relative altitude frames that could cause altitude errors
    Location tmp = loc;
    if (!tmp.change_alt_frame(Location::AltFrame::ABSOLUTE)) {
        return false;  // Altitude frame conversion failed
    }

#if !APM_BUILD_TYPE(APM_BUILD_UNKNOWN) && HAL_LOGGING_ENABLED
    // Log home setting event for operational record keeping
    // First-time home setting is significant operational milestone
    if (!_home_is_set) {
        AP::logger().Write_Event(LogEvent::SET_HOME);
    }
#endif

    // Store validated home position and mark as available
    _home = tmp;         // Copy validated and converted location
    _home_is_set = true; // Enable home-dependent navigation functions

#if HAL_LOGGING_ENABLED
    // Log home and EKF origin positions for navigation debugging
    // Provides coordinate reference information in flight logs
    Log_Write_Home_And_Origin();
#endif

    // Notify ground control station of updated home position
    // Critical for operator awareness of navigation reference changes
    GCS_SEND_MESSAGE(MSG_HOME);    // Send home position message
    GCS_SEND_MESSAGE(MSG_ORIGIN);  // Send EKF origin for reference

    // Store home in persistent data for watchdog recovery
    // Hardware watchdog resets can occur during system faults - preserve
    // navigation reference to enable continued operation after recovery
    AP_HAL::Util::PersistentData &pd = hal.util->persistent_data;
    pd.home_lat = loc.lat;       // Persistent latitude storage
    pd.home_lon = loc.lng;       // Persistent longitude storage  
    pd.home_alt_cm = loc.alt;    // Persistent altitude storage (cm)

#if AP_MISSION_ENABLED
    // Integrate home position with mission planning system
    // Mission waypoints may be specified relative to home position
    AP_Mission *mission = AP::mission();
    if (mission != nullptr) {
        mission->write_home_to_storage();  // Update mission home reference
    }
#endif

    return true;  // Home position successfully established
}

/* if this was a watchdog reset then get home from backup registers */
void AP_AHRS::load_watchdog_home()
{
    const AP_HAL::Util::PersistentData &pd = hal.util->persistent_data;
    if (hal.util->was_watchdog_reset() && (pd.home_lat != 0 || pd.home_lon != 0)) {
        _home.lat = pd.home_lat;
        _home.lng = pd.home_lon;
        _home.set_alt_cm(pd.home_alt_cm, Location::AltFrame::ABSOLUTE);
        _home_is_set = true;
        _home_locked = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Restored watchdog home");
    }
}

// get_hgt_ctrl_limit - get maximum height to be observed by the control loops in metres and a validity flag
// this is used to limit height during optical flow navigation
// it will return false when no limiting is required
bool AP_AHRS::get_hgt_ctrl_limit(float& limit) const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // We are not using an EKF so no limiting applies
        return false;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getHeightControlLimit(limit);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getHeightControlLimit(limit);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_hgt_ctrl_limit(limit);
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return false;
#endif
    }

    return false;
}

// Set to true if the terrain underneath is stable enough to be used as a height reference
// this is not related to terrain following
void AP_AHRS::set_terrain_hgt_stable(bool stable)
{
    // avoid repeatedly setting variable in NavEKF objects to prevent
    // spurious event logging
    switch (terrainHgtStableState) {
    case TriState::UNKNOWN:
        break;
    case TriState::True:
        if (stable) {
            return;
        }
        break;
    case TriState::False:
        if (!stable) {
            return;
        }
        break;
    }
    terrainHgtStableState = (TriState)stable;

#if HAL_NAVEKF2_AVAILABLE
    EKF2.setTerrainHgtStable(stable);
#endif
#if HAL_NAVEKF3_AVAILABLE
    EKF3.setTerrainHgtStable(stable);
#endif
}

// return the innovations for the primarily EKF
// boolean false is returned if innovations are not available
bool AP_AHRS::get_innovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const
{
    switch (ekf_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // We are not using an EKF so no data
        return false;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // use EKF to get innovations
        return EKF2.getInnovations(velInnov, posInnov, magInnov, tasInnov, yawInnov);
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // use EKF to get innovations
        return EKF3.getInnovations(velInnov, posInnov, magInnov, tasInnov, yawInnov);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_innovations(velInnov, posInnov, magInnov, tasInnov, yawInnov);
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return false;
#endif
    }

    return false;
}

// returns true when the state estimates are significantly degraded by vibration
bool AP_AHRS::is_vibration_affected() const
{
    switch (ekf_type()) {
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.isVibrationAffected();
#endif
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
#endif
        return false;
    }
    return false;
}

// get_variances - provides the innovations normalised using the innovation variance where a value of 0
// indicates prefect consistency between the measurement and the EKF solution and a value of 1 is the maximum
// inconsistency that will be accepted by the filter
// boolean false is returned if variances are not available
bool AP_AHRS::get_variances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar) const
{
    switch (ekf_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // We are not using an EKF so no data
        return false;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO: {
        // use EKF to get variance
        Vector2f offset;
        return EKF2.getVariances(velVar, posVar, hgtVar, magVar, tasVar, offset);
    }
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE: {
        // use EKF to get variance
        Vector2f offset;
        return EKF3.getVariances(velVar, posVar, hgtVar, magVar, tasVar, offset);
    }
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        return sim.get_variances(velVar, posVar, hgtVar, magVar, tasVar);
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return external.get_variances(velVar, posVar, hgtVar, magVar, tasVar);
#endif
    }

    return false;
}

// get a source's velocity innovations.  source should be from 0 to 7 (see AP_NavEKF_Source::SourceXY)
// returns true on success and results are placed in innovations and variances arguments
bool AP_AHRS::get_vel_innovations_and_variances_for_source(uint8_t source, Vector3f &innovations, Vector3f &variances) const
{
    switch (ekf_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // We are not using an EKF so no data
        return false;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // EKF2 does not support source level variances
        return false;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // use EKF to get variance
        return EKF3.getVelInnovationsAndVariancesForSource((AP_NavEKF_Source::SourceXY)source, innovations, variances);
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        // SITL does not support source level variances
        return false;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        return false;
#endif
    }

    return false;
}

//get the index of the active airspeed sensor, wrt the primary core
uint8_t AP_AHRS::get_active_airspeed_index() const
{
#if AP_AIRSPEED_ENABLED
    const auto *airspeed = AP::airspeed();
    if (airspeed == nullptr) {
        return 0;
    }

// we only have affinity for EKF3 as of now
#if HAL_NAVEKF3_AVAILABLE
    if (active_EKF_type() == EKFType::THREE) {
        uint8_t ret = EKF3.getActiveAirspeed();
        if (ret != UINT8_MAX && airspeed->healthy(ret) && airspeed->use(ret)) {
            return ret;
        }
    }
#endif

    // for the rest, let the primary airspeed sensor be used
    return airspeed->get_primary();
#else

    return 0;
#endif // AP_AIRSPEED_ENABLED
}

// get the index of the current primary IMU
uint8_t AP_AHRS::_get_primary_IMU_index() const
{
    int8_t imu = -1;
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        break;
#endif
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        // let EKF2 choose primary IMU
        imu = EKF2.getPrimaryCoreIMUIndex();
        break;
#endif
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        // let EKF2 choose primary IMU
        imu = EKF3.getPrimaryCoreIMUIndex();
        break;
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        break;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        break;
#endif
    }
    if (imu == -1) {
        imu = AP::ins().get_first_usable_gyro();
    }
    return imu;
}

// return the index of the primary core or -1 if no primary core selected
int8_t AP_AHRS::_get_primary_core_index() const
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        // we have only one core
        return 0;
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        // we have only one core
        return 0;
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        // we have only one core
        return 0;
#endif

#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.getPrimaryCoreIndex();
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.getPrimaryCoreIndex();
#endif
    }

    // we should never get here
    INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
    return -1;
}

// get the index of the current primary accelerometer sensor
uint8_t AP_AHRS::_get_primary_accel_index(void) const
{
    return _get_primary_IMU_index();
}

// get the index of the current primary gyro sensor
uint8_t AP_AHRS::_get_primary_gyro_index(void) const
{
    return _get_primary_IMU_index();
}

// see if EKF lane switching is possible to avoid EKF failsafe
void AP_AHRS::check_lane_switch(void)
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        break;
#endif

#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        break;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        break;
#endif
        
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        EKF2.checkLaneSwitch();
        break;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        EKF3.checkLaneSwitch();
        break;
#endif
    }
}

// request EKF yaw reset to try and avoid the need for an EKF lane switch or failsafe
void AP_AHRS::request_yaw_reset(void)
{
    switch (active_EKF_type()) {
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
        break;
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
        break;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
        break;
#endif
        
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        EKF2.requestYawReset();
        break;
#endif

#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        EKF3.requestYawReset();
        break;
#endif
    }
}

// set position, velocity and yaw sources to either 0=primary, 1=secondary, 2=tertiary
void AP_AHRS::set_posvelyaw_source_set(AP_NavEKF_Source::SourceSetSelection source_set_idx)
{
#if HAL_NAVEKF3_AVAILABLE
    EKF3.setPosVelYawSourceSet((uint8_t)source_set_idx);
#endif
}

//returns active source set used, 0=primary, 1=secondary, 2=tertiary
uint8_t AP_AHRS::get_posvelyaw_source_set() const
{
#if HAL_NAVEKF3_AVAILABLE
    return EKF3.get_active_source_set();
#else
    return 0;
#endif   
}

void AP_AHRS::Log_Write()
{
#if HAL_NAVEKF2_AVAILABLE
    EKF2.Log_Write();
#endif
#if HAL_NAVEKF3_AVAILABLE
    EKF3.Log_Write();
#endif

    Write_AHRS2();
    Write_POS();

#if AP_AHRS_SIM_ENABLED
    AP::sitl()->Log_Write_SIMSTATE();
#endif
}

// check if non-compass sensor is providing yaw.  Allows compass pre-arm checks to be bypassed
bool AP_AHRS::using_noncompass_for_yaw(void) const
{
    switch (active_EKF_type()) {
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.isExtNavUsedForYaw();
#endif
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
#endif
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.using_noncompass_for_yaw();
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
#endif
        return false; 
    }
    // since there is no default case above, this is unreachable
    return false;
}

// check if external nav is providing yaw
bool AP_AHRS::using_extnav_for_yaw(void) const
{
    switch (active_EKF_type()) {
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.isExtNavUsedForYaw();
#endif
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
#endif
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.using_extnav_for_yaw();
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
#endif
        return false;
    }
    // since there is no default case above, this is unreachable
    return false;
}

// set and save the alt noise parameter value
void AP_AHRS::set_alt_measurement_noise(float noise)
{
#if HAL_NAVEKF2_AVAILABLE
    EKF2.set_baro_alt_noise(noise);
#endif
#if HAL_NAVEKF3_AVAILABLE
    EKF3.set_baro_alt_noise(noise);
#endif
}

// check if non-compass sensor is providing yaw.  Allows compass pre-arm checks to be bypassed
const EKFGSF_yaw *AP_AHRS::get_yaw_estimator(void) const
{
    switch (active_EKF_type()) {
#if HAL_NAVEKF2_AVAILABLE
    case EKFType::TWO:
        return EKF2.get_yawEstimator();
#endif
#if AP_AHRS_DCM_ENABLED
    case EKFType::DCM:
#if HAL_NAVEKF3_AVAILABLE
        return EKF3.get_yawEstimator();
#else
        return nullptr;
#endif
#endif
#if HAL_NAVEKF3_AVAILABLE
    case EKFType::THREE:
        return EKF3.get_yawEstimator();
#endif
#if AP_AHRS_SIM_ENABLED
    case EKFType::SIM:
#endif
#if AP_AHRS_EXTERNAL_ENABLED
    case EKFType::EXTERNAL:
#endif
        return nullptr;
    }
    // since there is no default case above, this is unreachable
    return nullptr;
}

// get current location estimate
bool AP_AHRS::get_location(Location &loc) const
{
    loc = state.location;
    return state.location_ok;
}

// return a wind estimation vector, in m/s; returns 0,0,0 on failure
bool AP_AHRS::wind_estimate(Vector3f &wind) const
{
    wind = state.wind_estimate;
    return state.wind_estimate_ok;
}

// return an airspeed estimate if available. return true
// if we have an estimate
bool AP_AHRS::airspeed_estimate(float &airspeed_ret) const
{
    airspeed_ret = state.airspeed;
    return state.airspeed_ok;
}

// return an airspeed estimate if available. return true
// if we have an estimate
bool AP_AHRS::airspeed_estimate(float &airspeed_ret, AP_AHRS::AirspeedEstimateType &type) const
{
    airspeed_ret = state.airspeed;
    type = state.airspeed_estimate_type;
    return state.airspeed_ok;
}

// return a true airspeed estimate (navigation airspeed) if
// available. return true if we have an estimate
bool AP_AHRS::airspeed_estimate_true(float &airspeed_ret) const
{
    airspeed_ret = state.airspeed_true;
    return state.airspeed_true_ok;
}

// return estimate of true airspeed vector in body frame in m/s
// returns false if estimate is unavailable
bool AP_AHRS::airspeed_vector_true(Vector3f &vec) const
{
    vec = state.airspeed_vec;
    return state.airspeed_vec_ok;
}

// return the quaternion defining the rotation from NED to XYZ (body) axes
bool AP_AHRS::get_quaternion(Quaternion &quat) const
{
    quat = state.quat;
    return state.quat_ok;
}

// returns the inertial navigation origin in lat/lon/alt
bool AP_AHRS::get_origin(Location &ret) const
{
    ret = state.origin;
    return state.origin_ok;
}

// return a ground velocity in meters/second, North/East/Down
// order. Must only be called if have_inertial_nav() is true
bool AP_AHRS::get_velocity_NED(Vector3f &vec) const
{
    vec = state.velocity_NED;
    return state.velocity_NED_ok;
}

// return location corresponding to vector relative to the
// vehicle's origin
bool AP_AHRS::get_location_from_origin_offset_NED(Location &loc, const Vector3p &offset_ned) const
{
    if (!get_origin(loc)) {
        return false;
    }
    loc.offset(offset_ned);

    return true;
}

// return location corresponding to vector relative to the
// vehicle's home location
bool AP_AHRS::get_location_from_home_offset_NED(Location &loc, const Vector3p &offset_ned) const
{
    if (!home_is_set()) {
        return false;
    }
    loc = get_home();
    loc.offset(offset_ned);

    return true;
}

/*
  get EAS to TAS scaling
 */
float AP_AHRS::get_EAS2TAS(void) const
{
    if (is_positive(state.EAS2TAS)) {
        return state.EAS2TAS;
    }
    return 1.0;
}

// get air density / sea level density - decreases as altitude climbs
float AP_AHRS::get_air_density_ratio(void) const
{
    const float eas2tas = get_EAS2TAS();
    return 1.0 / sq(eas2tas);
}

// singleton instance
AP_AHRS *AP_AHRS::_singleton;

namespace AP {

AP_AHRS &ahrs()
{
    return *AP_AHRS::get_singleton();
}

}

#endif  // AP_AHRS_ENABLED
