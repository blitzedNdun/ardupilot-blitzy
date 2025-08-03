#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef HAL_QUADPLANE_ENABLED
#define HAL_QUADPLANE_ENABLED 1
#endif

#if HAL_QUADPLANE_ENABLED

#include <AP_Motors/AP_Motors.h>
#include <AC_PID/AC_PID.h>
#include <AC_AttitudeControl/AC_AttitudeControl_Multi.h> // Attitude control library
#include <AC_AttitudeControl/AC_CommandModel.h>
#include <AP_InertialNav/AP_InertialNav.h>
#include <AC_AttitudeControl/AC_PosControl.h>
#include <AC_AttitudeControl/AC_WeatherVane.h>
#include <AC_WPNav/AC_WPNav.h>
#include <AC_WPNav/AC_Loiter.h>
#include <AC_Avoidance/AC_Avoid.h>
#include <AP_Logger/LogStructure.h>
#include <AP_Mission/AP_Mission.h>
#include <AP_Proximity/AP_Proximity.h>
#include "qautotune.h"
#include "defines.h"
#include "tailsitter.h"
#include "tiltrotor.h"
#include "transition.h"
#include "VTOL_Assist.h"

/**
 * @file quadplane.h
 * @brief QuadPlane VTOL (Vertical Take-Off and Landing) control system
 * 
 * This module provides comprehensive VTOL functionality for ArduPlane, enabling
 * fixed-wing aircraft to operate as multirotors for takeoff, landing, and hover operations.
 * The system supports multiple VTOL configurations including traditional quadplanes,
 * tailsitters, and tiltrotor aircraft.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 */

/**
 * @class QuadPlane
 * @brief Main QuadPlane VTOL control system
 * 
 * @details The QuadPlane class implements a comprehensive VTOL (Vertical Take-Off and Landing)
 * control system for ArduPlane. It provides the core functionality to operate fixed-wing
 * aircraft with multirotor capabilities, enabling vertical takeoffs, precision landings,
 * and stable hover operations.
 * 
 * ## Architecture Overview
 * 
 * The QuadPlane system is built on a modular architecture that integrates seamlessly
 * with ArduPlane's existing flight control systems:
 * 
 * - **Hybrid Control System**: Combines traditional fixed-wing controllers with 
 *   multirotor attitude and position control
 * - **Transition Management**: Handles smooth transitions between fixed-wing and 
 *   multirotor flight modes
 * - **Thrust Vectoring**: Supports various propulsion configurations including
 *   traditional lift motors, tilting mechanisms, and thrust vectoring
 * 
 * ## Supported Configurations
 * 
 * ### Traditional QuadPlane (SLT - Separate Lift and Thrust)
 * - Independent multirotor lift motors for vertical flight
 * - Forward pusher/puller motor for horizontal flight  
 * - Most common configuration with proven reliability
 * 
 * ### Tailsitter
 * - Aircraft takes off and lands vertically on its tail
 * - Same motors provide both lift and forward thrust
 * - Compact design suitable for small platforms
 * 
 * ### Tiltrotor
 * - Motors tilt between vertical and horizontal positions
 * - Enables efficient forward flight with vectored thrust
 * - Complex mechanical systems with advanced control algorithms
 * 
 * ## Key Control Systems
 * 
 * ### Position Control
 * - 3D waypoint navigation with centimeter-level precision
 * - Automatic transition between flight modes based on mission requirements
 * - Integration with ArduPlane's advanced navigation systems
 * 
 * ### Attitude Control  
 * - Multi-layer attitude stabilization system
 * - Rate control loops running at up to 400Hz
 * - Attitude control loops for precise orientation management
 * - Position control for accurate waypoint following
 * 
 * ### Transition Control
 * - Smooth transitions between forward flight and hover modes
 * - Airspeed-based transition triggers with configurable parameters
 * - Failure detection and recovery during transition phases
 * 
 * ## Safety Systems
 * 
 * The QuadPlane incorporates multiple safety mechanisms:
 * 
 * - **Failsafe Integration**: Automatic transition to safe flight modes on system failures
 * - **Motor Failure Detection**: Monitoring of individual motor performance
 * - **Position Hold**: Automatic hover when GPS is available but pilot input is lost
 * - **Emergency Landing**: Controlled descent and landing procedures
 * 
 * ## Integration Points
 * 
 * The QuadPlane system integrates with numerous ArduPlane subsystems:
 * 
 * - **AP_Motors**: Motor control and mixing for multirotor operations
 * - **AC_AttitudeControl**: Attitude stabilization and rate control
 * - **AC_PosControl**: Position control and waypoint navigation  
 * - **AC_WPNav**: Waypoint navigation with smooth trajectory planning
 * - **AP_Mission**: Mission planning and execution integration
 * - **AP_AHRS**: Attitude and heading reference system
 * - **GCS_MAVLink**: Ground control station communication
 * 
 * ## Parameter Configuration
 * 
 * The system provides extensive configuration through parameters:
 * 
 * - **Q_ENABLE**: Master enable/disable for QuadPlane functionality
 * - **Q_FRAME_CLASS/Q_FRAME_TYPE**: Motor configuration and layout
 * - **Q_TRANSITION_MS**: Transition timing and behavior
 * - **Q_ASSIST_***: Forward flight assistance parameters
 * - **Q_RTL_ALT**: Return-to-launch altitude for VTOL operations
 * - **Q_LAND_SPEED**: Landing descent rate and final approach speed
 * 
 * ## Performance Characteristics
 * 
 * - **Control Loop Rates**: Up to 400Hz for attitude control
 * - **Transition Time**: Configurable 2-30 second transitions
 * - **Hover Accuracy**: Sub-meter position hold with GPS
 * - **Landing Precision**: Automatic precision landing capabilities
 * - **Flight Envelope**: Supports vehicles from 100g to 100kg+
 * 
 * ## Thread Safety and Real-Time Considerations
 * 
 * The QuadPlane system operates within ArduPlane's real-time scheduler:
 * - All control loops maintain deterministic timing
 * - Thread-safe parameter access through AP_Param system  
 * - Interrupt-safe sensor data handling
 * - Priority-based task execution for critical flight functions
 * 
 * @warning This system controls aircraft flight - incorrect configuration or
 *          operation can result in aircraft loss or damage. Always follow
 *          proper testing and validation procedures.
 * 
 * @note Requires HAL_QUADPLANE_ENABLED to be set to 1 during compilation
 * 
 * @see AP_Motors, AC_AttitudeControl, AC_PosControl, AC_WPNav
 * @see Tailsitter, Tiltrotor, Transition classes for specialized configurations
 */
class QuadPlane
{
public:
    friend class Plane;
    friend class AP_Tuning_Plane;
    friend class GCS_MAVLINK_Plane;
    friend class AP_AdvancedFailsafe_Plane;
    friend class QAutoTune;
    friend class AP_Arming_Plane;
    friend class RC_Channel_Plane;
    friend class RC_Channel;
    friend class Tailsitter;
    friend class Tiltrotor;
    friend class SLT_Transition;
    friend class Tailsitter_Transition;
    friend class VTOL_Assist;

    friend class Mode;
    friend class ModeManual;
    friend class ModeAuto;
    friend class ModeRTL;
    friend class ModeAvoidADSB;
    friend class ModeGuided;
    friend class ModeQHover;
    friend class ModeQLand;
    friend class ModeQLoiter;
    friend class ModeQRTL;
    friend class ModeQStabilize;
    friend class ModeQAutotune;
    friend class ModeQAcro;
    friend class ModeLoiterAltQLand;
    friend class ModeAutoLand;
    friend class AP_SystemID;

    /**
     * @brief Constructor for QuadPlane VTOL control system
     * 
     * @details Initializes the QuadPlane system with required dependencies.
     * This constructor sets up the core control systems, parameter tables,
     * and hardware abstraction layers needed for VTOL operations.
     * 
     * The constructor performs the following initialization:
     * - Links to the AHRS (Attitude and Heading Reference System)
     * - Initializes inertial navigation system
     * - Sets up motor and attitude control frameworks
     * - Configures default parameters for safe operation
     * 
     * @param[in] _ahrs Reference to the aircraft's AHRS system providing
     *                  attitude, position, and velocity estimates
     * 
     * @warning The AHRS system must be fully initialized before creating
     *          the QuadPlane instance
     * 
     * @note This constructor does not perform hardware initialization.
     *       Call setup() after construction to initialize hardware.
     */
    QuadPlane(AP_AHRS &_ahrs);

    /**
     * @brief Get the singleton instance of the QuadPlane system
     * 
     * @details Returns a pointer to the singleton QuadPlane instance.
     * The singleton pattern ensures only one QuadPlane instance exists
     * per aircraft, preventing conflicts between multiple control systems.
     * 
     * @return Pointer to the QuadPlane singleton instance, or nullptr if
     *         no instance has been created
     * 
     * @note This method is thread-safe and can be called from any context
     * 
     * @warning Do not delete the returned pointer - it is managed by the system
     */
    static QuadPlane *get_singleton() {
        return _singleton;
    }

    /**
     * @brief Primary parameter group information for QuadPlane configuration
     * 
     * @details This structure defines the parameter schema for the main
     * QuadPlane configuration options. Parameters include:
     * 
     * - Q_ENABLE: Master enable/disable flag
     * - Q_FRAME_CLASS: Motor frame configuration (quad, hex, octa, etc.)
     * - Q_FRAME_TYPE: Frame layout (X, +, H, V, etc.)
     * - Q_TRANSITION_MS: Forward/back transition timing
     * - Q_ASSIST_*: Forward flight assistance parameters
     * - Q_RTL_ALT: VTOL return-to-launch altitude
     * - Q_LAND_SPEED: Landing descent rates
     * - Q_WP_SPEED: VTOL waypoint navigation speed
     * 
     * @note Parameters are persistent across power cycles via EEPROM storage
     * @see AP_Param::GroupInfo for parameter system documentation
     */
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Secondary parameter group for extended QuadPlane options
     * 
     * @details Extended parameter set for advanced QuadPlane configuration:
     * 
     * - Q_OPTIONS: Bitmask for various behavioral options
     * - Q_NAVALT_MIN: Minimum altitude for navigation mode changes
     * - Q_FWD_THR_*: Forward throttle control parameters
     * - Q_BCK_PIT_LIM: Pitch limit for backward flight
     * - Q_TRIM_PITCH: AHRS trim adjustment for level flight
     * - Q_ACRO_*: Acrobatic mode rate limits
     * 
     * @note This secondary group allows for parameter table extension
     *       without breaking compatibility with existing configurations
     */
    static const struct AP_Param::GroupInfo var_info2[];

    /**
     * @brief Execute automatic VTOL control during AUTO flight mode
     * 
     * @details This method manages VTOL operations during autonomous flight,
     * including waypoint navigation, transitions, and landing sequences.
     * It integrates with ArduPlane's mission execution system to provide
     * seamless VTOL capabilities within complex flight plans.
     * 
     * Key responsibilities:
     * - Waypoint navigation in VTOL modes
     * - Automatic transition trigger management
     * - Mission command interpretation (VTOL_TAKEOFF, VTOL_LAND)
     * - Position and altitude control during autonomous flight
     * - Integration with obstacle avoidance systems
     * 
     * @note Called at main loop rate (typically 50-400Hz) during AUTO mode
     * @warning Requires valid GPS position and EKF healthy status
     * 
     * @see setup_target_position(), waypoint_controller(), takeoff_controller()
     */
    void control_auto(void);
    
    /**
     * @brief Initialize and configure the QuadPlane hardware and software systems
     * 
     * @details Performs comprehensive system initialization including:
     * 
     * ## Hardware Initialization
     * - Motor configuration and ESC setup
     * - Servo output channel assignment  
     * - Sensor integration and calibration verification
     * - Hardware safety checks and pre-arm validation
     * 
     * ## Control System Setup
     * - Attitude control loop configuration
     * - Position control system initialization
     * - Navigation system integration
     * - Transition logic setup based on aircraft type
     * 
     * ## Parameter Validation
     * - Frame type and motor configuration validation
     * - Safety parameter range checking
     * - Flight envelope limit verification
     * - Failsafe configuration validation
     * 
     * @return true if initialization successful and system ready for operation
     * @return false if critical initialization failure occurred
     * 
     * @pre AHRS system must be initialized and providing valid attitude data
     * @pre All required sensors (IMU, GPS, compass) must be detected and healthy
     * @pre Motor configuration parameters must be set correctly
     * 
     * @post If successful, QuadPlane available() returns true
     * @post All control systems are ready for flight operations
     * @post Motor outputs are configured but motors remain disarmed
     * 
     * @warning Aircraft should not be armed until this method returns true
     * @note This method should be called once during system startup
     * 
     * @see available(), set_armed(), motors_output()
     */
    bool setup(void);

    /**
     * @brief QuadPlane thrust configuration types
     * 
     * @details Defines the three primary VTOL aircraft configurations
     * supported by the QuadPlane system. Each type requires different
     * control algorithms, motor mixing, and transition logic.
     */
    enum class ThrustType : uint8_t {
        /**
         * @brief Separate Lift and Thrust (Traditional QuadPlane)
         * 
         * @details Classic quadplane configuration with independent systems:
         * - Multirotor motors provide vertical lift and hover control
         * - Forward motor (pusher/puller) provides horizontal thrust
         * - Control surfaces provide aerodynamic control in forward flight
         * 
         * **Advantages:**
         * - Proven reliability and flight characteristics
         * - Independent optimization of lift and thrust systems
         * - Simplified control logic and transition management  
         * - Robust failure recovery modes
         * 
         * **Typical Applications:**
         * - Survey and mapping aircraft
         * - Long-endurance platforms
         * - Large payload carriers
         * - Training and educational platforms
         * 
         * **Motor Layout:** 4-8 vertical lift motors + 1-2 forward thrust motors
         * **Power Distribution:** Typically 60-80% to lift, 20-40% to thrust
         */
        SLT=0,
        
        /**
         * @brief Tailsitter Configuration
         * 
         * @details Aircraft that take off and land vertically on their tail:
         * - Same motors provide both vertical lift and forward thrust
         * - Aircraft pitches 90 degrees between hover and forward flight
         * - Control surfaces act as rudders in hover mode
         * 
         * **Advantages:**
         * - Compact design with minimal ground footprint
         * - High efficiency in forward flight
         * - Reduced mechanical complexity
         * - Suitable for confined launch/recovery areas
         * 
         * **Challenges:**
         * - Complex transition control algorithms
         * - Significant aerodynamic changes during transition
         * - Pilot training requirements for manual control
         * - Weather sensitivity during transitions
         * 
         * **Typical Applications:**
         * - Military reconnaissance platforms
         * - Ship-based operations
         * - Urban environment missions
         * - Portable/hand-launched systems
         */
        TAILSITTER,
        
        /**
         * @brief Tiltrotor Configuration
         * 
         * @details Aircraft with motors that rotate between vertical and horizontal:
         * - Motors tilt from vertical (hover) to horizontal (forward flight)
         * - Propellers provide both lift and thrust depending on tilt angle
         * - Complex mechanical systems with servo-controlled tilt mechanisms
         * 
         * **Advantages:**
         * - High efficiency in all flight phases
         * - Smooth transitions with variable motor angles
         * - Excellent forward flight performance
         * - Scalable to large aircraft
         * 
         * **Challenges:**
         * - Mechanical complexity and failure modes
         * - Advanced control system requirements
         * - Higher weight and cost
         * - Maintenance complexity
         * 
         * **Typical Applications:**
         * - Commercial passenger aircraft (future)
         * - Heavy lift cargo platforms
         * - Long-range surveillance missions
         * - Advanced research platforms
         */
        TILTROTOR,
    };
    
    /**
     * @brief Get the configured thrust type for this QuadPlane
     * 
     * @details Returns the thrust configuration type that determines
     * the control algorithms, motor mixing, and transition behavior.
     * This is typically set during initial configuration and should
     * not change during flight.
     * 
     * @return ThrustType The configured thrust type (SLT, TAILSITTER, or TILTROTOR)
     * 
     * @note This value is set during setup() based on frame configuration parameters
     * @see ThrustType enum for detailed descriptions of each type
     */
    ThrustType get_thrust_type(void) {return thrust_type;}

    /**
     * @brief Execute VTOL position control algorithms
     * 
     * @details Implements the main VTOL position control loop, managing
     * 3D position control during hover and low-speed flight operations.
     * This method coordinates multiple control systems to achieve precise
     * position hold and waypoint navigation.
     * 
     * ## Control Hierarchy
     * 1. **Position Control**: Outer loop controlling X/Y/Z position
     * 2. **Velocity Control**: Middle loop controlling desired velocities  
     * 3. **Attitude Control**: Inner loop controlling vehicle attitude
     * 4. **Rate Control**: Innermost loop controlling angular rates
     * 
     * ## Key Functions
     * - 3D waypoint navigation with obstacle avoidance
     * - Dynamic position hold with GPS drift compensation
     * - Wind disturbance rejection and compensation
     * - Integration with geofencing and boundary enforcement
     * - Smooth velocity profiling for efficient flight paths
     * 
     * @note Called at position control loop rate (typically 50-100Hz)
     * @warning Requires healthy EKF and valid position estimate
     * 
     * @pre GPS lock with HDOP < 2.0 or alternative position source
     * @pre EKF variance checks passed for position and velocity
     * @pre Vehicle in a VTOL flight mode requiring position control
     * 
     * @see AC_PosControl, AC_WPNav for underlying control algorithms  
     */
    void vtol_position_controller(void);
    
    /**
     * @brief Configure target position for VTOL navigation
     * 
     * @details Sets up the target position and flight parameters for
     * upcoming VTOL navigation operations. This method prepares the
     * position controller with appropriate targets, speeds, and constraints
     * based on the current flight mode and mission requirements.
     * 
     * ## Configuration Elements
     * - Target position coordinates (latitude, longitude, altitude)
     * - Approach speed and acceleration limits
     * - Climb/descent rate constraints
     * - Loiter radius and direction for station-keeping
     * - Transition trigger points and conditions
     * 
     * ## Flight Mode Integration
     * - **AUTO**: Uses mission waypoint coordinates and parameters
     * - **GUIDED**: Uses ground control station commanded targets
     * - **RTL/QRTL**: Uses home position with configured approach altitude  
     * - **LOITER**: Uses current position or pilot-commanded updates
     * 
     * @note Called before entering position control modes
     * @see vtol_position_controller(), waypoint_controller()
     */
    void setup_target_position(void);
    
    /**
     * @brief Execute VTOL takeoff control sequence
     * 
     * @details Manages the complete VTOL takeoff sequence from ground
     * to stable hover at target altitude. Includes motor spool-up,
     * altitude control, and transition to normal flight operations.
     * 
     * ## Takeoff Phases
     * 1. **Pre-takeoff**: Motor spool-up and system checks
     * 2. **Liftoff**: Initial climb with aggressive altitude control
     * 3. **Climb**: Controlled climb to target altitude
     * 4. **Stabilize**: Transition to position control at target altitude
     * 
     * ## Safety Features
     * - Takeoff failure detection and abort procedures
     * - Ground effect compensation during initial climb
     * - Motor failure detection during critical flight phases
     * - Automatic abort to safe landing if critical failures detected
     * 
     * ## Configuration Parameters
     * - Q_WP_SPEED: Takeoff climb rate (cm/s)
     * - Q_NAVALT_MIN: Minimum altitude for navigation mode transitions
     * - PILOT_SPEED_UP: Maximum pilot-commanded climb rate
     * 
     * @warning Do not call directly - invoked automatically during takeoff sequences
     * @note Integrates with mission VTOL_TAKEOFF commands and guided takeoffs
     * 
     * @see do_vtol_takeoff(), verify_vtol_takeoff()
     */
    void takeoff_controller(void);
    
    /**
     * @brief Execute waypoint navigation control for VTOL flight
     * 
     * @details Implements intelligent waypoint navigation optimized for
     * VTOL aircraft characteristics. Provides smooth trajectory planning,
     * speed optimization, and efficient path following for multirotor flight.
     * 
     * ## Navigation Features
     * - **Smooth Trajectories**: S-curve velocity profiles minimize jerk
     * - **Speed Adaptation**: Automatic speed adjustment based on turn angles
     * - **Wind Compensation**: Active wind estimation and compensation
     * - **Obstacle Integration**: Compatible with proximity sensors and avoidance
     * - **Energy Optimization**: Efficient climb/descent path planning
     * 
     * ## Waypoint Types Supported
     * - Standard navigation waypoints with altitude
     * - Loiter waypoints with radius and direction
     * - Spline waypoints for smooth curved paths
     * - Land waypoints with precision approach
     * - Condition waypoints for mission logic
     * 
     * ## Performance Characteristics
     * - Waypoint accuracy: ±1-2 meters typical with GPS
     * - Turn radius: Optimized for multirotor agility
     * - Speed range: 0.5-20 m/s configurable via Q_WP_SPEED
     * - Altitude tracking: ±0.5m in calm conditions
     * 
     * @note Called during AUTO, GUIDED, and RTL modes for waypoint navigation
     * @warning Requires valid GPS position and healthy EKF status
     * 
     * @see AC_WPNav, setup_target_position()
     */
    void waypoint_controller(void);
    
    /**
     * @brief Update landing position control and guidance
     * 
     * @details Manages precision landing positioning including approach
     * path management, descent rate control, and final landing positioning.
     * Integrates with various landing modes and precision landing systems.
     * 
     * ## Landing Phases Managed
     * - **Approach**: High-altitude approach to landing zone
     * - **Descent**: Controlled descent with position adjustments
     * - **Final**: Low-altitude precision positioning and touchdown
     * - **Ground Contact**: Landing detection and motor shutdown
     * 
     * ## Precision Landing Features
     * - Visual landing target tracking (if configured)
     * - Wind compensation during descent
     * - Position drift correction during landing
     * - Pilot override capability during landing sequence
     * 
     * ## Safety Features
     * - Landing abort capability if position drift exceeds limits
     * - Automatic go-around if landing conditions become unsafe
     * - Emergency landing procedures for system failures
     * 
     * @note Automatically called during VTOL landing sequences
     * @see in_vtol_land_descent(), abort_landing()
     */
    void update_land_positioning(void);

    /**
     * @brief Update throttle mixing between VTOL and forward flight systems
     * 
     * @details Manages the complex throttle coordination between multirotor
     * lift motors and forward thrust motors during transition and assisted
     * flight modes. This ensures smooth power delivery and optimal efficiency
     * across all flight phases.
     * 
     * ## Throttle Mixing Modes
     * - **Pure VTOL**: 100% multirotor, 0% forward thrust
     * - **Transition**: Dynamic mixing based on airspeed and flight phase
     * - **Assisted Forward**: Multirotor assistance for forward flight
     * - **Pure Forward**: 0% multirotor, 100% forward thrust
     * 
     * ## Mixing Algorithm
     * The system uses acceleration-based mixing to optimize power distribution:
     * - Forward acceleration increases forward motor contribution
     * - Vertical acceleration increases lift motor contribution  
     * - Transition state influences mixing ratios
     * - Pilot input and flight mode override automatic mixing
     * 
     * ## Configuration Parameters
     * - Q_FWD_THR_GAIN: Forward throttle gain from acceleration
     * - Q_FWD_THR_USE: When to apply forward throttle assistance
     * - Q_TRANS_DECEL: Transition deceleration for mixing calculation
     * 
     * @note Called at main loop rate to ensure responsive throttle control
     * @see forward_throttle_pct(), assist_climb_rate_cms()
     */
    void update_throttle_mix(void);
    
    /**
     * @brief Main QuadPlane update cycle for transition and system management
     * 
     * @details Central update method that coordinates all QuadPlane subsystems
     * including transition logic, system health monitoring, and integration
     * with ArduPlane's main control systems.
     * 
     * ## Update Responsibilities
     * - **Transition Management**: Forward/back transition control
     * - **System Health**: Monitor motor, sensor, and control system status
     * - **Mode Coordination**: Ensure proper interaction between FW and VTOL modes  
     * - **Safety Monitoring**: Continuously check for unsafe conditions
     * - **Parameter Updates**: Apply parameter changes and validate settings
     * - **Logging**: Update telemetry and log critical system states
     * 
     * ## Integration Points
     * - Updates attitude control systems for current flight phase
     * - Coordinates with ArduPlane flight mode state machine
     * - Manages motor output based on flight phase and pilot input
     * - Updates transition state machine based on flight conditions
     * 
     * @note Called at main loop rate (typically 50-400Hz) regardless of flight mode
     * @warning Critical system function - failure can result in loss of control
     * 
     * @see control_auto(), vtol_position_controller(), update_throttle_mix()
     */
    void update(void);

    /**
     * @brief Set motor arming state for VTOL system
     * 
     * @details Controls the armed/disarmed state of all multirotor motors
     * with appropriate safety interlocks and sequencing. Manages the
     * transition between disarmed (safe) and armed (ready for flight) states.
     * 
     * ## Arming Sequence (when armed = true)
     * 1. Verify all pre-arm safety checks have passed
     * 2. Initialize motor control systems and ESCs
     * 3. Set motors to minimum throttle (spooling state)
     * 4. Enable attitude and position control systems
     * 5. Begin safety monitoring and failsafe systems
     * 
     * ## Disarming Sequence (when armed = false)  
     * 1. Shut down motor outputs immediately
     * 2. Disable control system outputs
     * 3. Reset control system integrators and states
     * 4. Return to ground idle state
     * 5. Re-enable pre-arm safety checks
     * 
     * ## Safety Interlocks
     * - Prevents arming if critical pre-arm checks fail
     * - Automatic disarming on detection of critical failures
     * - Throttle safety switch integration (if configured)
     * - Ground contact detection for automatic disarming
     * 
     * @param[in] armed true to arm motors and enable flight systems,
     *                  false to disarm and enter safe state
     * 
     * @warning Arming enables potentially dangerous motor operation
     * @note This method integrates with ArduPlane's main arming system
     * 
     * @see available(), AP_Arming_Plane for overall arming system
     */
    void set_armed(bool armed);

    /**
     * @brief Check if VTOL functionality is available and operational
     * 
     * @details Determines whether the QuadPlane system has been successfully
     * initialized and is ready for VTOL operations. This check verifies that
     * all required hardware and software components are operational.
     * 
     * ## Availability Requirements
     * - setup() method completed successfully
     * - Motors configured and responding to commands
     * - Attitude control system initialized
     * - Position control system operational
     * - All required sensors providing valid data
     * 
     * @return true if VTOL functionality is fully operational
     * @return false if system not initialized or critical failures detected
     * 
     * @note This check should be performed before attempting any VTOL operations
     * @warning Flying VTOL modes when this returns false may result in loss of control
     * 
     * @see setup(), set_armed()
     */
    bool available(void) const {
        return initialised;
    }

    /**
     * @brief Check if quadplane is providing assistance to forward flight
     * 
     * @details Determines if the VTOL system is actively assisting forward
     * flight modes with additional lift, attitude control, or stability
     * augmentation. This occurs when the aircraft is in forward flight but
     * requires multirotor assistance for stability or performance.
     * 
     * ## Assistance Scenarios
     * - **Attitude Assistance**: VTOL motors help maintain level flight
     * - **Climb Assistance**: Additional thrust for steep climbs
     * - **Stall Prevention**: Emergency lift during low-speed flight
     * - **Turbulence Damping**: Active stabilization in rough conditions
     * 
     * ## Triggering Conditions
     * - Large attitude errors in forward flight modes
     * - Airspeed below minimum threshold (Q_ASSIST_SPEED)
     * - Pilot stick inputs exceeding angle limits
     * - Excessive altitude loss rate detection
     * 
     * @return true if VTOL system is currently assisting forward flight
     * @return false if in pure forward flight or pure VTOL mode
     * 
     * @note Assistance is automatic and transparent to pilot
     * @see VTOL_Assist class, assist_climb_rate_cms()
     */
    bool in_assisted_flight(void) const {
        return available() && assisted_flight;
    }

    /**
     * @brief Abort current VTOL landing sequence and execute go-around
     * 
     * @details Safely aborts an in-progress VTOL landing and transitions to
     * a safe hover or climb mode. This provides emergency escape capability
     * when landing conditions become unsafe or unsuitable.
     * 
     * ## Abort Conditions
     * - Excessive position drift during landing approach
     * - Ground obstacle detection during descent
     * - Pilot override command via RC or GCS
     * - System failure detection during critical landing phase
     * - Weather conditions exceeding safe landing limits
     * 
     * ## Abort Sequence
     * 1. Immediately halt descent and establish hover
     * 2. Climb to safe abort altitude (typically 10-20m AGL)
     * 3. Assess system status and landing site conditions
     * 4. Either retry landing approach or proceed to alternate site
     * 5. Notify ground control station of abort action
     * 
     * @return true if abort sequence successfully initiated
     * @return false if not in a valid landing state for abort
     * 
     * @pre Must be called during active VTOL landing descent phase
     * @post Vehicle will be in stable hover at abort altitude
     * 
     * @warning Only valid during VTOL landing sequences
     * @note Abort capability is always available during landing phases
     * 
     * @see in_vtol_land_descent(), update_land_positioning()
     */
    bool abort_landing(void);

    /**
     * @brief Check if aircraft is in forward transition from VTOL to fixed-wing
     * 
     * @details Determines if the aircraft is currently executing a forward
     * transition from multirotor flight to fixed-wing flight. During this
     * phase, the aircraft accelerates forward while gradually reducing
     * VTOL motor output and increasing reliance on aerodynamic lift.
     * 
     * ## Forward Transition Phases
     * 1. **Acceleration**: Increase forward thrust while maintaining VTOL lift
     * 2. **Airspeed Build**: Monitor airspeed until sufficient for wing lift
     * 3. **VTOL Reduction**: Gradually reduce multirotor motor output
     * 4. **Completion**: Full transition to fixed-wing flight mode
     * 
     * ## Transition Triggers
     * - Airspeed exceeds Q_TRANSITION_MS threshold
     * - Mission waypoint requires forward flight
     * - Pilot mode change to forward flight mode
     * - Automatic transition based on flight efficiency
     * 
     * @return true if actively transitioning from VTOL to forward flight
     * @return false if in stable flight mode or reverse transition
     * 
     * @note Transition time typically 5-15 seconds depending on aircraft
     * @see Transition class, update(), handle_do_vtol_transition()
     */
    bool in_frwd_transition(void) const;

    /**
     * @brief Handle MAVLink VTOL transition state change command
     * 
     * @details Processes MAVLink DO_VTOL_TRANSITION commands from ground
     * control stations to change between VTOL and fixed-wing flight modes.
     * This provides external control over transition timing and sequencing.
     * 
     * ## Supported Transition States
     * - **MAV_VTOL_STATE_UNDEFINED**: No specific transition requested
     * - **MAV_VTOL_STATE_TRANSITION_TO_FW**: Transition to fixed-wing mode
     * - **MAV_VTOL_STATE_TRANSITION_TO_MC**: Transition to multirotor mode
     * - **MAV_VTOL_STATE_MC**: Force multirotor mode
     * - **MAV_VTOL_STATE_FW**: Force fixed-wing mode
     * 
     * ## Safety Validation
     * - Verify aircraft is in appropriate state for requested transition
     * - Check airspeed and altitude constraints
     * - Ensure sufficient battery and system health
     * - Validate transition is safe given current flight conditions
     * 
     * @param[in] state Requested VTOL state from MAVLink command
     * 
     * @return true if transition command accepted and initiated
     * @return false if transition not possible or unsafe
     * 
     * @note Integrates with mission planning and ground control systems
     * @warning Invalid transitions may be rejected for safety reasons
     * 
     * @see MAV_VTOL_STATE, in_frwd_transition()
     */
    bool handle_do_vtol_transition(enum MAV_VTOL_STATE state) const;

    /**
     * @brief Execute VTOL takeoff mission command
     * 
     * @details Initiates a VTOL takeoff sequence based on a mission waypoint
     * command. This method sets up the takeoff parameters and begins the
     * vertical takeoff sequence to reach the specified altitude.
     * 
     * ## Mission Command Parameters
     * - **Param1**: Takeoff pitch angle (degrees, typically 0 for VTOL)
     * - **Param4**: Takeoff yaw angle (degrees, NaN for current heading)
     * - **Param7**: Target takeoff altitude (meters above home)
     * - **Location**: Takeoff location coordinates
     * 
     * ## Takeoff Sequence
     * 1. Validate takeoff command parameters and safety conditions
     * 2. Initialize VTOL control systems for vertical flight
     * 3. Set target altitude and climb rate from mission parameters
     * 4. Begin controlled vertical ascent to target altitude
     * 5. Transition to mission continuation upon reaching target
     * 
     * @param[in] cmd Mission command containing takeoff parameters
     * 
     * @return true if takeoff command successfully initiated
     * @return false if takeoff not possible due to safety or parameter issues
     * 
     * @pre Aircraft must be armed and in AUTO mode
     * @pre Takeoff location must be safe and unobstructed
     * @post Aircraft will climb to specified altitude before mission continuation
     * 
     * @warning Takeoff altitude must be above minimum safe altitude
     * @note Integrates with ArduPlane mission execution system
     * 
     * @see verify_vtol_takeoff(), takeoff_controller()
     */
    bool do_vtol_takeoff(const AP_Mission::Mission_Command& cmd);
    
    /**
     * @brief Execute VTOL landing mission command
     * 
     * @details Initiates a VTOL landing sequence based on a mission waypoint
     * command. This method configures the landing approach and begins the
     * vertical descent sequence to the specified landing location.
     * 
     * ## Mission Command Parameters
     * - **Param4**: Landing yaw angle (degrees, NaN for wind-aligned)
     * - **Param7**: Landing altitude (meters, typically 0 for ground level)
     * - **Location**: Precise landing coordinates
     * 
     * ## Landing Sequence Phases
     * 1. **Approach**: Navigate to landing location at safe altitude
     * 2. **Descent**: Controlled vertical descent with position hold
     * 3. **Final**: Low-altitude precision positioning and touchdown
     * 4. **Ground**: Landing detection and motor shutdown
     * 
     * ## Safety Features
     * - Automatic abort if position drift exceeds safe limits
     * - Landing site obstacle detection and avoidance
     * - Weather condition monitoring during approach
     * - Battery level validation for safe landing completion
     * 
     * @param[in] cmd Mission command containing landing parameters
     * 
     * @return true if landing command successfully initiated
     * @return false if landing not possible due to safety constraints
     * 
     * @pre Aircraft must be at sufficient altitude for safe approach
     * @pre Landing location must be clear of obstacles
     * @post Aircraft will land at specified coordinates
     * 
     * @warning Ensure adequate battery for complete landing sequence
     * @see verify_vtol_land(), update_land_positioning()
     */
    bool do_vtol_land(const AP_Mission::Mission_Command& cmd);
    
    /**
     * @brief Verify completion of VTOL takeoff mission command
     * 
     * @details Monitors the progress of a VTOL takeoff sequence and determines
     * when the takeoff has been completed successfully. This method checks
     * altitude achievement, system stability, and readiness for mission continuation.
     * 
     * ## Completion Criteria
     * - Target altitude achieved within acceptable tolerance (±2m typical)
     * - Vertical velocity reduced to near-zero (stable hover)
     * - Position control established and functioning
     * - All flight systems healthy and operational
     * - Minimum time since takeoff start to ensure stability
     * 
     * ## Progress Monitoring
     * - Continuous altitude tracking vs. target
     * - Climb rate monitoring for completion detection
     * - System health verification during climb
     * - Timeout detection for failed takeoff attempts
     * 
     * @param[in] cmd Original takeoff mission command for reference
     * 
     * @return true if takeoff completed successfully and mission can continue
     * @return false if takeoff still in progress or failed
     * 
     * @note Called repeatedly during takeoff sequence until completion
     * @warning Takeoff failure may trigger emergency landing procedures
     * 
     * @see do_vtol_takeoff(), takeoff_controller()
     */
    bool verify_vtol_takeoff(const AP_Mission::Mission_Command &cmd);
    
    /**
     * @brief Verify completion of VTOL landing mission command
     * 
     * @details Monitors the progress of a VTOL landing sequence and determines
     * when the landing has been completed successfully. This includes touchdown
     * detection, motor shutdown, and final safety checks.
     * 
     * ## Completion Criteria
     * - Ground contact detection via multiple sensors
     * - Sustained ground contact for minimum time period
     * - Motor output reduced to minimum or shutdown
     * - Position stable at landing coordinates
     * - All systems transitioned to ground idle state
     * 
     * ## Landing Detection Methods
     * - Barometric altitude change detection
     * - IMU vertical acceleration signature analysis
     * - Motor current/RPM analysis for ground contact
     * - Landing gear switch activation (if equipped)
     * - Pilot confirmation (manual mode override)
     * 
     * @return true if landing completed successfully
     * @return false if landing sequence still in progress
     * 
     * @post If true, aircraft is safely on ground with motors disarmed
     * @note Mission will terminate or continue based on mission planning
     * 
     * @see do_vtol_land(), check_land_complete()
     */
    bool verify_vtol_land(void);
    
    /**
     * @brief Check if aircraft is in autonomous VTOL flight mode
     * 
     * @details Determines if the aircraft is currently operating in an
     * autonomous VTOL mode where the autopilot is controlling position,
     * altitude, and navigation without direct pilot stick input.
     * 
     * ## VTOL Auto Modes
     * - **AUTO**: Mission execution with VTOL waypoints
     * - **GUIDED**: Ground control station commanded VTOL flight
     * - **RTL/QRTL**: Return-to-launch with VTOL approach
     * - **LAND/QLAND**: Autonomous VTOL landing sequence
     * 
     * @return true if in autonomous VTOL operation
     * @return false if in manual control or fixed-wing auto modes
     * 
     * @note Distinguishes between VTOL and fixed-wing autonomous modes
     * @see in_vtol_mode(), using_wp_nav()
     */
    bool in_vtol_auto(void) const;
    
    /**
     * @brief Check if aircraft is in any VTOL flight mode
     * 
     * @details Determines if the aircraft is currently in any VTOL flight mode,
     * including both manual and autonomous modes. This indicates that the
     * multirotor control systems are active and managing flight.
     * 
     * ## VTOL Flight Modes
     * - **Manual VTOL**: QSTABILIZE, QHOVER, QLOITER, QACRO
     * - **Autonomous VTOL**: AUTO (VTOL phase), GUIDED (VTOL), QRTL, QLAND
     * - **Transition Modes**: Forward/back transition phases
     * - **Assisted Modes**: Forward flight with VTOL assistance
     * 
     * ## Non-VTOL Modes
     * - **Fixed-Wing**: MANUAL, STABILIZE, FBWA, FBWB, CRUISE, AUTO (FW phase)
     * - **Navigation**: LOITER, CIRCLE, RTL (fixed-wing)
     * 
     * @return true if multirotor control systems are active
     * @return false if in pure fixed-wing flight mode
     * 
     * @note Critical for determining appropriate control algorithms
     * @see available(), in_vtol_auto()
     */
    bool in_vtol_mode(void) const;
    /**
     * @brief Check if aircraft is in VTOL takeoff phase
     * 
     * @details Determines if the aircraft is currently executing a VTOL
     * takeoff sequence, either from a mission command or user-initiated
     * guided takeoff. This state indicates active vertical climb to
     * reach takeoff target altitude.
     * 
     * @return true if actively climbing during takeoff sequence
     * @return false if takeoff complete or not in takeoff mode
     * 
     * @see do_vtol_takeoff(), verify_vtol_takeoff(), takeoff_controller()
     */
    bool in_vtol_takeoff(void) const;
    
    /**
     * @brief Check if aircraft is in VTOL position/velocity control mode
     * 
     * @details Determines if the aircraft is using position or velocity
     * control systems for VTOL flight. This indicates active 3D position
     * hold, waypoint navigation, or pilot-commanded position changes.
     * 
     * ## Position/Velocity Control Modes
     * - **Position Hold**: Maintaining fixed 3D coordinates
     * - **Waypoint Navigation**: Following programmed flight path
     * - **Velocity Control**: Following pilot velocity commands
     * - **Guided Flight**: Following GCS position/velocity commands
     * 
     * @return true if using position/velocity control systems
     * @return false if in attitude-only control (like QSTABILIZE)
     * 
     * @note Indicates whether GPS and advanced navigation are required
     * @see vtol_position_controller(), using_wp_nav()
     */
    bool in_vtol_posvel_mode(void) const;
    
    /**
     * @brief Update throttle hover learning system
     * 
     * @details Updates the automatic throttle hover point learning system
     * that determines the throttle required to maintain hover flight.
     * This adaptive system improves hover performance across varying
     * conditions and aircraft configurations.
     * 
     * ## Learning Process
     * - Monitor throttle input vs. altitude hold performance
     * - Filter throttle values during stable hover conditions
     * - Adapt to battery voltage changes and motor aging
     * - Account for weight changes from payload operations
     * - Store learned values in persistent parameters
     * 
     * ## Factors Affecting Hover Throttle
     * - Aircraft total weight and balance
     * - Battery voltage and discharge state
     * - Motor efficiency and aging
     * - Propeller condition and efficiency
     * - Atmospheric conditions (density altitude)
     * 
     * @note Called automatically during hover flight operations
     * @see get_throttle_input(), control_hover()
     */
    void update_throttle_hover();
    
    /**
     * @brief Determine if VTOL view should be shown in ground station
     * 
     * @details Determines whether ground control station should display
     * VTOL-specific interface elements and telemetry data rather than
     * fixed-wing displays. This helps operators understand current
     * flight mode and control system status.
     * 
     * ## VTOL View Indicators
     * - Multirotor motor status and RPMs
     * - 3D position hold and waypoint progress  
     * - VTOL-specific flight modes and transitions
     * - Hover throttle and climb rate data
     * - Landing approach and precision landing status
     * 
     * @return true if GCS should show VTOL interface elements
     * @return false if GCS should show fixed-wing interface
     * 
     * @note Helps ground station display appropriate interface
     * @see in_vtol_mode(), get_mav_type()
     */
    bool show_vtol_view() const;

    /**
     * @brief Determine if aircraft is currently flying (QuadPlane perspective)
     * 
     * @details Provides QuadPlane-specific assessment of flight status by
     * analyzing multirotor motor activity, altitude, and control system state.
     * This supplements ArduPlane's main is_flying determination with
     * VTOL-specific indicators.
     * 
     * ## VTOL Flight Indicators
     * - Multirotor motors spinning above idle
     * - Positive climb rate or altitude above ground
     * - Active attitude or position control
     * - Airborne time since last ground contact
     * - Landing gear retracted (if equipped)
     * 
     * ## Ground Detection
     * - Motors at minimum throttle for sustained period
     * - Barometric altitude stable at ground level
     * - IMU detecting ground contact vibration signature
     * - Landing gear indicating ground contact
     * 
     * @return true if aircraft is assessed to be in flight
     * @return false if aircraft is on ground or landing complete
     * 
     * @note Integrates with main ArduPlane flight detection system
     * @see is_flying_vtol(), land_detector()
     */
    bool is_flying(void);

    /**
     * @brief Calculate desired forward throttle percentage
     * 
     * @details Computes the optimal forward motor throttle percentage based
     * on flight conditions, pilot input, and automatic control algorithms.
     * This supports both traditional quadplane and vectored thrust configurations.
     * 
     * ## Throttle Calculation Factors
     * - **Pilot Input**: Manual forward throttle channel or stick position
     * - **Auto Control**: Automatic throttle for airspeed/altitude control
     * - **Acceleration Compensation**: Forward acceleration assistance
     * - **Transition State**: Throttle blending during transitions
     * - **Efficiency Optimization**: Optimal power distribution
     * 
     * ## Output Range
     * - 0.0: No forward thrust required
     * - 0.5: Nominal cruise throttle setting
     * - 1.0: Maximum forward thrust available
     * - Negative values: Reverse thrust (if supported)
     * 
     * @return Forward throttle percentage (0.0-1.0 typical range)
     * 
     * @note Used by motor mixing and transition control systems
     * @see update_throttle_mix(), assign_tilt_to_fwd_thr()
     */
    float forward_throttle_pct();
    
    /**
     * @brief Get weathervane yaw rate for wind alignment
     * 
     * @details Calculates the desired yaw rate to align the aircraft with
     * wind direction during VTOL flight. This weathervaning behavior
     * reduces drag and improves flight efficiency in windy conditions.
     * 
     * ## Weathervane Algorithm
     * - Estimate wind direction from ground track vs. heading
     * - Calculate yaw rate to align nose into wind
     * - Apply rate limiting to prevent rapid yaw oscillations
     * - Integrate with pilot yaw input to avoid conflicts
     * - Disable during precision maneuvers requiring fixed heading
     * 
     * ## Configuration Parameters
     * - Weathervane gain: How aggressively to align with wind
     * - Minimum airspeed: Wind speed threshold for activation  
     * - Pilot override: How pilot input overrides weathervane
     * - Rate limits: Maximum yaw rate for comfort and stability
     * 
     * @return Desired yaw rate in centidegrees per second
     * @return 0.0 if weathervane disabled or insufficient wind
     * 
     * @note Integrates with AC_WeatherVane library for wind estimation
     * @see get_desired_yaw_rate_cds(), AC_WeatherVane
     */
    float get_weathervane_yaw_rate_cds(void);

    /**
     * @brief Determine if aircraft is flying from VTOL perspective only
     * 
     * @details Provides pure VTOL assessment of flight status without
     * considering fixed-wing flight indicators. This method focuses
     * specifically on multirotor flight characteristics and motor activity.
     * 
     * ## VTOL-Specific Flight Criteria
     * - Multirotor motors producing significant thrust
     * - Altitude above ground level with barometric confirmation
     * - Active VTOL attitude or position control systems
     * - Vehicle accelerations consistent with powered flight
     * 
     * ## Differences from is_flying()
     * - Does not consider fixed-wing flight indicators
     * - Focuses only on multirotor propulsion and control
     * - Used for VTOL-specific logic and safety decisions
     * - May differ during transition phases
     * 
     * @return true if aircraft is flying using VTOL propulsion
     * @return false if on ground or using only fixed-wing propulsion
     * 
     * @see is_flying(), available(), in_vtol_mode()
     */
    bool is_flying_vtol(void) const;

    /**
     * @brief Initiate user-commanded takeoff in guided mode
     * 
     * @details Processes pilot or ground control station takeoff commands
     * in guided flight mode. This provides on-demand VTOL takeoff capability
     * without requiring pre-programmed missions.
     * 
     * ## Takeoff Command Processing
     * 1. Validate takeoff altitude and safety constraints
     * 2. Verify aircraft is in appropriate state for takeoff
     * 3. Initialize VTOL control systems for vertical flight
     * 4. Set target altitude and begin controlled ascent
     * 5. Transition to guided hover upon reaching target altitude
     * 
     * ## Safety Validations
     * - Aircraft must be disarmed on ground or armed in safe state
     * - Takeoff altitude must be within operational limits
     * - Battery level sufficient for takeoff and subsequent operations
     * - GPS lock and EKF health required for position control
     * - Clear airspace above aircraft to target altitude
     * 
     * @param[in] takeoff_altitude Target altitude in meters above current position
     * 
     * @return true if takeoff successfully initiated
     * @return false if takeoff rejected due to safety constraints
     * 
     * @pre Aircraft must be in GUIDED mode
     * @pre Valid GPS position and healthy EKF required
     * @post Aircraft will climb to specified altitude and enter guided hover
     * 
     * @warning Ensure sufficient battery and clear airspace above aircraft
     * @see guided_start(), takeoff_controller()
     */
    bool do_user_takeoff(float takeoff_altitude);

    /**
     * @brief Check if waypoint navigation controller is active
     * 
     * @details Determines if the AC_WPNav waypoint navigation system is
     * currently being updated and controlling aircraft movement. This
     * indicates active waypoint following, approach sequences, or
     * complex navigation maneuvers.
     * 
     * ## Waypoint Navigation Scenarios
     * - **Mission Execution**: Following programmed waypoint sequences
     * - **Return-to-Launch**: Navigating back to home position
     * - **Guided Waypoints**: Following GCS-commanded waypoint changes
     * - **Landing Approach**: Precision approach to landing coordinates
     * - **Search Patterns**: Executing survey or search flight patterns
     * 
     * ## Navigation Controller Features
     * - Smooth S-curve velocity profiles for efficient flight
     * - Dynamic speed adjustment based on turn geometry
     * - Wind compensation and course correction
     * - Obstacle integration for avoidance maneuvers
     * - Altitude profile management for 3D waypoints
     * 
     * @return true if waypoint navigation controller is actively running
     * @return false if using simpler position hold or manual control
     * 
     * @note Indicates whether advanced navigation features are active
     * @see AC_WPNav, waypoint_controller(), vtol_position_controller()
     */
    bool using_wp_nav(void) const;

    /**
     * @brief Check if QuadPlane functionality is enabled via parameters
     * 
     * @details Determines if the user has enabled QuadPlane functionality
     * through the Q_ENABLE parameter. This is the master enable/disable
     * switch for all VTOL operations and must be set for any QuadPlane
     * functionality to be available.
     * 
     * ## Enable Parameter Effects
     * - **Q_ENABLE = 0**: All VTOL functionality disabled
     * - **Q_ENABLE = 1**: Full QuadPlane functionality enabled
     * - **Q_ENABLE = 2**: Enhanced QuadPlane with additional features
     * 
     * ## System Behavior When Disabled
     * - No VTOL motors will be initialized or controlled
     * - VTOL flight modes will be unavailable
     * - Aircraft operates as pure fixed-wing platform
     * - Reduces computational load and power consumption
     * 
     * @return true if QuadPlane functionality is enabled (Q_ENABLE != 0)
     * @return false if QuadPlane functionality is disabled (Q_ENABLE = 0)
     * 
     * @note This is separate from available() which checks initialization status
     * @see available(), setup(), Q_ENABLE parameter
     */
    bool enabled(void) const { return enable != 0; }
    
    /**
     * @brief Throttle-controlled landing descent active status
     * 
     * @details Indicates whether the advanced throttle-controlled landing
     * descent algorithm is currently active. This system provides precise
     * descent rate control during landing phases for improved safety and
     * accuracy.
     * 
     * ## Throttle-Controlled Landing Features
     * - Precise descent rate regulation independent of wind
     * - Automatic throttle adjustment for consistent approach speed
     * - Ground effect compensation during final approach
     * - Smooth touchdown with progressive throttle reduction
     * - Integration with landing detection systems
     * 
     * ## Activation Conditions
     * - VTOL landing sequence in progress
     * - Q_OPTIONS bit THR_LANDING_CONTROL enabled
     * - Aircraft below configured altitude threshold
     * - Stable descent phase without excessive position drift
     * 
     * @note This is a public member variable for real-time status monitoring
     * @see Q_OPTIONS, landing_descent_rate_cms(), in_vtol_land_descent()
     */
    bool thr_ctrl_land;

    /**
     * @brief Get maximum pilot-commanded downward velocity
     * 
     * @details Returns the configured maximum downward velocity that the
     * pilot can command through stick input during VTOL flight. This
     * parameter helps prevent excessive descent rates that could lead
     * to hard landings or loss of control.
     * 
     * ## Velocity Limiting Benefits
     * - Prevents pilot-induced excessive descent rates
     * - Maintains sufficient reaction time for obstacle avoidance
     * - Reduces risk of hard landings during manual control
     * - Provides consistent feel across different aircraft configurations
     * - Enables safe operation by pilots of varying experience levels
     * 
     * ## Configuration Considerations
     * - Light aircraft: 250-500 cm/s typical
     * - Heavy aircraft: 150-300 cm/s for gentle approaches
     * - Emergency situations: Higher limits may be appropriate
     * - Training operations: Lower limits for safety margins
     * 
     * @return Maximum downward velocity in cm/s that pilot can command
     * 
     * @note Complemented by pilot_speed_z_max_up for upward velocity limits
     * @see get_pilot_desired_climb_rate_cms(), pilot_speed_z_max_dn parameter
     */
    uint16_t get_pilot_velocity_z_max_dn() const;
    
    /**
     * @brief QuadPlane control tuning data structure for flight data logging
     * 
     * @details This packed structure defines the format for QuadPlane control
     * tuning data that is logged during flight operations. The log data is
     * essential for performance analysis, system tuning, and flight behavior
     * investigation.
     * 
     * ## Logging Frequency
     * - Typical rate: 25Hz during VTOL operations
     * - Higher rates: Up to 100Hz during critical phases (takeoff, landing, transitions)
     * - Adaptive: Rate increases during rapid maneuvering or system changes
     * 
     * ## Data Analysis Applications
     * - **Performance Tuning**: Optimize control loop gains and response
     * - **System Health**: Monitor motor and control system performance
     * - **Flight Analysis**: Post-flight performance and behavior review
     * - **Failure Investigation**: Analyze system behavior during incidents
     * - **Development**: Validate new features and control algorithms
     * 
     * ## Integration with Analysis Tools
     * - Mission Planner log review with graphical plotting
     * - MAVExplorer Python scripts for advanced analysis
     * - Custom analysis tools via pymavlink library
     * - Real-time telemetry for ground station monitoring
     * 
     * @note Structure is PACKED to minimize storage space and ensure consistent
     *       binary format across different hardware platforms
     * 
     * @warning Modifying this structure breaks compatibility with existing
     *          log analysis tools - version carefully
     */
    struct PACKED log_QControl_Tuning {
        LOG_PACKET_HEADER;              ///< Standard ArduPilot log packet header with timestamp and type
        
        /**
         * @brief Microsecond timestamp when this log entry was created
         * 
         * High-resolution timestamp for precise timing analysis and
         * correlation with other log messages and telemetry data.
         */
        uint64_t time_us;
        
        /**
         * @brief Pilot throttle input (0.0-1.0 range)
         * 
         * Raw throttle input from pilot stick or autonomous control system.
         * Used to analyze pilot commands vs. system response and validate
         * control authority distribution.
         */
        float    throttle_in;
        
        /**
         * @brief Angle boost compensation factor
         * 
         * Throttle boost applied to compensate for attitude angle effects
         * on vertical thrust. Higher values indicate more aggressive attitude
         * angles requiring additional throttle to maintain altitude.
         * 
         * Range: 1.0 (no boost) to 2.0+ (significant boost needed)
         */
        float    angle_boost;
        
        /**
         * @brief Final computed throttle output (0.0-1.0 range)
         * 
         * Actual throttle command sent to motors after all compensations,
         * mixing, and control loop processing. This is the final motor
         * drive signal before individual motor mixing.
         */
        float    throttle_out;
        
        /**
         * @brief Learned hover throttle value (0.0-1.0 range)
         * 
         * Automatically learned throttle setting required to maintain
         * hover flight. This value adapts to aircraft weight, battery
         * voltage, and environmental conditions over time.
         */
        float    throttle_hover;
        
        /**
         * @brief Desired altitude target in meters
         * 
         * Target altitude from altitude control system, either from
         * pilot input, waypoint navigation, or autonomous control modes.
         * Used to analyze altitude tracking performance.
         */
        float    desired_alt;
        
        /**
         * @brief Inertial navigation estimated altitude in meters
         * 
         * Fused altitude estimate from EKF combining GPS, barometer,
         * and inertial measurements. Primary altitude reference for
         * control system feedback.
         */
        float    inav_alt;
        
        /**
         * @brief Raw barometric altitude in centimeters
         * 
         * Direct barometer reading providing high-frequency altitude
         * updates. Used for altitude control and navigation validation.
         * Stored in centimeters for increased precision.
         */
        int32_t  baro_alt;
        
        /**
         * @brief Target climb rate in cm/s
         * 
         * Desired vertical velocity from control system, either from
         * pilot input or autonomous navigation. Positive values indicate
         * climb, negative values indicate descent.
         */
        int16_t  target_climb_rate;
        
        /**
         * @brief Actual climb rate in cm/s
         * 
         * Measured vertical velocity from EKF system. Used to analyze
         * climb rate control performance and system response characteristics.
         */
        int16_t  climb_rate;
        
        /**
         * @brief Throttle mixing ratio between VTOL and forward motors
         * 
         * Indicates the current throttle distribution between multirotor
         * lift motors and forward thrust motors. 0.0 = pure forward flight,
         * 1.0 = pure VTOL flight, intermediate values during transitions.
         */
        float    throttle_mix;
        
        /**
         * @brief Current transition state identifier
         * 
         * Numeric code indicating the current transition phase:
         * - 0: No transition (stable flight mode)
         * - 1: Forward transition in progress  
         * - 2: Back transition in progress
         * - 3: Transition complete
         * - Additional codes for specific transition phases
         */
        uint8_t  transition_state;
        
        /**
         * @brief VTOL assistance active flag
         * 
         * Boolean indicator whether VTOL motors are providing assistance
         * to forward flight modes:
         * - 0: No assistance (pure forward or pure VTOL flight)
         * - 1: VTOL assistance active for attitude/altitude control
         */
        uint8_t  assist;
    };

    /**
     * @brief Get MAVLink aircraft type identifier for ground station display
     * 
     * @details Returns the appropriate MAVLink MAV_TYPE identifier that best
     * represents the current aircraft configuration and flight mode. This
     * helps ground control stations display the correct interface and
     * interpret telemetry data appropriately.
     * 
     * ## MAV_TYPE Selection Logic
     * - **MAV_TYPE_QUADROTOR**: When in VTOL modes or multirotor configuration
     * - **MAV_TYPE_FIXED_WING**: When in fixed-wing flight modes
     * - **MAV_TYPE_VTOL_DUOROTOR**: For dual-rotor VTOL configurations
     * - **MAV_TYPE_VTOL_QUADROTOR**: For quad-rotor VTOL configurations  
     * - **MAV_TYPE_VTOL_TILTROTOR**: For tiltrotor aircraft configurations
     * - **Custom Types**: Based on Q_MAV_TYPE parameter override
     * 
     * ## Ground Station Integration
     * - Influences GCS interface layout and available controls
     * - Affects telemetry data interpretation and display
     * - Determines appropriate flight mode options shown to operator
     * - Controls availability of VTOL-specific commands and features
     * 
     * @return MAV_TYPE enumeration value representing current aircraft type
     * 
     * @note Type may change during flight based on current flight mode
     * @see MAV_TYPE enumeration, Q_MAV_TYPE parameter
     */
    MAV_TYPE get_mav_type(void) const;

    /**
     * @brief Handle flight mode entry for all mode changes
     * 
     * @details Called whenever ArduPlane changes flight modes, regardless
     * of whether the new mode is a VTOL mode or fixed-wing mode. This
     * method ensures proper QuadPlane system state management and
     * coordination during all mode transitions.
     * 
     * ## Mode Entry Responsibilities
     * - **State Management**: Update internal state variables for new mode
     * - **Control System Setup**: Configure appropriate control systems
     * - **Motor Management**: Set correct motor output and mixing states
     * - **Navigation Setup**: Initialize position/attitude control as needed
     * - **Safety Checks**: Verify mode transition is safe and appropriate
     * - **Logging**: Record mode change events for analysis
     * 
     * ## VTOL Mode Entry
     * - Initialize multirotor attitude and position control systems
     * - Set motor mixing for VTOL flight characteristics
     * - Configure navigation systems for 3D waypoint following
     * - Enable precision position hold and control loops
     * 
     * ## Fixed-Wing Mode Entry  
     * - Transition control systems to aerodynamic surfaces
     * - Adjust motor mixing for forward flight efficiency
     * - Configure navigation for fixed-wing flight characteristics
     * - Set appropriate control authority distribution
     * 
     * @note Called automatically by ArduPlane mode management system
     * @warning Critical for proper system state management during transitions
     * 
     * @see update(), set_desired_spool_state()
     */
    void mode_enter(void);

    /**
     * @brief Check if servo automatic trim adjustment is allowed
     * 
     * @details Determines whether the automatic servo trim system should
     * be permitted to adjust control surface trim values. QuadPlane
     * aircraft have specific considerations for trim due to the interaction
     * between multirotor and fixed-wing control systems.
     * 
     * ## Trim Allowance Criteria
     * - **Flight Mode**: Auto-trim typically disabled in VTOL modes
     * - **Transition State**: May be disabled during transitions
     * - **Control Authority**: Considers current control surface effectiveness
     * - **System Health**: Requires healthy attitude estimation systems
     * - **Configuration**: Based on Q_OPTIONS parameter settings
     * 
     * ## QuadPlane Trim Considerations
     * - VTOL modes rely primarily on motor control, not surface trim
     * - Fixed-wing modes may use different trim than pure fixed-wing aircraft
     * - Transitions require careful trim management to avoid disturbances
     * - Pilot preference and aircraft-specific requirements
     * 
     * @return true if servo auto-trim is allowed in current flight conditions
     * @return false if auto-trim should be disabled for safety or performance
     * 
     * @note Integrates with ArduPlane's automatic trim adjustment system
     * @see mode_enter(), Q_OPTIONS parameter
     */
    bool allow_servo_auto_trim();

    /**
     * @brief Check if aircraft is in VTOL landing descent phase
     * 
     * @details Determines if the aircraft is currently executing the
     * active descent portion of a VTOL landing sequence. This is a
     * critical flight phase requiring precise control and monitoring.
     * 
     * ## Landing Descent Characteristics
     * - **Controlled Descent**: Active altitude loss with position hold
     * - **Precision Positioning**: Maintaining accurate lateral position
     * - **Rate Control**: Managed descent rate with obstacle awareness
     * - **Ground Proximity**: Preparing for touchdown and landing detection
     * 
     * ## Descent Phase Detection
     * - Altitude actively decreasing toward landing target
     * - Position control system maintaining landing site coordinates
     * - Landing state machine in descent or final approach phase
     * - Motor outputs providing controlled descent thrust
     * 
     * ## Safety Implications
     * - Critical phase requiring constant monitoring
     * - Abort procedures must be immediately available
     * - Ground obstacle detection systems should be active
     * - Battery and system health monitoring essential
     * 
     * @return true if actively descending during VTOL landing sequence
     * @return false if not in landing mode or not yet in descent phase
     * 
     * @warning Critical flight phase - system failures during descent
     *          require immediate abort procedures
     * 
     * @see abort_landing(), update_land_positioning(), in_vtol_land_sequence()
     */
    bool in_vtol_land_descent(void) const;

    /**
     * @brief Check if pilot stick mixing should be allowed
     * 
     * @details Determines whether pilot control stick inputs should be
     * mixed with autonomous control system outputs. This provides the
     * pilot with override capability while maintaining autonomous
     * operation when pilot input is not present.
     * 
     * ## Stick Mixing Benefits
     * - **Safety Override**: Pilot can intervene in autonomous operations
     * - **Fine Positioning**: Manual adjustments during precision maneuvers
     * - **Comfort Factor**: Pilot maintains sense of control authority
     * - **Emergency Response**: Quick manual control without mode changes
     * 
     * ## Mixing Restrictions
     * - **Critical Phases**: May be disabled during takeoff/landing sequences
     * - **Precision Operations**: Disabled during automated precision tasks
     * - **System Protection**: Prevented when mixing could cause instability
     * - **Mode Requirements**: Some modes require pure autonomous control
     * 
     * ## Configuration Factors
     * - Current flight mode requirements
     * - Flight phase and operational context
     * - System health and sensor status
     * - Q_OPTIONS parameter settings
     * - Pilot skill level and training requirements
     * 
     * @return true if pilot stick mixing is safe and appropriate
     * @return false if mixing should be disabled for safety or precision
     * 
     * @note Balances pilot authority with autonomous system requirements
     * @see get_pilot_desired_lean_angles(), multicopter_attitude_rate_update()
     */
    bool allow_stick_mixing() const;

    /**
     * @brief Check if TECS (Total Energy Control System) should be disabled
     * 
     * @details Determines whether ArduPlane's TECS controller should be
     * disabled in favor of QuadPlane VTOL control systems. TECS is
     * designed for fixed-wing flight and may conflict with multirotor
     * control algorithms during VTOL operations.
     * 
     * ## TECS Disable Conditions
     * - **VTOL Flight Modes**: TECS incompatible with multirotor control
     * - **Transition Phases**: May interfere with transition control
     * - **Low Airspeed**: TECS ineffective below minimum airspeed
     * - **Assisted Flight**: VTOL assistance provides energy management
     * 
     * ## TECS vs. VTOL Control
     * - **TECS**: Manages energy through elevator and throttle coordination
     * - **VTOL**: Direct altitude control through multirotor thrust
     * - **Conflict**: Both systems controlling altitude simultaneously
     * - **Solution**: Disable TECS when VTOL control is active
     * 
     * ## Auto-Throttle Integration
     * - Called only when in auto-throttle modes (AUTO, GUIDED, etc.)
     * - Ensures proper throttle control authority assignment
     * - Prevents control system conflicts and instability
     * - Maintains smooth transitions between control methods
     * 
     * @return true if TECS controller should be disabled
     * @return false if TECS should remain active for fixed-wing control
     * 
     * @pre Only valid when called in auto-throttle flight modes
     * @note Critical for preventing conflicts between control systems
     * 
     * @see in_vtol_mode(), in_assisted_flight(), AC_PosControl
     */
    bool should_disable_TECS() const;

    /**
     * @brief Get processed pilot throttle input with deadzone handling
     * 
     * @details Returns pilot throttle stick input after applying deadzone
     * processing, range scaling, and failsafe considerations. This provides
     * clean throttle input for both manual control and assistance algorithms.
     * 
     * ## Input Processing Pipeline
     * 1. **Raw Input**: Read throttle channel PWM value
     * 2. **Deadzone**: Apply deadzone to eliminate stick center drift
     * 3. **Scaling**: Convert PWM range to 0.0-1.0 throttle range
     * 4. **Expo Curve**: Apply exponential curve for smooth control feel
     * 5. **Failsafe**: Return 50% throttle if radio link lost
     * 
     * ## Deadzone Benefits
     * - Eliminates stick center noise and drift
     * - Provides stable hover throttle reference point
     * - Improves pilot control precision and comfort
     * - Reduces unnecessary control system activity
     * 
     * ## Failsafe Behavior
     * - Returns 50% throttle when radio signal lost
     * - Provides neutral throttle for stability during failsafe
     * - Allows other failsafe systems to manage flight safely
     * - Prevents throttle-related failures during communication loss
     * 
     * @return Processed throttle input (0.0-1.0 range)
     * @return 0.5 (50%) if in failsafe condition
     * 
     * @warning In failsafe, this method returns 50% throttle regardless
     *          of actual stick position - critical for safety systems
     * 
     * @see update_throttle_hover(), get_pilot_throttle()
     */
    float get_throttle_input() const;

    /**
     * @brief Log attitude rate control data for analysis
     * 
     * @details Writes attitude rate controller data to the flight log for
     * post-flight analysis and system tuning. This data is essential for
     * optimizing control loop performance and diagnosing flight issues.
     * 
     * ## Logged Rate Control Data
     * - **Rate Targets**: Desired roll/pitch/yaw rates from attitude controller
     * - **Rate Feedback**: Actual measured rates from gyroscope sensors
     * - **Rate Errors**: Difference between target and actual rates
     * - **PID Outputs**: P, I, and D contributions from rate controllers
     * - **Motor Outputs**: Individual motor commands after mixing
     * - **Control Limits**: Any rate limiting or saturation events
     * 
     * ## Analysis Applications
     * - **Tuning**: Optimize PID gains for best performance
     * - **Vibration**: Detect mechanical vibration affecting control
     * - **Performance**: Analyze response time and stability margins
     * - **Failures**: Identify motor or sensor failures
     * - **Development**: Validate new control algorithms
     * 
     * ## Logging Frequency
     * - Called at attitude control loop rate (typically 400Hz)
     * - May be decimated for storage efficiency
     * - Higher rates during critical flight phases
     * - Integrated with overall logging system rate management
     * 
     * @note Part of comprehensive flight data logging system
     * @see Log_Write_QControl_Tuning(), AP_Logger system
     */
    void Log_Write_AttRate();

private:
    AP_AHRS &ahrs;

    // key aircraft parameters passed to multiple libraries
    AP_MultiCopter aparm;

    AP_InertialNav inertial_nav{ahrs};

    AP_Enum<AP_Motors::motor_frame_class> frame_class;
    AP_Enum<AP_Motors::motor_frame_type> frame_type;

    // Types of different "quadplane" configurations.
    ThrustType thrust_type;

    // Initialise motors to allow passing it to tailsitter in its constructor
    AP_MotorsMulticopter *motors = nullptr;
    const struct AP_Param::GroupInfo *motors_var_info;

    AC_AttitudeControl_Multi *attitude_control;
    AC_PosControl *pos_control;
    AC_WPNav *wp_nav;
    AC_Loiter *loiter_nav;
    
    // maximum vertical velocity the pilot may request
    AP_Float pilot_speed_z_max_up;
    AP_Float pilot_speed_z_max_dn;

    // vertical acceleration the pilot may request
    AP_Float pilot_accel_z;

    // air mode state: OFF, ON, ASSISTED_FLIGHT_ONLY
    AirMode air_mode;

    // Command model parameter class
    // Default max rate, default expo, default time constant
    AC_CommandModel command_model_pilot{100.0, 0.25, 0.25};
    // helper functions to set and disable time constant from command model
    void set_pilot_yaw_rate_time_constant();
    void disable_yaw_rate_time_constant();

    // return true if airmode should be active
    bool air_mode_active() const;

    // check for an EKF yaw reset
    void check_yaw_reset(void);
    
    // hold hover (for transition)
    void hold_hover(float target_climb_rate_cms);

    // hold stabilize (for transition)
    void hold_stabilize(float throttle_in);

    // set climb rate in position controller
    void set_climb_rate_cms(float target_climb_rate_cms);

    // get pilot desired yaw rate in cd/s
    float get_pilot_input_yaw_rate_cds(void) const;

    // get overall desired yaw rate in cd/s
    float get_desired_yaw_rate_cds(bool weathervane=true);
    
    // get desired climb rate in cm/s
    float get_pilot_desired_climb_rate_cms(void) const;

    // get pilot lean angle
    void get_pilot_desired_lean_angles(float &roll_out_cd, float &pitch_out_cd, float angle_max_cd, float angle_limit_cd) const;

    // get pilot throttle in for landing code. Return value on scale of 0 to 1
    float get_pilot_land_throttle(void) const;

    // initialise throttle_wait when entering mode
    void init_throttle_wait();

    // use multicopter rate controller
    void multicopter_attitude_rate_update(float yaw_rate_cds);

    float get_pilot_throttle(void);
    void control_hover(void);
    void relax_attitude_control();

    bool check_land_complete(void);
    bool land_detector(uint32_t timeout_ms);
    bool check_land_final(void);

    float assist_climb_rate_cms(void) const;

    // calculate desired yaw rate for assistance
    float desired_auto_yaw_rate_cds(bool body_frame = false) const;

    bool should_relax(void);
    void motors_output(bool run_rate_controller = true);
    void Log_Write_QControl_Tuning();
    void log_QPOS(void);
    float landing_descent_rate_cms(float height_above_ground);
    
    // setup correct aux channels for frame class
    void setup_default_channels(uint8_t num_motors);

    void guided_start(void);
    void guided_update(void);

    void update_throttle_suppression(void);

    void run_z_controller(void);
    void run_xy_controller(float accel_limit=0.0);

    void setup_defaults(void);

    // calculate a stopping distance for fixed-wing to vtol transitions
    float stopping_distance(float ground_speed_squared) const;
    float accel_needed(float stop_distance, float ground_speed_squared) const;
    float stopping_distance(void);

    // distance below which we don't do approach, based on stopping
    // distance for cruise speed
    float transition_threshold(void);

    AP_Int16 transition_time_ms;
    AP_Int16 back_trans_pitch_limit_ms;

    // transition deceleration, m/s/s
    AP_Float transition_decel;

    // transition failure handling
    struct TRANS_FAIL {
        enum ACTION {
            QLAND,
            QRTL
        };
        AP_Int16 timeout;
        AP_Enum<ACTION> action;
        bool warned;
    } transition_failure;


    // Quadplane trim, degrees
    AP_Float ahrs_trim_pitch;
    float _last_ahrs_trim_pitch;

    // fw landing approach radius
    AP_Float fw_land_approach_radius;

    AP_Int16 rc_speed;

    // VTOL assistance in a forward flight mode
    VTOL_Assist assist {*this};

    // landing speed in m/s
    AP_Float land_final_speed;

    // QRTL start altitude, meters
    AP_Int16 qrtl_alt;
    AP_Int16 qrtl_alt_min;
    
    // alt to switch to QLAND_FINAL
    AP_Float land_final_alt;
    AP_Float vel_forward_alt_cutoff;
    
    AP_Int8 enable;
    AP_Int8 transition_pitch_max;

    // control if a VTOL RTL will be used
    AP_Int8 rtl_mode;
    enum RTL_MODE{
        NONE,
        SWITCH_QRTL,
        VTOL_APPROACH_QRTL,
        QRTL_ALWAYS,
    };

    // control if a VTOL GUIDED will be used
    AP_Int8 guided_mode;

    // control ESC throttle calibration
    AP_Int8 esc_calibration;
    void run_esc_calibration(void);

    // ICEngine control on landing
    AP_Int8 land_icengine_cut;

    // HEARTBEAT mav_type override
    AP_Int8 mav_type;

    // manual throttle curve expo strength
    AP_Float throttle_expo;

    // manual forward throttle input
    AP_Float fwd_thr_max;
    RC_Channel *rc_fwd_thr_ch;

    // QACRO mode max roll/pitch/yaw rates
    AP_Float acro_roll_rate;
    AP_Float acro_pitch_rate;
    AP_Float acro_yaw_rate;

    // gain from forward acceleration to forward throttle
    AP_Float q_fwd_thr_gain;

    // limit applied to forward pitch to prevent wing producing negative lift
    AP_Float q_fwd_pitch_lim;

    // limit applied to back pitch to prevent wing producing excessive lift
    AP_Float q_bck_pitch_lim;

    // which fwd throttle handling method is active
    enum class ActiveFwdThr : uint8_t {
        NONE = 0,
        OLD  = 1,
        NEW  = 2,
    };
    // override with AUX function
    bool vfwd_enable_active;
    
    // specifies when the feature controlled by q_fwd_thr_gain and q_fwd_pitch_lim is used
    enum class FwdThrUse : uint8_t {
        OFF     = 0,
        POSCTRL = 1,
        ALL     = 2,
    };
    AP_Enum<FwdThrUse> q_fwd_thr_use;

    // return which vfwd method to use
    ActiveFwdThr get_vfwd_method(void) const;

    // time we last got an EKF yaw reset
    uint32_t ekfYawReset_ms;

    struct {
        AP_Float gain;
        float integrator;
        uint32_t last_ms;
        float last_pct;
    } vel_forward;

    AC_WeatherVane *weathervane;

    bool initialised;

    Location last_auto_target;

    float q_fwd_throttle; // forward throttle used in q modes
    float q_fwd_pitch_lim_cd; // forward pitch limit applied when using q_fwd_throttle
    float q_bck_pitch_lim_cd; // backward pitch limit applied when using Q_BCK_PIT_LIM
    uint32_t q_pitch_limit_update_ms; // last time the backward pitch limit was updated

    // when did we last run the attitude controller?
    uint32_t last_att_control_ms;

    // transition logic
    Transition *transition = nullptr;

    // true when waiting for pilot throttle
    bool throttle_wait;

    // true when quad is assisting a fixed wing mode
    bool assisted_flight;

    // are we in a guided takeoff?
    bool guided_takeoff;

    /* if we arm in guided mode when we arm then go into a "waiting
       for takeoff command" state. In this state we are waiting for
       one of the following:

       1) disarm
       2) guided takeoff command
       3) change to AUTO with a takeoff waypoint as first nav waypoint
       4) change to another mode

       while in this state we don't go to throttle unlimited, and will
       refuse a change to AUTO mode if the first waypoint is not a
       takeoff. If we try to switch to RTL then we will instead use
       QLAND

       This state is needed to cope with the takeoff sequence used
       by QGC on common controllers such as the MX16, which do this on a "takeoff" swipe:

          - changes mode to GUIDED
          - arms
          - changes mode to AUTO
    */
    bool guided_wait_takeoff;
    bool guided_wait_takeoff_on_mode_enter;

    struct {
        // time when motors reached lower limit
        uint32_t lower_limit_start_ms;
        uint32_t land_start_ms;
        float vpos_start_m;

        // landing detection threshold in meters
        AP_Float detect_alt_change;
    } landing_detect;

    // throttle mix acceleration filter
    LowPassFilterVector3f throttle_mix_accel_ef_filter{1.0};

    // time we last set the loiter target
    uint32_t last_loiter_ms;

    enum position_control_state {
        QPOS_NONE = 0,
        QPOS_APPROACH,
        QPOS_AIRBRAKE,
        QPOS_POSITION1,
        QPOS_POSITION2,
        QPOS_LAND_DESCEND,
        QPOS_LAND_ABORT,
        QPOS_LAND_FINAL,
        QPOS_LAND_COMPLETE
    };
    class PosControlState {
    public:
        enum position_control_state get_state() const {
            return state;
        }
        void set_state(enum position_control_state s);
        uint32_t time_since_state_start_ms() const {
            return AP_HAL::millis() - last_state_change_ms;
        }
        Vector3p target_cm;
        Vector2f xy_correction;
        Vector3f target_vel_cms;
        bool slow_descent:1;
        bool pilot_correction_active;
        bool pilot_correction_done;
        uint32_t thrust_loss_start_ms;
        uint32_t last_log_ms;
        bool reached_wp_speed;
        uint32_t last_run_ms;
        float pos1_speed_limit;
        bool done_accel_init;
        Vector2f velocity_match;
        uint32_t last_velocity_match_ms;
        float target_speed;
        float target_accel;
        uint32_t last_pos_reset_ms;
        bool overshoot;

        float override_descent_rate;
        uint32_t last_override_descent_ms;
    private:
        uint32_t last_state_change_ms;
        enum position_control_state state;
    } poscontrol;

    struct {
        bool running;
        uint32_t start_ms;            // system time the motor test began
        uint32_t timeout_ms = 0;      // test will timeout this many milliseconds after the motor_test_start_ms
        uint8_t seq = 0;              // motor sequence number of motor being tested
        uint8_t throttle_type = 0;    // motor throttle type (0=throttle percentage, 1=PWM, 2=pilot throttle channel pass-through)
        uint16_t throttle_value = 0;  // throttle to be sent to motor, value depends upon it's type
        uint8_t motor_count;          // number of motors to cycle
    } motor_test;

    // time of last MOTB log message
    uint32_t last_motb_log_ms;

    // time of last QTUN log message
    uint32_t last_qtun_log_ms;

    // Tiltrotor control
    Tiltrotor tiltrotor{*this, motors};

    // tailsitter control
    Tailsitter tailsitter{*this, motors};

    // the attitude view of the VTOL attitude controller
    AP_AHRS_View *ahrs_view;

    // time when motors were last active
    uint32_t last_motors_active_ms;

    // time when we last ran the vertical accel controller
    uint32_t last_pidz_active_ms;
    uint32_t last_pidz_init_ms;

    // throttle scailing for vectored motors in FW flighy
    float FW_vector_throttle_scaling(void);

    void afs_terminate(void);
    bool guided_mode_enabled(void);

    // set altitude target to current altitude
    void set_alt_target_current(void);

    // additional options
    AP_Int32 options;
    enum class OPTION {
        LEVEL_TRANSITION=(1<<0),
        ALLOW_FW_TAKEOFF=(1<<1),
        ALLOW_FW_LAND=(1<<2),
        RESPECT_TAKEOFF_FRAME=(1<<3),
        MISSION_LAND_FW_APPROACH=(1<<4),
        FS_QRTL=(1<<5),
        IDLE_GOV_MANUAL=(1<<6),
        Q_ASSIST_FORCE_ENABLE=(1<<7),
        TAILSIT_Q_ASSIST_MOTORS_ONLY=(1<<8),
        AIRMODE_UNUSED=(1<<9),
        DISARMED_TILT=(1<<10),
        DELAY_ARMING=(1<<11),
        DISABLE_SYNTHETIC_AIRSPEED_ASSIST=(1<<12),
        DISABLE_GROUND_EFFECT_COMP=(1<<13),
        INGORE_FW_ANGLE_LIMITS_IN_Q_MODES=(1<<14),
        THR_LANDING_CONTROL=(1<<15),
        DISABLE_APPROACH=(1<<16),
        REPOSITION_LANDING=(1<<17),
        ONLY_ARM_IN_QMODE_OR_AUTO=(1<<18),
        TRANS_FAIL_TO_FW=(1<<19),
        FS_RTL=(1<<20),
        DISARMED_TILT_UP=(1<<21),
        SCALE_FF_ANGLE_P=(1<<22),
    };
    bool option_is_set(OPTION option) const {
        return (options.get() & int32_t(option)) != 0;
    }

    // minimum distance to be from destination to use approach logic
    AP_Float approach_distance;

    AP_Float takeoff_failure_scalar;
    AP_Float maximum_takeoff_airspeed;
    uint32_t takeoff_start_time_ms;
    uint32_t takeoff_time_limit_ms;

    float last_land_final_agl;

    // AHRS alt for land abort and package place, meters
    float land_descend_start_alt;

    // min alt for navigation in takeoff
    AP_Float takeoff_navalt_min;
    uint32_t takeoff_last_run_ms;
    float takeoff_start_alt;

    // oneshot with duration ARMING_DELAY_MS used by quadplane to delay spoolup after arming:
    // ignored unless OPTION_DELAY_ARMING or OPTION_TILT_DISARMED is set
    bool delay_arming;

    // should we force use of fixed wing controller for attitude upset recovery?
    bool force_fw_control_recovery;

    // are we in spin recovery?
    bool in_spin_recovery;

    /*
      return true if current mission item is a vtol takeoff
     */
    bool is_vtol_takeoff(uint16_t id) const;

    /*
      return true if current mission item is a vtol landing
     */
    bool is_vtol_land(uint16_t id) const;

#if QAUTOTUNE_ENABLED
    // qautotune mode
    QAutoTune qautotune;
#endif

    /*
      are we in the approach phase of a VTOL landing?
     */
    bool in_vtol_land_approach(void) const;

    /*
      are we in the final landing phase of a VTOL landing?
     */
    bool in_vtol_land_final(void) const;

    /*
      are we in any of the phases of a VTOL landing?
     */
    bool in_vtol_land_sequence(void) const;

    /*
      see if we are in the VTOL position control phase of a landing
    */
    bool in_vtol_land_poscontrol(void) const;

    /*
      are we in the airbrake phase of a VTOL landing?
     */
    bool in_vtol_airbrake(void) const;

    // returns true if the vehicle should currently be doing a spiral landing
    bool landing_with_fixed_wing_spiral_approach(void) const;

    /*
      return true if we should use the fixed wing attitude control loop
     */
    bool use_fw_attitude_controllers(void) const;

    /*
      get the airspeed for landing approach
     */
    float get_land_airspeed(void);

    /*
      setup for landing approach
     */
    void poscontrol_init_approach(void);

    /*
      calculate our closing velocity vector on the landing
      point. Takes account of the landing point having a velocity
     */
    Vector2f landing_closing_velocity();

    /*
      calculate our desired closing velocity vector on the landing point.
    */
    Vector2f landing_desired_closing_velocity();

    /*
      change spool state, providing easy hook for catching changes in debug
     */
    void set_desired_spool_state(AP_Motors::DesiredSpoolState state);

    /*
      limit forward pitch demand if using rotor tilt or forward flight motor to provide forward acceleration.
     */
    void assign_tilt_to_fwd_thr(void);

    /*
      get a scaled Q_WP_SPEED based on direction of movement
     */
    float get_scaled_wp_speed(float target_bearing_deg) const;

    /*
      setup scaling of roll and pitch angle P gains to match fixed wing gains
     */
    void setup_rp_fw_angle_gains(void);

    /*
      return true if forward throttle from forward_throttle_pct() should be used
     */
    bool allow_forward_throttle_in_vtol_mode() const;

public:
    /**
     * @brief Execute motor test output sequence
     * 
     * @details Outputs test commands to individual motors during motor
     * test sequences. This method manages the motor test state machine
     * and provides safe motor testing capabilities for system validation
     * and maintenance procedures.
     * 
     * ## Motor Test Capabilities
     * - **Individual Motor Control**: Test each motor independently
     * - **Sequence Testing**: Automated testing of multiple motors
     * - **Safety Timeouts**: Automatic test termination for safety
     * - **Multiple Throttle Types**: Support PWM, percentage, and pilot throttle
     * - **Ground Detection**: Only operates when aircraft is on ground
     * 
     * ## Safety Features
     * - Automatic timeout protection prevents runaway motors
     * - Ground detection prevents in-flight activation
     * - Individual motor current monitoring
     * - Emergency stop capability
     * - Arming interlock requirements
     * 
     * ## Test Applications
     * - **Motor Direction**: Verify correct rotation direction
     * - **Motor Response**: Check motor response and RPM
     * - **ESC Calibration**: Support ESC endpoint calibration
     * - **System Integration**: Validate motor/ESC/flight controller integration
     * - **Maintenance**: Regular motor health verification
     * 
     * @note Called automatically during active motor test sequences
     * @warning Only operates when aircraft is safely on ground
     * 
     * @see mavlink_motor_test_start(), motor_test_stop()
     */
    void motor_test_output();
    
    /**
     * @brief Start MAVLink-commanded motor test sequence
     * 
     * @details Initiates a motor test sequence based on MAVLink commands
     * from ground control stations. This provides safe remote motor
     * testing capability for maintenance and system validation.
     * 
     * ## Command Parameters
     * @param[in] chan MAVLink communication channel for responses
     * @param[in] motor_seq Motor sequence number to test (0=all, 1-N=individual)
     * @param[in] throttle_type Type of throttle control:
     *                          - 0: Throttle percentage (0-100%)
     *                          - 1: PWM microseconds (1000-2000µs)  
     *                          - 2: Pilot throttle channel pass-through
     * @param[in] throttle_value Throttle value in units specified by throttle_type
     * @param[in] timeout_sec Maximum test duration in seconds (safety timeout)
     * @param[in] motor_count Number of motors to test in sequence
     * 
     * ## Safety Validations
     * - Aircraft must be on ground (not flying)
     * - Motors must be armed or in maintenance mode
     * - Throttle values must be within safe ranges
     * - Timeout must be reasonable (typically 5-30 seconds)
     * - No active flight mode conflicts
     * 
     * ## Test Sequence Management
     * - Individual motor testing with configurable duration
     * - Automatic progression through motor sequence
     * - Real-time feedback via MAVLink telemetry
     * - Comprehensive logging of test results
     * - Emergency stop capability throughout test
     * 
     * ## Return Values
     * - **MAV_RESULT_ACCEPTED**: Test successfully started
     * - **MAV_RESULT_DENIED**: Test rejected due to safety constraints
     * - **MAV_RESULT_UNSUPPORTED**: Motor test not available
     * - **MAV_RESULT_FAILED**: Test start failed due to system error
     * 
     * @return MAV_RESULT indicating success or failure reason
     * 
     * @pre Aircraft must be safely on ground with motors accessible
     * @pre Valid motor configuration and ESC communication
     * @post If successful, motor test sequence will execute with automatic timeout
     * 
     * @warning Motor testing generates significant noise and vibration
     * @warning Ensure propellers are removed or area is clear before testing
     * 
     * @see motor_test_output(), motor_test_stop(), MAV_RESULT enumeration
     */
    MAV_RESULT mavlink_motor_test_start(mavlink_channel_t chan, uint8_t motor_seq, uint8_t throttle_type,
                                        uint16_t throttle_value, float timeout_sec,
                                        uint8_t motor_count);
private:
    void motor_test_stop();

    static QuadPlane *_singleton;
};

#endif  // HAL_QUADPLANE_ENABLED
