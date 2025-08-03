/**
 * @file UserVariables.h
 * @brief User-defined variables for ArduSub submarine autopilot customization
 * 
 * @details This file provides a framework for defining custom variables that extend
 *          ArduSub's functionality for specific submarine applications. User variables
 *          enable integration of custom sensors, actuators, and algorithms while
 *          maintaining compatibility with the core autopilot system.
 * 
 * @section submarine_considerations Submarine-Specific Considerations
 * 
 * Underwater operations require special attention to:
 * - Pressure-resistant sensor integration
 * - Buoyancy control variables for custom ballast systems
 * - Thruster configuration for non-standard geometries
 * - Sonar and imaging system integration
 * - Emergency surface procedures and safety variables
 * 
 * @section usage_patterns Usage Patterns
 * 
 * Common submarine user variable patterns include:
 * - Depth-specific sensor calibration values
 * - Custom navigation aids (acoustic positioning, imaging)
 * - Environmental monitoring sensors (temperature, salinity)
 * - Mission-specific payload control variables
 * - Safety system integration (leak detection, emergency ballast)
 * 
 * @section implementation_guidelines Implementation Guidelines
 * 
 * When implementing user variables:
 * 1. Use descriptive names with submarine-specific prefixes
 * 2. Initialize variables to safe default values
 * 3. Document operational ranges and safety limits
 * 4. Consider power consumption impact on battery life
 * 5. Implement proper error handling for sensor failures
 * 
 * @section safety_considerations Safety Considerations
 * 
 * @warning User variables affecting submarine control must be thoroughly tested
 *          in shallow water before deployment. Failure of custom systems should
 *          not compromise core navigation and emergency surface capabilities.
 * 
 * Critical safety guidelines:
 * - Never override core failsafe mechanisms
 * - Ensure custom ballast systems have manual override
 * - Implement depth limits for experimental features
 * - Maintain emergency surface capability at all times
 * - Test all custom variables in controlled environments
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @version 1.0
 * 
 * @see UserCode.cpp for implementation examples
 * @see Sub.h for main submarine vehicle class
 * @see AP_Vehicle.h for base vehicle functionality
 */

/**
 * @brief User-defined variables section
 * 
 * @details This section contains all user-defined variables for submarine customization.
 *          Variables defined here are accessible throughout the ArduSub codebase when
 *          USERHOOK_VARIABLES is enabled in the build configuration.
 * 
 * @note To enable user variables, add #define USERHOOK_VARIABLES to your build
 *       configuration or APM_Config.h file.
 */
#ifdef USERHOOK_VARIABLES

/**
 * @section example_wii_camera Wii Camera Integration Example
 * 
 * @brief Example implementation of Nintendo Wii camera for underwater navigation
 * 
 * @details The Wii infrared camera can be used for close-proximity navigation and
 *          docking operations in underwater environments. This example demonstrates
 *          proper integration of external imaging sensors with the submarine autopilot.
 * 
 * @warning This is an example implementation. Production systems should implement
 *          proper error handling, calibration, and safety checks.
 */
#if WII_CAMERA == 1

/**
 * @brief Wii infrared camera object instance
 * 
 * @details Main camera interface object providing access to infrared blob detection
 *          and tracking capabilities. Useful for underwater docking and precision
 *          navigation tasks where visual landmarks are available.
 * 
 * @note Requires WiiCamera library and proper I2C connection to flight controller
 */
WiiCamera           ircam;

/**
 * @brief Detected range to target in centimeters
 * 
 * @details Distance measurement to primary infrared target, calculated from blob
 *          size and known target dimensions. Used for approach and docking maneuvers.
 * 
 * @range 0-500 cm (typical operational range underwater)
 * @units Centimeters
 * @default 0 (no target detected)
 * 
 * @warning Range accuracy decreases in turbid water conditions
 */
int                 WiiRange=0;

/**
 * @brief Target rotation angle in degrees
 * 
 * @details Calculated rotation angle of detected target relative to camera orientation.
 *          Used for rotational alignment during docking operations.
 * 
 * @range -180 to +180 degrees
 * @units Degrees
 * @default 0 (aligned or no target)
 * 
 * @note Positive values indicate clockwise rotation needed
 */
int                 WiiRotation=0;

/**
 * @brief Horizontal displacement from camera center
 * 
 * @details X-axis displacement of primary target from camera center point.
 *          Positive values indicate target is to the right of center.
 *          Used for lateral positioning control during approach maneuvers.
 * 
 * @range -512 to +512 pixels (camera resolution dependent)
 * @units Pixel coordinates
 * @default 0 (centered or no target)
 * 
 * @see WiiDisplacementY for vertical displacement
 */
int                 WiiDisplacementX=0;

/**
 * @brief Vertical displacement from camera center
 * 
 * @details Y-axis displacement of primary target from camera center point.
 *          Positive values indicate target is below center point.
 *          Used for depth control during approach maneuvers.
 * 
 * @range -384 to +384 pixels (camera resolution dependent)
 * @units Pixel coordinates
 * @default 0 (centered or no target)
 * 
 * @warning Vertical displacement control should account for submarine buoyancy
 * @see WiiDisplacementX for horizontal displacement
 */
int                 WiiDisplacementY=0;

#endif  // WII_CAMERA

/**
 * @section custom_examples Custom Variable Examples
 * 
 * @brief Template examples for common submarine user variable implementations
 * 
 * @details Uncomment and modify these examples for your specific submarine configuration.
 *          Each example includes proper documentation and safety considerations.
 */

/*
// Example: Custom depth sensor integration
#if CUSTOM_DEPTH_SENSOR == 1

/// @brief High-precision depth sensor for scientific missions
/// @details External pressure sensor providing enhanced depth accuracy
/// @range 0-1000 meters
/// @units Meters below surface
/// @accuracy ±0.01m
float custom_depth_sensor_reading = 0.0f;

/// @brief Depth sensor health status
/// @details Boolean flag indicating sensor operational status
/// @warning Critical for depth-dependent operations
bool custom_depth_sensor_healthy = false;

#endif  // CUSTOM_DEPTH_SENSOR

// Example: Custom ballast tank control
#if CUSTOM_BALLAST_SYSTEM == 1

/// @brief Primary ballast tank level percentage
/// @range 0.0-100.0 (0% = empty, 100% = full)
/// @units Percentage
/// @safety Must maintain emergency blow capability
float primary_ballast_level = 50.0f;

/// @brief Secondary ballast tank level percentage
/// @range 0.0-100.0 (0% = empty, 100% = full)
/// @units Percentage
/// @backup Secondary system for redundancy
float secondary_ballast_level = 50.0f;

/// @brief Emergency ballast blow status
/// @details Critical safety system status indicator
/// @warning Must always be functional for emergency surface
bool emergency_blow_armed = true;

#endif  // CUSTOM_BALLAST_SYSTEM

// Example: Scientific sensor integration
#if SCIENTIFIC_PAYLOAD == 1

/// @brief Water temperature measurement
/// @range -2.0 to +40.0 Celsius
/// @units Degrees Celsius
/// @accuracy ±0.1°C
float water_temperature = 20.0f;

/// @brief Water salinity measurement
/// @range 0-50 PSU (Practical Salinity Units)
/// @units PSU
/// @accuracy ±0.1 PSU
float water_salinity = 35.0f;

/// @brief Dissolved oxygen level
/// @range 0-20 mg/L
/// @units Milligrams per liter
/// @critical Important for environmental monitoring
float dissolved_oxygen = 8.0f;

#endif  // SCIENTIFIC_PAYLOAD

// Example: Thruster configuration for custom frame
#if CUSTOM_THRUSTER_CONFIG == 1

/// @brief Number of custom thrusters
/// @range 4-8 typical for submarines
/// @constant Defined at build time
static const uint8_t num_custom_thrusters = 6;

/// @brief Custom thruster mixing matrix
/// @details Defines thrust allocation for custom submarine geometry
/// @warning Improper configuration can cause control instability
float custom_thruster_mix[6][6] = {
    // Forward/Back, Left/Right, Up/Down, Roll, Pitch, Yaw
    { 1.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f},  // Thruster 1: Forward
    {-1.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f},  // Thruster 2: Aft
    { 0.0f,  0.0f,  1.0f,  0.0f,  0.0f,  0.0f},  // Thruster 3: Up
    { 0.0f,  0.0f, -1.0f,  0.0f,  0.0f,  0.0f},  // Thruster 4: Down
    { 0.0f,  1.0f,  0.0f,  0.0f,  0.0f,  1.0f},  // Thruster 5: Right
    { 0.0f, -1.0f,  0.0f,  0.0f,  0.0f, -1.0f}   // Thruster 6: Left
};

#endif  // CUSTOM_THRUSTER_CONFIG
*/

#endif  // USERHOOK_VARIABLES


