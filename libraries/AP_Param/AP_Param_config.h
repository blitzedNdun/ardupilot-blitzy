/**
 * @file AP_Param_config.h
 * @brief Configuration header for ArduPilot's persistent parameter subsystem
 * 
 * @details This header provides compile-time configuration options for the AP_Param
 *          library, which manages persistent storage and retrieval of vehicle configuration
 *          parameters. The configuration system integrates with the Hardware Abstraction
 *          Layer (HAL) and filesystem capabilities to enable flexible parameter management
 *          across diverse hardware platforms and vehicle types.
 * 
 * @section architecture Parameter System Architecture
 * 
 * The AP_Param system provides hierarchical parameter storage with the following key features:
 * - EEPROM-based persistent storage with backup region support
 * - Default parameter loading from multiple sources (files, ROMFS, embedded tables)
 * - Runtime parameter modification with validation and bounds checking
 * - MAVLink integration for ground control station parameter management
 * - Dynamic parameter table extension for scripting and modular features
 * 
 * @section config_workflow Configuration Workflow
 * 
 * 1. Board-specific HAL definitions are included from AP_HAL_Boards.h
 * 2. Filesystem capabilities are evaluated from AP_Filesystem_config.h
 * 3. Parameter file parsing is enabled based on filesystem read capabilities
 * 4. APJ default parameter forcing is configured (typically disabled)
 * 
 * @section usage Usage Examples
 * 
 * Enable forced APJ defaults during development:
 * @code
 * #define FORCE_APJ_DEFAULT_PARAMETERS 1
 * #include "AP_Param_config.h"
 * @endcode
 * 
 * Disable file-based parameter defaults on minimal systems:
 * @code
 * #define AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED 0
 * #include "AP_Param_config.h"
 * @endcode
 * 
 * @warning Modifying these configuration options requires careful consideration
 *          of storage limitations and filesystem capabilities on target hardware
 * 
 * @note This configuration affects parameter loading during system initialization
 *       and should be consistent across firmware builds for a given hardware platform
 * 
 * @author ArduPilot Development Team
 * @since ArduPilot 4.0
 */

#pragma once

// Include board-specific hardware abstraction layer definitions
// This enables access to HAL_BOARD_* constants and board-specific parameter customizations
#include <AP_HAL/AP_HAL_Boards.h>

// Include filesystem configuration to determine available storage backends
// This provides AP_FILESYSTEM_FILE_READING_ENABLED and related filesystem capabilities
#include <AP_Filesystem/AP_Filesystem_config.h>

/**
 * @def AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED
 * @brief Controls whether the parameter system can parse default parameter files
 * 
 * @details This macro enables or disables the ability to load default parameter values
 *          from external files during system initialization. When enabled, the parameter
 *          system can read .parm files from the filesystem to populate initial parameter
 *          values before the first flight.
 * 
 * The default value is tied to filesystem read capabilities:
 * - Enabled when AP_FILESYSTEM_FILE_READING_ENABLED is true
 * - Disabled on systems without filesystem support (minimal embedded systems)
 * 
 * @section file_parsing_workflow Default File Parsing Workflow
 * 
 * When enabled, the parameter system follows this initialization sequence:
 * 1. Check for default.parm in the root filesystem directory
 * 2. Parse parameter name=value pairs from the file
 * 3. Apply values to parameters that haven't been explicitly set
 * 4. Log successful parameter loading for verification
 * 
 * @section file_format Supported File Formats
 * 
 * Parameter files use a simple text format:
 * @code
 * # Comment lines start with hash
 * PARAMETER_NAME,value
 * GROUP_PARAM_NAME,value
 * @endcode
 * 
 * @section board_impact Board-Specific Impact
 * 
 * Different hardware platforms have varying support:
 * - Linux/SITL: Full filesystem support, typically enabled
 * - ChibiOS with SD card: Enabled when SD card filesystem is available  
 * - Minimal embedded: Disabled to conserve flash memory
 * - ESP32: Enabled with SPIFFS/LittleFS filesystem support
 * 
 * @warning Disabling this feature prevents loading custom default parameter sets
 *          but reduces firmware size and eliminates filesystem dependencies
 * 
 * @note To override the default behavior, define this macro before including
 *       this header file or pass it as a compiler flag
 */
#ifndef AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED
#define AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED AP_FILESYSTEM_FILE_READING_ENABLED
#endif

/**
 * @def FORCE_APJ_DEFAULT_PARAMETERS
 * @brief Forces application of APJ (ArduPilot JSON) default parameters
 * 
 * @details This macro controls whether default parameter values embedded in
 *          APJ firmware files are forcibly applied during parameter initialization,
 *          overriding any existing EEPROM values. This is primarily used for
 *          development, testing, and factory reset scenarios.
 * 
 * @section apj_parameters APJ Parameter System
 * 
 * APJ (ArduPilot JSON) files contain firmware metadata including:
 * - Hardware compatibility information
 * - Default parameter values optimized for specific hardware
 * - Board-specific calibration data
 * - Vehicle type configuration presets
 * 
 * @section forcing_behavior Forcing Behavior
 * 
 * When FORCE_APJ_DEFAULT_PARAMETERS is non-zero:
 * - All APJ embedded defaults override EEPROM values
 * - Existing parameter customizations are lost
 * - Vehicle-specific optimizations are applied
 * - Equivalent to a factory reset with optimized defaults
 * 
 * When set to 0 (default):
 * - EEPROM values take precedence over APJ defaults
 * - APJ defaults only apply to uninitialized parameters
 * - User customizations are preserved across firmware updates
 * 
 * @section use_cases Typical Use Cases
 * 
 * Development and Testing:
 * @code
 * // Force known-good defaults for testing
 * #define FORCE_APJ_DEFAULT_PARAMETERS 1
 * @endcode
 * 
 * Production Firmware:
 * @code
 * // Preserve user settings (default behavior)
 * #define FORCE_APJ_DEFAULT_PARAMETERS 0
 * @endcode
 * 
 * Factory Reset Mode:
 * @code
 * // Can be enabled via build flag: -DFORCE_APJ_DEFAULT_PARAMETERS=1
 * @endcode
 * 
 * @section board_defaults Board-Specific Default Integration
 * 
 * The APJ default system integrates with board definitions:
 * - Flight controller manufacturers embed optimized parameter sets
 * - Vehicle-specific builds include appropriate default configurations
 * - Sensor calibration values are pre-loaded for known hardware combinations
 * 
 * @warning Enabling this option will overwrite all user parameter customizations
 *          and should be used with caution in production environments
 * 
 * @note This setting is evaluated at compile time and cannot be changed at runtime
 *       without rebuilding the firmware
 * 
 * @see AP_Param::load_defaults_file() for file-based default loading
 * @see AP_Param::load_param_defaults() for embedded default processing
 */
#ifndef FORCE_APJ_DEFAULT_PARAMETERS
#define FORCE_APJ_DEFAULT_PARAMETERS 0
#endif

/**
 * @section config_interaction Configuration Interaction Matrix
 * 
 * The interaction between configuration flags affects parameter loading behavior:
 * 
 * | File Parsing | Force APJ | Behavior |
 * |--------------|-----------|----------|
 * | Disabled     | 0         | EEPROM only, no external defaults |
 * | Disabled     | 1         | EEPROM + forced APJ defaults |
 * | Enabled      | 0         | EEPROM + file defaults, APJ fallback |
 * | Enabled      | 1         | Forced APJ defaults override all |
 * 
 * @section config_validation Configuration Validation
 * 
 * The parameter system performs validation during initialization:
 * - Verifies filesystem capabilities match configuration flags
 * - Checks for conflicting default sources
 * - Validates parameter file format and accessibility
 * - Reports configuration errors through the logging system
 * 
 * @section performance_impact Performance Considerations
 * 
 * Configuration choices impact system performance:
 * - File parsing adds initialization time but provides flexibility
 * - Forced APJ defaults increase EEPROM write operations during first boot
 * - Disabled features reduce flash memory usage and dependencies
 * - Large parameter files may cause startup delays on slow storage
 * 
 * @section integration_notes HAL and Filesystem Integration
 * 
 * This configuration header bridges multiple ArduPilot subsystems:
 * - AP_HAL provides board-specific hardware definitions
 * - AP_Filesystem enables file I/O operations for parameter loading
 * - StorageManager handles EEPROM access for persistent parameter storage
 * - GCS_MAVLink supports parameter synchronization with ground stations
 * 
 * @warning Changes to this configuration may require corresponding updates
 *          to build scripts, board definitions, and testing procedures
 */
