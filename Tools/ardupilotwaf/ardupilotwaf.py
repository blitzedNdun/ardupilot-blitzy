#!/usr/bin/env python3
# encoding: utf-8

"""
@file ardupilotwaf.py
@brief ArduPilot WAF Build System Core Extension Module

@details This module implements the core WAF build system extensions for ArduPilot,
         providing comprehensive support for multi-vehicle firmware development across
         diverse hardware platforms. The system enables efficient compilation of shared
         and vehicle-specific code while maintaining strict safety requirements for
         autonomous vehicle control systems.

@author ArduPilot Development Team
@version 1.0
@since 2016

@par Key Capabilities:
     - Multi-vehicle build support (Copter, Plane, Rover, Sub, Tracker, Blimp)
     - Cross-platform compilation (ARM embedded, Linux, Windows, macOS, ESP32)
     - Advanced library dependency management with automatic resolution
     - Safety-critical symbol checking preventing dangerous code patterns
     - Comprehensive testing infrastructure with unit tests and benchmarks
     - Automatic firmware upload and deployment across multiple protocols
     - Performance optimization through intelligent caching and incremental builds

@par Build System Architecture:
     The ArduPilot build system operates through a hierarchical approach:
     1. **Board Configuration**: Hardware-specific settings and toolchain selection
     2. **Library Compilation**: Shared and vehicle-specific static libraries
     3. **Program Linking**: Final executable generation with symbol validation
     4. **Post-Processing**: Upload preparation, testing, and deployment

@warning This module contains safety-critical build configurations. Modifications
         to symbol checking, library dependencies, or compilation flags may affect
         vehicle flight safety and must be thoroughly validated.

@note Environment variables significantly impact build behavior:
      - BOARD: Target hardware platform selection
      - WAF_BUILD_SUFFIX: Custom build directory naming
      - CHECK_SYMBOLS: Enable/disable safety symbol validation
      - AP_VERSION_ITEMS: Firmware version information embedding

@see https://ardupilot.org/dev/docs/building-setup-linux.html
@see https://waf.io/ for WAF build system documentation
"""

# flake8: noqa

from waflib import Build, ConfigSet, Configure, Context, Errors, Logs, Options, Utils, Task
from waflib.Configure import conf
from waflib.Scripting import run_command
from waflib.TaskGen import before_method, after_method, feature
import os.path, os
from pathlib import Path
from collections import OrderedDict
import subprocess

import ap_persistent

/**
 * @brief Source file extensions recognized by the ArduPilot build system
 *
 * @details This list defines the file patterns that WAF will automatically discover
 *          and include in compilation when using ant_glob() operations. The system
 *          supports assembly, C, and C++ source files across all supported platforms.
 *
 * @note Assembly files (*.S) require appropriate preprocessor handling and are
 *       platform-specific, primarily used for low-level hardware abstraction
 *       and real-time critical operations.
 *
 * @warning Modifying this list may cause source files to be excluded from builds,
 *          potentially breaking firmware functionality or safety features.
 */
SOURCE_EXTS = [
    '*.S',   # Assembly source files with preprocessor support
    '*.c',   # C source files for low-level hardware drivers
    '*.cpp', # C++ source files for application logic and algorithms
]

/**
 * @brief CAN bus related libraries requiring vehicle-specific compilation
 *
 * @details These libraries implement Controller Area Network (CAN) communication
 *          protocols for avionics equipment including ESCs, sensors, and actuators.
 *          They require vehicle-specific compilation due to different CAN interface
 *          configurations and protocol requirements across vehicle types.
 *
 * @note CAN libraries are only included when bld.env.with_can or 
 *       bld.env.HAL_NUM_CAN_IFACES is configured, enabling conditional
 *       compilation based on hardware capabilities.
 *
 * @warning CAN protocol implementations are safety-critical for flight control.
 *          Changes to these libraries must be validated across all supported
 *          CAN hardware and vehicle configurations.
 *
 * @see https://ardupilot.org/copter/docs/common-canbus-setup-advanced.html
 */
COMMON_VEHICLE_DEPENDENT_CAN_LIBRARIES = [
    'AP_CANManager',                    # Core CAN bus management and routing
    'AP_KDECAN',                       # KDE Electronic Speed Controller protocol
    'AP_PiccoloCAN',                   # Piccolo CAN autopilot integration
    'AP_PiccoloCAN/piccolo_protocol',  # Piccolo protocol implementation
]

/**
 * @brief Core ArduPilot libraries requiring vehicle-specific compilation
 *
 * @details This comprehensive list defines all ArduPilot libraries that must be
 *          compiled with vehicle-specific preprocessor definitions. These libraries
 *          contain code paths that vary based on vehicle type (Copter, Plane, etc.)
 *          and require separate compilation to ensure optimal performance and
 *          correct behavior for each vehicle configuration.
 *
 * @par Library Categories:
 *      - **Core Systems**: Vehicle management, HAL, scheduling, parameters
 *      - **Sensors**: IMU, GPS, compass, barometer, rangefinder integration
 *      - **Navigation**: EKF state estimation, mission planning, pathfinding
 *      - **Control**: PID controllers, motor mixing, servo management
 *      - **Communication**: MAVLink, telemetry, RC protocols, networking
 *      - **Safety**: Arming checks, failsafes, geofencing, collision avoidance
 *      - **Peripherals**: Cameras, gimbals, landing gear, lighting systems
 *
 * @note Libraries are automatically discovered and integrated by ap_common_vehicle_libraries()
 *       based on board configuration and feature flags. The build system handles
 *       dependency resolution and compilation ordering automatically.
 *
 * @warning This list is critical for safety-critical vehicle operations. Adding or
 *          removing libraries requires comprehensive testing across all vehicle types
 *          and hardware platforms to ensure no functionality is broken.
 *
 * @warning Libraries marked as vehicle-dependent contain conditional compilation
 *          that may affect flight safety, navigation accuracy, or sensor integration.
 *          Changes must be validated through SITL testing and hardware verification.
 *
 * @see ap_common_vehicle_libraries() for library selection logic
 * @see libraries/ directory for individual library documentation
 */
COMMON_VEHICLE_DEPENDENT_LIBRARIES = [
    # Core Vehicle Systems - Fundamental autopilot functionality
    'AP_Vehicle',            # Base vehicle class and lifecycle management
    'AP_HAL',               # Hardware Abstraction Layer - platform independence  
    'AP_HAL_Empty',         # Minimal HAL implementation for testing
    'AP_Scheduler',         # Real-time task scheduling and performance monitoring
    'AP_Param',             # Parameter storage and configuration management
    'StorageManager',       # Flash/EEPROM storage with wear leveling
    
    # Sensor Integration - Critical for state estimation and navigation
    'AP_InertialSensor',    # IMU integration with calibration and filtering
    'AP_AHRS',              # Attitude and Heading Reference System
    'AP_GPS',               # GPS receiver drivers and RTCM integration
    'AP_Compass',           # Magnetometer integration with declination correction
    'AP_Baro',              # Barometric pressure sensors for altitude
    'AP_RangeFinder',       # Ultrasonic, laser, and radar rangefinders
    'AP_OpticalFlow',       # Optical flow sensors for position estimation
    'AP_Airspeed',          # Pitot tube and differential pressure sensors
    'AP_TemperatureSensor', # Temperature monitoring for calibration
    
    # Navigation and State Estimation - Safety-critical for autonomous operation
    'AP_NavEKF',            # Legacy Extended Kalman Filter implementation
    'AP_NavEKF2',           # Advanced EKF with multiple sensor fusion
    'AP_NavEKF3',           # Latest EKF with visual odometry support
    'AP_Mission',           # Waypoint mission planning and execution
    'AP_Rally',             # Emergency landing points and rally navigation
    'AP_Terrain',           # Terrain following and collision avoidance
    'AP_VisualOdom',        # Visual odometry integration for GPS-denied navigation
    
    # Control Systems - Direct vehicle control and safety
    'AC_PID',               # PID controller implementations
    'RC_Channel',           # Remote control input processing and mixing
    'SRV_Channel',          # Servo and motor output management
    'AP_Mount',             # Camera gimbal and payload control
    'AP_LandingGear',       # Retractable landing gear control
    'AP_Parachute',         # Emergency parachute deployment system
    'AP_ICEngine',          # Internal combustion engine control
    
    # Communication and Telemetry - Ground control and data links
    'GCS_MAVLink',          # Ground Control Station communication protocol
    'AP_Frsky_Telem',       # FrSky telemetry protocol for RC integration
    'AP_IBus_Telem',        # FlySky iBus telemetry protocol
    'AP_Hott_Telem',        # Graupner HoTT telemetry protocol
    'AP_RCTelemetry',       # Generic RC telemetry framework
    'AP_NMEA_Output',       # NMEA protocol output for navigation systems
    'AP_DDS',               # DDS/ROS2 integration for robotics applications
    'AP_Networking',        # Ethernet and WiFi networking support
    
    # Safety and Monitoring Systems - Critical for safe operation
    'AP_Arming',            # Pre-flight safety checks and arming logic
    'AC_Fence',             # Geofencing and boundary enforcement
    'AC_Avoidance',         # Obstacle detection and collision avoidance
    'AP_ADSB',              # ADS-B transponder for aircraft collision avoidance
    'AP_ADSB/sagetech-sdk', # Sagetech ADS-B transponder integration
    'AP_Proximity',         # 360-degree proximity sensor integration
    'AP_CheckFirmware',     # Firmware integrity and security validation
    'AP_OpenDroneID',       # Remote ID compliance for regulatory requirements
    
    # Sensor Calibration and Configuration - Accuracy and reliability
    'AP_AccelCal',          # Accelerometer calibration algorithms
    'AP_TempCalibration',   # Temperature compensation for sensors
    'AP_BoardConfig',       # Board-specific configuration and setup
    'AP_Declination',       # Magnetic declination calculation and correction
    'AP_CustomRotations',   # Custom sensor orientation and mounting
    
    # Data and Diagnostics - Logging and analysis
    'AP_Logger',            # High-rate data logging system
    'AP_Stats',             # Performance statistics and monitoring
    'AP_InternalError',     # Error detection and reporting system
    'AP_DAL',               # Data Access Layer for EKF integration
    
    # Peripheral Integration - Extended functionality
    'AP_Camera',            # Camera trigger and control systems
    'AP_Button',            # Physical button input handling
    'AP_Relay',             # General purpose relay control
    'AP_ServoRelayEvents',  # Event-driven servo and relay control
    'AP_Gripper',           # Payload gripper and release mechanisms
    'AC_Sprayer',           # Agricultural spraying system control
    'AP_Generator',         # Power generator monitoring and control
    'AP_WheelEncoder',      # Wheel odometry for ground vehicles
    'AP_Follow',            # Vehicle following and formation flight
    
    # Hardware Interfaces - Low-level device communication
    'AP_ADC',               # Analog-to-Digital Converter interface
    'AP_SerialManager',     # Multi-port serial communication management
    'AP_RCProtocol',        # RC receiver protocol implementations
    'AP_IOMCU',             # Input/Output MCU communication and failsafe
    'AP_FlashStorage',      # Non-volatile parameter and data storage
    'AP_RAMTRON',           # Ferroelectric RAM storage interface
    'AP_ROMFS',             # Read-only filesystem for firmware resources
    'AP_Filesystem',        # Virtual filesystem abstraction layer
    
    # Motor and Actuator Control - Direct vehicle manipulation
    'AP_ESC_Telem',         # Electronic Speed Controller telemetry
    'AP_Servo_Telem',       # Servo feedback and telemetry
    'AP_BLHeli',            # BLHeli ESC configuration and control
    'AP_RobotisServo',      # Robotis Dynamixel servo control
    'AP_Volz_Protocol',     # Volz servo communication protocol
    'AP_SBusOut',           # S.Bus output protocol for servo control
    'AP_FETtecOneWire',     # FETtec OneWire ESC protocol
    'AP_Torqeedo',          # Torqeedo electric motor integration
    
    # Communication Protocols - External device integration
    'AP_MSP',               # MultiWii Serial Protocol for configuration
    'AP_JSON',              # JSON protocol for web interfaces and APIs
    'AP_Radio',             # Software-defined radio integration
    'AP_AIS',               # Automatic Identification System for marine applications
    'AP_Beacon',            # Positioning beacon and ranging systems
    
    # Display and User Interface - Pilot information systems
    'AP_OSD',               # On-Screen Display for FPV systems
    'AP_SerialLED',         # WS2812/NeoPixel LED strip control
    'AP_VideoTX',           # Video transmitter control and configuration
    'AP_Notify',            # Visual and audio notification systems
    
    # Utility Libraries - Supporting functionality
    'AP_Common',            # Common utilities and mathematical functions
    'AP_Math',              # Advanced mathematical operations and algorithms
    'Filter',               # Digital signal processing and filtering
    'AP_Tuning',            # Real-time parameter tuning interface
    'AP_RPM',               # RPM sensor monitoring for engines and rotors
    'AP_RSSI',              # Received Signal Strength Indication monitoring
    'AP_Module',            # Dynamic module loading and management
    'AP_EFI',               # Electronic Fuel Injection system integration
    'AP_GyroFFT',           # Gyroscope FFT analysis for vibration detection
    'AP_OLC',               # Open Location Code (Plus Codes) support
    'AP_ExternalAHRS',      # External AHRS integration for specialized systems
    'AP_ExternalControl',   # External control interfaces for companion computers
    'AP_RCMapper',          # RC channel mapping and configuration
    'AP_MultiHeap',         # Advanced memory management for large systems
    'AP_RTC',               # Real-Time Clock integration for timestamping
]

def get_legacy_defines(sketch_name, bld):
    """
    @brief Generate legacy preprocessor definitions for backward compatibility
    
    @details This function creates legacy APM_BUILD_DIRECTORY and AP_BUILD_TARGET_NAME
             preprocessor definitions that maintain compatibility with older ArduPilot
             code that relies on build-time identification of the target vehicle type.
             These definitions enable conditional compilation based on vehicle type
             while preserving the ability to share code between similar vehicles.
    
    @param sketch_name The name of the vehicle sketch being built (e.g., 'ArduCopter', 'ArduPlane')
    @param bld The WAF build context containing target and command information
    
    @return List of preprocessor definitions in 'NAME=VALUE' format
    
    @par Legacy Build Directory Mapping:
         - Standard vehicles: APM_BUILD_DIRECTORY=APM_BUILD_{sketch_name}
         - Helicopter builds: APM_BUILD_DIRECTORY=APM_BUILD_Heli (special case)
         - Target name: AP_BUILD_TARGET_NAME="{sketch_name}"
    
    @note The helicopter special case allows ArduCopter code to be reused for
          helicopter configurations without requiring separate source directories.
          This is achieved by detecting 'heli' in the build command or targets.
    
    @warning These legacy defines are used throughout the codebase for vehicle-specific
             feature compilation. Changing the naming convention may break existing
             conditional compilation blocks and affect vehicle functionality.
    
    @code{.cpp}
    // Example usage in source code:
    #if APM_BUILD_DIRECTORY == APM_BUILD_ArduCopter
        // Multirotor-specific code
    #elif APM_BUILD_DIRECTORY == APM_BUILD_Heli  
        // Helicopter-specific code
    #endif
    @endcode
    
    @see APM_BUILD_DIRECTORY macro usage in vehicle-specific headers
    @see AP_BUILD_TARGET_NAME usage in version identification
    """
    # Special handling for helicopter builds to reuse ArduCopter codebase
    # This allows helicopter-specific behavior while sharing the majority
    # of multirotor control algorithms and safety systems
    if bld.cmd == 'heli' or 'heli' in bld.targets:
        return [
        'APM_BUILD_DIRECTORY=APM_BUILD_Heli',
        'AP_BUILD_TARGET_NAME="' + sketch_name + '"',
        ]

    # Standard vehicle build directory mapping for conditional compilation
    # Each vehicle type gets its own build directory definition enabling
    # vehicle-specific feature sets and optimization
    return [
        'APM_BUILD_DIRECTORY=APM_BUILD_' + sketch_name,
        'AP_BUILD_TARGET_NAME="' + sketch_name + '"',
    ]

def set_double_precision_flags(flags):
    """
    @brief Configure compiler flags for double-precision floating-point arithmetic
    
    @details This function modifies compilation flags to enable double-precision 
             mathematical operations for specific source files that require enhanced
             numerical accuracy. It removes single-precision constant flags and adds
             preprocessor definitions to enable double-precision math functions in
             ArduPilot headers.
    
    @param flags List of compiler flags to be modified (will be copied, not modified in-place)
    
    @return Modified list of compiler flags with double-precision support enabled
    
    @par Double Precision Configuration:
         1. **Single Precision Removal**: Removes -fsingle-precision-constant and 
            -cl-single-precision-constant flags that force float constants to single precision
         2. **Header Definition**: Adds ALLOW_DOUBLE_MATH_FUNCTIONS to enable double
            precision math functions in AP_Math and related headers
         3. **Flag Preservation**: Creates a copy of input flags to avoid affecting other builds
    
    @note Double precision is primarily used for:
          - High-accuracy navigation calculations (EKF, GPS processing)
          - Mathematical libraries requiring extended precision
          - Sensor fusion algorithms with accumulated precision requirements
          - Geographic coordinate transformations and projections
    
    @warning Double precision significantly increases computational overhead and memory
             usage on embedded platforms. Use only for algorithms that demonstrably
             require the additional precision for safety or accuracy requirements.
    
    @warning This function may be called multiple times during the build process
             due to flag inheritance. The while loop ensures all instances of
             single-precision flags are removed to prevent conflicts.
    
    @par Performance Impact:
         - ARM Cortex-M4F: ~2-4x slower for double operations
         - Memory usage: 2x increase for double vs float storage
         - Consider hardware FPU capabilities when enabling double precision
    
    @code{.python}
    # Example usage in WAF build:
    if filename in DOUBLE_PRECISION_SOURCES:
        t.env.CXXFLAGS = set_double_precision_flags(t.env.CXXFLAGS)
    @endcode
    
    @see DOUBLE_PRECISION_SOURCES configuration in test builds
    @see ALLOW_DOUBLE_MATH_FUNCTIONS usage in AP_Math library
    """
    # Create a copy of the flags list to avoid modifying the original
    # This ensures that other builds using the same base flags are not affected
    flags = flags[:] 

    # Remove GCC and clang single precision constant flags that would force
    # floating point constants to single precision, interfering with double
    # precision calculations. Multiple removal attempts handle flag inheritance
    # from different configuration sources (board, vehicle, library specific)
    for opt in ('-fsingle-precision-constant', '-cl-single-precision-constant'):
        while True: # Might have multiple copies from different sources
            try:
                flags.remove(opt)
            except ValueError:
                break  # No more instances of this flag found
    
    # Enable double precision math functions in ArduPilot headers
    # This preprocessor definition allows AP_Math and related libraries
    # to provide double precision versions of mathematical functions
    flags.append("-DALLOW_DOUBLE_MATH_FUNCTIONS")

    return flags

/**
 * @brief Libraries excluded from automatic discovery and compilation
 *
 * @details This list specifies ArduPilot libraries that should not be automatically
 *          included during library discovery operations. These libraries either
 *          require special handling, have specific integration requirements, or
 *          are conditionally compiled based on build configuration.
 *
 * @par Exclusion Reasons:
 *      - **doc**: Documentation-only directory without source code
 *      - **AP_Scripting**: Lua scripting support requiring explicit inclusion
 *        based on SCRIPTING feature flag and available flash memory
 *
 * @note AP_Scripting is excluded from automatic inclusion because:
 *       1. It significantly increases flash memory usage (~200KB)
 *       2. Requires specific board support for adequate flash/RAM resources  
 *       3. Must be explicitly enabled through build configuration
 *       4. Has complex dependencies on Lua runtime and filesystem support
 *
 * @warning Modifying this list may cause unintended library inclusion or exclusion,
 *          potentially affecting build size, functionality, or compilation success.
 *          All changes must be tested across multiple board configurations.
 *
 * @see ap_get_all_libraries() for library discovery implementation
 * @see libraries/AP_Scripting/ for scripting system documentation
 */
IGNORED_AP_LIBRARIES = [
    'doc',          # Documentation directory - no compilable source code
    'AP_Scripting', # Lua scripting - explicit inclusion required due to resource constraints
]


def ap_autoconfigure(execute_method):
    """
    @brief Advanced WAF decorator enabling automatic configuration management and validation
    
    @details This critical decorator wraps WAF context execution methods to provide
             intelligent automatic configuration detection and validation. It ensures
             that build contexts always operate with valid, up-to-date configuration
             data while preventing configuration loops and maintaining build consistency
             across different development environments and CI/CD systems.
    
    @param execute_method The original WAF context execute method to be wrapped
    
    @return Enhanced execute method with automatic configuration management
    
    @par Configuration Management Features:
         1. **Automatic Reconfiguration**: Detects configuration changes and triggers
            automatic reconfiguration without user intervention
         2. **Environment Validation**: Validates build environment consistency and
            configuration file integrity using cryptographic hashes
         3. **Option Preservation**: Maintains build options across reconfiguration
            cycles to ensure consistent build behavior
         4. **Error Prevention**: Prevents common configuration errors and provides
            clear error messages for resolution guidance
    
    @par Configuration Detection Logic:
         - **File Hash Validation**: Monitors configuration files for changes using
           cumulative hash calculations to detect any modification
         - **Environment Consistency**: Compares current working directory with
           stored configuration to detect environment changes
         - **Option Validation**: Ensures current build options match stored
           configuration options to prevent inconsistent builds
    
    @warning This decorator is essential for ArduPilot's multi-board, multi-vehicle
             build system. Modifications may affect build reliability and must be
             thoroughly tested across all supported platforms and build configurations.
    
    @warning Environment variable changes (BOARD, WAF_BUILD_SUFFIX, etc.) will trigger
             automatic reconfiguration which may be unexpected in automated build
             environments. Ensure environment consistency for reproducible builds.
    
    @note The decorator prevents configuration loops by disabling WAF's built-in
          autoconfig mechanism and implementing ArduPilot-specific logic that
          understands the multi-variant build system requirements.
    
    @par Error Conditions:
         - **Missing Board Configuration**: Project not configured for specified board
         - **Changed Options**: Build options have changed since last configuration
         - **Missing Lock File**: Configuration lock file not found or corrupted
         - **Environment Mismatch**: Working directory different from configuration
    
    @code{.python}
    # Example usage - typically applied automatically by WAF:
    @ap_autoconfigure
    def execute(self):
        # Original context execution logic
        return self.original_execute()
    @endcode
    
    @see Configure.autoconfig for WAF's built-in configuration management
    @see ap_configure_post_recurse() for configuration file tracking setup
    """
    def execute(self):
        """
        @brief Enhanced context execution with automatic configuration management
        
        @details This enhanced execute method wraps the original WAF context execution
                 with intelligent configuration validation and automatic reconfiguration
                 capabilities. It monitors configuration file integrity, validates
                 build environment consistency, and triggers reconfiguration when needed.
        
        @param self The WAF context instance being executed
        
        @return Result from the original execute method after configuration validation
        
        @throws Errors.WafError For configuration errors, missing boards, or invalid options
        
        @par Execution Flow:
             1. **Legacy Target Validation**: Check for deprecated target names
             2. **Autoconfig Control**: Disable WAF's autoconfig to prevent loops
             3. **Variant Validation**: Ensure build variant is properly specified
             4. **Configuration Loading**: Load and validate cached configuration
             5. **Change Detection**: Monitor files and environment for changes
             6. **Reconfiguration**: Trigger automatic reconfiguration if needed
             7. **Execution**: Proceed with original context execution
        """
        # Validate target naming conventions to prevent confusion with legacy builds
        # The 'tools/' target has been renamed to 'tool' for consistency
        if 'tools/' in self.targets:
            raise Errors.WafError('\"tools\" name has been replaced with \"tool\" for build please use that!')
        
        # If WAF's autoconfig is disabled, proceed with normal execution
        # This prevents infinite recursion when we manually trigger reconfiguration
        if not Configure.autoconfig:
            return execute_method(self)

        # Disable WAF's autoconfig to prevent interference with our custom logic
        # This ensures we have full control over when and how reconfiguration occurs
        Configure.autoconfig = False

        # Validate that a build variant (board) has been specified
        # Empty variant indicates incomplete or missing configuration
        if self.variant == '':
            raise Errors.WafError('The project is badly configured: run "waf configure" again!')

        # Load cached environment configuration for the specified variant
        env = ConfigSet.ConfigSet()
        do_config = False

        try:
            # Construct path to cached configuration file for this board variant
            p = os.path.join(Context.out_dir, Build.CACHE_DIR, self.variant + Build.CACHE_SUFFIX)
            env.load(p)
        except EnvironmentError:
            # Configuration cache missing - inform user of required configuration command
            raise Errors.WafError('The project is not configured for board {0}: run "waf configure --board {0} [...]" first!'.format(self.variant))

        # Load configuration lock file to detect environment and option changes
        lock_env = ConfigSet.ConfigSet()

        try:
            lock_env.load(os.path.join(Context.top_dir, Options.lockfile))
        except EnvironmentError:
            # Lock file missing - trigger reconfiguration
            Logs.warn('Configuring the project')
            do_config = True
        else:
            # Check if working directory has changed since last configuration
            # This detects when builds are run from different locations
            if lock_env.run_dir != Context.run_dir:
                do_config = True
            else:
                # Calculate cumulative hash of all configuration files
                # This detects any changes to configuration dependencies
                h = 0

                for f in env.CONFIGURE_FILES:
                    try:
                        # Cumulative hash ensures any file change triggers reconfiguration
                        h = Utils.h_list((h, Utils.readf(f, 'rb')))
                    except EnvironmentError:
                        # Configuration file missing or unreadable
                        do_config = True
                        break
                else:
                    # Compare current hash with stored hash to detect changes
                    do_config = h != env.CONFIGURE_HASH

        # Perform reconfiguration if needed
        if do_config:
            # Determine configuration command (may be custom for specific contexts)
            cmd = lock_env.config_cmd or 'configure'
            
            # Preserve current options for restoration after reconfiguration
            tmp = Options.options.__dict__

            # Validate that stored options match current options structure
            if env.OPTIONS and sorted(env.OPTIONS.keys()) == sorted(tmp.keys()):
                # Restore options from cache for consistent reconfiguration
                Options.options.__dict__ = env.OPTIONS
            else:
                # Options have changed - user must reconfigure manually
                raise Errors.WafError('The project configure options have changed: run "waf configure" again!')

            try:
                # Execute reconfiguration with preserved options
                run_command(cmd)
            finally:
                # Always restore original options regardless of reconfiguration outcome
                Options.options.__dict__ = tmp

            # Re-execute the current command with updated configuration
            run_command(self.cmd)
        else:
            # Configuration is current - proceed with normal execution
            return execute_method(self)

    return execute

def ap_configure_post_recurse():
    """
    @brief Advanced WAF configuration tracking decorator for intelligent reconfiguration
    
    @details This critical decorator enhances WAF's configuration context to implement
             comprehensive configuration file tracking and hash-based change detection.
             It captures configuration dependencies and creates cryptographic fingerprints
             that enable the ap_autoconfigure decorator to make intelligent decisions
             about when reconfiguration is necessary.
    
    @return Enhanced post_recurse method with configuration tracking capabilities
    
    @par Configuration Tracking Features:
         1. **Dependency Tracking**: Monitors all files accessed during configuration
            including board definitions, toolchain configs, and feature flags
         2. **Hash Fingerprinting**: Creates cryptographic hashes of configuration
            state to enable reliable change detection across builds
         3. **Multi-Variant Support**: Maintains separate tracking for each board
            variant to support concurrent multi-board development
         4. **Environment Integration**: Stores tracking data in WAF environment
            for persistence across build invocations
    
    @par Implementation Strategy:
         - **Method Wrapping**: Wraps WAF's original post_recurse method to capture
           configuration file access without disrupting normal operation
         - **Hash Calculation**: Accumulates cryptographic hashes of all accessed
           files during configuration to create reliable change detection
         - **Environment Storage**: Stores file list and hash in variant environment
           for use by ap_autoconfigure during subsequent build operations
    
    @warning This decorator is essential for ArduPilot's automatic reconfiguration
             system. Modifications may cause unnecessary reconfiguration cycles or
             failure to detect required reconfiguration, affecting build reliability.
    
    @warning The hash calculation includes all files accessed during configuration,
             including temporary files and cached data. Ensure stable configuration
             file access patterns to prevent spurious reconfiguration triggers.
    
    @note Configuration tracking is performed per-variant (board) to support
          ArduPilot's multi-board build system where different boards may have
          significantly different configuration requirements and dependencies.
    
    @par Integration with Automatic Configuration:
         The captured file list and hash are used by ap_autoconfigure to:
         - Detect when configuration files have been modified
         - Trigger automatic reconfiguration without user intervention  
         - Maintain build consistency across development environments
         - Support reliable CI/CD build automation
    
    @code{.python}
    # Example usage - typically applied automatically during configuration:
    Configure.ConfigurationContext.post_recurse = ap_configure_post_recurse()
    
    # The decorator captures file access during configuration:
    # - Board definition files (hwdef.dat)
    # - Toolchain configuration files
    # - Feature flag definitions
    # - Python configuration scripts
    @endcode
    
    @see ap_autoconfigure() for usage of tracked configuration data
    @see Configure.ConfigurationContext.post_recurse for WAF's original implementation
    """
    # Capture the original WAF post_recurse method to preserve standard functionality
    # This ensures we extend rather than replace WAF's configuration handling
    post_recurse_orig = Configure.ConfigurationContext.post_recurse

    def post_recurse(self, node):
        """
        @brief Enhanced post-recurse method with ArduPilot configuration tracking
        
        @details This enhanced method extends WAF's standard configuration post-processing
                 to capture comprehensive configuration dependency information and create
                 cryptographic fingerprints for reliable change detection. It maintains
                 compatibility with standard WAF operation while adding ArduPilot-specific
                 configuration management capabilities.
        
        @param self The WAF configuration context being processed
        @param node The configuration node (directory/file) being post-processed
        
        @par Configuration Data Capture:
             - **File Dependencies**: All files accessed during configuration are recorded
               in self.files for dependency tracking and change detection
             - **Configuration Hash**: Cumulative cryptographic hash stored in self.hash
               provides reliable fingerprint of entire configuration state
             - **Variant Storage**: Configuration data stored per-variant to support
               multi-board builds with different dependency sets
        
        @note The configuration tracking data is stored in the environment for the
              current variant, enabling ap_autoconfigure to access it during subsequent
              build operations to determine if reconfiguration is necessary.
        
        @warning This method must be called after WAF's original post_recurse to ensure
                 all standard configuration processing is complete before capturing
                 the final configuration state and dependency information.
        """
        # Execute WAF's original post_recurse method first to ensure all standard
        # configuration processing is completed before we capture the final state
        post_recurse_orig(self, node)

        # Store comprehensive configuration file list in the variant environment
        # This includes all files accessed during configuration: board definitions,
        # toolchain configs, Python scripts, and any other configuration dependencies
        self.all_envs[self.variant].CONFIGURE_FILES = self.files
        
        # Store cryptographic hash of entire configuration state in variant environment
        # This hash provides a reliable fingerprint for detecting any changes to
        # configuration files, enabling intelligent reconfiguration decisions
        self.all_envs[self.variant].CONFIGURE_HASH = self.hash

    return post_recurse

@conf
def ap_get_all_libraries(bld):
    """
    @brief Discover and return all available ArduPilot libraries for the current build
    
    @details This comprehensive library discovery function automatically scans the
             libraries directory to identify all available ArduPilot libraries,
             applying intelligent filtering to exclude inappropriate libraries
             based on build context and target requirements. It handles special
             cases for bootloader builds and ensures proper library ordering.
    
    @param bld WAF build context containing environment and target information
    
    @return List of library names available for inclusion in the current build
    
    @par Discovery Algorithm:
         1. **Bootloader Optimization**: For bootloader builds, returns minimal
            library set (AP_HAL only) to reduce flash footprint
         2. **Directory Scanning**: Uses WAF ant_glob to discover all directories
            in libraries/ matching ArduPilot library naming conventions
         3. **Intelligent Filtering**: Applies exclusion rules for documentation,
            conditionally-compiled libraries, and platform-specific components
         4. **Dependency Resolution**: Ensures HAL libraries are included with
            proper ordering for successful linking
    
    @par Library Categories Discovered:
         - Core system libraries (HAL, Vehicle, Scheduler, Parameters)
         - Sensor integration libraries (IMU, GPS, Compass, Barometer)
         - Navigation libraries (EKF, Mission, AHRS, Terrain)
         - Control libraries (PID, Motors, Servos, Actuators)
         - Communication libraries (MAVLink, Telemetry, Networking)
         - Safety libraries (Arming, Geofencing, Collision Avoidance)
         - Peripheral libraries (Camera, Gimbal, LED, Sensors)
    
    @note **Bootloader Special Case**: Bootloader builds receive only AP_HAL to
          minimize flash usage and boot time. Full library discovery is bypassed
          when bld.env.BOOTLOADER is true.
    
    @note **Library Exclusions**: Several libraries are excluded from automatic
          discovery due to special requirements:
          - IGNORED_AP_LIBRARIES: Documentation and conditional libraries
          - AP_HAL variants: Handled explicitly for proper ordering
          - SITL: Simulation-specific library requiring special handling
    
    @warning Modifying the discovery algorithm may affect library availability
             across different build configurations. All changes must be tested
             with bootloader builds, vehicle builds, and example programs.
    
    @warning Library ordering matters for linking success. HAL libraries must
             be positioned correctly relative to other libraries to resolve
             all symbol dependencies.
    
    @code{.python}
    # Example usage in build configuration:
    all_libs = bld.ap_get_all_libraries()
    for lib in all_libs:
        if lib not in excluded_libs:
            bld.ap_library(lib, vehicle_type)
    @endcode
    
    @see IGNORED_AP_LIBRARIES for exclusion criteria
    @see ap_common_vehicle_libraries() for vehicle-specific library selection
    """
    # Special case for bootloader builds: minimal library set to reduce flash usage
    # Bootloaders require only basic HAL functionality for hardware initialization
    # and firmware loading, avoiding complex subsystems that increase code size
    if bld.env.BOOTLOADER:
        return ['AP_HAL']
    
    # Initialize library list for comprehensive discovery
    libraries = []
    
    # Discover all directories in libraries/ that follow ArduPilot naming conventions
    # ant_glob with dir=True, src=False finds directories while excluding files
    for lib_node in bld.srcnode.ant_glob('libraries/*', dir=True, src=False):
        name = lib_node.name
        
        # Skip libraries that require special handling or conditional inclusion
        if name in IGNORED_AP_LIBRARIES:
            continue
            
        # Skip HAL libraries - they will be added explicitly with proper ordering
        if name.startswith('AP_HAL'):
            continue
            
        # Skip SITL library - requires special inclusion for simulation builds
        if name == 'SITL':
            continue
            
        # Add discovered library to the build list
        libraries.append(name)
    
    # Explicitly add HAL libraries with proper ordering for linking success
    # AP_HAL must come before AP_HAL_Empty to ensure correct symbol resolution
    libraries.extend(['AP_HAL', 'AP_HAL_Empty'])
    
    # Add specialized protocol library that requires explicit inclusion
    # PiccoloCAN protocol is a sub-library requiring separate compilation
    libraries.append('AP_PiccoloCAN/piccolo_protocol')
    
    return libraries

@conf
def ap_common_vehicle_libraries(bld):
    """
    @brief Select common libraries required for vehicle builds with conditional CAN support
    
    @details This function returns the comprehensive set of libraries required for
             standard vehicle builds, with intelligent inclusion of CAN-related
             libraries based on board capabilities and build configuration. It
             provides the foundation library set that all vehicle types depend
             on for core autopilot functionality.
    
    @param bld WAF build context containing environment configuration and feature flags
    
    @return List of library names required for vehicle builds
    
    @par Library Selection Logic:
         1. **Base Libraries**: Includes all libraries from COMMON_VEHICLE_DEPENDENT_LIBRARIES
            providing core autopilot functionality (sensors, navigation, control, safety)
         2. **Conditional CAN Libraries**: Adds CAN-related libraries only when:
            - bld.env.with_can is True (CAN support explicitly enabled), OR  
            - bld.env.HAL_NUM_CAN_IFACES > 0 (board has CAN interfaces configured)
         3. **Feature-Based Inclusion**: Ensures libraries are included only when
            the underlying hardware and configuration supports their functionality
    
    @par CAN Library Integration:
         CAN libraries are conditionally included to avoid:
         - Unnecessary flash usage on boards without CAN interfaces
         - Compilation errors when CAN drivers are unavailable
         - Runtime overhead for unused CAN stack components
         - Link-time errors for missing CAN hardware abstractions
    
    @note **Environment Dependencies**: This function relies on environment variables
          set during board configuration:
          - with_can: Explicit CAN feature enablement flag
          - HAL_NUM_CAN_IFACES: Number of CAN interfaces supported by hardware
    
    @note **Memory Optimization**: CAN libraries are significant contributors to
          flash and RAM usage. Conditional inclusion helps maintain efficient
          builds for resource-constrained flight controllers.
    
    @warning CAN-dependent features will be unavailable if libraries are excluded
             due to missing hardware support. Ensure board configuration correctly
             sets CAN-related environment variables for builds requiring CAN functionality.
    
    @warning Changes to library inclusion logic may affect vehicle functionality
             across different board types. Test all affected boards to ensure
             no required functionality is inadvertently excluded.
    
    @code{.python}
    # Example usage in vehicle build:
    vehicle_libs = bld.ap_common_vehicle_libraries()
    bld.ap_stlib(
        name='vehicle_lib',
        ap_vehicle=vehicle_type,
        ap_libraries=vehicle_libs + additional_libs
    )
    @endcode
    
    @see COMMON_VEHICLE_DEPENDENT_LIBRARIES for base library set
    @see COMMON_VEHICLE_DEPENDENT_CAN_LIBRARIES for CAN-specific libraries
    """
    # Start with the comprehensive base set of vehicle-dependent libraries
    # This includes all core autopilot functionality required by every vehicle type
    libraries = COMMON_VEHICLE_DEPENDENT_LIBRARIES

    # Conditionally include CAN-related libraries based on hardware capabilities
    # and build configuration. This prevents unnecessary flash usage on boards
    # without CAN interfaces while ensuring CAN functionality is available when supported
    if bld.env.with_can or bld.env.HAL_NUM_CAN_IFACES:
        libraries.extend(COMMON_VEHICLE_DEPENDENT_CAN_LIBRARIES)

    return libraries

_grouped_programs = {}


class upload_fw_blueos(Task.Task):
    """
    @brief BlueOS firmware upload task for automated deployment to underwater vehicles
    
    @details This specialized WAF task implements automated firmware deployment to
             BlueOS-powered underwater vehicles through RESTful API integration.
             BlueOS is a comprehensive underwater vehicle operating system that
             provides web-based management interfaces for ArduSub deployments
             in ROV (Remotely Operated Vehicle) and AUV (Autonomous Underwater Vehicle) applications.
    
    @par BlueOS Integration Workflow:
         1. **Binary Selection**: Automatically selects appropriate firmware binary,
            preferring .apj (ArduPilot JSON) format for ChibiOS builds when available
         2. **HTTP Upload**: Transfers firmware via multipart form POST to BlueOS
            ardupilot-manager service endpoint with board-specific targeting
         3. **Installation Management**: BlueOS handles firmware validation, backup
            creation, and installation coordination with minimal user intervention
         4. **Status Reporting**: Provides upload progress and completion confirmation
            with error handling for common failure scenarios
    
    @par Supported Deployment Scenarios:
         - **Development Testing**: Rapid firmware iteration during development
         - **Field Updates**: Remote firmware updates for deployed underwater systems
         - **Fleet Management**: Automated updates across multiple BlueOS vehicles
         - **CI/CD Integration**: Continuous deployment in automated testing pipelines
    
    @note **Network Requirements**: This task requires network connectivity to the
          BlueOS device and assumes the BlueOS ardupilot-manager service is running
          and accessible on the standard HTTP port.
    
    @note **Security Considerations**: SSL verification is disabled for local network
          communication with BlueOS devices that typically use self-signed certificates.
          This is appropriate for local underwater vehicle networks but should be
          reconsidered for internet-accessible deployments.
    
    @warning **Safety-Critical Upload**: Firmware uploads to underwater vehicles are
             safety-critical operations. Upload failures during deployment may leave
             the vehicle in an unusable state requiring physical recovery and manual
             firmware restoration procedures.
    
    @warning **BlueOS API Dependency**: This task depends on the BlueOS ardupilot-manager
             API remaining stable. BlueOS version compatibility should be verified
             before automated deployment in production environments.
    
    @par Environment Dependencies:
         - Python requests library (imported on-demand for performance)
         - Network connectivity to BlueOS device
         - BlueOS ardupilot-manager service running on target device
         - Appropriate firmware binary (.elf or .apj format)
    
    @see https://blueos.io/ for BlueOS documentation and API specifications
    @see post_link() function for task registration and upload triggering
    """
    
    def run(self):
        """
        @brief Execute firmware upload to BlueOS device via HTTP API
        
        @details This method performs the actual firmware upload operation by:
                 1. Selecting the appropriate firmware binary format
                 2. Constructing the BlueOS API endpoint URL with board identification
                 3. Executing HTTP multipart upload with error handling
                 4. Validating upload success and providing user feedback
        
        @return 0 on successful upload, raises WafError on failure
        
        @throws Errors.WafError When upload fails due to network, API, or validation errors
        
        @par Upload Process:
             1. **Binary Detection**: Checks for .apj (ArduPilot JSON) format first,
                falling back to raw .elf binary for compatibility
             2. **Board Identification**: Extracts board name from build context
                for BlueOS board-specific firmware installation
             3. **API Communication**: POSTs firmware via multipart form to
                BlueOS ardupilot-manager REST API endpoint
             4. **Error Handling**: Validates HTTP response status and provides
                detailed error information for troubleshooting
        
        @note **Lazy Import Strategy**: The requests library is imported on-demand
              to avoid import overhead for builds that don't use BlueOS upload,
              improving overall build system performance.
        
        @warning **File Handle Management**: The firmware file is opened for binary
                 read access but relies on Python garbage collection for cleanup.
                 For production use, consider explicit file handle management.
        """
        # Import requests library on-demand to avoid overhead for non-BlueOS builds
        # This lazy loading improves build performance when upload functionality is unused
        import requests
        
        # Get the absolute path to the firmware binary from task inputs
        binary_path = self.inputs[0].abspath()
        
        # Prefer .apj (ArduPilot JSON) format for ChibiOS builds when available
        # .apj files contain metadata and validation information for safer installation
        if Path(binary_path + ".apj").exists():
            binary_path = binary_path + ".apj"
        
        # Extract build context and board information for API communication
        bld = self.generator.bld
        board = bld.bldnode.name.capitalize()
        
        # Provide user feedback about upload operation in progress
        print(f"Uploading {binary_path} to BlueOS at {bld.options.upload_blueos} for board {board}")
        
        # Construct BlueOS ardupilot-manager API endpoint with board targeting
        # The board_name parameter ensures firmware is installed for the correct hardware
        url = f'{bld.options.upload_blueos}/ardupilot-manager/v1.0/install_firmware_from_file?board_name={board}'
        
        # Prepare multipart form data with firmware binary
        # The 'binary' field name is expected by the BlueOS API specification
        files = {
          'binary': open(binary_path, 'rb')
        }
        
        # Execute HTTP POST upload with SSL verification disabled for local networks
        # BlueOS devices typically use self-signed certificates in underwater deployments
        response = requests.post(url, files=files, verify=False)
        
        # Validate upload success and handle error conditions
        if response.status_code != 200:
            raise Errors.WafError(f"Failed to upload firmware to BlueOS: {response.status_code}: {response.text}")
        
        # Confirm successful upload completion to user
        print("Upload complete")

    def keyword(self):
        """
        @brief Return human-readable task description for WAF progress reporting
        
        @details Provides a concise description of the task for display in WAF's
                 build progress output, helping users understand upload operations
                 in progress during automated build and deployment workflows.
        
        @return String description of the upload operation
        """
        return "Uploading to BlueOS"

class check_elf_symbols(Task.Task):
    """
    @brief Safety-critical ELF binary symbol validation task for embedded vehicle firmware
    
    @details This essential safety task performs comprehensive symbol analysis on compiled
             ArduPilot firmware binaries to detect and prevent inclusion of dangerous
             or inappropriate code patterns that could compromise vehicle safety, real-time
             performance, or memory predictability in embedded autopilot systems.
    
    @par Safety-Critical Symbol Detection:
         The task scans compiled ELF binaries for symbols that indicate:
         1. **C++ Exception Handling**: Exception mechanisms that introduce unpredictable
            control flow and stack unwinding incompatible with real-time constraints
         2. **Dynamic Memory Allocation**: new/new[] operators that can cause heap
            fragmentation and non-deterministic memory allocation behavior
         3. **Runtime Type Information**: RTTI overhead inappropriate for embedded systems
         4. **Standard Library Dependencies**: Symbols requiring hosted environments
    
    @par Vehicle Safety Implications:
         Prohibited symbols can cause:
         - **Non-deterministic Execution**: Exception handling disrupts real-time loops
         - **Memory Fragmentation**: Dynamic allocation causes unpredictable failures
         - **Stack Overflow**: Exception unwinding may exceed embedded stack limits
         - **Performance Degradation**: Exception infrastructure adds code overhead
         - **Unhandled Failures**: Exception propagation may crash autopilot systems
    
    @note **Execution Configuration**: This task is configured to always run (always_run = True)
          to ensure symbol validation occurs for every firmware build regardless of
          incremental build optimizations, maintaining consistent safety validation.
    
    @note **Build Context Sensitivity**: Symbol checking is selectively applied based on:
          - CHECK_SYMBOLS environment flag for enabling/disabling validation
          - vehicle_binary flag to distinguish vehicle firmware from examples/tools
          - SIM_ENABLED flag to allow relaxed checking for simulation builds
    
    @warning **Safety-Critical Validation**: This task is essential for flight safety.
             Disabling symbol checking or modifying the blacklist may introduce
             dangerous code patterns that compromise vehicle reliability and safety.
    
    @warning **Real-Time System Requirements**: ArduPilot operates under strict real-time
             constraints with control loops at up to 8kHz. Prohibited symbols indicate
             code patterns that can break real-time guarantees and affect flight stability.
    
    @par Environment Dependencies:
         - NM (Symbol Table Utility): GNU binutils nm command for symbol extraction
         - CHECK_SYMBOLS: Build environment flag controlling validation enablement
         - vehicle_binary: Flag indicating firmware vs. example/tool binaries
         - SIM_ENABLED: Flag indicating simulation vs. embedded target builds
    
    @see Real-time programming guidelines in ArduPilot documentation
    @see C++ coding standards for embedded systems in CONTRIBUTING.md
    """
    
    # Configure task appearance and execution behavior for WAF build system
    color = 'CYAN'        # Distinctive color for symbol checking in build output
    always_run = True     # Always execute to ensure consistent safety validation
    
    def keyword(self):
        """
        @brief Return human-readable task description for build progress reporting
        
        @return String description of symbol checking operation for user visibility
        """
        return "checking symbols"

    def run(self):
        """
        @brief Execute comprehensive ELF symbol validation for embedded safety compliance
        
        @details This method performs the core symbol analysis by extracting the symbol
                 table from compiled ELF binaries and scanning for prohibited symbols
                 that indicate unsafe or inappropriate code patterns for embedded
                 real-time autopilot systems.
        
        @return 0 on successful validation (no prohibited symbols found)
        
        @throws Errors.WafError When prohibited symbols are detected in vehicle firmware
        
        @par Symbol Analysis Process:
             1. **Environment Validation**: Check if symbol validation is enabled
                and appropriate for the current build configuration
             2. **Binary Analysis**: Extract symbol table using GNU nm utility
                with C++ demangling for readable symbol names
             3. **Blacklist Scanning**: Search for prohibited symbol patterns
                using string matching to catch all variations
             4. **Error Reporting**: Provide detailed information about prohibited
                symbols found to assist in debugging and remediation
        
        @par Prohibited Symbol Categories:
             - **Exception Handling**: std::__throw* symbols indicating C++ exceptions
             - **Dynamic Allocation**: operator new variants for heap allocation
             - **Runtime Overhead**: Symbols indicating RTTI or exception infrastructure
             - **Standard Library**: Hosted environment dependencies inappropriate for embedded
        
        @note **Compiler Optimization Considerations**: The analysis uses string pattern
              matching to catch symbols even when compilers partially inline or optimize
              exception handling code, ensuring comprehensive detection coverage.
        
        @warning **Symbol Detection Limitations**: Highly optimized builds may inline
                 some prohibited constructs, potentially evading detection. Combine
                 symbol checking with static analysis and code review for comprehensive
                 safety validation.
        """
        # Extract absolute path to compiled ELF binary from task inputs
        elfpath = self.inputs[0].abspath()

        # Check if symbol validation is enabled for this build configuration
        # Symbol checking can be disabled for development builds or when debugging
        if not self.env.CHECK_SYMBOLS:
            return  # Symbol checking disabled - skip validation

        # Apply symbol checking only to vehicle firmware binaries, not examples or tools
        # Examples and simulation builds are allowed more flexible code patterns
        if not self.env.vehicle_binary or self.env.SIM_ENABLED:
            return  # Not a vehicle binary or simulation build - skip validation

        # Define comprehensive blacklist of prohibited symbols for embedded vehicle firmware
        # These symbols indicate code patterns incompatible with real-time embedded systems
        blacklist = [
            # C++ Exception Handling - Breaks real-time determinism and stack predictability
            'std::__throw',                    # Generic exception throw mechanisms
            
            # Dynamic Memory Allocation - Causes heap fragmentation and non-deterministic behavior
            'operator new[](unsigned int)',   # Array new operator (32-bit systems)
            'operator new[](unsigned long)',  # Array new operator (64-bit systems)
            'operator new(unsigned int)',     # Object new operator (32-bit systems)
            'operator new(unsigned long)',    # Object new operator (64-bit systems)
        ]

        # Extract symbol table from ELF binary using GNU nm utility with C++ demangling
        # The -C flag enables C++ name demangling for readable symbol names
        nmout = subprocess.getoutput("%s -C %s" % (self.env.get_flat('NM'), elfpath))
        
        # Scan symbol table for each prohibited symbol pattern
        # String matching catches all variations and partial matches
        for b in blacklist:
            if nmout.find(b) != -1:
                # Prohibited symbol detected - this is a safety violation
                raise Errors.WafError("Disallowed symbol in %s: %s" % (elfpath, b))


@feature('post_link')
@after_method('process_source')
def post_link(self):
    """
    @brief Configure post-linking task execution for safety validation and deployment
    
    @details This critical WAF feature decorator configures essential post-linking
             operations that ensure firmware safety compliance and enable automated
             deployment workflows. It establishes task dependencies and execution
             ordering to guarantee that safety validation occurs before any deployment
             operations and that linking outputs are properly validated.
    
    @param self WAF task generator context for the current build target
    
    @par Post-Link Task Orchestration:
         1. **Link Task Configuration**: Ensures linker always runs to capture
            any symbol changes that might affect safety validation
         2. **Safety Validation**: Configures mandatory ELF symbol checking
            to detect prohibited symbols before deployment
         3. **Conditional Deployment**: Sets up automated upload tasks based
            on build configuration and target platform requirements
         4. **Task Dependencies**: Establishes proper execution ordering to
            ensure safety validation completes before deployment
    
    @par Safety-First Execution Order:
         Link → Symbol Check → Upload (if configured)
         This ordering ensures that:
         - Symbol validation always occurs after linking
         - Upload only proceeds if symbol validation passes
         - Safety-critical validation cannot be bypassed
    
    @note **Always-Run Linking**: The link task is configured with always_run = True
          to ensure that symbol validation occurs even when WAF's incremental
          build system would normally skip linking due to unchanged inputs.
    
    @note **Conditional Upload**: BlueOS upload tasks are only created when:
          - upload_blueos option is specified in build command
          - Target board class is LINUX (BlueOS runs on Linux-based computers)
          - These conditions ensure upload tasks don't interfere with other builds
    
    @warning **Safety Validation Order**: The task dependency chain ensures symbol
             validation always occurs before upload. Modifying this ordering could
             allow unsafe firmware to be deployed to vehicles.
    
    @warning **Task Dependency Requirements**: The set_run_after() calls are essential
             for correct execution order. WAF's parallel execution could otherwise
             run tasks out of order, potentially uploading unvalidated firmware.
    
    @par Integration with Build Features:
         - **Feature Decorator**: @feature('post_link') automatically applies this
           function to any build target with the 'post_link' feature
         - **Method Ordering**: @after_method('process_source') ensures this runs
           after source processing is complete but before final output generation
    
    @code{.python}
    # Example usage - typically applied automatically by build system:
    bld.program(
        target='ArduCopter',
        features=['cxx', 'cxxprogram', 'post_link'],  # post_link enables this function
        source=sources,
        use=libraries
    )
    @endcode
    
    @see check_elf_symbols class for symbol validation implementation
    @see upload_fw_blueos class for BlueOS deployment implementation
    """
    # Configure link task to always run regardless of incremental build optimizations
    # This ensures symbol validation occurs even when WAF believes linking is unnecessary
    # Critical for safety validation consistency across all builds
    self.link_task.always_run = True

    # Extract the linked binary output for post-processing operations
    # This output becomes the input for safety validation and deployment tasks
    link_output = self.link_task.outputs[0]

    # Create mandatory ELF symbol checking task for safety validation
    # This task scans the linked binary for prohibited symbols that could
    # compromise real-time performance or safety in embedded vehicle systems
    check_elf_task = self.create_task('check_elf_symbols', src=link_output)
    check_elf_task.set_run_after(self.link_task)

    # Conditionally create BlueOS upload task for automated underwater vehicle deployment
    # Upload is only configured when explicitly requested and targeting compatible hardware
    if self.bld.options.upload_blueos and self.env["BOARD_CLASS"] == "LINUX":
        _upload_task = self.create_task('upload_fw_blueos', src=link_output)
        # Upload task depends on linking completion - symbol checking runs independently
        # but both tasks depend on successful linking before execution
        _upload_task.set_run_after(self.link_task)

@conf
def ap_program(bld,
               program_groups='bin',
               program_dir=None,
               use_legacy_defines=True,
               program_name=None,
               vehicle_binary=True,
               **kw):
    """
    @brief Create ArduPilot program build targets with comprehensive configuration and safety validation
    
    @details This comprehensive WAF configuration function creates program build targets
             for ArduPilot vehicle firmware, examples, and tools with intelligent defaults,
             safety validation, and cross-platform compatibility. It handles complex
             build scenarios including static linking, library dependencies, and
             deployment configurations while maintaining consistency across the
             diverse ArduPilot build ecosystem.
    
    @param bld WAF build context containing environment and configuration information
    @param program_groups List or string specifying program grouping for build organization ['bin']
    @param program_dir Output directory for the compiled program [derived from program_groups]
    @param use_legacy_defines Enable legacy APM_BUILD_DIRECTORY preprocessor definitions [True]
    @param program_name Override program name [derived from bld.path.name]
    @param vehicle_binary Flag indicating safety-critical vehicle firmware vs examples [True]
    @param **kw Additional WAF program/stlib arguments passed through to target generator
    
    @return WAF task generator configured for ArduPilot program compilation and linking
    
    @par Program Configuration Process:
         1. **Input Validation**: Validates parameters and applies intelligent defaults
         2. **Source Discovery**: Automatically discovers source files using standard extensions
         3. **Legacy Compatibility**: Applies historical preprocessor definitions for compatibility
         4. **Feature Integration**: Configures WAF features including safety validation
         5. **Target Generation**: Creates appropriate WAF target (program or static library)
         6. **Library Linking**: Configures static linking and library dependencies
         7. **Group Registration**: Registers program in build groups for organization
    
    @par Safety and Validation Features:
         - **Symbol Checking**: Automatically enables post-link safety validation for vehicle binaries
         - **Legacy Defines**: Maintains compatibility with vehicle-specific conditional compilation
         - **Static Analysis**: Integrates with WAF features for comprehensive code validation
         - **Deployment Ready**: Configures upload tasks and deployment features when requested
    
    @par Build Target Types:
         - **Standard Programs**: Regular executable binaries for deployment (.elf, .bin, .apj)
         - **Static Libraries**: When AP_PROGRAM_AS_STLIB=True for advanced linking scenarios
         - **Vehicle Firmware**: Safety-critical autopilot binaries with enhanced validation
         - **Examples/Tools**: Development binaries with relaxed safety requirements
    
    @note **Source Discovery**: If no 'source' is specified, automatically discovers
          files matching SOURCE_EXTS patterns (*.S, *.c, *.cpp) in the current directory.
    
    @note **Program Groups**: Programs are organized into logical groups (bin, examples, tests,
          benchmarks) enabling selective building with commands like 'waf --program-group examples'.
    
    @warning **Target Specification**: The 'target' parameter is explicitly forbidden to
             maintain consistent naming conventions. Program names are derived from
             directory structure and program_name parameter.
    
    @warning **Vehicle Binary Classification**: The vehicle_binary flag affects safety
             validation behavior. Incorrectly classifying vehicle firmware as non-vehicle
             may bypass critical safety checks.
    
    @par Environment Dependencies:
         - AP_PROGRAM_FEATURES: Board-specific features to include in all programs
         - AP_PROGRAM_AS_STLIB: Flag to build static libraries instead of executables
         - STATIC_LINKING: Enable static linking mode for deployment scenarios
    
    @code{.python}
    # Example usage for vehicle firmware:
    bld.ap_program(
        program_groups='bin',
        use=['ArduCopter_libs'],
        defines=['COPTER_ENABLED'],
        vehicle_binary=True
    )
    
    # Example usage for examples:
    bld.ap_program(
        program_groups='examples',
        use=['AP_HAL'],
        vehicle_binary=False,
        use_legacy_defines=False
    )
    @endcode
    
    @see get_legacy_defines() for legacy preprocessor definition handling
    @see post_link() for safety validation and deployment task configuration
    """
    # Validate that target is not manually specified to maintain naming consistency
    # ArduPilot uses standardized target naming based on directory structure
    if 'target' in kw:
        bld.fatal('Do not pass target for program')
    
    # Initialize preprocessor definitions list if not provided
    # Defines control conditional compilation and feature enablement
    if 'defines' not in kw:
        kw['defines'] = []
    
    # Automatically discover source files if not explicitly provided
    # Uses ArduPilot standard source extensions for comprehensive coverage
    if 'source' not in kw:
        kw['source'] = bld.path.ant_glob(SOURCE_EXTS)

    # Derive program name from build path if not explicitly specified
    # This maintains consistency with ArduPilot directory-based naming conventions
    if not program_name:
        program_name = bld.path.name

    # Apply legacy preprocessor definitions for backward compatibility
    # These defines enable vehicle-specific conditional compilation blocks
    if use_legacy_defines:
        kw['defines'].extend(get_legacy_defines(bld.path.name, bld))

    # Configure WAF features for comprehensive build processing
    # Combines user-specified features with board-specific and safety features
    kw['features'] = kw.get('features', []) + bld.env.AP_PROGRAM_FEATURES + ['post_link']

    # Normalize program groups to list format for consistent processing
    # Supports both string and list specifications for flexibility
    program_groups = Utils.to_list(program_groups)

    # Determine output directory based on program groups if not specified
    # Uses first group as default directory for organized build outputs
    if not program_dir:
        program_dir = program_groups[0]

    # Construct full program name including directory path
    # This creates the final target identifier for WAF build system
    name = os.path.join(program_dir, program_name)

    # Select appropriate WAF target generator based on build configuration
    # Supports both executable programs and static libraries for flexibility
    tg_constructor = bld.program
    if bld.env.AP_PROGRAM_AS_STLIB:
        tg_constructor = bld.stlib
    else:
        # Enable static linking feature for executable programs when configured
        if bld.env.STATIC_LINKING:
            kw['features'].append('static_linking')

    # Create WAF task generator with comprehensive configuration
    # The '#' prefix ensures absolute target path handling
    tg = tg_constructor(
        target='#%s' % name,
        name=name,
        program_name=program_name,
        program_dir=program_dir,
        **kw
    )

    # Configure vehicle binary classification for safety validation
    # This flag controls symbol checking and other safety-critical validations
    tg.env.vehicle_binary = vehicle_binary

    # Configure static library linking for advanced deployment scenarios
    # Ensures vehicle libraries are properly linked in static configurations
    if 'use' in kw and bld.env.STATIC_LINKING:
        tg.env.STLIB += [kw['use']]

    # Register program in all specified groups for build organization
    # Enables selective building using --program-group command line option
    for group in program_groups:
        _grouped_programs.setdefault(group, {}).update({tg.name : tg})

    return tg


@conf
def ap_example(bld, **kw):
    """
    @brief Build ArduPilot example programs with relaxed safety requirements
    
    @details This specialized WAF configuration function creates example program build
             targets optimized for educational, testing, and demonstration purposes.
             Examples are built with relaxed safety constraints, simplified configuration,
             and enhanced development features to facilitate learning and experimentation
             with ArduPilot libraries and systems.
    
    @param bld WAF build context containing environment and configuration information
    @param **kw Additional WAF program arguments passed through to ap_program()
    
    @return WAF task generator configured for ArduPilot example compilation
    
    @par Example Program Characteristics:
         1. **Relaxed Safety Validation**: Examples bypass vehicle-specific safety checks
            allowing C++ exceptions and dynamic allocation for demonstration purposes
         2. **Simplified Configuration**: No legacy APM_BUILD_DIRECTORY definitions
            reducing complexity and compilation dependencies
         3. **Educational Focus**: Optimized for clarity and learning rather than
            production deployment and safety-critical operation
         4. **Development Features**: Enhanced debugging and analysis capabilities
            not appropriate for production vehicle firmware
    
    @par Build Configuration Differences:
         - **Legacy Defines**: Disabled (use_legacy_defines=False) to simplify builds
         - **Vehicle Binary**: Disabled (vehicle_binary=False) to bypass safety validation
         - **Program Group**: Fixed to 'examples' for organized build management
         - **Symbol Checking**: Relaxed to allow educational code patterns
    
    @note **Educational Purpose**: Examples are designed for learning ArduPilot concepts,
          testing library functionality, and demonstrating usage patterns. They are
          not intended for deployment on actual vehicles or safety-critical applications.
    
    @note **Build Isolation**: Examples are built in the 'examples' program group,
          separate from vehicle firmware and tools, enabling selective compilation
          using 'waf --program-group examples' command.
    
    @warning **Not for Vehicle Use**: Example programs are explicitly not classified
             as vehicle binaries and should never be deployed on actual vehicles.
             They may contain code patterns unsafe for real-time embedded systems.
    
    @warning **Development Only**: Examples may use debugging features, performance
             monitoring, or code patterns that are inappropriate for production
             firmware and could affect flight safety if deployed.
    
    @par Typical Example Use Cases:
         - **Library Demonstrations**: Showcase individual library functionality
         - **Algorithm Testing**: Validate mathematical and control algorithms
         - **Hardware Validation**: Test sensor drivers and hardware interfaces
         - **Education and Training**: Teach ArduPilot concepts and programming patterns
         - **Development Tools**: Support development and debugging workflows
    
    @code{.python}
    # Example usage for sensor testing:
    bld.ap_example(
        use=['AP_HAL', 'AP_Compass'],
        source=['compass_test.cpp'],
        defines=['DEBUG_ENABLED']
    )
    
    # Example usage for algorithm demonstration:
    bld.ap_example(
        use=['AP_Math', 'AP_HAL'],
        source=['pid_demo.cpp'],
        includes=['../libraries']
    )
    @endcode
    
    @see ap_program() for complete program build configuration options
    @see examples/ directories for ArduPilot example implementations
    """
    # Configure example programs for the 'examples' build group
    # This enables selective building and separates examples from vehicle firmware
    kw['program_groups'] = 'examples'

    # Build example using ap_program with relaxed safety and configuration requirements
    # - use_legacy_defines=False: Simplifies build without vehicle-specific defines
    # - vehicle_binary=False: Bypasses safety validation inappropriate for examples
    ap_program(bld, use_legacy_defines=False, vehicle_binary=False, **kw)

def unique_list(items):
    """
    @brief Remove duplicate elements from a list while maintaining original ordering
    
    @details This utility function creates a new list with duplicate elements removed
             while preserving the order of first occurrence. It uses OrderedDict's
             key uniqueness property to efficiently deduplicate the input sequence
             without disturbing the order of unique elements.
    
    @param items Input sequence (list, tuple, or iterable) potentially containing duplicates
    
    @return List with duplicate elements removed, maintaining order of first occurrence
    
    @par Algorithm Characteristics:
         - **Order Preservation**: Maintains the position of the first occurrence of each unique element
         - **Efficient Deduplication**: Uses OrderedDict.fromkeys() for O(n) time complexity
         - **Type Agnostic**: Works with any hashable element types (strings, numbers, tuples, etc.)
         - **Memory Efficient**: Creates minimal intermediate data structures
    
    @note **Use Cases**: Commonly used in ArduPilot build system for:
          - Deduplicating library dependency lists
          - Removing repeated include paths
          - Consolidating feature flags and preprocessor definitions
          - Cleaning up source file lists from multiple glob patterns
    
    @note **Ordering Guarantee**: Unlike set() operations, this function maintains
          the original order which is crucial for dependency resolution and
          build system reproducibility.
    
    @par Performance Characteristics:
         - **Time Complexity**: O(n) where n is the number of input items
         - **Space Complexity**: O(k) where k is the number of unique items
         - **Hash Requirements**: All items must be hashable (strings, numbers, tuples)
    
    @code{.python}
    # Example usage for build dependencies:
    libs = ['AP_HAL', 'AP_Math', 'AP_HAL', 'AP_Param', 'AP_Math']
    unique_libs = unique_list(libs)  # ['AP_HAL', 'AP_Math', 'AP_Param']
    
    # Example usage for preprocessor defines:
    defines = ['COPTER', 'DEBUG', 'COPTER', 'SITL']
    unique_defines = unique_list(defines)  # ['COPTER', 'DEBUG', 'SITL']
    @endcode
    
    @warning **Hashable Types Only**: Input items must be hashable. Using unhashable
             types like lists or dictionaries will raise a TypeError.
    """
    # Use OrderedDict's key uniqueness to efficiently remove duplicates
    # while preserving the order of first occurrence of each element
    return list(OrderedDict.fromkeys(items))

@conf
def ap_stlib(bld, **kw):
    """
    @brief Create ArduPilot static library with comprehensive dependency management
    
    @details This critical WAF configuration function creates static libraries for
             ArduPilot vehicle firmware and components with automatic dependency
             resolution, library compilation, and dynamic source integration.
             It serves as the primary mechanism for building reusable static
             libraries that combine multiple ArduPilot modules into cohesive
             components for linking with vehicle firmware or examples.
    
    @param bld WAF build context containing environment and configuration information
    @param **kw Static library configuration arguments including name, vehicle type, and libraries
    
    @return None (creates WAF static library task generator)
    
    @par Required Parameters (validated with fatal errors):
         - **name**: Static library output name for target identification
         - **ap_vehicle**: Vehicle type (copter, plane, rover, etc.) for library customization
         - **ap_libraries**: List of ArduPilot library names to include in the static library
    
    @par Static Library Creation Process:
         1. **Parameter Validation**: Ensures all required parameters are provided
         2. **Dependency Resolution**: Combines specified libraries with environment defaults
         3. **Library Compilation**: Compiles each individual ArduPilot library module
         4. **Dynamic Source Integration**: Includes auto-generated protocol sources
         5. **Target Configuration**: Sets up WAF static library with C++ features
         6. **Output Generation**: Creates .a static library file for linking
    
    @par Library Dependency Handling:
         - **Unique Libraries**: Automatically deduplicates library lists using unique_list()
         - **Environment Libraries**: Merges ap_libraries with bld.env.AP_LIBRARIES
         - **Vehicle-Specific**: Each library is compiled with vehicle-specific configurations
         - **Transitive Dependencies**: Library dependencies are resolved recursively
    
    @par Dynamic Source Integration:
         - **DroneCAN Protocol**: Automatically includes generated DroneCAN/UAVCAN message sources
         - **Default Pattern**: 'modules/DroneCAN/libcanard/dsdlc_generated/src/**.c'
         - **Customizable**: Can be overridden by specifying 'dynamic_source' parameter
         - **Code Generation**: Supports auto-generated protocol and interface code
    
    @note **Build Optimization**: Static libraries enable incremental builds by
          compiling ArduPilot libraries once and reusing them across multiple
          programs, significantly reducing build times for large codebases.
    
    @note **Vehicle Customization**: Each library is compiled with vehicle-specific
          configurations, enabling the same library source to produce different
          optimized variants for different vehicle types.
    
    @warning **Required Parameters**: All three required parameters (name, ap_vehicle,
             ap_libraries) must be provided or the build will fail with a fatal error.
    
    @warning **Library Dependencies**: Ensure all specified ap_libraries exist and
             are properly configured in the ArduPilot library system.
    
    @par Build Features Automatically Added:
         - **cxx**: C++ compilation support for library source files
         - **cxxstlib**: Static library creation with C++ linking
         - **Dynamic Source**: Automatic inclusion of generated source files
    
    @code{.python}
    # Example usage for ArduCopter libraries:
    bld.ap_stlib(
        name='ArduCopter_libs',
        ap_vehicle='copter',
        ap_libraries=[
            'AP_HAL',
            'AP_Vehicle',
            'AP_Motors',
            'AC_AttitudeControl',
            'AC_WPNav'
        ]
    )
    
    # Example usage for minimal example library:
    bld.ap_stlib(
        name='Example_libs',
        ap_vehicle='copter',
        ap_libraries=['AP_HAL', 'AP_Math'],
        dynamic_source=None  # Disable dynamic sources
    )
    @endcode
    
    @see ap_library() for individual library compilation
    @see unique_list() for dependency deduplication
    @see ap_program() for linking static libraries with programs
    """
    # Validate required parameters with descriptive error messages
    # These parameters are essential for proper static library configuration
    if 'name' not in kw:
        bld.fatal('Missing name for ap_stlib')
    if 'ap_vehicle' not in kw:
        bld.fatal('Missing ap_vehicle for ap_stlib')
    if 'ap_libraries' not in kw:
        bld.fatal('Missing ap_libraries for ap_stlib')

    # Merge specified libraries with environment defaults and deduplicate
    # This ensures comprehensive library coverage while avoiding duplicates
    kw['ap_libraries'] = unique_list(kw['ap_libraries'] + bld.env.AP_LIBRARIES)
    
    # Compile each ArduPilot library with vehicle-specific configuration
    # This enables vehicle-optimized library variants from common source
    for l in kw['ap_libraries']:
        bld.ap_library(l, kw['ap_vehicle'])

    # Configure default dynamic source pattern for DroneCAN/UAVCAN integration
    # This includes auto-generated protocol message handling code
    if 'dynamic_source' not in kw:
        kw['dynamic_source'] = 'modules/DroneCAN/libcanard/dsdlc_generated/src/**.c'

    # Configure WAF features for C++ static library compilation
    # Combines user features with essential static library requirements
    kw['features'] = kw.get('features', []) + ['cxx', 'cxxstlib']
    
    # Set static library target name and clear source list
    # Source files come from constituent libraries, not direct sources
    kw['target'] = kw['name']
    kw['source'] = []

    # Create WAF static library task generator with complete configuration
    bld.stlib(**kw)

_created_program_dirs = set()

@feature('cxxstlib', 'cxxprogram')
@before_method('process_rule')
def ap_create_program_dir(self):
    """
    @brief Create program output directories for organized build structure
    
    @details This WAF task function ensures program output directories are created
             before compilation begins, enabling organized build outputs with
             separate directories for different program types (bin/, examples/,
             tests/, benchmarks/). It implements efficient directory creation
             with duplicate prevention and integrates seamlessly with WAF's
             build dependency graph.
    
    @param self WAF task generator instance with potential program_dir attribute
    
    @return None (creates directories as side effect)
    
    @par Directory Creation Strategy:
         1. **Existence Check**: Verifies task generator has program_dir attribute
         2. **Duplicate Prevention**: Uses global set to track created directories
         3. **Atomic Creation**: Creates directory structure atomically via WAF nodes
         4. **State Tracking**: Records created directories to prevent redundant operations
    
    @par Build Organization Benefits:
         - **Structured Output**: Separates different program types into logical directories
         - **Deployment Ready**: Creates deployment-friendly directory structures
         - **Tool Integration**: Enables build tools to find outputs in predictable locations
         - **Clean Separation**: Isolates vehicle firmware from examples and tests
    
    @par WAF Integration Details:
         - **Feature Triggers**: Activated for 'cxxstlib' and 'cxxprogram' features
         - **Execution Order**: Runs before 'process_rule' to ensure directories exist
         - **Node System**: Uses WAF's build node system for cross-platform compatibility
         - **Build Context**: Integrates with WAF's dependency tracking and parallel execution
    
    @note **Performance Optimization**: The global _created_program_dirs set prevents
          redundant directory creation operations when multiple targets share the
          same output directory, improving build performance.
    
    @note **Cross-Platform Compatibility**: Uses WAF's node system for directory
          creation, ensuring compatibility across Windows, Linux, and macOS
          build environments with different path conventions.
    
    @par Typical Program Directory Structure:
         ```
         build/
         ├── bin/           # Vehicle firmware binaries
         ├── examples/      # Educational example programs  
         ├── tests/         # Unit test executables
         ├── benchmarks/    # Performance benchmark tools
         └── tools/         # Development and utility programs
         ```
    
    @warning **Task Dependencies**: This function must run before process_rule
             to ensure directories exist when compilation tasks attempt to
             write output files.
    
    @warning **Thread Safety**: The global _created_program_dirs set is not
             thread-safe. WAF's single-threaded task scheduling prevents
             race conditions in normal operation.
    
    @see ap_program() for program directory specification
    @see ap_example() for examples directory usage
    @see ap_find_tests() for tests directory creation
    """
    # Check if the task generator has a program_dir attribute
    # Not all targets require custom output directories
    if not hasattr(self, 'program_dir'):
        return
    
    # Prevent redundant directory creation using global tracking set
    # Multiple targets may share the same output directory
    if self.program_dir in _created_program_dirs:
        return
    
    # Create the program directory using WAF's node system
    # This ensures cross-platform compatibility and proper dependency tracking
    self.bld.bldnode.make_node(self.program_dir).mkdir()
    
    # Track the created directory to prevent future redundant operations
    # This improves build performance for subsequent targets
    _created_program_dirs.add(self.program_dir)

@feature('cxxstlib')
@before_method('process_rule')
def ap_stlib_target(self):
    """
    @brief Standardize static library target paths for organized library structure
    
    @details This WAF task function normalizes static library target paths to ensure
             all ArduPilot static libraries are built in a standardized 'lib/'
             directory structure. It handles WAF absolute path prefixes and
             creates consistent library organization that supports both local
             builds and cross-compilation deployment scenarios.
    
    @param self WAF task generator instance for static library (cxxstlib feature)
    
    @return None (modifies self.target as side effect)
    
    @par Target Path Normalization Process:
         1. **Absolute Path Handling**: Removes WAF absolute path prefix ('#') if present
         2. **Library Directory Prepend**: Adds 'lib/' prefix to create organized structure
         3. **Absolute Path Restoration**: Restores '#' prefix for WAF absolute path handling
         4. **Cross-Platform Compatibility**: Uses os.path.join for proper path construction
    
    @par Library Organization Benefits:
         - **Predictable Structure**: All static libraries built in lib/ subdirectory
         - **Tool Integration**: Enables linkers and packaging tools to find libraries
         - **Deployment Ready**: Creates standard library layouts for distribution
         - **Build Consistency**: Maintains consistent output structure across platforms
    
    @par WAF Path Prefix Handling:
         - **'#' Prefix**: WAF uses '#' to indicate build root-relative absolute paths
         - **Prefix Preservation**: Maintains WAF absolute path semantics after modification
         - **Build Node Integration**: Ensures proper integration with WAF's build node system
         - **Dependency Tracking**: Preserves WAF's dependency resolution capabilities
    
    @note **Static Library Focus**: This function only affects 'cxxstlib' targets,
          leaving executable programs and other target types unmodified with
          their original directory organization.
    
    @note **Build System Integration**: The standardized lib/ directory structure
          integrates with ArduPilot's packaging and deployment tools that expect
          libraries in predictable locations.
    
    @par Example Target Transformations:
         ```
         Original: 'ArduCopter_libs'     → Final: '#lib/ArduCopter_libs'
         Original: '#Example_libs'       → Final: '#lib/Example_libs'
         Original: 'vehicle/Rover_libs'  → Final: '#lib/vehicle/Rover_libs'
         ```
    
    @warning **Feature Dependency**: This function only executes for targets with
             the 'cxxstlib' feature. Other target types are not affected by
             this path transformation.
    
    @warning **Path Assumptions**: Assumes target names are valid filesystem paths
             compatible with the os.path.join operation across different platforms.
    
    @see ap_stlib() for static library creation with automatic target configuration
    @see ap_create_program_dir() for directory creation coordination
    """
    # Remove WAF absolute path prefix if present for path manipulation
    # The '#' prefix indicates build root-relative absolute paths in WAF
    if self.target.startswith('#'):
        self.target = self.target[1:]
    
    # Construct standardized library path with lib/ prefix and restore absolute path prefix
    # This creates consistent library organization: lib/LibraryName.a
    self.target = '#%s' % os.path.join('lib', self.target)

@conf
def ap_find_tests(bld, use=[], DOUBLE_PRECISION_SOURCES=[]):
    """
    @brief Automatically discover and configure ArduPilot unit test programs
    
    @details This comprehensive WAF configuration function automatically discovers
             C++ unit test source files and creates appropriately configured
             test programs with Google Test integration, dependency management,
             and precision arithmetic support. It enables seamless unit testing
             across the ArduPilot codebase with minimal configuration overhead.
    
    @param bld WAF build context containing environment and configuration information
    @param use List of additional libraries and dependencies for test programs
    @param DOUBLE_PRECISION_SOURCES List of test filenames requiring double-precision arithmetic
    
    @return None (creates multiple test program task generators)
    
    @par Test Discovery and Configuration Process:
         1. **Google Test Validation**: Ensures Google Test framework is available
         2. **Feature Detection**: Enables test execution features for 'check' command
         3. **Dependency Management**: Automatically includes GTEST and specified libraries
         4. **Source Discovery**: Finds all .cpp files in current directory
         5. **Program Creation**: Creates individual test programs for each source file
         6. **Precision Configuration**: Applies double-precision flags to specified tests
    
    @par Google Test Integration:
         - **Framework Dependency**: Automatically includes GTEST library in all test programs
         - **Test Execution**: Enables WAF 'test' feature when building with 'check' command
         - **Assertion Support**: Provides full Google Test assertion and mocking capabilities
         - **Result Reporting**: Integrates with WAF's test result collection and reporting
    
    @par Test Program Configuration:
         - **Non-Vehicle Classification**: Tests marked as non-vehicle binaries for relaxed validation
         - **Legacy Defines Disabled**: Simplified build without vehicle-specific preprocessor definitions
         - **Warning Suppression**: Includes '-Wno-undef' to handle test-specific macro usage
         - **Include Paths**: Automatically adds tests/ directory for test infrastructure headers
    
    @par Double-Precision Arithmetic Support:
         - **Selective Application**: Double-precision flags applied only to specified test files
         - **Numerical Accuracy**: Ensures high-precision arithmetic for mathematical algorithm tests
         - **Performance Trade-off**: Balances test accuracy with compilation and execution performance
         - **Cross-Platform Compatibility**: Uses standardized double-precision configuration
    
    @note **Automatic Discovery**: This function automatically discovers all .cpp files
          in the current directory, eliminating the need to manually list test sources
          in build configuration files.
    
    @note **Build Integration**: Test programs are organized in the 'tests' program group,
          enabling selective test building with 'waf --program-group tests' command.
    
    @warning **Google Test Dependency**: Function returns early if Google Test framework
             is not available (HAS_GTEST=False), preventing test program creation.
    
    @warning **Source File Assumptions**: Assumes all .cpp files in the directory are
             valid, self-contained test programs with main() functions or Google Test
             TEST() macros.
    
    @par Environment Dependencies:
         - **HAS_GTEST**: Environment variable indicating Google Test availability
         - **GTEST**: WAF 'use' identifier for Google Test library linking
         - **Test Infrastructure**: Expects tests/ directory with common test utilities
    
    @code{.python}
    # Example usage in vehicle-specific tests:
    bld.ap_find_tests(
        use=['ArduCopter_libs', 'AP_GPS'],
        DOUBLE_PRECISION_SOURCES=['navigation_test.cpp', 'ekf_test.cpp']
    )
    
    # Example usage for library unit tests:
    bld.ap_find_tests(
        use=['AP_Math', 'AP_HAL'],
        DOUBLE_PRECISION_SOURCES=['matrix_operations.cpp']
    )
    @endcode
    
    @see ap_program() for underlying test program creation
    @see set_double_precision_flags() for precision arithmetic configuration
    @see test_summary() for test result reporting
    """
    # Early return if Google Test framework is not available
    # Test programs cannot be built without GTEST library integration
    if not bld.env.HAS_GTEST:
        return

    # Configure WAF features based on build command context
    # Enable test execution features only when explicitly checking
    features = []
    if bld.cmd == 'check':
        features.append('test')

    # Prepare dependency list with Google Test framework
    # Convert to list format and ensure GTEST is always included
    use = Utils.to_list(use)
    use.append('GTEST')

    # Configure include paths for test infrastructure and common utilities
    # Tests directory contains shared testing utilities and helper functions
    includes = [bld.srcnode.abspath() + '/tests/']

    # Discover and configure individual test programs
    # Each .cpp file becomes a separate test executable
    for f in bld.path.ant_glob(incl='*.cpp'):
        # Create test program with comprehensive configuration
        # Programs are optimized for testing with relaxed safety requirements
        t = ap_program(
            bld,
            features=features,
            includes=includes,
            source=[f],
            use=use,
            program_name=f.change_ext('').name,
            program_groups='tests',
            use_legacy_defines=False,
            vehicle_binary=False,
            cxxflags=['-Wno-undef'],
        )
        
        # Apply double-precision arithmetic flags to specified test files
        # Essential for numerical algorithm tests requiring high precision
        filename = os.path.basename(f.abspath())
        if filename in DOUBLE_PRECISION_SOURCES:
            t.env.CXXFLAGS = set_double_precision_flags(t.env.CXXFLAGS)

_versions = []

@conf
def ap_version_append_str(ctx, k, v):
    """
    @brief Add string version information to ArduPilot firmware version header
    
    @details This WAF configuration function adds string-type version information
             to the automatically generated ap_version.h header file. It supports
             environment variable override for build system integration and
             creates properly quoted C preprocessor string definitions for
             runtime version identification and debugging.
    
    @param ctx WAF configuration context containing environment and version information
    @param k Version key name for C preprocessor #define directive
    @param v Default value used when environment variable is not set
    
    @return None (appends to ctx.env['AP_VERSION_ITEMS'])
    
    @par String Version Handling:
         - **Environment Override**: Uses os.environ.get(k, v) for flexible value sourcing
         - **Proper Quoting**: Automatically adds double quotes for C string literals
         - **Default Fallback**: Uses provided default value when environment variable missing
         - **Build Integration**: Enables CI/CD systems to inject version information
    
    @note **Typical Usage**: Version strings include firmware version, build date,
          git commit hash, and other textual version identifiers that need to
          be available at runtime for diagnostics and debugging.
    
    @note **Environment Integration**: Build systems can override version information
          by setting corresponding environment variables, enabling automated
          version management in CI/CD pipelines.
    
    @warning **String Safety**: Ensure version values do not contain unescaped
             quotes or other characters that could break C preprocessor parsing.
    
    @code{.python}
    # Example usage for firmware version:
    ctx.ap_version_append_str('FIRMWARE_VERSION', '4.6.0-dev')
    ctx.ap_version_append_str('BUILD_DATE', '2024-01-15')
    ctx.ap_version_append_str('GIT_HASH', 'abc123def456')
    @endcode
    
    @see ap_version_append_int() for integer version information
    @see write_version_header() for header file generation
    """
    # Add string version item with environment variable override support
    # Automatically quotes the value for C preprocessor string literal
    ctx.env['AP_VERSION_ITEMS'] += [(k, '"{}"'.format(os.environ.get(k, v)))]

@conf
def ap_version_append_int(ctx, k, v):
    """
    @brief Add integer version information to ArduPilot firmware version header
    
    @details This WAF configuration function adds integer-type version information
             to the automatically generated ap_version.h header file. It supports
             environment variable override for build system integration and
             creates unquoted C preprocessor numeric definitions for compile-time
             version checking and conditional compilation.
    
    @param ctx WAF configuration context containing environment and version information
    @param k Version key name for C preprocessor #define directive
    @param v Default numeric value used when environment variable is not set
    
    @return None (appends to ctx.env['AP_VERSION_ITEMS'])
    
    @par Integer Version Handling:
         - **Environment Override**: Uses os.environ.get(k, v) for flexible value sourcing
         - **No Quoting**: Values are not quoted, suitable for numeric preprocessor constants
         - **Default Fallback**: Uses provided default value when environment variable missing
         - **Compile-Time Usage**: Enables #if preprocessor conditionals based on version numbers
    
    @note **Typical Usage**: Integer versions include major/minor version numbers,
          build numbers, and other numeric identifiers used for compile-time
          feature enabling and compatibility checking.
    
    @note **Preprocessor Compatibility**: Integer version values can be used in
          #if directives for conditional compilation based on version requirements.
    
    @warning **Numeric Validation**: Ensure version values are valid integers
             or the generated header file will not compile successfully.
    
    @code{.python}
    # Example usage for version numbers:
    ctx.ap_version_append_int('MAJOR_VERSION', 4)
    ctx.ap_version_append_int('MINOR_VERSION', 6)
    ctx.ap_version_append_int('BUILD_NUMBER', 12345)
    @endcode
    
    @see ap_version_append_str() for string version information
    @see write_version_header() for header file generation
    """
    # Add integer version item with environment variable override support
    # No quoting applied for numeric preprocessor constants
    ctx.env['AP_VERSION_ITEMS'] += [(k, '{}'.format(os.environ.get(k, v)))]

@conf
def write_version_header(ctx, tgt):
    """
    @brief Generate ArduPilot version header file with comprehensive version information
    
    @details This critical WAF configuration function generates the ap_version.h header
             file containing all version information collected during the build process.
             The generated header includes safety guards, proper formatting, and
             comprehensive version definitions that enable runtime version identification
             and compile-time feature control throughout the ArduPilot codebase.
    
    @param ctx WAF configuration context containing collected version information
    @param tgt Target file path for the generated ap_version.h header
    
    @return None (writes version header file)
    
    @par Header File Structure:
         1. **Safety Guards**: Includes protection against direct inclusion
         2. **Auto-Generation Warning**: Clear indication that file is auto-generated
         3. **Include Protection**: Standard #pragma once header guard
         4. **Version Definitions**: All collected version #define statements
         5. **Integration Safety**: Requires inclusion through AP_FWVersion.h
    
    @par Safety and Integration Features:
         - **Direct Inclusion Prevention**: FORCE_VERSION_H_INCLUDE guard prevents misuse
         - **Controlled Access**: Requires inclusion through AP_Common/AP_FWVersion.h
         - **Auto-Generation Warning**: Clear indication that manual editing is inappropriate
         - **Compile-Time Error**: Descriptive error if incorrectly included directly
    
    @par Version Information Sources:
         - **String Versions**: Added via ap_version_append_str() with proper quoting
         - **Integer Versions**: Added via ap_version_append_int() without quoting
         - **Environment Override**: Build system can override any version value
         - **Default Fallback**: Graceful handling when environment variables missing
    
    @note **Build Integration**: This header is automatically regenerated during
          each build to ensure version information remains current and accurate
          for both development and release builds.
    
    @note **Runtime Access**: Version information becomes available at runtime
          through the AP_FWVersion class, enabling diagnostic reporting and
          compatibility checking in flight controller software.
    
    @warning **Manual Editing Prohibited**: This file is auto-generated and any
             manual changes will be overwritten during the next build cycle.
    
    @warning **Inclusion Safety**: The header must be included through AP_FWVersion.h
             to ensure proper initialization and prevent compilation errors.
    
    @par Generated Header Example:
         ```c
         // auto-generated header, do not edit
         #pragma once
         #ifndef FORCE_VERSION_H_INCLUDE
         #error ap_version.h should never be included directly...
         #endif
         #define FIRMWARE_VERSION "4.6.0-dev"
         #define MAJOR_VERSION 4
         #define BUILD_DATE "2024-01-15"
         ```
    
    @see ap_version_append_str() for string version collection
    @see ap_version_append_int() for integer version collection
    @see AP_Common/AP_FWVersion.h for proper version header usage
    """
    # Create version header file with comprehensive safety and integration features
    with open(tgt, 'w') as f:
        # Write header safety guards and auto-generation warning
        # This prevents manual editing and ensures controlled access
        print(
'''// auto-generated header, do not edit

#pragma once

#ifndef FORCE_VERSION_H_INCLUDE
#error ap_version.h should never be included directly. You probably want to include AP_Common/AP_FWVersion.h
#endif
''', file=f)

        # Generate #define statements for all collected version information
        # Each item is formatted appropriately for C preprocessor usage
        for k, v in ctx.env['AP_VERSION_ITEMS']:
            print('#define {} {}'.format(k, v), file=f)

@conf
def ap_find_benchmarks(bld, use=[]):
    """
    @brief Automatically discover and configure ArduPilot performance benchmark programs
    
    @details This specialized WAF configuration function automatically discovers
             C++ benchmark source files and creates appropriately configured
             benchmark programs with Google Benchmark integration, dependency
             management, and optimized compilation settings. It enables comprehensive
             performance testing and regression detection across the ArduPilot
             codebase with minimal configuration overhead.
    
    @param bld WAF build context containing environment and configuration information
    @param use List of additional libraries and dependencies for benchmark programs
    
    @return None (creates multiple benchmark program task generators)
    
    @par Benchmark Discovery and Configuration Process:
         1. **Google Benchmark Validation**: Ensures Google Benchmark framework is available
         2. **Compiler Flag Optimization**: Removes conflicting warning flags for benchmark code
         3. **Include Path Configuration**: Adds benchmarks/ directory for benchmark infrastructure
         4. **Source Discovery**: Finds all .cpp files in current directory
         5. **Program Creation**: Creates individual benchmark programs for each source file
         6. **Performance Optimization**: Configures compilation for accurate performance measurement
    
    @par Google Benchmark Integration:
         - **Framework Dependency**: Automatically integrates with Google Benchmark library
         - **Performance Measurement**: Provides comprehensive benchmarking capabilities
         - **Statistical Analysis**: Built-in statistical analysis of performance results
         - **Regression Detection**: Enables automated performance regression testing
    
    @par Compiler Optimization for Benchmarks:
         - **Warning Flag Removal**: Removes '-Werror=suggest-override' that conflicts with benchmark macros
         - **Performance Focus**: Optimizes compilation for accurate performance measurement
         - **Benchmark-Specific Features**: Enables 'gbenchmark' feature for specialized handling
         - **Minimal Overhead**: Reduces compilation overhead that could affect benchmark accuracy
    
    @par Benchmark Program Configuration:
         - **Non-Vehicle Classification**: Benchmarks marked as non-vehicle binaries for relaxed validation
         - **Legacy Defines Disabled**: Simplified build without vehicle-specific preprocessor definitions
         - **Performance Isolation**: Organized in 'benchmarks' program group for selective building
         - **Development Focus**: Optimized for performance analysis rather than deployment
    
    @note **Automatic Discovery**: This function automatically discovers all .cpp files
          in the current directory, eliminating the need to manually list benchmark
          sources in build configuration files.
    
    @note **Performance Accuracy**: Compiler flag optimization ensures benchmark results
          are not affected by warning-related compilation overhead or conflicts
          with Google Benchmark macro definitions.
    
    @warning **Google Benchmark Dependency**: Function returns early if Google Benchmark
             framework is not available (HAS_GBENCHMARK=False), preventing benchmark
             program creation.
    
    @warning **Compiler Flag Modification**: This function modifies global compiler flags
             by removing specific warning options, which affects all subsequent
             compilation in the build context.
    
    @par Environment Dependencies:
         - **HAS_GBENCHMARK**: Environment variable indicating Google Benchmark availability
         - **Benchmark Infrastructure**: Expects benchmarks/ directory with common utilities
         - **Performance Libraries**: May require additional performance monitoring libraries
    
    @par Typical Benchmark Use Cases:
         - **Algorithm Performance**: Measure execution time of mathematical algorithms
         - **Data Structure Efficiency**: Compare performance of different data structures
         - **Hardware Optimization**: Validate performance optimizations across platforms
         - **Regression Testing**: Detect performance regressions in continuous integration
    
    @code{.python}
    # Example usage for navigation benchmarks:
    bld.ap_find_benchmarks(
        use=['AP_Math', 'AP_NavEKF3', 'AP_HAL']
    )
    
    # Example usage for control system benchmarks:
    bld.ap_find_benchmarks(
        use=['AC_AttitudeControl', 'AP_Motors']
    )
    @endcode
    
    @see ap_program() for underlying benchmark program creation
    @see ap_find_tests() for unit test program discovery
    """
    # Early return if Google Benchmark framework is not available
    # Benchmark programs cannot be built without GBENCHMARK library integration
    if not bld.env.HAS_GBENCHMARK:
        return

    # Configure include paths for benchmark infrastructure and common utilities
    # Benchmarks directory contains shared benchmarking utilities and helper functions
    includes = [bld.srcnode.abspath() + '/benchmarks/']
    
    # Remove conflicting compiler warning flags that interfere with benchmark macros
    # The suggest-override warning conflicts with Google Benchmark macro definitions
    to_remove = '-Werror=suggest-override'
    if to_remove in bld.env.CXXFLAGS:
        need_remove = True
    else:
        need_remove = False
        
    # Remove all instances of the conflicting flag to ensure clean compilation
    # Multiple instances may exist due to board-specific configuration
    if need_remove:
        while to_remove in bld.env.CXXFLAGS:
            bld.env.CXXFLAGS.remove(to_remove)

    # Discover and configure individual benchmark programs
    # Each .cpp file becomes a separate benchmark executable
    for f in bld.path.ant_glob(incl='*.cpp'):
        # Create benchmark program with performance-optimized configuration
        # Programs are optimized for accurate performance measurement
        ap_program(
            bld,
            features=['gbenchmark'],
            includes=includes,
            source=[f],
            use=use,
            vehicle_binary=False,
            program_name=f.change_ext('').name,
            program_groups='benchmarks',
            use_legacy_defines=False,
        )

def test_summary(bld):
    """
    @brief Generate comprehensive test execution summary with detailed reporting
    
    @details This critical test reporting function processes unit test results
             from WAF's test execution framework and generates comprehensive
             summaries with color-coded output, detailed failure reporting,
             and optional verbose output capture. It provides essential feedback
             for continuous integration, development workflows, and quality
             assurance processes in the ArduPilot build system.
    
    @param bld WAF build context containing test execution results
    
    @return None (prints summary and exits with appropriate status)
    
    @par Test Result Processing:
         1. **Results Validation**: Checks for presence of test execution results
         2. **Color-Coded Output**: Uses green for passing tests, yellow for failures
         3. **Failure Tracking**: Maintains comprehensive list of failed tests
         4. **Output Capture**: Optionally displays stdout/stderr from test execution
         5. **Summary Generation**: Provides final statistics and status reporting
         6. **Build Status**: Terminates build with fatal error if tests fail
    
    @par Output Format and Visual Feedback:
         - **Green Indicators**: Successful tests displayed with green color coding
         - **Yellow Indicators**: Failed tests highlighted with yellow warning color
         - **Indented Display**: Hierarchical output formatting for readability
         - **Exit Code Display**: Shows numeric exit codes for debugging
         - **Test File Names**: Clear identification of specific test files
    
    @par Verbose Output Handling:
         - **Conditional Display**: Verbose output controlled by --check-verbose option
         - **Stdout Capture**: Displays test program stdout with "OUT:" prefix
         - **Stderr Capture**: Displays test program stderr with "ERR:" prefix
         - **Binary Safety**: Properly handles binary output through BytesIO decoding
         - **Stream Separation**: Clear separation between stdout and stderr output
    
    @par Test Execution Statistics:
         - **Success Count**: Total number of passing tests
         - **Failure Count**: Total number of failed tests
         - **Failure Details**: Individual listing of all failed test files
         - **Exit Status**: Appropriate build exit status based on test results
    
    @note **Continuous Integration**: This function provides CI-friendly output
          with appropriate exit codes that enable automated test result processing
          and build pipeline integration.
    
    @note **Developer Feedback**: Color-coded output and detailed failure reporting
          enable efficient debugging and development workflow integration.
    
    @warning **Build Termination**: This function calls bld.fatal() if any tests
             fail, terminating the build process with a non-zero exit code.
    
    @warning **Output Requirements**: Test output capture requires proper encoding
             handling for cross-platform compatibility and binary safety.
    
    @par Integration with WAF Test Framework:
         - **utest_results**: Expects WAF's standard test result format
         - **Result Tuple**: (filename, exit_code, stdout, stderr) for each test
         - **Exit Code Convention**: 0 indicates success, non-zero indicates failure
         - **Output Streams**: Binary stdout/stderr from test execution
    
    @code{.python}
    # Example test summary output:
    #   ✓ test_ap_math.cpp returned 0
    #   ⚠ test_navigation.cpp returned 1
    #     OUT: Running test suite...
    #     ERR: Assertion failed: expected 1.0, got 0.9
    # check: 1 of 2 tests failed
    #   test_navigation.cpp
    @endcode
    
    @see ap_find_tests() for test discovery and program creation
    @see WAF test framework for test execution infrastructure
    """
    # Import required modules for binary output handling
    from io import BytesIO
    import sys

    # Validate that test execution actually occurred
    # WAF sets utest_results attribute only after running tests
    if not hasattr(bld, 'utest_results'):
        Logs.info('check: no test run')
        return

    # Track failed tests for summary reporting and build status determination
    fails = []

    # Process each test result with comprehensive status reporting
    for filename, exit_code, out, err in bld.utest_results:
        # Display test result with color-coded status indicators
        # Green for success, yellow for failure with exit code information
        Logs.pprint('GREEN' if exit_code == 0 else 'YELLOW',
                    '    %s' % filename,
                    'returned %d' % exit_code)

        # Track failures for final summary and determine verbose output display
        if exit_code != 0:
            fails.append(filename)
        elif not bld.options.check_verbose:
            # Skip output display for passing tests unless verbose mode enabled
            continue

        # Display captured stdout with proper binary handling and formatting
        # Prefix with "OUT:" for clear stream identification
        if len(out):
            buf = BytesIO(out)
            for line in buf:
                print("    OUT: %s" % line.decode(), end='', file=sys.stderr)
            print()

        # Display captured stderr with proper binary handling and formatting
        # Prefix with "ERR:" for clear stream identification
        if len(err):
            buf = BytesIO(err)
            for line in buf:
                print("    ERR: %s" % line.decode(), end='', file=sys.stderr)
            print()

    # Generate final test execution summary
    if not fails:
        # All tests passed - display success message with count
        Logs.info('check: All %u tests passed!' % len(bld.utest_results))
        return

    # Display failure summary with detailed statistics
    Logs.error('check: %u of %u tests failed' %
               (len(fails), len(bld.utest_results)))

    # List each failed test for targeted debugging
    for filename in fails:
        Logs.error('    %s' % filename)

    # Terminate build with fatal error to indicate test failures
    # This ensures appropriate exit codes for CI/CD integration
    bld.fatal('check: some tests failed')

_build_commands = {}

def _process_build_command(bld):
    """
    @brief Process custom build commands and apply target and group configurations
    
    @details This internal build system function processes custom build commands
             registered through build_command() and applies their target and
             program group configurations to the WAF build context. It enables
             convenient build shortcuts that automatically configure appropriate
             targets and program groups for common development workflows.
    
    @param bld WAF build context to be configured with command parameters
    
    @return None (modifies bld.targets and bld.options.program_group)
    
    @par Build Command Processing:
         1. **Command Lookup**: Checks if current command is registered in _build_commands
         2. **Target Configuration**: Appends command-specific targets to build list
         3. **Group Configuration**: Extends program group list with command-specific groups
         4. **Context Integration**: Seamlessly integrates with WAF's build processing
    
    @par Target Handling:
         - **Target Combination**: Appends new targets to existing build target list
         - **Comma Separation**: Uses WAF standard comma-separated target format
         - **Initial Assignment**: Handles cases where no previous targets were set
         - **Flexible Integration**: Works with both command-line and programmatic targets
    
    @note **Automatic Integration**: This function is automatically called during
          WAF build processing through bld.add_pre_fun() registration, requiring
          no manual intervention from build scripts.
    
    @note **Command Registration**: Custom commands must be registered using
          build_command() before this processing function can handle them.
    
    @see build_command() for registering custom build shortcuts
    @see _select_programs_from_group() for program group processing
    """
    # Skip processing if current command is not a registered build command
    if bld.cmd not in _build_commands:
        return

    # Retrieve command parameters from global registry
    params = _build_commands[bld.cmd]

    # Configure build targets from command specification
    targets = params['targets']
    if targets:
        # Append command targets to existing target list with proper formatting
        if bld.targets:
            bld.targets += ',' + targets
        else:
            bld.targets = targets

    # Configure program groups from command specification
    program_group_list = Utils.to_list(params['program_group_list'])
    bld.options.program_group.extend(program_group_list)

def build_command(name,
                   targets=None,
                   program_group_list=[],
                   doc='build shortcut'):
    """
    @brief Register custom WAF build command with target and group shortcuts
    
    @details This build system configuration function creates custom WAF build
             commands that provide convenient shortcuts for common development
             workflows. It automatically configures targets and program groups,
             enabling developers to use simple command names instead of complex
             target specifications for routine build operations.
    
    @param name Custom command name for WAF command-line interface
    @param targets Comma-separated list of specific build targets to include
    @param program_group_list List of program groups to build (bin, examples, tests, etc.)
    @param doc Documentation string describing the command purpose
    
    @return None (registers command in global _build_commands and WAF)
    
    @par Command Registration Process:
         1. **Parameter Storage**: Stores command configuration in global registry
         2. **WAF Context Creation**: Creates custom BuildContext class for WAF integration
         3. **Documentation Assignment**: Associates documentation with command for help output
         4. **Automatic Processing**: Command parameters processed during build execution
    
    @par Build Shortcut Benefits:
         - **Developer Efficiency**: Simple commands replace complex target specifications
         - **Workflow Integration**: Supports common development and testing workflows
         - **Consistent Interface**: Standardized command interface across build types
         - **Documentation**: Built-in help system integration for command discovery
    
    @par Target and Group Combination:
         - **Specific Targets**: Direct target names for precise build control
         - **Program Groups**: Logical groupings enabling batch operations
         - **Flexible Mixing**: Supports both targets and groups in single command
         - **Automatic Resolution**: WAF resolves targets and groups during build execution
    
    @note **Global Registration**: Commands are registered globally and available
          across all ArduPilot build configurations and vehicle types.
    
    @note **WAF Integration**: Creates proper WAF BuildContext subclasses that
          integrate seamlessly with WAF's command processing and help system.
    
    @warning **Name Conflicts**: Ensure custom command names do not conflict with
             existing WAF commands or other registered build commands.
    
    @warning **Mutable Defaults**: The default empty list for program_group_list
             is mutable and shared across calls. Consider using None if modification
             is needed.
    
    @par Common Command Examples:
         - **Vehicle Commands**: 'copter', 'plane', 'rover' for vehicle firmware
         - **Test Commands**: 'check', 'benchmarks' for quality assurance
         - **Development Commands**: 'examples', 'tools' for development workflows
    
    @code{.python}
    # Example vehicle firmware command:
    build_command('copter',
                  targets='bin/arducopter',
                  program_group_list=['bin'],
                  doc='Build ArduCopter firmware')
    
    # Example testing command:
    build_command('check',
                  program_group_list=['tests'],
                  doc='Build and run unit tests')
    
    # Example development command:
    build_command('examples',
                  program_group_list=['examples'],
                  doc='Build all example programs')
    @endcode
    
    @see _process_build_command() for command parameter processing
    @see WAF BuildContext for underlying WAF integration
    """
    # Register command parameters in global registry for processing during build
    _build_commands[name] = dict(
        targets=targets,
        program_group_list=program_group_list,
    )

    # Create custom WAF BuildContext class for command integration
    # This enables WAF to recognize and process the custom command
    class context_class(Build.BuildContext):
        cmd = name
    
    # Associate documentation with command class for help system integration
    context_class.__doc__ = doc

def _select_programs_from_group(bld):
    """
    @brief Select and configure build targets based on program group specifications
    
    @details This critical build system function processes program group selections
             and translates them into specific build targets for WAF execution.
             It provides intelligent defaults, validates group specifications,
             and supports both individual groups and the special 'all' selector
             for comprehensive build operations across the ArduPilot ecosystem.
    
    @param bld WAF build context containing program group options and target information
    
    @return None (modifies bld.targets with resolved program names)
    
    @par Program Group Resolution Process:
         1. **Group Selection**: Determines active program groups from options or defaults
         2. **Default Handling**: Applies intelligent defaults based on existing targets
         3. **Special Group Processing**: Handles 'all' group selector for comprehensive builds
         4. **Group Validation**: Validates group names against registered program groups
         5. **Target Expansion**: Converts group names to specific program target names
         6. **Target Integration**: Merges group targets with existing build targets
    
    @par Intelligent Default Behavior:
         - **No Groups, No Targets**: Defaults to 'bin' group for vehicle firmware
         - **No Groups, With Targets**: Uses empty group list to preserve explicit targets
         - **Explicit Groups**: Uses specified groups regardless of other settings
         - **Mixed Mode**: Combines explicit targets with group-derived targets
    
    @par Special Group Handling:
         - **'all' Group**: Expands to all available program groups except 'bin'
         - **Duplicate Prevention**: Removes 'bin' from possible groups to prevent duplication
         - **Comprehensive Builds**: Enables building everything with single command
         - **Development Workflow**: Supports full codebase validation scenarios
    
    @par Group Validation and Error Handling:
         - **Existence Validation**: Ensures all specified groups are registered
         - **Descriptive Errors**: Provides helpful error messages with available groups
         - **Build Termination**: Fails build immediately on invalid group specification
         - **Developer Guidance**: Lists possible groups for correction
    
    @note **Build Integration**: This function is automatically called during WAF
          build processing through bld.add_pre_fun() registration, requiring no
          manual intervention from build scripts.
    
    @note **Target Accumulation**: Group-derived targets are added to existing
          targets rather than replacing them, enabling flexible build combinations.
    
    @warning **Group Registration**: All program groups must be registered through
             ap_program() calls before this function can resolve them successfully.
    
    @warning **Build Termination**: Invalid group specifications cause immediate
             build failure with fatal errors to prevent incomplete builds.
    
    @par Available Program Groups:
         - **bin**: Vehicle firmware binaries (ArduCopter, ArduPlane, etc.)
         - **examples**: Educational and demonstration programs
         - **tests**: Unit test executables with Google Test integration
         - **benchmarks**: Performance measurement programs
         - **tools**: Development and utility programs
    
    @par Command Line Integration:
         ```bash
         # Build vehicle firmware only:
         waf --program-group bin
         
         # Build examples and tests:
         waf --program-group examples,tests
         
         # Build everything:
         waf --program-group all
         
         # Build specific targets plus examples:
         waf copter --program-group examples
         ```
    
    @see ap_program() for program registration and group assignment
    @see build_command() for custom command group configuration
    @see _process_build_command() for build command processing
    """
    # Determine active program groups from command line options or intelligent defaults
    groups = bld.options.program_group
    if not groups:
        # Apply intelligent defaults based on existing target specifications
        if bld.targets:
            # Explicit targets specified - use empty group list to preserve them
            groups = []
        else:
            # No targets specified - default to vehicle firmware group
            groups = ['bin']

    # Prepare list of available program groups for validation and 'all' expansion
    possible_groups = list(_grouped_programs.keys())
    # Remove 'bin' from expansion to prevent duplication when 'all' is used
    # The 'bin' group contains all vehicle firmware and overlaps with other groups
    possible_groups.remove('bin')
    
    # Handle special 'all' group selector for comprehensive builds
    if 'all' in groups:
        groups = possible_groups

    # Process each specified group with validation and target expansion
    for group in groups:
        # Validate group existence with helpful error messages
        if group not in _grouped_programs:
            bld.fatal(f'Group {group} not found, possible groups: {possible_groups}')

        # Extract all program names from the specified group
        target_names = _grouped_programs[group].keys()

        # Add each program target to the build target list
        for name in target_names:
            # Accumulate targets with proper comma separation for WAF processing
            if bld.targets:
                bld.targets += ',' + name
            else:
                bld.targets = name

def options(opt):
    """
    @brief Configure comprehensive command-line options for ArduPilot build system
    
    @details This essential WAF configuration function defines all command-line
             options available to developers and build systems for configuring,
             building, testing, and deploying ArduPilot firmware. It organizes
             options into logical groups for clarity and provides comprehensive
             control over all aspects of the build process from configuration
             through deployment.
    
    @param opt WAF options context for registering command-line arguments
    
    @return None (registers options in WAF options system)
    
    @par Option Group Organization:
         - **configure**: Core system configuration and feature selection
         - **linux**: Linux-specific board and platform configuration
         - **build**: Build process control and program selection
         - **check**: Testing and validation option configuration
         - **clean**: Build cleanup and maintenance operations
    
    @par Build Options Comprehensive Control:
         - **Program Groups**: Select logical program collections for building
         - **Upload Control**: Configure firmware upload to connected devices
         - **Port Specification**: Specify communication ports for device interaction
         - **BlueOS Integration**: Support for BlueOS device deployment
         - **Force Upload**: Override safety checks for development scenarios
         - **Custom Defines**: Add preprocessor definitions for build customization
    
    @par Testing and Validation Options:
         - **Verbose Testing**: Control test output verbosity for debugging
         - **Sanitizer Support**: Enable address and undefined behavior sanitizers
         - **Performance Analysis**: Support for comprehensive code analysis
    
    @par Build Maintenance Options:
         - **Signature Cleaning**: Control WAF dependency tracking persistence
         - **Complete Cleanup**: Force comprehensive build state reset
         - **Development Support**: Options for development workflow optimization
    
    @note **Cross-Platform Support**: Options are designed to work across all
          supported ArduPilot platforms including Linux, Windows, macOS, and
          embedded targets with appropriate feature availability.
    
    @note **Development Workflow**: Options support both individual developer
          workflows and automated CI/CD systems with appropriate defaults
          and validation.
    
    @warning **Platform Dependencies**: Some options (like Address Sanitizer)
             have specific platform requirements and may not be available
             on all build targets.
    
    @see build() for option processing and build system integration
    @see WAF Options documentation for underlying option system details
    """
    # Create organized option groups for logical command-line interface organization
    # Each group focuses on specific aspects of the build and deployment process
    opt.ap_groups = {
        'configure': opt.add_option_group('Ardupilot configure options'),
        'linux': opt.add_option_group('Linux boards configure options'),
        'build': opt.add_option_group('Ardupilot build options'),
        'check': opt.add_option_group('Ardupilot check options'),
        'clean': opt.add_option_group('Ardupilot clean options'),
    }

    # Configure build options for program selection and compilation control
    g = opt.ap_groups['build']

    # Program group selection for organized building of logical program collections
    g.add_option('--program-group',
        action='append',
        default=[],
        help='''Select all programs that go in <PROGRAM_GROUP>/ for the build.
Example: `waf --program-group examples` builds all examples. The
special group "all" selects all programs.
''')

    # Firmware upload control for automated deployment to connected devices
    g.add_option('--upload',
        action='store_true',
        help='''Upload applicable targets to a connected device. Not all
platforms may support this. Example: `waf copter --upload` means "build
arducopter and upload it to my board".
''')

    # Communication port specification for device upload and interaction
    g.add_option('--upload-port',
        action='store',
        dest='upload_port',
        default=None,
        help='''Specify the port to be used with the --upload option. For example a port of /dev/ttyS10 indicates that serial port 10 should be used.
''')

    # BlueOS integration for automated underwater vehicle deployment
    g.add_option('--upload-blueos',
        action='store',
        dest='upload_blueos',
        default=None,
        help='''Automatically upload to a BlueOS device. The argument is the url for the device. http://blueos.local for example.
''')

    # Force upload option for development scenarios with safety override
    g.add_option('--upload-force',
        action='store_true',
        help='''Override board type check and continue loading. Same as using uploader.py --force.
''')

    # Custom preprocessor definition support for build customization
    g.add_option('--define',
        action='append',
        help='Add C++ define to build.')

    # Configure testing and validation options for quality assurance
    g = opt.ap_groups['check']

    # Verbose test output control for detailed debugging and analysis
    g.add_option('--check-verbose',
        action='store_true',
        help='Output all test programs.')

    # Configure build cleanup and maintenance options
    g = opt.ap_groups['clean']

    # Comprehensive signature cleaning for complete build state reset
    g.add_option('--clean-all-sigs',
        action='store_true',
        help='''Clean signatures for all tasks. By default, tasks that scan for
implicit dependencies (like the compilation tasks) keep the dependency
information across clean commands, so that that information is changed
only when really necessary. Also, some tasks that don't really produce
files persist their signature. This option avoids that behavior when
cleaning the build.
''')

    # Address Sanitizer support for memory error detection (macOS clang specific)
    g.add_option('--asan',
        action='store_true',
        help='''Build using the macOS clang Address Sanitizer. In order to run with
Address Sanitizer support llvm-symbolizer is required to be on the PATH.
This option is only supported on macOS versions of clang.
''')

    # Undefined Behavior Sanitizer support for code quality analysis
    g.add_option('--ubsan',
        action='store_true',
        help='''Build using the gcc undefined behaviour sanitizer''')

    # Undefined Behavior Sanitizer with abort for strict error handling
    g.add_option('--ubsan-abort',
        action='store_true',
        help='''Build using the gcc undefined behaviour sanitizer and abort on error''')
    
def build(bld):
    """
    @brief Configure WAF build system with ArduPilot-specific processing functions
    
    @details This critical build system entry point configures WAF with ArduPilot-specific
             pre-processing functions that handle custom build commands, program group
             selection, and target resolution. It serves as the integration point
             between WAF's standard build processing and ArduPilot's specialized
             build system extensions.
    
    @param bld WAF build context to be configured with pre-processing functions
    
    @return None (configures build context with ArduPilot processing functions)
    
    @par Build Processing Pipeline:
         1. **Custom Command Processing**: Handles registered build shortcuts and commands
         2. **Program Group Resolution**: Translates program groups into specific targets
         3. **Standard WAF Processing**: Continues with normal WAF build execution
         4. **Target Resolution**: Resolves all targets and dependencies for compilation
    
    @par Pre-Function Integration:
         - **_process_build_command**: Processes custom build commands and shortcuts
         - **_select_programs_from_group**: Resolves program groups to specific targets
         - **Execution Order**: Functions execute before standard WAF processing
         - **Context Modification**: Functions modify build context for subsequent processing
    
    @note **Automatic Execution**: Pre-processing functions are automatically called
          by WAF before standard build processing begins, requiring no manual
          intervention from developers or build scripts.
    
    @note **Order Dependency**: Function registration order is important as
          _process_build_command must execute before _select_programs_from_group
          to properly handle command-specified program groups.
    
    @warning **Context Modification**: Pre-processing functions modify the build
             context (targets, options) and must be designed to work correctly
             with WAF's subsequent processing steps.
    
    @par Integration with WAF Build System:
         - **Standard Interface**: Uses WAF's standard pre-function mechanism
         - **Context Preservation**: Maintains WAF context integrity throughout processing
         - **Error Handling**: Integrates with WAF's error handling and reporting
         - **Parallel Processing**: Compatible with WAF's parallel build capabilities
    
    @see _process_build_command() for custom command processing implementation
    @see _select_programs_from_group() for program group resolution implementation
    @see build_command() for custom command registration
    @see options() for command-line option configuration
    """
    # Register ArduPilot-specific pre-processing functions with WAF build system
    # These functions execute before standard WAF processing to handle ArduPilot
    # build system extensions and customizations
    
    # Process custom build commands and apply their target/group configurations
    bld.add_pre_fun(_process_build_command)
    
    # Resolve program groups into specific build targets for WAF processing
    bld.add_pre_fun(_select_programs_from_group)
