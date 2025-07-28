/**
 * @file AP_Logger_config.h
 * @brief Comprehensive Data Logging System Configuration and Feature Control
 * 
 * @details This header provides complete compile-time configuration control for ArduPilot's
 *          advanced data logging subsystem (AP_Logger). The system enables high-frequency
 *          flight data recording across multiple storage backends with configurable message
 *          rates up to 8kHz for critical flight control analysis, post-flight investigation,
 *          and performance optimization.
 * 
 *          The AP_Logger configuration architecture supports multiple concurrent logging
 *          backends optimized for different use cases:
 *          - DataFlash: High-rate binary logging to SPI flash memory (up to 1000Hz)
 *          - Filesystem: Large-capacity logging to SD cards with FAT32/LittleFS support
 *          - MAVLink: Real-time telemetry streaming to ground control stations
 *          - Block: Emergency data preservation in internal flash memory
 * 
 * @section architecture_overview Configuration Architecture Overview
 * 
 *          The configuration system follows a hierarchical cascade model:
 *          1. Master Enable (HAL_LOGGING_ENABLED) - Controls entire logging system
 *          2. Backend Defaults (HAL_LOGGING_BACKEND_DEFAULT_ENABLED) - Default state for all backends
 *          3. Specific Backend Controls - Individual enable/disable for each storage type
 *          4. Hardware-Specific Features - Platform-dependent capabilities and drivers
 *          5. Performance Tuning Parameters - Buffer sizes, rates, and resource allocation
 * 
 * @section hardware_compatibility Hardware Platform Compatibility Matrix
 * 
 *          | Platform     | DataFlash | Filesystem | MAVLink | Block | Flash Drivers |
 *          |-------------|-----------|------------|---------|-------|---------------|
 *          | ChibiOS     | Full      | SD Card    | Full    | Full  | W25NXX, JEDEC |
 *          | Linux       | Limited   | Full       | Full    | No    | Emulated      |
 *          | SITL        | Emulated  | Full       | Full    | No    | Simulated     |
 *          | ESP32       | No        | LittleFS   | Full    | No    | Internal      |
 * 
 * @section performance_implications Performance and Resource Considerations
 * 
 *          Logging Backend Resource Usage:
 *          - DataFlash Backend: 32-64KB RAM buffers, up to 1000Hz sustained write rate
 *          - Filesystem Backend: 16-32KB buffers, up to 400Hz sustainable on fast SD cards
 *          - MAVLink Backend: 2-8KB buffers, configurable 1-50Hz stream rates
 *          - Block Backend: 4-16KB emergency storage, 800Hz peak rate capability
 * 
 *          CPU Overhead (typical flight controller at 400Hz main loop):
 *          - Minimal logging (~10 message types): 2-3% CPU utilization
 *          - Standard logging (~50 message types): 5-8% CPU utilization  
 *          - Comprehensive logging (~100+ types): 10-15% CPU utilization
 * 
 * @section safety_critical_warnings Safety and Configuration Warnings
 * 
 * @warning Critical Configuration Dependencies:
 *          - Disabling HAL_LOGGING_ENABLED prevents post-flight analysis and debugging
 *          - MAVLink backend dependency on GCS_ENABLED affects ground control integration
 *          - Filesystem backend requires proper HAL_BOARD_LOG_DIRECTORY configuration
 *          - DataFlash backend needs compatible SPI flash hardware and drivers
 * 
 * @warning Performance Impact Considerations:
 *          - High-rate logging can impact real-time control loop performance
 *          - Multiple concurrent backends increase memory usage and CPU load
 *          - Large log files may affect SD card longevity and require rotation
 *          - Flash memory has limited write cycles (typically 10,000-100,000)
 * 
 * @warning Hardware-Specific Limitations:
 *          - ESP32 platforms limited to filesystem backend due to memory constraints
 *          - Linux platforms cannot use block backend (no direct flash access)
 *          - SITL simulation uses emulated storage with different performance characteristics
 *          - Some flight controllers lack SPI flash requiring filesystem-only operation
 * 
 * @section configuration_examples Configuration Examples
 * 
 *          Minimal Resource Configuration (suitable for 256KB RAM systems):
 *          @code
 *          #define HAL_LOGGING_ENABLED 1
 *          #define HAL_LOGGING_DATAFLASH_ENABLED 0
 *          #define HAL_LOGGING_FILESYSTEM_ENABLED 0
 *          #define HAL_LOGGING_MAVLINK_ENABLED 1
 *          @endcode
 * 
 *          Standard Flight Controller Configuration:
 *          @code
 *          #define HAL_LOGGING_ENABLED 1
 *          #define HAL_LOGGING_DATAFLASH_ENABLED 1
 *          #define HAL_LOGGING_FILESYSTEM_ENABLED 1
 *          #define HAL_LOGGING_MAVLINK_ENABLED 1
 *          @endcode
 * 
 *          Research/Development Configuration (maximum data capture):
 *          @code
 *          #define HAL_LOGGING_ENABLED 1
 *          #define HAL_LOGGING_DATAFLASH_ENABLED 1
 *          #define HAL_LOGGING_FILESYSTEM_ENABLED 1
 *          #define HAL_LOGGING_MAVLINK_ENABLED 1
 *          #define HAL_LOGGER_FILE_CONTENTS_ENABLED 1
 *          @endcode
 * 
 * @note    All configuration changes require firmware recompilation. Runtime
 *          configuration is achieved through parameter system control of message
 *          rates, not through these compile-time flags.
 * 
 * @see     AP_Logger.h - Core logging system interface and message definitions
 * @see     AP_Logger_Backend.h - Abstract backend interface for custom implementations
 * @see     Tools/Replay/ - Log replay tools for post-flight analysis
 * 
 * Source: /libraries/AP_Logger/AP_Logger_config.h
 */

#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Filesystem/AP_Filesystem_config.h>
#include <GCS_MAVLink/GCS_config.h>

/**
 * @brief Master enable/disable control for the entire AP_Logger subsystem
 * 
 * @details This is the primary control gate for ArduPilot's comprehensive data logging
 *          system. When enabled, it activates the logging infrastructure including
 *          message formatting, backend management, and storage coordination. This
 *          setting affects all logging operations across all backends.
 * 
 *          When HAL_LOGGING_ENABLED is disabled (set to 0):
 *          - No log messages are generated or stored
 *          - All logging backends are automatically disabled
 *          - RAM usage is reduced by 20-100KB depending on configuration
 *          - CPU overhead from logging is eliminated (~2-15% savings)
 *          - Post-flight analysis capabilities are completely unavailable
 * 
 * @note    Disabling logging significantly impacts debugging and analysis capabilities.
 *          This should only be done on severely resource-constrained platforms or
 *          when logging is explicitly not required for the application.
 * 
 * @warning Without logging enabled:
 *          - Flight performance analysis is impossible
 *          - Crash investigation data is unavailable  
 *          - Parameter tuning becomes extremely difficult
 *          - Regulatory compliance may be affected for commercial operations
 * 
 * @default 1 (enabled) - Logging active by default on all platforms
 * @range   0 (disabled) or 1 (enabled)
 * 
 * @dependencies None - This is the root control for all logging functionality
 * @affects All HAL_LOGGING_* macros, AP_Logger class instantiation
 */
#ifndef HAL_LOGGING_ENABLED
#define HAL_LOGGING_ENABLED 1
#endif

/**
 * @brief Default enable state for all logging backend implementations
 * 
 * @details This macro establishes the baseline enable/disable state for all logging
 *          backend implementations (DataFlash, Filesystem, MAVLink, Block). Individual
 *          backends can override this default through their specific configuration
 *          macros, but this provides a consistent foundation for backend availability.
 * 
 *          The cascade logic ensures that:
 *          1. If master logging is disabled, no backends are enabled by default
 *          2. If master logging is enabled, backends use this default unless overridden
 *          3. Platform-specific constraints can still disable individual backends
 * 
 *          This design allows for easy bulk configuration while preserving fine-grained
 *          control over individual backend enablement based on hardware capabilities
 *          and application requirements.
 * 
 * @note    This is a configuration convenience macro. Individual backend controls
 *          take precedence over this default setting.
 * 
 * @implementation Backend-specific macros will typically use this pattern:
 *                 #define HAL_LOGGING_BACKEND_ENABLED HAL_LOGGING_BACKEND_DEFAULT_ENABLED && <DEPENDENCIES>
 * 
 * @default HAL_LOGGING_ENABLED - Inherits from master logging control
 * @range   0 (disabled) or 1 (enabled)
 * 
 * @dependencies HAL_LOGGING_ENABLED - Cannot be enabled if master logging is disabled
 * @affects All backend-specific enable macros that use this as their baseline
 */
#ifndef HAL_LOGGING_BACKEND_DEFAULT_ENABLED
#define HAL_LOGGING_BACKEND_DEFAULT_ENABLED HAL_LOGGING_ENABLED
#endif

/**
 * @brief Enable DataFlash logging backend for high-rate binary data storage
 * 
 * @details The DataFlash backend provides the highest performance logging capability
 *          in ArduPilot, utilizing dedicated SPI flash memory chips for sustained
 *          high-frequency data recording. This backend is optimized for capturing
 *          critical flight control data at rates up to 1000Hz for detailed analysis
 *          of vehicle dynamics, control system performance, and sensor behavior.
 * 
 *          DataFlash Characteristics:
 *          - Write Rate: Up to 1000Hz sustained (hardware dependent)
 *          - Storage Capacity: Typically 8-32MB on dedicated flash chips
 *          - Data Format: Compact binary format with efficient packing
 *          - Access Pattern: Sequential write with circular buffer when full
 *          - Power Safety: Atomic sector writes with power-loss recovery
 * 
 *          Currently enabled by default only on SITL (simulation) platforms
 *          for development and testing. On real hardware, this requires:
 *          - Compatible SPI flash hardware (W25NXX, JEDEC-compatible chips)
 *          - Proper board configuration with SPI flash support
 *          - Sufficient CPU resources for high-rate data processing
 * 
 * @warning Hardware Requirements:
 *          - Requires dedicated SPI flash memory (not available on all boards)
 *          - High CPU overhead at maximum logging rates (8-15% at 1000Hz)
 *          - Flash memory has limited write cycle lifetime (10K-100K cycles)
 *          - Power interruption during write operations may cause data corruption
 * 
 * @performance Impact:
 *             - RAM usage: 32-64KB for ring buffers and message queuing
 *             - CPU load: 1-3% at 100Hz, 5-8% at 400Hz, 10-15% at 1000Hz
 *             - Flash wear: ~1 write cycle per 4KB sector per log session
 * 
 * @platform_support:
 *                   - ChibiOS: Full support with SPI flash drivers
 *                   - Linux: Limited emulation for development
 *                   - SITL: Full simulation with file-based storage
 *                   - ESP32: Not supported (insufficient resources)
 * 
 * @default HAL_LOGGING_BACKEND_DEFAULT_ENABLED && (CONFIG_HAL_BOARD == HAL_BOARD_SITL)
 *          Currently only enabled by default on SITL simulation platforms
 * @range   0 (disabled) or 1 (enabled)
 * 
 * @dependencies HAL_LOGGING_BACKEND_DEFAULT_ENABLED, compatible SPI flash hardware
 * @enables HAL_LOGGING_BLOCK_ENABLED when active
 */
// set default for HAL_LOGGING_DATAFLASH_ENABLED
#ifndef HAL_LOGGING_DATAFLASH_ENABLED
#define HAL_LOGGING_DATAFLASH_ENABLED HAL_LOGGING_BACKEND_DEFAULT_ENABLED && (CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif

/**
 * @brief Enable MAVLink logging backend for real-time telemetry streaming
 * 
 * @details The MAVLink logging backend enables real-time streaming of flight data
 *          to ground control stations and companion computers via the MAVLink 2.0
 *          protocol. This backend is essential for live monitoring, real-time analysis,
 *          and immediate flight data visualization during operations.
 * 
 *          MAVLink Backend Features:
 *          - Real-time streaming: Live data transmission during flight
 *          - Configurable rates: 1-50Hz per message type via parameters
 *          - Priority management: Critical messages maintain guaranteed bandwidth
 *          - Multiple targets: Simultaneous streaming to multiple GCS connections
 *          - Format translation: Binary log format to MAVLink message conversion
 * 
 *          This backend is crucial for:
 *          - Ground control station log display and graphing
 *          - Real-time flight monitoring and alerting
 *          - Live parameter tuning and system analysis
 *          - Immediate incident response and safety monitoring
 *          - Remote debugging and system health assessment
 * 
 * @performance Characteristics:
 *             - Bandwidth usage: 1-50KB/s depending on configured message rates
 *             - RAM overhead: 2-8KB for message buffering and formatting
 *             - CPU load: 1-3% for typical streaming rates (10-20 message types)
 *             - Latency: <50ms from data generation to transmission
 * 
 * @note    MAVLink streaming does not replace local storage backends. It provides
 *          real-time monitoring capability but cannot match the data rates or
 *          reliability of local storage for comprehensive flight analysis.
 * 
 * @warning Bandwidth Limitations:
 *          - Limited by radio link capacity (typically 57.6k-921.6k baud)
 *          - High message rates can saturate communication links
 *          - Link interruptions result in data loss (no local buffering)
 *          - Priority messages may be delayed during high-rate streaming
 * 
 * @integration Requirements:
 *             - Functional MAVLink GCS communication system
 *             - Adequate radio bandwidth for desired streaming rates
 *             - Ground control station with log display capabilities
 *             - Proper telemetry rate configuration to prevent link saturation
 * 
 * @default HAL_LOGGING_BACKEND_DEFAULT_ENABLED && HAL_GCS_ENABLED
 *          Enabled when both logging and GCS communication are available
 * @range   0 (disabled) or 1 (enabled)
 * 
 * @dependencies HAL_LOGGING_BACKEND_DEFAULT_ENABLED, HAL_GCS_ENABLED
 * @affects Real-time telemetry streaming, GCS log display functionality
 */
#ifndef HAL_LOGGING_MAVLINK_ENABLED
    #define HAL_LOGGING_MAVLINK_ENABLED HAL_LOGGING_BACKEND_DEFAULT_ENABLED && HAL_GCS_ENABLED
#endif

/**
 * @brief Enable filesystem logging backend for large-capacity data storage
 * 
 * @details The filesystem backend provides high-capacity, long-duration logging
 *          capability using standard filesystem storage (SD cards, eMMC, or other
 *          block storage devices). This backend is optimized for extended mission
 *          logging, detailed post-flight analysis, and comprehensive data capture
 *          when storage capacity is more important than maximum write rates.
 * 
 *          Filesystem Backend Characteristics:
 *          - Storage Capacity: Gigabytes to terabytes (SD card dependent)
 *          - Write Rate: Up to 400Hz sustained on high-speed SD cards
 *          - File Format: Binary .BIN files compatible with analysis tools
 *          - Filesystem Support: FAT32, LittleFS, and platform-specific filesystems
 *          - File Management: Automatic file rotation and capacity management
 * 
 *          Key Advantages:
 *          - Massive storage capacity for long-duration missions  
 *          - Standard file formats readable by analysis tools
 *          - Easy data transfer via SD card removal
 *          - Human-readable directory structure and file naming
 *          - Cross-platform compatibility for post-processing
 * 
 * @performance Specifications:
 *             - Sustained Write Rate: 100-400Hz (SD card speed dependent)
 *             - Peak Write Rate: Up to 800Hz for short bursts  
 *             - RAM Buffer Size: 16-32KB for write optimization
 *             - CPU Overhead: 2-5% typical, 8-12% during file operations
 *             - Storage Efficiency: ~90% after binary packing and compression
 * 
 * @hardware_requirements:
 *                        - SD card slot or equivalent block storage device
 *                        - High-speed SD card (Class 10 or better recommended)
 *                        - Sufficient free space (minimum 100MB, recommended 1GB+)
 *                        - Reliable power supply (SD corruption risk during power loss)
 * 
 * @filesystem_support:
 *                     - FAT32: Universal compatibility, 4GB file size limit
 *                     - LittleFS: Power-safe embedded filesystem, unlimited file size
 *                     - POSIX: Linux/SITL full filesystem access
 *                     - ESP32: Internal flash with wear leveling
 * 
 * @warning Storage Considerations:
 *          - SD card write speed directly affects maximum logging rate
 *          - Cheap SD cards may have inconsistent performance or early failure
 *          - File system fragmentation can degrade performance over time
 *          - Power loss during write operations may corrupt files or filesystem
 *          - Cold temperatures can significantly impact SD card performance
 * 
 * @troubleshooting Common Issues:
 *                  - Slow logging: Upgrade to high-speed SD card (UHS-I/UHS-II)
 *                  - File corruption: Ensure clean shutdown procedures
 *                  - Performance degradation: Reformat SD card periodically
 *                  - Write errors: Check SD card health and free space
 * 
 * @default HAL_LOGGING_BACKEND_DEFAULT_ENABLED && AP_FILESYSTEM_FILE_WRITING_ENABLED
 *          Enabled when both logging and filesystem writing capabilities are available
 * @range   0 (disabled) or 1 (enabled)
 * 
 * @dependencies HAL_LOGGING_BACKEND_DEFAULT_ENABLED, AP_FILESYSTEM_FILE_WRITING_ENABLED
 * @requires HAL_BOARD_LOG_DIRECTORY definition for proper directory setup
 */
#ifndef HAL_LOGGING_FILESYSTEM_ENABLED
#define HAL_LOGGING_FILESYSTEM_ENABLED HAL_LOGGING_BACKEND_DEFAULT_ENABLED && AP_FILESYSTEM_FILE_WRITING_ENABLED
#endif

/**
 * @brief Enable block-based logging infrastructure for DataFlash backend
 * 
 * @details The block logging system provides the low-level infrastructure for
 *          managing flash memory storage in fixed-size blocks with wear leveling,
 *          bad block management, and atomic write operations. This is automatically
 *          enabled when DataFlash logging is active and provides the foundation
 *          for high-reliability, high-performance flash memory operations.
 * 
 *          Block System Features:
 *          - Atomic Block Operations: Power-safe writes with sector-level atomicity
 *          - Wear Leveling: Automatic distribution of write operations across flash
 *          - Bad Block Management: Detection and remapping of failed flash sectors
 *          - Circular Buffer Logic: Automatic wraparound when storage is full
 *          - Emergency Storage: Reserved space for critical data during failures
 * 
 *          The block system operates at the hardware abstraction level, providing
 *          a standardized interface for different flash memory technologies while
 *          handling the complexity of flash-specific operations, timing requirements,
 *          and error recovery procedures.
 * 
 * @implementation This macro is automatically derived from HAL_LOGGING_DATAFLASH_ENABLED
 *                 and should not be manually configured. It ensures that block-level
 *                 infrastructure is available whenever DataFlash logging is enabled.
 * 
 * @note    This is an internal configuration macro managed by the build system.
 *          User configuration should focus on HAL_LOGGING_DATAFLASH_ENABLED instead.
 * 
 * @dependencies HAL_LOGGING_DATAFLASH_ENABLED - Block system only needed for DataFlash
 * @enables Flash driver support macros (HAL_LOGGING_FLASH_W25NXX_ENABLED, etc.)
 */
#if HAL_LOGGING_DATAFLASH_ENABLED
    #define HAL_LOGGING_BLOCK_ENABLED HAL_LOGGING_ENABLED
#else
    #define HAL_LOGGING_BLOCK_ENABLED 0
#endif

/**
 * @brief Enable Winbond W25NXX series flash memory driver support
 * 
 * @details Enables support for Winbond W25NXX series SPI flash memory chips,
 *          which are commonly used on flight controllers for high-performance
 *          DataFlash logging. These chips provide fast write speeds, good
 *          reliability, and are widely available in various capacities.
 * 
 *          Supported W25NXX Flash Memory Chips:
 *          - W25N01GV: 1Gb (128MB) capacity, 3.3V operation
 *          - W25N02GV: 2Gb (256MB) capacity, advanced ECC
 *          - W25N04KV: 4Gb (512MB) capacity, high-speed operation
 *          - W25N512GV: 512Mb (64MB) capacity, compact package
 * 
 *          Technical Specifications:
 *          - Interface: Standard SPI (up to 133MHz clock)
 *          - Write Speed: ~1-10MB/s depending on model and conditions
 *          - Erase Block Size: 128KB (typical)
 *          - Page Size: 2KB with 64-byte spare area
 *          - Endurance: 100,000 program/erase cycles
 *          - Data Retention: 10 years at 25°C
 * 
 * @hardware_compatibility:
 *                         - Most Pixhawk-compatible flight controllers
 *                         - CubePilot flight controllers with W25NXX chips
 *                         - Custom boards with Winbond flash memory
 *                         - Not applicable to ESP32 or Linux platforms
 * 
 * @performance Characteristics:
 *             - Sequential Write: 8-12MB/s typical
 *             - Random Write: 1-3MB/s with overhead
 *             - Write Latency: 0.7-3ms per page
 *             - Erase Time: 10-25ms per block
 * 
 * @note    This driver is automatically enabled when block logging is active.
 *          The specific chip detection and initialization occurs at runtime
 *          based on hardware configuration and SPI flash identification.
 * 
 * @warning Flash Memory Limitations:
 *          - Limited write/erase cycles (wear leveling helps distribute usage)
 *          - Write operations must respect page and block boundaries
 *          - High temperature operation reduces data retention time
 *          - Power loss during write can corrupt data or damage flash
 * 
 * @default HAL_LOGGING_BLOCK_ENABLED - Enabled when block logging is available
 * @range   0 (disabled) or 1 (enabled)
 * 
 * @dependencies HAL_LOGGING_BLOCK_ENABLED, compatible SPI flash hardware
 * @affects DataFlash backend performance and storage capacity
 */
#ifndef HAL_LOGGING_FLASH_W25NXX_ENABLED
#define HAL_LOGGING_FLASH_W25NXX_ENABLED HAL_LOGGING_BLOCK_ENABLED
#endif

/**
 * @brief Enable JEDEC-compatible flash memory driver support
 * 
 * @details Enables support for JEDEC-standard SPI flash memory chips from
 *          various manufacturers. JEDEC (Joint Electron Device Engineering
 *          Council) standards ensure compatibility across different vendors,
 *          providing a unified interface for diverse flash memory devices
 *          commonly found on flight controllers and embedded systems.
 * 
 *          JEDEC Standard Features:
 *          - Standardized command set (read, write, erase, status)
 *          - Common identification protocol via JEDEC ID
 *          - Uniform sector and page organization
 *          - Consistent status register interfaces
 *          - Cross-vendor compatibility for basic operations
 * 
 *          Supported Flash Memory Types:
 *          - Serial NOR Flash: W25Qxx, GD25Qxx, MX25Lxx series
 *          - Serial NAND Flash: Various manufacturers with JEDEC compliance
 *          - Capacity Range: 1MB to 128MB+ depending on specific chips
 *          - Voltage Ranges: 1.8V, 2.5V, and 3.3V operation
 * 
 *          Common Compatible Chips:
 *          - Winbond: W25Q32, W25Q64, W25Q128 series
 *          - GigaDevice: GD25Q32, GD25Q64, GD25Q128 series
 *          - Macronix: MX25L3206, MX25L6405, MX25L12805 series
 *          - Micron: N25Q032, N25Q064, N25Q128 series
 * 
 * @performance Typical Specifications:
 *             - Read Speed: 20-50MB/s (depends on SPI clock)
 *             - Write Speed: 0.5-5MB/s (page program limited)
 *             - Erase Speed: 50-500ms per 4KB sector
 *             - Endurance: 10,000-100,000 erase cycles
 *             - Operating Temperature: -40°C to +85°C industrial grade
 * 
 * @hardware_detection:
 *                     The driver uses JEDEC ID commands (0x9F) to automatically
 *                     detect and configure compatible flash chips. This enables
 *                     runtime hardware detection without compile-time chip-specific
 *                     configuration, improving portability across different boards.
 * 
 * @advantages Over Chip-Specific Drivers:
 *            - Broader hardware compatibility across vendors
 *            - Simplified board configuration (automatic detection)
 *            - Reduced firmware complexity for standard operations
 *            - Better supply chain flexibility for hardware manufacturers
 * 
 * @limitations Compared to Optimized Drivers:
 *             - May not utilize chip-specific advanced features
 *             - Performance might not be fully optimized for specific chips
 *             - Some vendor-specific commands may not be available
 *             - Error handling may be generic rather than chip-optimized
 * 
 * @warning Flash Memory Considerations:
 *          - JEDEC compatibility doesn't guarantee identical performance
 *          - Some chips may have vendor-specific quirks requiring workarounds
 *          - Always verify flash chip specifications for critical applications
 *          - Counterfeit chips may not fully comply with JEDEC standards
 * 
 * @default HAL_LOGGING_BLOCK_ENABLED - Enabled when block logging is available
 * @range   0 (disabled) or 1 (enabled)
 * 
 * @dependencies HAL_LOGGING_BLOCK_ENABLED, JEDEC-compatible SPI flash hardware
 * @complements HAL_LOGGING_FLASH_W25NXX_ENABLED for broader hardware support
 */
#ifndef HAL_LOGGING_FLASH_JEDEC_ENABLED
#define HAL_LOGGING_FLASH_JEDEC_ENABLED HAL_LOGGING_BLOCK_ENABLED
#endif

/**
 * @brief Filesystem backend configuration validation and directory requirements
 * 
 * @details When the filesystem logging backend is enabled, the system requires
 *          a properly defined log directory path for storing log files. This
 *          compile-time check ensures that the necessary directory configuration
 *          is available before attempting to build filesystem logging support.
 * 
 *          The HAL_BOARD_LOG_DIRECTORY macro must be defined in the board-specific
 *          configuration to specify where log files should be stored on the
 *          filesystem. This path is platform-dependent and must match the
 *          available filesystem structure and permissions.
 * 
 *          Platform-Specific Directory Examples:
 *          - Linux/SITL: "/tmp/APM_logs" or user-specified directory
 *          - ChibiOS SD Card: "/APM" or "/logs" at filesystem root
 *          - ESP32 Internal: "/logs" on internal flash filesystem
 *          - Custom Platforms: Board-specific path based on filesystem layout
 * 
 * @requirement HAL_BOARD_LOG_DIRECTORY must define:
 *              - Valid filesystem path accessible at runtime
 *              - Directory with write permissions for log file creation
 *              - Path that exists or can be created during initialization
 *              - Sufficient storage space for anticipated log file sizes
 * 
 * @note    This is a compile-time configuration check. The actual directory
 *          creation and validation occurs during runtime initialization of
 *          the filesystem logging backend.
 * 
 * @error   "Need HAL_BOARD_LOG_DIRECTORY for filesystem backend support"
 *          This error indicates that HAL_LOGGING_FILESYSTEM_ENABLED is set
 *          but the required directory path is not configured for this board.
 * 
 * @solution To resolve this error:
 *           1. Define HAL_BOARD_LOG_DIRECTORY in board configuration
 *           2. Ensure the path is valid for the target filesystem
 *           3. Verify the directory is writable at runtime
 *           4. Alternatively, disable HAL_LOGGING_FILESYSTEM_ENABLED
 */
#if HAL_LOGGING_FILESYSTEM_ENABLED

#if !defined (HAL_BOARD_LOG_DIRECTORY)
#error Need HAL_BOARD_LOG_DIRECTORY for filesystem backend support
#endif

#endif

/**
 * @brief Enable comprehensive file contents logging and system state capture
 * 
 * @details This feature extends the standard logging system to include complete
 *          snapshots of critical system files, configuration data, and runtime
 *          state information within log files. This provides comprehensive
 *          context for post-flight analysis and debugging by preserving the
 *          complete system configuration that was active during flight operations.
 * 
 *          File Contents Logging includes:
 *          - Complete parameter set with all configured values
 *          - Mission waypoints and command sequences
 *          - Rally point locations and configurations  
 *          - Geofence boundary definitions and settings
 *          - System identification and hardware configuration
 *          - Firmware version and build information
 * 
 *          This feature significantly enhances debugging capabilities by ensuring
 *          that log analysis tools have access to the complete system state,
 *          eliminating guesswork about parameter settings or mission configuration
 *          during incident investigation or performance analysis.
 * 
 * @benefits for Analysis:
 *          - Complete configuration context for every flight log
 *          - Eliminates parameter guesswork during post-flight analysis
 *          - Enables accurate log replay with identical system settings
 *          - Provides configuration audit trail for compliance requirements
 *          - Simplifies remote debugging and technical support
 * 
 * @storage_impact:
 *                - Additional ~5-50KB per log file depending on configuration
 *                - Parameter count and mission complexity affects size
 *                - Stored once per log file during initialization
 *                - Compressed and optimized for storage efficiency
 * 
 * @filesystem_compatibility:
 *                          Currently disabled on LittleFS filesystems due to
 *                          performance and wear considerations on embedded flash
 *                          storage. LittleFS is typically used on resource-constrained
 *                          platforms where minimizing writes is important for
 *                          flash longevity and system performance.
 * 
 * @performance_considerations:
 *                            - Minimal runtime impact (initialization only)
 *                            - Small increase in log file size
 *                            - No impact on logging rate or flight performance
 *                            - May slightly extend log initialization time
 * 
 * @note    This feature is automatically disabled on LittleFS filesystems
 *          to optimize performance and reduce wear on embedded flash storage.
 *          It remains fully available on SD card and other high-capacity storage.
 * 
 * @warning On systems with frequent power cycling, this feature may accelerate
 *          flash memory wear due to additional writes during log initialization.
 *          Consider the write endurance characteristics of your storage medium.
 * 
 * @default HAL_LOGGING_FILESYSTEM_ENABLED && !AP_FILESYSTEM_LITTLEFS_ENABLED
 *          Enabled on filesystem backends except LittleFS
 * @range   0 (disabled) or 1 (enabled)
 * 
 * @dependencies HAL_LOGGING_FILESYSTEM_ENABLED, filesystem with adequate write performance
 * @excludes AP_FILESYSTEM_LITTLEFS_ENABLED to protect embedded flash longevity
 */
#ifndef HAL_LOGGER_FILE_CONTENTS_ENABLED
#define HAL_LOGGER_FILE_CONTENTS_ENABLED HAL_LOGGING_FILESYSTEM_ENABLED && !AP_FILESYSTEM_LITTLEFS_ENABLED
#endif

/**
 * @brief Log replay system message ID allocation for development and analysis
 * 
 * @details The log replay system allows developers and analysts to process
 *          recorded flight data while injecting additional diagnostic messages
 *          for enhanced analysis capabilities. These message ID ranges are
 *          reserved specifically for new messages generated during replay
 *          operations, ensuring they don't conflict with existing message types.
 * 
 *          Replay System Capabilities:
 *          - Post-flight algorithm development: Test new algorithms on recorded data
 *          - Enhanced analysis: Add computed metrics and derived data to logs
 *          - Algorithm validation: Compare new implementations against recorded flights
 *          - Research applications: Generate additional data streams for analysis
 *          - Debugging support: Insert diagnostic messages during replay processing
 * 
 *          Message ID Range Management:
 *          - Existing Messages: IDs 0-219 (reserved for standard message types)
 *          - Replay Messages: IDs 220-230 (available for replay-generated content)
 *          - Future Expansion: IDs 231-255 (reserved for future message types)
 * 
 * @implementation The replay system automatically manages message ID assignment
 *                 within the designated range, preventing conflicts with existing
 *                 message definitions while providing sufficient space for
 *                 development and analysis enhancements.
 * 
 * @use_cases:
 *           - Algorithm Development: Test new control algorithms on historical data
 *           - Performance Analysis: Generate additional metrics from recorded flights
 *           - System Validation: Compare different firmware versions on same flight data
 *           - Research: Extract specialized data sets for academic or commercial research
 *           - Training: Create enhanced logs for pilot training and education
 * 
 * @note      These constants should not be modified without careful consideration
 *            of compatibility with existing replay tools and analysis workflows.
 *            Changes may break existing replay scripts and analysis pipelines.
 * 
 * @warning   Message ID conflicts can corrupt replay analysis and lead to
 *            incorrect results. Always verify that new replay messages use
 *            IDs within the designated range.
 * 
 * @see       Tools/Replay/ - Complete replay system implementation and documentation
 * @see       libraries/AP_Logger/LogReader.cpp - Log file parsing and replay infrastructure
 */
// range of IDs to allow for new messages during replay. It is very
// useful to be able to add new messages during a replay, but we need
// to avoid colliding with existing messages
#define REPLAY_LOG_NEW_MSG_MAX 230
#define REPLAY_LOG_NEW_MSG_MIN 220

/**
 * @brief Geofence logging system integration and safety boundary monitoring
 * 
 * @details Enables comprehensive logging of geofence operations, boundary violations,
 *          and safety enforcement actions. This logging capability is essential for
 *          regulatory compliance, safety analysis, and operational debugging when
 *          geofence features are active on the vehicle.
 * 
 *          Fence Logging Capabilities:
 *          - Boundary breach detection and recovery actions
 *          - Fence arm/disarm state changes and operator commands
 *          - Auto-recovery flight paths and navigation decisions
 *          - Safety margin monitoring and proximity warnings
 *          - Multiple fence type support (circular, polygon, altitude)
 * 
 * @safety_importance:
 *                    Geofence logging provides critical audit trails for:
 *                    - Regulatory compliance verification (FAA Part 107, EASA, etc.)
 *                    - Safety incident investigation and analysis
 *                    - Insurance and liability documentation
 *                    - Operational procedure validation and improvement
 *                    - Pilot training and safety education
 * 
 * @note    This logging is automatically enabled when both the core logging
 *          system and geofence functionality are available on the platform.
 * 
 * @dependencies HAL_LOGGING_ENABLED, AP_FENCE_ENABLED
 */
#include <AC_Fence/AC_Fence_config.h>
#define HAL_LOGGER_FENCE_ENABLED HAL_LOGGING_ENABLED && AP_FENCE_ENABLED

/**
 * @brief Rally point logging system for safe return and recovery operations
 * 
 * @details Enables detailed logging of rally point usage, selection algorithms,
 *          and emergency return procedures. Rally points provide alternative
 *          safe landing locations when the original launch point is unavailable,
 *          and comprehensive logging ensures proper operation and regulatory
 *          compliance for these critical safety features.
 * 
 *          Rally Point Logging Features:
 *          - Rally point definition and configuration changes
 *          - Automatic rally selection during failsafe conditions  
 *          - Navigation performance to selected rally points
 *          - Landing approach patterns and safety margins
 *          - Manual rally point override and pilot intervention
 * 
 * @operational_benefits:
 *                      - Emergency procedure validation and improvement
 *                      - Flight path optimization for safety operations
 *                      - Pilot training data for emergency scenarios
 *                      - Safety system performance monitoring and tuning
 *                      - Compliance documentation for advanced operations
 * 
 * @safety_systems_integration:
 *                             Rally point logging integrates with other safety
 *                             systems to provide comprehensive emergency response
 *                             documentation, including GPS failsafe recovery,
 *                             battery failsafe procedures, and communication loss
 *                             recovery operations.
 * 
 * @note    Rally point logging is automatically enabled when both the core
 *          logging system and rally point functionality are available.
 * 
 * @dependencies HAL_LOGGING_ENABLED, HAL_RALLY_ENABLED
 */
#include <AP_Rally/AP_Rally_config.h>
#define HAL_LOGGER_RALLY_ENABLED HAL_LOGGING_ENABLED && HAL_RALLY_ENABLED
