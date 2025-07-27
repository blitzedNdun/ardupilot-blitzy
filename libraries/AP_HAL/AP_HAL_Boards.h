/**
 * @file AP_HAL_Boards.h
 * @brief Hardware Abstraction Layer board enumeration and configuration system
 * 
 * @details This header defines the comprehensive board identification, feature
 *          configuration, and capability enumeration system for ArduPilot's
 *          Hardware Abstraction Layer (HAL). It provides compile-time board
 *          selection, platform-specific feature enabling, and resource constraint
 *          definitions that enable ArduPilot to operate across diverse hardware
 *          platforms from embedded microcontrollers to full Linux systems.
 * 
 *          The system supports multiple hardware architectures including:
 *          - ChibiOS/RT on ARM Cortex-M processors (STM32F4/F7/H7)
 *          - Linux on ARM/x86 platforms (BeagleBone, Raspberry Pi, etc.)
 *          - ESP32 microcontroller systems
 *          - SITL (Software In The Loop) simulation environments
 *          - QURT real-time operating system (Qualcomm Snapdragon)
 * 
 * @note    This file uses C preprocessor macros extensively to enable conditional
 *          compilation based on target hardware capabilities. All definitions are
 *          designed to be evaluated at compile-time for optimal performance.
 * 
 * @warning Modifying board definitions can affect system stability and functionality.
 *          Changes must be validated across all supported vehicle types and flight
 *          control modes. Incorrect board configuration may result in hardware
 *          damage or flight safety issues.
 * 
 * @see     AP_HAL/board/ - Platform-specific board configuration headers
 * @see     HAL backends in libraries/AP_HAL_*/
 * 
 * Source: /libraries/AP_HAL/AP_HAL_Boards.h
 */
#pragma once

/**
 * @brief Hardware Abstraction Layer board type enumeration
 * @details These macros define the primary board categories supported by ArduPilot.
 *          Each board type represents a different hardware architecture or operating
 *          system environment, enabling platform-specific code compilation and
 *          feature selection.
 * 
 * @note Board selection is typically configured via CONFIG_HAL_BOARD during the
 *       build process using the waf build system.
 */

// @LoggerEnum: HAL_BOARD

/**
 * @brief Software In The Loop simulation environment
 * @details Provides complete ArduPilot simulation on desktop computers for
 *          development, testing, and training. Supports physics simulation,
 *          sensor modeling, and ground control station integration.
 * 
 * Supported platforms: Linux x86/x64, Windows, macOS
 * CPU requirements: GHz-class processor with floating-point unit
 * Memory requirements: Megabytes of available system RAM
 */
#define HAL_BOARD_SITL     3

// #define HAL_BOARD_SMACCM   4  // unused - Legacy SMACCM/High Assurance project
// #define HAL_BOARD_PX4      5  // unused - Legacy PX4 NuttX support (replaced by ChibiOS)

/**
 * @brief Linux-based flight controllers and companion computers
 * @details Native Linux implementation supporting ARM and x86 architectures.
 *          Provides full POSIX compatibility, file system access, and network
 *          connectivity for advanced autonomous vehicle applications.
 * 
 * Supported platforms: BeagleBone, Raspberry Pi, Intel Edison, custom Linux boards
 * CPU requirements: ARM Cortex-A series or x86 with FPU
 * Memory requirements: Minimum 64MB RAM, recommended 256MB+
 */
#define HAL_BOARD_LINUX    7

// #define HAL_BOARD_VRBRAIN  8  // unused - Legacy VRBrain autopilot support

/**
 * @brief ChibiOS Real-Time Operating System implementation
 * @details Primary embedded platform for dedicated flight controllers using
 *          ARM Cortex-M microcontrollers. Provides hard real-time guarantees,
 *          deterministic execution, and optimized resource utilization.
 * 
 * Supported platforms: STM32F4/F7/H7 flight controllers (Pixhawk, CubePilot, etc.)
 * CPU requirements: ARM Cortex-M4F/M7 with FPU, 168-480MHz
 * Memory requirements: 256KB-2MB RAM, 1-8MB Flash
 */
#define HAL_BOARD_CHIBIOS  10

// #define HAL_BOARD_F4LIGHT  11 // reserved - Legacy F4Light project support

/**
 * @brief ESP32 microcontroller platform
 * @details Espressif ESP32 dual-core microcontroller with integrated WiFi
 *          and Bluetooth. Suitable for lightweight autonomous applications,
 *          sensor nodes, and IoT integration.
 * 
 * Supported platforms: ESP32, ESP32-S3 development boards and custom designs
 * CPU requirements: Dual-core Tensilica LX6/LX7, 160-240MHz
 * Memory requirements: 320KB-520KB RAM, 4MB+ Flash
 */
#define HAL_BOARD_ESP32	   12

/**
 * @brief Qualcomm QURT real-time operating system
 * @details Qualcomm User Space Real-Time kernel for Snapdragon Flight
 *          platforms. Provides real-time capabilities on application processors
 *          with integrated compute acceleration.
 * 
 * Supported platforms: Qualcomm Snapdragon Flight, custom QURT systems
 * CPU requirements: Qualcomm Hexagon DSP + ARM Cortex-A series
 * Memory requirements: System-dependent, typically 1GB+
 */
#define HAL_BOARD_QURT     13

/**
 * @brief Empty/minimal board configuration for testing
 * @details Minimal board implementation for build system testing and
 *          template development. Provides basic HAL interface without
 *          hardware-specific functionality.
 * 
 * @warning Not suitable for actual flight operations - testing only
 */
#define HAL_BOARD_EMPTY    99

// @LoggerEnumEnd

/**
 * @brief Board subtype enumeration for platform-specific variants
 * @details Board subtypes provide fine-grained hardware variant identification
 *          within each major board category. This enables hardware-specific
 *          optimizations, driver selection, and feature configuration without
 *          requiring separate board definitions.
 * 
 * @details Subtype ranges are allocated as follows:
 *          - -1: Default/generic subtype (no specific variant)
 *          - 1000-1999: Linux platform variants
 *          - 5000-5999: ChibiOS platform variants  
 *          - 6000-6999: ESP32 platform variants
 *          - Other ranges reserved for future expansion
 * 
 * @note Subtypes should only be defined when hardware-specific code differences
 *       are required. Most boards should use the generic subtype to minimize
 *       code complexity and maintenance overhead.
 * 
 * @warning Adding new subtypes requires careful consideration of the impact on
 *          existing code and build configurations. Unnecessary subtypes increase
 *          code complexity without providing functional benefits.
 */

// @LoggerEnum: HAL_BOARD_SUBTYPE

/**
 * @brief Default board subtype for generic implementations
 * @details Used when no hardware-specific variations are required.
 *          Most board implementations should use this default value.
 */
#define HAL_BOARD_SUBTYPE_NONE -1

/**
 * @brief Linux platform board subtypes (range: 1000-1999)
 * @details Linux board subtypes identify specific hardware variants within
 *          the Linux ecosystem. Each subtype may have unique GPIO assignments,
 *          sensor configurations, or hardware interface requirements.
 * 
 * @note Linux subtypes are primarily used for embedded Linux flight controllers
 *       and companion computer systems where hardware-specific driver
 *       initialization is required.
 */

/** @brief Generic Linux implementation without hardware-specific features */
#define HAL_BOARD_SUBTYPE_LINUX_NONE       1000

/** @brief Erle Robotics Erle-Board Linux autopilot platform */
#define HAL_BOARD_SUBTYPE_LINUX_ERLEBOARD  1001

/** @brief Intel Edison based PXF autopilot shield */
#define HAL_BOARD_SUBTYPE_LINUX_PXF        1002

/** @brief Emlid Navio+ Raspberry Pi shield (first generation) */
#define HAL_BOARD_SUBTYPE_LINUX_NAVIO      1003

/** @brief Xilinx Zynq-7000 SoC based autopilot systems */
#define HAL_BOARD_SUBTYPE_LINUX_ZYNQ       1004

/** @brief BeagleBone-based Mini autopilot cape */
#define HAL_BOARD_SUBTYPE_LINUX_BBBMINI    1005

/** @brief Parrot Bebop drone integrated autopilot */
#define HAL_BOARD_SUBTYPE_LINUX_BEBOP      1006

/** @brief Erle Robotics Erle-Brain 2 Linux autopilot */
#define HAL_BOARD_SUBTYPE_LINUX_ERLEBRAIN2 1009

/** @brief Blue Robotics BeagleBoard-based underwater autopilot */
#define HAL_BOARD_SUBTYPE_LINUX_BH         1010

/** @brief Intel Edison based PXFmini compact autopilot */
#define HAL_BOARD_SUBTYPE_LINUX_PXFMINI    1012

/** @brief Emlid Navio2 Raspberry Pi shield (second generation) */
#define HAL_BOARD_SUBTYPE_LINUX_NAVIO2     1013

/** @brief Parrot Disco fixed-wing drone integrated autopilot */
#define HAL_BOARD_SUBTYPE_LINUX_DISCO      1014

/** @brief Intel Aero Ready-to-Fly drone computer */
#define HAL_BOARD_SUBTYPE_LINUX_AERO       1015

/** @brief Dark autopilot Linux-based flight controller */
#define HAL_BOARD_SUBTYPE_LINUX_DARK       1016

/** @brief Blue Robotics underwater vehicle controller */
#define HAL_BOARD_SUBTYPE_LINUX_BLUE       1018

/** @brief Open Source Car Project OC-PoC Zynq implementation */
#define HAL_BOARD_SUBTYPE_LINUX_OCPOC_ZYNQ 1019

/** @brief Edge Linux autopilot platform */
#define HAL_BOARD_SUBTYPE_LINUX_EDGE       1020

/** @brief RST Zynq-based autopilot implementation */
#define HAL_BOARD_SUBTYPE_LINUX_RST_ZYNQ   1021

/** @brief PocketPilot compact Linux autopilot */
#define HAL_BOARD_SUBTYPE_LINUX_POCKET     1022

/** @brief Navigator Linux-based autopilot system */
#define HAL_BOARD_SUBTYPE_LINUX_NAVIGATOR  1023

/** @brief VNAV Linux autopilot implementation */
#define HAL_BOARD_SUBTYPE_LINUX_VNAV       1024

/** @brief OBAL V1 Linux autopilot platform */
#define HAL_BOARD_SUBTYPE_LINUX_OBAL_V1    1025

/** @brief Canzero Linux-based autopilot system */
#define HAL_BOARD_SUBTYPE_LINUX_CANZERO    1026

/** @brief PilotPi Raspberry Pi based autopilot */
#define HAL_BOARD_SUBTYPE_LINUX_PILOTPI    1027

/** @brief PocketPilot 2 second-generation compact autopilot */
#define HAL_BOARD_SUBTYPE_LINUX_POCKET2    1028
/**
 * @brief ChibiOS platform board subtypes (range: 5000-5999)
 * @details ChibiOS subtypes identify specific flight controller hardware
 *          variants that require different initialization sequences, GPIO
 *          configurations, or hardware feature sets. This is the primary
 *          platform for dedicated flight controllers.
 * 
 * @warning Do not add more subtypes unless they are absolutely necessary.
 *          Most ChibiOS boards should use the generic subtype to minimize
 *          code complexity and maintenance overhead. Subtypes should only
 *          be defined when hardware-specific #ifdef'd code is required
 *          to change behavior.
 * 
 * @note The majority of flight controllers can be supported through board
 *       configuration files (hwdef.dat) without requiring separate subtypes.
 *       Only add subtypes when runtime hardware detection or conditional
 *       compilation is essential.
 */

// #define HAL_BOARD_SUBTYPE_CHIBIOS_SKYVIPER_F412	5000  // unused - Legacy Skyviper support

/**
 * @brief Pixhawk FMUv3 flight controller hardware
 * @details First-generation Pixhawk flight controller based on STM32F427
 *          microcontroller. Requires specific GPIO and sensor initialization.
 */
#define HAL_BOARD_SUBTYPE_CHIBIOS_FMUV3         5001

// #define HAL_BOARD_SUBTYPE_CHIBIOS_FMUV4         5002  // unused - FMUv4 integrated into generic

/**
 * @brief Generic ChibiOS flight controller implementation
 * @details Default subtype for most ChibiOS-based flight controllers.
 *          Supports hardware configuration through board definition files
 *          without requiring compile-time conditional code.
 * 
 * @note This should be used for all new flight controller designs unless
 *       specific hardware-dependent code compilation is required.
 */
#define HAL_BOARD_SUBTYPE_CHIBIOS_GENERIC       5009

/**
 * @brief Pixhawk FMUv5 flight controller hardware  
 * @details Advanced Pixhawk flight controller based on STM32F765
 *          microcontroller. Features enhanced processing power, more
 *          I/O interfaces, and improved sensor integration.
 */
#define HAL_BOARD_SUBTYPE_CHIBIOS_FMUV5         5013

// Legacy VRBrain subtypes (unused - maintained for compatibility)
// #define HAL_BOARD_SUBTYPE_CHIBIOS_VRBRAIN_V51   5016  // VRBrain 5.1
// #define HAL_BOARD_SUBTYPE_CHIBIOS_VRBRAIN_V52   5017  // VRBrain 5.2  
// #define HAL_BOARD_SUBTYPE_CHIBIOS_VRUBRAIN_V51  5018  // VRUBrain 5.1
// #define HAL_BOARD_SUBTYPE_CHIBIOS_VRCORE_V10    5019  // VRCore 1.0
// #define HAL_BOARD_SUBTYPE_CHIBIOS_VRBRAIN_V54   5020  // VRBrain 5.4

/**
 * @brief ESP32 platform board subtypes (range: 6000-6999)
 * @details ESP32 subtypes support various development boards and custom
 *          hardware designs based on Espressif ESP32 microcontrollers.
 *          These provide integrated WiFi/Bluetooth connectivity for IoT
 *          and telemetry applications.
 * 
 * @note ESP32 boards typically have limited processing power and memory
 *       compared to ARM Cortex-M7 flight controllers, making them suitable
 *       for specific applications like sensor nodes or lightweight autopilots.
 */

/** @brief Generic ESP32 DIY development board configuration */
#define HAL_BOARD_SUBTYPE_ESP32_DIY             6001

/** @brief ESP32 Icarus project board design */
#define HAL_BOARD_SUBTYPE_ESP32_ICARUS          6002

/** @brief ESP32 Buzz project board configuration */  
#define HAL_BOARD_SUBTYPE_ESP32_BUZZ            6003

/** @brief Empty ESP32 configuration for testing and development */
#define HAL_BOARD_SUBTYPE_ESP32_EMPTY           6004

/** @brief ESP32 Tomte76 project board design */
#define HAL_BOARD_SUBTYPE_ESP32_TOMTE76         6005

/** @brief ESP32 Nick project custom board configuration */
#define HAL_BOARD_SUBTYPE_ESP32_NICK            6006

/** @brief ESP32-S3 development kit board configuration */
#define HAL_BOARD_SUBTYPE_ESP32_S3DEVKIT        6007

/** @brief Empty ESP32-S3 configuration for development */
#define HAL_BOARD_SUBTYPE_ESP32_S3EMPTY         6008

/** @brief ESP32-S3 M5StampFly compact flight controller */
#define HAL_BOARD_SUBTYPE_ESP32_S3M5STAMPFLY    6009

/** @brief ESP32 IMU Module Version 1.1 sensor board */
#define HAL_BOARD_SUBTYPE_ESP32_IMU_MODULE_V11  6010
// @LoggerEnumEnd

/**
 * @brief Inertial Measurement Unit (IMU) sensor driver type enumeration
 * @details These macros define the supported IMU sensor types and their
 *          communication interfaces. IMU sensors provide critical attitude
 *          and motion sensing for flight control algorithms.
 * 
 * @note The driver type selection affects sensor polling rates, noise
 *       characteristics, and calibration procedures. Each sensor type
 *       has specific performance characteristics and mounting requirements.
 * 
 * @see libraries/AP_InertialSensor/ for driver implementations
 */

/** @brief No IMU sensor configured (testing/simulation only) */
#define HAL_INS_NONE         0

/** @brief InvenSense MPU-60X0 series IMU via SPI interface (up to 8kHz sampling) */
#define HAL_INS_MPU60XX_SPI  2

/** @brief InvenSense MPU-60X0 series IMU via I2C interface (up to 1kHz sampling) */
#define HAL_INS_MPU60XX_I2C  3

#define HAL_INS_HIL_UNUSED   4  // unused - Legacy Hardware-In-Loop simulation support

/** @brief VRBrain integrated IMU sensor configuration */
#define HAL_INS_VRBRAIN      8

/** @brief InvenSense MPU-9250 nine-axis IMU via SPI interface */
#define HAL_INS_MPU9250_SPI  9

/** @brief InvenSense MPU-9250 nine-axis IMU via I2C interface */  
#define HAL_INS_MPU9250_I2C 13

/** @brief InvenSense MPU-6500 six-axis IMU sensor */
#define HAL_INS_MPU6500     19

/** @brief InvenSense ICM-20xxx series IMU via I2C interface */
#define HAL_INS_INV2_I2C    24

/** @brief InvenSense ICM-20xxx series IMU via SPI interface */
#define HAL_INS_INV2_SPI    25


/**
 * @brief IMU sensor heating system types
 * @details Temperature control systems for maintaining stable IMU sensor
 *          operating temperatures. Critical for precision navigation in
 *          environments with large temperature variations.
 * 
 * @note IMU heating improves gyroscope and accelerometer stability by
 *       maintaining consistent operating temperature, reducing bias drift
 *       and improving long-term accuracy.
 */

/** @brief PWM-controlled heating element for Linux-based systems */
#define HAL_LINUX_HEAT_PWM 1

/**
 * @brief CPU performance class enumeration for algorithm selection
 * @details CPU classes enable adaptive algorithm selection based on available
 *          processing power. Higher CPU classes support more computationally
 *          intensive algorithms like advanced filtering, computer vision, and
 *          machine learning functions.
 * 
 * @details Performance characteristics and typical platforms:
 *          - Class 150: Embedded microcontrollers (STM32F4/F7)
 *          - Class 1000: Application processors (ARM Cortex-A, x86)
 * 
 * @note These classifications are approximate performance indicators, not
 *       exact CPU clock speeds. They guide feature compilation decisions
 *       and runtime algorithm selection for optimal performance.
 * 
 * @warning Incorrect CPU class selection can lead to system overload or
 *          underutilization of available processing resources.
 */

/**
 * @brief 150MHz class embedded microcontrollers
 * @details ARM Cortex-M4F/M7 processors typical of dedicated flight controllers
 * 
 * Performance characteristics:
 * - CPU: 150-200MHz ARM Cortex-M4F/M7 
 * - FPU: Single-precision hardware floating point unit
 * - Memory: 256KB-2MB RAM, 1-8MB Flash
 * - I/O: Multiple SPI/I2C/UART interfaces
 * 
 * Typical platforms: STM32F427/F746/F765/H743, Pixhawk flight controllers
 * Algorithm support: Basic control loops, sensor fusion, navigation
 */
#define HAL_CPU_CLASS_150  3

/**
 * @brief GHz class application processors  
 * @details High-performance processors for advanced autonomous functions
 * 
 * Performance characteristics:
 * - CPU: 1GHz+ ARM Cortex-A or x86 processors
 * - FPU: Double-precision floating point, SIMD instructions
 * - Memory: 512MB+ RAM, gigabytes of storage
 * - I/O: Ethernet, USB, high-speed interfaces
 * 
 * Typical platforms: SITL simulation, BeagleBone, Raspberry Pi, companion computers
 * Algorithm support: Computer vision, machine learning, advanced navigation, terrain mapping
 */
#define HAL_CPU_CLASS_1000 4


/**
 * @brief Memory capacity classification for feature and buffer sizing
 * @details Memory classes enable adaptive memory allocation and feature
 *          selection based on available RAM. Higher memory classes support
 *          larger buffers, more sensors, and advanced features requiring
 *          additional memory allocation.
 * 
 * @details Memory requirements and typical capabilities:
 *          - 20KB: Basic sensor processing, minimal buffering
 *          - 64KB: Standard flight control with basic logging
 *          - 192KB: Enhanced features, multi-sensor fusion
 *          - 300KB: Advanced navigation, mission processing
 *          - 500KB: Computer vision preprocessing, large buffers
 *          - 1000KB+: Full-featured operation, extensive logging
 * 
 * @note Boards must have at least the specified amount of usable RAM
 *       after accounting for stack, heap, and static allocation overhead.
 * 
 * @warning Insufficient memory classification can cause runtime failures,
 *          stack overflows, or heap exhaustion during operation.
 */

/** @brief 20KB RAM class - Minimal embedded systems */
#define HAL_MEM_CLASS_20   1

/** @brief 64KB RAM class - Basic flight controllers */
#define HAL_MEM_CLASS_64   2

/** @brief 192KB RAM class - Standard autopilot features */
#define HAL_MEM_CLASS_192  3

/** @brief 300KB RAM class - Enhanced functionality */
#define HAL_MEM_CLASS_300  4

/** @brief 500KB RAM class - Advanced features */
#define HAL_MEM_CLASS_500  5

/** @brief 1000KB+ RAM class - Full-featured systems */
#define HAL_MEM_CLASS_1000 6

/**
 * @brief Operating system feature capability flags
 * @details These feature flags indicate advanced OS capabilities available
 *          on the platform. They enable conditional compilation of features
 *          that require specific operating system services.
 * 
 * @details Supported OS features:
 *          - HAL_OS_POSIX_IO: POSIX-compliant filesystem operations
 *            (open, read, write, close, stat, etc.)
 *          - HAL_OS_SOCKETS: BSD/POSIX socket interface support
 *            (TCP/UDP networking, bind, listen, accept, etc.)
 * 
 * @note HAL implementations should define these features to 1 when the
 *       underlying operating system provides the required functionality.
 *       Embedded RTOS platforms typically do not support these features.
 * 
 * @warning Features requiring OS services will not function correctly if
 *          the corresponding capability flag is incorrectly set to 1 when
 *          the OS does not actually provide the required services.
 */

/**
 * @brief Platform-specific board configuration include section
 * @details This section performs conditional compilation of platform-specific
 *          board configuration headers based on the CONFIG_HAL_BOARD setting.
 *          Each platform header defines hardware-specific constants, GPIO
 *          assignments, and feature configurations.
 * 
 * @note Platform selection is typically configured during the build process
 *       using the waf build system's --board parameter, which sets the
 *       CONFIG_HAL_BOARD preprocessor define.
 * 
 * @warning Modifying these includes or adding new platforms requires careful
 *          validation of all dependent code and build configurations. Missing
 *          or incorrect board definitions will cause compilation failures.
 * 
 * @see AP_HAL/board/ directory for platform-specific configuration files
 */

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    /** @brief Include Software-In-The-Loop simulation configuration */
    #include <AP_HAL/board/sitl.h>
#elif CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    /** @brief Include Linux platform configuration */
    #include <AP_HAL/board/linux.h>
#elif CONFIG_HAL_BOARD == HAL_BOARD_EMPTY
    /** @brief Include minimal/empty board configuration for testing */
    #include <AP_HAL/board/empty.h>
#elif CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    /** @brief Include ChibiOS real-time operating system configuration */
	#include <AP_HAL/board/chibios.h>
#elif CONFIG_HAL_BOARD == HAL_BOARD_ESP32
    /** @brief Include ESP32 microcontroller platform configuration */
    #include <AP_HAL/board/esp32.h>
#elif CONFIG_HAL_BOARD == HAL_BOARD_QURT
    /** @brief Include Qualcomm QURT real-time kernel configuration */
    #include <AP_HAL/board/qurt.h>
#else
    /** @brief Compilation error for unsupported or undefined board types */
    #error "Unknown CONFIG_HAL_BOARD type"
#endif

/**
 * @brief Build configuration validation checks
 * @details These preprocessor checks ensure that required configuration
 *          parameters are properly defined during compilation. Missing
 *          definitions indicate incomplete board configuration files.
 * 
 * @warning Build will fail if these required parameters are not defined
 *          by the selected board configuration header.
 */

#ifndef CONFIG_HAL_BOARD_SUBTYPE
    /** @brief Ensure board subtype is explicitly configured */
    #error "No CONFIG_HAL_BOARD_SUBTYPE set"
#endif

/**
 * @brief Program memory size limit validation and documentation
 * @details HAL_PROGRAM_SIZE_LIMIT_KB defines the total available flash memory
 *          for program instructions and read-only data. This value is used
 *          for feature gating and memory usage optimization.
 * 
 * @note On ChibiOS platforms, this includes both onboard and external flash
 *       memory available for program storage. BOARD_FLASH_SIZE is reserved
 *       for HAL backend use and should not be referenced in general code.
 * 
 * @warning Incorrect memory limit settings can cause build failures or
 *          runtime instability due to insufficient program storage space.
 */
#ifndef HAL_PROGRAM_SIZE_LIMIT_KB
    /** @brief Ensure program memory limit is defined by board configuration */
    #error HAL_PROGRAM_SIZE_LIMIT_KB must be defined
#endif

/**
 * @brief Default feature flag definitions and capability settings
 * @details This section provides default values for optional features and
 *          capabilities that may not be defined by all board configurations.
 *          Default values ensure compilation compatibility across platforms.
 * 
 * @note Board-specific configuration files can override these defaults by
 *       defining the same macros with different values before this file
 *       is included.
 */

/**
 * @brief Operating System Socket Support
 * @details Default: Disabled (0)
 *          Enable on platforms with BSD/POSIX socket API support
 */
#ifndef HAL_OS_SOCKETS
#define HAL_OS_SOCKETS 0
#endif

/**
 * @brief POSIX File I/O Support  
 * @details Default: Disabled (0)
 *          Enable on platforms with POSIX filesystem operations
 */
#ifndef HAL_OS_POSIX_IO
#define HAL_OS_POSIX_IO 0
#endif

/**
 * @brief Default parameter file path
 * @details Default: nullptr (no default parameter file)
 *          Platforms can specify a path to default parameter values
 */
#ifndef HAL_PARAM_DEFAULTS_PATH
#define HAL_PARAM_DEFAULTS_PATH nullptr
#endif

/**
 * @brief IMU sensor heater support
 * @details Default: Disabled (0)
 *          Enable for boards with IMU temperature control hardware
 * 
 * @note IMU heaters improve sensor stability in temperature-varying environments
 */
#ifndef HAL_HAVE_IMU_HEATER
#define HAL_HAVE_IMU_HEATER 0
#endif

/**
 * @brief CAN Bus Configuration
 */

/**
 * @brief Number of CAN bus interfaces available
 * @details Default: 0 (no CAN interfaces)
 *          Set to 1-3 for boards with CAN transceivers
 * 
 * @note CAN interfaces enable communication with DroneCAN/UAVCAN devices
 *       including ESCs, sensors, and actuators
 */
#ifndef HAL_NUM_CAN_IFACES
#define HAL_NUM_CAN_IFACES 0
#endif

/**
 * @brief I/O Microcontroller and DShot Configuration
 */

/**
 * @brief I/O MCU (co-processor) support
 * @details Default: Disabled (0)
 *          Enable for flight controllers with separate I/O processor
 * 
 * @note I/O MCU provides additional PWM outputs and failsafe functionality
 */
#ifndef HAL_WITH_IO_MCU
#define HAL_WITH_IO_MCU 0
#endif

/**
 * @brief I/O MCU bidirectional DShot support
 * @details Default: Disabled (0)
 *          Enable for I/O MCU with bidirectional DShot telemetry capability
 * 
 * @warning Requires compatible I/O MCU firmware with DShot telemetry support
 */
#ifndef HAL_WITH_IO_MCU_BIDIR_DSHOT
#define HAL_WITH_IO_MCU_BIDIR_DSHOT 0
#endif

/**
 * @brief I/O MCU DShot protocol support (any direction)
 * @details Default: Inherits from bidirectional DShot setting
 *          Enables basic DShot protocol support on I/O MCU
 */
#ifndef HAL_WITH_IO_MCU_DSHOT
#define HAL_WITH_IO_MCU_DSHOT HAL_WITH_IO_MCU_BIDIR_DSHOT
#endif

/**
 * @brief Bidirectional DShot telemetry requirement detection
 * @details Automatically enabled if any bidirectional DShot capability exists
 *          Used for conditional compilation of DShot telemetry processing
 * 
 * @note This is a derived capability flag, not typically overridden
 */
#ifndef HAL_REQUIRES_BDSHOT_SUPPORT
#define HAL_REQUIRES_BDSHOT_SUPPORT (defined(HAL_WITH_BIDIR_DSHOT) || HAL_WITH_IO_MCU_BIDIR_DSHOT)
#endif

/**
 * @brief Notification and Alert Systems
 */

/**
 * @brief Tone alarm notification support
 * @details Default: Disabled (0)
 *          Enable for boards with piezo buzzer or tone generation capability
 * 
 * @note Provides audio feedback for system status and alert conditions
 */
#ifndef AP_NOTIFY_TONEALARM_ENABLED
#define AP_NOTIFY_TONEALARM_ENABLED 0
#endif

/**
 * @brief Extended DShot Telemetry v2 Protocol Support
 * @details Extended DShot Telemetry v2 provides enhanced ESC feedback including
 *          temperature, voltage, current, and detailed status information.
 *          Automatically enabled when bidirectional DShot capability exists.
 * 
 * @warning If manually disabled (set to 0), ensure I/O MCU firmware is also
 *          recompiled without bidirectional DShot support, otherwise I/O MCU
 *          communication may fail due to protocol mismatch.
 * 
 * @note This feature requires ESCs with Extended DShot Telemetry v2 support
 */
#ifndef AP_EXTENDED_DSHOT_TELEM_V2_ENABLED
#define AP_EXTENDED_DSHOT_TELEM_V2_ENABLED HAL_REQUIRES_BDSHOT_SUPPORT
#endif

/**
 * @brief Digital Signal Processing and Analysis Features
 */

/**
 * @brief Gyroscope FFT (Fast Fourier Transform) analysis support
 * @details Default: Enabled for systems with >1024KB program memory
 *          Provides real-time frequency analysis of gyroscope data for
 *          vibration monitoring and dynamic notch filtering
 * 
 * @note FFT analysis requires significant processing power and memory
 *       but greatly improves flight performance in high-vibration environments
 */
#ifndef HAL_GYROFFT_ENABLED
#define HAL_GYROFFT_ENABLED (HAL_PROGRAM_SIZE_LIMIT_KB > 1024)
#endif

/**
 * @brief Digital Signal Processing library support
 * @details Default: Enabled when FFT analysis is required
 *          Provides CMSIS DSP library integration for signal processing
 * 
 * @note DSP library support enables advanced filtering and analysis algorithms
 */
#ifndef HAL_WITH_DSP
#define HAL_WITH_DSP HAL_GYROFFT_ENABLED
#endif

/**
 * @brief Communication Interface Support
 */

/**
 * @brief UART driver support
 * @details Default: Enabled (1)
 *          Provides serial communication interfaces for telemetry, GPS,
 *          and other serial devices
 * 
 * @note Disabling UART support will prevent most external device communication
 */
#ifndef AP_HAL_UARTDRIVER_ENABLED
#define AP_HAL_UARTDRIVER_ENABLED 1
#endif

/**
 * @brief Filesystem Support Configuration
 */

/**
 * @brief FAT filesystem I/O support
 * @details Default: Disabled (0)
 *          Enable for platforms supporting FAT12/16/32 filesystem access
 * 
 * @note Typically used with SD card storage on embedded Linux systems
 */
#ifndef HAL_OS_FATFS_IO
#define HAL_OS_FATFS_IO 0
#endif

/**
 * @brief LittleFS embedded filesystem support
 * @details Default: Disabled (0)
 *          Enable for platforms supporting LittleFS for flash storage
 * 
 * @note LittleFS provides power-safe filesystem for embedded flash memory
 */
#ifndef HAL_OS_LITTLEFS_IO
#define HAL_OS_LITTLEFS_IO 0
#endif

/**
 * @brief Default Sensor Configuration
 */

/**
 * @brief Default barometer sensor type
 * @details Default: HAL_BARO_NONE (no default barometer)
 *          Board configurations should override with specific sensor type
 * 
 * @see libraries/AP_Baro/ for supported barometer types
 */
#ifndef HAL_BARO_DEFAULT
#define HAL_BARO_DEFAULT HAL_BARO_NONE
#endif

/**
 * @brief Default inertial sensor (IMU) type
 * @details Default: HAL_INS_NONE (no default IMU)
 *          Board configurations should override with specific sensor type
 * 
 * @see InertialSensor driver type enumeration above
 */
#ifndef HAL_INS_DEFAULT
#define HAL_INS_DEFAULT HAL_INS_NONE
#endif

/**
 * @brief Default GPS receiver type for first GPS instance
 * @details Default: 1 (AUTO detection)
 *          Enables automatic GPS protocol detection for primary GPS
 * 
 * @note GPS type 1 supports NMEA, UBX, and most common GPS protocols
 */
#ifndef HAL_GPS1_TYPE_DEFAULT
#define HAL_GPS1_TYPE_DEFAULT 1
#endif

/**
 * @brief CAN Bus and DroneCAN Configuration
 */

/**
 * @brief Default CAN driver selection
 * @details Default: 0 (disabled)
 *          Set to 1-3 to enable specific CAN driver instances
 */
#ifndef HAL_CAN_DRIVER_DEFAULT
#define HAL_CAN_DRIVER_DEFAULT 0
#endif

/**
 * @brief Maximum number of CAN protocol driver instances
 * @details Default: Matches number of available CAN interfaces
 *          Limits simultaneous CAN protocol stacks (DroneCAN, PiccoloCAN, etc.)
 * 
 * @note Each protocol driver consumes memory and processing resources
 */
#ifndef HAL_MAX_CAN_PROTOCOL_DRIVERS
    #define HAL_MAX_CAN_PROTOCOL_DRIVERS HAL_NUM_CAN_IFACES
#endif

/**
 * @brief CAN Manager subsystem enablement
 * @details Default: Enabled if any CAN protocol drivers are configured
 *          Manages multiple CAN interfaces and protocol routing
 * 
 * @note CAN Manager is required for any CAN-based device communication
 */
#ifndef HAL_CANMANAGER_ENABLED
#define HAL_CANMANAGER_ENABLED (HAL_MAX_CAN_PROTOCOL_DRIVERS > 0)
#endif

/**
 * @brief DroneCAN/UAVCAN driver support
 * @details Default: Enabled when CAN Manager is available
 *          Provides communication with DroneCAN/UAVCAN devices
 * 
 * @note DroneCAN enables intelligent ESCs, sensors, and actuators
 */
#ifndef HAL_ENABLE_DRONECAN_DRIVERS
#define HAL_ENABLE_DRONECAN_DRIVERS HAL_CANMANAGER_ENABLED
#endif

/**
 * @brief DroneCAN driver testing mode
 * @details Default: Disabled (0)
 *          Enable for development and testing of DroneCAN drivers
 * 
 * @warning Testing mode may affect normal flight operations
 */
#ifndef AP_TEST_DRONECAN_DRIVERS
#define AP_TEST_DRONECAN_DRIVERS 0
#endif

/**
 * @brief Dynamic Module Loading Support
 */

/**
 * @brief Dynamic module loading capability
 * @details Automatically detected based on libdl availability
 *          Enables runtime loading of additional functionality modules
 * 
 * @note Typically available on Linux platforms with dynamic linking support
 */
#ifdef HAVE_LIBDL
#define AP_MODULE_SUPPORTED 1
#else
#define AP_MODULE_SUPPORTED 0
#endif

/**
 * @brief Serial Output and USB Configuration
 */

/**
 * @brief Serial RC output support
 * @details Default: Disabled (0)
 *          Enable for platforms supporting serial-based RC output protocols
 * 
 * @note Used for serial servo protocols and specialized output devices
 */
#ifndef HAL_SUPPORT_RCOUT_SERIAL
#define HAL_SUPPORT_RCOUT_SERIAL 0
#endif

/**
 * @brief Dual USB CDC (Communication Device Class) support
 * @details Default: Disabled (0)
 *          Enable for platforms with multiple USB serial interfaces
 * 
 * @note Provides separate USB serial ports for telemetry and debugging
 */
#ifndef HAL_HAVE_DUAL_USB_CDC
#define HAL_HAVE_DUAL_USB_CDC 0
#endif

/**
 * @brief SLCAN (Serial Line CAN) Protocol Support
 * @details Default: Enabled for ChibiOS platforms with CAN interfaces
 *          Provides CAN bus access via serial interface for debugging
 * 
 * @note SLCAN enables CAN network analysis using standard PC tools
 */
#ifndef AP_CAN_SLCAN_ENABLED
#if HAL_NUM_CAN_IFACES && CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#define AP_CAN_SLCAN_ENABLED 1
#else
#define AP_CAN_SLCAN_ENABLED 0
#endif
#endif

/**
 * @brief Hardware Resource Management
 */

/**
 * @brief Shared DMA (Direct Memory Access) support
 * @details Default: Enabled (1)
 *          Allows multiple peripherals to share DMA controllers
 * 
 * @note Shared DMA improves resource utilization on DMA-constrained platforms
 * @warning Disabling may cause peripheral conflicts on resource-limited hardware
 */
#ifndef AP_HAL_SHARED_DMA_ENABLED
#define AP_HAL_SHARED_DMA_ENABLED 1
#endif

/**
 * @brief System Monitoring and Statistics
 */

/**
 * @brief Thread execution statistics collection
 * @details Default: Disabled (0)
 *          Enable for detailed thread performance analysis and debugging
 * 
 * @note Statistics collection adds CPU overhead but provides valuable
 *       performance tuning information
 */
#ifndef HAL_ENABLE_THREAD_STATISTICS
#define HAL_ENABLE_THREAD_STATISTICS 0
#endif

/**
 * @brief General system statistics collection
 * @details Default: Enabled (1)
 *          Collects basic system performance and health metrics
 * 
 * @note Provides important operational data with minimal overhead
 */
#ifndef AP_STATS_ENABLED
#define AP_STATS_ENABLED 1
#endif

/**
 * @brief MCU (Microcontroller Unit) health monitoring
 * @details Default: Disabled (0)
 *          Enable for detailed MCU temperature, voltage, and status monitoring
 * 
 * @note Requires hardware support for MCU internal monitoring features
 */
#ifndef HAL_WITH_MCU_MONITORING
#define HAL_WITH_MCU_MONITORING 0
#endif

/**
 * @brief System Reliability and Security Features
 */

/**
 * @brief Crash dump generation and storage
 * @details Default: Disabled (0)
 *          Enable for automatic crash dump creation during system failures
 * 
 * @note Crash dumps provide valuable debugging information for system failures
 * @warning Requires additional flash storage space for dump data
 */
#ifndef AP_CRASHDUMP_ENABLED
#define AP_CRASHDUMP_ENABLED 0
#endif

/**
 * @brief Cryptographically signed firmware support
 * @details Default: Disabled (0)
 *          Enable for secure boot and firmware integrity verification
 * 
 * @note Signed firmware prevents unauthorized code execution
 * @warning Requires proper key management and signing infrastructure
 */
#ifndef AP_SIGNED_FIRMWARE
#define AP_SIGNED_FIRMWARE 0
#endif

/**
 * @brief Motor and ESC Control Protocols
 */

/**
 * @brief DShot alarm/notification support
 * @details Default: Disabled (0)
 *          Enable for DShot-based audio notifications through ESCs
 * 
 * @note Provides audio feedback using ESC beeper functionality
 */
#ifndef HAL_DSHOT_ALARM_ENABLED
#define HAL_DSHOT_ALARM_ENABLED 0
#endif

/**
 * @brief DShot digital ESC protocol support
 * @details Default: Enabled (1)
 *          Provides digital communication with compatible ESCs
 * 
 * @note DShot offers improved reliability over traditional PWM/PPM
 * @warning Requires DShot-compatible ESCs for functionality
 */
#ifndef HAL_DSHOT_ENABLED
#define HAL_DSHOT_ENABLED 1
#endif

/**
 * @brief Serial LED strip control support
 * @details Default: Enabled when DShot is available
 *          Supports WS2812/NeoPixel LED strips for status indication
 * 
 * @note Uses similar timing protocols as DShot for LED communication
 */
#ifndef HAL_SERIALLED_ENABLED
#define HAL_SERIALLED_ENABLED HAL_DSHOT_ENABLED
#endif

/**
 * @brief Serial ESC communication protocols
 * @details Default: Enabled (1)
 *          Supports various serial ESC protocols (BLHeli, KISS, etc.)
 * 
 * @note Enables ESC configuration and telemetry over UART interfaces
 */
#ifndef HAL_SERIAL_ESC_COMM_ENABLED
#define HAL_SERIAL_ESC_COMM_ENABLED 1
#endif

/**
 * @brief Firmware Update and Maintenance
 */

/**
 * @brief In-flight bootloader flashing capability
 * @details Default: Disabled (0)
 *          Enable for remote bootloader updates via telemetry
 * 
 * @warning Bootloader flashing during flight poses significant safety risks
 * @note Should only be enabled for ground-based systems or development
 */
#ifndef AP_BOOTLOADER_FLASHING_ENABLED
#define AP_BOOTLOADER_FLASHING_ENABLED 0
#endif

/**
 * @brief Harmonic Notch Filter Configuration
 * @details Maximum number of harmonic notch filters for vibration suppression.
 *          Notch filters dynamically track motor frequencies to reduce noise
 *          and improve attitude estimation accuracy.
 * 
 * @details Platform-specific filter limits based on CPU performance:
 *          - STM32H7/SITL: 54 filters (high-performance platforms)
 *          - STM32F7: 27 filters (moderate performance)
 *          - Other platforms: 24 filters (basic performance)
 * 
 * @note Performance impact analysis on STM32F7:
 *       - 1-24 notch filters: ~2% CPU load difference
 *       - 1kHz vs 2kHz backend: ~10% CPU load difference
 *       Most notch combinations supported at 1kHz on F7 and H7 platforms
 * 
 * @warning Excessive filter counts can overload slower processors, causing
 *          control timing failures and flight instability.
 */
#ifndef HAL_HNF_MAX_FILTERS
#if defined(STM32H7) || CONFIG_HAL_BOARD == HAL_BOARD_SITL
    /**
     * @brief High-performance filter configuration (STM32H7/SITL)
     * @details 54 filters: Supports double-notch per motor on octocopter
     *          with three IMUs plus harmonics, plus static notches
     */
    #define HAL_HNF_MAX_FILTERS 54
#elif defined(STM32F7)
    /**
     * @brief Moderate-performance filter configuration (STM32F7)
     * @details 27 filters: Supports single notch per motor on octocopter
     *          with three IMUs plus harmonics, plus static notches
     */
    #define HAL_HNF_MAX_FILTERS 27
#else
    /**
     * @brief Basic filter configuration (STM32F4 and other platforms)
     * @details 24 filters: Supports single notch per motor on octocopter
     *          with two IMUs plus harmonics, or triple-notch per motor
     *          on single IMU with harmonics
     */
    #define HAL_HNF_MAX_FILTERS 24
#endif
#endif // HAL_HNF_MAX_FILTERS

/**
 * @brief CAN FD (Flexible Data-rate) Protocol Support
 * @details CAN FD provides higher bandwidth and improved error detection
 *          compared to classical CAN 2.0 protocol.
 * 
 * @note SITL supports all CAN FD options for testing and development
 */
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL 
    /** @brief SITL: Full CAN FD support for all testing scenarios */
    #define HAL_CANFD_SUPPORTED 8
#elif !defined(HAL_CANFD_SUPPORTED)
    /** @brief Default: No CAN FD support (classical CAN only) */
    #define HAL_CANFD_SUPPORTED 0
#endif

/**
 * @brief High-Speed SPI Flash Memory Interface Support
 */

/**
 * @brief Quad-SPI flash memory interface support
 * @details Default: Disabled (0)
 *          Enable for platforms with QSPI flash controllers
 * 
 * @note QSPI provides 4x bandwidth improvement over standard SPI
 */
#ifndef HAL_USE_QUADSPI
#define HAL_USE_QUADSPI 0
#endif

/**
 * @brief Octo-SPI flash memory interface support
 * @details Default: Disabled (0)
 *          Enable for platforms with OSPI flash controllers
 * 
 * @note OSPI provides 8x bandwidth improvement over standard SPI
 */
#ifndef HAL_USE_OCTOSPI
#define HAL_USE_OCTOSPI 0
#endif

/**
 * @brief Memory Section Function Attributes
 * @details These macros provide memory placement control for optimized
 *          execution on platforms with multiple memory regions.
 * 
 * @note Default implementations are empty, allowing normal memory placement.
 *       Platform-specific backends can override for memory optimization.
 */

/**
 * @brief Place function in RAM for fastest execution
 * @details Used for time-critical code requiring minimal latency
 */
#ifndef __RAMFUNC__
#define __RAMFUNC__
#endif

/**
 * @brief Place function in fast RAM region
 * @details Used for frequently-called functions on platforms with
 *          multiple RAM regions of different speeds
 */
#ifndef __FASTRAMFUNC__
#define __FASTRAMFUNC__
#endif

/**
 * @brief Place function in external flash memory
 * @details Used for infrequently-called functions to save internal flash
 */
#ifndef __EXTFLASHFUNC__  
#define __EXTFLASHFUNC__
#endif

/**
 * @brief Place initialization functions in slower memory regions
 * @details Used for boot-time functions that execute only once.
 *          On some platforms, slower flash regions are used to save
 *          faster memory for runtime-critical code.
 * 
 * @note Default inherits from external flash function attribute
 */
#ifndef __INITFUNC__
#define __INITFUNC__ __EXTFLASHFUNC__
#endif

/**
 * @brief System Boot and Update Features
 */

/**
 * @brief Device Firmware Update (DFU) boot mode support
 * @details Default: Disabled (0)
 *          Enable for USB DFU firmware update capability
 * 
 * @note DFU allows firmware updates without specialized programming hardware
 */
#ifndef HAL_ENABLE_DFU_BOOT
#define HAL_ENABLE_DFU_BOOT 0
#endif


/**
 * @brief Telemetry and Statistics Configuration
 */

/**
 * @brief Statistics telemetry transmission support
 * @details Default: Enabled for systems with >=256KB program memory
 *          Allows transmission of system performance statistics via telemetry
 * 
 * @note Statistics provide valuable operational data but require additional
 *       program memory for implementation
 */
#ifndef HAL_ENABLE_SENDING_STATS
#define HAL_ENABLE_SENDING_STATS HAL_PROGRAM_SIZE_LIMIT_KB >= 256
#endif

/**
 * @brief GPIO LED Control Configuration
 * @details Configures the logic level required to turn on GPIO-controlled LEDs.
 *          This affects status indication LED behavior across different hardware.
 * 
 * @warning Do not define HAL_GPIO_LED_ON as 0 explicitly - use the default.
 *          HAL_GPIO_LED_OFF is automatically calculated as the inverse.
 */

/**
 * @brief GPIO LED "ON" state logic level
 * @details Default: 0 (LED on when GPIO is LOW/false)
 *          Set to 1 for LEDs that turn on with HIGH/true GPIO state
 * 
 * @note Most flight controllers use active-low LED circuits
 */
#ifndef HAL_GPIO_LED_ON
#define HAL_GPIO_LED_ON 0
#elif HAL_GPIO_LED_ON == 0
#error "Do not specify HAL_GPIO_LED_ON if you are setting it to the default, 0"
#endif

#ifdef HAL_GPIO_LED_OFF
#error "HAL_GPIO_LED_OFF must not be defined, it is implicitly !HAL_GPIO_LED_ON"
#endif

/**
 * @brief Advanced Navigation and Precision Features
 */

/**
 * @brief Double-precision position coordinate support
 * @details Default: Enabled for systems with >1024KB program memory
 *          Provides centimeter-level position accuracy for precision applications
 * 
 * @note Double-precision positioning improves accuracy but increases memory usage
 * @warning Essential for applications requiring high-precision navigation
 */
#ifndef HAL_WITH_POSTYPE_DOUBLE
#define HAL_WITH_POSTYPE_DOUBLE HAL_PROGRAM_SIZE_LIMIT_KB > 1024
#endif

/**
 * @brief INS (Inertial Navigation System) rate loop integration
 * @details Default: Disabled (0)
 *          Enable for INS systems requiring high-frequency update loops
 * 
 * @note High-rate INS processing improves attitude estimation accuracy
 *       but requires additional CPU resources
 */
#ifndef HAL_INS_RATE_LOOP
#define HAL_INS_RATE_LOOP 0
#endif

/**
 * @brief Automatically derived GPIO LED "OFF" state
 * @details Calculated as the logical inverse of HAL_GPIO_LED_ON
 *          Should not be manually defined or modified
 */
#define HAL_GPIO_LED_OFF (!HAL_GPIO_LED_ON)

/**
 * @brief System Error Handling and Recovery
 */

/**
 * @brief Automatic reboot on memory error detection
 * @details Default: Enabled for I/O MCU firmware only
 *          Automatically reboots system when memory corruption is detected
 * 
 * @note Memory error reboots prevent unpredictable behavior from corruption
 * @warning Should only be enabled when automatic recovery is safe and beneficial
 */
#ifndef HAL_REBOOT_ON_MEMORY_ERRORS
#define HAL_REBOOT_ON_MEMORY_ERRORS defined(IOMCU_FW)
#endif
