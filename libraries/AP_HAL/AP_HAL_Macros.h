/**
 * @file AP_HAL_Macros.h
 * @brief Hardware Abstraction Layer precision control macros and math function management
 * 
 * @details This header provides comprehensive floating-point precision control mechanisms
 *          for ArduPilot's multi-platform codebase. The system enforces single-precision
 *          arithmetic on resource-constrained embedded targets while allowing double-precision
 *          operations on platforms with sufficient computational resources.
 * 
 *          The precision control system operates through conditional compilation, platform
 *          detection, and macro redefinition strategies to ensure optimal performance
 *          characteristics across diverse hardware configurations ranging from ARM Cortex-M
 *          microcontrollers to full Linux companion computers.
 * 
 * @note Platform-Specific Behavior Summary:
 *       - SITL (Software-in-the-Loop): Double precision allowed for simulation accuracy
 *       - Linux platforms: Double precision allowed for system compatibility
 *       - ChibiOS/STM32: Single precision enforced for performance optimization
 *       - ESP32: Single precision enforced for memory efficiency
 *       - EKF Double builds: Double precision allowed for navigation accuracy
 * 
 * @warning Precision Policy Enforcement:
 *          Violation of single-precision requirements on embedded targets results in
 *          compile-time errors through DO_NOT_USE_DOUBLE_MATHS() macro expansion.
 *          This prevents inadvertent performance degradation on resource-constrained
 *          flight controllers where double-precision operations can impact real-time
 *          control loop execution at rates up to 8kHz.
 * 
 * @see AP_HAL_Boards.h for platform identification constants
 * @see AP_Math.h for single-precision mathematical function implementations
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

/**
 * @brief Platform-specific double-precision math function authorization
 * 
 * @details This conditional block enables double-precision mathematical operations
 *          on platforms with sufficient computational resources and specific requirements.
 *          The authorization mechanism prevents single-precision enforcement on systems
 *          where double precision is necessary for compatibility or accuracy.
 * 
 *          Authorized platforms include:
 *          - SITL (Software-in-the-Loop): Simulation accuracy requires double precision
 *          - Linux platforms: System library compatibility and development environment
 *          - EKF Double builds: Navigation filter precision for centimeter-level accuracy
 *          - Simulation enabled builds: Testing and validation environments
 * 
 * @note Build Target Authorization:
 *       Authorization is determined at compile-time through platform detection
 *       macros defined in AP_HAL_Boards.h. The ALLOW_DOUBLE_MATH_FUNCTIONS flag
 *       bypasses the single-precision enforcement mechanism implemented below.
 * 
 * @warning Performance Implications:
 *          Double-precision operations on ARM Cortex-M processors without hardware
 *          floating-point units can be 10-100x slower than single-precision equivalents.
 *          This authorization should never be enabled on resource-constrained targets.
 * 
 * @see HAL_BOARD_SITL Platform identifier for Software-in-the-Loop simulation
 * @see HAL_BOARD_LINUX Platform identifier for Linux-based systems  
 * @see HAL_WITH_EKF_DOUBLE Configuration flag for high-precision navigation
 * @see AP_SIM_ENABLED Simulation environment detection flag
 */
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX || HAL_WITH_EKF_DOUBLE || AP_SIM_ENABLED
  #if !defined(ALLOW_DOUBLE_MATH_FUNCTIONS)
    /**
     * @def ALLOW_DOUBLE_MATH_FUNCTIONS
     * @brief Authorization flag for double-precision mathematical operations
     * 
     * @details When defined, this flag disables the single-precision enforcement
     *          mechanism, allowing standard library double-precision math functions
     *          to be used without compilation errors. This is essential for platforms
     *          requiring system library compatibility or simulation accuracy.
     */
    #define ALLOW_DOUBLE_MATH_FUNCTIONS
  #endif
#endif

/**
 * @brief Standard mathematical library inclusion for cross-compiler compatibility
 * 
 * @details Essential include for modern compiler toolchains (GCC 7.3.1+ for STM32)
 *          to ensure proper mathematical function declarations are available before
 *          macro redefinition. This prevents compilation errors and undefined behavior
 *          in cross-compilation environments with varying standard library implementations.
 * 
 * @note Compiler Compatibility:
 *       Required for ARM embedded toolchains where math function declarations
 *       must be available prior to macro-based redefinition for single-precision
 *       enforcement to function correctly.
 */
#include <math.h>

/**
 * @brief Single-precision mathematical function enforcement mechanism
 * 
 * @details This conditional block implements compile-time enforcement of single-precision
 *          arithmetic on embedded targets through macro redefinition. When double-precision
 *          functions are not explicitly authorized, all standard library double-precision
 *          math functions are redefined to generate compilation errors, forcing developers
 *          to use single-precision equivalents (e.g., cosf() instead of cos()).
 * 
 *          The enforcement mechanism operates by redefining double-precision function names
 *          to expand to DO_NOT_USE_DOUBLE_MATHS(), which generates a clear compilation error
 *          with guidance for developers to use appropriate single-precision alternatives.
 * 
 * @note Development Guidance:
 *       When encountering DO_NOT_USE_DOUBLE_MATHS() compilation errors:
 *       1. Replace double-precision functions with single-precision equivalents:
 *          - cos(x) → cosf(x)    - sin(x) → sinf(x)    - tan(x) → tanf(x)
 *          - acos(x) → acosf(x)  - asin(x) → asinf(x)  - atan(x) → atanf(x)
 *          - exp(x) → expf(x)    - pow(x,y) → powf(x,y) - sqrt(x) → sqrtf(x)
 *          - log(x) → logf(x)    - fabs(x) → fabsf(x)
 *       2. If double precision is genuinely required, define ALLOW_DOUBLE_MATH_FUNCTIONS
 *          before including this header (use sparingly and only when necessary)
 * 
 * @warning Performance Requirements:
 *          Single-precision enforcement is critical for real-time performance on
 *          ARM Cortex-M flight controllers running control loops at 400-8000Hz.
 *          Double-precision operations can introduce microsecond-level latencies
 *          that compromise flight stability and safety systems.
 * 
 * @warning Memory Efficiency:
 *          Double-precision variables consume twice the memory of single-precision
 *          equivalents, which is significant on microcontrollers with 256KB-2MB RAM.
 *          Stack overflow and heap exhaustion can result from inadvertent double usage.
 * 
 * @see DO_NOT_USE_DOUBLE_MATHS() Macro generating compilation errors for guidance
 * @see AP_Math.h Single-precision mathematical utility functions and constants
 */
#if !defined(ALLOW_DOUBLE_MATH_FUNCTIONS)
/**
 * @name Trigonometric Function Redefinitions
 * @brief Single-precision enforcement for trigonometric mathematical operations
 * 
 * @details These macro redefinitions prevent inadvertent use of double-precision
 *          trigonometric functions on embedded targets. Flight control algorithms
 *          performing attitude calculations require rapid trigonometric computations
 *          at rates up to 8kHz, making single-precision performance critical.
 * 
 * @note Single-Precision Alternatives:
 *       - sin(x) → sinf(x): Single-precision sine calculation
 *       - cos(x) → cosf(x): Single-precision cosine calculation  
 *       - tan(x) → tanf(x): Single-precision tangent calculation
 *       - acos(x) → acosf(x): Single-precision arc cosine
 *       - asin(x) → asinf(x): Single-precision arc sine
 *       - atan(x) → atanf(x): Single-precision arc tangent
 *       - atan2(y,x) → atan2f(y,x): Single-precision two-argument arc tangent
 * 
 * @{
 */
#define sin(x) DO_NOT_USE_DOUBLE_MATHS()      ///< Use sinf(x) for single-precision sine
#define cos(x) DO_NOT_USE_DOUBLE_MATHS()      ///< Use cosf(x) for single-precision cosine
#define tan(x) DO_NOT_USE_DOUBLE_MATHS()      ///< Use tanf(x) for single-precision tangent
#define acos(x) DO_NOT_USE_DOUBLE_MATHS()     ///< Use acosf(x) for single-precision arc cosine
#define asin(x) DO_NOT_USE_DOUBLE_MATHS()     ///< Use asinf(x) for single-precision arc sine
#define atan(x) DO_NOT_USE_DOUBLE_MATHS()     ///< Use atanf(x) for single-precision arc tangent
#define atan2(x,y) DO_NOT_USE_DOUBLE_MATHS()  ///< Use atan2f(y,x) for single-precision two-argument arc tangent
/** @} */
/**
 * @name Exponential and Power Function Redefinitions  
 * @brief Single-precision enforcement for exponential and power operations
 * 
 * @details These redefinitions target computationally intensive mathematical
 *          operations frequently used in navigation algorithms, sensor fusion,
 *          and control system calculations. Single-precision enforcement ensures
 *          optimal performance in Extended Kalman Filter implementations and
 *          PID control loops where microsecond-level timing is critical.
 * 
 * @note Single-Precision Alternatives:
 *       - exp(x) → expf(x): Single-precision exponential function
 *       - pow(x,y) → powf(x,y): Single-precision power calculation
 *       - sqrt(x) → sqrtf(x): Single-precision square root
 * 
 * @{
 */
#define exp(x) DO_NOT_USE_DOUBLE_MATHS()      ///< Use expf(x) for single-precision exponential
#define pow(x,y) DO_NOT_USE_DOUBLE_MATHS()    ///< Use powf(x,y) for single-precision power calculation
#define sqrt(x) DO_NOT_USE_DOUBLE_MATHS()     ///< Use sqrtf(x) for single-precision square root
/** @} */
/**
 * @name Logarithmic Function Redefinitions
 * @brief Single-precision enforcement for logarithmic mathematical operations
 * 
 * @details Logarithmic functions are commonly used in sensor scaling algorithms,
 *          decibel calculations for audio processing, and exponential filtering
 *          implementations. Single-precision performance is essential for real-time
 *          processing in embedded flight control applications.
 * 
 * @note Single-Precision Alternatives:
 *       - log2(x) → log2f(x): Single-precision base-2 logarithm
 *       - log10(x) → log10f(x): Single-precision base-10 logarithm
 * 
 * @{
 */
#define log2(x) DO_NOT_USE_DOUBLE_MATHS()     ///< Use log2f(x) for single-precision base-2 logarithm
#define log10(x) DO_NOT_USE_DOUBLE_MATHS()    ///< Use log10f(x) for single-precision base-10 logarithm
/** @} */
/**
 * @name Rounding and Comparison Function Redefinitions
 * @brief Single-precision enforcement for rounding and comparison operations
 * 
 * @details Rounding operations are frequently used in discretization algorithms,
 *          sensor quantization, and control output scaling. Maximum/minimum functions
 *          are essential for range limiting and safety bounds enforcement in flight
 *          control systems where precise, fast execution is paramount.
 * 
 * @note Single-Precision Alternatives:
 *       - ceil(x) → ceilf(x): Single-precision ceiling function
 *       - floor(x) → floorf(x): Single-precision floor function  
 *       - round(x) → roundf(x): Single-precision rounding function
 *       - fmax(x,y) → fmaxf(x,y): Single-precision maximum function
 * 
 * @{
 */
#define ceil(x) DO_NOT_USE_DOUBLE_MATHS()      ///< Use ceilf(x) for single-precision ceiling
#define floor(x) DO_NOT_USE_DOUBLE_MATHS()     ///< Use floorf(x) for single-precision floor
#define round(x) DO_NOT_USE_DOUBLE_MATHS()     ///< Use roundf(x) for single-precision rounding
#define fmax(x,y) DO_NOT_USE_DOUBLE_MATHS()    ///< Use fmaxf(x,y) for single-precision maximum
/** @} */
/**
 * @name Conditional CAN Interface Function Redefinitions
 * @brief Platform-specific enforcement for CAN bus compatibility
 * 
 * @details Special handling for log() and fabs() functions based on CAN interface
 *          configuration. These functions are conditionally redefined only when
 *          CAN interfaces are not present to avoid conflicts with UAVCAN/DroneCAN
 *          library implementations that may require these symbols.
 * 
 * @note CAN Interface Dependency:
 *       When HAL_NUM_CAN_IFACES is defined (CAN interfaces present), log() and
 *       fabs() functions are NOT redefined to prevent symbol conflicts with
 *       UAVCAN library components that may use these functions internally.
 * 
 * @warning Symbol Conflict Resolution:
 *          This conditional compilation prevents build errors in systems with
 *          CAN bus support while maintaining single-precision enforcement on
 *          systems without CAN interfaces.
 * 
 * @see HAL_NUM_CAN_IFACES CAN interface count configuration macro
 * @see DroneCAN/UAVCAN protocol implementations requiring these symbols
 * 
 * @{
 */
#if !HAL_NUM_CAN_IFACES
#define log(x) DO_NOT_USE_DOUBLE_MATHS()      ///< Use logf(x) for single-precision natural logarithm (when CAN disabled)
#define fabs(x) DO_NOT_USE_DOUBLE_MATHS()     ///< Use fabsf(x) for single-precision absolute value (when CAN disabled)
#endif
/** @} */
/**
 * @brief End of single-precision enforcement conditional block
 * 
 * @details This endif closes the !defined(ALLOW_DOUBLE_MATH_FUNCTIONS) conditional
 *          compilation block. When ALLOW_DOUBLE_MATH_FUNCTIONS is defined (on SITL,
 *          Linux, EKF double builds, or simulation-enabled configurations), all
 *          the above macro redefinitions are bypassed, allowing normal double-precision
 *          mathematical operations to proceed without compilation errors.
 * 
 * @note Conditional Compilation Summary:
 *       - ALLOW_DOUBLE_MATH_FUNCTIONS undefined: Single-precision enforcement active
 *       - ALLOW_DOUBLE_MATH_FUNCTIONS defined: Double-precision operations permitted
 * 
 * @see ALLOW_DOUBLE_MATH_FUNCTIONS Authorization flag defined above for compatible platforms
 */
#endif

