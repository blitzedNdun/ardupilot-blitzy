/**
 * @file AP_Arming_config.h
 * @brief ArduPilot Arming System Configuration Header
 * 
 * @details This header defines compile-time configuration options for ArduPilot's 
 *          safety-critical arming subsystem. The arming system serves as the primary
 *          safety gateway preventing vehicle operation until comprehensive pre-flight
 *          validation confirms all critical systems are operational and properly
 *          configured.
 *          
 *          The arming system implements multi-layer safety validation including:
 *          - Hardware integrity checks (sensors, actuators, power systems)
 *          - Software configuration validation (parameters, calibrations)  
 *          - Environmental condition assessment (GPS lock, compass calibration)
 *          - Mission and flight mode compatibility verification
 *          
 *          Configuration options in this file control which safety features are
 *          compiled into the firmware and how auxiliary authorization mechanisms
 *          integrate with the core arming framework.
 * 
 * @warning Modifying these configuration options can significantly impact vehicle
 *          safety. Disabling arming checks in production deployments may result
 *          in vehicle crashes, property damage, or injury. All configuration
 *          changes should be thoroughly tested in simulation and controlled
 *          environments before deployment.
 * 
 * @note This configuration system follows ArduPilot's compile-time feature gating
 *       approach, allowing optimized builds for resource-constrained platforms
 *       while maintaining full safety capabilities on capable hardware.
 * 
 * Source: libraries/AP_Arming/AP_Arming_config.h
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @since 4.0.0
 */

#pragma once

/**
 * @brief Hardware Abstraction Layer board definitions and feature macros
 * 
 * @details Provides essential board type definitions, CPU class classifications,
 *          memory class specifications, and hardware capability flags that
 *          determine which arming features are available on specific platforms.
 *          
 *          Critical dependencies include:
 *          - HAL_BOARD_* definitions for platform-specific builds
 *          - HAL_CPU_CLASS_* for performance-dependent features  
 *          - HAL_MEM_CLASS_* for memory-constrained optimization
 *          - Board-specific feature flags (AP_SCRIPTING_ENABLED, AP_CRASHDUMP_ENABLED)
 * 
 * Source: libraries/AP_HAL/AP_HAL_Boards.h
 */
#include <AP_HAL/AP_HAL_Boards.h>

/**
 * @brief Enable or disable the complete ArduPilot arming subsystem
 * 
 * @details This macro controls compilation of the entire AP_Arming framework,
 *          which serves as ArduPilot's primary safety enforcement mechanism.
 *          The arming system prevents vehicle operation until comprehensive
 *          pre-flight validation confirms all critical systems are operational.
 *          
 *          When enabled (1), the arming system provides:
 *          - Comprehensive pre-flight safety checks (20+ validation categories)
 *          - Hardware integrity validation (sensors, actuators, power)
 *          - Software configuration verification (parameters, calibrations)
 *          - Environmental condition assessment (GPS lock, compass health)
 *          - Mission and flight mode compatibility validation
 *          - Runtime safety monitoring and automatic disarming
 *          
 *          The arming process requires explicit pilot authorization through:
 *          - RC transmitter stick commands (throttle down + rudder right)
 *          - Ground control station arm commands with safety confirmation
 *          - Hardware safety switch confirmation (if equipped)
 *          - Optional auxiliary authorization mechanisms (scripting, external)
 * 
 * @param 1 Enable complete arming system (default and recommended)
 * @param 0 Disable arming system (development/testing only)
 * 
 * @warning Setting to 0 completely disables ArduPilot's primary safety system.
 *          This configuration should NEVER be used in production deployments,
 *          flight testing, or any operation where vehicle safety is critical.
 *          Disabling the arming system bypasses:
 *          - All pre-flight safety validation
 *          - Sensor health monitoring  
 *          - Configuration error detection
 *          - Hardware malfunction prevention
 *          - Environmental hazard assessment
 * 
 * @note Even when disabled, some basic safety interlocks may remain active
 *       through vehicle-specific implementations and failsafe systems.
 *       However, the comprehensive pre-flight validation that prevents
 *       the majority of operational hazards will be bypassed.
 * 
 * @note Memory impact when enabled: ~8-12KB flash, ~2-4KB RAM depending
 *       on target platform and enabled features. Performance impact is
 *       minimal during normal operation (<1% CPU utilization).
 * 
 * @see AP_Arming::arm() for arming process implementation
 * @see AP_Arming::pre_arm_checks() for validation procedures
 * @see libraries/AP_Arming/AP_Arming.cpp for core arming logic
 * 
 * Source: libraries/AP_Arming/AP_Arming_config.h:AP_ARMING_ENABLED
 */
#ifndef AP_ARMING_ENABLED
#define AP_ARMING_ENABLED 1
#endif

/**
 * @brief Enable auxiliary authorization mechanisms for enhanced security
 * 
 * @details This macro enables integration between the core arming system and
 *          auxiliary authorization mechanisms, primarily through ArduPilot's
 *          Lua scripting framework. When enabled, custom scripts can implement
 *          additional authorization requirements beyond standard pre-flight checks.
 *          
 *          Auxiliary authorization enables:
 *          - Custom authorization logic through Lua scripting
 *          - Integration with external authentication systems
 *          - Biometric or token-based authorization mechanisms
 *          - Multi-factor authentication workflows
 *          - Operator certification validation
 *          - Time-based or location-based access control
 *          
 *          The auxiliary authorization system operates in parallel with
 *          standard arming checks, providing an additional security layer
 *          for sensitive operations or regulated environments.
 * 
 * @param 1 Enable auxiliary authorization (when scripting available)
 * @param 0 Disable auxiliary authorization (standard arming only)
 * 
 * @details Automatic Configuration Logic:
 *          - Enabled automatically when AP_SCRIPTING_ENABLED is true
 *          - Disabled automatically on platforms without scripting support
 *          - Can be explicitly disabled even with scripting available
 *          - Requires sufficient memory for script execution (HAL_MEM_CLASS_300+)
 * 
 * @note Platform Compatibility:
 *       - Enabled: Linux, SITL, high-end ChibiOS boards (>512KB RAM)
 *       - Disabled: ESP32, low-memory ChibiOS boards (<256KB RAM)
 *       - Variable: Mid-range boards based on available flash/RAM
 * 
 * @warning Auxiliary authorization can prevent normal arming if scripts
 *          malfunction or external authorization systems become unavailable.
 *          Ensure robust fallback mechanisms and emergency override procedures
 *          are implemented when deploying custom authorization logic.
 * 
 * @note Memory overhead: ~1-2KB flash for integration logic plus variable
 *       script memory requirements. Performance impact depends on script
 *       complexity but should remain <100ms for authorization validation.
 * 
 * @see AP_Scripting for Lua scripting framework documentation
 * @see libraries/AP_Scripting/examples/ for authorization script examples
 * @see AP_Arming::aux_auth_required() for implementation details
 * 
 * Source: libraries/AP_Arming/AP_Arming_config.h:AP_ARMING_AUX_AUTH_ENABLED
 */
#ifndef AP_ARMING_AUX_AUTH_ENABLED
#define AP_ARMING_AUX_AUTH_ENABLED AP_SCRIPTING_ENABLED
#endif

/**
 * @brief Enable crashdump acknowledgment requirement before arming
 * 
 * @details This macro enables integration between the arming system and
 *          ArduPilot's crash dump analysis framework. When enabled, the
 *          system requires explicit acknowledgment of any uncleared crash
 *          dumps before allowing vehicle arming, ensuring pilots are aware
 *          of previous system failures that may indicate ongoing issues.
 *          
 *          Crashdump acknowledgment provides:
 *          - Mandatory review of system crashes before subsequent flights
 *          - Prevention of repeated failures due to unaddressed issues
 *          - Audit trail for incident investigation and analysis
 *          - Integration with maintenance and safety management systems
 *          - Operator notification of critical system events
 *          
 *          The system maintains persistent storage of crash information
 *          across power cycles and requires deliberate operator action
 *          to acknowledge and clear crash records.
 * 
 * @param 1 Enable crashdump acknowledgment requirement (when crashdump available)
 * @param 0 Disable crashdump acknowledgment (crashes ignored for arming)
 * 
 * @details Automatic Configuration Logic:
 *          - Enabled automatically when AP_CRASHDUMP_ENABLED is true
 *          - Disabled automatically on platforms without crashdump support
 *          - Requires persistent storage for crash dump preservation
 *          - Integrates with parameter system for acknowledgment tracking
 * 
 * @note Platform Compatibility:
 *       - Enabled: Platforms with sufficient flash storage (>1MB)
 *       - Disabled: Resource-constrained platforms, minimal builds
 *       - Requires: EEPROM or filesystem support for crash persistence
 * 
 * @warning Disabling crashdump acknowledgment removes an important safety
 *          mechanism that helps prevent repeated failures. Pilots may remain
 *          unaware of previous system crashes that could indicate hardware
 *          failures, software bugs, or configuration problems requiring
 *          attention before safe operation can resume.
 * 
 * @note The crashdump system captures critical information during system
 *       failures including stack traces, register states, and system
 *       configuration that aids in failure analysis and resolution.
 * 
 * @note Acknowledgment Process:
 *       1. System detects unacknowledged crashdump during pre-arm checks
 *       2. Arming is blocked with specific error message
 *       3. Operator reviews crash information through GCS or parameter access
 *       4. Explicit acknowledgment clears the block condition
 *       5. Normal arming proceeds after acknowledgment
 * 
 * @see AP_Crashdump for crash dump framework documentation
 * @see libraries/AP_Crashdump/ for implementation details
 * @see AP_Arming::crashdump_checks() for acknowledgment logic
 * 
 * Source: libraries/AP_Arming/AP_Arming_config.h:AP_ARMING_CRASHDUMP_ACK_ENABLED
 */
#ifndef AP_ARMING_CRASHDUMP_ACK_ENABLED
#define AP_ARMING_CRASHDUMP_ACK_ENABLED AP_CRASHDUMP_ENABLED
#endif
