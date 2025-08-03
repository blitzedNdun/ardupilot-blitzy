# AP_Vehicle Parameter System Integration

## Overview

The AP_Vehicle parameter system provides comprehensive parameter management, storage, and validation for all ArduPilot vehicle types. This system integrates the AP_Param framework with vehicle-specific requirements to enable persistent configuration storage, automatic migration across firmware versions, and robust parameter validation throughout the vehicle lifecycle.

**Source Reference**: Based on analysis of `libraries/AP_Vehicle/Parameters.cpp` and `libraries/AP_Vehicle/AP_Vehicle.h`

## Architecture and Integration

### Core Components

The parameter system integration within AP_Vehicle consists of several interconnected components:

```mermaid
graph TB
    subgraph "Vehicle Initialization"
        A[AP_Vehicle Constructor] --> B[AP_Param::setup_object_defaults]
        B --> C[var_info[] Processing]
        C --> D[Parameter Tree Creation]
    end
    
    subgraph "Parameter Loading"
        E[load_parameters] --> F[Format Version Check]
        F --> G{Version Match?}
        G -->|No| H[EEPROM Erase & Migration]
        G -->|Yes| I[AP_Param::load_all]
        H --> I
        I --> J[Runtime Parameter Access]
    end
    
    subgraph "Persistence Layer"
        K[EEPROM/Flash Storage] --> L[StorageManager]
        L --> M[Parameter Validation]
        M --> N[Checksum Verification]
    end
    
    D --> E
    J --> K
```

### Parameter Tree Structure

The AP_Vehicle parameter system organizes parameters in a hierarchical tree structure defined by the `var_info[]` static array:

| Component | Description | Storage Location | Access Pattern |
|-----------|-------------|------------------|----------------|
| **Base Vehicle Parameters** | Common parameters shared across all vehicle types | Direct storage in AP_Vehicle class | Global vehicle-wide access |
| **Subsystem Parameters** | Library-specific parameters (GPS, compass, etc.) | Grouped object references | Namespace-organized access |
| **Vehicle-Specific Parameters** | Parameters unique to each vehicle type | Vehicle class extensions | Type-specific validation |

## Parameter Registration and Initialization

### Constructor Integration

The AP_Vehicle constructor performs critical parameter system initialization:

```cpp
/**
 * @brief Parameter system initialization during vehicle construction
 * 
 * Called automatically during global object construction before main() execution.
 * Establishes the foundation for all parameter operations throughout vehicle lifecycle.
 */
AP_Vehicle::AP_Vehicle() {
    if (_singleton) {
        AP_HAL::panic("Too many Vehicles");
    }
    // Critical parameter system setup
    AP_Param::setup_object_defaults(this, var_info);
    _singleton = this;
}
```

**Key Operations Performed**:
1. **Singleton Validation**: Ensures only one vehicle instance exists
2. **Parameter Metadata Processing**: Registers all parameter definitions from `var_info[]`
3. **Default Value Establishment**: Initializes parameter default values and constraints
4. **Storage Mapping**: Creates the mapping between parameter names and storage locations

### Parameter Tree Definition

The `var_info[]` array defines the complete parameter structure:

```cpp
/**
 * @brief Static parameter metadata array defining vehicle parameter hierarchy
 * 
 * This array provides comprehensive parameter organization with type safety,
 * validation rules, and storage optimization across all vehicle subsystems.
 */
const struct AP_Param::GroupInfo AP_Vehicle::var_info[] = {
    // Board configuration and hardware settings
    AP_GROUPINFO("BRD", 0, AP_Vehicle, BoardConfig, 0),
    
    // Scheduler and timing parameters  
    #if AP_SCHEDULER_ENABLED
    AP_GROUPINFO("SCH", 1, AP_Vehicle, scheduler, 0),
    #endif
    
    // Core sensor systems with grouped parameters
    #if AP_GPS_ENABLED
    AP_GROUPINFO("GPS", 2, AP_Vehicle, gps, 0),
    #endif
    
    AP_GROUPINFO("BARO", 3, AP_Vehicle, barometer, 0),
    
    #if AP_COMPASS_ENABLED  
    AP_GROUPINFO("COMPASS", 4, AP_Vehicle, compass, 0),
    #endif
    
    // Communication and telemetry systems
    #if AP_SERIALMANAGER_ENABLED
    AP_GROUPINFO("SERIAL", 5, AP_Vehicle, serial_manager, 0),
    #endif
    
    // Advanced systems with feature gating
    #if HAL_LOGGING_ENABLED
    AP_GROUPINFO("LOG", 6, AP_Vehicle, logger, 0),
    #endif
    
    // Notification and user interface
    AP_GROUPINFO("NTF", 7, AP_Vehicle, notify, 0),
each    
    // Termination marker
    AP_GROUPEND
};
```

## Parameter Loading and Persistence

### Format Version Management

ArduPilot implements sophisticated firmware version tracking to handle parameter schema evolution:

```cpp
/**
 * @brief Parameter loading with automatic firmware migration support
 * 
 * @param format_version Current firmware format version parameter
 * @param expected_format_version Version expected by this firmware build
 * 
 * @details Implements destructive migration when parameter schemas change
 * between firmware versions, ensuring parameter compatibility and preventing
 * undefined behavior from incompatible parameter formats.
 */
void AP_Vehicle::load_parameters(AP_Int16 &format_version, 
                                const uint16_t expected_format_version) {
    // Version compatibility detection
    if (!format_version.load() || format_version != expected_format_version) {
        // CRITICAL: Complete parameter reset for schema changes
        hal.console->printf("Firmware change: erasing EEPROM...\n");
        
        // Two-stage erasure for complete cleanup
        StorageManager::erase();      // Storage layout and partitions
        AP_Param::erase_all();       // Parameter data and indices
        
        // Establish new baseline version
        format_version.set_and_save(expected_format_version);
        hal.console->printf("done.\n");
    }
    
    // Ensure runtime version consistency
    format_version.set_default(expected_format_version);
    
    // Load all parameters from persistent storage
    AP_Param::load_all();
}
```

### Parameter Migration Scenarios

The system handles multiple migration scenarios:

| Scenario | Trigger Condition | Action Taken | Recovery Method |
|----------|------------------|--------------|-----------------|
| **First Boot** | `format_version.load() == false` | Complete EEPROM initialization | Default parameter values loaded |
| **Firmware Upgrade** | `format_version != expected_version` | Destructive parameter reset | Factory defaults with user reconfiguration |
| **Parameter Corruption** | Load failure or checksum mismatch | Selective parameter reset | Individual parameter defaults |
| **Version Downgrade** | Lower version number detected | Complete system reset | Manual reconfiguration required |

## Parameter Validation and Range Checking

### Multi-Layer Validation Framework

Parameter validation occurs at multiple system levels:

```cpp
/**
 * @brief Parameter validation hierarchy ensuring safe vehicle operation
 * 
 * Validation occurs at multiple stages to prevent invalid configurations
 * that could compromise vehicle safety or operational capability.
 */

// 1. Type-level validation (compile-time)
AP_Int16 param_example{
    AP_PARAM_KEY_DUMP,  // Parameter key for storage identification
    0,                  // Default value
    0,                  // Minimum allowed value  
    32767              // Maximum allowed value
};

// 2. Range validation (runtime)
bool validate_parameter_range(float value, float min_val, float max_val) {
    if (value < min_val || value > max_val) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Parameter value %.2f outside valid range [%.2f, %.2f]", 
                       value, min_val, max_val);
        return false;
    }
    return true;
}

// 3. Cross-parameter validation (system-level)
bool validate_system_configuration() {
    // Example: GPS-dependent parameter validation
    if (current_mode_requires_mission() && !gps.status() >= GPS_OK_FIX_3D) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, 
                       "GPS required for current configuration");
        return false;
    }
    return true;
}
```

### Validation Integration Points

Parameter validation integrates with multiple system components:

- **Pre-arm Checks**: Parameters validated before vehicle arming
- **Mode Transitions**: Configuration checked during flight mode changes  
- **Mission Upload**: Mission-related parameters validated during mission planning
- **Real-time Monitoring**: Continuous validation during vehicle operation

## Adding New Parameters

### Step-by-Step Parameter Addition Guide

#### 1. Parameter Declaration

Add parameter declaration to the appropriate class header:

```cpp
/**
 * @brief Example parameter addition to AP_Vehicle or derived class
 * 
 * Parameters should be declared with descriptive names and appropriate
 * data types based on their intended use and range requirements.
 */
class AP_Vehicle {
    // Existing parameters...
    
    // New parameter example with comprehensive documentation
    AP_Float example_control_gain;  // Control system gain parameter
    AP_Int16 example_timeout_ms;    // Timeout in milliseconds
    AP_Int8  example_enable_flag;   // Boolean enable/disable flag
};
```

#### 2. Parameter Metadata Definition

Add parameter to the `var_info[]` array with complete metadata:

```cpp
const struct AP_Param::GroupInfo AP_Vehicle::var_info[] = {
    // Existing parameter definitions...
    
    // @Param: EXAMPLE_GAIN
    // @DisplayName: Example Control Gain
    // @Description: Proportional gain for example control algorithm affecting response characteristics and stability margins
    // @Range: 0.1 2.0
    // @Increment: 0.1
    // @Units: 1/s
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("EXAMPLE_GAIN", 25, AP_Vehicle, example_control_gain, 1.0f),
    
    // @Param: EXAMPLE_TIMEOUT
    // @DisplayName: Example Operation Timeout
    // @Description: Maximum time allowed for example operation before timeout failure is declared
    // @Range: 100 10000
    // @Increment: 100
    // @Units: ms
    // @User: Standard  
    // @RebootRequired: False
    AP_GROUPINFO("EXAMPLE_TIMEOUT", 26, AP_Vehicle, example_timeout_ms, 1000),
    
    // @Param: EXAMPLE_ENABLE
    // @DisplayName: Example Feature Enable
    // @Description: Enable or disable example feature functionality
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    // @RebootRequired: True
    AP_GROUPINFO("EXAMPLE_ENABLE", 27, AP_Vehicle, example_enable_flag, 0),
    
    AP_GROUPEND
};
```

#### 3. Parameter Initialization

Initialize parameters in the vehicle constructor or initialization methods:

```cpp
/**
 * @brief Parameter initialization during vehicle setup
 * 
 * Ensures parameters are properly initialized with safe default values
 * and validated against operational constraints.
 */
void ExampleVehicle::init_parameters() {
    // Explicit default value setting (optional - defaults from var_info used)
    example_control_gain.set_default(1.0f);
    example_timeout_ms.set_default(1000);
    example_enable_flag.set_default(0);
    
    // Parameter validation during initialization
    if (example_control_gain < 0.1f || example_control_gain > 2.0f) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Invalid EXAMPLE_GAIN: %.2f", 
                       example_control_gain.get());
        example_control_gain.set_and_save(1.0f);  // Reset to safe default
    }
}
```

#### 4. Parameter Usage in Code

Access parameters safely throughout the codebase:

```cpp
/**
 * @brief Safe parameter access patterns for runtime operation
 * 
 * Demonstrates proper parameter usage with validation and error handling
 * to ensure robust operation across all system conditions.
 */
void update_example_controller() {
    // Direct parameter access (cached value)
    float gain = example_control_gain.get();
    uint16_t timeout = example_timeout_ms.get();
    bool enabled = example_enable_flag.get();
    
    // Conditional operation based on parameter state
    if (enabled && gain > 0.0f) {
        // Use parameters in control algorithm
        float control_output = gain * error_signal;
        
        // Check for timeout conditions
        if (operation_duration_ms > timeout) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Example operation timeout after %u ms", timeout);
            abort_example_operation();
        }
    }
}

/**
 * @brief Parameter change notification handler
 * 
 * Responds to parameter changes during operation with appropriate
 * validation and system reconfiguration.
 */
void handle_parameter_change(const char* param_name) {
    if (strcmp(param_name, "EXAMPLE_GAIN") == 0) {
        float new_gain = example_control_gain.get();
        if (validate_control_gain(new_gain)) {
            reconfigure_controller(new_gain);
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Control gain updated to %.2f", new_gain);
        } else {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "Invalid control gain %.2f - reverting", new_gain);
            example_control_gain.load();  // Reload previous valid value
        }
    }
}
```

### Parameter Documentation Standards

Each parameter must include comprehensive documentation using standardized @Param tags:

| Tag | Purpose | Example | Requirements |
|-----|---------|---------|--------------|
| **@Param** | Parameter name | `EXAMPLE_GAIN` | Must match var_info declaration |
| **@DisplayName** | Human-readable name | `Example Control Gain` | Clear, descriptive, <50 characters |
| **@Description** | Detailed explanation | Complete functional description | Explain impact on vehicle behavior |
| **@Range** | Valid value range | `0.1 2.0` | Include minimum and maximum values |
| **@Increment** | UI increment step | `0.1` | Appropriate for parameter precision |
| **@Units** | Parameter units | `1/s`, `ms`, `degrees` | Standard engineering units |
| **@User** | Access level | `Standard`, `Advanced` | Match complexity and safety criticality |
| **@RebootRequired** | Restart needed | `True`, `False` | True if change requires system restart |

## Parameter Backup and Restoration

### Parameter Export and Import

ArduPilot provides comprehensive parameter backup capabilities:

```cpp
/**
 * @brief Parameter backup and restoration procedures
 * 
 * Enables safe parameter configuration management with backup and restore
 * capabilities for operational resilience and configuration management.
 */

// Export current parameter configuration
void export_parameters_to_file(const char* filename) {
    // Implementation typically handled by ground control station
    // Parameters written in human-readable format:
    // EXAMPLE_GAIN,1.25
    // EXAMPLE_TIMEOUT,1500  
    // EXAMPLE_ENABLE,1
}

// Validate parameter file before import
bool validate_parameter_file(const char* filename) {
    // Check file format, parameter names, and value ranges
    // Prevent import of incompatible or dangerous configurations
    return true;  // Simplified for documentation
}

// Import parameters with safety validation
bool import_parameters_from_file(const char* filename) {
    if (!validate_parameter_file(filename)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Invalid parameter file format");
        return false;
    }
    
    // Load parameters with validation
    // Apply changes incrementally with rollback capability
    // Verify system stability after parameter changes
    
    gcs().send_text(MAV_SEVERITY_INFO, "Parameters imported successfully");
    return true;
}
```

### Emergency Parameter Recovery

Critical parameter recovery procedures for system reliability:

```cpp
/**
 * @brief Emergency parameter recovery procedures
 * 
 * Provides multiple recovery mechanisms for parameter corruption or
 * invalid configurations that prevent normal vehicle operation.
 */

// Factory reset to default parameters
void factory_reset_parameters() {
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Performing factory parameter reset");
    
    // Complete parameter erasure
    AP_Param::erase_all();
    StorageManager::erase();
    
    // Reload defaults from firmware
    AP_Param::load_defaults_file();  // If available
    
    // Force system restart for clean initialization
    hal.scheduler->reboot(false);
}

// Selective parameter reset for specific subsystems
void reset_subsystem_parameters(const char* subsystem_prefix) {
    // Reset only parameters matching the specified prefix
    // Example: reset_subsystem_parameters("GPS") resets GPS_* parameters
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Resetting %s subsystem parameters", subsystem_prefix);
    
    // Implementation would iterate through parameter tree
    // and reset matching parameters to default values
}

// Parameter corruption recovery
void recover_from_parameter_corruption() {
    // Detect corruption through checksum validation
    if (detect_parameter_corruption()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Parameter corruption detected");
        
        // Attempt selective recovery first
        recover_critical_parameters();
        
        // If unsuccessful, perform complete reset
        if (verify_parameter_integrity() == false) {
            factory_reset_parameters();
        }
    }
}
```

## Best Practices and Guidelines

### Parameter Design Principles

1. **Safety First**: Parameters affecting vehicle safety must have safe defaults and comprehensive validation
2. **Clear Naming**: Use descriptive names following ArduPilot naming conventions  
3. **Appropriate Granularity**: Balance configurability with system complexity
4. **Documentation Quality**: Provide comprehensive documentation for all parameters
5. **Validation Rigor**: Implement thorough validation at multiple system levels

### Parameter Management Guidelines

#### During Development
- Test parameter changes across complete operational envelope
- Validate parameter interactions and dependencies
- Ensure parameter defaults enable safe vehicle operation
- Document parameter impact on system behavior thoroughly

#### During Operation  
- Monitor parameter changes and their effects on vehicle performance
- Maintain parameter backups before making significant changes
- Validate parameter modifications in safe test environments first
- Use parameter logs for troubleshooting and performance analysis

#### During Maintenance
- Review parameter configurations during routine maintenance
- Update parameter documentation as system capabilities evolve
- Validate parameter file integrity during system updates
- Maintain parameter change history for configuration management

### Common Parameter Pitfalls

| Issue | Description | Prevention | Recovery |
|-------|-------------|------------|----------|
| **Invalid Range** | Parameter outside safe operational limits | Implement comprehensive validation | Reset to safe default value |
| **Dependency Conflicts** | Parameters creating incompatible system states | Cross-parameter validation | System-level configuration check |
| **Performance Impact** | Parameters causing system overload | Performance testing | Parameter optimization or limits |
| **Safety Violations** | Parameters compromising vehicle safety | Safety-focused validation | Immediate safe mode activation |

## Conclusion

The AP_Vehicle parameter system provides a robust, scalable foundation for vehicle configuration management across all ArduPilot platforms. By following established patterns for parameter integration, validation, and documentation, developers can safely extend vehicle capabilities while maintaining system reliability and operational safety.

The system's automatic migration capabilities, comprehensive validation framework, and recovery mechanisms ensure that parameter management remains reliable across firmware updates and operational scenarios. Proper implementation of parameter documentation and validation is essential for maintaining the high safety and reliability standards expected in autonomous vehicle systems.

**Key Success Factors**:
- Comprehensive parameter validation at multiple system levels  
- Clear documentation following ArduPilot standards
- Safe default values enabling vehicle operation
- Robust backup and recovery mechanisms
- Thorough testing across all operational conditions

This parameter system integration enables ArduPilot to maintain configuration flexibility while ensuring the safety and reliability critical for autonomous vehicle operations across diverse applications and operational environments.