# ArduPilot Parameter Documentation Guide

## Overview

This guide establishes comprehensive standards for documenting parameters throughout the ArduPilot codebase using the existing `@Param` tag system. ArduPilot uses over 1,000 configurable parameters across its vehicle types, and proper documentation is essential for safe operation, effective tuning, and developer understanding.

## Purpose and Scope

### Documentation Objectives

This guide ensures that all ArduPilot parameters have:
- **Clear, comprehensive descriptions** explaining purpose and behavior
- **Complete metadata** including units, ranges, and safety considerations
- **Contextual information** about interactions with other parameters
- **Safety-critical documentation** for parameters affecting vehicle operation
- **Consistent formatting** across all parameter definitions

### Integration with Existing Systems

Parameter documentation integrates seamlessly with:
- **AP_Param System**: Existing parameter storage and management framework
- **Ground Control Stations**: Mission Planner, QGroundControl parameter interfaces
- **Wiki Documentation**: Automated parameter reference generation
- **Developer Tools**: Parameter validation and testing frameworks

## Enhanced @Param Tag Standards

### Core Documentation Tags

#### @Param (Required)
The parameter name as used in the codebase.
```cpp
// @Param: SPIN_MIN
```

#### @DisplayName (Required)
User-friendly name displayed in ground control stations.
```cpp
// @DisplayName: Motor Spin Minimum
```

#### @Description (Required)
Comprehensive description explaining the parameter's purpose, behavior, and effects.

**Enhanced Requirements:**
- **Minimum 15 words** for complete context
- **Explain the "why"** not just the "what"
- **Include behavioral details** and operational context
- **Reference related parameters** when applicable

```cpp
// @Description: Point at which the thrust starts expressed as a number from 0 to 1 in the entire output range. This value determines when motors begin producing meaningful thrust and should be set higher than MOT_SPIN_ARM to ensure smooth motor startup and prevent stalling. Increasing this value improves low-throttle control authority but reduces maximum available thrust.
```

#### @Range (Required for Numeric Parameters)
Valid parameter range with inclusive minimum and maximum values.
```cpp
// @Range: 0.0 0.25
```

#### @Units (Required When Applicable)
Physical units using standard abbreviations.

**Standard Unit Abbreviations:**
- `s` - seconds
- `ms` - milliseconds  
- `Hz` - hertz
- `deg` - degrees
- `rad` - radians
- `m` - meters
- `cm` - centimeters
- `mm` - millimeters
- `m/s` - meters per second
- `m/s/s` - meters per second squared
- `V` - volts
- `A` - amperes
- `W` - watts
- `PWM` - PWM microseconds
- `RPM` - revolutions per minute
- `%` - percentage

```cpp
// @Units: Hz
```

### Enhanced Metadata Tags

#### @User (Required)
Specifies the intended user skill level with safety considerations.

**User Levels:**
- `Standard`: Basic parameters for typical users
- `Advanced`: Parameters requiring technical understanding
- `Developer`: Internal parameters for development/debugging

```cpp
// @User: Advanced
```

#### @Values (Enhanced for Predefined Options)
Enumerated values with descriptive labels and optional vehicle-specific variants.

**Standard Format:**
```cpp
// @Values: 0:Disabled, 1:Enabled, 2:Auto
```

**Vehicle-Specific Format:**
```cpp
// @Values{Copter}: 0:Disabled, 1:Learn, 2:Learn and Save
// @Values{Plane}: 0:Disabled, 1:Learn Only
// @Values{Sub}: 0:Disabled
```

**Enhanced Descriptive Values:**
```cpp
// @Values: 0:Conservative (Reduced Performance), 1:Balanced (Recommended), 2:Aggressive (Expert Only)
```

#### @Increment (Recommended for Tuning Parameters)
Recommended adjustment increment for safe parameter tuning.
```cpp
// @Increment: 0.01
```

#### @RebootRequired (When Applicable)
Indicates parameters requiring system restart to take effect.
```cpp
// @RebootRequired: True
```

### New Safety-Critical Documentation Tags

#### @Safety (Required for Safety-Critical Parameters)
Documents safety implications, failure modes, and operational risks.

```cpp
// @Safety: CRITICAL - Incorrect values can cause motor stall and loss of control. Test thoroughly in controlled environment. Values too low may prevent motor startup, values too high reduce control authority and maximum thrust.
```

**Safety Levels:**
- `CRITICAL`: Parameter errors can cause loss of control or vehicle damage
- `HIGH`: Parameter errors can cause degraded performance or mission failure
- `MEDIUM`: Parameter errors cause minor performance issues
- `LOW`: Parameter errors have minimal operational impact

#### @Interaction (When Applicable)
Documents relationships with other parameters and system components.

```cpp
// @Interaction: Must be set higher than MOT_SPIN_ARM. Affects MOT_SPIN_MAX effective range. Interacts with battery voltage compensation (MOT_BAT_VOLT_MIN/MAX). Changes require re-tuning attitude control gains.
```

#### @TuningTips (Recommended for Performance Parameters)
Provides practical tuning guidance and best practices.

```cpp
// @TuningTips: Start with default value. Increase gradually in 0.01 increments while monitoring motor temperatures. Higher values improve low-throttle response but reduce battery life. Optimal value depends on motor/propeller combination and vehicle weight.
```

### Conditional and Vehicle-Specific Documentation

#### Vehicle-Specific Parameters
Use frame-specific macros and conditional documentation:

```cpp
#if AP_MOTORS_FRAME_TRICOPTER_ENABLED
// @Param: YAW_SV_ANGLE
// @DisplayName: Yaw Servo Maximum Lean Angle
// @Description: Maximum lean angle for yaw servo in tricopter configurations. This parameter controls the mechanical limits of the tail servo and directly affects yaw authority and response rate. Exceeding the mechanical servo limits can cause binding and servo damage.
// @Range: 5 80
// @Units: deg
// @Increment: 1
// @User: Standard
// @Safety: MEDIUM - Values exceeding servo mechanical limits can cause binding and damage
// @TuningTips: Set to 90% of actual servo mechanical limit. Higher values increase yaw authority but may cause servo binding.
AP_GROUPINFO_FRAME("YAW_SV_ANGLE", 35, AP_MotorsMulticopter, _yaw_servo_angle_max_deg, 30, AP_PARAM_FRAME_TRICOPTER),
#endif
```

#### Build-Conditional Parameters
Document parameters that depend on compile-time features:

```cpp
#if HAL_WITH_ESK32
// @Param: ESC_TELEM
// @DisplayName: ESC Telemetry Enable
// @Description: Enables bidirectional ESC telemetry for motor health monitoring, temperature tracking, and performance optimization. Requires ESCs with telemetry capability and compatible protocols (DShot, UAVCAN). Provides real-time RPM, current, voltage, and temperature data for each motor.
// @Values: 0:Disabled, 1:DShot Telemetry, 2:UAVCAN ESC
// @User: Advanced
// @Safety: LOW - Telemetry failure does not affect motor operation
// @Interaction: Requires DShot or UAVCAN protocol selection (MOT_PWM_TYPE)
AP_GROUPINFO("ESC_TELEM", 43, AP_MotorsMulticopter, _esc_telemetry, 0),
#endif
```

## Parameter Group Documentation

### Grouping Related Parameters

Parameters should be logically grouped with clear hierarchical documentation:

```cpp
// Motor Control Group - Core motor mixing and output parameters
// This group contains fundamental parameters controlling motor behavior,
// thrust curves, and safety limits. All parameters in this group 
// interact and should be considered together during tuning.

// Motor Spin Subgroup - Controls motor startup and idle behavior
// @Param: SPIN_ARM
// @Param: SPIN_MIN  
// @Param: SPIN_MAX

// Battery Compensation Subgroup - Voltage and current-based thrust adjustment
// @Param: BAT_VOLT_MIN
// @Param: BAT_VOLT_MAX
// @Param: BAT_CURR_MAX
```

### Nested Parameter Groups

Document subgroups using AP_SUBGROUPINFO:

```cpp
// @Param: THR_LIN_
// @DisplayName: Thrust Linearization Group
// @Description: Parameters controlling thrust curve linearization, battery compensation, and motor spin limits. These parameters work together to provide consistent thrust response across different battery voltages and motor configurations.
AP_SUBGROUPINFO(thr_lin, "THR_LIN_", 8, AP_MotorsMulticopter, AP_Motors_Thrust_Linearization),
```

## Implementation Examples

### Standard Parameter Documentation

```cpp
// @Param: HOVER_LEARN
// @DisplayName: Hover Throttle Learning
// @Description: Enables automatic learning and storage of hover throttle value during flight. When enabled, the system continuously monitors throttle input during stable hover conditions and updates the hover throttle estimate. This improves altitude hold performance and reduces pilot workload by automatically adapting to vehicle configuration changes, battery voltage variations, and environmental conditions.
// @Values{Copter}: 0:Disabled (Manual Hover Setting), 1:Learn Only (No Storage), 2:Learn and Save (Recommended)
// @Values{Plane}: 0:Disabled, 1:Learn Only, 2:Learn and Save  
// @Values{Sub}: 0:Disabled (Not Applicable)
// @User: Advanced
// @Safety: LOW - Learning failure does not affect flight safety
// @Interaction: Updates MOT_THST_HOVER automatically. Requires stable hover flight for accurate learning.
// @TuningTips: Enable learning mode for 5-10 flights to establish accurate hover point. Disable learning if hover point is manually optimized.
AP_GROUPINFO("HOVER_LEARN", 22, AP_MotorsMulticopter, _throttle_hover_learn, HOVER_LEARN_AND_SAVE),
```

### Safety-Critical Parameter Documentation

```cpp
// @Param: BAT_CURR_MAX
// @DisplayName: Maximum Motor Current Limit
// @Description: Maximum total current draw above which motor output is automatically limited to prevent battery damage and voltage sag. When current exceeds this threshold, the system reduces motor output proportionally to maintain current within safe limits. This protection prevents battery over-discharge, excessive voltage sag, and potential loss of control due to power system failure.
// @Range: 0 200
// @Units: A
// @User: Advanced  
// @Safety: CRITICAL - Incorrect setting can cause power system failure or inadequate current limiting. Set 10-20% below battery maximum continuous discharge rating.
// @Interaction: Works with MOT_BAT_VOLT_MIN/MAX for comprehensive power management. Affects all motor outputs simultaneously.
// @TuningTips: Monitor battery voltage during high-current maneuvers. Set to 80% of battery continuous rating for safety margin. Value of 0 disables current limiting.
AP_GROUPINFO("BAT_CURR_MAX", 12, AP_MotorsMulticopter, _batt_current_max, AP_MOTORS_BAT_CURR_MAX_DEFAULT),
```

### Complex Multi-Value Parameter Documentation

```cpp
// @Param: PWM_TYPE
// @DisplayName: Motor PWM Output Protocol
// @Description: Selects the communication protocol used to control motor ESCs. The choice affects update rates, precision, telemetry capability, and ESC compatibility. Standard PWM works with all ESCs but limits update rates. DShot protocols provide higher update rates, better noise immunity, and bidirectional communication for telemetry. OneShot protocols offer improved response times over standard PWM.
// @Values: 0:Normal PWM (50Hz-400Hz), 1:OneShot125 (1-2kHz), 2:OneShot42 (2-8kHz), 3:Brushed Motors, 4:DShot150 (150kHz Digital), 5:DShot300 (300kHz Digital), 6:DShot600 (600kHz Digital), 7:DShot1200 (1.2MHz Digital), 8:PWM Range (Custom ESCs), 9:PWM Angle (Servo Mode)
// @User: Advanced
// @RebootRequired: True
// @Safety: HIGH - Protocol mismatch can prevent motor operation or cause erratic behavior
// @Interaction: Affects MOT_PWM_MIN/MAX ranges. DShot protocols enable ESC telemetry. Higher rates require compatible ESCs and may increase electrical noise.
// @TuningTips: Start with Normal PWM for initial setup. Upgrade to DShot for improved performance and telemetry. Verify ESC compatibility before changing protocols.
AP_GROUPINFO("PWM_TYPE", 15, AP_MotorsMulticopter, _pwm_type, float(PWMType::NORMAL)),
```

## Documentation Quality Standards

### Completeness Checklist

For each parameter, verify:
- [ ] **Required tags present**: @Param, @DisplayName, @Description
- [ ] **Units specified** for physical quantities  
- [ ] **Range documented** for numeric parameters
- [ ] **User level appropriate** for parameter complexity
- [ ] **Safety implications assessed** and documented
- [ ] **Inter-parameter relationships** identified
- [ ] **Vehicle-specific behavior** noted when applicable
- [ ] **Tuning guidance provided** for performance parameters

### Writing Style Guidelines

**Clarity and Precision:**
- Use clear, technical language appropriate for the user level
- Avoid ambiguous terms like "optimal" or "better" without context
- Specify exact behaviors and effects
- Include quantitative guidance where possible

**Safety-First Approach:**
- Lead with safety implications for critical parameters
- Document failure modes and recovery procedures  
- Specify safe ranges and testing procedures
- Warn about parameter interactions that affect safety

**Practical Utility:**
- Provide actionable tuning guidance
- Include typical values and starting points
- Reference related parameters and subsystems
- Explain the "why" behind recommended settings

## Testing and Validation

### Parameter Documentation Review Process

1. **Technical Accuracy Review**
   - Verify parameter ranges against code implementation
   - Confirm unit specifications and conversions
   - Validate safety assessments and failure modes
   - Check inter-parameter relationship documentation

2. **User Experience Review**
   - Assess description clarity for target user level
   - Verify tuning guidance is practical and safe
   - Confirm ground control station display compatibility
   - Test parameter search and filtering functionality

3. **Safety Review**
   - Validate safety-critical parameter identification
   - Review failure mode documentation completeness
   - Assess adequacy of safety warnings and precautions
   - Verify testing and validation procedures

### Documentation Maintenance

**Version Control:**
- Document parameter changes in commit messages
- Update documentation for parameter additions/removals
- Maintain backward compatibility documentation
- Track parameter deprecation and migration paths

**Automated Validation:**
- Parameter range validation in unit tests
- Documentation completeness checking in CI
- Cross-reference validation between code and docs
- User level consistency verification

## Integration with Build System

### Conditional Documentation Generation

The documentation system supports conditional parameter inclusion:

```cpp
// Platform-specific parameters
#ifdef HAL_BUILD_AP_PERIPH
// @Param: CAN_PROTOCOL
// ... (CAN-specific documentation)
#endif

// Feature-specific parameters  
#if AP_BATTERY_ENABLED
// @Param: BATT_MONITOR
// ... (Battery monitoring documentation)
#endif
```

### Multi-Vehicle Parameter Variants

Handle vehicle-specific parameter behavior:

```cpp
// @Description{Copter}: Controls multirotor motor mixing and thrust distribution
// @Description{Plane}: Controls VTOL motor operation during hover and transition  
// @Description{Rover}: Not applicable - parameter ignored
```

## Migration and Legacy Support

### Updating Existing Parameters

When enhancing existing parameter documentation:

1. **Preserve existing functionality** - don't change parameter behavior
2. **Maintain backward compatibility** with ground control stations
3. **Document migration paths** for deprecated parameters
4. **Provide upgrade guidance** for parameter value changes

### Legacy Parameter Documentation

```cpp
// @Param: OLD_PARAM
// @DisplayName: Legacy Parameter (Deprecated)
// @Description: This parameter has been replaced by NEW_PARAM_GROUP. It remains for backward compatibility but will be removed in future versions. Please migrate to the new parameter structure for continued support.
// @Range: 0 100
// @User: Advanced
// @Deprecated: 4.6.0
// @ReplacedBy: NEW_PARAM_GROUP
AP_GROUPINFO("OLD_PARAM", 99, LegacyClass, _old_param, 0),
```

## Conclusion

Comprehensive parameter documentation is essential for ArduPilot's continued success as a professional-grade autonomous vehicle platform. By following these standards, we ensure that:

- **Users can safely configure** their vehicles with clear guidance
- **Developers understand** parameter interactions and dependencies  
- **Ground control stations** can provide effective user interfaces
- **Documentation remains current** with ongoing development
- **Safety is prioritized** in all parameter-related decisions

This documentation framework supports ArduPilot's mission to provide a reliable, open-source autopilot system that serves users from hobbyists to commercial operators across all vehicle types and applications.

---

*This guide is maintained by the ArduPilot development team and updated with each major release. For questions or suggestions, please use the ArduPilot discussion forum or GitHub issues.*