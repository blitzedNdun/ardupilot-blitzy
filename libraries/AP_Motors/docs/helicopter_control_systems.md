# ArduPilot Helicopter Control Systems

## Overview

ArduPilot provides comprehensive support for helicopter control systems across multiple aircraft configurations including single-rotor helicopters, dual-rotor (tandem, transverse, and intermeshing), and quad-rotor collective pitch helicopters. The helicopter control system implements advanced cyclic and collective pitch mixing, swashplate control mechanics, and specialized safety procedures designed for rotorcraft operations.

**Source Code Location**: `libraries/AP_Motors/`  
**Key Implementation Files**:
- `AP_MotorsHeli_Single.cpp/h` - Single rotor helicopter implementation
- `AP_MotorsHeli_Dual.cpp/h` - Dual rotor helicopter configurations  
- `AP_MotorsHeli_Quad.cpp/h` - Quad rotor collective pitch implementation
- `AP_MotorsHeli_Swash.cpp/h` - Swashplate control mechanics

## Architecture Overview

```mermaid
graph TB
    subgraph "Helicopter Control Architecture"
        A[AP_Vehicle Control Input] --> B[Helicopter Motor Library]
        B --> C{Helicopter Type}
        
        C -->|Single Rotor| D[AP_MotorsHeli_Single]
        C -->|Dual Rotor| E[AP_MotorsHeli_Dual]
        C -->|Quad Rotor| F[AP_MotorsHeli_Quad]
        
        D --> G[Main Rotor Swashplate]
        D --> H[Tail Rotor Control]
        
        E --> I[Swashplate 1]
        E --> J[Swashplate 2]
        E --> K[Rotor Speed Control]
        
        F --> L[Individual Blade Pitch]
        F --> M[Collective Control]
        
        G --> N[Servo Outputs]
        H --> N
        I --> N
        J --> N
        L --> N
        M --> N
    end
```

## Single Rotor Helicopter Control (AP_MotorsHeli_Single)

### Swashplate Control Mechanics

Single rotor helicopters use a swashplate mechanism to control the main rotor disc through cyclic and collective pitch inputs. The swashplate translates control inputs into complex three-dimensional rotor blade movements.

**Key Components:**
- **Main Rotor Swashplate**: Controls cyclic and collective pitch of main rotor blades
- **Tail Rotor System**: Provides anti-torque control and yaw authority
- **Rotor Speed Controller (RSC)**: Manages main rotor RPM

#### Swashplate Configuration Types

ArduPilot supports multiple swashplate configurations to accommodate different helicopter designs:

| Type | Servo Count | Description | Servo Positions |
|------|-------------|-------------|-----------------|
| **H3 Generic** | 3 | User-configurable servo positions | Customizable azimuth angles |
| **H3_120** | 3 | Standard 120° spacing | Left: -60°, Right: +60°, Rear: 180° |
| **H3_140** | 3 | 140° rear servo spacing | Left: -70°, Right: +70°, Rear: 180° |
| **H4_90** | 4 | Four servos at 90° spacing | Front/Rear: 0°/180°, Left/Right: ±90° |
| **H4_45** | 4 | Four servos at 45° spacing | Diagonal arrangement |

**Implementation Details** (Source: `AP_MotorsHeli_Swash.h`):
```cpp
enum SwashPlateType {
    SWASHPLATE_TYPE_H3 = 0,        // Generic 3-servo configuration
    SWASHPLATE_TYPE_H1,            // Single servo (rare configuration)
    SWASHPLATE_TYPE_H3_140,        // 140° rear servo spacing
    SWASHPLATE_TYPE_H3_120,        // Standard 120° servo spacing
    SWASHPLATE_TYPE_H4_90,         // 90° four-servo configuration
    SWASHPLATE_TYPE_H4_45          // 45° four-servo configuration
};
```

#### Collective and Cyclic Pitch Mixing

The swashplate control system implements CCPM (Cyclic Collective Pitch Mixing) to translate pilot inputs into servo commands:

**Control Inputs:**
- **Collective**: Vertical thrust control (all blades change pitch equally)
- **Cyclic Pitch**: Forward/backward control (longitudinal cyclic)
- **Cyclic Roll**: Left/right control (lateral cyclic)

**Mixing Algorithm** (Source: `AP_MotorsHeli_Swash.cpp`):
```cpp
void AP_MotorsHeli_Swash::calculate(float roll, float pitch, float collective)
{
    // Calculate servo outputs based on swashplate geometry
    for (uint8_t i = 0; i < _max_num_servos; i++) {
        if (_enabled[i]) {
            _output[i] = (_rollFactor[i] * roll) + 
                        (_pitchFactor[i] * pitch) + 
                        (_collectiveFactor[i] * collective);
        }
    }
}
```

### Tail Rotor Control Systems

ArduPilot supports multiple tail rotor configurations to accommodate different helicopter designs and performance requirements:

#### Tail Rotor Configuration Types

| Type | Description | Control Method | Applications |
|------|-------------|----------------|--------------|
| **Servo Only** | Traditional servo-controlled tail rotor pitch | PWM servo control | Standard helicopters |
| **Servo with External Gyro** | External gyro provides heading hold | Servo + external gyro unit | Improved stability |
| **Direct Drive Variable Pitch (DDVP)** | Motor-driven tail rotor with servo pitch | ESC + servo control | High-performance applications |
| **Direct Drive Fixed Pitch CW/CCW** | Fixed-pitch tail rotor with speed control | ESC speed control only | Simple, reliable systems |

**Parameter Configuration** (Source: `AP_MotorsHeli_Single.h`):
```cpp
enum class TAIL_TYPE {
    SERVO = 0,                      // Servo-controlled pitch only
    SERVO_EXTGYRO = 1,             // Servo with external gyro
    DIRECTDRIVE_VARPITCH = 2,      // Motor + servo variable pitch
    DIRECTDRIVE_FIXEDPITCH_CW = 3, // Fixed pitch clockwise
    DIRECTDRIVE_FIXEDPITCH_CCW = 4, // Fixed pitch counter-clockwise
    DIRECTDRIVE_VARPIT_EXT_GOV = 5  // Variable pitch with external governor
};
```

#### Collective-to-Yaw Compensation

Traditional helicopters experience torque coupling between collective pitch (main rotor thrust) and yaw due to main rotor torque changes. ArduPilot implements automatic compensation:

**Implementation** (Source: `AP_MotorsHeli_Single.cpp`):
```cpp
// Get yaw offset required to cancel out steady state main rotor torque
float AP_MotorsHeli_Single::get_yaw_offset(float collective)
{
    return _collective_yaw_scale * collective;
}
```

**Configuration Parameters:**
- `H_COLYAW`: Collective-to-yaw scaling factor
- `H_YAW_TRIM`: Fixed yaw trim offset
- Range: ±5.0 for most applications

### Advanced Features

#### Flybar vs. Flybarless Configuration

ArduPilot automatically adjusts control algorithms based on flybar configuration:

- **Flybar Mode**: Uses attitude controller optimized for mechanical stabilization
- **Flybarless Mode**: Direct attitude control with full authority

**Parameter**: `H_FLYBAR_MODE` (0=Flybarless, 1=Flybar)

#### Servo Linearization

Compensates for non-linear servo arm geometry to improve control precision:

**Configuration Requirements:**
1. Servo arm centered at neutral position (1500 μs)
2. Servo trim maintained near 1500 μs
3. Swashplate leveling through pitch links only

**Parameter**: `H_SW_LIN_SVO` (0=Disabled, 1=Enabled)

## Dual Rotor Helicopter Control (AP_MotorsHeli_Dual)

Dual rotor helicopters eliminate the need for a tail rotor by using two main rotors for both lift and yaw control. ArduPilot supports three dual rotor configurations.

### Configuration Types

#### Tandem Configuration
- **Layout**: Rotors positioned front and aft
- **Yaw Control**: Differential collective pitch between rotors
- **Roll Control**: Differential cyclic between rotors
- **Pitch Control**: Combined cyclic input to both rotors

**Applications**: Large transport helicopters (CH-47 Chinook style)

#### Transverse Configuration  
- **Layout**: Rotors positioned side by side
- **Yaw Control**: Differential collective pitch
- **Roll Control**: Combined cyclic input
- **Pitch Control**: Differential cyclic between rotors

**Applications**: Twin-rotor side-by-side helicopters

#### Intermeshing Configuration
- **Layout**: Rotors angled toward each other with overlapping discs
- **Yaw Control**: Differential collective with yaw reverser logic
- **Special Feature**: Automatic yaw reverser for improved control authority

**Applications**: K-MAX style intermeshing helicopters

### Dual Rotor Control Implementation

**Mode Selection** (Source: `AP_MotorsHeli_Dual.h`):
```cpp
#define AP_MOTORS_HELI_DUAL_MODE_TANDEM        0  // Front and aft rotors
#define AP_MOTORS_HELI_DUAL_MODE_TRANSVERSE    1  // Side by side rotors  
#define AP_MOTORS_HELI_DUAL_MODE_INTERMESHING  2  // Overlapping rotors
```

#### Differential Collective Pitch (DCP)

The key to dual rotor yaw control is differential collective pitch between the two rotors:

**DCP Implementation** (Source: `AP_MotorsHeli_Dual.cpp`):
```cpp
// Calculate differential collective for yaw control
float collective1_input = collective_in + (_dcp_scaler * yaw_out);
float collective2_input = collective_in - (_dcp_scaler * yaw_out);
```

**Key Parameters:**
- `H_DCP_SCALER`: Differential collective pitch scaling (default: 0.25)
- `H_DCP_YAW_EFFECT`: Feed-forward yaw compensation  
- `H_YAW_SCALER`: Overall yaw response scaling
- `H_DCP_TRIM`: Differential collective trim adjustment

#### Tandem Mixing Algorithm

**Implementation** (Source: `AP_MotorsHeli_Dual.cpp`):
```cpp
void AP_MotorsHeli_Dual::mix_tandem(float pitch_input, float roll_input, 
                                   float yaw_input, float collective1_input, 
                                   float collective2_input)
{
    // Front swashplate: normal pitch, differential roll for yaw
    _swashplate1.calculate(roll_input + _dcp_scaler * yaw_input, 
                          pitch_input, collective1_input);
    
    // Rear swashplate: normal pitch, opposite differential roll
    _swashplate2.calculate(roll_input - _dcp_scaler * yaw_input, 
                          pitch_input, collective2_input);
}
```

#### Intermeshing Yaw Reverser

Intermeshing helicopters require special yaw reverser logic for improved control authority:

**Configuration Parameters:**
- `H_YAW_REV_EXPO`: Yaw reverser smoothing exponent
- **Range**: -1 (disabled) to 1000 (maximum smoothing)
- **Function**: Smooths yaw response transition near zero collective

## Quad Rotor Collective Pitch Control (AP_MotorsHeli_Quad)

Quad rotor helicopters with collective pitch control combine the redundancy of quadcopters with the efficiency of variable pitch rotors.

### System Architecture

**Key Features:**
- Four rotors with individually controlled collective pitch
- Fixed rotor RPM with pitch-based thrust control
- Advanced motor mixing for attitude and altitude control

#### Motor Mixing Algorithm

Each rotor contributes to vehicle control through calculated mixing factors:

**Implementation** (Source: `AP_MotorsHeli_Quad.h`):
```cpp
// Control mixing factors for each motor
float _rollFactor[AP_MOTORS_HELI_QUAD_NUM_MOTORS];
float _pitchFactor[AP_MOTORS_HELI_QUAD_NUM_MOTORS];  
float _collectiveFactor[AP_MOTORS_HELI_QUAD_NUM_MOTORS];
float _yawFactor[AP_MOTORS_HELI_QUAD_NUM_MOTORS];
```

**Mixing Calculation** (Source: `AP_MotorsHeli_Quad.cpp`):
```cpp
void AP_MotorsHeli_Quad::move_actuators(float roll_out, float pitch_out, 
                                       float coll_in, float yaw_out)
{
    for (uint8_t i = 0; i < AP_MOTORS_HELI_QUAD_NUM_MOTORS; i++) {
        _out[i] = (_rollFactor[i] * roll_out) + 
                  (_pitchFactor[i] * pitch_out) + 
                  (_collectiveFactor[i] * coll_in) + 
                  (_yawFactor[i] * yaw_out);
    }
}
```

### Advantages of Collective Pitch Quadrotors

1. **Aerodynamic Efficiency**: Variable pitch more efficient than speed control
2. **Inverted Flight Capability**: Negative collective enables inverted operation
3. **Rapid Response**: Instant thrust changes through pitch adjustment
4. **Autorotation Capability**: Maintains rotor energy during power loss

## Safety Systems and Procedures

### Helicopter-Specific Safety Features

#### Autorotation Support

ArduPilot implements autorotation detection and support for emergency landing procedures:

**Autorotation Conditions:**
- Engine failure or loss of power
- Rotor speed maintenance through autorotation
- Pilot-controlled emergency landing procedures

**Implementation Features:**
- Rotor RPM monitoring and alarms
- Collective management during autorotation
- Touchdown attitude control

#### Rotor Speed Control (RSC) Safety

**RSC Modes** (Source: `AP_MotorsHeli_RSC.h`):
```cpp
enum RotorControlMode {
    ROTOR_CONTROL_MODE_DISABLED = 0,     // RSC disabled
    ROTOR_CONTROL_MODE_THROTTLECURVE,    // Throttle curve control
    ROTOR_CONTROL_MODE_AUTOTHROTTLE,     // Automatic throttle control
    ROTOR_CONTROL_MODE_WOT,              // Wide open throttle
    ROTOR_CONTROL_MODE_IDLE              // Idle speed
};
```

**Safety Features:**
- Rotor speed monitoring and control
- Engine failure detection
- Automatic throttle management
- Rotor runup/rundown protection

#### Pre-flight Safety Checks

**Helicopter-Specific Arming Checks** (Source: `AP_MotorsHeli_Single.cpp`):
```cpp
bool AP_MotorsHeli_Single::arming_checks(size_t buflen, char *buffer) const
{
    // Check swashplate servo functionality
    if (!_swashplate.enabled()) {
        hal.util->snprintf(buffer, buflen, "Swashplate not configured");
        return false;
    }
    
    // Check tail rotor configuration
    if (!use_tail_RSC() && get_tail_type() == TAIL_TYPE::DIRECTDRIVE_VARPITCH) {
        hal.util->snprintf(buffer, buflen, "Tail RSC not configured");
        return false;
    }
    
    return true;
}
```

### Emergency Procedures

#### Engine Failure Response

1. **Immediate Actions:**
   - Maintain rotor RPM through autorotation
   - Reduce collective to minimum
   - Control descent rate and forward speed

2. **Landing Pattern:**
   - Select appropriate landing area
   - Maintain autorotation speed
   - Execute landing flare

#### Tail Rotor Failure

1. **Recognition:**
   - Loss of yaw control authority
   - Uncommanded yaw rotation

2. **Recovery Actions:**
   - Reduce power to minimum
   - Use forward speed for directional control
   - Plan running landing if possible

#### Control System Failures

ArduPilot provides multiple failsafe mechanisms:

- **Servo failure detection**: Monitors servo feedback and response
- **Sensor redundancy**: Multiple IMU and GPS sources
- **Communication loss procedures**: RTL or predetermined flight path
- **Low battery protection**: Automatic landing procedures

## Configuration and Tuning

### Initial Setup Procedure

#### Single Rotor Helicopter Setup

1. **Frame Type Selection:**
   ```
   FRAME_CLASS = 13 (Helicopter)
   FRAME_TYPE = 0 (Single Rotor)
   ```

2. **Swashplate Configuration:**
   - Select appropriate swashplate type (`H_SW_TYPE`)
   - Configure servo positions and directions
   - Set collective range and trim

3. **Tail Rotor Setup:**
   - Choose tail type (`H_TAIL_TYPE`)
   - Configure gyro gain if applicable
   - Set yaw compensation parameters

4. **Safety Parameters:**
   - Configure rotor speed control
   - Set failsafe actions
   - Verify pre-arm checks

#### Dual Rotor Helicopter Setup

1. **Mode Selection:**
   ```
   H_DUAL_MODE: 0=Tandem, 1=Transverse, 2=Intermeshing
   ```

2. **Swashplate Configuration:**
   - Configure both swashplates independently
   - Set differential collective parameters
   - Tune yaw response scaling

#### Tuning Parameters

**Primary Tuning Parameters:**

| Parameter | Description | Typical Range | Notes |
|-----------|-------------|---------------|-------|
| `H_COL_MIN/MAX` | Collective pitch range | 1100-1900 μs | Defines total collective authority |
| `H_COLYAW` | Collective-yaw coupling | ±5.0 | Compensates main rotor torque |
| `H_CYC_MAX` | Maximum cyclic pitch | 2000-4500 | Limits aggressive maneuvers |
| `H_DCP_SCALER` | Differential collective (dual) | 0.1-0.5 | Controls yaw authority |
| `H_YAW_SCALER` | Yaw response scaling | 0.5-2.0 | Overall yaw sensitivity |

### Performance Optimization

#### Frequency Response

Helicopter control systems require higher update rates for optimal performance:

- **Servo Update Rate**: 50-160 Hz typical
- **Attitude Control**: 400 Hz
- **Navigation**: 50 Hz

**Configuration:**
```cpp
// Set servo update rate (Source: AP_MotorsHeli_Single.cpp)
void AP_MotorsHeli_Single::set_update_rate(uint16_t speed_hz)
{
    _speed_hz = speed_hz;
    uint32_t mask = _swashplate.get_output_mask();
    rc_set_freq(mask, _speed_hz);
}
```

#### Control Loop Tuning

Helicopter attitude control requires specialized PID tuning:

1. **Rate Control (Inner Loop):**
   - Higher P gains than multirotors
   - Conservative I gains to prevent oscillation
   - Moderate D gains for damping

2. **Attitude Control (Outer Loop):**
   - Smooth response characteristics
   - Account for rotor disc dynamics
   - Phase compensation for swashplate response

### Maintenance and Inspection

#### Regular Maintenance Items

1. **Mechanical Systems:**
   - Servo linkage inspection
   - Swashplate bearing condition
   - Rotor head bolt torque verification

2. **Electronic Systems:**
   - Servo center position verification
   - Gyro calibration checks
   - ESC programming validation

3. **Performance Monitoring:**
   - Rotor speed consistency
   - Vibration analysis from logs
   - Control response verification

#### Troubleshooting Guide

**Common Issues and Solutions:**

| Issue | Symptoms | Potential Causes | Solutions |
|-------|----------|------------------|-----------|
| **Tail drift** | Uncommanded yaw rotation | Gyro calibration, yaw trim | Recalibrate compass, adjust `H_YAW_TRIM` |
| **Collective coupling** | Roll/pitch during vertical climbs | Swashplate misalignment | Check servo geometry, adjust `H3_PHANG` |
| **Oscillation** | High-frequency vibration | Servo flutter, PID gains | Check servo centering, reduce gains |
| **Poor autorotation** | Excessive sink rate | Rotor disc loading, collective range | Verify `H_COL_MIN`, check rotor RPM |

## Integration with ArduPilot Systems

### Flight Mode Compatibility

Helicopter control systems integrate with standard ArduPilot flight modes:

- **Stabilize**: Attitude stabilization with manual throttle
- **Alt Hold**: Altitude hold with collective management
- **Loiter**: Position hold with GPS
- **Auto**: Autonomous mission execution
- **RTL**: Return to launch with autorotation capability
- **Land**: Controlled descent and landing

### Logging and Analysis

**Helicopter-Specific Log Messages:**

```cpp
// Helicopter control logging (Source: AP_MotorsHeli_Single.cpp)
void AP_MotorsHeli_Single::Log_Write(void)
{
    // Log swashplate servo positions
    _swashplate.write_log(_cyclic_scaler, _collective_min_deg, 
                         _collective_max_deg, _collective_min, _collective_max);
    
    // Log rotor speed and control state
    _main_rotor.Log_Write();
}
```

**Key Logging Parameters:**
- Rotor RPM and control state
- Swashplate servo positions  
- Collective and cyclic inputs
- Tail rotor commands and feedback

### External Integration

#### Ground Control Station Support

- Mission Planner helicopter configuration pages
- Real-time rotor speed monitoring
- Servo position displays
- Autorotation detection and alerts

#### Companion Computer Integration

- ROS/ROS2 helicopter control interfaces
- MAVLink helicopter-specific messages
- Custom payload integration for specialized applications

## Conclusion

ArduPilot's helicopter control systems provide comprehensive support for all major helicopter configurations with advanced safety features, precise control authority, and extensive customization options. The modular architecture supports single-rotor, dual-rotor, and quad-rotor collective pitch helicopters with specialized control algorithms optimized for each configuration.

The system's emphasis on safety through autorotation support, comprehensive pre-flight checks, and multiple failsafe mechanisms makes it suitable for both recreational and commercial helicopter applications. Extensive logging and analysis capabilities support ongoing performance optimization and maintenance requirements.

For detailed parameter references and setup procedures, consult the ArduPilot documentation wiki and the parameter reference guide specific to your helicopter configuration.

## References

### Source Code Files Analyzed
- `libraries/AP_Motors/AP_MotorsHeli_Single.h` - Single rotor helicopter interface definitions
- `libraries/AP_Motors/AP_MotorsHeli_Single.cpp` - Single rotor implementation and control logic
- `libraries/AP_Motors/AP_MotorsHeli_Dual.h` - Dual rotor helicopter interface definitions
- `libraries/AP_Motors/AP_MotorsHeli_Dual.cpp` - Dual rotor mixing algorithms and control
- `libraries/AP_Motors/AP_MotorsHeli_Quad.h` - Quad rotor helicopter interface definitions
- `libraries/AP_Motors/AP_MotorsHeli_Quad.cpp` - Quad rotor collective pitch implementation
- `libraries/AP_Motors/AP_MotorsHeli_Swash.h` - Swashplate control system definitions
- `libraries/AP_Motors/AP_MotorsHeli_Swash.cpp` - Swashplate mixing and servo control implementation

### Technical Specification Cross-References
- Section 2.1 FEATURE CATALOG - Multi-vehicle platform support and advanced flight control
- Section 4.1 SYSTEM WORKFLOWS - Main control loop architecture and vehicle initialization
- Section 6.2 EMBEDDED STORAGE ARCHITECTURE - Parameter storage and logging systems
- Section 6.6 TESTING STRATEGY - Vehicle-specific testing procedures and validation methods