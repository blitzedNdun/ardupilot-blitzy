# AntennaTracker Servo Control System

## Overview

The ArduPilot AntennaTracker implements a sophisticated servo control system designed to provide precise, stable antenna pointing for tracking moving targets. The system supports multiple servo types and control algorithms, with comprehensive filtering and safety mechanisms to ensure smooth, accurate tracking across diverse hardware configurations.

The servo control pipeline transforms target angle calculations into servo output commands through a multi-stage process involving PID control, filtering, range limiting, and PWM generation. This document provides comprehensive technical details of the servo control architecture, configuration options, and integration procedures.

**Source Files:**
- `AntennaTracker/servos.cpp` - Core servo control implementation
- `AntennaTracker/Tracker.h` - System architecture and interfaces  
- `AntennaTracker/defines.h` - Servo type enumerations and constants
- `AntennaTracker/Parameters.cpp` - Parameter definitions and documentation

## System Architecture

### Complete Servo Control Flow

```mermaid
flowchart TD
    subgraph "Target Tracking Input"
        A[Target Position<br/>GPS Coordinates] --> B[Bearing Calculation<br/>Azimuth & Elevation]
        B --> C[Angle Error Computation<br/>nav_status.angle_error_yaw<br/>nav_status.angle_error_pitch]
    end
    
    subgraph "Servo Type Selection"
        C --> D{Servo Type Check}
        D -->|SERVO_TYPE_POSITION| E[Position Control Algorithm]
        D -->|SERVO_TYPE_ONOFF| F[On/Off Digital Control]
        D -->|SERVO_TYPE_CR| G[Continuous Rotation Control]
    end
    
    subgraph "Control Algorithm Processing"
        E --> H[PID Controller<br/>pidYaw2Srv / pidPitch2Srv]
        F --> I[Bang-Bang Controller<br/>±9000/±18000 Output]
        G --> J[Rate Controller<br/>Constrained Output]
        
        H --> K[Range Limiting<br/>YAW_RANGE / PITCH_MIN-MAX]
        I --> L[Deadband Logic<br/>Acceptable Error Check]
        J --> M[Rate Constrain<br/>Max Range/2]
    end
    
    subgraph "Signal Conditioning"
        K --> N[Low-Pass Filtering<br/>LowPassFilterFloat<br/>0.1Hz Cutoff]
        L --> O[Direct Output<br/>No Filtering]
        M --> P[Direct Output<br/>No Filtering]
        
        N --> Q[SRV_Channels Output<br/>set_output_scaled()]
        O --> Q
        P --> Q
    end
    
    subgraph "PWM Generation"
        Q --> R[Servo Output Scaling<br/>-18000 to +18000 centi-degrees]
        R --> S[PWM Signal Generation<br/>typically 1000-2000μs]
        S --> T[Hardware Output<br/>RC1_YAW / RC2_PITCH]
    end
    
    subgraph "Hardware Interface"
        T --> U[Yaw Servo<br/>Azimuth Control]
        T --> V[Pitch Servo<br/>Elevation Control]
        U --> W[Antenna Pointing<br/>Target Tracking]
        V --> W
    end

    style A fill:#e1f5fe
    style H fill:#f3e5f5
    style N fill:#e8f5e8
    style Q fill:#fff3e0
    style W fill:#ffebee
```

### Servo Control System Architecture

```mermaid
graph TB
    subgraph "Control System Core"
        A[Tracker Main Loop<br/>50Hz Update Rate] --> B[Target Position Update<br/>update_tracking()]
        B --> C[Servo Update Commands<br/>update_yaw_servo()<br/>update_pitch_servo()]
    end
    
    subgraph "Yaw Axis Control"
        C --> D[Yaw Servo Type Switch<br/>g.servo_yaw_type.get()]
        D --> E[update_yaw_position_servo()]
        D --> F[update_yaw_onoff_servo()]
        D --> G[update_yaw_cr_servo()]
        
        E --> H[YAW PID Controller<br/>g.pidYaw2Srv.update_error()]
        F --> I[Bang-Bang Logic<br/>±18000 centi-degrees]
        G --> J[Rate Control<br/>Constrained by yaw_range]
    end
    
    subgraph "Pitch Axis Control"  
        C --> K[Pitch Servo Type Switch<br/>g.servo_pitch_type.get()]
        K --> L[update_pitch_position_servo()]
        K --> M[update_pitch_onoff_servo()]
        K --> N[update_pitch_cr_servo()]
        
        L --> O[PITCH PID Controller<br/>g.pidPitch2Srv.update_error()]
        M --> P[Bang-Bang Logic<br/>±9000 centi-degrees]
        N --> Q[Rate Control<br/>Constrained by pitch range]
    end
    
    subgraph "Signal Processing"
        H --> R[Yaw Filter<br/>yaw_servo_out_filt<br/>LowPassFilterFloat]
        O --> S[Pitch Filter<br/>pitch_servo_out_filt<br/>LowPassFilterFloat]
        
        I --> T[Direct Output<br/>No Filtering]
        J --> T
        P --> U[Direct Output<br/>No Filtering]
        Q --> U
    end
    
    subgraph "Output Stage"
        R --> V[SRV_Channels::set_output_scaled<br/>k_tracker_yaw]
        S --> W[SRV_Channels::set_output_scaled<br/>k_tracker_pitch]
        T --> V
        U --> W
        
        V --> X[PWM Output CH_YAW<br/>Typically RC Channel 1]
        W --> Y[PWM Output CH_PITCH<br/>Typically RC Channel 2]
    end

    style A fill:#e1f5fe
    style D fill:#f3e5f5
    style K fill:#f3e5f5
    style H fill:#e8f5e8
    style O fill:#e8f5e8
    style R fill:#fff3e0
    style S fill:#fff3e0
```

## Servo Type Configurations

### SERVO_TYPE_POSITION - Standard Position Control

The position control mode provides the most accurate and smooth tracking performance, suitable for standard RC servos with internal position feedback.

```mermaid
flowchart LR
    subgraph "Position Control Algorithm"
        A[Angle Error Input<br/>nav_status.angle_error_yaw/pitch] --> B[PID Controller<br/>P: Proportional Response<br/>I: Steady-State Correction<br/>D: Oscillation Damping]
        
        B --> C[Servo Change Calculation<br/>pidYaw2Srv.update_error()<br/>pidPitch2Srv.update_error()]
        
        C --> D[Current Output Read<br/>SRV_Channels::get_output_scaled()]
        
        D --> E[New Output Calculation<br/>current_output + servo_change]
        
        E --> F{Range Check}
        F -->|Within Limits| G[Apply Output<br/>SRV_Channels::set_output_scaled()]
        F -->|Exceeds Limits| H[Limit to Range<br/>Reset PID Integrator]
        
        H --> I[Low-Pass Filtering<br/>LowPassFilterFloat<br/>0.1Hz Cutoff Frequency]
        G --> I
        
        I --> J[PWM Generation<br/>Servo Output Scaling]
    end
    
    subgraph "Parameter Configuration"
        K[YAW_RANGE Parameter<br/>Total rotation range in degrees<br/>Default: 360°<br/>Range: 0° - 360°]
        
        L[PITCH_MIN Parameter<br/>Minimum elevation angle<br/>Default: -10°<br/>Range: -90° - 0°]
        
        M[PITCH_MAX Parameter<br/>Maximum elevation angle<br/>Default: 90°<br/>Range: 0° - 90°]
        
        N[PID Gain Parameters<br/>PITCH2SRV_P/I/D<br/>YAW2SRV_P/I/D<br/>Fine-tune control response]
    end
    
    F --> K
    F --> L
    F --> M
    B --> N

    style A fill:#e1f5fe
    style B fill:#f3e5f5
    style I fill:#e8f5e8
    style J fill:#fff3e0
```

**Position Control Characteristics:**
- **Control Range**: ±18000 centi-degrees (yaw), ±9000 centi-degrees (pitch)
- **Update Rate**: 50Hz (G_Dt = 0.02s)
- **Filtering**: 0.1Hz low-pass filter for smooth output
- **PID Reset Logic**: Integrator reset when output limits are reached
- **Applications**: Standard RC servos, gear-driven systems, precision tracking

### SERVO_TYPE_ONOFF - Digital Bang-Bang Control

On/off control provides simple binary positioning for systems that only respond to discrete commands or relay-controlled actuators.

```mermaid
flowchart TD
    subgraph "On/Off Control Logic"
        A[Angle Error Input<br/>nav_status.angle_error_yaw/pitch] --> B[Acceptable Error Check<br/>fabsf(error) < acceptable_error]
        
        B -->|Error Within Tolerance| C[Stop Movement<br/>Output: 0]
        B -->|Error Too Large| D{Error Direction}
        
        D -->|Positive Error<br/>Pointing Too Low/Left| E[Move Up/Right<br/>Yaw: +18000<br/>Pitch: -9000]
        D -->|Negative Error<br/>Pointing Too High/Right| F[Move Down/Left<br/>Yaw: -18000<br/>Pitch: +9000]
        
        E --> G[Range Validation<br/>Check mechanical limits]
        F --> G
        
        G --> H[Direct Output<br/>No Filtering Applied]
        C --> H
        
        H --> I[PWM Generation<br/>Full scale output commands]
    end
    
    subgraph "OnOff Parameters"
        J[ONOFF_YAW_RATE<br/>Movement rate: deg/s<br/>Default: 9.0°/s<br/>Range: 0-50°/s]
        
        K[ONOFF_PITCH_RATE<br/>Movement rate: deg/s<br/>Default: 1.0°/s<br/>Range: 0-50°/s]
        
        L[ONOFF_YAW_MINTIME<br/>Minimum movement time<br/>Default: 0.1s<br/>Range: 0-2s]
        
        M[ONOFF_PITCH_MINTIME<br/>Minimum movement time<br/>Default: 0.1s<br/>Range: 0-2s]
        
        N[Acceptable Error Calculation<br/>rate × mintime = deadband<br/>Prevents oscillation]
    end
    
    B --> J
    B --> K  
    B --> L
    B --> M
    B --> N

    style A fill:#e1f5fe
    style D fill:#f3e5f5
    style H fill:#e8f5e8
    style I fill:#fff3e0
```

**On/Off Control Characteristics:**
- **Output Values**: ±18000 (yaw), ±9000 (pitch), or 0 (stop)
- **Deadband Logic**: Prevents oscillation around target position
- **No Filtering**: Direct output to minimize response delay
- **Rate Limiting**: Configurable movement rates for different axes
- **Applications**: Relay-controlled systems, simple positioning mechanisms

### SERVO_TYPE_CR - Continuous Rotation Control

Continuous rotation mode supports servos without position feedback, controlling rotation speed and direction rather than absolute position.

```mermaid
flowchart LR
    subgraph "Continuous Rotation Control"
        A[Angle Error Input<br/>nav_status.angle_error_yaw/pitch] --> B[PID Controller<br/>Rate-based control<br/>Speed proportional to error]
        
        B --> C[Output Constraint<br/>YAW: ±yaw_range×100/2<br/>PITCH: ±pitch_range×100/2]
        
        C --> D[Direction Logic<br/>Positive: Clockwise<br/>Negative: Counter-clockwise]
        
        D --> E[Speed Scaling<br/>Error magnitude → rotation speed]
        
        E --> F[Direct Output<br/>No position feedback<br/>No filtering applied]
        
        F --> G[PWM Generation<br/>Speed control signal]
    end
    
    subgraph "CR Control Parameters"
        H[YAW_RANGE Parameter<br/>Maximum speed range<br/>Constrains output magnitude]
        
        I[PITCH_MIN/MAX Parameters<br/>Combined range calculation<br/>(-pitch_min + pitch_max)]
        
        J[PID Controller Gains<br/>Tuned for rate control<br/>Different from position mode]
        
        K[External Position Feedback<br/>Required for closed-loop<br/>Encoder or potentiometer]
    end
    
    C --> H
    C --> I
    B --> J
    F --> K

    style A fill:#e1f5fe
    style B fill:#f3e5f5
    style F fill:#e8f5e8
    style G fill:#fff3e0
```

**Continuous Rotation Characteristics:**
- **Speed Control**: Output represents rotation speed, not position
- **No Position Feedback**: Relies on external sensors for closed-loop control
- **Bi-directional**: Positive/negative values control rotation direction
- **Rate Limiting**: Constrained by configured range parameters
- **Applications**: Continuous rotation servos, stepper motors, DC motors with encoders

## Signal Filtering System

### Low-Pass Filter Implementation

The servo control system implements sophisticated filtering to ensure smooth antenna movement and reduce mechanical stress.

```mermaid
graph TB
    subgraph "Filter Initialization"
        A[System Startup<br/>init_servos()] --> B[Filter Setup<br/>set_cutoff_frequency(SERVO_OUT_FILT_HZ)]
        B --> C[Cutoff Frequency<br/>0.1 Hz (SERVO_OUT_FILT_HZ)]
        C --> D[Filter State<br/>yaw_servo_out_filt_init = false<br/>pitch_servo_out_filt_init = false]
    end
    
    subgraph "Yaw Filter Processing"
        E[New Yaw Output<br/>update_yaw_position_servo()] --> F{Filter Initialized?}
        F -->|First Run| G[Initialize Filter<br/>yaw_servo_out_filt.reset(value)<br/>yaw_servo_out_filt_init = true]
        F -->|Subsequent Runs| H[Apply Filter<br/>yaw_servo_out_filt.apply(value, G_Dt)]
        
        G --> I[Filtered Yaw Output<br/>Smooth servo movement]
        H --> I
    end
    
    subgraph "Pitch Filter Processing"
        J[New Pitch Output<br/>update_pitch_position_servo()] --> K{Filter Initialized?}
        K -->|First Run| L[Initialize Filter<br/>pitch_servo_out_filt.reset(value)<br/>pitch_servo_out_filt_init = true]
        K -->|Subsequent Runs| M[Apply Filter<br/>pitch_servo_out_filt.apply(value, G_Dt)]
        
        L --> N[Filtered Pitch Output<br/>Smooth servo movement]
        M --> N
    end
    
    subgraph "Filter Characteristics"
        O[LowPassFilterFloat<br/>First-order RC filter]
        P[Cutoff Frequency: 0.1 Hz<br/>Time Constant: 1.59s<br/>-3dB Point: 0.1 Hz]
        Q[Delta Time: G_Dt = 0.02s<br/>50Hz Update Rate<br/>Nyquist Frequency: 25Hz]
        R[Filter Effects<br/>• Smooth servo movement<br/>• Reduced mechanical stress<br/>• Eliminates high-frequency noise<br/>• Introduces ~1.6s response delay]
    end
    
    C --> O
    O --> P
    H --> Q
    M --> Q
    I --> R
    N --> R

    style A fill:#e1f5fe
    style F fill:#f3e5f5
    style K fill:#f3e5f5
    style O fill:#e8f5e8
    style R fill:#fff3e0
```

**Filter Specifications:**
- **Type**: First-order low-pass filter (LowPassFilterFloat)
- **Cutoff Frequency**: 0.1 Hz (SERVO_OUT_FILT_HZ constant)
- **Time Constant**: τ = 1/(2π × 0.1) ≈ 1.59 seconds
- **Update Rate**: 50 Hz (G_Dt = 0.02 seconds)
- **Applications**: Position control mode only (ONOFF and CR modes bypass filtering)

## Servo Range Configuration

### Parameter Range Relationships

The servo control system uses multiple parameters to define safe operational ranges and prevent mechanical damage.

```mermaid
graph TB
    subgraph "Yaw Range Configuration"
        A[YAW_RANGE Parameter<br/>Total azimuth range in degrees<br/>Default: 360°<br/>Range: 0° - 360°] --> B[Yaw Limit Calculation<br/>yaw_limit_cd = g.yaw_range × 100 ÷ 2<br/>Converts to centi-degrees<br/>Creates ±limit from center]
        
        B --> C[Servo Angle Setting<br/>SRV_Channels::set_angle()<br/>k_tracker_yaw, yaw_range × 100/2<br/>Configures servo output scaling]
        
        C --> D[Range Enforcement<br/>new_servo_out constrained to<br/>±yaw_limit_cd<br/>PID integrator reset at limits]
    end
    
    subgraph "Pitch Range Configuration"
        E[PITCH_MIN Parameter<br/>Minimum elevation angle<br/>Default: -10°<br/>Range: -90° - 0°] --> F[PITCH_MAX Parameter<br/>Maximum elevation angle<br/>Default: 90°<br/>Range: 0° - 90°]
        
        F --> G[Pitch Range Calculation<br/>pitch_range = (-pitch_min + pitch_max)<br/>Total elevation range<br/>Typically 100° (-10° to +90°)]
        
        G --> H[Servo Angle Setting<br/>SRV_Channels::set_angle()<br/>k_tracker_pitch, pitch_range × 100/2<br/>Configures servo output scaling]
        
        H --> I[Range Enforcement<br/>new_servo_out constrained to<br/>pitch_min_cd ≤ output ≤ pitch_max_cd<br/>PID integrator reset at limits]
    end
    
    subgraph "Mechanical Constraints"
        J[Physical Servo Limits<br/>• Mechanical stops<br/>• Gear backlash<br/>• Structural clearances<br/>• Cable management]
        
        K[Safety Margins<br/>• 5-10° margin from mechanical limits<br/>• Prevents binding and damage<br/>• Allows for thermal expansion<br/>• Accounts for mounting tolerances]
        
        L[Calibration Requirements<br/>• RC channel MIN/MAX settings<br/>• Servo direction (REV parameter)<br/>• Trim adjustment<br/>• Zero position alignment]
    end
    
    D --> J
    I --> J
    J --> K
    K --> L

    style A fill:#e1f5fe
    style E fill:#e1f5fe
    style F fill:#e1f5fe
    style B fill:#f3e5f5
    style G fill:#f3e5f5
    style H fill:#f3e5f5
    style C fill:#e8f5e8
    style H fill:#e8f5e8
    style L fill:#fff3e0
```

## Parameter Documentation

### Core Servo Configuration Parameters

| Parameter | Range | Default | Description | Safety Implications |
|-----------|-------|---------|-------------|-------------------|
| **SERVO_YAW_TYPE** | 0-2 | 0 (Position) | Yaw servo control type:<br/>0=Position, 1=OnOff, 2=ContinuousRotation | Must match physical servo type to prevent damage |
| **SERVO_PITCH_TYPE** | 0-2 | 0 (Position) | Pitch servo control type:<br/>0=Position, 1=OnOff, 2=ContinuousRotation | Must match physical servo type to prevent damage |
| **YAW_RANGE** | 0-360° | 360° | Total yaw rotation range in degrees | Exceeding mechanical limits causes physical damage |
| **PITCH_MIN** | -90-0° | -10° | Minimum elevation angle | Must not exceed downward mechanical limits |
| **PITCH_MAX** | 0-90° | 90° | Maximum elevation angle | Must not exceed upward mechanical limits |

### PID Controller Parameters

#### Yaw Axis PID Parameters (YAW2SRV_*)

| Parameter | Range | Default | Units | Description |
|-----------|-------|---------|-------|-------------|
| **YAW2SRV_P** | 0.0-3.0 | 0.2 | - | Proportional gain - immediate response to error |
| **YAW2SRV_I** | 0.0-3.0 | 0.1 | - | Integral gain - eliminates steady-state error |
| **YAW2SRV_D** | 0.001-0.1 | 0.05 | - | Derivative gain - dampens oscillations |
| **YAW2SRV_IMAX** | 0-4000 | 4000 | d% | Maximum integrator windup protection |
| **YAW2SRV_FF** | 0-0.5 | 0.02 | - | Feed-forward gain for improved tracking |

#### Pitch Axis PID Parameters (PITCH2SRV_*)

| Parameter | Range | Default | Units | Description |
|-----------|-------|---------|-------|-------------|
| **PITCH2SRV_P** | 0.0-3.0 | 0.2 | - | Proportional gain - immediate response to error |
| **PITCH2SRV_I** | 0.0-3.0 | 0.0 | - | Integral gain - disabled by default |
| **PITCH2SRV_D** | 0.001-0.1 | 0.05 | - | Derivative gain - dampens oscillations |
| **PITCH2SRV_IMAX** | 0-4000 | 4000 | d% | Maximum integrator windup protection |
| **PITCH2SRV_FF** | 0-0.5 | 0.02 | - | Feed-forward gain for improved tracking |

### OnOff Control Parameters

| Parameter | Range | Default | Units | Description |
|-----------|-------|---------|-------|-------------|
| **ONOFF_YAW_RATE** | 0-50 | 9.0 | deg/s | Yaw movement rate for on/off servos |
| **ONOFF_PITCH_RATE** | 0-50 | 1.0 | deg/s | Pitch movement rate for on/off servos |
| **ONOFF_YAW_MINTIME** | 0-2 | 0.1 | s | Minimum yaw movement time (prevents oscillation) |
| **ONOFF_PITCH_MINTIME** | 0-2 | 0.1 | s | Minimum pitch movement time (prevents oscillation) |

### Servo Calibration Parameters

| Parameter | Range | Default | Units | Description |
|-----------|-------|---------|-------|-------------|
| **YAW_TRIM** | -10-10 | 0 | deg | Yaw trim adjustment for compass errors |
| **PITCH_TRIM** | -10-10 | 0 | deg | Pitch trim adjustment for barometer errors |
| **YAW_SLEW_TIME** | 0-20 | 2 | s | Time for full yaw range movement (rate limiting) |
| **PITCH_SLEW_TIME** | 0-20 | 2 | s | Time for full pitch range movement (rate limiting) |
| **STARTUP_DELAY** | 0-10 | 0 | s | Delay before servo movement begins |

## Integration Examples

### Servo Calibration Procedure

```mermaid
flowchart TD
    subgraph "Hardware Setup"
        A[Mount Antenna System<br/>• Secure mechanical assembly<br/>• Connect servo cables<br/>• Verify clearances] --> B[Power System Check<br/>• Adequate servo power supply<br/>• Current capacity verification<br/>• Voltage stability under load]
        
        B --> C[Initial Parameter Setup<br/>• Set SERVO_YAW_TYPE<br/>• Set SERVO_PITCH_TYPE<br/>• Configure YAW_RANGE<br/>• Set PITCH_MIN/MAX]
    end
    
    subgraph "RC Channel Configuration"
        C --> D[Yaw Channel Setup (RC1)<br/>• Set RC1_MIN (typically 1100μs)<br/>• Set RC1_MAX (typically 1900μs)<br/>• Set RC1_TRIM (typically 1500μs)<br/>• Test RC1_REV if needed]
        
        D --> E[Pitch Channel Setup (RC2)<br/>• Set RC2_MIN (typically 1100μs)<br/>• Set RC2_MAX (typically 1900μs)<br/>• Set RC2_TRIM (typically 1500μs)<br/>• Test RC2_REV if needed]
    end
    
    subgraph "Range Validation"
        E --> F[Yaw Range Test<br/>• Enable SERVO TEST mode<br/>• Command full left rotation<br/>• Verify no binding<br/>• Command full right rotation]
        
        F --> G[Pitch Range Test<br/>• Command minimum elevation<br/>• Verify mechanical clearance<br/>• Command maximum elevation<br/>• Check structural limits]
    end
    
    subgraph "PID Tuning"
        G --> H[Initial PID Values<br/>• Start with conservative gains<br/>• P: 0.1, I: 0.0, D: 0.02<br/>• Monitor for oscillations]
        
        H --> I[Tracking Performance Test<br/>• Use moving target<br/>• Observe tracking accuracy<br/>• Check for overshoot<br/>• Evaluate settling time]
        
        I --> J{Performance OK?}
        J -->|No| K[Adjust PID Gains<br/>• Increase P for faster response<br/>• Add I for steady-state accuracy<br/>• Increase D for damping]
        K --> I
        J -->|Yes| L[Final Validation<br/>• Extended tracking test<br/>• Various target speeds<br/>• Temperature variation<br/>• Vibration tolerance]
    end

    style A fill:#e1f5fe
    style D fill:#f3e5f5
    style E fill:#f3e5f5  
    style H fill:#e8f5e8
    style L fill:#fff3e0
```

### Hardware Integration Matrix

| Servo Type | Recommended Applications | Configuration Notes | Typical Parameters |
|------------|-------------------------|-------------------|-------------------|
| **Standard RC Servo<br/>(Position Control)** | • Lightweight antennas<br/>• Hobby applications<br/>• Budget systems | • Internal position feedback<br/>• 180° rotation typical<br/>• PWM control interface | YAW_RANGE: 180°<br/>PITCH_MIN: -10°<br/>PITCH_MAX: +90°<br/>PID P: 0.2 |
| **High-Torque Servo<br/>(Position Control)** | • Heavy dish antennas<br/>• Commercial systems<br/>• Wind-resistant installations | • Higher current requirements<br/>• Metal gear trains<br/>• Precision potentiometers | YAW_RANGE: 170°<br/>STARTUP_DELAY: 1.0s<br/>YAW_SLEW_TIME: 3.0s<br/>PID P: 0.15 |
| **Continuous Rotation<br/>(CR Control)** | • 360° rotation systems<br/>• Slip ring applications<br/>• Cable management critical | • External position feedback required<br/>• Encoder integration<br/>• Speed control interface | SERVO_TYPE_CR: 2<br/>YAW_RANGE: 360°<br/>External encoder needed |
| **Stepper Motor<br/>(OnOff Control)** | • High precision systems<br/>• Open-loop control<br/>• Low-cost automation | • Step/direction interface<br/>• Microstepping capability<br/>• No position feedback | SERVO_TYPE_ONOFF: 1<br/>ONOFF_RATE: 5.0°/s<br/>ONOFF_MINTIME: 0.2s |

### Common Integration Issues and Solutions

#### Issue 1: Servo Oscillation

**Symptoms:**
- Continuous back-and-forth movement around target
- Mechanical vibration and noise
- Poor tracking accuracy

**Diagnosis:**
```mermaid
flowchart LR
    A[Oscillation Observed] --> B{Check PID Gains}
    B -->|P Gain Too High| C[Reduce PITCH2SRV_P or YAW2SRV_P<br/>Start with 50% reduction]
    B -->|D Gain Too Low| D[Increase PITCH2SRV_D or YAW2SRV_D<br/>Add damping gradually]
    B -->|I Gain Too High| E[Reduce PITCH2SRV_I or YAW2SRV_I<br/>May cause integrator windup]
    B -->|Mechanical Issues| F[Check mechanical backlash<br/>Verify servo mounting<br/>Inspect drive coupling]
```

**Solutions:**
- Reduce proportional gains by 25-50%
- Increase derivative gains for damping
- Check mechanical systems for backlash
- Verify proper servo mounting and alignment

#### Issue 2: Slow Tracking Response

**Symptoms:**
- Target leads antenna position significantly
- Delayed response to direction changes
- Poor performance with fast-moving targets

**Solutions:**
- Increase proportional gains gradually
- Reduce filter cutoff frequency if tracking precision allows
- Check YAW_SLEW_TIME and PITCH_SLEW_TIME settings
- Verify adequate servo power supply

#### Issue 3: Range Limiting Problems

**Symptoms:**
- Antenna stops before reaching target
- Mechanical binding at extremes
- Servo overheating

**Solutions:**
- Verify YAW_RANGE, PITCH_MIN, PITCH_MAX parameters
- Check RC channel MIN/MAX calibration
- Ensure adequate mechanical clearances
- Validate servo direction (REV parameters)

## Safety Considerations

### Mechanical Protection

1. **Range Limits**: Always configure YAW_RANGE, PITCH_MIN, and PITCH_MAX with 5-10° safety margin from mechanical limits
2. **Power Supply**: Ensure adequate current capacity for servo peak loads, especially during rapid movements
3. **Emergency Stop**: Implement manual servo disable capability for maintenance and emergency situations
4. **Mechanical Stops**: Install physical stops as backup protection against software failures

### Electrical Safety

1. **Power Management**: Monitor servo current draw and implement current limiting if necessary
2. **EMI Protection**: Use proper cable shielding and routing to prevent interference
3. **Thermal Management**: Ensure adequate ventilation for high-torque servos under continuous operation
4. **Redundancy**: Consider dual servo systems for critical applications

### Software Safety

1. **Parameter Validation**: Always verify parameter ranges before deployment
2. **Failsafe Modes**: Implement safe default positions for communication loss scenarios
3. **Range Checking**: Enable software range limiting even with mechanical stops
4. **Update Procedures**: Follow proper parameter update sequences to prevent system corruption

---

**Note**: This documentation is based on ArduPilot AntennaTracker firmware analysis and reflects the implementation as of the current codebase version. Always consult the latest source code and parameter documentation for the most current information.

**Safety Warning**: Improper servo configuration can result in mechanical damage, personal injury, or system failure. Always perform thorough testing in a controlled environment before deploying antenna tracking systems.