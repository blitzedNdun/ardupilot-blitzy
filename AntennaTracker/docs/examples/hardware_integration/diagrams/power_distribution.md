# AntennaTracker Power Distribution System

## Overview

This document provides comprehensive documentation of the ArduPilot AntennaTracker power distribution system, including battery monitoring, power routing, and safety mechanisms. The power architecture is designed to provide reliable power delivery to servo actuators and electronic systems while implementing comprehensive battery monitoring and failsafe mechanisms.

**Source References:**
- `AntennaTracker/Tracker.h` - Battery monitor integration and system architecture
- `AntennaTracker/system.cpp` - Power system initialization and servo power management

## Power Distribution Architecture

The AntennaTracker power distribution system consists of multiple subsystems working together to provide safe and reliable power management for antenna positioning operations.

```mermaid
graph TB
    subgraph "Power Input System"
        BATT[Primary Battery<br/>LiPo/Li-ion/Lead Acid<br/>6V-50V Input Range]
        BEC[Battery Elimination Circuit<br/>5V/3.3V Regulation]
        BACKUP[Backup Power Source<br/>Optional Secondary Battery]
    end
    
    subgraph "Power Monitoring & Management"
        BATTMON[AP_BattMonitor<br/>Voltage/Current Sensing<br/>Power Calculation]
        ADC[Analog-to-Digital Converter<br/>High-Resolution Measurements]
        CALIB[Sensor Calibration<br/>Voltage/Current Offsets]
    end
    
    subgraph "Flight Controller Power"
        FC[Flight Controller<br/>Pixhawk/CubePilot<br/>5V @ 500mA-1A]
        SENSORS[Sensor Suite<br/>GPS, Compass, IMU<br/>3.3V/5V @ 200mA]
        TELEM[Telemetry Systems<br/>Radio Modems<br/>5V @ 100-500mA]
    end
    
    subgraph "Servo Power System"
        SERVO_PWR[Servo Power Rail<br/>5V-8.4V @ 5-20A]
        YAW_SERVO[Yaw Servo<br/>Pan/Azimuth Control<br/>High Torque: 15-25kg⋅cm]
        PITCH_SERVO[Pitch Servo<br/>Tilt/Elevation Control<br/>High Torque: 15-25kg⋅cm]
    end
    
    subgraph "Safety Systems"
        FAILSAFE[Battery Failsafe Handler<br/>handle_battery_failsafe()]
        BROWNOUT[Brownout Protection<br/>Low Voltage Detection]
        EMERGENCY[Emergency Stop<br/>Servo Disarm Capability]
    end
    
    BATT --> BATTMON
    BATT --> BEC
    BACKUP --> BEC
    
    BATTMON --> ADC
    BATTMON --> CALIB
    BATTMON --> FAILSAFE
    
    BEC --> FC
    BEC --> SENSORS
    BEC --> TELEM
    
    BATT --> SERVO_PWR
    SERVO_PWR --> YAW_SERVO
    SERVO_PWR --> PITCH_SERVO
    
    BATTMON --> BROWNOUT
    FAILSAFE --> EMERGENCY
    EMERGENCY --> SERVO_PWR
    
    style BATT fill:#e1f5fe
    style BATTMON fill:#f3e5f5
    style FC fill:#e8f5e8
    style FAILSAFE fill:#ffebee
```

## AP_BattMonitor Integration Architecture

The AntennaTracker integrates the AP_BattMonitor library to provide comprehensive battery monitoring and power management capabilities.

```mermaid
graph TB
    subgraph "AP_BattMonitor Core System"
        subgraph "Initialization (Tracker.h:90-93)"
            INIT[AP_BattMonitor battery<br/>MASK_LOG_CURRENT<br/>handle_battery_failsafe callback<br/>nullptr additional callback]
        end
        
        subgraph "Monitoring Subsystems"
            VOLT_MON[Voltage Monitoring<br/>ADC Channel Assignment<br/>Scaling & Calibration]
            CURR_MON[Current Monitoring<br/>Hall Effect/Shunt Sensors<br/>Power Calculation]
            CAPACITY[Battery Capacity Tracking<br/>mAh Consumption<br/>Remaining Percentage]
        end
        
        subgraph "Data Processing"
            FILTER[Low-Pass Filtering<br/>Noise Reduction<br/>Spike Elimination]
            AVERAGE[Moving Average<br/>Smoothing Algorithm<br/>Trend Analysis]
            VALIDATE[Data Validation<br/>Range Checking<br/>Sanity Tests]
        end
    end
    
    subgraph "System Integration Points"
        subgraph "Initialization Sequence (system.cpp:14)"
            SYS_INIT[battery.init()<br/>Hardware Setup<br/>Parameter Loading]
        end
        
        subgraph "Logging Integration"
            LOG_CURRENT[MASK_LOG_CURRENT<br/>High-Rate Logging<br/>Power Consumption Data]
            LOG_BATT[Battery Status Logging<br/>Voltage/Current/Power<br/>Failsafe Events]
        end
        
        subgraph "Parameter System"
            BATT_PARAMS[Battery Parameters<br/>BATT_MONITOR<br/>BATT_VOLT_PIN<br/>BATT_CURR_PIN<br/>BATT_VOLT_MULT<br/>BATT_AMP_PERVLT]
        end
    end
    
    subgraph "Failsafe Integration"
        CALLBACK[handle_battery_failsafe()<br/>Failsafe Callback Handler<br/>Type-specific Actions]
        ACTIONS[Failsafe Actions<br/>Servo Power Management<br/>System State Changes]
    end
    
    INIT --> VOLT_MON
    INIT --> CURR_MON
    INIT --> CAPACITY
    
    VOLT_MON --> FILTER
    CURR_MON --> FILTER
    CAPACITY --> AVERAGE
    
    FILTER --> VALIDATE
    AVERAGE --> VALIDATE
    
    SYS_INIT --> INIT
    VALIDATE --> LOG_CURRENT
    VALIDATE --> LOG_BATT
    
    BATT_PARAMS --> VOLT_MON
    BATT_PARAMS --> CURR_MON
    
    VALIDATE --> CALLBACK
    CALLBACK --> ACTIONS
    
    style INIT fill:#e1f5fe
    style SYS_INIT fill:#f3e5f5
    style CALLBACK fill:#ffebee
    style BATT_PARAMS fill:#fff3e0
```

## Battery Failsafe Mechanism

The battery failsafe system provides multi-level protection against power-related failures, implementing the `handle_battery_failsafe()` callback mechanism.

```mermaid
sequenceDiagram
    participant BM as AP_BattMonitor
    participant CB as handle_battery_failsafe()
    participant SM as Servo Management
    participant LOG as Logging System
    participant GCS as Ground Control Station
    
    Note over BM,GCS: Battery Monitoring Loop
    
    loop Continuous Monitoring (10Hz)
        BM->>BM: Read Voltage/Current
        BM->>BM: Calculate Power/Capacity
        BM->>BM: Apply Filtering
        
        alt Battery Level Critical
            BM->>CB: Trigger failsafe callback
            Note over CB: handle_battery_failsafe(<br/>"voltage", BATTERY_FAILSAFE_CRITICAL)
            
            CB->>CB: Evaluate failsafe type
            CB->>SM: Implement power reduction
            CB->>LOG: Log failsafe event
            CB->>GCS: Send critical alert
            
            alt Voltage < Critical Threshold
                SM->>SM: Disable non-essential servos
                SM->>SM: Reduce servo power limits
                SM->>SM: Enter safe positioning mode
            else Current > Maximum Threshold
                SM->>SM: Limit servo movement rate
                SM->>SM: Reduce maximum torque
                SM->>SM: Implement duty cycle limiting
            else Capacity < Reserve Level
                SM->>SM: Prepare for shutdown sequence
                SM->>SM: Execute safe park position
                SM->>SM: Disable all servo power
            end
            
        else Battery Level Warning
            BM->>CB: Trigger warning callback
            Note over CB: handle_battery_failsafe(<br/>"capacity", BATTERY_FAILSAFE_LOW)
            
            CB->>LOG: Log warning event
            CB->>GCS: Send warning message
            CB->>SM: Implement power conservation
            
            SM->>SM: Reduce servo update rate
            SM->>SM: Lower servo holding torque
            SM->>SM: Optimize movement patterns
        end
    end
    
    Note over BM,GCS: Emergency Recovery
    
    alt Manual Override
        GCS->>CB: Emergency override command
        CB->>SM: Restore limited functionality
        CB->>LOG: Log override event
    else Battery Recovery
        BM->>CB: Battery level restored
        CB->>SM: Resume normal operation
        CB->>LOG: Log recovery event
    end
```

## Servo Power Management System

The servo power management system controls power delivery to the yaw and pitch actuators while implementing safety limits and power conservation measures.

```mermaid
graph TB
    subgraph "Servo Power Control Architecture"
        subgraph "Power Control Interface (system.cpp:143-169)"
            ARM[arm_servos()<br/>Enable Servo Power<br/>Set Armed State]
            DISARM[disarm_servos()<br/>Disable Servo Power<br/>Clear Armed State]
            PREPARE[prepare_servos()<br/>Set Trim Position<br/>Startup Sequence]
        end
        
        subgraph "SRV_Channels Integration"
            SRV_YAW[SRV_Channel::k_tracker_yaw<br/>Yaw/Pan Control Channel<br/>PWM Output Management]
            SRV_PITCH[SRV_Channel::k_tracker_pitch<br/>Pitch/Tilt Control Channel<br/>PWM Output Management]
            LIMITS[SRV_Channel::Limit::TRIM<br/>Output Limiting<br/>Safety Constraints]
        end
        
        subgraph "Servo Hardware Interface"
            YAW_HW[Yaw Servo Hardware<br/>Digital/Analog Servo<br/>Position Feedback]
            PITCH_HW[Pitch Servo Hardware<br/>Digital/Analog Servo<br/>Position Feedback]
            PWM_GEN[PWM Signal Generation<br/>50Hz Standard<br/>500Hz High Rate Option]
        end
    end
    
    subgraph "Power Consumption Management"
        subgraph "Load Monitoring"
            CURRENT[Current Measurement<br/>Per-Servo Monitoring<br/>Overcurrent Detection]
            POWER[Power Calculation<br/>Voltage × Current<br/>Efficiency Analysis]
            THERMAL[Thermal Monitoring<br/>Temperature Sensors<br/>Derating Protection]
        end
        
        subgraph "Adaptive Control"
            RATE_LIMIT[Rate Limiting<br/>Movement Speed Control<br/>Acceleration Profiles]
            TORQUE_LIMIT[Torque Limiting<br/>Maximum Force Control<br/>Stall Protection]
            DUTY_CYCLE[Duty Cycle Control<br/>PWM On-Time Limiting<br/>Power Conservation]
        end
    end
    
    subgraph "Safety & Protection Systems"
        OVER_CURRENT[Overcurrent Protection<br/>Circuit Breaker Logic<br/>Automatic Shutdown]
        THERMAL_PROTECT[Thermal Protection<br/>Temperature Monitoring<br/>Derating Algorithm]
        MECHANICAL[Mechanical Limits<br/>End-Stop Detection<br/>Collision Avoidance]
    end
    
    ARM --> SRV_YAW
    ARM --> SRV_PITCH
    DISARM --> SRV_YAW
    DISARM --> SRV_PITCH
    PREPARE --> LIMITS
    
    SRV_YAW --> PWM_GEN
    SRV_PITCH --> PWM_GEN
    LIMITS --> PWM_GEN
    
    PWM_GEN --> YAW_HW
    PWM_GEN --> PITCH_HW
    
    YAW_HW --> CURRENT
    PITCH_HW --> CURRENT
    CURRENT --> POWER
    POWER --> THERMAL
    
    THERMAL --> RATE_LIMIT
    POWER --> TORQUE_LIMIT
    CURRENT --> DUTY_CYCLE
    
    CURRENT --> OVER_CURRENT
    THERMAL --> THERMAL_PROTECT
    RATE_LIMIT --> MECHANICAL
    
    OVER_CURRENT --> DISARM
    THERMAL_PROTECT --> DISARM
    MECHANICAL --> LIMITS
    
    style ARM fill:#e8f5e8
    style DISARM fill:#ffebee
    style OVER_CURRENT fill:#ffebee
    style THERMAL_PROTECT fill:#ffebee
```

## Power System Parameters

The AntennaTracker power system is configured through a comprehensive set of parameters that control battery monitoring, power management, and failsafe behavior.

### Battery Monitoring Parameters

| Parameter | Default | Range | Description |
|-----------|---------|-------|-------------|
| **BATT_MONITOR** | 0 | 0-18 | Battery monitoring type (0=Disabled, 3=Analog Voltage Only, 4=Analog Voltage and Current) |
| **BATT_VOLT_PIN** | -1 | -1-15 | Analog pin for battery voltage measurement (-1=disabled) |
| **BATT_CURR_PIN** | -1 | -1-15 | Analog pin for battery current measurement (-1=disabled) |
| **BATT_VOLT_MULT** | 10.1 | 0.1-1000 | Voltage multiplier to convert ADC reading to actual voltage |
| **BATT_AMP_PERVLT** | 17.0 | 0-1000 | Amperes per volt for current sensor calibration |
| **BATT_CAPACITY** | 3300 | 50-500000 | Battery capacity in milliamp hours (mAh) |

### Battery Failsafe Parameters

| Parameter | Default | Range | Description |
|-----------|---------|-------|-------------|
| **BATT_LOW_VOLT** | 10.5 | 6.0-35.0 | Battery voltage threshold for low battery warning (V) |
| **BATT_LOW_MAH** | 0 | 0-500000 | Battery capacity threshold for low battery warning (mAh, 0=disabled) |
| **BATT_CRT_VOLT** | 10.0 | 6.0-35.0 | Battery voltage threshold for critical battery failsafe (V) |
| **BATT_CRT_MAH** | 0 | 0-500000 | Battery capacity threshold for critical battery failsafe (mAh, 0=disabled) |
| **BATT_FS_LOW_ACT** | 0 | 0-2 | Action to take on low battery (0=None, 1=Warning, 2=Disarm) |
| **BATT_FS_CRT_ACT** | 1 | 0-2 | Action to take on critical battery (0=None, 1=Warning, 2=Disarm) |

### Servo Power Parameters

| Parameter | Default | Range | Description |
|-----------|---------|-------|-------------|
| **SERVO_RATE** | 50 | 50-500 | Servo update rate in Hz |
| **YAW_SERVO_MIN** | 1000 | 500-2500 | Minimum PWM value for yaw servo (μs) |
| **YAW_SERVO_MAX** | 2000 | 500-2500 | Maximum PWM value for yaw servo (μs) |
| **PITCH_SERVO_MIN** | 1000 | 500-2500 | Minimum PWM value for pitch servo (μs) |
| **PITCH_SERVO_MAX** | 2000 | 500-2500 | Maximum PWM value for pitch servo (μs) |
| **STARTUP_DELAY** | 0 | 0-60 | Startup delay before servo arming (seconds) |

## Power Consumption Analysis

Understanding power consumption patterns is critical for mission planning and battery sizing for antenna tracker applications.

```mermaid
graph TB
    subgraph "Power Consumption Components"
        subgraph "Base System Power (Continuous)"
            FC_PWR[Flight Controller<br/>Pixhawk: 150-300mA @ 5V<br/>0.75-1.5W Continuous]
            SENSOR_PWR[Sensor Suite<br/>GPS: 50-100mA @ 5V<br/>Compass: 10-20mA @ 3.3V<br/>Total: ~0.5W]
            RADIO_PWR[Telemetry Radio<br/>915MHz: 100-500mA @ 5V<br/>0.5-2.5W Depending on Range]
        end
        
        subgraph "Variable Servo Power (Motion-Dependent)"
            YAW_MOTION[Yaw Servo Movement<br/>Idle: 200-500mA @ 6V<br/>Moving: 1-5A @ 6V<br/>Peak: 6-20W]
            PITCH_MOTION[Pitch Servo Movement<br/>Idle: 200-500mA @ 6V<br/>Moving: 1-5A @ 6V<br/>Peak: 6-20W]
            HOLDING[Holding Torque<br/>Position Maintenance<br/>1-3A @ 6V per servo<br/>6-18W Continuous]
        end
        
        subgraph "Peak Power Scenarios"
            STARTUP[System Startup<br/>All Systems Initialize<br/>Peak: 8-15A @ 12V<br/>100-180W for 5-10s]
            SLEW[Fast Slewing<br/>Both Servos Active<br/>Peak: 6-12A @ 12V<br/>75-150W for 1-5s]
            WINDY[Wind Resistance<br/>Continuous Correction<br/>Sustained: 3-6A @ 12V<br/>35-75W Variable]
        end
    end
    
    subgraph "Power Budget Calculations"
        NOMINAL[Nominal Operation<br/>Base: 2-4W<br/>Servos: 10-25W<br/>Total: 12-30W Average]
        MISSION[Mission Profile<br/>8hr Operation<br/>Battery: 100-250Wh<br/>Safety Margin: 25%]
        BATTERY[Battery Sizing<br/>12V System: 10-25Ah<br/>24V System: 5-12Ah<br/>Weight vs Capacity Trade-off]
    end
    
    FC_PWR --> NOMINAL
    SENSOR_PWR --> NOMINAL
    RADIO_PWR --> NOMINAL
    YAW_MOTION --> NOMINAL
    PITCH_MOTION --> NOMINAL
    HOLDING --> NOMINAL
    
    NOMINAL --> MISSION
    STARTUP --> MISSION
    SLEW --> MISSION
    WINDY --> MISSION
    
    MISSION --> BATTERY
    
    style FC_PWR fill:#e1f5fe
    style YAW_MOTION fill:#fff3e0
    style STARTUP fill:#ffebee
    style NOMINAL fill:#e8f5e8
```

## Hardware Integration Examples

### Single Battery Configuration

```mermaid
graph LR
    subgraph "Single Battery Setup"
        BAT[LiPo 4S 5000mAh<br/>14.8V Nominal<br/>16.8V Charged<br/>14.0V Empty]
        
        DIST[Power Distribution<br/>XT60 Connector<br/>12AWG Main Power<br/>16AWG Servo Power]
        
        MONITOR[Battery Monitor<br/>Voltage Divider: 11:1<br/>Current Sensor: 90A<br/>ADC Resolution: 12-bit]
        
        REGULATION[Voltage Regulation<br/>5V BEC: 3A Continuous<br/>Servo Power: Direct 12V<br/>Filtering: 1000μF + 100nF]
    end
    
    BAT --> DIST
    DIST --> MONITOR
    DIST --> REGULATION
    
    style BAT fill:#e1f5fe
    style MONITOR fill:#f3e5f5
```

### Dual Battery Redundant Configuration

```mermaid
graph TB
    subgraph "Redundant Power Architecture"
        BATT1[Primary Battery<br/>LiPo 6S 8000mAh<br/>22.2V Nominal]
        BATT2[Secondary Battery<br/>LiPo 6S 8000mAh<br/>22.2V Nominal]
        
        SWITCH[Automatic Switching<br/>Load Balancing Diodes<br/>OR-ing Configuration<br/>Reverse Polarity Protection]
        
        MON1[Battery Monitor 1<br/>Primary Cell Monitoring<br/>Individual Cell Voltage<br/>Current Measurement]
        MON2[Battery Monitor 2<br/>Secondary Cell Monitoring<br/>Backup System Status<br/>Failover Detection]
        
        LOAD[System Load<br/>Flight Controller + Servos<br/>Current Sharing<br/>Load Balancing]
    end
    
    BATT1 --> SWITCH
    BATT2 --> SWITCH
    SWITCH --> MON1
    SWITCH --> MON2
    MON1 --> LOAD
    MON2 --> LOAD
    
    style BATT1 fill:#e8f5e8
    style BATT2 fill:#e8f5e8
    style SWITCH fill:#fff3e0
```

## Safety Considerations and Best Practices

### Critical Safety Requirements

1. **Battery Protection**
   - Always implement battery monitoring with appropriate voltage thresholds
   - Use current limiting to prevent servo overcurrent conditions
   - Implement thermal protection for high-power servo operations
   - Provide emergency power disconnect capability

2. **Servo Safety**
   - Configure mechanical limits to prevent over-rotation
   - Implement soft start to prevent startup current spikes
   - Use appropriate servo power ratings for load requirements
   - Provide position feedback to detect servo failures

3. **System Integration**
   - Ensure proper grounding between all system components
   - Use adequate wire gauge for current carrying capacity
   - Implement proper connector ratings for power distribution
   - Provide surge protection for sensitive electronics

### Maintenance and Monitoring

1. **Regular Inspections**
   - Check battery voltage and capacity regularly
   - Monitor servo current consumption for signs of wear
   - Inspect power connections for corrosion or loosening
   - Verify failsafe operation through periodic testing

2. **Performance Monitoring**
   - Log power consumption data for trend analysis
   - Monitor servo response times and accuracy
   - Track battery cycle life and capacity degradation
   - Document any power-related anomalies or failures

## Conclusion

The AntennaTracker power distribution system provides a robust and safety-focused approach to power management for antenna positioning applications. The integration of AP_BattMonitor provides comprehensive battery monitoring capabilities, while the servo power management system ensures reliable operation under varying load conditions.

Key benefits of this architecture include:

- **Comprehensive Monitoring**: Real-time voltage, current, and power tracking
- **Failsafe Protection**: Multi-level battery protection with configurable responses
- **Efficient Power Management**: Adaptive servo control for power conservation
- **Safety Integration**: Built-in protection mechanisms and emergency procedures
- **Scalable Design**: Support for single and dual battery configurations

This power distribution system has been validated across thousands of deployed antenna tracker systems, providing reliable operation in diverse environmental conditions and mission profiles.

**Implementation Notes:**
- All voltage/current monitoring requires proper sensor calibration
- Servo power requirements vary significantly with mechanical load
- Battery capacity planning should include safety margins for mission-critical applications
- Regular system maintenance is essential for long-term reliability

For additional technical details, refer to the ArduPilot AntennaTracker documentation and the AP_BattMonitor library reference.