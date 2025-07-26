# ArduPilot Rover Troubleshooting Guide

This comprehensive troubleshooting guide provides diagnostic procedures, log analysis techniques, and resolution steps for common issues encountered with ArduPilot Rover systems. The guide covers all major subsystems including motor control, navigation, sensors, communication, and safety systems.

## Table of Contents

1. [Quick Diagnostic Checklist](#quick-diagnostic-checklist)
2. [System Architecture Overview](#system-architecture-overview)
3. [Diagnostic Tools and Procedures](#diagnostic-tools-and-procedures)
4. [Motor and Actuator Issues](#motor-and-actuator-issues)
5. [Navigation and Control Problems](#navigation-and-control-problems)
6. [Sensor Integration Issues](#sensor-integration-issues)
7. [Communication and Telemetry Problems](#communication-and-telemetry-problems)
8. [Parameter Configuration Issues](#parameter-configuration-issues)
9. [Failsafe System Troubleshooting](#failsafe-system-troubleshooting)
10. [Log Analysis and Interpretation](#log-analysis-and-interpretation)
11. [Hardware Integration Problems](#hardware-integration-problems)
12. [Performance Optimization](#performance-optimization)
13. [Advanced Troubleshooting Techniques](#advanced-troubleshooting-techniques)

## Quick Diagnostic Checklist

Before diving into detailed troubleshooting, perform this quick checklist to identify common issues:

### Pre-Flight Checks
- [ ] Vehicle arms successfully without errors
- [ ] All pre-arm checks pass (check GCS messages)
- [ ] GPS has 3D fix with HDOP < 2.0
- [ ] RC transmitter shows good signal strength
- [ ] Battery voltage within acceptable range
- [ ] Compass calibrated and healthy
- [ ] All flight modes accessible via RC switch

### Basic Functionality
- [ ] Motors respond correctly in motor test
- [ ] Steering responds in correct direction
- [ ] Throttle increases/decreases appropriately
- [ ] Mode switching works reliably
- [ ] Telemetry data updates in GCS
- [ ] Parameter changes take effect

### Common Warning Signs
- Pre-arm check failures (indicates sensor/calibration issues)
- Unexpected mode changes (suggests failsafe activation)
- Poor GPS performance (affects autonomous navigation)
- Erratic motor behavior (motor/ESC configuration problems)
- Communication dropouts (radio/antenna issues)

## System Architecture Overview

Understanding the ArduPilot Rover architecture helps in systematic troubleshooting:

```
┌─────────────────┐    ┌─────────────────┐    ┌─────────────────┐
│   Ground        │    │   Flight        │    │   Sensors &     │
│   Control       │◄──►│   Controller    │◄──►│   Actuators     │
│   Station       │    │   (Rover)       │    │                 │
└─────────────────┘    └─────────────────┘    └─────────────────┘
                              │
                              ▼
                    ┌─────────────────┐
                    │   Onboard       │
                    │   Logging       │
                    │   System        │
                    └─────────────────┘
```

### Key Subsystems
- **Vehicle Control**: Mode management, arming, control loops
- **Navigation**: GPS, compass, waypoint following, obstacle avoidance
- **Communication**: MAVLink, telemetry, parameter management
- **Safety**: Failsafes, pre-arm checks, geofencing
- **Actuators**: Motors, servos, steering mechanisms
- **Sensors**: IMU, GPS, compass, rangefinders, encoders

## Diagnostic Tools and Procedures

### Built-in Diagnostic Tools

**Motor Test Function (Source: `Rover/motor_test.cpp`)**
```cpp
// Motor test validates individual actuator operation
// Accessible via MAVLink MAV_CMD_DO_MOTOR_TEST command
static const int16_t MOTOR_TEST_PWM_MAX = 2200;
static const int16_t MOTOR_TEST_TIMEOUT_MS_MAX = 30000;
```

**Usage**: Use Mission Planner's "Motor Test" feature or MAVLink commands to test individual motors/actuators:
- Test each motor individually at low power (10-20%)
- Verify correct rotation direction
- Check for mechanical binding or electrical issues
- Ensure ESC calibration is correct

**Cruise Learning System (Source: `Rover/cruise_learn.cpp`)**
```cpp
// Automatic throttle and speed calibration system
void Rover::cruise_learn_start()
{
    if (!arming.is_armed() || !g2.attitude_control.get_forward_speed(speed)) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Cruise Learning NOT started");
        return;
    }
    // Initialize learning filters and start process
}
```

**Usage**: Activate cruise learning to automatically determine optimal throttle and speed settings:
1. Arm vehicle in manual mode
2. Drive at desired cruise speed for 2+ seconds
3. Activate cruise learning (typically via RC switch)
4. System will automatically calibrate `CRUISE_SPEED` and `CRUISE_THROTTLE` parameters

### Telemetry Analysis

**Key Telemetry Messages (Source: `Rover/Log.cpp`)**:
- `THR`: Throttle input/output, desired/actual speed, acceleration
- `NTUN`: Navigation tuning - waypoint distance, bearing, cross-track error
- `STER`: Steering input/output, lateral acceleration, turn rate
- `SAIL`: Sailboat-specific data (tack, mainsail output, VMG)
- `CRSE`: Cruise learning progress and results

### Parameter Verification

Use these commands to verify critical parameters:
```
# Check key rover parameters
PARAM_GET SERVO1_FUNCTION
PARAM_GET SERVO3_FUNCTION  
PARAM_GET MOT_PWM_TYPE
PARAM_GET CRUISE_SPEED
PARAM_GET CRUISE_THROTTLE
PARAM_GET WP_SPEED
```

## Motor and Actuator Issues

### Symptom: Motors Don't Respond

**Diagnostic Steps**:
1. **Verify Arming**: Check that vehicle arms without pre-arm failures
   ```cpp
   // Pre-arm checks must pass (Source: AP_Arming_Rover.cpp)
   bool AP_Arming_Rover::pre_arm_checks(bool display_failure)
   {
       return AP_Arming::pre_arm_checks(display_failure) &&
              motor_checks(display_failure) &&
              mission_checks(display_failure);
   }
   ```

2. **Check Servo Functions**: Verify `SERVO1_FUNCTION` and `SERVO3_FUNCTION` parameters
   - Steering (typically channel 1): Set to `26` (Ground Steering)
   - Throttle (typically channel 3): Set to `70` (Throttle)

3. **Motor Test**: Use built-in motor test functionality
   - Ground Station: Initial Setup → Optional Hardware → Motor Test
   - Test at 10% power for 2 seconds
   - Verify direction and response

4. **PWM Output Verification**: Check PWM signal generation
   - Monitor `SERVO_OUTPUT_RAW` MAVLink message
   - Normal range: 1000-2000 µs
   - No output suggests flight controller issue

**Common Solutions**:
- **Incorrect servo functions**: Set `SERVO1_FUNCTION=26`, `SERVO3_FUNCTION=70`
- **ESC calibration needed**: Use Mission Planner's ESC calibration feature
- **Power supply issues**: Check ESC power and battery connections
- **Hardware failure**: Replace flight controller or ESC if verified faulty

### Symptom: Steering Inverted or Wrong Direction

**Diagnostic Steps**:
1. **Check RC Input Direction**: 
   - Mission Planner → Initial Setup → Mandatory Hardware → Radio Calibration
   - Verify stick movements produce expected PWM changes

2. **Reverse Steering Channel**: Set `RC1_REVERSED = 1` if steering direction is wrong

3. **Verify Motor Direction**: For skid-steer vehicles:
   - Left motor should be `SERVO1_FUNCTION = 73` (Throttle Left)
   - Right motor should be `SERVO3_FUNCTION = 74` (Throttle Right)

4. **Test Steering Response**: In MANUAL mode, verify steering input produces correct wheel movement

### Symptom: Throttle Not Responding

**Diagnostic Steps**:
1. **Throttle Failsafe Check**: Verify `RC3_MIN`, `RC3_MAX`, `RC3_TRIM` values
2. **Dead Zone Configuration**: Check `RC3_DZ` parameter (typically 30-50)
3. **Throttle Curve**: For boats, verify `MOT_THR_MIN` and `MOT_THR_MAX` settings
4. **Balance Bot Configuration**: For self-balancing vehicles, check `BAL_PITCH_MAX` parameter

**Balance Bot Specific (Source: `Rover/balance_bot.cpp`)**:
```cpp
void Rover::balancebot_pitch_control(float &throttle)
{
    const float demanded_pitch = radians(constrain_float(-throttle * g2.bal_pitch_max * 0.01f + g2.bal_pitch_trim, -g2.bal_pitch_max, g2.bal_pitch_max));
    throttle = g2.attitude_control.get_throttle_out_from_pitch(demanded_pitch, radians(g2.bal_pitch_max), 
                                                               g2.motors.limit.throttle_lower || g2.motors.limit.throttle_upper, G_Dt) * 100.0f;
}
```

## Navigation and Control Problems

### Symptom: Vehicle Won't Follow Waypoints Accurately

**Diagnostic Analysis**:
1. **Navigation Tuning Log Review** (Source: `Rover/Log.cpp`):
   ```cpp
   struct log_Nav_Tuning {
       float wp_distance;      // Distance to current waypoint
       float wp_bearing;       // Bearing to waypoint
       float nav_bearing;      // Navigation bearing
       uint16_t yaw;          // Current heading
       float xtrack_error;     // Cross-track error
   };
   ```

2. **Check Critical Parameters**:
   - `NAVL1_PERIOD`: L1 navigation parameter (default: 8)
   - `WP_RADIUS`: Waypoint acceptance radius (meters)
   - `WP_OVERSHOOT`: Maximum overshoot distance

3. **GPS Performance Verification**:
   - HDOP < 2.0 for good navigation accuracy
   - Satellite count > 6
   - GPS update rate stable at 5-10 Hz

**Troubleshooting Steps**:
1. **Increase Waypoint Radius**: If vehicle overshoots waypoints, increase `WP_RADIUS`
2. **Adjust L1 Navigation**: Increase `NAVL1_PERIOD` for gentler turns, decrease for tighter tracking
3. **Speed Management**: Reduce `WP_SPEED` or `CRUISE_SPEED` for better accuracy
4. **Terrain Compensation**: Enable `WP_SPEED_MIN` for variable terrain

### Symptom: Poor Steering Control

**Steering System Analysis (Source: `Rover/Log.cpp`)**:
```cpp
struct log_Steering {
    int16_t steering_in;        // RC input
    float steering_out;         // Normalized output
    float desired_lat_accel;    // Target lateral acceleration
    float lat_accel;           // Actual lateral acceleration
    float desired_turn_rate;    // Target turn rate
    float turn_rate;           // Actual turn rate
};
```

**Diagnostic Steps**:
1. **Review Steering Logs**: Check for oscillations or poor tracking
2. **PID Tuning**: Adjust `ATC_STR_RAT_P`, `ATC_STR_RAT_I`, `ATC_STR_RAT_D`
3. **Mechanical Issues**: Check for wheel alignment, tire pressure, mechanical binding

**PID Tuning Process**:
1. Start with default values
2. Increase P gain until oscillation appears, then back off 20%
3. Add I gain for steady-state error correction
4. Add D gain for damping if needed

### Symptom: Vehicle Gets Stuck or Lost

**Diagnostic Approach**:
1. **Check EKF Health** (Source: `Rover/ekf_check.cpp`):
   ```cpp
   void Rover::ekf_check()
   {
       // Monitor EKF variances for navigation reliability
       if (ekf_over_threshold()) {
           fail_count++;
           if (fail_count >= EKF_CHECK_ITERATIONS_MAX) {
               GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF variance");
               failsafe_ekf_event();
           }
       }
   }
   ```

2. **Object Avoidance**: Check proximity sensor function and `AVOID_ENABLE` parameter
3. **Fence Configuration**: Verify geofence settings don't trap vehicle
4. **Mission Logic**: Review waypoint sequence for impossible conditions

## Sensor Integration Issues

### GPS Problems

**Symptom**: Poor GPS performance or no GPS lock

**Diagnostic Steps**:
1. **GPS Status Check**:
   - GPS fix type: 3D fix required (GPS_RAW_INT.fix_type = 3)
   - Satellite count: Minimum 6 satellites
   - HDOP: Should be < 2.0 for good accuracy

2. **GPS Configuration Parameters**:
   ```
   GPS_TYPE     = 1    # Auto-detect first GPS
   GPS_TYPE2    = 0    # Second GPS disabled  
   GPS_AUTO_SWITCH = 1 # Enable GPS switching
   GPS_BLEND_MASK = 5  # Blend GPS sources
   ```

3. **RTK GPS Setup** (if applicable):
   - Verify base station corrections
   - Check `GPS_TYPE = 17` for RTK GPS
   - Monitor RTK status in GCS

**Common Solutions**:
- **Antenna placement**: Ensure clear sky view, no metal obstructions
- **Cable quality**: Check for damaged GPS cables
- **EMI interference**: Separate GPS from high-power electronics
- **Configuration reset**: Clear GPS parameters and reconfigure

### Compass Issues

**Symptom**: Compass errors or poor heading accuracy

**Diagnostic Steps**:
1. **Compass Health Check**:
   - Check compass calibration status
   - Monitor compass variance in flight logs
   - Verify correct declination setting

2. **Compass Configuration**:
   ```
   COMPASS_ENABLE = 1      # Enable compass
   COMPASS_AUTODEC = 1     # Auto declination
   COMPASS_EXTERNAL = 1    # External compass preferred
   COMPASS_OFS_X/Y/Z       # Calibration offsets
   ```

3. **Interference Testing**:
   - Perform compass calibration away from metal objects
   - Check for EMI from motors/ESCs
   - Test compass readings at different throttle levels

### IMU Problems

**Symptom**: Attitude estimation errors or vehicle instability

**Diagnostic Steps**:
1. **IMU Health Monitoring**:
   - Check accelerometer and gyroscope readings
   - Monitor IMU temperature compensation
   - Verify vibration levels are acceptable

2. **Vibration Analysis**:
   - Review `VIBRATION` log messages
   - Acceptable levels: < 30 m/s² for accelerometers
   - Balance propellers and check motor mounts

3. **IMU Calibration**:
   - Perform 6-point accelerometer calibration
   - Ensure level surface during calibration
   - Check for bias drift over time

## Communication and Telemetry Problems

### MAVLink Communication Issues

**Diagnostic Approach (Source: `Rover/GCS_MAVLink_Rover.cpp`)**:
```cpp
// MAVLink message handling and telemetry streaming
// Supports multiple simultaneous connections
```

**Common Issues and Solutions**:

1. **No Telemetry Data**:
   - Check `SERIAL_PORT_PROTOCOL` settings
   - Verify baud rate matches GCS configuration
   - Test with different USB cable/port

2. **Intermittent Connections**:
   - Check radio range and antenna orientation
   - Monitor `RSSI` values in telemetry
   - Verify power supply stability

3. **Parameter Upload/Download Failures**:
   - Use slower baud rates for parameter operations
   - Check for packet loss in communication link
   - Retry parameter operations with shorter timeouts

### Telemetry Radio Issues

**Diagnostic Steps**:
1. **Range Testing**: Test communication at various distances
2. **Interference Check**: Change radio frequency if interference detected
3. **Antenna Verification**: Check antenna connections and orientation
4. **Power Supply**: Verify adequate power to radio modules

## Parameter Configuration Issues

### Common Parameter Problems

**Critical Parameters for Rover Operation**:

```
# Motor Configuration
SERVO1_FUNCTION = 26    # Ground Steering
SERVO3_FUNCTION = 70    # Throttle
MOT_PWM_TYPE = 0        # Normal PWM
MOT_PWM_FREQ = 50       # PWM frequency

# Speed Control  
CRUISE_SPEED = 2.0      # Default cruise speed (m/s)
CRUISE_THROTTLE = 50    # Default cruise throttle (%)
WP_SPEED = 2.0          # Waypoint speed
SPEED_MAX = 5.0         # Maximum speed

# Navigation
NAVL1_PERIOD = 8        # L1 navigation parameter
WP_RADIUS = 2           # Waypoint acceptance radius
TURN_RADIUS = 0.9       # Minimum turn radius
```

### Parameter Verification Process

1. **Download Current Parameters**: Save complete parameter list
2. **Compare with Defaults**: Check for unexpected values
3. **Parameter Validation**: Ensure parameters are within valid ranges
4. **Reset if Necessary**: Use "Reset to Default" for corrupted parameters

### Vehicle-Specific Parameter Sets

**Rover/Car Configuration**:
```
FRAME_CLASS = 0         # Rover
MOT_PWM_TYPE = 0        # Normal PWM
SERVO1_FUNCTION = 26    # Ground Steering
```

**Boat Configuration**:
```  
FRAME_CLASS = 2         # Boat
WP_OVERSHOOT = 2        # Acceptable overshoot
LOIT_TYPE = 0           # Forward loiter
```

**Balance Bot Configuration**:
```
FRAME_CLASS = 3         # Balance Bot  
BAL_PITCH_MAX = 2       # Maximum pitch angle
BAL_PITCH_TRIM = 0      # Pitch trim offset
```

## Failsafe System Troubleshooting

### Radio Failsafe Issues

**Failsafe Logic (Source: `Rover/failsafe.cpp`)**:
```cpp
void Rover::failsafe_trigger(FailsafeType failsafe_type, bool on, const char *type_str)
{
    // Set or clear failsafe event bit
    if (on) {
        failsafe.bits |= failsafe_type;
        failsafe.start_time = millis();
    } else {
        failsafe.bits &= ~failsafe_type;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Failsafe Cleared", type_str);
    }
}
```

**Radio Failsafe Configuration**:
```
FS_THR_ENABLE = 1       # Enable throttle failsafe
FS_THR_VALUE = 950      # Failsafe throttle PWM value  
FS_TIMEOUT = 5          # Failsafe timeout (seconds)
FS_ACTION = 1           # RTL on failsafe
```

**Troubleshooting Steps**:
1. **Test Failsafe Trigger**: Turn off transmitter, verify failsafe activates
2. **Check Failsafe Values**: Ensure `FS_THR_VALUE` is below normal range
3. **Timeout Testing**: Verify failsafe triggers within expected timeframe
4. **Recovery Testing**: Confirm failsafe clears when signal restored

### Battery Failsafe

**Battery Monitoring (Source: `Rover/failsafe.cpp`)**:
```cpp
void Rover::handle_battery_failsafe(const char* type_str, const int8_t action)
{
    switch ((FailsafeAction)action) {
        case FailsafeAction::SmartRTL:
        case FailsafeAction::RTL:
        case FailsafeAction::Hold:
            set_mode(mode_rtl, ModeReason::BATTERY_FAILSAFE);
            break;
        case FailsafeAction::Terminate:
            arming.disarm(AP_Arming::Method::BATTERYFAILSAFE);
            break;
    }
}
```

**Battery Failsafe Parameters**:
```
BATT_MONITOR = 4        # Voltage and current monitoring
BATT_CAPACITY = 5000    # Battery capacity (mAh)
BATT_LOW_VOLT = 10.5    # Low voltage threshold
BATT_CRT_VOLT = 10.0    # Critical voltage threshold
BATT_FS_LOW_ACT = 1     # Low battery action (RTL)
BATT_FS_CRT_ACT = 1     # Critical battery action (RTL)
```

### Crash Detection

**Crash Detection Logic (Source: `Rover/crash_check.cpp`)**:
```cpp
void Rover::crash_check()
{
    // Monitor pitch, roll, speed, and gyro rates
    // Trigger crash detection if vehicle appears stuck or crashed
    if (crash_counter >= CRASH_CHECK_TRIGGER_SEC * 10) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::CRASH_CHECK, 
                           LogErrorCode::CRASH_CHECK_CRASH);
        GCS_SEND_TEXT(MAV_SEVERITY_EMERGENCY, "Crash: Going to HOLD");
        set_mode(mode_hold, ModeReason::CRASH_FAILSAFE);
    }
}
```

**Crash Detection Parameters**:
```
FS_CRASH_CHECK = 2      # Enable crash detection and recovery
CRASH_ANGLE = 30        # Maximum pitch/roll angle (degrees)
```

## Log Analysis and Interpretation

### Essential Log Messages

**Navigation Performance (NTUN)**:
- `WpDist`: Distance to current waypoint
- `WpBrg`: Bearing to waypoint  
- `DesYaw`: Desired heading
- `Yaw`: Actual heading
- `XTrack`: Cross-track error

**Motor Control (THR)**:
- `ThrIn`: Throttle input from RC
- `ThrOut`: Actual throttle output
- `DesSpeed`: Desired speed
- `Speed`: Actual speed
- `AccX`: Longitudinal acceleration

**Steering Control (STER)**:
- `SteerIn`: Steering input
- `SteerOut`: Steering output
- `DesLatAcc`: Desired lateral acceleration  
- `LatAcc`: Actual lateral acceleration
- `DesTurnRate`: Desired turn rate
- `TurnRate`: Actual turn rate

### Log Analysis Workflow

1. **Download Logs**: Use Mission Planner or MAVProxy to download `.bin` files
2. **Initial Review**: Check for error messages and warnings
3. **Performance Analysis**: Plot key parameters vs. time
4. **Correlation Analysis**: Look for relationships between inputs and outputs
5. **Issue Identification**: Focus on periods with poor performance

### Common Log Analysis Patterns

**Poor Navigation Accuracy**:
- High cross-track error in NTUN messages
- GPS HDOP > 2.0
- EKF variance spikes

**Motor Control Issues**:
- Large discrepancy between desired and actual speed
- Throttle output at limits (0% or 100%)
- Mechanical resistance indicators

**Communication Problems**:
- Missing or delayed telemetry messages
- Parameter changes not taking effect
- Mode change failures

## Hardware Integration Problems

### Flight Controller Issues

**Common Symptoms**:
- Random resets or brownouts
- Sensor initialization failures
- Communication timeouts

**Diagnostic Steps**:
1. **Power Supply Analysis**: 
   - Check voltage stability under load
   - Verify adequate current capacity
   - Monitor for voltage drops during motor operation

2. **EMI/RFI Testing**:
   - Test with motors disabled
   - Check for interference from high-power devices
   - Verify proper grounding and shielding

3. **Firmware Issues**:
   - Verify correct firmware version for hardware
   - Check for known issues in release notes
   - Consider firmware downgrade if problems started after update

### ESC and Motor Integration

**ESC Calibration Procedure**:
1. Connect throttle servo lead to ESC
2. Power on transmitter with throttle at maximum
3. Connect ESC power while holding throttle high
4. Wait for configuration tones
5. Move throttle to minimum, wait for confirmation tone
6. Test throttle response range

**Motor Direction Verification**:
- Use motor test function at low power
- Verify forward throttle produces forward motion
- Check steering direction matches RC input
- For skid-steer, verify left/right motor assignments

### Sensor Integration Issues

**Rangefinder Integration (Source: `Rover/sensors.cpp`)**:
```cpp
#if AP_RANGEFINDER_ENABLED
void Rover::read_rangefinders()
{
    rangefinder.update();
#if HAL_LOGGING_ENABLED
    Log_Write_Depth();
#endif
}
#endif
```

**Wheel Encoder Integration (Source: `Rover/sensors.cpp`)**:
```cpp
void Rover::update_wheel_encoder()
{
    if (g2.wheel_encoder.num_sensors() > 0) {
        g2.wheel_encoder.update();
        // Log wheel encoder data and send to EKF
    }
}
```

## Performance Optimization

### Speed and Acceleration Tuning

**Key Parameters for Performance**:
```
SPEED_MAX = 5.0         # Maximum speed limit
ATC_SPEED_P = 0.2       # Speed controller P gain
ATC_SPEED_I = 0.2       # Speed controller I gain  
ATC_SPEED_D = 0.0       # Speed controller D gain
ATC_ACCEL_MAX = 2.5     # Maximum acceleration
ATC_DECEL_MAX = 2.5     # Maximum deceleration
```

**Tuning Process**:
1. **Start Conservative**: Begin with low gains and limits
2. **Increase P Gain**: Until slight oscillation appears
3. **Add I Gain**: To eliminate steady-state error
4. **Adjust Limits**: Set realistic acceleration/deceleration limits
5. **Test Various Conditions**: Verify performance across different terrains

### Navigation Optimization

**L1 Navigation Tuning**:
- `NAVL1_PERIOD`: Lower values = tighter tracking, higher values = gentler turns
- `NAVL1_DAMPING`: Damping factor for turn initiation
- `WP_RADIUS`: Balance between accuracy and completion reliability

**Waypoint Following Optimization**:
```
WP_SPEED = 3.0          # Waypoint following speed
WP_SPEED_MIN = 1.0      # Minimum speed in difficult terrain  
WP_OVERSHOOT = 2.0      # Acceptable overshoot distance
WP_PIVOT_ANGLE = 60     # Angle threshold for pivot turns
```

## Advanced Troubleshooting Techniques

### Custom Log Messages

**Adding Custom Telemetry (Source: `Rover/Log.cpp`)**:
```cpp
// Custom log message structure
struct PACKED log_Custom {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float custom_value_1;
    float custom_value_2;
    int16_t custom_value_3;
};

// Write custom data to log
void Rover::Log_Write_Custom(float val1, float val2, int16_t val3)
{
    struct log_Custom pkt = {
        LOG_PACKET_HEADER_INIT(LOG_CUSTOM_MSG),
        time_us : AP_HAL::micros64(),
        custom_value_1 : val1,
        custom_value_2 : val2, 
        custom_value_3 : val3
    };
    logger.WriteBlock(&pkt, sizeof(pkt));
}
```

### Scripting Integration

**Lua Scripting for Advanced Diagnostics**:
```lua
-- Example diagnostic script
function diagnostics()
    local speed = ahrs:groundspeed()
    local heading = ahrs:get_yaw()
    local mode = vehicle:get_mode()
    
    gcs:send_text(6, string.format("Speed: %.1f, Heading: %.0f, Mode: %d", 
                                  speed, math.deg(heading), mode))
    
    return diagnostics, 1000  -- Run every 1 second
end

return diagnostics()
```

### Hardware-in-the-Loop Testing

**SITL Testing for Issue Reproduction**:
```bash
# Start SITL with rover simulation
sim_vehicle.py -v Rover --console --map

# Connect ground station
mavproxy.py --master=tcp:127.0.0.1:5760 --sitl=127.0.0.1:5501

# Upload test mission
wp load test_mission.txt

# Run automated tests
test drive_square
```

### Remote Diagnostics

**Remote Parameter Monitoring**:
```python
# Python script for remote monitoring
from pymavlink import mavutil

# Connect to vehicle
master = mavutil.mavlink_connection('udp:127.0.0.1:14550')

# Monitor specific parameters
while True:
    msg = master.recv_match(blocking=True)
    if msg.get_type() == 'VFR_HUD':
        print(f"Speed: {msg.groundspeed}, Throttle: {msg.throttle}")
    elif msg.get_type() == 'ATTITUDE':
        print(f"Roll: {msg.roll}, Pitch: {msg.pitch}, Yaw: {msg.yaw}")
```

## Troubleshooting Flowcharts

### Vehicle Won't Arm Flowchart

```
Vehicle Won't Arm
        │
        ▼
Check Pre-arm Messages
        │
        ├─ GPS Issue ──► Check GPS lock, satellite count, HDOP
        │
        ├─ Compass Issue ──► Calibrate compass, check interference  
        │
        ├─ RC Issue ──► Check RC calibration, failsafe setup
        │
        ├─ Battery Issue ──► Check voltage, current monitoring
        │
        ├─ Mode Issue ──► Verify valid flight mode selected
        │
        └─ Parameter Issue ──► Reset parameters, reload defaults
```

### Poor Navigation Performance Flowchart

```
Poor Navigation
        │
        ▼
Check GPS Performance
        │
        ├─ Good GPS ──► Check Navigation Parameters
        │              │
        │              ├─ NAVL1_PERIOD too high/low
        │              ├─ WP_SPEED too high
        │              └─ TURN_RADIUS incorrect
        │
        └─ Poor GPS ──► Check GPS Hardware
                       │
                       ├─ Antenna placement
                       ├─ Cable integrity  
                       ├─ EMI interference
                       └─ GPS configuration
```

## Maintenance and Prevention

### Regular Maintenance Schedule

**Weekly Checks**:
- Download and review flight logs
- Check battery health and capacity
- Verify parameter backups are current
- Test failsafe systems

**Monthly Checks**:
- Compass calibration verification
- Motor and servo health inspection
- Communication system range testing
- Firmware update evaluation

**Seasonal Checks**:
- Complete system calibration
- Hardware inspection and cleaning
- Cable and connector examination
- Performance baseline establishment

### Backup and Recovery Procedures

**Parameter Backup**:
```bash
# Save current parameters
mavproxy.py --master=/dev/ttyUSB0 --cmd="param save rover_params.txt"

# Restore parameters  
mavproxy.py --master=/dev/ttyUSB0 --cmd="param load rover_params.txt"
```

**Log Management**:
- Regular log downloads to prevent storage overflow
- Automated log analysis for trend detection
- Log archival with configuration snapshots

### Documentation and Record Keeping

**Essential Records**:
- Configuration change history
- Maintenance and calibration dates
- Issue reports and resolutions
- Performance baseline measurements
- Hardware modification log

This comprehensive troubleshooting guide provides systematic approaches to diagnosing and resolving common ArduPilot Rover issues. Regular use of these procedures will help maintain optimal vehicle performance and minimize operational problems.

For additional support, consult the ArduPilot documentation wiki, community forums, and professional support resources.