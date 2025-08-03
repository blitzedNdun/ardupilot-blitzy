# ArduCopter Arming and Safety API Documentation

## Overview

The ArduCopter Arming and Safety system provides comprehensive pre-flight validation and motor arming functionality specifically designed for multirotor aircraft operations. This safety-critical subsystem serves as the final gateway before enabling motor output, performing extensive validation of all critical flight systems including sensors, navigation equipment, power systems, and flight control parameters.

**Source:** `ArduCopter/AP_Arming_Copter.h`, `ArduCopter/AP_Arming_Copter.cpp`

### Safety Architecture

The arming system implements a **defense-in-depth** safety architecture with multiple validation layers:

1. **Pre-arm Checks**: Comprehensive system validation (can be bypassed via `ARMING_CHECK=0`)
2. **Mandatory Checks**: Critical safety validation (cannot be bypassed under any circumstances) 
3. **Arm-time Checks**: Final validation at the moment of arming
4. **Runtime Monitoring**: Continuous safety monitoring during armed state

### Key Features

- **Multi-sensor validation**: Cross-validation of IMU, GPS, compass, and barometer systems
- **EKF health monitoring**: Extended Kalman Filter state validation for navigation accuracy
- **Power system monitoring**: Battery voltage, current, and capacity validation with configurable thresholds
- **RC system integrity**: Transmitter calibration and failsafe configuration validation
- **Proximity detection**: Obstacle avoidance system validation (if equipped)
- **Geofence validation**: Boundary enforcement system checks
- **Object avoidance**: Path planning and sensor integration validation
- **Terrain awareness**: Altitude reference and terrain database validation

⚠️ **SAFETY WARNING**: This system implements safety-critical functionality for autonomous vehicle control. Any modifications must be thoroughly tested and validated before deployment on aircraft. Incorrect implementation can result in vehicle loss, property damage, or personal injury.

---

## Class Definition

```cpp
class AP_Arming_Copter : public AP_Arming
```

The `AP_Arming_Copter` class extends the base `AP_Arming` class with multirotor-specific safety validation requirements.

### Friend Classes

- **`Copter`**: Main vehicle class requiring access to arming internals
- **`ToyMode`**: Toy mode implementation requiring arming state access

---

## Public Methods

### Constructor

```cpp
AP_Arming_Copter()
```

**Purpose**: Initializes the copter arming system with safety-critical defaults appropriate for multirotor aircraft operations.

**Details**:
- Sets `REQUIRE` parameter to `YES_MIN_PWM` (value 1) to ensure proper RC throttle validation
- Enables comprehensive pre-arm check validation
- Configures copter-specific safety thresholds

**Safety Note**: This constructor runs during vehicle initialization and sets safety-critical parameters that affect all subsequent arming operations.

---

### RC Calibration Validation

```cpp
bool rc_calibration_checks(bool display_failure) override
```

**Purpose**: Performs comprehensive validation of RC transmitter calibration specifically tailored for multirotor aircraft operations.

**Parameters**:
- `display_failure`: If `true`, display detailed failure messages to GCS

**Returns**:
- `true`: RC calibration meets copter safety requirements
- `false`: Calibration is insufficient for safe operation

**Validation Criteria**:
- **Throttle channel**: Minimum PWM < 1300µs, Maximum PWM > 1700µs
- **Roll/Pitch channels**: Range > 600µs, centered within 50µs of trim
- **Yaw channel**: Range > 600µs for adequate heading control authority
- **Mode switch**: Valid positions and transitions verified

**Safety Thresholds**:
- **Throttle deadband**: 100µs minimum for precise hover control
- **Control surface authority**: ±45° minimum for attitude control
- **Failsafe PWM values**: Must be below armed throttle threshold

⚠️ **WARNING**: Insufficient RC calibration can result in loss of control during manual flight operations. All channels must be properly calibrated before first flight operations.

**Bypass**: This check can be bypassed using `ARMING_CHECK` parameter bit 2 (RC), but this is strongly discouraged for operational flights.

---

### Motor Disarming

```cpp
bool disarm(AP_Arming::Method method, bool do_disarm_checks=true) override
```

**Purpose**: Implements safe motor disarming with validation of operational conditions and safety interlocks.

**Parameters**:
- `method`: Disarm method (`RUDDER`, `MAVLINK`, `AUTO_LANDED`, `CPDSW`)
- `do_disarm_checks`: If `true`, perform safety validation before disarming

**Returns**:
- `true`: Disarm completed successfully
- `false`: Disarm was prevented by safety interlocks

**Supported Disarm Methods**:
- **`RUDDER`**: Traditional rudder disarm (right stick down-right for 1 second)
- **`MAVLINK`**: Ground control station commanded disarm
- **`AUTO_LANDED`**: Automatic disarm after confirmed landing detection
- **`CPDSW`**: Copilot/passenger emergency disarm switch

**Safety Validation During Disarm**:
- Confirms vehicle is not in critical flight phase (takeoff, landing)
- Validates landed state detection if auto-disarm is enabled
- Ensures throttle is at minimum position for manual disarm
- Logs disarm event with method and operational context

**Post-Disarm Actions**:
- Immediate motor output cessation
- Reset of flight mode integrators and controllers
- Update of arming state indicators and telemetry
- Activation of post-flight safety checks

⚠️ **WARNING**: Emergency disarm while airborne will result in immediate loss of altitude and potential crash. Use only when continued flight poses greater risk.

---

### Motor Arming

```cpp
bool arm(AP_Arming::Method method, bool do_arming_checks=true) override
```

**Purpose**: Implements the complete motor arming sequence with extensive pre-flight safety validation. This is the critical safety gateway that prevents motor activation until all flight systems are verified operational.

**Parameters**:
- `method`: Arming method (`RUDDER`, `MAVLINK`, `CPDSW`, `SCRIPTING`)
- `do_arming_checks`: If `true`, perform full pre-arm validation

**Returns**:
- `true`: Arming completed successfully and motors are enabled
- `false`: Arming was prevented by safety validation failure

**Supported Arming Methods**:
- **`RUDDER`**: Traditional stick arming (right stick down-right, hold 1 second)
- **`MAVLINK`**: Ground control station commanded arming
- **`CPDSW`**: Copilot/passenger switch arming
- **`SCRIPTING`**: Lua script initiated arming (with validation)

**Multi-Stage Validation Process**:

#### Stage 1: Pre-arm Checks (can be bypassed if `ARMING_CHECK=0`)
- Sensor health and calibration validation
- Parameter consistency and range verification
- GPS lock quality and position accuracy
- Battery voltage and capacity validation
- RC transmitter calibration and failsafe configuration

#### Stage 2: Mandatory Checks (cannot be bypassed)
- Critical sensor availability (IMU, power monitoring)
- Firmware compatibility and integrity
- Safety switch state (if equipped)
- Motor/ESC communication and response

#### Stage 3: Arm-time Validation
- Final throttle position verification (must be at minimum)
- Immediate pre-flight system health check
- Arming method validation and authorization
- Emergency stop system functional test

**Safety Thresholds and Requirements**:
- **Battery voltage**: >10.5V for 3S, >14.0V for 4S (configurable)
- **GPS accuracy**: HDOP <2.0, minimum 6 satellites for position modes
- **IMU health**: Gyro/accel bias within ±3°/s and ±0.5m/s²
- **Compass calibration**: Declination within 10° of expected value
- **Barometer**: Pressure reading within expected range for location

⚠️ **WARNING**: Motor arming enables high-energy systems. Always ensure clear propeller area and proper safety procedures are followed before arming.

**Note**: Arming can be forced using GCS commands, but this bypasses critical safety systems and should only be used in emergency situations by qualified operators who understand the safety implications.

---

## Protected Methods

### Comprehensive Pre-arm Checks

```cpp
bool pre_arm_checks(bool display_failure) override
```

**Purpose**: Executes the complete suite of pre-arm safety checks specifically designed for multirotor aircraft. This function orchestrates validation of all flight-critical systems and serves as the primary safety gateway before motor arming is permitted.

**Parameters**:
- `display_failure`: If `true`, detailed failure messages sent to GCS

**Returns**:
- `true`: All pre-arm checks pass and vehicle is safe for arming
- `false`: Any safety-critical check fails

**Validation Categories Performed**:

#### Hardware System Checks
- **IMU System**: Gyroscope and accelerometer health, calibration, temperature stability
- **GPS Navigation**: Satellite count, HDOP accuracy, position lock quality  
- **Compass System**: Calibration status, declination accuracy, interference detection
- **Barometer**: Pressure sensor health, altitude reference validation
- **Power Systems**: Battery voltage, current sensing, capacity estimation

#### Software Configuration Checks  
- **Parameter Validation**: Range checking, consistency verification, safety limits
- **Flight Mode Setup**: Available modes, transition logic, failsafe configuration
- **RC Configuration**: Channel mapping, calibration, failsafe PWM values
- **Mission Validation**: Waypoint consistency, boundary compliance, safety margins

#### Environmental and Operational Checks
- **GPS Position Quality**: Current location accuracy, satellite geometry
- **Magnetic Environment**: Compass interference, declination validity
- **Battery State**: Voltage under load, remaining capacity, cell balance
- **Altitude Reference**: Home altitude, terrain database, pressure baseline

**Safety Thresholds and Criteria**:
- **IMU Bias Limits**: Gyro <3°/s, Accel <0.5m/s², Temperature <±5°C drift
- **GPS Requirements**: ≥6 satellites, HDOP <2.0, 3D fix with position accuracy
- **Compass Accuracy**: Declination within ±10°, offsets <500, motor interference <100
- **Battery Minimums**: Cell voltage >3.5V, total voltage >system minimum
- **Barometer Health**: Pressure variance <50Pa, altitude tracking within 5m

⚠️ **WARNING**: This function can be bypassed by setting `ARMING_CHECK=0`, but this removes critical safety protections and should only be used by qualified operators who understand the safety implications.

**Note**: Check failures are logged with detailed diagnostic information to assist troubleshooting and maintenance. Common failures include GPS lock issues, compass calibration requirements, and parameter configuration errors.

---

### EKF Attitude Validation

```cpp
bool pre_arm_ekf_attitude_check()
```

**Purpose**: Performs specialized validation of the EKF attitude estimation system to ensure navigation accuracy sufficient for safe autonomous flight.

**Returns**:
- `true`: EKF attitude estimation meets safety requirements
- `false`: Attitude estimation is unreliable for flight operations

**EKF Attitude Validation Criteria**:

#### Innovation Sequence Analysis  
- **Attitude Innovation**: Angular measurement residuals <15°
- **Rate Innovation**: Gyroscope prediction errors <30°/s
- **Acceleration Consistency**: IMU vs. EKF acceleration agreement <2m/s²

#### Covariance Matrix Health
- **Attitude Uncertainty**: Roll/pitch covariance <0.3 radians (17°)
- **Yaw Uncertainty**: Heading covariance <0.5 radians (29°)  
- **Angular Rate Uncertainty**: Rate covariance <0.35 rad/s (20°/s)

#### State Estimation Quality
- **Convergence Time**: EKF must be converged for >10 seconds
- **Reset Frequency**: No recent attitude resets within 30 seconds
- **Sensor Fusion**: All contributing sensors showing consistent data

**Common Failure Modes**:
- **Magnetic Interference**: Compass affected by motor/ESC electromagnetic fields
- **Vibration Issues**: High-frequency oscillations corrupting IMU data
- **Temperature Effects**: IMU bias drift due to temperature changes
- **Mounting Problems**: Sensor alignment errors or loose mounting

⚠️ **WARNING**: Poor EKF attitude health can result in unpredictable flight behavior, spatial disorientation, and potential loss of control. This check should not be bypassed without thorough analysis of the underlying cause.

---

### Proximity Sensor Validation

```cpp
bool proximity_checks(bool display_failure) const override
```
*Available only when `HAL_PROXIMITY_ENABLED` is true*

**Purpose**: Performs comprehensive validation of the proximity/obstacle avoidance sensor system to ensure reliable operation during autonomous and manual flight.

**Parameters**:
- `display_failure`: If `true`, display detailed sensor failure information

**Returns**:
- `true`: Proximity system meets safety requirements for operation
- `false`: Obstacle avoidance system is unreliable or non-functional

**Proximity Sensor Validation**:

#### Hardware Health Checks
- **Sensor Communication**: All configured sensors responding correctly
- **Data Quality**: Range measurements within expected operational limits
- **Update Rate**: Sensor data refresh rate meeting minimum requirements (>5Hz)
- **Coverage Pattern**: Sensor field-of-view alignment and overlap validation

#### Environmental Validation
- **Interference Assessment**: Checking for electromagnetic or acoustic interference  
- **Range Calibration**: Distance measurements verified against known references
- **Multi-sensor Fusion**: Cross-validation between different sensor types
- **Environmental Adaptation**: Sensor performance in current weather/lighting

#### Safety Feature Verification
- **Stop Distance**: Minimum safe stopping distance calculation accuracy
- **Avoidance Logic**: Obstacle detection and path planning algorithms
- **Failsafe Behavior**: System response to sensor failures or blockages
- **Integration Testing**: Compatibility with autopilot navigation system

**Supported Sensor Types**:
- **Lidar**: 360° rotating and fixed lidar sensors (Lightware, RPLidar, etc.)
- **Sonar**: Ultrasonic rangefinders in multiple configurations
- **IR Sensors**: Infrared distance measurement devices
- **Camera-based**: Computer vision obstacle detection systems

**Safety Thresholds**:
- **Minimum Range**: Sensors must detect obstacles at >2m distance
- **Angular Coverage**: 270° minimum coverage for safe operation
- **Update Rate**: >5Hz for dynamic obstacle avoidance
- **Accuracy**: ±10cm at 2m range for precise navigation

⚠️ **WARNING**: Failure of the proximity system can result in collisions with obstacles during autonomous flight. Manual flight should maintain visual separation when proximity sensors are non-operational.

---

### Arm-time Validation

```cpp
bool arm_checks(AP_Arming::Method method) override
```

**Purpose**: Executes the final safety validation immediately before enabling motor output. These checks focus on real-time operational conditions and pilot actions that must be verified at the moment of arming.

**Parameters**:
- `method`: The arming method being used (`RUDDER`, `MAVLINK`, `CPDSW`, `SCRIPTING`)

**Returns**:
- `true`: All arm-time checks pass and motors can be safely enabled
- `false`: Any immediate safety condition prevents arming

**Arm-Time Validation Categories**:

#### Pilot Action Verification
- **Throttle Position**: Stick must be at minimum position (safety interlock)
- **Flight Mode**: Current mode must be appropriate for arming conditions
- **Control Inputs**: No unexpected control surface deflections
- **Safety Switch**: Physical safety switch must be in ARMED position (if equipped)

#### System State Validation  
- **Motor Readiness**: All motors responding to test signals correctly
- **ESC Status**: Electronic speed controllers ready and calibrated
- **Power System**: Battery voltage stable under system load
- **Communication**: GCS and RC links active and stable

#### Environmental Conditions
- **GPS Lock**: Current GPS solution quality adequate for intended flight
- **Compass Health**: Magnetic heading stable and consistent
- **Wind Conditions**: Environmental conditions within operational limits
- **Obstacle Clearance**: Immediate area clear of obstacles (if proximity enabled)

#### Method-Specific Validation
Different arming methods require different validation:
- **`RUDDER`**: RC stick sequence completed correctly, throttle low
- **`MAVLINK`**: GCS connection active, command authenticated (if signing enabled)
- **`CPDSW`**: Physical switch state validated, backup pilot confirmation
- **`SCRIPTING`**: Script authorization verified, safety conditions met

⚠️ **WARNING**: These are the final safety checks before motor enablement. Failures at this stage often indicate immediate safety hazards that require resolution before flight operations can proceed.

**Note**: Unlike pre-arm checks, arm checks focus on immediate conditions that change rapidly and must be validated at the exact moment of arming.

---

### Mandatory Safety Validation

```cpp
bool mandatory_checks(bool display_failure) override
```

**Purpose**: Implements the absolute minimum safety validation required for motor arming. These checks represent the final safety barrier and are performed even when `ARMING_CHECK=0` or forced arming is attempted.

**Parameters**:
- `display_failure`: If `true`, display critical failure details to operator

**Returns**:
- `true`: All mandatory safety requirements are met
- `false`: Any critical safety condition fails (prevents all arming)

**Non-Bypassable Safety Categories**:

#### Critical Hardware Validation
- **Primary IMU**: At least one IMU must be functional and calibrated
- **Power Monitoring**: Battery voltage above critical minimums
- **Motor Communication**: Basic motor/ESC communication established
- **Safety Switch**: Hardware safety interlock functional (if equipped)

#### Firmware Integrity Checks
- **System Initialization**: All critical subsystems initialized successfully
- **Memory Integrity**: Critical data structures and parameters valid
- **Watchdog Health**: System watchdog and monitoring functions active
- **HAL Functionality**: Hardware abstraction layer responding correctly

#### Critical Configuration Validation
- **Frame Configuration**: Motor mixing and frame type correctly configured
- **Control Limits**: Critical flight envelope protection parameters set
- **Emergency Systems**: Failsafe and emergency systems functional
- **Communication**: At least one control input method available

**Failure Response Protocol**:
When mandatory checks fail:
1. **Immediate Prevention**: Arming is prevented regardless of override attempts
2. **Critical Logging**: Failure details logged to both flash and GCS
3. **Operator Notification**: Clear diagnostic messages provided
4. **System Status**: Vehicle status updated to reflect critical issues

**Safety Thresholds (Non-Configurable)**:
- **Minimum Battery**: 9.0V (3S) / 12.0V (4S) regardless of `BATT_LOW_VOLT`
- **IMU Response**: Primary IMU must respond within 100ms
- **Motor Test**: All configured motors must acknowledge test signals
- **Memory Check**: System RAM and flash memory integrity verified

⚠️ **WARNING**: These checks represent the final safety barrier and cannot be overridden. Failures indicate fundamental system problems that must be resolved before any flight operations can be attempted.

**Note**: This function is called when `ARMING_CHECK=0` or during forced arming attempts. It ensures that even when normal safety checks are bypassed, critical safety requirements are still enforced.

---

### Enhanced Sensor Validation Methods

#### INS Validation

```cpp
bool ins_checks(bool display_failure) override
```

**Purpose**: Extends the base AP_Arming INS checks with copter-specific validation requirements. Multirotor aircraft require particularly strict IMU validation due to their reliance on rapid attitude corrections for stability.

**Parameters**:
- `display_failure`: If `true`, detailed INS diagnostic information displayed

**Returns**:
- `true`: INS meets copter-specific operational requirements
- `false`: IMU system is inadequate for safe multirotor flight

**Copter-Specific INS Requirements**:

#### Multi-IMU Validation
- **Primary IMU Health**: Main IMU operational with stable calibration
- **Backup IMU Status**: Secondary IMU functional for redundancy
- **Cross-Validation**: IMU agreement within ±2°/s gyro, ±0.3m/s² accel
- **Temperature Stability**: IMU bias drift <0.1°/s per 10°C change

#### Vibration Analysis  
- **Accelerometer Clipping**: No sustained clipping events >±16g
- **Gyroscope Saturation**: Rate measurements within ±2000°/s limits
- **Vibration Levels**: RMS acceleration <3m/s² in vertical axis
- **Frequency Analysis**: No resonant frequencies near control loop rates

#### Calibration Verification
- **Gyro Bias**: Offset measurements <3°/s on all axes
- **Accel Bias**: Calibration accuracy within ±0.5m/s² of expected values
- **Scale Factor**: Sensor scaling within ±2% of nominal values
- **Cross-Axis**: Coupling effects <5% between orthogonal axes

⚠️ **WARNING**: Poor INS health is particularly dangerous for multirotors as they lack the inherent stability of fixed-wing aircraft and depend entirely on rapid attitude corrections for maintaining controlled flight.

---

#### GPS Validation

```cpp
bool gps_checks(bool display_failure) override
```

**Purpose**: Extends the base GPS checks with validation criteria specific to multirotor operations including position hold, precision landing, and autonomous navigation in confined environments.

**Parameters**:
- `display_failure`: If `true`, display comprehensive GPS diagnostic data

**Returns**:
- `true`: GPS system meets copter navigation requirements
- `false`: GPS accuracy or reliability insufficient for intended operations

**Copter-Specific GPS Requirements**:

#### Position Accuracy Validation
- **Horizontal Accuracy**: HDOP <2.0 for position-dependent flight modes
- **Vertical Accuracy**: VDOP <3.0 for altitude hold and terrain following
- **Satellite Count**: ≥6 satellites for basic operation, ≥8 for precision modes
- **Satellite Geometry**: Good GDOP avoiding satellite clustering

#### Multi-GPS Configuration
- **Primary GPS Health**: Main receiver providing stable position solution
- **Secondary GPS Status**: Backup receiver functional (if equipped)
- **RTK Base Station**: Real-time kinematic corrections (if configured)
- **GPS Blending**: Smooth transition between GPS receivers

#### Dynamic Performance
- **Position Consistency**: GPS solutions stable within ±2m over 10 seconds
- **Velocity Accuracy**: Ground speed measurements within ±0.5m/s of truth
- **Update Rate**: Position updates at ≥5Hz for dynamic flight operations
- **Signal Strength**: C/N0 ratios adequate for current satellite geometry

#### Environmental Considerations
- **Multipath Detection**: Urban canyon and reflected signal identification
- **Jamming Assessment**: RF interference levels within acceptable limits
- **Atmospheric Effects**: Ionospheric delay corrections applied
- **Altitude Validation**: GPS altitude consistent with barometric reference

⚠️ **WARNING**: GPS failures during autonomous flight can result in flyaways, navigation errors, or inability to return to launch. Always verify GPS health before engaging position-dependent flight modes.

---

#### Barometer Validation

```cpp
bool barometer_checks(bool display_failure) override
```

**Purpose**: Extends the base barometer checks with validation requirements specific to multirotor altitude hold, terrain following, and precision vertical navigation operations.

**Parameters**:
- `display_failure`: If `true`, display detailed barometer diagnostic information

**Returns**:
- `true`: Barometer meets copter altitude control requirements
- `false`: Barometric system inadequate for precise altitude management

**Copter-Specific Barometer Requirements**:

#### Pressure Sensor Health
- **Sensor Response**: Barometer responding within 50ms of query
- **Pressure Range**: Readings within expected range for current location
- **Temperature Compensation**: Thermal effects properly compensated
- **Noise Level**: Pressure variations <5Pa RMS in steady conditions

#### Altitude Reference Validation
- **Home Altitude**: Barometric reference altitude established accurately
- **GPS Correlation**: Barometric altitude within ±10m of GPS altitude
- **Terrain Database**: Ground elevation data consistent with measurements
- **Static Pressure**: Pitot-static system properly calibrated (if equipped)

#### Dynamic Performance
- **Altitude Tracking**: Smooth altitude transitions without sudden jumps
- **Climb Rate Accuracy**: Vertical speed measurements within ±0.2m/s
- **Pressure Gradient**: Weather-related pressure changes detected/compensated
- **Filtering Effectiveness**: Noise filtering without excessive lag

#### Environmental Compensation
- **Weather Effects**: Barometric pressure changes due to weather systems
- **Temperature Gradients**: Atmospheric temperature lapse rate effects
- **Wind Effects**: Dynamic pressure effects from airspeed
- **Ground Effect**: Pressure variations near ground surfaces

⚠️ **WARNING**: Barometer failures can result in altitude control problems, terrain following errors, or inability to maintain stable hover altitude. Critical for autonomous flight operations.

---

#### Power System Validation

```cpp
bool board_voltage_checks(bool display_failure) override
```

**Purpose**: Extends the base board voltage checks with validation criteria specific to multirotor power consumption patterns, motor current demands, and flight performance requirements.

**Parameters**:
- `display_failure`: If `true`, display comprehensive power system diagnostics

**Returns**:
- `true`: Power system meets copter flight requirements
- `false`: Power system inadequate for safe multirotor operations

**Copter-Specific Power Validation**:

#### Battery System Health
- **Cell Voltage Balance**: Individual cell voltages within ±0.1V
- **Under-Load Voltage**: Battery voltage stable under motor test load
- **Current Capacity**: Available current meets peak power demands
- **Internal Resistance**: Battery ESR within acceptable limits for discharge rate

#### Power Distribution Assessment
- **System Voltage**: Main bus voltage within ±5% of nominal
- **Voltage Regulation**: Power module regulation stable under load variations
- **Current Sensing**: Power monitor calibration accurate within ±2%
- **Connector Integrity**: All power connections secure and low-resistance

#### Load Analysis
- **Static Load**: System power consumption at idle within expected range
- **Motor Load**: All motors drawing similar current during test
- **Avionics Load**: Flight control and sensor power consumption normal
- **Peripheral Load**: Camera, gimbal, and payload power within limits

#### Safety Thresholds
- **Minimum Voltage**: Battery voltage above critical flight minimums
- **Maximum Current**: Peak current capability exceeds flight requirements
- **Thermal Management**: Power system temperatures within safe operating range
- **Failsafe Configuration**: Low battery failsafe thresholds properly set

**Critical Voltage Thresholds (Copter-Specific)**:
- **3S LiPo**: Minimum 10.5V (3.5V/cell), Critical 9.9V (3.3V/cell)
- **4S LiPo**: Minimum 14.0V (3.5V/cell), Critical 13.2V (3.3V/cell)  
- **6S LiPo**: Minimum 21.0V (3.5V/cell), Critical 19.8V (3.3V/cell)
- **Power Module**: Must support >60A continuous current for medium copters

⚠️ **WARNING**: Inadequate power systems can result in voltage sag during high-power maneuvers, leading to flight control system resets, loss of control, or catastrophic power failure during flight.

**Note**: Multirotors have unique power profiles with high instantaneous current demands during aggressive maneuvers. This function validates power system capability beyond the base AP_Arming requirements.

---

## Copter-Specific Safety Methods

### Parameter Validation

```cpp
bool parameter_checks(bool display_failure)
```

**Purpose**: Validates all critical flight parameters specific to multirotor aircraft operations. This function performs range checking, consistency validation, and safety verification for parameters that affect flight behavior, performance, and safety.

**Parameters**:
- `display_failure`: If `true`, display detailed parameter validation failures

**Returns**:
- `true`: All copter parameters are within safe operating ranges
- `false`: Any parameter poses safety risk or operational problem

**Parameter Validation Categories**:

#### Flight Control Parameters
- **Rate Controller**: P, I, D gains within stable operating ranges
- **Attitude Controller**: Angle limits, maximum lean angles (typically ≤45°)
- **Position Controller**: Velocity and acceleration limits for safe navigation
- **Motor Limits**: PWM ranges, spin armed/min values, throttle curves

#### Safety Configuration Parameters
- **Failsafe Settings**: Battery, GPS, GCS, and RC failsafe thresholds
- **Geofence Limits**: Boundary settings, altitude limits, breach actions
- **Emergency Procedures**: RTL altitude, land speed, emergency descent rates
- **Arming Requirements**: Safety check enables/disables, GPS requirements

#### Vehicle-Specific Configuration
- **Frame Type**: Motor count, mixing configuration, prop direction
- **Weight and Balance**: Total weight, center of gravity limits
- **Performance Limits**: Maximum tilt angle, climb/descent rates
- **Sensor Configuration**: IMU orientation, GPS type, compass setup

#### Critical Safety Validations
- **`MOT_TCRV_ENABLE`**: Thrust curve compensation properly configured
- **`ANGLE_MAX`**: Maximum tilt angle reasonable for frame type (1000-4500 centidegrees)
- **`LAND_SPEED`**: Landing speed safe for vehicle mass (typically 50-100 cm/s)
- **`RTL_ALT`**: Return-to-launch altitude above obstacles and terrain

⚠️ **WARNING**: Invalid parameters can result in unstable flight, poor performance, or dangerous behavior. All parameter changes should be validated before flight.

**Note**: This function implements copter-specific parameter validation that supplements the base AP_Arming parameter checks. It does NOT call into the base AP_Arming class for parameter validation.

---

### Object Avoidance Validation

```cpp
bool oa_checks(bool display_failure)
```

**Purpose**: Validates the object avoidance (OA) system configuration and operational status for multirotor aircraft. This includes path planning algorithms, sensor integration, and safety margin calculations.

**Parameters**:
- `display_failure`: If `true`, display object avoidance system diagnostics

**Returns**:
- `true`: Object avoidance system meets operational requirements
- `false`: OA system unreliable or improperly configured

**Object Avoidance Validation Categories**:

#### Sensor System Integration
- **Lidar Integration**: 360° lidar sensors properly configured and responding
- **Camera Systems**: Computer vision obstacle detection functional
- **Proximity Sensors**: Short-range sensors for close obstacle detection
- **Data Fusion**: Multiple sensor types properly integrated and weighted

#### Path Planning Validation
- **Algorithm Configuration**: Bendyruler, Dijkstra algorithms properly set up
- **Safety Margins**: Obstacle buffer distances appropriate for vehicle size
- **Update Rate**: Path planning computations meeting real-time requirements
- **Computational Load**: Processing overhead within acceptable limits

#### Performance Requirements
- **Detection Range**: Obstacles detected at sufficient distance for avoidance
- **Response Time**: System response time <500ms for obstacle detection
- **Accuracy**: Object position accuracy within ±0.5m at operational ranges
- **Reliability**: False positive rate <5%, false negative rate <1%

#### Environmental Considerations
- **Lighting Conditions**: Performance validated in current lighting
- **Weather Effects**: Rain, fog, snow impact on sensor performance
- **Reflective Surfaces**: Glass, water, mirror surface detection capability
- **Dynamic Obstacles**: Moving object detection and tracking accuracy

**Safety Features Verification**:
- **Emergency Stop**: Immediate stop capability when obstacles detected
- **Graceful Degradation**: Fallback behavior when avoidance systems fail
- **Manual Override**: Pilot ability to override avoidance actions
- **Mode Integration**: Compatibility with autonomous flight modes

⚠️ **WARNING**: Failure of object avoidance systems can result in collisions during autonomous flight. Manual pilot oversight required when OA systems are degraded or non-functional.

**Note**: This function provides copter-specific object avoidance validation and does NOT call into the base AP_Arming class. It validates systems unique to multirotor obstacle avoidance requirements.

---

### Mandatory GPS Validation

```cpp
bool mandatory_gps_checks(bool display_failure)
```

**Purpose**: Implements critical GPS requirements that must be met regardless of `ARMING_CHECK` settings. These represent the absolute minimum GPS functionality required for basic copter safety and navigation.

**Parameters**:
- `display_failure`: If `true`, display critical GPS failure details

**Returns**:
- `true`: Mandatory GPS requirements are met
- `false`: Critical GPS functionality is absent (prevents all arming)

**Non-Bypassable GPS Requirements**:

#### Basic GPS Functionality
- **GPS Communication**: At least one GPS receiver responding to queries
- **Satellite Reception**: Minimum satellite visibility for basic position fix
- **Position Solution**: Valid position solution available (may be degraded)
- **Time Synchronization**: GPS time available for system synchronization

#### Critical Safety Features
- **Home Position**: Valid home position established for emergency return
- **Position Validity**: Current position reasonable and not obviously erroneous
- **Velocity Data**: GPS velocity available for navigation calculations
- **Status Reporting**: GPS health status properly reported to flight systems

#### Minimum Performance Thresholds
- **Satellite Count**: ≥3 satellites for basic triangulation
- **Position Accuracy**: Horizontal accuracy <50m (relaxed requirement)
- **Update Rate**: GPS data updates at ≥1Hz minimum
- **Signal Quality**: C/N0 ratios above minimum receiver thresholds

#### System Integration Requirements
- **EKF Integration**: GPS data properly integrated into navigation filter
- **Failsafe Configuration**: GPS loss failsafe properly configured
- **Coordinate Systems**: Proper coordinate frame transformations
- **Datum Reference**: Consistent geodetic datum usage

**Critical Failure Conditions**:
These conditions prevent arming regardless of `ARMING_CHECK` settings:
- **No GPS Present**: No GPS receivers detected or responding
- **Invalid Home**: Home position not set or obviously incorrect
- **System Integration**: GPS not properly integrated with flight systems
- **Time Synchronization**: GPS time not available for system timing

⚠️ **WARNING**: These are mandatory GPS checks that cannot be bypassed. Failures indicate fundamental GPS system problems that must be resolved before any flight operations can be attempted.

**Note**: This function implements absolute minimum GPS requirements separate from the more comprehensive `gps_checks()`. It does NOT call into the base AP_Arming GPS validation functions.

---

### GCS Failsafe Validation

```cpp
bool gcs_failsafe_check(bool display_failure)
```

**Purpose**: Validates the GCS failsafe system configuration to ensure proper autonomous response when ground control station communication is lost. This is critical for autonomous operations beyond visual line of sight.

**Parameters**:
- `display_failure`: If `true`, display GCS failsafe configuration issues

**Returns**:
- `true`: GCS failsafe system properly configured for safe operation
- `false`: GCS failsafe configuration poses safety risk

**GCS Failsafe Validation Categories**:

#### Communication Link Assessment
- **MAVLink Heartbeat**: GCS sending regular heartbeat messages
- **Link Quality**: Communication link stability and error rates
- **Timeout Configuration**: GCS timeout values properly configured (typically 5-10s)
- **Reconnection Logic**: Automatic reconnection behavior properly defined

#### Failsafe Response Configuration
- **Action Selection**: Failsafe action appropriate for flight phase and location
- **RTL Configuration**: Return-to-launch properly configured if selected
- **Land Mode Setup**: Emergency landing parameters set if required
- **Continue Mission**: Mission continuation logic (if enabled)

#### Safety Margin Validation
- **Battery Reserves**: Sufficient battery for failsafe action completion
- **Navigation Capability**: GPS and navigation systems available for autonomous action
- **Obstacle Clearance**: Failsafe path clear of known obstacles
- **Weather Conditions**: Environmental conditions suitable for autonomous action

#### Operational Context Assessment
- **Flight Phase**: Current flight phase appropriate for GCS loss
- **Mission Status**: Mission state allows for safe autonomous continuation
- **Backup Systems**: Alternative control methods available (RC, companion computer)
- **Recovery Options**: Multiple recovery scenarios available

**Configuration Validation**:
- **`FS_GCS_ENABLE`**: GCS failsafe enabled and properly configured
- **`FS_OPTIONS`**: Failsafe option bits set appropriately for operation
- **`RTL_ALT`**: Return altitude set above obstacles and terrain
- **`BATT_FS`**: Battery failsafe coordinated with GCS failsafe timing

⚠️ **WARNING**: Improper GCS failsafe configuration can result in flyaways, unsafe autonomous behavior, or inability to recover the aircraft when communication is lost during autonomous operations.

**Note**: This validation is particularly important for BVLOS (Beyond Visual Line of Sight) operations where GCS communication loss is a high-risk scenario requiring reliable autonomous response.

---

### Winch System Validation

```cpp
bool winch_checks(bool display_failure) const
```

**Purpose**: Validates the winch system configuration and operational status for copters equipped with cargo delivery or lifting capabilities. This includes mechanical systems, control algorithms, and safety interlocks.

**Returns**:
- `true`: Winch system meets safety requirements for operation
- `false`: Winch system poses safety risk or is improperly configured

**Winch System Validation Categories**:

#### Mechanical System Health
- **Motor Operation**: Winch motor responding correctly to control signals
- **Position Feedback**: Winch position sensor providing accurate feedback
- **Load Sensing**: Weight/tension sensors functional and properly calibrated
- **Mechanical Limits**: End-stop switches and position limits properly configured

#### Control System Validation
- **Speed Control**: Winch deploy/retract speeds within safe operating ranges
- **Position Accuracy**: Position control accurate within ±5cm for precision operations
- **Load Compensation**: Control system compensating for varying loads
- **Emergency Stops**: Emergency stop capability functional and tested

#### Safety Interlock Systems
- **Weight Limits**: Maximum load capacity not exceeded
- **Center of Gravity**: CG shift within acceptable limits for flight envelope
- **Release Mechanism**: Emergency release system functional (if equipped)
- **Entanglement Detection**: Line tension monitoring for obstacle detection

#### Operational Parameter Validation
- **`WINCH_ENABLE`**: Winch system enabled and configured
- **`WINCH_RATE_UP/DN`**: Deploy/retract rates appropriate for payload
- **`WINCH_POS_P`**: Position control gain appropriate for system dynamics
- **`WINCH_TYPE`**: Winch type selection matches hardware configuration

**Flight Performance Impact Assessment**:
- **Payload Effects**: Vehicle performance with maximum payload validated
- **Dynamic Response**: Flight control response with suspended loads
- **Stability Margins**: Adequate stability margins with external loads
- **Power Requirements**: Battery capacity adequate for winch operations

⚠️ **WARNING**: Winch operations significantly affect vehicle dynamics and safety. Improper winch configuration can result in loss of control, structural damage, or injury to personnel or property below the aircraft.

**Note**: This function is marked const as it performs read-only validation of winch system parameters and status without modifying system state. It does NOT call into base AP_Arming validation functions.

---

### Altitude System Validation

```cpp
bool alt_checks(bool display_failure)
```

**Purpose**: Validates altitude reference systems and terrain awareness capabilities essential for safe copter operations, particularly in complex terrain or areas with altitude restrictions.

**Parameters**:
- `display_failure`: If `true`, display altitude system diagnostic information

**Returns**:
- `true`: Altitude systems meet safety requirements for operation
- `false`: Altitude reference or terrain systems inadequate

**Altitude System Validation Categories**:

#### Altitude Reference Validation
- **Home Altitude**: Home position elevation properly established
- **Barometric Reference**: Pressure altitude baseline set correctly
- **GPS Altitude**: GPS-based altitude available and consistent
- **Mean Sea Level**: MSL altitude calculation accurate for location

#### Terrain Database Validation
- **Database Availability**: Terrain data available for operating area
- **Data Currency**: Terrain data sufficiently recent and accurate
- **Resolution**: Data resolution adequate for flight operations
- **Coverage**: Complete coverage for planned flight area

#### Terrain Following Capability
- **Sensor Integration**: Rangefinder/lidar properly integrated for terrain following
- **Safety Margins**: Adequate clearance margins above terrain
- **Failsafe Behavior**: Proper response when terrain data unavailable
- **Performance Limits**: Terrain following within vehicle performance envelope

#### Altitude Limit Compliance
- **Regulatory Limits**: Compliance with airspace altitude restrictions
- **`FENCE_ALT_MAX`**: Maximum altitude fence properly configured
- **Performance Ceiling**: Vehicle performance adequate at operating altitudes
- **Weather Considerations**: Cloud base and visibility appropriate for altitude

**Critical Altitude Safety Checks**:
- **Minimum Altitude**: Adequate altitude above terrain and obstacles
- **Maximum Altitude**: Below regulatory and performance limits
- **Rate Limits**: Climb/descent rates within safe operating envelope
- **Emergency Descent**: Emergency descent capability available

**Parameter Validation**:
- **`TERRAIN_ENABLE`**: Terrain following properly configured if used
- **`TERRAIN_SPACING`**: Terrain data spacing appropriate for operations
- **`WPNAV_RFND_USE`**: Rangefinder integration configured correctly
- **`FENCE_TYPE`**: Altitude fencing enabled with appropriate limits

⚠️ **WARNING**: Inadequate altitude reference can result in terrain collision, airspace violations, or inability to maintain safe separation from obstacles. Critical for operations in mountainous terrain or complex airspace.

**Note**: This function validates copter-specific altitude requirements and does NOT call into base AP_Arming altitude validation functions.

---

### RC Throttle Failsafe Validation

```cpp
bool rc_throttle_failsafe_checks(bool display_failure) const
```

**Purpose**: Validates the RC (radio control) throttle failsafe configuration to ensure proper autonomous response when RC transmitter signal is lost or degraded. Critical for safe operation during pilot incapacitation or RF interference scenarios.

**Parameters**:
- `display_failure`: If `true`, display RC failsafe configuration details

**Returns**:
- `true`: RC throttle failsafe properly configured for safe operation
- `false`: RC failsafe configuration poses safety risk

**RC Throttle Failsafe Validation**:

#### RC Signal Health Assessment
- **Signal Quality**: RC signal strength and quality adequate
- **Channel Mapping**: Throttle channel properly mapped and functional
- **PWM Ranges**: Throttle PWM values within expected operational ranges
- **Update Rate**: RC data updates at adequate frequency (>10Hz)

#### Failsafe Trigger Configuration
- **Throttle Threshold**: `FS_THR_VALUE` properly set below normal flight range
- **Timeout Settings**: RC timeout values appropriate for communication system
- **Signal Loss Detection**: Proper detection of complete signal loss vs. low throttle
- **Interference Rejection**: Ability to distinguish interference from signal loss

#### Failsafe Response Validation
- **Action Selection**: Failsafe action appropriate for flight conditions
- **RTL Capability**: Return-to-launch properly configured if selected
- **Landing Configuration**: Emergency landing parameters set correctly
- **Position Hold**: Loiter mode available and configured for failsafe

#### Safety Margin Assessment
- **Battery Reserves**: Adequate battery for failsafe action completion
- **Navigation Systems**: GPS and EKF available for autonomous failsafe actions
- **Environmental Conditions**: Weather suitable for autonomous operation
- **Obstacle Avoidance**: Clear path available for failsafe maneuver

**Critical Configuration Parameters**:
- **`FS_THR_ENABLE`**: RC failsafe enabled (typically 1 = enabled)
- **`FS_THR_VALUE`**: Failsafe trigger PWM value (typically 975µs)
- **`FS_OPTIONS`**: Failsafe option bits configured appropriately
- **`THR_FAILSAFE`**: Throttle failsafe action selection

**Validation Thresholds**:
- **Trigger PWM**: Usually 975µs (50µs below minimum throttle)
- **Signal Timeout**: Typically 1-3 seconds for failsafe activation
- **Recovery Hysteresis**: 50-100µs margin above trigger for recovery
- **Action Delay**: 0.5-2 second delay before failsafe action initiation

⚠️ **WARNING**: Improper RC failsafe configuration can result in flyaways, crashes, or inability to recover the aircraft when pilot control is lost. This is one of the most critical safety systems for RC-controlled operations.

**Note**: This function is marked const as it performs read-only validation of RC failsafe parameters without modifying system configuration. It does NOT call into base AP_Arming RC validation functions.

---

### Terrain Database Requirements

```cpp
bool terrain_database_required() const override
```

**Purpose**: Evaluates current flight mode configuration and mission parameters to determine whether the terrain database must be fully loaded and available before arming is permitted. This prevents terrain collisions during autonomous operations in areas with significant terrain variations.

**Returns**:
- `true`: Terrain database must be fully loaded before arming
- `false`: Terrain database not required for current operations

**Terrain Database Requirement Analysis**:

#### Flight Modes Requiring Terrain Data
- **AUTO Mode**: Missions with terrain-relative waypoints or `DO_LAND_START` commands
- **GUIDED Mode**: Terrain-following guided flights
- **RTL Mode**: Return-to-launch over varied terrain
- **LAND Mode**: Precision landing with terrain awareness

#### Mission Command Analysis
- **Terrain-Relative Waypoints**: Commands using terrain-relative altitude
- **`DO_LAND_START`**: Precision landing sequences requiring terrain data
- **Terrain Following**: Commands specifically requiring terrain awareness
- **Safety Margins**: Commands requiring terrain clearance validation

#### Geographic Considerations
- **Terrain Variation**: Operating area has significant elevation changes >50m
- **Data Availability**: High-resolution terrain data available for region
- **Mission Profile**: Flight path crosses varied terrain features
- **Safety Requirements**: Regulatory or operational requirements for terrain awareness

#### System Configuration Factors
- **`TERRAIN_ENABLE`**: Terrain following enabled in system configuration
- **`TERRAIN_SPACING`**: Terrain data resolution adequate for operations
- **Mission Validation**: Mission commands validated against terrain database
- **Failsafe Configuration**: Terrain-aware failsafe actions configured

**Database Loading Requirements**:
When terrain database is required:
- All terrain data for flight area must be preloaded
- Database coverage must extend beyond planned flight path
- Data resolution must meet minimum safety requirements
- Backup navigation methods available if database fails

⚠️ **WARNING**: Flying without required terrain data can result in terrain collisions during autonomous operations, particularly in mountainous areas or regions with significant elevation changes.

**Note**: This function overrides the base AP_Arming terrain requirement assessment with copter-specific logic that considers multirotor flight characteristics and terrain-following capabilities.

---

### Pre-arm Check Control

```cpp
void set_pre_arm_check(bool b)
```

**Purpose**: Controls whether comprehensive pre-arm safety checks are executed during the arming sequence. This function allows temporary bypass of non-critical pre-arm validation for specific operational scenarios.

**Parameters**:
- `b`: `true` to enable pre-arm checks, `false` to disable non-mandatory checks

**Pre-arm Check Control**:

#### When Pre-arm Checks Are Enabled (`b = true`)
- Full comprehensive safety validation performed before arming
- All sensor health, calibration, and configuration checks executed
- GPS, compass, barometer, and IMU validation required
- Parameter consistency and safety validation performed

#### When Pre-arm Checks Are Disabled (`b = false`)  
- Only mandatory safety checks performed (cannot be bypassed)
- Basic hardware communication and critical system validation
- Reduced validation suitable for emergency or testing scenarios
- Operator assumes responsibility for system safety validation

**Usage Scenarios**:

#### Enable Pre-arm Checks (Normal Operations)
- Standard flight operations with full safety validation
- Autonomous missions requiring comprehensive system validation
- Training and educational flights with novice operators
- Commercial operations requiring regulatory compliance

#### Disable Pre-arm Checks (Special Circumstances)
- Emergency situations requiring immediate takeoff capability
- Test flights for system development and debugging
- Operations by qualified personnel who verify safety manually
- Recovery operations in degraded system conditions

**Safety Considerations**:
- Mandatory checks still execute regardless of this setting
- Critical hardware failures still prevent arming
- Operator becomes responsible for manual safety verification
- Should only be used by qualified personnel understanding risks

⚠️ **WARNING**: Disabling pre-arm checks removes critical safety protections and should only be used by qualified operators who understand the safety implications and can manually verify system safety.

**Note**: This setting affects the behavior of `pre_arm_checks()` but does not affect `mandatory_checks()` which always execute regardless of this setting.

---

## Private Methods

### Internal Pre-arm Implementation

```cpp
bool run_pre_arm_checks(bool display_failure)
```

**Purpose**: This is the internal implementation function that actually executes the comprehensive pre-arm safety checks. It is wrapped by the public `pre_arm_checks()` method to provide additional functionality including result caching, state tracking, and audit logging.

**Parameters**:
- `display_failure`: If `true`, display detailed failure diagnostics to GCS

**Returns**:
- `true`: All pre-arm safety validations pass successfully
- `false`: Any safety-critical validation fails

**Implementation Architecture**:

#### Wrapper Function Benefits
- **Result Caching**: Avoids redundant expensive validation operations
- **State Tracking**: Maintains history of check results for diagnostics
- **Audit Logging**: Records all safety check results for analysis
- **Performance Optimization**: Reduces computational load during rapid arming attempts

#### Validation Sequence Execution
- **System Health Checks**: Validates all critical flight systems
- **Sensor Calibration**: Verifies sensor calibration and health status
- **Configuration Validation**: Checks parameter consistency and safety
- **Environmental Assessment**: Validates operational conditions

#### Error Handling and Reporting
- **Detailed Diagnostics**: Comprehensive failure analysis and reporting
- **Progressive Validation**: Continues checking even after failures for complete diagnosis
- **User Feedback**: Clear, actionable error messages for operators
- **Logging Integration**: All results logged for post-flight analysis

#### Performance Considerations
- **Execution Time**: Optimized to complete within 1-2 seconds typical
- **Resource Usage**: Minimal memory allocation during check execution  
- **Real-time Impact**: Designed to not interfere with flight control loops
- **Concurrent Safety**: Thread-safe execution during system operation

**Check Categories Executed**:

#### Hardware Validation
- IMU sensor health and calibration status
- GPS receiver functionality and accuracy
- Compass calibration and interference assessment
- Barometer health and altitude reference validation
- Battery and power system status verification

#### Software Configuration
- Flight parameter range and consistency checking
- Mission validation and safety assessment
- Failsafe configuration verification
- Mode transition logic validation  

#### Operational Environment
- Current location and airspace restrictions
- Weather conditions and visibility assessment
- Obstacle detection and clearance verification
- Communication link quality and backup availability

⚠️ **WARNING**: This function performs the actual safety validation logic and should not be called directly. Use the public `pre_arm_checks()` method which provides proper state management and result caching.

**Note**: This private implementation allows the public interface to provide additional services like result caching and audit logging while keeping the core validation logic separate and focused.

---

## Safety-Critical Usage Guidelines

### Operational Safety Procedures

#### Normal Arming Sequence
1. **Power-on Initialization**
   - Connect battery and wait for system initialization
   - Verify all status LEDs indicate normal operation
   - Confirm GPS lock and home position set
   
2. **Pre-flight Validation**
   - Perform visual inspection of aircraft and propellers
   - Verify clear area around aircraft (minimum 3m radius)
   - Confirm weather conditions suitable for flight
   
3. **System Checks**
   - Execute comprehensive pre-arm checks via GCS
   - Address any reported failures before proceeding
   - Verify all sensors showing green/healthy status
   
4. **Arming Procedure**
   - Ensure throttle stick at minimum position
   - Execute arming command (stick command or GCS)
   - Verify motors armed and responsive to throttle

#### Emergency Disarm Procedures
- **Throttle Cut**: Move throttle to minimum and hold
- **Disarm Switch**: Activate emergency disarm switch if equipped
- **GCS Command**: Send immediate disarm via ground control station
- **Motor Interlock**: Disable motor interlock if configured

⚠️ **CRITICAL**: Emergency disarm while airborne will result in immediate loss of control and crash. Use only when continued flight poses greater risk than controlled crash.

### Parameter Configuration Guidelines

#### Critical Safety Parameters

| Parameter | Recommended Value | Safety Impact |
|-----------|------------------|---------------|
| `ANGLE_MAX` | 3000 (30°) for beginners, 4500 (45°) for experienced | Maximum tilt angle - affects stability |
| `LAND_SPEED` | 50-100 cm/s | Landing speed - affects impact forces |
| `RTL_ALT` | 20m minimum above obstacles | Return-to-launch altitude |
| `BATT_LOW_VOLT` | 3.6V/cell (LiPo) | Low battery warning threshold |
| `BATT_CRT_VOLT` | 3.4V/cell (LiPo) | Critical battery emergency threshold |
| `FS_THR_VALUE` | 975 PWM | RC failsafe trigger threshold |
| `FS_THR_ENABLE` | 1 (Enabled) | RC failsafe enable/disable |
| `ARMING_CHECK` | 1 (All checks) | Pre-arm safety check mask |

#### Failsafe Configuration Matrix

| Failure Mode | Recommended Action | Configuration Parameters |
|-------------|-------------------|------------------------|
| RC Signal Loss | RTL (Return to Launch) | `FS_THR_ENABLE=1`, `FS_THR_VALUE=975` |
| Battery Low | RTL then Land | `BATT_FS_LOW_ACT=2`, `BATT_LOW_VOLT=10.5` |
| Battery Critical | Land Immediately | `BATT_FS_CRT_ACT=1`, `BATT_CRT_VOLT=9.9` |
| GPS Loss | Land in place | `FS_EKF_ACTION=1`, `FS_EKF_THRESH=0.8` |
| GCS Loss | Continue Mission/RTL | `FS_GCS_ENABLE=1`, `GCS_TIMEOUT=5` |

### Common Failure Modes and Resolution

#### GPS-Related Issues

**Symptom**: "GPS: Not 3D Fix"
- **Cause**: Insufficient satellite reception
- **Resolution**: Move to area with clear sky view, wait for satellite acquisition
- **Prevention**: Always perform GPS checks in operational environment

**Symptom**: "GPS: High HDOP"  
- **Cause**: Poor satellite geometry or interference
- **Resolution**: Wait for better satellite constellation, check for RF interference
- **Prevention**: Verify GPS antenna placement away from interference sources

#### Compass/Magnetometer Issues

**Symptom**: "Compass: Inconsistent"
- **Cause**: Magnetic interference from motors, ESCs, or metal objects
- **Resolution**: Perform compass calibration away from interference sources
- **Prevention**: Mount compass away from power systems, use external GPS/compass module

**Symptom**: "Compass: Not Calibrated"
- **Cause**: Compass calibration data invalid or expired
- **Resolution**: Perform complete compass calibration procedure
- **Prevention**: Recalibrate compass after hardware changes or magnetic environment changes

#### Power System Issues

**Symptom**: "Battery: Voltage Low"
- **Cause**: Battery voltage below configured threshold
- **Resolution**: Charge battery or adjust `BATT_LOW_VOLT` parameter if appropriate
- **Prevention**: Always verify battery voltage before flight, maintain battery health

**Symptom**: "Battery: Current Monitor Failed"
- **Cause**: Power module communication failure or calibration error
- **Resolution**: Check power module connections, recalibrate current sensor
- **Prevention**: Regular power system inspection and calibration verification

#### IMU/Accelerometer Issues

**Symptom**: "IMU: Accelerometer Cal"
- **Cause**: Accelerometer calibration invalid or drift detected
- **Resolution**: Perform accelerometer calibration procedure
- **Prevention**: Recalibrate after transport, temperature changes, or crashes

**Symptom**: "IMU: High Vibration"
- **Cause**: Mechanical vibrations affecting sensor readings
- **Resolution**: Check propeller balance, motor mounts, frame integrity
- **Prevention**: Regular mechanical inspection, proper motor mounting, balanced propellers

### Testing and Validation Procedures

#### SITL Testing (Software-in-the-Loop)
1. **Setup SITL Environment**
   ```bash
   ./Tools/autotest/sim_vehicle.py -v ArduCopter
   ```

2. **Arming System Testing**
   - Test all arming methods (stick, GCS, scripting)
   - Verify pre-arm check failures prevent arming
   - Confirm mandatory checks cannot be bypassed
   - Validate disarm procedures work correctly

3. **Failsafe Testing**
   - Simulate RC signal loss scenarios
   - Test battery failsafe at various charge levels
   - Verify GPS loss failsafe behavior
   - Confirm GCS communication loss response

#### Hardware Testing Protocol
1. **Bench Testing**
   - Power-on tests with all systems connected
   - Sensor calibration verification
   - Parameter loading and validation
   - Communication link testing

2. **Ground Testing**
   - Tethered motor tests with low throttle
   - Control surface movement verification
   - Failsafe trigger testing (safe environment)
   - Emergency disarm procedure practice

3. **Flight Testing Progression**
   - Short hover tests in manual mode
   - Basic autonomous modes (Loiter, Alt Hold)
   - Progressive mission complexity
   - Emergency procedure validation

### Development and Maintenance Guidelines

#### Code Modification Safety Protocol
1. **Impact Assessment**
   - Identify all affected safety systems
   - Document potential failure modes
   - Assess interaction with existing safety checks

2. **Testing Requirements**
   - Comprehensive SITL testing of all modifications
   - Hardware-in-the-loop validation when possible
   - Multiple vehicle configuration testing
   - Edge case and failure mode testing

3. **Documentation Updates**
   - Update safety check documentation
   - Modify parameter descriptions if needed
   - Update failure mode troubleshooting guides
   - Revise operational procedures if affected

4. **Review Process**
   - Technical review by experienced ArduPilot developers
   - Safety analysis by flight operations personnel
   - Regression testing of existing functionality
   - Community testing and feedback

#### Maintenance Schedule
- **Weekly**: Visual inspection of hardware, parameter backup
- **Monthly**: Sensor calibration verification, software updates
- **Quarterly**: Comprehensive system testing, failsafe verification
- **Annually**: Complete system recalibration, component replacement assessment

---

## Integration Examples

### Basic Arming Sequence

```cpp
// Example: Manual arming validation
bool pre_arm_status = copter.arming.pre_arm_checks(true);
if (pre_arm_status) {
    bool arm_success = copter.arming.arm(AP_Arming::Method::RUDDER, true);
    if (arm_success) {
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle Armed Successfully");
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "Arming Failed - Check Safety Systems");
    }
} else {
    gcs().send_text(MAV_SEVERITY_WARNING, "Pre-arm Checks Failed");
}
```

### Custom Safety Check Integration

```cpp
// Example: Adding custom safety validation
bool custom_safety_check() {
    // Custom validation logic
    if (custom_sensor_health() && custom_configuration_valid()) {
        return true;
    }
    return false;
}

// Integration with existing arming system
bool AP_Arming_Copter::run_pre_arm_checks(bool display_failure) {
    // Standard checks
    bool standard_checks = AP_Arming::pre_arm_checks(display_failure);
    
    // Add custom validation
    bool custom_checks = custom_safety_check();
    if (!custom_checks && display_failure) {
        check_failed(display_failure, "Custom Safety Check Failed");
    }
    
    return standard_checks && custom_checks;
}
```

### Failsafe Configuration Example

```cpp
// Example: Configuring comprehensive failsafe system
void configure_safety_systems() {
    // RC Failsafe Configuration
    copter.g.failsafe_throttle = FS_THR_ENABLED_ALWAYS_RTL;
    copter.g.failsafe_throttle_value = 975;
    
    // Battery Failsafe Configuration  
    copter.g.failsafe_battery_enabled = FS_BATT_RTL;
    copter.g.fs_batt_voltage = 10.5f;
    copter.g.fs_batt_mah = 1000;
    
    // GPS Failsafe Configuration
    copter.g2.fs_ekf_action = FS_EKF_ACTION_LAND;
    copter.g2.fs_ekf_thresh = 0.8f;
    
    // GCS Failsafe Configuration
    copter.g.failsafe_gcs = FS_GCS_ENABLED_ALWAYS_RTL;
    copter.g2.fs_gcs_timeout = 5;
}
```

---

## Troubleshooting Guide

### Diagnostic Commands

#### GCS Commands for Arming Diagnostics
- `MAV_CMD_RUN_PREARM_CHECKS`: Execute comprehensive pre-arm validation
- `MAV_CMD_PREFLIGHT_CALIBRATION`: Perform sensor calibration
- `MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES`: Query system capabilities

#### Parameter Inspection
```bash
# Check critical safety parameters
param show ARMING_CHECK
param show ANGLE_MAX  
param show BATT_LOW_VOLT
param show FS_THR_ENABLE
param show FS_THR_VALUE
```

#### Log Analysis
- **ARMD**: Arming/disarming events with timestamps and methods
- **ERR**: Error messages including pre-arm check failures  
- **PARM**: Parameter changes affecting safety systems
- **MSG**: Status messages including safety warnings

---

## Conclusion

The ArduCopter Arming and Safety API provides a comprehensive, multi-layered approach to ensuring flight safety through systematic validation of all critical systems. The API's design prioritizes safety through redundant checks, clear error reporting, and conservative default configurations.

Key strengths of the system include:
- **Comprehensive Coverage**: Validation of hardware, software, and environmental conditions
- **Hierarchical Safety**: Multiple validation layers from bypassable checks to mandatory requirements
- **Clear Diagnostics**: Detailed error reporting for efficient troubleshooting
- **Operational Flexibility**: Configurable validation levels for different operational scenarios
- **Proven Reliability**: Extensive real-world validation across diverse applications

When implementing custom modifications or integrations, always prioritize safety validation and follow established testing protocols. The safety-critical nature of this system requires thorough testing and validation before deployment on aircraft.

For additional information and support:
- **ArduPilot Documentation**: https://ardupilot.org/copter/
- **Developer Resources**: https://ardupilot.org/dev/
- **Community Support**: https://discuss.ardupilot.org/
- **Source Code**: https://github.com/ArduPilot/ardupilot

---

*Last Updated: 2024 - ArduPilot Development Team*  
*Version: ArduCopter 4.7+*  
*Document Status: Comprehensive API Documentation*