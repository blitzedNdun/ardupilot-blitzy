# ArduPlane Actuator Control API Documentation

## Overview

The ArduPlane actuator control system provides comprehensive APIs for managing servo outputs, motor control, ESC communication, and VTOL actuator coordination. This system enables precise control of aircraft control surfaces, propulsion systems, and VTOL transition mechanisms across all supported vehicle configurations.

## Table of Contents

- [Servo Output API](#servo-output-api)
- [Motor Control API](#motor-control-api)
- [Servo Mixing API](#servo-mixing-api)
- [VTOL Actuator API](#vtol-actuator-api)
- [Throttle Management API](#throttle-management-api)
- [Timing and Control Loop Integration](#timing-and-control-loop-integration)

---

## Servo Output API

### Core Servo Control Functions

#### `void set_servos(void)`

**Location**: `ArduPlane/servos.cpp:861`

**Description**: Primary servo output function that orchestrates all actuator outputs including control surfaces, throttle, and specialty functions.

**Implementation Details**:
- Corks servo output at entry to enable atomic updates
- Integrates with quadplane systems for VTOL operations
- Handles landing overrides and safety interlocks
- Applies throttle management and slew limiting
- Coordinates servo mixing functions

**Call Sequence**:
```cpp
void Plane::set_servos(void)
{
    // Cork outputs for atomic update
    AP::srv().cork();
    
    // Handle failsafe conditions
    #if AP_ADVANCEDFAILSAFE_ENABLED
    if (afs.should_crash_vehicle()) {
        afs.terminate_vehicle();
        return;
    }
    #endif
    
    // Update quadplane systems
    #if HAL_QUADPLANE_ENABLED
    quadplane.update();
    #endif
    
    // Set primary throttle
    set_throttle();
    
    // Configure servo outputs
    set_servos_flaps();
    set_takeoff_expected();
    
    // Final output to hardware
    servos_output();
}
```

**Safety Considerations**:
- ⚠️ **Critical**: Always cork outputs before modifications to prevent servo glitches
- ⚠️ **Safety**: Validates arming state before enabling throttle outputs
- ⚠️ **Important**: Integrates failsafe termination logic for emergency situations

---

#### `void servos_output(void)`

**Location**: `ArduPlane/servos.cpp:1018`

**Description**: Final stage servo output function that applies mixing, calculates PWM values, and pushes commands to hardware abstraction layer.

**Implementation Details**:
- Applies twin-engine differential thrust mixing
- Executes elevon and V-tail servo mixing
- Handles differential spoiler calculations
- Manages control surface neutralization after landing
- Outputs final PWM values to hardware

**Mixer Integration**:
```cpp
void Plane::servos_output(void)
{
    auto &srv = AP::srv();
    srv.cork();
    
    // Twin-engine differential thrust
    servos_twin_engine_mix();
    
    // Primary control surface mixing
    channel_function_mixer(SRV_Channel::k_aileron, SRV_Channel::k_elevator, 
                          SRV_Channel::k_elevon_left, SRV_Channel::k_elevon_right);
    channel_function_mixer(SRV_Channel::k_rudder, SRV_Channel::k_elevator, 
                          SRV_Channel::k_vtail_right, SRV_Channel::k_vtail_left);
    
    // Calculate PWM and output
    SRV_Channels::calc_pwm();
    SRV_Channels::output_ch_all();
    srv.push();
}
```

---

### Servo Channel Management

#### `void channel_function_mixer(SRV_Channel::Function func1_in, SRV_Channel::Function func2_in, SRV_Channel::Function func1_out, SRV_Channel::Function func2_out)`

**Location**: `ArduPlane/servos.cpp:176`

**Description**: Universal servo mixing function for elevon, V-tail, and other combined control surface configurations.

**Parameters**:
- `func1_in`: Primary input channel function (e.g., k_aileron)
- `func2_in`: Secondary input channel function (e.g., k_elevator)  
- `func1_out`: First output channel function (e.g., k_elevon_left)
- `func2_out`: Second output channel function (e.g., k_elevon_right)

**Mixing Algorithm**:
```cpp
void Plane::channel_function_mixer(SRV_Channel::Function func1_in, SRV_Channel::Function func2_in,
                                   SRV_Channel::Function func1_out, SRV_Channel::Function func2_out) const
{
    float in1 = SRV_Channels::get_output_scaled(func1_in);
    float in2 = SRV_Channels::get_output_scaled(func2_in);

    // Apply mixing offset compensation
    if (g.mixing_offset < 0) {
        in2 *= (100 - g.mixing_offset) * 0.01;
    } else if (g.mixing_offset > 0) {
        in1 *= (100 + g.mixing_offset) * 0.01;
    }
    
    // Calculate mixed outputs with gain
    float out1 = constrain_float((in2 - in1) * g.mixing_gain, -4500, 4500);
    float out2 = constrain_float((in2 + in1) * g.mixing_gain, -4500, 4500);
    
    SRV_Channels::set_output_scaled(func1_out, out1);
    SRV_Channels::set_output_scaled(func2_out, out2);
}
```

**Configuration Parameters**:
- `MIXING_GAIN`: Scales the mixing output (default: 100%)
- `MIXING_OFFSET`: Compensates for asymmetric control surfaces

---

## Motor Control API

### Throttle Control Functions

#### `void set_throttle(void)`

**Location**: `ArduPlane/servos.cpp:612`

**Description**: Primary throttle management function that applies battery compensation, throttle limits, and suppression logic.

**Throttle Processing Pipeline**:
```cpp
void Plane::set_throttle(void)
{
    // Update battery voltage compensation
    g2.fwd_batt_cmp.update();
    
    // Apply battery voltage compensation
    if (control_mode->use_battery_compensation()) {
        const float throttle = g2.fwd_batt_cmp.apply_throttle(
            SRV_Channels::get_output_scaled(SRV_Channel::k_throttle));
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, throttle);
    }
    
    // Apply min/max throttle limits
    if (control_mode->use_throttle_limits()) {
        const float limited_throttle = apply_throttle_limits(
            SRV_Channels::get_output_scaled(SRV_Channel::k_throttle));
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, limited_throttle);
    }
    
    // Handle throttle suppression
    if (suppress_throttle()) {
        // Apply appropriate suppression strategy
        if (g.throttle_suppress_manual) {
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, get_throttle_input(true));
        } else {
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        }
    }
}
```

---

#### `float apply_throttle_limits(float throttle_in)`

**Location**: `ArduPlane/servos.cpp:534`

**Description**: Applies comprehensive throttle limiting including base limits, takeoff restrictions, battery compensation, and power management.

**Parameters**:
- `throttle_in`: Raw throttle demand (-100 to +100)

**Returns**:
- `float`: Limited throttle output constrained to safe operating range

**Limiting Stages**:
```cpp
float Plane::apply_throttle_limits(float throttle_in)
{
    // Base throttle range from parameters
    int8_t min_throttle = aparm.throttle_min.get();
    int8_t max_throttle = aparm.throttle_max.get();
    
    // Apply ICE idle governor if enabled
    #if AP_ICENGINE_ENABLED
    g2.ice_control.update_idle_governor(min_throttle);
    #endif
    
    // Restrict reverse thrust if not allowed
    if (min_throttle < 0 && !allow_reverse_thrust()) {
        min_throttle = 0;
    }
    
    // Apply takeoff throttle limits
    if (use_takeoff_throttle) {
        max_throttle = takeoff_state.throttle_lim_max;
        min_throttle = takeoff_state.throttle_lim_min;
    }
    
    // Battery voltage compensation
    g2.fwd_batt_cmp.apply_min_max(min_throttle, max_throttle);
    
    // Power limiting protection
    #if AP_BATTERY_WATT_MAX_ENABLED
    throttle_watt_limiter(min_throttle, max_throttle);
    #endif
    
    // Final range validation and output
    min_throttle = MIN(min_throttle, max_throttle);
    return constrain_float(throttle_in, min_throttle, max_throttle);
}
```

---

#### `bool suppress_throttle(void)`

**Location**: `ArduPlane/servos.cpp:78`

**Description**: Determines if throttle should be suppressed based on flight conditions, altitude, and speed to prevent ground operations and improve safety.

**Suppression Logic**:
- Altitude within 10m of home
- Ground speed below 5 m/s  
- Not in takeoff or manual modes
- Landing system requests suppression
- Parachute deployment initiated

**Implementation**:
```cpp
bool Plane::suppress_throttle(void)
{
    // Never suppress in manual mode
    if (control_mode == &mode_manual) {
        return false;
    }
    
    // Always suppress after parachute deployment
    #if HAL_PARACHUTE_ENABLED
    if (control_mode->does_auto_throttle() && parachute.release_initiated()) {
        throttle_suppressed = true;
        return true;
    }
    #endif
    
    // Check landing system requirements
    if (landing.is_throttle_suppressed()) {
        return true;
    }
    
    // Check altitude and speed conditions
    if (fabsf(relative_altitude) >= 10.0f) {
        throttle_suppressed = false;
        return false;
    }
    
    // Validate GPS movement
    bool gps_movement = (gps.status() >= AP_GPS::GPS_OK_FIX_2D && gps.ground_speed() >= 5);
    if (gps_movement) {
        throttle_suppressed = false;
        return false;
    }
    
    return true;
}
```

---

### Twin Engine Control

#### `void servos_twin_engine_mix(void)`

**Location**: `ArduPlane/servos.cpp:766`

**Description**: Implements differential thrust control for twin-engine aircraft using rudder input for yaw control.

**Differential Thrust Algorithm**:
```cpp
void Plane::servos_twin_engine_mix(void)
{
    float throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
    float rud_gain = float(plane.g2.rudd_dt_gain) * 0.01f;
    rudder_dt = rud_gain * SRV_Channels::get_output_scaled(SRV_Channel::k_rudder) / SERVO_MAX;
    
    float throttle_left, throttle_right;
    
    if (throttle < 0 && have_reverse_thrust() && allow_reverse_thrust()) {
        // Reverse thrust operation  
        throttle_left  = constrain_float(throttle + 50 * rudder_dt, -100, 0);
        throttle_right = constrain_float(throttle - 50 * rudder_dt, -100, 0);
    } else if (throttle > 0) {
        // Forward thrust operation
        throttle_left  = constrain_float(throttle + 50 * rudder_dt, 0, 100);
        throttle_right = constrain_float(throttle - 50 * rudder_dt, 0, 100);
    } else {
        throttle_left = throttle_right = 0;
    }
    
    // Apply arming safety
    if (!arming.is_armed_and_safety_off()) {
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, 0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, 0);
    } else {
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, throttle_left);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, throttle_right);
    }
}
```

**Configuration Parameters**:
- `RUDD_DT_GAIN`: Rudder to differential thrust gain (0-100%)

---

## Servo Mixing API

### Specialized Control Surface Mixing

#### `void flaperon_update(void)`

**Location**: `ArduPlane/servos.cpp:202`

**Description**: Manages flaperon mixing combining aileron and flap inputs for aircraft with flap-aileron control surfaces.

**Mixing Formula**:
```cpp
void Plane::flaperon_update()
{
    float aileron = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron);
    float flap_percent = SRV_Channels::get_slew_limited_output_scaled(SRV_Channel::k_flap_auto);
    
    // Mix aileron and flap with 45-degree equivalent scaling
    float flaperon_left  = constrain_float(aileron + flap_percent * 45, -4500, 4500);
    float flaperon_right = constrain_float(aileron - flap_percent * 45, -4500, 4500);
    
    SRV_Channels::set_output_scaled(SRV_Channel::k_flaperon_left, flaperon_left);
    SRV_Channels::set_output_scaled(SRV_Channel::k_flaperon_right, flaperon_right);
}
```

---

#### `void dspoiler_update(void)`

**Location**: `ArduPlane/servos.cpp:224`

**Description**: Controls differential spoilers for enhanced yaw control and crow flap functionality on flying wings.

**Advanced Spoiler Control**:
```cpp
void Plane::dspoiler_update(void)
{
    const int8_t bitmask = g2.crow_flap_options.get();
    const bool flying_wing = (bitmask & CrowFlapOptions::FLYINGWING) != 0;
    const bool full_span_aileron = (bitmask & CrowFlapOptions::FULLSPAN) != 0;
    const bool progressive_crow = (bitmask & CrowFlapOptions::PROGRESSIVE_CROW) != 0;
    
    // Get base control inputs
    float elevon_left, elevon_right;
    if (flying_wing) {
        elevon_left = SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_left);
        elevon_right = SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_right);
    } else {
        const float aileron = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron);
        elevon_left = -aileron;
        elevon_right = aileron;
    }
    
    // Apply rudder mixing for yaw control
    const float rudder_rate = g.dspoiler_rud_rate * 0.01f;
    const float rudder = SRV_Channels::get_output_scaled(SRV_Channel::k_rudder) * rudder_rate;
    
    float dspoiler_outer_left = elevon_left;
    float dspoiler_outer_right = elevon_right;
    float dspoiler_inner_left = 0;
    float dspoiler_inner_right = 0;
    
    // Apply differential spoiler logic for yaw
    if (rudder > 0) {
        dspoiler_outer_right = constrain_float(dspoiler_outer_right + rudder, -4500, 4500);
        dspoiler_inner_right = constrain_float(dspoiler_inner_right - rudder, -4500, 4500);
    } else {
        dspoiler_outer_left = constrain_float(dspoiler_outer_left - rudder, -4500, 4500);
        dspoiler_inner_left = constrain_float(dspoiler_inner_left + rudder, -4500, 4500);
    }
    
    // Output to spoiler channels
    SRV_Channels::set_output_scaled(SRV_Channel::k_dspoilerLeft1, dspoiler_outer_left);
    SRV_Channels::set_output_scaled(SRV_Channel::k_dspoilerLeft2, dspoiler_inner_left);
    SRV_Channels::set_output_scaled(SRV_Channel::k_dspoilerRight1, dspoiler_outer_right);
    SRV_Channels::set_output_scaled(SRV_Channel::k_dspoilerRight2, dspoiler_inner_right);
}
```

**Configuration Options**:
- `CROW_FLAP_OPTIONS`: Bitmask for flying wing and full span options
- `DSPOILER_RUD_RATE`: Rudder to spoiler mixing rate

---

### Flap Control System

#### `void set_servos_flaps(void)`

**Location**: `ArduPlane/servos.cpp:677`

**Description**: Comprehensive flap control system supporting automatic speed-based deployment and manual override.

**Flap Logic Hierarchy**:
```cpp
void Plane::set_servos_flaps(void)
{
    int8_t auto_flap_percent = 0;
    int8_t manual_flap_percent = 0;
    
    // Manual flap input
    if (channel_flap != nullptr && rc().has_valid_input()) {
        manual_flap_percent = channel_flap->percent_input();
    }
    
    // Speed-based automatic flap deployment
    if (has_target_airspeed || flap_actual_speed) {
        int16_t flapSpeedSource = 0;
        float est_airspeed;
        
        if (has_target_airspeed && ahrs.using_airspeed_sensor()) {
            flapSpeedSource = target_airspeed_cm * 0.01f;
            if (flap_actual_speed) {
                flapSpeedSource = MIN(flapSpeedSource, est_airspeed);
            }
        } else if (flap_actual_speed && have_airspeed) {
            flapSpeedSource = est_airspeed;
        }
        
        // Multi-stage flap deployment
        if (g.flap_2_speed != 0 && flapSpeedSource <= g.flap_2_speed) {
            auto_flap_percent = g.flap_2_percent;
        } else if (g.flap_1_speed != 0 && flapSpeedSource <= g.flap_1_speed) {
            auto_flap_percent = g.flap_1_percent;
        }
        
        // Flight stage specific flap settings
        switch (flight_stage) {
            case AP_FixedWing::FlightStage::TAKEOFF:
                if (g.takeoff_flap_percent != 0) {
                    auto_flap_percent = g.takeoff_flap_percent;
                }
                break;
            case AP_FixedWing::FlightStage::LAND:
                if (landing.get_flap_percent() != 0) {
                    auto_flap_percent = landing.get_flap_percent();
                }
                break;
        }
    }
    
    // Manual override
    if (abs(manual_flap_percent) > auto_flap_percent) {
        auto_flap_percent = manual_flap_percent;
    }
    
    // Output with slew rate limiting
    SRV_Channels::set_output_scaled(SRV_Channel::k_flap_auto, auto_flap_percent);
    SRV_Channels::set_output_scaled(SRV_Channel::k_flap, manual_flap_percent);
    
    SRV_Channels::set_slew_rate(SRV_Channel::k_flap_auto, g.flap_slewrate, 100, G_Dt);
    SRV_Channels::set_slew_rate(SRV_Channel::k_flap, g.flap_slewrate, 100, G_Dt);
    
    // Update flaperons if configured
    flaperon_update();
}
```

---

## VTOL Actuator API

### Tiltrotor Control System

#### `class Tiltrotor`

**Location**: `ArduPlane/tiltrotor.h:24`

**Description**: Comprehensive tiltrotor management class supporting continuous, binary, vectored yaw, and bicopter tilt mechanisms.

**Key Methods**:

##### `void Tiltrotor::setup(void)`

**Location**: `ArduPlane/tiltrotor.cpp:98`

**Description**: Initializes tiltrotor system based on configuration parameters and sets up appropriate control callbacks.

```cpp
void Tiltrotor::setup()
{
    if (enable <= 0) return;
    
    quadplane.thrust_type = QuadPlane::ThrustType::TILTROTOR;
    
    _is_vectored = tilt_mask != 0 && type == TILT_TYPE_VECTORED_YAW;
    
    // Check for fixed forward motor configuration
    _have_fw_motor = SRV_Channels::function_assigned(SRV_Channel::k_throttle) ||
                    ((SRV_Channels::function_assigned(SRV_Channel::k_throttleLeft) || 
                      SRV_Channels::function_assigned(SRV_Channel::k_throttleRight)) &&
                     (type != TILT_TYPE_BICOPTER));
    
    // Configure thrust compensation callback
    if (tilt_mask != 0) {
        motors->set_thrust_compensation_callback(
            FUNCTOR_BIND_MEMBER(&Tiltrotor::tilt_compensate, void, float *, uint8_t));
    }
    
    setup_complete = true;
}
```

---

##### `void Tiltrotor::slew(float newtilt)`

**Location**: `ArduPlane/tiltrotor.cpp:187`

**Description**: Applies slew rate limited tilt control to manage smooth transitions between hover and forward flight.

**Parameters**:
- `newtilt`: Target tilt angle (0.0 = vertical, 1.0 = horizontal)

```cpp
void Tiltrotor::slew(float newtilt)
{
    float max_change = tilt_max_change(newtilt < current_tilt, newtilt > get_fully_forward_tilt());
    current_tilt = constrain_float(newtilt, current_tilt - max_change, current_tilt + max_change);
    
    angle_achieved = is_equal(newtilt, current_tilt);
    
    // Output to servo system (0-1000 range)
    SRV_Channels::set_output_scaled(SRV_Channel::k_motor_tilt, 1000 * current_tilt);
}
```

---

##### `void Tiltrotor::tilt_compensate(float *thrust, uint8_t num_motors)`

**Location**: `ArduPlane/tiltrotor.cpp:504`

**Description**: Advanced thrust compensation algorithm that accounts for tilt angle effects on lift and control authority.

**Compensation Strategy**:
```cpp
void Tiltrotor::tilt_compensate(float *thrust, uint8_t num_motors)
{
    if (current_tilt <= 0) return;
    
    if (quadplane.in_vtol_mode()) {
        // Transitioning to VTOL - reduce non-tilted motor authority
        const float tilt_factor = cosf(radians(current_tilt * 90));
        tilt_compensate_angle(thrust, num_motors, tilt_factor, 1);
    } else {
        // Transitioning to forward flight - increase tilted motor authority
        float inv_tilt_factor;
        if (current_tilt > 0.98f) {
            inv_tilt_factor = 1.0 / cosf(radians(0.98f * 90));
        } else {
            inv_tilt_factor = 1.0 / cosf(radians(current_tilt * 90));
        }
        tilt_compensate_angle(thrust, num_motors, 1, inv_tilt_factor);
    }
}
```

---

##### `void Tiltrotor::vectoring(void)`

**Location**: `ArduPlane/tiltrotor.cpp:550`

**Description**: Implements vectored yaw control for tiltrotor aircraft using differential tilt angles.

**Vectoring Algorithm**:
```cpp
void Tiltrotor::vectoring(void)
{
    const float total_angle = 90 + tilt_yaw_angle + fixed_angle;
    const float zero_out = tilt_yaw_angle / total_angle;
    const float level_out = 1.0 - (fixed_angle / total_angle);
    
    float base_output = zero_out + (current_tilt * (level_out - zero_out));
    
    if (quadplane.in_vtol_mode()) {
        // VTOL mode vectored yaw control
        float yaw_out = plane.channel_rudder->get_control_in() / plane.channel_rudder->get_range();
        float yaw_range = zero_out;
        
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft, 
            1000 * constrain_float(base_output + yaw_out * yaw_range, 0, 1));
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight,
            1000 * constrain_float(base_output - yaw_out * yaw_range, 0, 1));
    } else {
        // Fixed wing mode tilt vectoring for control
        const float gain = fixed_gain * (fixed_angle / total_angle);
        const float right = gain * SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_right) * (1/4500.0);
        const float left = gain * SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_left) * (1/4500.0);
        
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft, 
            1000 * constrain_float(base_output - right, 0, 1));
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight,
            1000 * constrain_float(base_output - left, 0, 1));
    }
}
```

---

### Tiltrotor Configuration Parameters

| Parameter | Range | Description | Default |
|-----------|-------|-------------|---------|
| `Q_TILT_ENABLE` | 0-1 | Enable tiltrotor functionality | 0 |
| `Q_TILT_MASK` | Bitmask | Motors that can tilt | 0 |
| `Q_TILT_RATE_UP` | 10-300 deg/s | Upward tilt rate | 40 |
| `Q_TILT_RATE_DN` | 10-300 deg/s | Downward tilt rate | 0 |
| `Q_TILT_MAX` | 20-80 deg | Maximum VTOL tilt angle | 45 |
| `Q_TILT_TYPE` | 0-3 | Tilt mechanism type | 0 |
| `Q_TILT_YAW_ANGLE` | 0-30 deg | Vectored yaw range | 0 |
| `Q_TILT_FIX_ANGLE` | 0-30 deg | Fixed wing tilt angle | 0 |

---

## Throttle Management API

### Battery Compensation System

#### `class ParametersG2::FWD_BATT_CMP`

**Location**: `ArduPlane/servos.cpp:408`

**Description**: Automatic throttle compensation system that adjusts engine power to maintain consistent performance as battery voltage drops.

##### `void FWD_BATT_CMP::update(void)`

**Compensation Algorithm**:
```cpp
void ParametersG2::FWD_BATT_CMP::update()
{
    enabled = false;
    
    // Validate configuration
    if (!is_positive(batt_voltage_min) || batt_voltage_min >= batt_voltage_max) {
        return;
    }
    
    float batt_voltage_resting_estimate = AP::battery().voltage_resting_estimate(batt_idx);
    
    // Safety check for critically low voltage
    if (batt_voltage_resting_estimate < 0.25f * batt_voltage_min) {
        return;
    }
    
    // Constrain to operational range
    batt_voltage_resting_estimate = constrain_float(batt_voltage_resting_estimate, 
                                                   batt_voltage_min, batt_voltage_max);
    
    // Calculate compensation ratio
    ratio = batt_voltage_max / batt_voltage_resting_estimate;
    enabled = true;
}
```

##### `float FWD_BATT_CMP::apply_throttle(float throttle) const`

**Throttle Scaling**:
```cpp
float ParametersG2::FWD_BATT_CMP::apply_throttle(float throttle) const
{
    if (!enabled) return throttle;
    
    // Apply compensation while maintaining limits
    return constrain_float(throttle * ratio, -100, 100);
}
```

---

### Throttle Slew Rate Limiting

#### `void throttle_slew_limit(void)`

**Location**: `ArduPlane/servos.cpp:25`

**Description**: Implements configurable throttle slew rate limiting to prevent engine surge and improve flight smoothness.

**Implementation**:
```cpp
void Plane::throttle_slew_limit()
{
    const bool do_throttle_slew = (control_mode->does_auto_throttle() || 
                                  quadplane.in_assisted_flight() || 
                                  quadplane.in_vtol_mode());
    
    if (!do_throttle_slew) {
        // Remove slew limiting in manual modes
        SRV_Channels::set_slew_rate(SRV_Channel::k_throttle, 0.0, 100, G_Dt);
        SRV_Channels::set_slew_rate(SRV_Channel::k_throttleLeft, 0.0, 100, G_Dt);
        SRV_Channels::set_slew_rate(SRV_Channel::k_throttleRight, 0.0, 100, G_Dt);
        return;
    }
    
    uint8_t slewrate = aparm.throttle_slewrate;
    
    // Special slew rates for different flight phases
    if (control_mode == &mode_auto) {
        if (auto_state.takeoff_complete == false && g.takeoff_throttle_slewrate != 0) {
            slewrate = g.takeoff_throttle_slewrate;
        } else if (landing.get_throttle_slewrate() != 0 && flight_stage == AP_FixedWing::FlightStage::LAND) {
            slewrate = landing.get_throttle_slewrate();
        }
    }
    
    // Apply slew rate to all throttle channels
    SRV_Channels::set_slew_rate(SRV_Channel::k_throttle, slewrate, 100, G_Dt);
    SRV_Channels::set_slew_rate(SRV_Channel::k_throttleLeft, slewrate, 100, G_Dt);
    SRV_Channels::set_slew_rate(SRV_Channel::k_throttleRight, slewrate, 100, G_Dt);
}
```

---

## Timing and Control Loop Integration

### Actuator Update Sequence

The actuator control system integrates with ArduPlane's main control loop through a carefully orchestrated update sequence:

```mermaid
graph TD
    A[Main Loop 400Hz] --> B[Vehicle Control Update]
    B --> C[Mode-Specific Control]
    C --> D[Attitude Control]
    D --> E[set_servos Call]
    
    E --> F[Cork Servo Outputs]
    F --> G[Quadplane Update]
    G --> H[set_throttle]
    H --> I[set_servos_flaps]
    I --> J[set_takeoff_expected]
    J --> K[servos_output]
    
    K --> L[Twin Engine Mix]
    L --> M[Control Surface Mix]
    M --> N[Differential Spoilers]
    N --> O[VTOL Tilt Update]
    O --> P[PWM Calculation]
    P --> Q[Hardware Output]
    Q --> R[Uncork Outputs]
    
    subgraph "VTOL Tiltrotor Update"
        O --> S[Tiltrotor::update]
        S --> T[continuous_update/binary_update]
        T --> U[Vectoring Control]
        U --> V[Thrust Compensation]
    end
    
    subgraph "Hardware Interface"
        Q --> W[SRV_Channels::calc_pwm]
        W --> X[SRV_Channels::output_ch_all]
        X --> Y[HAL PWM Output]
    end
```

### Critical Timing Requirements

| Function | Max Execution Time | Frequency | Priority |
|----------|-------------------|-----------|----------|
| `set_servos()` | 2.5ms | 400Hz | Critical |
| `servos_output()` | 1.0ms | 400Hz | Critical |  
| `tiltrotor.update()` | 500μs | 400Hz | High |
| `throttle_slew_limit()` | 200μs | 400Hz | High |
| `channel_function_mixer()` | 100μs | 400Hz | Medium |

### Control Loop Integration Diagram

```mermaid
sequenceDiagram
    participant MC as Main Controller
    participant AC as Attitude Controller  
    participant SC as Servo Controller
    participant TM as Tilt Manager
    participant HW as Hardware Layer
    
    MC->>AC: Update attitude control (400Hz)
    AC->>SC: set_servos() call
    
    Note over SC: Cork outputs for atomic update
    SC->>SC: set_throttle()
    SC->>SC: set_servos_flaps()
    SC->>TM: tiltrotor.update()
    
    TM->>TM: Calculate tilt angles
    TM->>TM: Apply thrust compensation
    TM->>SC: Return tilt outputs
    
    SC->>SC: servos_output()
    SC->>SC: Apply control mixing
    SC->>HW: SRV_Channels::calc_pwm()
    HW->>HW: Generate PWM signals
    
    Note over SC: Uncork outputs - atomic commit
    SC->>HW: SRV_Channels::output_ch_all()
    HW-->>MC: Actuator update complete
```

---

## Safety Considerations and Error Handling

### Critical Safety Features

1. **Servo Output Corruption Prevention**
   - All servo updates use corked output system
   - Atomic updates prevent partial servo states
   - Hardware watchdog integration

2. **Throttle Safety Systems**
   - Automatic throttle suppression on ground
   - Battery voltage protection
   - Arming state validation
   - Emergency throttle cutoff capability

3. **VTOL Tilt Safety**
   - Slew rate limiting prevents sudden transitions
   - Thrust compensation prevents loss of control
   - Angle achievement monitoring
   - Emergency tilt override capability

4. **Failsafe Integration**
   - Advanced failsafe system integration
   - Servo neutralization after landing
   - Emergency termination support
   - Communication loss handling

---

## API Usage Examples

### Basic Servo Control

```cpp
// Set control surface output
SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, aileron_output);
SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, elevator_output);

// Apply slew rate limiting
SRV_Channels::set_slew_rate(SRV_Channel::k_flap, g.flap_slewrate, 100, G_Dt);

// Calculate and output PWM
SRV_Channels::calc_pwm();
SRV_Channels::output_ch_all();
```

### VTOL Tiltrotor Configuration

```cpp
// Enable tiltrotor functionality
tiltrotor.enable.set_and_save(1);
tiltrotor.tilt_mask.set_and_save(0x0F);  // Tilt motors 1-4
tiltrotor.max_angle_deg.set_and_save(60);  // 60 degree max tilt
tiltrotor.type.set_and_save(TILT_TYPE_CONTINUOUS);

// Initialize tiltrotor system
tiltrotor.setup();

// Update tilt position
tiltrotor.slew(desired_tilt_angle);
```

### Twin Engine Differential Thrust

```cpp
// Configure differential thrust gain
g2.rudd_dt_gain.set_and_save(50);  // 50% rudder to diff thrust

// The mixing is automatic in servos_twin_engine_mix()
// Left engine: base_throttle + (rudder_input * gain)  
// Right engine: base_throttle - (rudder_input * gain)
```

---

## Cross-Reference Links

- [ArduPlane Main Class API](Plane.md) - Core vehicle control integration
- [Flight Modes API](flight_modes.md) - Mode-specific actuator behaviors  
- [Safety Systems API](safety_systems.md) - Failsafe and safety integrations

---

## Contributing and Development

When modifying actuator control systems:

1. **Always** use the corked output pattern for servo updates
2. **Validate** all safety interlocks before making changes
3. **Test** with hardware-in-the-loop simulation first
4. **Document** any new parameters or configuration options
5. **Consider** impact on all supported vehicle configurations

---

*This documentation is generated from ArduPlane source code analysis and reflects the current implementation as of the latest firmware version. For the most up-to-date parameter documentation, consult the official ArduPilot parameter reference.*