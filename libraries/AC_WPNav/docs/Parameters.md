# AC_WPNav Library Parameter Documentation

## Overview

The AC_WPNav library provides advanced 3D waypoint navigation with S-curve trajectory generation for smooth, efficient flight paths between waypoints. This library supports both straight-line segments and spline curves with terrain following capabilities and safety-critical failsafe mechanisms.

**Key Features:**
- S-curve trajectory generation with configurable jerk and snap limits
- Terrain-relative altitude control using rangefinder or terrain database
- Coordinate frame transformations between GPS and NEU reference frames
- Velocity and acceleration limiting with safety margins
- Cross-track error monitoring and waypoint arrival detection
- Integration with AC_PosControl for precise vehicle control

**Safety-Critical Notice:** This controller operates at rates up to 400Hz and requires real-time deterministic execution for safety-critical autonomous flight operations. Improper configuration of speed, acceleration, or jerk limits can result in unstable flight behavior or loss of vehicle control.

## Parameter Reference

### WPNAV_SPEED - Waypoint Horizontal Speed Target

**Description:** Defines the maximum speed in cm/s which the aircraft will attempt to maintain horizontally during waypoint navigation missions.

**Technical Details:**
- **Units:** cm/s (centimeters per second)
- **Range:** 10 - 2000 cm/s
- **Default:** 1000 cm/s (10 m/s)
- **Increment:** 50 cm/s
- **User Level:** Standard

**Performance Impact:**
- Higher speeds enable faster mission completion but may reduce tracking accuracy
- Lower speeds provide better precision but increase flight time and battery consumption
- Speed directly affects S-curve trajectory timing and cornering behavior

**Safety Implications:**
- Minimum enforced value of 10 cm/s prevents navigation stall conditions
- Excessive speeds may exceed vehicle performance limits during aggressive maneuvers
- Speed changes during flight trigger trajectory recalculation for smooth transitions

**Vehicle-Specific Recommendations:**
- **Small Multicopters (< 250g):** 300-600 cm/s for stable flight in wind
- **Standard Multicopters (250g-2kg):** 800-1500 cm/s for efficient navigation
- **Large Multicopters (> 2kg):** 1000-2000 cm/s leveraging higher momentum
- **Fixed-Wing Aircraft:** 1500-3000 cm/s (may require firmware limits adjustment)

**Parameter Interactions:**
- Works with `WPNAV_ACCEL` to determine acceleration/deceleration profiles
- Influences `WPNAV_JERK` trajectory smoothness calculations
- Affects cornering speed when combined with `WPNAV_ACCEL_C`

**Tuning Examples:**
```
# Precision mapping mission (slow, accurate)
WPNAV_SPEED = 500

# Standard survey mission (balanced)  
WPNAV_SPEED = 1000

# High-speed inspection (fast coverage)
WPNAV_SPEED = 1500
```

---

### WPNAV_RADIUS - Waypoint Radius

**Description:** Defines the distance from a waypoint that when crossed indicates the waypoint has been reached. This parameter controls waypoint arrival detection accuracy and affects mission timing.

**Technical Details:**
- **Units:** cm (centimeters)
- **Range:** 5 - 1000 cm
- **Default:** 200 cm (2 meters)
- **Increment:** 1 cm
- **User Level:** Standard

**Performance Impact:**
- Smaller radius requires vehicle to pass closer to waypoints, improving mission accuracy
- Larger radius allows earlier waypoint completion, enabling smoother flight paths
- Radius affects mission timing and total flight path length

**Safety Implications:**
- Minimum enforced value of 5 cm prevents navigation oscillation around waypoints
- Very small radius values may cause repeated waypoint re-acquisition in windy conditions
- Large radius values may cause significant position errors in precision missions

**Arrival Detection Logic:**
- **Fast Waypoints:** Arrival when S-curve trajectory reaches mathematical destination
- **Regular Waypoints:** Requires both trajectory completion AND vehicle within radius
- **Distance Check:** `|current_position - destination| ≤ waypoint_radius`

**Vehicle-Specific Recommendations:**
- **Indoor/Precision Flight:** 50-100 cm for accurate positioning
- **Outdoor Survey Missions:** 200-300 cm for smooth navigation
- **High-Speed Transit:** 300-500 cm for efficient waypoint passage
- **Windy Conditions:** Increase by 50-100% of normal positioning accuracy

**Parameter Interactions:**
- Smaller radius requires lower `WPNAV_SPEED` for reliable waypoint acquisition
- Works with trajectory blending to enable smooth multi-waypoint navigation
- Affects mission completion timing calculations

**Tuning Examples:**
```
# High precision mapping
WPNAV_RADIUS = 100

# Standard autonomous missions
WPNAV_RADIUS = 200

# High-speed waypoint following
WPNAV_RADIUS = 400
```

---

### WPNAV_SPEED_UP - Waypoint Climb Speed Target

**Description:** Defines the maximum speed in cm/s which the aircraft will attempt to maintain while climbing during waypoint missions.

**Technical Details:**
- **Units:** cm/s (centimeters per second)
- **Range:** 10 - 1000 cm/s
- **Default:** 250 cm/s (2.5 m/s)
- **Increment:** 50 cm/s
- **User Level:** Standard

**Performance Impact:**
- Higher climb rates enable faster altitude changes but consume more power
- Climb rate affects trajectory timing and overall mission efficiency
- Directly impacts energy management and battery consumption

**Safety Implications:**
- Must not exceed vehicle power system capabilities, especially at high altitude
- Excessive climb rates may cause power system overload or instability
- Climb rate limits are critical for obstacle avoidance time margins

**Physical Considerations:**
- **Power Requirements:** Climb rate limited by available thrust-to-weight ratio
- **Altitude Effects:** Air density decreases with altitude, reducing available power
- **Battery Limitations:** High climb rates significantly increase current draw
- **Payload Impact:** Additional payload reduces available climb performance

**Vehicle-Specific Recommendations:**
- **Small Multicopters:** 150-250 cm/s (conservative for power limits)
- **Standard Multicopters:** 250-400 cm/s (balanced performance)
- **High-Power Multicopters:** 400-600 cm/s (aggressive climb capability)
- **Heavy-Lift Platforms:** 100-200 cm/s (limited by thrust-to-weight)

**Parameter Interactions:**
- Works with `WPNAV_ACCEL_Z` for vertical acceleration limits
- Affects S-curve trajectory calculations for 3D waypoint navigation
- Must be coordinated with battery failsafe thresholds

**Tuning Examples:**
```
# Conservative power management
WPNAV_SPEED_UP = 150

# Standard performance
WPNAV_SPEED_UP = 250

# Aggressive climb (high-power systems)
WPNAV_SPEED_UP = 400
```

---

### WPNAV_SPEED_DN - Waypoint Descent Speed Target

**Description:** Defines the maximum speed in cm/s which the aircraft will attempt to maintain while descending during waypoint missions.

**Technical Details:**
- **Units:** cm/s (centimeters per second)
- **Range:** 10 - 500 cm/s
- **Default:** 150 cm/s (1.5 m/s)
- **Increment:** 10 cm/s
- **User Level:** Standard

**Performance Impact:**
- Faster descent rates enable quicker altitude changes and mission completion
- Descent rate affects energy recovery and flight efficiency
- Controls descent timing for terrain following and landing approaches

**Safety Implications:**
- **Critical for Ground Collision Avoidance:** Excessive descent rates reduce reaction time
- **Terrain Following Safety:** Must allow adequate time for obstacle avoidance
- **Emergency Procedures:** Affects emergency descent and landing capabilities
- **Visual Observer Safety:** High descent rates may impair pilot situational awareness

**Terrain Following Considerations:**
- Lower descent rates provide more time for terrain database queries
- Rangefinder update rates may limit safe descent speeds over varying terrain
- Terrain margin safety (`WPNAV_TER_MARGIN`) must account for descent rate

**Vehicle-Specific Recommendations:**
- **Terrain Following Operations:** 50-100 cm/s for safe terrain tracking
- **Standard Waypoint Navigation:** 100-200 cm/s for efficient missions
- **Open Area Operations:** 150-300 cm/s for faster mission completion
- **Precision Landing Approaches:** 30-75 cm/s for controlled touchdowns

**Parameter Interactions:**
- Works with `WPNAV_TER_MARGIN` for terrain following safety
- Affects `WPNAV_ACCEL_Z` vertical acceleration calculations
- Must consider rangefinder update rates and terrain database resolution

**Tuning Examples:**
```
# Terrain following (safety priority)
WPNAV_SPEED_DN = 75

# Standard missions
WPNAV_SPEED_DN = 150

# Open area fast descent
WPNAV_SPEED_DN = 250
```

---

### WPNAV_ACCEL - Waypoint Acceleration

**Description:** Defines the horizontal acceleration in cm/s/s used during waypoint missions. Controls how quickly the vehicle can change horizontal velocity during navigation.

**Technical Details:**
- **Units:** cm/s/s (centimeters per second squared)
- **Range:** 50 - 500 cm/s/s
- **Default:** Value from WPNAV_ACCELERATION constant (typically 100 cm/s/s)
- **Increment:** 10 cm/s/s
- **User Level:** Standard

**Performance Impact:**
- Higher acceleration enables faster speed changes and tighter cornering
- Acceleration affects trajectory timing and mission efficiency
- Directly impacts passenger comfort and mechanical stress

**Safety Implications:**
- Must not exceed vehicle attitude control authority (typically limited by maximum tilt angle)
- Excessive acceleration may cause loss of altitude during aggressive maneuvers
- Acceleration limits prevent control system saturation and instability

**Mathematical Relationship:**
- **Multicopter Physics:** Horizontal acceleration = g × tan(tilt_angle)
- **Maximum Achievable:** Limited by ANGLE_MAX parameter (typically 30-45°)
- **Practical Limits:** Usually 70-80% of theoretical maximum for stability margins

**Vehicle-Specific Recommendations:**
- **Small Multicopters:** 50-100 cm/s/s (gentle acceleration for stability)
- **Standard Multicopters:** 100-200 cm/s/s (balanced performance)
- **Racing/Agile Platforms:** 200-400 cm/s/s (aggressive maneuvering)
- **Heavy-Lift/Cargo:** 50-150 cm/s/s (smooth operation for payload protection)

**Parameter Interactions:**
- Works with `WPNAV_SPEED` to determine acceleration/deceleration distances
- Affects `WPNAV_JERK` and S-curve trajectory smoothness
- Must be coordinated with attitude control limits (ANGLE_MAX)
- Used by `WPNAV_ACCEL_C` cornering acceleration calculations

**Tuning Examples:**
```
# Smooth passenger transport
WPNAV_ACCEL = 75

# Standard survey missions  
WPNAV_ACCEL = 150

# Aggressive maneuvering
WPNAV_ACCEL = 300
```

---

### WPNAV_ACCEL_Z - Waypoint Vertical Acceleration

**Description:** Defines the vertical acceleration in cm/s/s used during waypoint missions. Controls how quickly the vehicle can change vertical velocity.

**Technical Details:**
- **Units:** cm/s/s (centimeters per second squared)
- **Range:** 50 - 500 cm/s/s
- **Default:** 100 cm/s/s
- **Increment:** 10 cm/s/s
- **User Level:** Standard

**Performance Impact:**
- Higher vertical acceleration enables faster altitude changes
- Affects climb/descent timing and 3D trajectory smoothness
- Impacts power consumption and battery life

**Safety Implications:**
- Limited by available thrust and power system capabilities
- Excessive vertical acceleration may cause power system overload
- Must maintain adequate margins for emergency maneuvers

**Physical Constraints:**
- **Upward Acceleration:** Limited by (max_thrust - weight) / mass
- **Downward Acceleration:** Limited by thrust authority and aerodynamic factors
- **Power System Limits:** High vertical acceleration increases current draw significantly
- **Altitude Effects:** Performance decreases with altitude due to air density reduction

**Vehicle-Specific Recommendations:**
- **Underpowered Systems:** 50-100 cm/s/s (conservative limits)
- **Standard Multicopters:** 100-150 cm/s/s (balanced performance)
- **High-Thrust Systems:** 150-300 cm/s/s (aggressive vertical maneuvering)
- **Precision Operations:** 75-125 cm/s/s (smooth altitude transitions)

**Parameter Interactions:**
- Works with `WPNAV_SPEED_UP` and `WPNAV_SPEED_DN` for vertical motion limits
- Affects S-curve trajectory calculations for 3D navigation
- Must be coordinated with power system and battery monitoring

**Tuning Examples:**
```
# Conservative power usage
WPNAV_ACCEL_Z = 75

# Standard performance
WPNAV_ACCEL_Z = 100  

# High-performance systems
WPNAV_ACCEL_Z = 200
```

---

### WPNAV_RFND_USE - Rangefinder Use for Terrain Following

**Description:** Controls whether waypoint missions use rangefinder for terrain following operations. Enables real-time terrain distance measurements for altitude-above-terrain navigation.

**Technical Details:**
- **Units:** Boolean (0 = Disable, 1 = Enable)
- **Range:** 0-1
- **Default:** 1 (Enabled)
- **User Level:** Advanced

**Functionality:**
- **Enabled (1):** Uses rangefinder data for terrain-relative altitude control
- **Disabled (0):** Relies on terrain database or EKF origin altitude reference
- **Priority System:** Rangefinder takes priority over terrain database when available

**Safety Implications:**
- **Ground Collision Avoidance:** Rangefinder provides real-time terrain clearance
- **Terrain Following Accuracy:** Offers superior precision compared to terrain database
- **Sensor Dependency:** Creates reliance on rangefinder health and functionality
- **Failure Modes:** System must handle rangefinder malfunctions gracefully

**Terrain Data Source Priority:**
1. **Rangefinder (Highest):** Real-time measurements, ±2-10cm accuracy, 10-50Hz update rate
2. **Terrain Database (Medium):** Cached elevation data, ±1-10m accuracy, global coverage
3. **EKF Origin (Fallback):** Standard altitude reference when terrain data unavailable

**Operational Considerations:**
- **Sensor Range Limits:** Rangefinder effective range typically 0.2-40m depending on model
- **Surface Compatibility:** Performance varies with terrain type (vegetation, water, snow)
- **Environmental Factors:** Weather conditions may affect rangefinder reliability
- **Update Rate:** Higher frequency provides better terrain following responsiveness

**Vehicle-Specific Recommendations:**
- **Low-Altitude Operations:** Enable for accurate terrain following
- **High-Altitude Missions:** May disable if operating above rangefinder range
- **Precision Agriculture:** Enable for consistent crop height maintenance
- **Search and Rescue:** Enable for terrain-adaptive flight patterns

**Parameter Interactions:**
- Works with `WPNAV_TER_MARGIN` for terrain safety margins
- Affects terrain offset calculations in altitude control
- Coordinates with rangefinder driver health monitoring

**Configuration Examples:**
```
# Enable terrain following
WPNAV_RFND_USE = 1

# Disable for high-altitude missions  
WPNAV_RFND_USE = 0
```

---

### WPNAV_JERK - Waypoint Jerk

**Description:** Defines the horizontal jerk in m/s/s/s used during S-curve trajectory generation. Jerk controls the rate of acceleration change for smooth, comfortable flight paths.

**Technical Details:**
- **Units:** m/s/s/s (meters per second cubed)
- **Range:** 1 - 20 m/s/s/s
- **Default:** 1.0 m/s/s/s
- **User Level:** Standard

**Mathematical Significance:**
- **Third Derivative:** Jerk is the time derivative of acceleration (d³position/dt³)
- **Trajectory Smoothness:** Lower jerk values create smoother, more comfortable trajectories
- **S-Curve Generation:** Critical parameter for raised cosine profile generation
- **Physical Relationship:** For multicopters, jerk = angular_velocity × gravity

**Performance Impact:**
- **Lower Jerk:** Smoother trajectories, longer transition times, more comfortable flight
- **Higher Jerk:** Faster transitions, more aggressive maneuvering, potential vibration
- **Energy Efficiency:** Smooth jerk profiles reduce actuator wear and power consumption

**Safety Implications:**
- **Control System Stability:** Excessive jerk can excite structural resonances
- **Passenger Comfort:** High jerk values cause uncomfortable acceleration changes
- **Mechanical Stress:** Rapid jerk changes increase wear on actuators and airframe
- **Trajectory Feasibility:** Must not exceed vehicle attitude control capabilities

**Attitude Control Integration:**
- **Automatic Calculation:** System derives limits from attitude controller capabilities
- **Conservative Selection:** Uses minimum of calculated and parameter limits
- **Real-Time Adaptation:** Adjusts based on current vehicle configuration and limits

**Vehicle-Specific Recommendations:**
- **Passenger Transport:** 0.5-1.0 m/s/s/s (maximum comfort)
- **Survey Missions:** 1.0-2.0 m/s/s/s (balanced smoothness/efficiency)
- **Inspection Operations:** 2.0-4.0 m/s/s/s (responsive maneuvering)
- **Racing/Agile Systems:** 4.0-10.0 m/s/s/s (aggressive performance)

**Parameter Interactions:**
- Automatically limited by attitude control angular velocity capabilities
- Works with `WPNAV_ACCEL` to determine S-curve trajectory timing
- Affects snap limit calculations for trajectory smoothness

**Tuning Examples:**
```
# Ultra-smooth passenger flight
WPNAV_JERK = 0.5

# Standard smooth operation
WPNAV_JERK = 1.0

# Responsive maneuvering
WPNAV_JERK = 3.0
```

---

### WPNAV_TER_MARGIN - Terrain Following Altitude Margin

**Description:** Defines the altitude margin in meters used during terrain following operations. The vehicle will stop climbing if the distance from target altitude becomes larger than this margin.

**Technical Details:**
- **Units:** m (meters)
- **Range:** 0.1 - 100 m
- **Default:** 10.0 m
- **User Level:** Advanced

**Safety Function:**
- **Ground Collision Prevention:** Provides safety buffer above terrain obstacles
- **Climb Limiting:** Prevents excessive altitude deviations during terrain following
- **Emergency Response:** Allows adequate reaction time for obstacle avoidance
- **Sensor Error Tolerance:** Accounts for rangefinder and terrain database inaccuracies

**Operational Behavior:**
- **Normal Operation:** Vehicle maintains target altitude above terrain within margin
- **Margin Exceeded:** Navigation system may pause or trigger emergency procedures
- **Terrain Tracking:** Smooths altitude commands to prevent rapid terrain changes
- **Safety Override:** System prioritizes terrain clearance over mission execution

**Margin Calculation Factors:**
- **Sensor Accuracy:** Must account for rangefinder or terrain database uncertainty
- **Vehicle Response Time:** Allows adequate time for altitude corrections
- **Terrain Variability:** Larger margins needed for rapidly changing terrain
- **Navigation Errors:** Provides buffer for position estimation uncertainties

**Vehicle-Specific Recommendations:**
- **Low-Speed Operations:** 2-5 m for precise terrain following
- **Standard Survey Missions:** 5-15 m for safe terrain tracking
- **High-Speed Flight:** 15-30 m for adequate response time
- **Rough Terrain:** 20-50 m for obstacle clearance

**Environmental Considerations:**
- **Dense Vegetation:** Increase margin for canopy height variations
- **Urban Areas:** Larger margins for building and structure avoidance
- **Mountain Terrain:** Significant margins for steep terrain changes
- **Water Surfaces:** Reduced margins due to consistent surface height

**Parameter Interactions:**
- Works with `WPNAV_RFND_USE` for rangefinder-based terrain following
- Affects terrain offset scaling and safety calculations
- Coordinates with descent rate limits for safe terrain approach

**Configuration Examples:**
```
# Precision terrain following
WPNAV_TER_MARGIN = 3.0

# Standard safety margin
WPNAV_TER_MARGIN = 10.0

# Conservative high-speed operation
WPNAV_TER_MARGIN = 25.0
```

---

### WPNAV_ACCEL_C - Waypoint Cornering Acceleration

**Description:** Defines the maximum cornering acceleration in cm/s/s used during waypoint missions. If set to zero, uses twice the standard acceleration value for cornering maneuvers.

**Technical Details:**
- **Units:** cm/s/s (centimeters per second squared)
- **Range:** 0 - 500 cm/s/s
- **Default:** 0.0 (auto-calculate as 2× WPNAV_ACCEL)
- **Increment:** 10 cm/s/s
- **User Level:** Standard

**Cornering Dynamics:**
- **Centripetal Acceleration:** Required for circular motion through waypoint corners
- **Speed-Radius Relationship:** Corner speed = √(acceleration × radius)
- **Trajectory Blending:** Enables smooth transitions between waypoint segments
- **Energy Management:** Higher cornering acceleration allows faster corner speeds

**Auto-Calculation Behavior:**
- **Zero Value:** System automatically sets cornering acceleration to 2× `WPNAV_ACCEL`
- **Non-Zero Value:** Uses specified cornering acceleration limit
- **Safety Limiting:** Never exceeds vehicle attitude control capabilities
- **Dynamic Adjustment:** Adapts to current flight conditions and vehicle configuration

**Performance Impact:**
- **Higher Values:** Enable faster cornering, shorter flight times, more aggressive maneuvering
- **Lower Values:** Create gentler corners, smoother flight paths, reduced mechanical stress
- **Corner Speed:** Directly affects maximum speed through waypoint corners

**Safety Implications:**
- **Attitude Limits:** Must not exceed maximum tilt angle capabilities
- **Stability Margins:** Excessive cornering acceleration may cause control system saturation
- **Passenger Comfort:** High cornering forces create uncomfortable lateral acceleration
- **Structural Loads:** Rapid direction changes increase stress on airframe and mounts

**Mathematical Relationships:**
- **Default Calculation:** `cornering_accel = 2 × WPNAV_ACCEL`
- **Corner Speed Limit:** `max_corner_speed = √(cornering_accel × corner_radius)`
- **Centripetal Force:** `F = m × v² / r = m × acceleration`

**Vehicle-Specific Recommendations:**
- **Precision Mapping:** 75-150 cm/s/s (gentle cornering for stable sensors)
- **Standard Missions:** 150-300 cm/s/s (balanced performance)
- **Fast Transit:** 300-500 cm/s/s (aggressive cornering for speed)
- **Heavy Payloads:** 50-100 cm/s/s (reduced stress on payload mounts)

**Parameter Interactions:**
- **Auto-Mode:** Uses 2× `WPNAV_ACCEL` when set to zero
- **Manual Override:** Specified value takes precedence over calculation
- **Attitude Limiting:** Automatically constrained by vehicle tilt angle limits
- **Corner Speed:** Affects waypoint approach and departure speeds

**Tuning Examples:**
```
# Auto-calculate (2× standard acceleration)
WPNAV_ACCEL_C = 0

# Gentle cornering for precision work
WPNAV_ACCEL_C = 100

# Aggressive cornering for speed
WPNAV_ACCEL_C = 400
```

## Parameter Interaction Matrix

| Parameter | Affects | Affected By | Critical Interactions |
|-----------|---------|-------------|----------------------|
| **WPNAV_SPEED** | Trajectory timing, corner speeds | WPNAV_ACCEL, WPNAV_JERK | Higher speed requires higher acceleration |
| **WPNAV_RADIUS** | Waypoint accuracy, mission timing | Vehicle positioning accuracy | Smaller radius needs slower speeds |
| **WPNAV_SPEED_UP** | Climb performance, power consumption | Vehicle thrust limits, battery capacity | Limited by power system capability |
| **WPNAV_SPEED_DN** | Descent safety, terrain following | WPNAV_TER_MARGIN, rangefinder rate | Critical for ground collision avoidance |
| **WPNAV_ACCEL** | Maneuver aggressiveness, trajectory timing | Vehicle attitude limits (ANGLE_MAX) | Base for cornering acceleration calculation |
| **WPNAV_ACCEL_Z** | Vertical maneuvers, power usage | Vehicle thrust-to-weight ratio | Must not exceed physical capabilities |
| **WPNAV_RFND_USE** | Terrain following accuracy | Rangefinder health, sensor availability | Affects altitude reference frame |
| **WPNAV_JERK** | Trajectory smoothness, comfort | Attitude control capabilities | Auto-limited by angular velocity limits |
| **WPNAV_TER_MARGIN** | Terrain following safety | Sensor accuracy, terrain variability | Critical for ground collision prevention |
| **WPNAV_ACCEL_C** | Corner speed, trajectory blending | WPNAV_ACCEL (when set to 0) | Enables fast waypoint sequences |

## Vehicle Configuration Examples

### Small Racing Quadcopter (<250g)
```
WPNAV_SPEED = 800        # Aggressive but controllable
WPNAV_RADIUS = 150       # Tight waypoint tolerance
WPNAV_SPEED_UP = 300     # Fast climbs with limited power
WPNAV_SPEED_DN = 200     # Quick descents
WPNAV_ACCEL = 250        # Responsive maneuvering
WPNAV_ACCEL_Z = 150      # Moderate vertical acceleration
WPNAV_RFND_USE = 1       # Enable for precision
WPNAV_JERK = 3.0         # Aggressive trajectory
WPNAV_TER_MARGIN = 5.0   # Tight terrain following
WPNAV_ACCEL_C = 0        # Auto-calculate cornering
```

### Standard Survey Quadcopter (1-2kg)
```
WPNAV_SPEED = 1000       # Efficient survey speed
WPNAV_RADIUS = 200       # Standard accuracy
WPNAV_SPEED_UP = 250     # Balanced climb rate
WPNAV_SPEED_DN = 150     # Safe descent rate
WPNAV_ACCEL = 150        # Smooth acceleration
WPNAV_ACCEL_Z = 100      # Standard vertical performance
WPNAV_RFND_USE = 1       # Terrain following enabled
WPNAV_JERK = 1.0         # Smooth trajectory
WPNAV_TER_MARGIN = 10.0  # Standard safety margin
WPNAV_ACCEL_C = 0        # Auto-calculate cornering
```

### Heavy-Lift Platform (>5kg)
```
WPNAV_SPEED = 600        # Conservative speed for stability
WPNAV_RADIUS = 300       # Larger radius for smooth operation
WPNAV_SPEED_UP = 150     # Limited by payload weight
WPNAV_SPEED_DN = 100     # Gentle descent for payload
WPNAV_ACCEL = 75         # Smooth acceleration
WPNAV_ACCEL_Z = 50       # Conservative vertical limits
WPNAV_RFND_USE = 1       # Important for heavy payloads
WPNAV_JERK = 0.5         # Very smooth for payload protection
WPNAV_TER_MARGIN = 15.0  # Extra safety margin
WPNAV_ACCEL_C = 100      # Gentle cornering specified
```

### High-Speed Inspection Drone
```
WPNAV_SPEED = 1500       # Fast coverage
WPNAV_RADIUS = 400       # Larger radius for high speed
WPNAV_SPEED_UP = 400     # Fast altitude changes
WPNAV_SPEED_DN = 250     # Quick descents with safety
WPNAV_ACCEL = 300        # Aggressive maneuvering
WPNAV_ACCEL_Z = 200      # Fast vertical maneuvers
WPNAV_RFND_USE = 1       # Terrain awareness critical
WPNAV_JERK = 4.0         # Responsive trajectory
WPNAV_TER_MARGIN = 20.0  # Higher margin for speed
WPNAV_ACCEL_C = 0        # Auto-calculate for performance
```

## Troubleshooting and Diagnostics

### Common Parameter Issues

**Slow Waypoint Navigation:**
- Check `WPNAV_SPEED` - may be set too low
- Verify `WPNAV_ACCEL` - insufficient acceleration extends trajectories
- Review `WPNAV_JERK` - very low values create long transition times

**Waypoint Overshoot/Undershoot:**
- Adjust `WPNAV_RADIUS` based on positioning accuracy
- Check vehicle attitude limits vs. `WPNAV_ACCEL` settings
- Verify S-curve trajectory completion vs. radius requirements

**Terrain Following Problems:**
- Confirm `WPNAV_RFND_USE` setting matches sensor availability
- Check `WPNAV_TER_MARGIN` for terrain type appropriateness
- Verify `WPNAV_SPEED_DN` allows adequate terrain response time

**Uncomfortable Flight Characteristics:**
- Reduce `WPNAV_JERK` for smoother acceleration changes
- Lower `WPNAV_ACCEL` and `WPNAV_ACCEL_C` for gentler maneuvering
- Check vehicle vibration levels affecting passenger comfort

### Performance Monitoring

**Key Metrics to Monitor:**
- Waypoint arrival times vs. planned mission timing
- Position errors during waypoint approach and departure
- Power consumption during different acceleration phases
- Trajectory tracking accuracy in various wind conditions

**Log Analysis:**
- Review `WPNV` messages for waypoint navigation performance
- Check `BARO` and `GPS` messages for altitude control accuracy
- Monitor `ARSP` (airspeed) messages for speed limit compliance
- Analyze `POSC` (position controller) messages for tracking errors

## Safety Considerations

### Critical Safety Checks

1. **Speed Limits vs. Vehicle Capability:**
   - Verify all speed parameters are within vehicle performance envelope
   - Account for altitude effects on power and control authority
   - Consider payload impacts on performance limits

2. **Acceleration Limits vs. Attitude Authority:**
   - Ensure acceleration parameters don't exceed ANGLE_MAX limits
   - Check attitude control parameters for consistency
   - Verify sufficient control margin for external disturbances

3. **Terrain Following Safety:**
   - Confirm rangefinder health monitoring is active
   - Verify terrain database coverage for mission area
   - Set appropriate margins for terrain type and vehicle response

4. **Emergency Procedures:**
   - Ensure parameters allow adequate emergency response capability
   - Verify failsafe actions are compatible with navigation limits
   - Test parameter changes in safe environments before operational use

### Parameter Validation Checklist

Before operational deployment, verify:
- [ ] All speed parameters are within vehicle specifications
- [ ] Acceleration limits don't exceed attitude control authority
- [ ] Waypoint radius is appropriate for mission accuracy requirements
- [ ] Terrain following parameters match sensor capabilities
- [ ] Jerk limits provide acceptable flight smoothness
- [ ] Parameter interactions don't create conflicting requirements
- [ ] Emergency recovery procedures work with current parameter set

---

**Source Reference:** `libraries/AC_WPNav/AC_WPNav.cpp` - Advanced 3D waypoint navigation controller with S-curve trajectory generation

**Version:** This documentation reflects the AC_WPNav library implementation as of the current firmware version. Parameter behavior may vary between firmware versions.

**Related Documentation:** Refer to AC_PosControl and AC_AttitudeControl parameter documentation for integration requirements and attitude control limits.