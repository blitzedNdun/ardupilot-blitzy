# AC_WPNav Library API Reference

## Overview

The AC_WPNav library provides comprehensive waypoint navigation, circle control, and loiter functionality for ArduPilot autonomous vehicles. This library implements advanced trajectory generation using S-curve mathematics and spline interpolation for smooth, jerk-limited flight paths while supporting terrain following and object avoidance capabilities.

**Key Features:**
- Waypoint-to-waypoint navigation with S-curve and spline trajectories
- Circle navigation with configurable radius and rotation rates
- Position loiter control with pilot input integration
- Terrain following using rangefinder and terrain database
- Object avoidance integration (AC_WPNav_OA)
- Safety-critical failsafe mechanisms and boundary checking

**Safety Classification:** This library contains safety-critical flight control algorithms. Improper usage can result in vehicle loss or crash.

---

## AC_WPNav Class

The main waypoint navigation controller providing straight-line and spline-based trajectory generation with terrain following capabilities.

### Constructor

#### AC_WPNav::AC_WPNav()

```cpp
AC_WPNav(const AP_AHRS_View& ahrs, AC_PosControl& pos_control, const AC_AttitudeControl& attitude_control);
```

**@brief** Constructs the waypoint navigation controller

**@details** Initializes the waypoint navigation system with references to required control subsystems. The constructor establishes connections to attitude estimation, position control, and attitude control systems necessary for navigation calculations.

**@param[in] ahrs** Reference to AHRS (Attitude Heading Reference System) for vehicle state
**@param[in] pos_control** Reference to position controller for executing navigation commands  
**@param[in] attitude_control** Reference to attitude controller for vehicle orientation

**@note** Constructor does not perform parameter initialization - call wp_and_spline_init_cm() before use
**@warning** All reference parameters must remain valid throughout the object's lifetime

---

### Terrain Following Methods

#### set_rangefinder_terrain_offset_cm()

```cpp
void set_rangefinder_terrain_offset_cm(bool use, bool healthy, float terrain_offset_cm);
```

**@brief** Provides rangefinder-based terrain offset for terrain following navigation

**@details** Updates the internal terrain offset used for altitude-above-terrain navigation modes. This method should be called regularly when rangefinder data is available to maintain accurate terrain following.

**@param[in] use** True if rangefinder should be used for terrain following
**@param[in] healthy** True if rangefinder data is valid and within operational limits
**@param[in] terrain_offset_cm** Current terrain height above EKF origin in centimeters

**@note** Terrain offset represents terrain height above the EKF origin (positive when terrain is above origin)
**@warning** Inaccurate terrain data can cause dangerous altitude deviations - validate sensor health

#### rangefinder_used()

```cpp
bool rangefinder_used() const;
```

**@brief** Returns true if rangefinder may be used for terrain following

**@return** True if rangefinder is configured for terrain following use

**@note** This indicates configuration state, not current health status

#### rangefinder_used_and_healthy()

```cpp
bool rangefinder_used_and_healthy() const;
```

**@brief** Returns true if rangefinder is both configured and currently healthy

**@return** True if rangefinder is enabled and providing valid terrain data

**@warning** Flight modes depending on terrain following should check this before operation

#### get_terrain_source()

```cpp
AC_WPNav::TerrainSource get_terrain_source() const;
```

**@brief** Returns the expected source of terrain data for altitude-above-terrain commands

**@details** Determines which terrain data source would be used if an alt-above-terrain command is executed. Used by flight modes like RTL to plan terrain following behavior.

**@return** Terrain source enumeration:
- `TERRAIN_UNAVAILABLE`: No terrain data available
- `TERRAIN_FROM_RANGEFINDER`: Using rangefinder for terrain data  
- `TERRAIN_FROM_TERRAINDATABASE`: Using terrain database for terrain data

**@note** Return value can change based on sensor health and availability

#### get_terrain_offset_cm()

```cpp
bool get_terrain_offset_cm(float& offset_cm);
```

**@brief** Gets current terrain altitude offset from EKF origin

**@details** Retrieves the terrain altitude at the current vehicle position. Positive values indicate terrain above the EKF origin altitude.

**@param[out] offset_cm** Terrain altitude offset in centimeters above EKF origin
**@return** True if terrain data is available and valid

**@warning** Method may return false if terrain data is unavailable - check return value before using offset

#### get_terrain_margin_m()

```cpp
float get_terrain_margin_m() const;
```

**@brief** Returns terrain following altitude margin in meters

**@details** Vehicle will stop navigation if distance from target altitude exceeds this margin during terrain following operations.

**@return** Terrain following margin in meters (minimum 0.1m)

**@note** Provides safety buffer for terrain following operations

---

### Waypoint Navigation Methods

#### wp_and_spline_init_cm()

```cpp
void wp_and_spline_init_cm(float speed_cms = 0.0f, Vector3f stopping_point = Vector3f{});
```

**@brief** Initializes waypoint and spline navigation controllers

**@details** Must be called once before using waypoint navigation. Updates target attitude based on current vehicle lean angles and initializes internal trajectory calculations. If speed is omitted, uses default parameter value.

**@param[in] speed_cms** Desired maximum horizontal speed in cm/s (0 = use default)
**@param[in] stopping_point** Current stopping point for trajectory calculations

**@note** Call before first waypoint operation but not required for subsequent destination updates
**@warning** Failure to initialize will result in undefined navigation behavior

#### set_speed_NE_cms()

```cpp
void set_speed_NE_cms(float speed_cms);
```

**@brief** Sets current target horizontal speed during waypoint navigation

**@param[in] speed_cms** Horizontal speed in centimeters per second

**@note** Speed change takes effect on next trajectory calculation
**@warning** Excessive speeds may exceed vehicle control authority or safety limits

#### set_pause() / set_resume()

```cpp
void set_pause();
void set_resume();
```

**@brief** Pauses or resumes waypoint navigation

**@details** Pause functionality gradually reduces target velocity to zero while maintaining position. Resume restarts trajectory following toward current destination.

**@note** Pause state persists until explicitly resumed
**@warning** Ensure safe flight mode when pausing autonomous navigation

#### paused()

```cpp
bool paused();
```

**@brief** Returns current pause status

**@return** True if waypoint navigation is currently paused

#### set_speed_up_cms() / set_speed_down_cms()

```cpp
void set_speed_up_cms(float speed_up_cms);
void set_speed_down_cms(float speed_down_cms);
```

**@brief** Sets current target climb or descent rate during waypoint navigation

**@param[in] speed_up_cms** Climb rate in centimeters per second (positive)
**@param[in] speed_down_cms** Descent rate in centimeters per second (positive)

**@note** Rates are applied immediately to current trajectory
**@warning** Excessive climb/descent rates may exceed vehicle performance limits

#### Default Speed Getters

```cpp
float get_default_speed_NE_cms() const;
float get_default_speed_up_cms() const;
float get_default_speed_down_cms() const;
```

**@brief** Returns default navigation speeds from parameters

**@return** Default speeds in centimeters per second

**@note** get_default_speed_down_cms() always returns positive value

#### get_accel_U_cmss()

```cpp
float get_accel_U_cmss() const;
```

**@brief** Returns vertical acceleration limit during missions

**@return** Vertical acceleration in cm/s² (always positive)

#### get_wp_acceleration_cmss()

```cpp
float get_wp_acceleration_cmss() const;
```

**@brief** Returns horizontal acceleration limit during missions

**@return** Horizontal acceleration in cm/s²

**@note** Returns parameter value or WPNAV_ACCELERATION default if not configured

#### get_corner_acceleration_cmss()

```cpp
float get_corner_acceleration_cmss() const;
```

**@brief** Returns maximum acceleration during cornering in missions

**@return** Corner acceleration in cm/s²

**@note** Defaults to 2x normal waypoint acceleration if not specifically configured

---

### Destination Management Methods

#### get_wp_destination_NEU_cm()

```cpp
const Vector3f &get_wp_destination_NEU_cm() const;
```

**@brief** Gets current waypoint destination as position vector

**@details** Returns destination in North-East-Up coordinates from EKF origin. Z-axis may represent altitude above EKF origin or above terrain depending on terrain altitude flag.

**@return** Destination position vector in centimeters from EKF origin

**@note** Check origin_and_destination_are_terrain_alt() to determine Z-axis reference frame

#### get_wp_origin_NEU_cm()

```cpp
const Vector3f &get_wp_origin_NEU_cm() const;
```

**@brief** Gets navigation origin as position vector

**@return** Origin position vector in centimeters from EKF origin

#### origin_and_destination_are_terrain_alt()

```cpp
bool origin_and_destination_are_terrain_alt() const;
```

**@brief** Returns true if origin and destination Z-coordinates are altitude-above-terrain

**@return** True if using terrain-relative altitudes, false if using EKF-relative altitudes

**@warning** Critical for interpreting Z-axis values correctly in terrain following operations

#### set_wp_destination_loc()

```cpp
bool set_wp_destination_loc(const Location& destination);
```

**@brief** Sets waypoint destination using Location class

**@details** Converts global location to local NEU coordinates and establishes navigation target. Automatically determines if terrain-relative altitude should be used.

**@param[in] destination** Target location in global coordinates
**@return** False if conversion from location to vector cannot be calculated

**@warning** Returns false if terrain data unavailable for terrain-relative destinations

#### set_wp_destination_next_loc()

```cpp
bool set_wp_destination_next_loc(const Location& destination);
```

**@brief** Sets next waypoint destination for trajectory blending

**@param[in] destination** Next waypoint location for smoother trajectory planning
**@return** False if conversion fails

**@note** Enables smoother trajectory transitions between waypoints

#### get_wp_destination_loc()

```cpp
bool get_wp_destination_loc(Location& destination) const;
```

**@brief** Gets destination as Location with appropriate altitude frame

**@param[out] destination** Destination location (absolute AMSL or above-terrain)
**@return** False if unable to return destination (origin not set)

**@note** Altitude frame will match the terrain altitude flag state

#### get_oa_wp_destination()

```cpp
virtual bool get_oa_wp_destination(Location& destination) const;
```

**@brief** Returns object avoidance adjusted destination

**@details** In base AC_WPNav class, this returns the same as get_wp_destination_loc(). Object avoidance extension AC_WPNav_OA overrides this method.

**@param[out] destination** Object avoidance adjusted destination location
**@return** False if unable to provide destination

**@note** Provides unified interface for object avoidance integration

#### set_wp_destination_NEU_cm()

```cpp
virtual bool set_wp_destination_NEU_cm(const Vector3f& destination_neu_cm, bool is_terrain_alt = false);
```

**@brief** Sets waypoint destination using position vector

**@details** Core method for establishing waypoint destinations in local coordinate frame. Virtual method allows object avoidance override.

**@param[in] destination_neu_cm** Destination in centimeters from EKF origin
**@param[in] is_terrain_alt** True if destination.z is altitude above terrain
**@return** False if destination cannot be set (terrain data issues)

**@warning** Ensure terrain data availability when is_terrain_alt is true

#### set_wp_destination_next_NEU_cm()

```cpp
bool set_wp_destination_next_NEU_cm(const Vector3f& destination_neu_cm, bool is_terrain_alt = false);
```

**@brief** Sets next waypoint destination for trajectory blending

**@param[in] destination_neu_cm** Next destination vector in cm from EKF origin
**@param[in] is_terrain_alt** True if altitude is terrain-relative
**@return** False if destination cannot be set

#### NED Coordinate Methods

```cpp
bool set_wp_destination_NED_m(const Vector3f& destination_NED_m);
bool set_wp_destination_next_NED_m(const Vector3f& destination_NED_m);
```

**@brief** Sets waypoint destination using NED coordinates in meters

**@param[in] destination_NED_m** Destination in North-East-Down coordinates (meters)
**@return** False if destination cannot be set

**@note** NED frame uses Down as positive Z (opposite of NEU frame)

---

### Position Shifting Methods

#### shift_wp_origin_and_destination_to_current_pos_NE()

```cpp
void shift_wp_origin_and_destination_to_current_pos_NE();
```

**@brief** Shifts origin and destination horizontally to current position

**@details** Used to reset navigation track when taking off without horizontal position control. Maintains vertical trajectory while resetting horizontal reference.

**@note** Requires prior call to set_wp_destination_NEU_cm() or similar
**@warning** Only affects horizontal (N-E) coordinates, preserves altitude targets

#### shift_wp_origin_and_destination_to_stopping_point_NE()

```cpp
void shift_wp_origin_and_destination_to_stopping_point_NE();
```

**@brief** Shifts origin and destination to achievable stopping point

**@details** Resets navigation track when horizontal navigation is re-enabled after being disabled. Calculates realistic stopping point based on current velocity and acceleration limits.

**@note** Used when transitioning from manual to automatic horizontal control

---

### Stopping Point Calculations

#### get_wp_stopping_point_NE_cm()

```cpp
void get_wp_stopping_point_NE_cm(Vector2f& stopping_point_NE_cm) const;
```

**@brief** Calculates horizontal stopping point based on current state

**@param[out] stopping_point_NE_cm** Calculated stopping position in cm from EKF origin

**@note** Calculation considers current velocity and configured deceleration limits

#### get_wp_stopping_point_NEU_cm()

```cpp
void get_wp_stopping_point_NEU_cm(Vector3f& stopping_point) const;
```

**@brief** Calculates 3D stopping point including vertical component

**@param[out] stopping_point** Calculated stopping position in cm from EKF origin

---

### Navigation Status Methods

#### get_wp_distance_to_destination_cm()

```cpp
virtual float get_wp_distance_to_destination_cm() const;
```

**@brief** Returns horizontal distance to destination

**@return** Distance to destination in centimeters

**@note** Virtual method allows object avoidance override

#### get_wp_bearing_to_destination_cd()

```cpp
virtual int32_t get_wp_bearing_to_destination_cd() const;
```

**@brief** Returns bearing to destination in centidegrees

**@return** Bearing in centidegrees (0-35999, 0=North, 9000=East)

#### get_wp_bearing_to_destination_rad()

```cpp
virtual float get_wp_bearing_to_destination_rad() const;
```

**@brief** Returns bearing to destination in radians

**@return** Bearing in radians (0-2π, 0=North, π/2=East)

#### reached_wp_destination()

```cpp
virtual bool reached_wp_destination() const;
```

**@brief** Returns true when within acceptance radius of waypoint

**@return** True if vehicle has reached the destination waypoint

**@note** Based on configured waypoint radius parameter

#### reached_wp_destination_NE()

```cpp
bool reached_wp_destination_NE() const;
```

**@brief** Returns true if within horizontal acceptance radius

**@return** True if within waypoint radius in horizontal plane only

#### get_wp_radius_cm()

```cpp
float get_wp_radius_cm() const;
```

**@brief** Returns waypoint acceptance radius parameter

**@return** Waypoint radius in centimeters

---

### Navigation Update Methods

#### update_wpnav()

```cpp
virtual bool update_wpnav();
```

**@brief** Runs the waypoint controller

**@details** Main navigation update method that should be called at 100Hz or higher. Advances target along trajectory, handles terrain following, and updates position controller targets.

**@return** True if update successful, false on failure (terrain issues)

**@note** Must be called regularly for proper navigation operation
**@warning** Failure return may indicate terrain following safety issues

#### is_active()

```cpp
bool is_active() const;
```

**@brief** Returns true if update_wpnav has been run recently

**@return** True if navigation controller is actively running

**@note** Used to validate navigation state before using controller outputs

#### force_stop_at_next_wp()

```cpp
bool force_stop_at_next_wp();
```

**@brief** Forces stopping at next waypoint

**@details** Used by object avoidance when path to subsequent waypoint is not clear. Only affects regular (non-spline) waypoints.

**@return** True if this had any effect on the navigation path

**@note** Safety mechanism for object avoidance integration

---

### Spline Navigation Methods

#### set_spline_destination_loc()

```cpp
bool set_spline_destination_loc(const Location& destination, const Location& next_destination, bool next_is_spline);
```

**@brief** Sets spline waypoint destination using Location coordinates

**@details** Establishes curved spline trajectory to destination considering the next waypoint for smooth path generation.

**@param[in] destination** Target location for spline segment
**@param[in] next_destination** Following waypoint for trajectory calculation
**@param[in] next_is_spline** True if next segment is also a spline
**@return** False if location conversion fails

**@note** Spline navigation provides smoother trajectories than straight-line segments

#### set_spline_destination_next_loc()

```cpp
bool set_spline_destination_next_loc(const Location& next_destination, const Location& next_next_destination, bool next_next_is_spline);
```

**@brief** Sets next spline destination for trajectory blending

**@param[in] next_destination** Next waypoint location
**@param[in] next_next_destination** Waypoint after next for smooth transitions
**@param[in] next_next_is_spline** True if subsequent segment is spline
**@return** False if conversion fails

#### set_spline_destination_NEU_cm()

```cpp
bool set_spline_destination_NEU_cm(const Vector3f& destination_neu_cm, bool is_terrain_alt, 
                                   const Vector3f& next_destination_neu_cm, bool next_is_terrain_alt, 
                                   bool next_is_spline);
```

**@brief** Sets spline destination using position vectors

**@details** Core spline configuration method using local coordinate frame with explicit terrain altitude flags.

**@param[in] destination_neu_cm** Spline destination in cm from EKF origin
**@param[in] is_terrain_alt** True if destination.z is terrain-relative
**@param[in] next_destination_neu_cm** Next waypoint for trajectory planning
**@param[in] next_is_terrain_alt** True if next destination is terrain-relative
**@param[in] next_is_spline** True if next segment is also spline
**@return** False if setup fails

**@warning** All Z-coordinates must use same reference frame (terrain vs EKF origin)

#### set_spline_destination_next_NEU_cm()

```cpp
bool set_spline_destination_next_NEU_cm(const Vector3f& next_destination_neu_cm, bool next_is_terrain_alt, 
                                        const Vector3f& next_next_destination_neu_cm, bool next_next_is_terrain_alt, 
                                        bool next_next_is_spline);
```

**@brief** Sets next spline destination for advanced trajectory planning

**@param[in] next_destination_neu_cm** Next waypoint vector
**@param[in] next_is_terrain_alt** True if next waypoint is terrain-relative
**@param[in] next_next_destination_neu_cm** Waypoint after next
**@param[in] next_next_is_terrain_alt** True if subsequent waypoint is terrain-relative  
**@param[in] next_next_is_spline** True if subsequent segment is spline
**@return** False if setup fails

---

### Attitude Control Interface

#### get_roll_rad() / get_pitch_rad() / get_yaw_rad()

```cpp
float get_roll_rad() const;
float get_pitch_rad() const; 
float get_yaw_rad() const;
```

**@brief** Returns desired attitude angles in radians from position controller

**@return** Desired attitude angle in radians

**@note** Values updated by navigation controller during update_wpnav()

#### get_thrust_vector()

```cpp
Vector3f get_thrust_vector() const;
```

**@brief** Returns desired thrust direction vector for tilt control

**@return** Unit vector representing desired thrust direction

**@note** Used for vehicles with vectored thrust capability

#### get_roll() / get_pitch() / get_yaw()

```cpp
float get_roll() const;
float get_pitch() const;
float get_yaw() const;
```

**@brief** Returns desired attitude angles in centidegrees

**@return** Desired attitude angle in centidegrees

---

### Advanced Navigation Methods

#### advance_wp_target_along_track()

```cpp
bool advance_wp_target_along_track(float dt);
```

**@brief** Advances target location along trajectory

**@param[in] dt** Time step in seconds since last update
**@return** True if advance successful

**@note** Internal method called by update_wpnav()

#### update_track_with_speed_accel_limits()

```cpp
void update_track_with_speed_accel_limits();
```

**@brief** Recalculates trajectory with updated speed and acceleration limits

**@note** Called when speed or acceleration parameters change

#### crosstrack_error()

```cpp
float crosstrack_error() const;
```

**@brief** Returns horizontal cross-track error

**@details** Distance between actual position and desired trajectory line.

**@return** Cross-track error in centimeters

**@note** Positive values indicate vehicle is right of desired track

---

## AC_Circle Class

Circle navigation controller providing circular flight patterns with configurable radius and rotation rates.

### Constructor

#### AC_Circle::AC_Circle()

```cpp
AC_Circle(const AP_AHRS_View& ahrs, AC_PosControl& pos_control);
```

**@brief** Constructs the circle navigation controller

**@param[in] ahrs** Reference to AHRS for vehicle state information
**@param[in] pos_control** Reference to position controller for executing circle commands

**@warning** Reference parameters must remain valid throughout object lifetime

---

### Circle Initialization

#### init_NEU_cm()

```cpp
void init_NEU_cm(const Vector3p& center_neu_cm, bool is_terrain_alt, float rate_degs);
```

**@brief** Initializes circle controller with specific center location

**@details** Sets up circular flight pattern around specified center point with desired rotation rate. Caller must configure position controller speeds and accelerations before calling.

**@param[in] center_neu_cm** Circle center in cm from EKF origin (high precision)
**@param[in] is_terrain_alt** True if center.z is altitude above terrain
**@param[in] rate_degs** Rotation rate in degrees/second (positive for clockwise)

**@note** Position controller speeds/accelerations must be configured before initialization
**@warning** Ensure terrain data availability when is_terrain_alt is true

#### init()

```cpp
void init();
```

**@brief** Initializes circle using current stopping point as center

**@details** Automatically determines circle center by projecting from current position based on vehicle heading. Uses current stopping point for smooth transition into circular flight.

**@note** Alternative initialization when specific center is not required

---

### Circle Center Management

#### set_center()

```cpp
void set_center(const Location& center);
```

**@brief** Sets circle center using global Location coordinates

**@param[in] center** Circle center as global location

#### set_center_NEU_cm()

```cpp
void set_center_NEU_cm(const Vector3f& center_neu_cm, bool is_terrain_alt);
```

**@brief** Sets circle center using local coordinate vector

**@param[in] center_neu_cm** Circle center in cm from EKF origin
**@param[in] is_terrain_alt** True if center.z is altitude above terrain

#### get_center_NEU_cm()

```cpp
const Vector3p& get_center_NEU_cm() const;
```

**@brief** Returns circle center in high-precision local coordinates

**@return** Circle center in cm from EKF origin (high precision Vector3p)

#### center_is_terrain_alt()

```cpp
bool center_is_terrain_alt() const;
```

**@brief** Returns true if circle center uses terrain-relative altitude

**@return** True if center altitude is relative to terrain

---

### Circle Parameters

#### get_radius_cm()

```cpp
float get_radius_cm() const;
```

**@brief** Returns current circle radius

**@return** Circle radius in centimeters

**@note** Returns dynamic radius if set, otherwise parameter value

#### set_radius_cm()

```cpp
void set_radius_cm(float radius_cm);
```

**@brief** Sets circle radius

**@param[in] radius_cm** Desired circle radius in centimeters

**@warning** Large radius values may cause navigation issues - limited to AC_CIRCLE_RADIUS_MAX

#### get_rate_degs()

```cpp
float get_rate_degs() const;
```

**@brief** Returns target rotation rate from parameters

**@return** Rotation rate in degrees per second

#### get_rate_current()

```cpp
float get_rate_current() const;
```

**@brief** Returns actual calculated rotation rate

**@return** Current rotation rate in degrees per second

**@note** May differ from target rate due to acceleration limits

#### set_rate_degs()

```cpp
void set_rate_degs(float rate_degs);
```

**@brief** Sets circle rotation rate

**@param[in] rate_degs** Rotation rate in degrees per second (positive=clockwise)

**@note** Actual rate may be limited by vehicle acceleration constraints

---

### Circle Progress Tracking

#### get_angle_total_rad()

```cpp
float get_angle_total_rad() const;
```

**@brief** Returns total angle traveled around circle

**@return** Cumulative angle in radians since circle start

**@note** Used for tracking complete revolutions or partial arcs

---

### Circle Navigation Update

#### update_cms()

```cpp
bool update_cms(float climb_rate_cms = 0.0f) WARN_IF_UNUSED;
```

**@brief** Updates circle controller

**@details** Main circle navigation update method. Should be called regularly during circle mode operation. Calculates current target position along circle and handles terrain following.

**@param[in] climb_rate_cms** Desired climb rate in cm/s (default 0)
**@return** False on failure indicating terrain failsafe condition

**@warning** Return value must be checked - false indicates potential terrain following failure

#### is_active()

```cpp
bool is_active() const;
```

**@brief** Returns true if update has been run recently

**@return** True if circle controller is actively running

**@note** Used to validate yaw and attitude outputs

---

### Circle Attitude Control

#### get_roll_cd() / get_pitch_cd()

```cpp
float get_roll_cd() const;
float get_pitch_cd() const;
```

**@brief** Returns desired roll/pitch angles for stabilize controllers

**@return** Attitude angles in centidegrees

#### get_thrust_vector()

```cpp
Vector3f get_thrust_vector() const;
```

**@brief** Returns desired thrust direction vector

**@return** Unit vector for thrust direction control

#### get_yaw_cd() / get_yaw_rad()

```cpp
float get_yaw_cd() const;
float get_yaw_rad() const;
```

**@brief** Returns desired yaw heading

**@return** Yaw angle in centidegrees or radians

**@note** Typically points toward circle center or direction of travel

---

### Circle Geometry Methods

#### get_closest_point_on_circle_NEU_cm()

```cpp
void get_closest_point_on_circle_NEU_cm(Vector3f& result_NEU_cm, float& dist_cm) const;
```

**@brief** Calculates closest point on circle perimeter to current position

**@details** Useful for transitioning from current position to circle. If vehicle is at circle center, returns point directly behind vehicle.

**@param[out] result_NEU_cm** Closest point on circle in cm from EKF origin
**@param[out] dist_cm** Distance from current position to circle center

**@note** Result altitude matches circle center altitude

#### get_distance_to_target_cm()

```cpp
float get_distance_to_target_cm() const;
```

**@brief** Returns horizontal distance to current circle target

**@return** Distance to target position in centimeters

#### get_bearing_to_target_rad()

```cpp
float get_bearing_to_target_rad() const;
```

**@brief** Returns bearing to current circle target

**@return** Bearing in radians

---

### Circle Options and Features

#### pilot_control_enabled()

```cpp
bool pilot_control_enabled() const;
```

**@brief** Returns true if pilot control of radius and rate is enabled

**@return** True if manual control option is enabled

#### roi_at_center()

```cpp
bool roi_at_center() const;
```

**@brief** Returns true if mount region-of-interest is at circle center

**@return** True if ROI_AT_CENTER option is enabled

**@note** Used for camera/gimbal pointing during circle operations

#### set_rangefinder_terrain_offset_cm()

```cpp
void set_rangefinder_terrain_offset_cm(bool use, bool healthy, float terrain_offset_cm);
```

**@brief** Provides rangefinder terrain data for circle terrain following

**@param[in] use** True if rangefinder should be used
**@param[in] healthy** True if rangefinder data is valid
**@param[in] terrain_offset_cm** Terrain height above EKF origin in cm

#### check_param_change()

```cpp
void check_param_change();
```

**@brief** Checks for parameter changes and updates internal state

**@note** Should be called periodically to detect parameter updates

---

## AC_Loiter Class

Position loiter controller for holding position with pilot input integration and automatic braking.

### Constructor

#### AC_Loiter::AC_Loiter()

```cpp
AC_Loiter(const AP_AHRS_View& ahrs, AC_PosControl& pos_control, const AC_AttitudeControl& attitude_control);
```

**@brief** Constructs the loiter position controller

**@param[in] ahrs** Reference to AHRS for vehicle state
**@param[in] pos_control** Reference to position controller
**@param[in] attitude_control** Reference to attitude controller for angle limits

---

### Loiter Initialization

#### init_target_cm()

```cpp
void init_target_cm(const Vector2f& position_neu_cm);
```

**@brief** Initializes loiter target to specific horizontal position

**@param[in] position_neu_cm** Target position in cm from EKF origin (North-East)

**@note** Only sets horizontal target - altitude controlled separately

#### init_target()

```cpp
void init_target();
```

**@brief** Initializes position and feed-forward velocity from current state

**@details** Sets loiter target to current position and initializes velocity feed-forward based on current vehicle velocity for smooth transition.

#### soften_for_landing()

```cpp
void soften_for_landing();
```

**@brief** Reduces position control response for landing operations

**@details** Decreases control gains to provide gentler position corrections during landing approach and touchdown.

---

### Pilot Input Integration

#### set_pilot_desired_acceleration_rad()

```cpp
void set_pilot_desired_acceleration_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad);
```

**@brief** Sets pilot desired acceleration from stick inputs in radians

**@details** Converts pilot stick deflections to desired horizontal accelerations for manual position control during loiter.

**@param[in] euler_roll_angle_rad** Pilot roll input in radians
**@param[in] euler_pitch_angle_rad** Pilot pitch input in radians

**@note** Inputs are processed through configured acceleration limits

#### set_pilot_desired_acceleration_cd()

```cpp
void set_pilot_desired_acceleration_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd);
```

**@brief** Sets pilot desired acceleration from stick inputs in centidegrees

**@param[in] euler_roll_angle_cd** Pilot roll input in centidegrees
**@param[in] euler_pitch_angle_cd** Pilot pitch input in centidegrees

#### get_pilot_desired_acceleration_NE_cmss()

```cpp
Vector2f get_pilot_desired_acceleration_NE_cmss() const;
```

**@brief** Returns pilot desired acceleration in earth frame

**@return** Desired acceleration in North-East coordinates (cm/s²)

#### clear_pilot_desired_acceleration()

```cpp
void clear_pilot_desired_acceleration();
```

**@brief** Clears pilot input, returning to position hold

**@details** Zeros pilot acceleration input, causing vehicle to maintain current position with automatic braking.

---

### Stopping Point Calculations

#### get_stopping_point_NE_cm()

```cpp
void get_stopping_point_NE_cm(Vector2f& stopping_point) const;
```

**@brief** Calculates stopping point based on current horizontal state

**@param[out] stopping_point** Predicted stopping position in cm from EKF origin

**@note** Considers current velocity and configured braking acceleration

---

### Loiter Status Methods

#### get_distance_to_target_cm()

```cpp
float get_distance_to_target_cm() const;
```

**@brief** Returns horizontal distance to loiter target

**@return** Distance to target in centimeters

#### get_bearing_to_target_rad()

```cpp
float get_bearing_to_target_rad() const;
```

**@brief** Returns bearing to loiter target

**@return** Bearing in radians

#### get_angle_max_rad() / get_angle_max_cd()

```cpp
float get_angle_max_rad() const;
float get_angle_max_cd() const;
```

**@brief** Returns maximum lean angle when using loiter

**@return** Maximum angle in radians or centidegrees

**@note** Based on loiter angle parameter or 2/3 of attitude control limit

---

### Loiter Update and Control

#### update()

```cpp
void update(bool avoidance_on = true);
```

**@brief** Runs the loiter position controller

**@details** Main loiter update method processing pilot inputs, calculating desired velocities, and updating position control targets.

**@param[in] avoidance_on** True to enable object avoidance integration

**@note** Should be called at regular intervals during loiter operation

#### set_speed_max_NE_cms()

```cpp
void set_speed_max_NE_cms(float speed_max_NE_cms);
```

**@brief** Sets maximum horizontal speed during loiter

**@param[in] speed_max_NE_cms** Maximum horizontal speed in cm/s

**@note** Limits pilot-commanded velocities to safe values

---

### Loiter Attitude Outputs

#### get_roll_rad() / get_pitch_rad()

```cpp
float get_roll_rad() const;
float get_pitch_rad() const;
```

**@brief** Returns desired roll/pitch angles in radians

**@return** Desired attitude angles for stabilize controllers

#### get_roll_cd() / get_pitch_cd()

```cpp
float get_roll_cd() const;
float get_pitch_cd() const;
```

**@brief** Returns desired roll/pitch angles in centidegrees

**@return** Desired attitude angles for stabilize controllers

#### get_thrust_vector()

```cpp
Vector3f get_thrust_vector() const;
```

**@brief** Returns desired thrust direction vector

**@return** Unit vector representing desired thrust direction

---

## AC_WPNav_OA Class

Object avoidance extension of AC_WPNav providing dynamic path planning around obstacles.

**@warning** This class requires AC_WPNAV_OA_ENABLED compilation flag

### Constructor

#### AC_WPNav_OA::AC_WPNav_OA()

```cpp
AC_WPNav_OA(const AP_AHRS_View& ahrs, AC_PosControl& pos_control, const AC_AttitudeControl& attitude_control);
```

**@brief** Constructs waypoint navigation with object avoidance

**@details** Extends base AC_WPNav functionality with dynamic obstacle avoidance capabilities using path planning algorithms.

**@param[in] ahrs** Reference to AHRS for vehicle state
**@param[in] pos_control** Reference to position controller  
**@param[in] attitude_control** Reference to attitude controller

---

### Object Avoidance Methods

#### get_oa_wp_destination()

```cpp
bool get_oa_wp_destination(Location& destination) const override;
```

**@brief** Returns object avoidance adjusted destination

**@details** Provides intermediate waypoint adjusted for obstacle avoidance rather than final destination. Used when path planning detects obstacles between vehicle and target.

**@param[out] destination** Object avoidance adjusted destination location
**@return** False if unable to convert to global coordinates

**@note** Override of base class method that returns final destination

#### set_wp_destination_NEU_cm()

```cpp
bool set_wp_destination_NEU_cm(const Vector3f& destination, bool is_terrain_alt = false) override;
```

**@brief** Sets waypoint destination with object avoidance path planning

**@details** Extends base destination setting with obstacle detection and path planning. May establish intermediate waypoints to avoid detected obstacles.

**@param[in] destination** Final destination in cm from EKF origin
**@param[in] is_terrain_alt** True if destination.z is terrain-relative altitude
**@return** False if destination cannot be set or terrain data unavailable

**@warning** May modify navigation path based on obstacle detection

#### Distance and Bearing Methods (Override)

```cpp
float get_wp_distance_to_destination_cm() const override;
int32_t get_wp_bearing_to_destination_cd() const override;
float get_wp_bearing_to_destination_rad() const override;
```

**@brief** Returns distance/bearing to final destination

**@details** Always returns values relative to final destination, not object avoidance intermediate waypoints. Provides consistent navigation information regardless of obstacle avoidance state.

**@return** Distance in cm or bearing in centidegrees/radians to final target

**@note** Differs from current navigation target during obstacle avoidance

#### reached_wp_destination()

```cpp
bool reached_wp_destination() const override;
```

**@brief** Returns true when within radius of final destination

**@details** Checks arrival at final waypoint destination, not intermediate object avoidance waypoints.

**@return** True if vehicle has reached the final destination

#### update_wpnav()

```cpp
bool update_wpnav() override;
```

**@brief** Runs waypoint controller with object avoidance

**@details** Extends base navigation update with dynamic obstacle avoidance. Continuously monitors for obstacles and adjusts path as needed while progressing toward destination.

**@return** True if update successful, false on failure

**@note** May temporarily deviate from direct path to avoid obstacles

---

## Parameter Configuration

### AC_WPNav Parameters

| Parameter | Description | Units | Range |
|-----------|-------------|-------|-------|
| WPNAV_SPEED | Default waypoint navigation speed | cm/s | 20-2000 |
| WPNAV_SPEED_UP | Default waypoint climb speed | cm/s | 10-1000 |
| WPNAV_SPEED_DN | Default waypoint descent speed | cm/s | 10-500 |
| WPNAV_RADIUS | Waypoint acceptance radius | cm | 5-1000 |
| WPNAV_ACCEL | Waypoint acceleration | cm/s² | 50-500 |
| WPNAV_ACCEL_C | Cornering acceleration | cm/s² | 50-500 |
| WPNAV_ACCEL_Z | Vertical acceleration | cm/s² | 50-500 |
| WPNAV_JERK | S-curve jerk limit | m/s³ | 1-20 |
| WPNAV_TER_MARGIN | Terrain following margin | m | 0.1-100 |

### AC_Circle Parameters

| Parameter | Description | Units | Range |
|-----------|-------------|-------|-------|
| CIRCLE_RADIUS | Circle radius | cm | 10-200000 |
| CIRCLE_RATE | Circle rotation rate | deg/s | -90 to 90 |
| CIRCLE_OPTIONS | Circle behavior options | bitmask | 0-15 |

### AC_Loiter Parameters

| Parameter | Description | Units | Range |
|-----------|-------------|-------|-------|
| LOIT_ANG_MAX | Maximum loiter angle | degrees | 0-45 |
| LOIT_SPEED | Maximum loiter speed | cm/s | 20-3500 |
| LOIT_ACC_MAX | Maximum acceleration | cm/s² | 50-500 |
| LOIT_BRK_ACCEL | Braking acceleration | cm/s² | 25-250 |
| LOIT_BRK_JERK | Braking jerk limit | cm/s³ | 50-5000 |
| LOIT_BRK_DELAY | Braking delay | seconds | 0-2 |

---

## Safety Considerations

**@warning** The AC_WPNav library contains safety-critical flight control algorithms. Improper usage can result in:
- Vehicle loss of control
- Uncontrolled flight into terrain
- Collision with obstacles
- Mission abort or flyaway

### Critical Safety Points

1. **Terrain Following**: Always verify terrain data availability before using terrain-relative altitudes
2. **Parameter Validation**: Ensure speed and acceleration parameters are within vehicle capabilities  
3. **Update Rate**: Navigation controllers must be called at 100Hz or higher for proper operation
4. **Initialization**: Always call initialization methods before using navigation controllers
5. **Error Handling**: Check return values for terrain and conversion failures
6. **Failsafe Integration**: Implement appropriate failsafe actions for navigation failures

### Emergency Procedures

- Monitor `update_wpnav()` return value for terrain following failures
- Implement backup navigation modes for object avoidance failures  
- Provide manual override capability for all autonomous navigation
- Validate waypoint destinations before setting to prevent invalid missions
- Monitor crosstrack error for navigation performance degradation

---

## Usage Examples

### Basic Waypoint Navigation

```cpp
// Initialize navigation
wp_nav.wp_and_spline_init_cm(500.0f);  // 5 m/s max speed

// Set destination
Location dest;
dest.lat = target_latitude;
dest.lng = target_longitude; 
dest.alt = target_altitude_cm;
dest.set_alt_cm(target_altitude_cm, Location::AltFrame::ABOVE_HOME);

if (!wp_nav.set_wp_destination_loc(dest)) {
    // Handle conversion failure
    gcs().send_text(MAV_SEVERITY_WARNING, "Waypoint conversion failed");
    return;
}

// Main navigation loop (100Hz)
if (!wp_nav.update_wpnav()) {
    // Handle terrain following failure
    set_mode_land_with_message(Copter::ModeReason::TERRAIN_FAILSAFE);
    return;
}

// Check arrival
if (wp_nav.reached_wp_destination()) {
    advance_to_next_waypoint();
}
```

### Circle Navigation

```cpp
// Initialize circle at current location
circle_nav.init();
circle_nav.set_radius_cm(1000.0f);     // 10m radius
circle_nav.set_rate_degs(20.0f);       // 20 deg/s clockwise

// Main circle loop
if (!circle_nav.update_cms(climb_rate_cms)) {
    // Handle terrain failure
    set_mode_land_with_message(Copter::ModeReason::TERRAIN_FAILSAFE);
    return;
}

// Get attitude targets
attitude_control->input_euler_angle_roll_pitch_yaw(
    circle_nav.get_roll_cd(),
    circle_nav.get_pitch_cd(), 
    circle_nav.get_yaw_cd(),
    true);
```

### Loiter with Pilot Input

```cpp
// Initialize loiter at current position
loiter_nav.init_target();

// Process pilot input (called each loop)
loiter_nav.set_pilot_desired_acceleration_cd(
    channel_roll->get_control_in(),
    channel_pitch->get_control_in());

// Update loiter controller
loiter_nav.update(true);  // Enable avoidance

// Apply attitude targets
attitude_control->input_euler_angle_roll_pitch_yaw(
    loiter_nav.get_roll_cd(),
    loiter_nav.get_pitch_cd(),
    target_yaw_cd,
    true);
```

---

*This API reference documents the complete public interface of the AC_WPNav library as of the current ArduPilot version. For the most current implementation details, refer to the source code in the ArduPilot repository.*