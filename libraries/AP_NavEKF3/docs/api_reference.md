# AP_NavEKF3 API Reference

## Overview

The AP_NavEKF3 (Navigation Extended Kalman Filter 3) library provides advanced sensor fusion and navigation state estimation for ArduPilot autonomous vehicles. This 24-state Extended Kalman Filter combines inertial sensors, GPS, magnetometer, barometer, optical flow, and other navigation sensors to provide accurate position, velocity, and attitude estimates essential for autonomous flight control.

NavEKF3 represents the third generation of ArduPilot's navigation filter, incorporating lessons learned from EKF2 while adding support for multiple sensor sources, improved robustness, and enhanced integration with companion computers through external navigation data fusion.

## Class Architecture

```mermaid
classDiagram
    class NavEKF3 {
        +InitialiseFilter() bool
        +UpdateFilter() void
        +healthy() bool
        +pre_arm_check() bool
        +getPosNE() bool
        +getVelNED() void
        +getEulerAngles() void
        +writeOptFlowMeas() void
        +writeExtNavData() void
    }
    
    class NavEKF3_core {
        -Internal EKF implementation
        -State prediction and update
        -Sensor measurement processing
    }
    
    NavEKF3 --> NavEKF3_core : manages multiple cores
    NavEKF3 --> AP_Param : parameter management
    NavEKF3 --> AP_DAL : data abstraction layer
```

## Core Lifecycle Methods

### InitialiseFilter()

```cpp
/**
 * @brief Initialize the Extended Kalman Filter for navigation state estimation
 * 
 * @details Initializes all EKF core instances, sets up sensor interfaces, loads
 *          parameters from persistent storage, and prepares the filter for operation.
 *          Must be called once during system startup before any other EKF operations.
 *          The filter will not provide valid state estimates until initialization
 *          is complete and sufficient sensor data has been processed.
 * 
 * @return true if initialization successful, false if critical failure occurred
 * 
 * @note This method allocates memory for EKF cores based on the EK3_IMU_MASK parameter
 * @warning Vehicle must be stationary during initialization for proper IMU bias estimation
 * @see UpdateFilter(), healthy()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.cpp
 */
bool InitialiseFilter(void);
```

### UpdateFilter()

```cpp
/**
 * @brief Update Extended Kalman Filter states with latest sensor measurements
 * 
 * @details Performs the main EKF processing cycle including state prediction,
 *          measurement updates, and covariance propagation. Should be called
 *          at high frequency (typically 400Hz) whenever new IMU data is available.
 *          Processes all available sensor measurements and updates navigation
 *          state estimates accordingly.
 * 
 * @note Called from main vehicle update loop at IMU sample rate
 * @warning Must be called consistently at high frequency for proper filter operation
 * @see InitialiseFilter(), healthy()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.cpp
 */
void UpdateFilter(void);
```

## Health Monitoring and Diagnostics

### healthy()

```cpp
/**
 * @brief Check comprehensive filter health status for flight-critical operations
 * 
 * @details Evaluates multiple health metrics including fault status, innovation
 *          test ratios, initialization completion, and ground-based validation.
 *          Combines all health indicators into a single consolidated status
 *          suitable for flight control system decisions.
 * 
 * @return true if filter is healthy and safe for flight control use, false otherwise
 * 
 * @note Returns false for first second after initialization to allow settling
 * @warning Critical safety function - false return should trigger immediate failsafe
 * @see pre_arm_check(), getFilterFaults(), getFilterStatus()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp:9
 */
bool healthy(void) const;
```

### pre_arm_check()

```cpp
/**
 * @brief Perform comprehensive pre-flight safety validation checks
 * 
 * @details Validates filter readiness for armed flight operations including
 *          position accuracy requirements, velocity innovation bounds, and
 *          sensor health status. Provides detailed failure messages for
 *          ground control station display and pilot awareness.
 * 
 * @param[in]  requires_position  True if horizontal position estimation required for flight mode
 * @param[out] failure_msg       Buffer to receive detailed failure description
 * @param[in]  failure_msg_len   Maximum length of failure message buffer
 * 
 * @return true if all pre-arm checks pass, false if any safety condition fails
 * 
 * @note Maximum velocity innovation threshold: 2.0 m/s for GPS-based positioning
 * @warning Failure indicates unsafe conditions - vehicle should not be armed
 * @see healthy(), getFilterStatus()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp:40
 */
bool pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const;
```

### getFilterFaults()

```cpp
/**
 * @brief Retrieve detailed filter fault status as bitmask for diagnostic analysis
 * 
 * @details Returns comprehensive fault information encoding specific failure
 *          modes encountered during filter operation. Each bit represents
 *          a different fault condition enabling detailed system diagnostics.
 * 
 * @param[out] faults  Bitmask of active fault conditions:
 *                     - Bit 0: Quaternions are NaN (attitude estimation failure)
 *                     - Bit 1: Velocities are NaN (velocity estimation failure)  
 *                     - Bit 2: Badly conditioned X magnetometer fusion
 *                     - Bit 3: Badly conditioned Y magnetometer fusion
 *                     - Bit 4: Badly conditioned Z magnetometer fusion
 *                     - Bit 5: Badly conditioned airspeed fusion
 *                     - Bit 6: Badly conditioned synthetic sideslip fusion
 *                     - Bit 7: Filter is not initialized
 * 
 * @note Zero value indicates no active faults
 * @warning Non-zero faults may indicate sensor failures or vehicle dynamics issues
 * @see healthy(), getFilterStatus(), getInnovations()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:283
 */
void getFilterFaults(uint16_t &faults) const;
```

### getFilterStatus()

```cpp
/**
 * @brief Retrieve comprehensive navigation filter status information
 * 
 * @details Provides detailed status information about filter operation including
 *          sensor usage, aiding modes, initialization state, and solution quality.
 *          Essential for system monitoring and troubleshooting navigation issues.
 * 
 * @param[out] status  Detailed filter status structure containing:
 *                     - flags: Operational mode and sensor usage indicators
 *                     - velocity_variance: Current velocity estimate uncertainty
 *                     - pos_horiz_variance: Horizontal position estimate uncertainty  
 *                     - pos_vert_variance: Vertical position estimate uncertainty
 *                     - compass_variance: Magnetometer measurement variance
 *                     - terrain_alt_variance: Terrain height estimate uncertainty
 * 
 * @note Status provides more detailed information than healthy() for diagnostics
 * @see healthy(), getFilterFaults(), getInnovations()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:288
 */
void getFilterStatus(nav_filter_status &status) const;
```

## Position and Velocity Estimation

### getPosNE()

```cpp
/**
 * @brief Get current North-East position estimate relative to EKF origin
 * 
 * @details Retrieves the latest horizontal position estimate in North-East
 *          coordinates relative to the filter's reference origin. Position
 *          is expressed in the local NED (North-East-Down) coordinate frame
 *          with North positive towards true north and East positive towards
 *          true east.
 * 
 * @param[out] posNE  North-East position vector in meters:
 *                    - posNE.x: North position (positive = north of origin)
 *                    - posNE.y: East position (positive = east of origin)
 * 
 * @return true if position estimate is available and suitable for flight control,
 *         false if estimate unavailable or unreliable
 * 
 * @note Returns best available estimate even when returning false
 * @warning Only use for flight control when return value is true
 * @see getPosD(), getOriginLLH(), setOriginLLH()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:72
 */
bool getPosNE(Vector2p &posNE) const;
```

### getPosD()

```cpp
/**
 * @brief Get current Down position estimate relative to EKF origin
 * 
 * @details Retrieves the latest vertical position estimate in the Down direction
 *          relative to the filter's reference origin. Position is expressed in
 *          the NED coordinate frame where Down is positive below the origin.
 *          Combines barometric and GPS altitude measurements with IMU integration.
 * 
 * @param[out] posD  Down position in meters (positive = below origin altitude)
 * 
 * @return true if position estimate is available and suitable for flight control,
 *         false if estimate unavailable or unreliable
 * 
 * @note Returns best available estimate even when returning false
 * @warning Only use for flight control when return value is true
 * @see getPosNE(), getHAGL(), getLLH()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:77
 */
bool getPosD(postype_t &posD) const;
```

### getVelNED()

```cpp
/**
 * @brief Get current velocity estimate in North-East-Down coordinate frame
 * 
 * @details Retrieves the latest three-dimensional velocity estimate expressed
 *          in the local NED coordinate frame. Velocity combines GPS measurements,
 *          IMU integration, and other aiding sensors for optimal accuracy.
 *          Essential for flight control and navigation algorithms.
 * 
 * @param[out] vel  NED velocity vector in m/s:
 *                  - vel.x: North velocity (positive = moving north)
 *                  - vel.y: East velocity (positive = moving east)  
 *                  - vel.z: Down velocity (positive = descending)
 * 
 * @note Always provides best available velocity estimate
 * @see getPosNE(), getPosD(), getAirSpdVec()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:80
 */
void getVelNED(Vector3f &vel) const;
```

### getPosDownDerivative()

```cpp
/**
 * @brief Get instantaneous rate of vertical position change
 * 
 * @details Returns the current rate of change of vertical position in the down
 *          direction (dPosD/dt). This value may differ from the Z component of
 *          the EKF velocity state as it fluctuates with height errors and
 *          corrections, but remains kinematically consistent with position.
 * 
 * @return Rate of vertical position change in m/s (positive = descending)
 * 
 * @note Provides instantaneous vertical rate including EKF corrections
 * @see getVelNED(), getPosD()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:93
 */
float getPosDownDerivative() const;
```

## Attitude and Orientation

### getEulerAngles()

```cpp
/**
 * @brief Get current vehicle attitude as Euler angles
 * 
 * @details Retrieves the latest attitude estimate expressed as Euler angles
 *          in the standard aerospace sequence (Roll-Pitch-Yaw). Angles are
 *          expressed in the body-to-NED rotation sequence following the
 *          right-hand rule convention.
 * 
 * @param[out] eulers  Euler angle vector in radians:
 *                     - eulers.x: Roll angle (rotation about X body axis)
 *                     - eulers.y: Pitch angle (rotation about Y body axis)
 *                     - eulers.z: Yaw angle (rotation about Z body axis)
 * 
 * @note Roll: positive = right wing down, Pitch: positive = nose up, Yaw: positive = nose right
 * @see getQuaternion(), getRotationBodyToNED()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:165
 */
void getEulerAngles(Vector3f &eulers) const;
```

### getQuaternion()

```cpp
/**
 * @brief Get current vehicle attitude as quaternion
 * 
 * @details Retrieves the latest attitude estimate expressed as a unit quaternion
 *          representing the rotation from NED (navigation) frame to XYZ (body)
 *          frame. Quaternions provide singularity-free attitude representation
 *          ideal for control algorithms and attitude propagation.
 * 
 * @param[out] quat  Unit quaternion representing NED-to-body rotation:
 *                   - quat.q1: Scalar component (w)
 *                   - quat.q2: X vector component (i) 
 *                   - quat.q3: Y vector component (j)
 *                   - quat.q4: Z vector component (k)
 * 
 * @note Quaternion follows Hamilton convention (w,x,y,z)
 * @warning Always check healthy() before using attitude estimates for flight control
 * @see getEulerAngles(), getRotationBodyToNED(), getQuaternionBodyToNED()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:174
 */
void getQuaternion(Quaternion &quat) const;
```

### getRotationBodyToNED()

```cpp
/**
 * @brief Get rotation matrix from body frame to NED navigation frame
 * 
 * @details Retrieves the direction cosine matrix (DCM) representing the
 *          transformation from vehicle body coordinates (XYZ) to the local
 *          North-East-Down navigation frame. Essential for transforming
 *          vectors between coordinate systems.
 * 
 * @param[out] mat  3x3 rotation matrix for body-to-NED transformation:
 *                  - Column 0: Body X-axis direction in NED frame
 *                  - Column 1: Body Y-axis direction in NED frame  
 *                  - Column 2: Body Z-axis direction in NED frame
 * 
 * @note Matrix is orthonormal with determinant = +1
 * @see getEulerAngles(), getQuaternion()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:168
 */
void getRotationBodyToNED(Matrix3f &mat) const;
```

## Sensor Input Methods

### writeOptFlowMeas()

```cpp
/**
 * @brief Input optical flow sensor measurements for velocity estimation
 * 
 * @details Provides optical flow rate measurements to the EKF for horizontal
 *          velocity estimation and position hold capabilities. Flow measurements
 *          are essential for GPS-denied navigation and precision positioning
 *          applications such as landing and indoor flight.
 * 
 * @param[in] rawFlowQuality   Flow measurement quality (0-255, 255 = best quality)
 * @param[in] rawFlowRates     Optical flow rates in rad/sec about sensor X,Y axes
 * @param[in] rawGyroRates     Sensor internal gyro rates in rad/sec about X,Y axes  
 * @param[in] msecFlowMeas     Scheduler time in msec when measurement was received
 * @param[in] posOffset        XYZ sensor position in body frame (meters)
 * @param[in] heightOverride   Fixed sensor height above ground for rovers (0 if unused)
 * 
 * @note Sign convention: RH rotation about axis produces positive flow and gyro rates
 * @warning Requires valid range finder data for height reference except on rovers
 * @see getOptFlowSample(), writeExtNavData()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:198
 */
void writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, float heightOverride);
```

### writeExtNavData()

```cpp
/**
 * @brief Input external navigation system position and orientation data
 * 
 * @details Integrates position and quaternion measurements from external
 *          navigation systems such as motion capture, visual-inertial odometry,
 *          RTK GPS, or other high-precision positioning systems. Enables
 *          centimeter-level positioning accuracy when external nav is available.
 * 
 * @param[in] pos           Position in navigation frame (NED if frameIsNED true) in meters
 * @param[in] quat          Quaternion describing rotation from navigation to body frame
 * @param[in] posErr        1-sigma spherical position uncertainty in meters
 * @param[in] angErr        1-sigma spherical angle uncertainty in radians
 * @param[in] timeStamp_ms  System time when measurement was taken (not received) in msec
 * @param[in] delay_ms      Average measurement delay relative to IMU in msec
 * @param[in] resetTime_ms  System time of last position reset request in msec
 * 
 * @note External nav data has highest priority for position estimation when available
 * @warning Ensure timestamp includes all measurement lag and transmission delays
 * @see writeExtNavVelData(), writeBodyFrameOdom()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:254
 */
void writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms);
```

### writeExtNavVelData()

```cpp
/**
 * @brief Input external navigation system velocity measurements
 * 
 * @details Provides velocity measurements from external navigation systems
 *          to complement position data with high-rate velocity updates.
 *          Improves navigation performance during rapid maneuvers and
 *          provides redundancy for IMU-based velocity estimation.
 * 
 * @param[in] vel           Velocity vector in NED frame in m/s
 * @param[in] err           1-sigma velocity measurement uncertainty in m/s
 * @param[in] timeStamp_ms  System time when measurement was taken in msec
 * @param[in] delay_ms      Average measurement delay relative to IMU in msec
 * 
 * @note Velocity data should be time-synchronized with position data from same source
 * @see writeExtNavData(), getVelNED()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:264
 */
void writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms);
```

### writeBodyFrameOdom()

```cpp
/**
 * @brief Input body-frame odometry measurements from visual or lidar systems
 * 
 * @details Processes linear and angular displacement measurements from visual
 *          odometry, visual-inertial odometry, or lidar-based odometry systems.
 *          Measurements are relative displacements in the vehicle body frame
 *          over a specified time interval.
 * 
 * @param[in] quality       Normalized confidence value from 0 to 100
 * @param[in] delPos        XYZ linear displacement in body frame relative to inertial reference (meters)
 * @param[in] delAng        XYZ angular rotation in body frame relative to inertial reference (radians)
 * @param[in] delTime       Time interval for delPos and delAng measurements (seconds)
 * @param[in] timeStamp_ms  Timestamp of last image used for calculation (msec)
 * @param[in] delay_ms      Average delay of odometry measurements relative to IMU (msec)
 * @param[in] posOffset     XYZ body frame position of camera focal point (meters)
 * 
 * @note Displacement measurements are relative to inertial reference frame
 * @warning Quality < 50 may indicate unreliable odometry data
 * @see writeExtNavData(), writeOptFlowMeas()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:214
 */
void writeBodyFrameOdom(float quality, const Vector3f &delPos, const Vector3f &delAng, float delTime, uint32_t timeStamp_ms, uint16_t delay_ms, const Vector3f &posOffset);
```

### writeWheelOdom()

```cpp
/**
 * @brief Input wheel encoder odometry measurements for ground vehicles
 * 
 * @details Processes wheel encoder measurements for ground vehicle navigation
 *          providing dead-reckoning capability during GPS outages. Assumes
 *          wheel rotation axis is parallel to vehicle body axis and converts
 *          angular measurements to linear displacement using wheel radius.
 * 
 * @param[in] delAng        Measured angular change from previous measurement (radians, positive = forward motion)
 * @param[in] delTime       Time interval for angular measurement (seconds)  
 * @param[in] timeStamp_ms  Time when rotation was last measured (msec)
 * @param[in] posOffset     XYZ body frame position of wheel hub (meters)
 * @param[in] radius        Effective rolling radius of wheel (meters)
 * 
 * @note Should not be called faster than EKF update rate (50Hz or 100Hz)
 * @warning Wheel slip and terrain irregularities affect accuracy
 * @see writeBodyFrameOdom(), writeExtNavVelData()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:226
 */
void writeWheelOdom(float delAng, float delTime, uint32_t timeStamp_ms, const Vector3f &posOffset, float radius);
```

### writeEulerYawAngle()

```cpp
/**
 * @brief Input absolute yaw angle measurement from external compass or GPS
 * 
 * @details Provides absolute yaw angle measurements from external heading
 *          sources such as dual GPS systems, external magnetometers, or
 *          absolute orientation sensors. Helps constrain yaw drift and
 *          improve heading accuracy in magnetically challenging environments.
 * 
 * @param[in] yawAngle      Yaw angle relative to true north in radians (positive = RH rotation about Z body axis)
 * @param[in] yawAngleErr   1-sigma accuracy of yaw measurement in radians
 * @param[in] timeStamp_ms  System time when measurement was taken including all delays (msec)
 * @param[in] type          Euler rotation order: 1 = 312 (ZXY), 2 = 321 (ZYX)
 * 
 * @note Yaw angle follows aviation convention: 0 = north, π/2 = east
 * @warning Timestamp must include all measurement lag and transmission delays
 * @see getEulerAngles(), using_noncompass_for_yaw()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:240
 */
void writeEulerYawAngle(float yawAngle, float yawAngleErr, uint32_t timeStamp_ms, uint8_t type);
```

## Bias Estimation and Sensor Calibration

### getGyroBias()

```cpp
/**
 * @brief Get current gyroscope bias estimates for specified EKF instance
 * 
 * @details Retrieves the estimated gyroscope biases in body frame coordinates
 *          for the specified EKF core instance. Gyro biases are continuously
 *          estimated during flight to compensate for sensor drift and improve
 *          attitude estimation accuracy. Biases are expressed in rad/sec.
 * 
 * @param[in]  instance   EKF core instance number (-1 for primary core)
 * @param[out] gyroBias   Body frame gyro bias vector in rad/sec:
 *                       - gyroBias.x: X-axis (roll) gyro bias
 *                       - gyroBias.y: Y-axis (pitch) gyro bias  
 *                       - gyroBias.z: Z-axis (yaw) gyro bias
 * 
 * @note Positive bias indicates gyro reads higher than actual rotation rate
 * @warning Out of range instance returns data for primary core
 * @see getAccelBias(), resetGyroBias()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:97
 */
void getGyroBias(int8_t instance, Vector3f &gyroBias) const;
```

### getAccelBias()

```cpp
/**
 * @brief Get current accelerometer bias estimates for specified EKF instance
 * 
 * @details Retrieves the estimated accelerometer biases in body frame coordinates
 *          for the specified EKF core instance. Accel biases are continuously
 *          estimated to compensate for sensor offset errors and temperature
 *          effects, improving velocity and position estimation accuracy.
 * 
 * @param[in]  instance    EKF core instance number (-1 for primary core)
 * @param[out] accelBias   Body frame accel bias vector in m/s²:
 *                        - accelBias.x: X-axis accelerometer bias
 *                        - accelBias.y: Y-axis accelerometer bias
 *                        - accelBias.z: Z-axis accelerometer bias
 * 
 * @note Positive bias indicates accelerometer reads higher than actual acceleration
 * @warning Out of range instance returns data for primary core
 * @see getGyroBias(), resetGyroBias()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:101
 */
void getAccelBias(int8_t instance, Vector3f &accelBias) const;
```

### resetGyroBias()

```cpp
/**
 * @brief Reset gyroscope bias estimates to zero for all EKF instances
 * 
 * @details Forces all EKF cores to reset their gyroscope bias estimates to zero.
 *          Used during system initialization, after gyro calibration, or when
 *          bias estimates become unreliable due to extended operation or
 *          temperature changes requiring fresh bias learning.
 * 
 * @note Bias re-learning may take several minutes for full convergence
 * @warning Should only be used when vehicle is stationary or in stable flight
 * @see getGyroBias(), getAccelBias()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:107
 */
void resetGyroBias(void);
```

## Innovation and Variance Monitoring

### getInnovations()

```cpp
/**
 * @brief Get current sensor measurement innovations for filter performance monitoring
 * 
 * @details Retrieves the latest innovation sequences (difference between predicted
 *          and actual sensor measurements) for all major sensor types. Innovations
 *          provide insight into filter performance, sensor health, and potential
 *          measurement problems requiring attention.
 * 
 * @param[out] velInnov   Velocity innovations in m/s (North, East, Down)
 * @param[out] posInnov   Position innovations in meters (North, East, Down)  
 * @param[out] magInnov   Magnetometer innovations in measurement units (X, Y, Z)
 * @param[out] tasInnov   True airspeed innovation in m/s
 * @param[out] yawInnov   Yaw angle innovation in radians
 * 
 * @return true if innovation data is available and valid, false otherwise
 * 
 * @note Large innovations may indicate sensor faults or vehicle dynamics issues
 * @see getVariances(), getFilterFaults()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:177
 */
bool getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const;
```

### getVariances()

```cpp
/**
 * @brief Get innovation test ratios and measurement variances for diagnostic analysis
 * 
 * @details Retrieves normalized innovation test ratios and sensor measurement
 *          variances providing quantitative assessment of filter performance
 *          and sensor quality. Test ratios > 1.0 indicate measurements
 *          inconsistent with filter predictions.
 * 
 * @param[out] velVar    Velocity innovation test ratio (dimensionless)
 * @param[out] posVar    Horizontal position innovation test ratio (dimensionless)
 * @param[out] hgtVar    Height innovation test ratio (dimensionless)
 * @param[out] magVar    Magnetometer innovation test ratios (X, Y, Z axes)
 * @param[out] tasVar    True airspeed innovation test ratio (dimensionless)
 * @param[out] offset    Position measurement offset (North, East) in meters
 * 
 * @return true if variance data is available and valid, false otherwise
 * 
 * @note Test ratios consistently > 1.0 may indicate sensor failure
 * @warning High test ratios should trigger sensor health warnings
 * @see getInnovations(), healthy()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:180
 */
bool getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar, Vector2f &offset) const;
```

## Wind and Airspeed Estimation

### getWind()

```cpp
/**
 * @brief Get current wind velocity estimate in NED coordinate frame
 * 
 * @details Retrieves the estimated wind velocity vector expressed in the local
 *          North-East-Down coordinate frame. Wind estimation is active when
 *          airspeed sensors are available or when using synthetic airspeed
 *          with sufficient air vehicle dynamics for wind observability.
 * 
 * @param[out] wind  Wind velocity vector in m/s:
 *                   - wind.x: North wind component (positive = wind from south)
 *                   - wind.y: East wind component (positive = wind from west)
 *                   - wind.z: Down wind component (positive = downdraft)
 * 
 * @return true if wind state estimation is active and providing valid estimates,
 *         false if wind estimation unavailable
 * 
 * @note Wind estimation requires airspeed measurements or sufficient air vehicle motion
 * @see getAirSpdVec(), writeDefaultAirSpeed()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:123
 */
bool getWind(Vector3f &wind) const;
```

### getAirSpdVec()

```cpp
/**
 * @brief Get estimated true airspeed vector in vehicle body frame
 * 
 * @details Retrieves the estimated airspeed vector relative to the surrounding
 *          air mass expressed in the vehicle body coordinate frame. Combines
 *          airspeed sensor measurements with wind estimates to provide the
 *          three-dimensional airspeed vector essential for fixed-wing control.
 * 
 * @param[out] vel  Airspeed vector in body frame in m/s:
 *                  - vel.x: Forward airspeed (positive = forward through air)
 *                  - vel.y: Lateral airspeed (positive = right through air)
 *                  - vel.z: Vertical airspeed (positive = down through air)
 * 
 * @return true if airspeed estimate is available and reliable, false otherwise
 * 
 * @note Requires airspeed sensor or synthetic airspeed estimation
 * @see getWind(), getAirSpdHealthData()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:84
 */
bool getAirSpdVec(Vector3f &vel) const;
```

### writeDefaultAirSpeed()

```cpp
/**
 * @brief Set default equivalent airspeed and uncertainty for forward flight
 * 
 * @details Configures the default airspeed value and associated uncertainty
 *          to be used when a measured airspeed is required but not available
 *          from physical sensors. Used primarily for fixed-wing vehicles
 *          operating without airspeed sensors in forward flight modes.
 * 
 * @param[in] airspeed     Default equivalent airspeed in m/s
 * @param[in] uncertainty  1-sigma airspeed uncertainty in m/s
 * 
 * @note Default airspeed should represent typical cruise airspeed for vehicle
 * @warning Large uncertainty values may degrade wind estimation performance
 * @see getAirSpdVec(), getWind()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:356
 */
void writeDefaultAirSpeed(float airspeed, float uncertainty);
```

## Geographic Coordinate Methods

### getLLH()

```cpp
/**
 * @brief Get current vehicle position in WGS-84 geographic coordinates
 * 
 * @details Retrieves the latest position estimate expressed as latitude,
 *          longitude, and height in the WGS-84 coordinate system. If a
 *          calculated position is unavailable, returns raw GPS measurement.
 *          Essential for mission planning, geofencing, and navigation display.
 * 
 * @param[out] loc  WGS-84 location containing:
 *                  - lat: Latitude in degrees * 1e7 (positive = north)
 *                  - lng: Longitude in degrees * 1e7 (positive = east)  
 *                  - alt: Altitude above WGS-84 ellipsoid in cm
 * 
 * @return true if position data is available (calculated or raw measurement),
 *         false if no position information available
 * 
 * @note Check getFilterStatus() for data quality before using for flight control
 * @see getOriginLLH(), setOriginLLH(), getPosNE()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:142
 */
bool getLLH(Location &loc) const;
```

### getOriginLLH()

```cpp
/**
 * @brief Get the WGS-84 origin location used for NED coordinate calculations
 * 
 * @details Retrieves the geographic location (latitude, longitude, height)
 *          that serves as the origin for all North-East-Down position
 *          calculations. All NED positions returned by the filter are
 *          relative to this origin location.
 * 
 * @param[out] loc  WGS-84 origin location containing:
 *                  - lat: Origin latitude in degrees * 1e7
 *                  - lng: Origin longitude in degrees * 1e7
 *                  - alt: Origin altitude above WGS-84 ellipsoid in cm
 * 
 * @return true if origin has been set and is valid, false if no origin established
 * 
 * @note Origin is typically set automatically during filter initialization
 * @see setOriginLLH(), getLLH(), getPosNE()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:147
 */
bool getOriginLLH(Location &loc) const;
```

### setOriginLLH()

```cpp
/**
 * @brief Set the WGS-84 origin location for NED coordinate calculations
 * 
 * @details Establishes the geographic reference point for all North-East-Down
 *          position calculations performed by the filter. All subsequent
 *          NED positions will be relative to this origin. Origin can only
 *          be set when the vehicle is disarmed.
 * 
 * @param[in] loc  WGS-84 origin location containing:
 *                 - lat: Desired origin latitude in degrees * 1e7
 *                 - lng: Desired origin longitude in degrees * 1e7
 *                 - alt: Desired origin altitude above WGS-84 ellipsoid in cm
 * 
 * @return true if origin was successfully set, false if request rejected
 * 
 * @note Origin cannot be changed while vehicle is armed (flight mode active)
 * @warning Changing origin invalidates all existing NED position references
 * @see getOriginLLH(), getLLH()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:153
 */
bool setOriginLLH(const Location &loc);
```

### setLatLng()

```cpp
/**
 * @brief Set horizontal position states from WGS-84 location with uncertainty
 * 
 * @details Updates the EKF's North-East position states and their associated
 *          covariances using a supplied WGS-84 location and position uncertainty.
 *          Used for external position updates such as precision landing or
 *          manual position correction. Altitude component is ignored.
 * 
 * @param[in] loc          WGS-84 location for position update (altitude ignored)
 * @param[in] posErr       1-sigma horizontal position uncertainty in meters
 * @param[in] timestamp_ms System timestamp of position measurement in msec
 * 
 * @return true if position update was successful, false if rejected
 * 
 * @note Only horizontal position is updated; altitude remains unchanged
 * @warning Large position errors may cause filter instability
 * @see getLLH(), writeExtNavData()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:158
 */
bool setLatLng(const Location &loc, float posErr, uint32_t timestamp_ms);
```

## Height and Terrain Estimation

### getHAGL()

```cpp
/**
 * @brief Get estimated height above ground level for terrain following
 * 
 * @details Retrieves the current estimate of vehicle height above the
 *          local ground level. Combines range finder measurements, terrain
 *          database information, and barometric altitude to provide accurate
 *          ground clearance information essential for low-altitude operations.
 * 
 * @param[out] HAGL  Height above ground level in meters (positive = above ground)
 * 
 * @return true if ground height estimation is active and providing valid data,
 *         false if ground height estimation unavailable
 * 
 * @note Requires range finder or terrain database for ground reference
 * @see getPosD(), setTerrainHgtStable()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:162
 */
bool getHAGL(float &HAGL) const;
```

### resetHeightDatum()

```cpp
/**
 * @brief Reset barometric height datum to current altitude
 * 
 * @details Resets the barometric altimeter so it reads zero at the current
 *          height, then adjusts the EKF origin height to maintain consistency
 *          between EKF height and origin height. Used for altitude calibration
 *          and to establish local height references.
 * 
 * @return true if height datum reset was performed successfully,
 *         false if no reset performed (e.g., when using range finder for height)
 * 
 * @note EKF height + origin height remains constant after reset
 * @warning Not available when using range finder as primary height source
 * @see getOriginLLH(), getPosD()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:114
 */
bool resetHeightDatum(void);
```

### setTerrainHgtStable()

```cpp
/**
 * @brief Configure terrain stability for range finder height reference
 * 
 * @details Controls whether the terrain underneath the vehicle is considered
 *          stable enough to be used as a height reference in combination with
 *          range finder measurements. Used to prevent range finder operation
 *          over unstable terrain such as tall grass, crops, or moving objects.
 * 
 * @param[in] val  true if terrain is stable for height reference,
 *                 false if terrain is unsuitable for range finder operations
 * 
 * @note Overrides automatic terrain stability detection
 * @see getHAGL(), getHeightControlLimit()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:270
 */
void setTerrainHgtStable(bool val);
```

## Magnetometer and Compass Methods

### getMagNED()

```cpp
/**
 * @brief Get estimated Earth magnetic field in NED navigation frame
 * 
 * @details Retrieves the estimated Earth magnetic field vector expressed
 *          in the local North-East-Down coordinate frame. This represents
 *          the learned magnetic field environment used for magnetometer
 *          calibration and compass heading determination.
 * 
 * @param[out] magNED  Earth magnetic field vector in measurement units / 1000:
 *                     - magNED.x: North magnetic field component
 *                     - magNED.y: East magnetic field component  
 *                     - magNED.z: Down magnetic field component
 * 
 * @note Field strength varies with geographic location (typically 0.25-0.65 Gauss)
 * @see getMagXYZ(), getMagOffsets()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:126
 */
void getMagNED(Vector3f &magNED) const;
```

### getMagXYZ()

```cpp
/**
 * @brief Get estimated body magnetic field in vehicle body frame
 * 
 * @details Retrieves the estimated magnetic field bias vector expressed
 *          in the vehicle body coordinate frame. This represents learned
 *          magnetic distortions from vehicle electronics, motors, and
 *          ferrous materials affecting compass accuracy.
 * 
 * @param[out] magXYZ  Body magnetic field vector in measurement units / 1000:
 *                     - magXYZ.x: X-axis body magnetic field bias
 *                     - magXYZ.y: Y-axis body magnetic field bias
 *                     - magXYZ.z: Z-axis body magnetic field bias
 * 
 * @note Body field biases are learned during flight to improve compass accuracy
 * @see getMagNED(), getMagOffsets()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:129
 */
void getMagXYZ(Vector3f &magXYZ) const;
```

### getMagOffsets()

```cpp
/**
 * @brief Get magnetometer offset estimates for specified compass sensor
 * 
 * @details Retrieves the estimated magnetometer offset corrections for the
 *          specified compass sensor index. Offsets compensate for hard iron
 *          magnetic distortions and sensor bias errors, improving compass
 *          accuracy and heading estimation performance.
 * 
 * @param[in]  mag_idx     Magnetometer sensor index (0, 1, 2...)
 * @param[out] magOffsets  Magnetometer offset vector in measurement units:
 *                        - magOffsets.x: X-axis offset correction
 *                        - magOffsets.y: Y-axis offset correction
 *                        - magOffsets.z: Z-axis offset correction
 * 
 * @return true if magnetometer offsets are valid and available,
 *         false if offsets unavailable or sensor index invalid
 * 
 * @note Offsets are learned during compass calibration and flight operation
 * @see use_compass(), getMagNED()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:136
 */
bool getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const;
```

### use_compass()

```cpp
/**
 * @brief Check if magnetometer compass is being used for yaw estimation
 * 
 * @details Determines whether the EKF is currently using magnetometer
 *          measurements for yaw angle estimation and heading determination.
 *          Public interface allows AHRS system to report compass usage
 *          status to ground control stations and system monitors.
 * 
 * @return true if compass is being used for yaw estimation,
 *         false if compass is disabled or alternative yaw source active
 * 
 * @note May return false in magnetically challenging environments
 * @see using_noncompass_for_yaw(), using_extnav_for_yaw()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:188
 */
bool use_compass(void) const;
```

## Reset and Lane Switching Methods

### getLastYawResetAngle()

```cpp
/**
 * @brief Get yaw angle change from last reset or core selection switch
 * 
 * @details Retrieves the amount of yaw angle change that occurred during
 *          the most recent yaw reset or EKF core selection switch. Used
 *          by attitude controllers to compensate for sudden heading changes
 *          and maintain smooth control during filter resets.
 * 
 * @param[out] yawAngDelta  Yaw angle change in radians (positive = clockwise)
 * 
 * @return System time of last yaw reset in msec, or 0 if no reset has occurred
 * 
 * @note Controllers should account for yaw delta to prevent control discontinuities
 * @see getLastPosNorthEastReset(), requestYawReset()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:300
 */
uint32_t getLastYawResetAngle(float &yawAngDelta);
```

### getLastPosNorthEastReset()

```cpp
/**
 * @brief Get North-East position change from last position reset
 * 
 * @details Retrieves the amount of horizontal position change that occurred
 *          during the most recent position reset or core switch. Used by
 *          position controllers to compensate for sudden position jumps
 *          and maintain smooth navigation during filter resets.
 * 
 * @param[out] posDelta  North-East position change vector in meters:
 *                       - posDelta.x: North position change
 *                       - posDelta.y: East position change
 * 
 * @return System time of last position reset in msec, or 0 if no reset has occurred
 * 
 * @note Position controllers should account for delta to prevent navigation discontinuities
 * @see getLastPosDownReset(), getLastVelNorthEastReset()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:304
 */
uint32_t getLastPosNorthEastReset(Vector2f &posDelta);
```

### getLastPosDownReset()

```cpp
/**
 * @brief Get vertical position change from last height reset
 * 
 * @details Retrieves the amount of vertical position change that occurred
 *          during the most recent height reset or core switch. Used by
 *          altitude controllers to compensate for sudden height jumps
 *          and maintain smooth altitude control during filter resets.
 * 
 * @param[out] posDelta  Vertical position change in meters (positive = down)
 * 
 * @return System time of last height reset in msec, or 0 if no reset has occurred
 * 
 * @note Altitude controllers should account for delta to prevent control discontinuities
 * @see getLastPosNorthEastReset(), resetHeightDatum()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:312
 */
uint32_t getLastPosDownReset(float &posDelta);
```

### checkLaneSwitch()

```cpp
/**
 * @brief Evaluate lane switching to reduce normalized innovations
 * 
 * @details Checks if switching to a different EKF lane (core instance) would
 *          reduce the normalized innovation magnitudes and improve filter
 *          performance. Called when the vehicle code is about to trigger
 *          an EKF failsafe and wants to avoid it by using a better lane.
 * 
 * @note Automatic lane switching helps maintain navigation during sensor failures
 * @warning Only switches lanes if significantly better performance is available
 * @see switchLane(), getPrimaryCoreIndex()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:329
 */
void checkLaneSwitch(void);
```

### switchLane()

```cpp
/**
 * @brief Switch to specified EKF lane for improved performance
 * 
 * @details Forces a switch to the specified EKF core instance, typically
 *          used after checkLaneSwitch() determines a better lane is available.
 *          Lane switching helps maintain navigation performance when the
 *          primary core experiences sensor failures or poor performance.
 * 
 * @param[in] new_lane_index  Index of EKF core to switch to as primary
 * 
 * @note Lane switch causes temporary discontinuities in state estimates
 * @warning Ensure new lane is healthy before switching
 * @see checkLaneSwitch(), getPrimaryCoreIndex()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:332
 */
void switchLane(uint8_t new_lane_index);
```

### requestYawReset()

```cpp
/**
 * @brief Request EKF yaw angle reset to avoid failsafe trigger
 * 
 * @details Requests the EKF to reset its yaw angle estimate, typically
 *          called when the vehicle code is about to trigger an EKF failsafe
 *          due to poor yaw performance and wants to attempt recovery through
 *          yaw reset rather than entering failsafe mode.
 * 
 * @note Yaw reset uses backup yaw sources such as EKF-GSF yaw estimator
 * @warning Causes temporary yaw discontinuity that controllers must handle
 * @see getLastYawResetAngle(), yawAlignmentComplete()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:338
 */
void requestYawReset(void);
```

## Configuration and Parameter Methods

### activeCores()

```cpp
/**
 * @brief Get number of active EKF core instances for logging and monitoring
 * 
 * @details Returns the current number of active EKF core instances based
 *          on the EK3_IMU_MASK parameter configuration. Used by logging
 *          system to determine how many cores to monitor and by ground
 *          control stations to display multi-core EKF status.
 * 
 * @return Number of active EKF cores (typically 1-3)
 * 
 * @note Number of cores determined by available IMUs and configuration parameters
 * @see getPrimaryCoreIndex(), getPrimaryCoreIMUIndex()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:44
 */
uint8_t activeCores(void) const;
```

### getPrimaryCoreIndex()

```cpp
/**
 * @brief Get index of currently selected primary EKF core
 * 
 * @details Returns the index of the EKF core instance currently being used
 *          as the primary source for navigation data. The primary core is
 *          automatically selected based on performance metrics and health
 *          status, or can be manually specified via parameters.
 * 
 * @return Index of primary EKF core (0, 1, 2...), or -1 if no primary selected
 * 
 * @note Primary core selection changes dynamically based on performance
 * @see activeCores(), switchLane(), getPrimaryCoreIMUIndex()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:63
 */
int8_t getPrimaryCoreIndex(void) const;
```

### setPosVelYawSourceSet()

```cpp
/**
 * @brief Set position, velocity and yaw source configuration
 * 
 * @details Configures which sensor source set to use for position, velocity,
 *          and yaw estimation. Allows switching between primary (0), secondary (1),
 *          and tertiary (2) sensor configurations to adapt to different
 *          operational environments and sensor availability.
 * 
 * @param[in] source_set_idx  Source set index: 0=primary, 1=secondary, 2=tertiary
 * 
 * @note Source sets are defined by EK3_SRC parameters for different sensor types
 * @see get_active_source_set(), configuredToUseGPSForPosXY()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:341
 */
void setPosVelYawSourceSet(uint8_t source_set_idx);
```

### get_active_source_set()

```cpp
/**
 * @brief Get currently active sensor source set index
 * 
 * @details Returns the index of the sensor source set currently being used
 *          for position, velocity, and yaw estimation. Source sets allow
 *          the EKF to adapt to different sensor configurations and
 *          operational environments automatically or through manual selection.
 * 
 * @return Active source set index: 0=primary, 1=secondary, 2=tertiary
 * 
 * @see setPosVelYawSourceSet(), configuredToUseGPSForPosXY()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:104
 */
uint8_t get_active_source_set() const;
```

## Logging and Debugging Support

### send_status_report()

```cpp
/**
 * @brief Send comprehensive EKF status report to ground control station
 * 
 * @details Transmits detailed EKF status information via MAVLink including
 *          filter health, innovation test ratios, sensor usage, and performance
 *          metrics. Provides ground control stations with comprehensive
 *          diagnostic information for system monitoring and troubleshooting.
 * 
 * @param[in] link  GCS MAVLink communication link for status transmission
 * 
 * @note Typically called periodically for telemetry or on-demand for diagnostics
 * @see getFilterStatus(), healthy(), Log_Write()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:291
 */
void send_status_report(class GCS_MAVLINK &link) const;
```

### Log_Write()

```cpp
/**
 * @brief Write comprehensive EKF information to onboard data logs
 * 
 * @details Records detailed EKF state information, performance metrics,
 *          innovations, and diagnostic data to the onboard logging system.
 *          Essential for post-flight analysis, performance tuning, and
 *          troubleshooting navigation issues.
 * 
 * @note Logging rate controlled by EK3_LOG_LEVEL parameter setting
 * @see send_status_report(), getFilterStatus()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:344
 */
void Log_Write();
```

## Status and Configuration Queries  

### yawAlignmentComplete()

```cpp
/**
 * @brief Check if yaw angle alignment has completed successfully
 * 
 * @details Indicates whether the EKF has successfully completed its initial
 *          yaw angle alignment process using magnetometer, GPS course, or
 *          other available yaw sources. Yaw alignment is critical for
 *          accurate navigation and must complete before flight operations.
 * 
 * @return true if yaw alignment is complete and reliable,
 *         false if alignment still in progress or failed
 * 
 * @note Yaw alignment typically requires vehicle motion or external yaw source
 * @see healthy(), using_noncompass_for_yaw()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:362
 */
bool yawAlignmentComplete(void) const;
```

### using_noncompass_for_yaw()

```cpp
/**
 * @brief Check if using non-compass yaw source for heading estimation
 * 
 * @details Determines whether the EKF is currently using a non-magnetometer
 *          source for yaw angle estimation such as GPS course, external nav,
 *          or synthetic yaw methods. Useful for understanding heading source
 *          in magnetically challenging environments.
 * 
 * @return true if using non-compass yaw source (GPS, external nav, etc.),
 *         false if using traditional magnetometer compass
 * 
 * @see use_compass(), using_extnav_for_yaw()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:347
 */
bool using_noncompass_for_yaw() const;
```

### using_extnav_for_yaw()

```cpp
/**
 * @brief Check if using external navigation system for yaw estimation
 * 
 * @details Determines whether the EKF is currently using external navigation
 *          data (such as motion capture, visual-inertial odometry, or RTK GPS)
 *          for yaw angle estimation instead of internal compass or GPS course.
 * 
 * @return true if external navigation is providing yaw measurements,
 *         false if using internal yaw sources
 * 
 * @see using_noncompass_for_yaw(), writeExtNavData()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:350
 */
bool using_extnav_for_yaw() const;
```

### configuredToUseGPSForPosXY()

```cpp
/**
 * @brief Check if configured to use GPS for horizontal position estimation
 * 
 * @details Determines whether the current EKF configuration is set to use
 *          GPS measurements for horizontal position estimation based on
 *          source set parameters and sensor availability. Important for
 *          understanding navigation capabilities and requirements.
 * 
 * @return true if GPS is configured as horizontal position source,
 *         false if using alternative position sources
 * 
 * @note Configuration may change dynamically based on sensor availability
 * @see get_active_source_set(), setPosVelYawSourceSet()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:353
 */
bool configuredToUseGPSForPosXY(void) const;
```

### isVibrationAffected()

```cpp
/**
 * @brief Check if state estimates are degraded by vehicle vibration
 * 
 * @details Determines whether excessive vehicle vibration is significantly
 *          affecting the quality of navigation state estimates. High vibration
 *          can degrade IMU measurements and impact filter performance,
 *          requiring vibration isolation or flight parameter adjustments.
 * 
 * @return true if vibration is significantly degrading state estimates,
 *         false if vibration is within acceptable limits
 * 
 * @note High vibration may require mechanical isolation or parameter tuning
 * @warning Excessive vibration can lead to navigation failures
 * @see healthy(), getFilterFaults()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:366
 */
bool isVibrationAffected() const;
```

## Performance and Control Limits

### getEkfControlLimits()

```cpp
/**
 * @brief Get EKF-imposed control limits for optical flow navigation
 * 
 * @details Retrieves the horizontal speed limit and navigation velocity gain
 *          scaling factor imposed by optical flow sensor limitations. These
 *          limits ensure stable navigation when using optical flow as the
 *          primary horizontal velocity source, particularly important for
 *          indoor flight and precision positioning applications.
 * 
 * @param[out] ekfGndSpdLimit     Maximum horizontal ground speed in m/s
 * @param[out] ekfNavVelGainScaler Scale factor for navigation velocity gains
 * 
 * @note Limits prevent optical flow saturation and maintain navigation stability
 * @see getHeightControlLimit(), writeOptFlowMeas()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:118
 */
void getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const;
```

### getHeightControlLimit()

```cpp
/**
 * @brief Get height control limit for optical flow navigation safety
 * 
 * @details Retrieves the maximum height limit that should be observed by
 *          altitude control loops when using optical flow navigation. This
 *          limit ensures the vehicle does not fly too high for the optical
 *          flow sensor to maintain accurate velocity measurements.
 * 
 * @param[out] height  Maximum allowable height above ground in meters
 * 
 * @return true if height limiting is required for safe optical flow operation,
 *         false if no height limiting necessary
 * 
 * @note Critical for preventing optical flow navigation failures at high altitudes
 * @warning Exceeding height limit may cause navigation failures
 * @see getEkfControlLimits(), getHAGL()
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3.h:296
 */
bool getHeightControlLimit(float &height) const;
```

## Safety Warnings and Usage Notes

### Critical Safety Considerations

⚠️ **FLIGHT SAFETY WARNING**: The NavEKF3 system is safety-critical for autonomous vehicle operation. Always verify filter health using `healthy()` and `pre_arm_check()` before flight operations. Failure to do so may result in vehicle loss or unsafe flight conditions.

⚠️ **INITIALIZATION WARNING**: Never attempt flight operations before `InitialiseFilter()` completes successfully and `yawAlignmentComplete()` returns true. Incomplete initialization will result in unreliable navigation estimates.

⚠️ **RESET HANDLING**: Controller systems must properly handle state resets by monitoring methods like `getLastYawResetAngle()` and `getLastPosNorthEastReset()` to prevent control discontinuities during filter resets.

### Parameter Dependencies

The NavEKF3 system relies on numerous parameters defined in the AP_Param system:
- **EK3_ENABLE**: Master enable/disable for EKF3 operation
- **EK3_IMU_MASK**: Bitmask selecting which IMUs to use for EKF cores  
- **EK3_SRC_OPTIONS**: Source selection for position, velocity, and yaw inputs
- **EK3_GPS_TYPE**: GPS receiver selection and configuration
- **EK3_RNG_USE_HGT**: Range finder usage for height estimation

### Performance Considerations

- **Update Rate**: `UpdateFilter()` should be called at IMU sample rate (typically 400Hz) for optimal performance
- **Memory Usage**: Each EKF core requires significant RAM; limit active cores on memory-constrained systems
- **CPU Load**: EKF processing is computationally intensive; monitor system performance on slower processors
- **Sensor Timing**: Proper timestamp handling is critical for multi-sensor fusion accuracy

### Integration Guidelines

1. **Initialization Sequence**: Initialize AP_Param system before calling `InitialiseFilter()`
2. **Health Monitoring**: Continuously monitor `healthy()` status during operation
3. **Reset Handling**: Implement proper reset delta compensation in control loops
4. **Sensor Integration**: Provide accurate timestamps for all sensor measurements
5. **Parameter Validation**: Verify parameter settings match vehicle configuration

## References and Further Reading

- **ArduPilot Documentation**: [NavEKF3 Configuration Guide](https://ardupilot.org/copter/docs/common-apm-navigation-extended-kalman-filter-overview.html)
- **Source Implementation**: `libraries/AP_NavEKF3/` directory in ArduPilot repository
- **Parameter Reference**: Complete EK3_* parameter documentation in ArduPilot parameter lists
- **Tuning Guides**: Vehicle-specific EKF tuning documentation for optimal performance

---

*This API reference is generated from ArduPilot NavEKF3 source code analysis and represents the current implementation. Always verify against the actual source code for the most up-to-date interface definitions.*