# SIMState API Reference

## Overview

The `AP_HAL::SIMState` class provides the core interface for Software-In-The-Loop (SITL) simulation integration within the ArduPilot Hardware Abstraction Layer. This class enables comprehensive vehicle simulation by managing flight dynamics models, sensor emulation, and environment interaction for testing and development purposes across all supported vehicle types.

The SIMState interface abstracts simulation complexities while providing deterministic, real-time compatible simulation capabilities essential for validating autonomous vehicle control algorithms in a safe, controlled environment.

## Architecture

The SIMState system integrates multiple simulation components through a unified interface:

```mermaid
graph TB
    subgraph "SITL Simulation Architecture"
        A[SIMState Core Interface]
        B[Vehicle Dynamics Model]
        C[Sensor Simulation]
        D[Environment Modeling]
        
        subgraph "Vehicle Models"
            E[Multicopter]
            F[Plane]
            G[Rover]
            H[Submarine]
            I[Helicopter]
            J[Blimp]
        end
        
        subgraph "Sensor Simulators"
            K[GPS Simulation]
            L[IMU Simulation]
            M[Rangefinder Array]
            N[Barometer]
            O[Magnetometer]
            P[Optical Flow]
        end
        
        subgraph "Environment Systems"
            Q[Wind Modeling]
            R[Terrain Interaction]
            S[Weather Simulation]
            T[Physics Engine]
        end
    end
    
    A --> B
    A --> C
    A --> D
    
    B --> E
    B --> F
    B --> G
    B --> H
    B --> I
    B --> J
    
    C --> K
    C --> L
    C --> M
    C --> N
    C --> O
    C --> P
    
    D --> Q
    D --> R
    D --> S
    D --> T

    style A fill:#e1f5fe
    style B fill:#f3e5f5
    style C fill:#e8f5e8
    style D fill:#fff3e0
```

## Class Reference

### AP_HAL::SIMState

**Source:** `libraries/AP_HAL/SIMState.h`, `libraries/AP_HAL/SIMState.cpp`

The primary interface for SITL simulation state management and sensor emulation.

#### Public Members

##### Analog Sensor Outputs

```cpp
uint16_t sonar_pin_value;        ///< Simulated sonar rangefinder output (pin 0)
uint16_t airspeed_pin_value[2];  ///< Simulated airspeed sensor outputs (pin 1, dual sensors)
uint16_t voltage_pin_value;      ///< Simulated battery voltage ADC value (pin 13)
uint16_t current_pin_value;      ///< Simulated battery current ADC value (pin 12)
uint16_t voltage2_pin_value;     ///< Simulated secondary battery voltage (pin 15)
uint16_t current2_pin_value;     ///< Simulated secondary battery current (pin 14)
```

These members provide analog sensor simulation values scaled to match actual hardware ADC readings. Values are calculated to simulate realistic sensor behavior including noise and environmental effects.

##### PWM Output Array

```cpp
uint16_t pwm_output[32];  ///< Actuator output values for simulation model input
```

Contains the current PWM output values sent to the simulation model for actuator control. These values drive the vehicle dynamics simulation and represent motor speeds, servo positions, and other actuator commands.

#### Public Methods

##### Core Simulation Interface

```cpp
/**
 * @brief Updates the complete simulation state for one time step
 * 
 * @details This method performs a complete simulation cycle including:
 *          - Vehicle dynamics model update using current actuator inputs
 *          - All sensor simulator updates with current vehicle state
 *          - Environment model progression (wind, terrain, weather)
 *          - Simulation timing synchronization with scheduler
 * 
 * @note This method must be called regularly from the main simulation loop
 *       to maintain real-time simulation performance and state consistency
 * 
 * @warning Irregular calling patterns will result in simulation timing 
 *          discrepancies and potentially unstable vehicle behavior
 */
void update();
```

The primary simulation update method that advances all simulation components by one time step. This includes updating the vehicle dynamics model with current servo inputs, refreshing all sensor simulations with the new vehicle state, and synchronizing simulation timing with the AP_HAL scheduler.

##### GPS Interface Management

```cpp
#if AP_SIM_GPS_ENABLED
/**
 * @brief Sets the primary GPS simulation instance
 * 
 * @param[in] _gps Pointer to GPS simulation object for primary GPS receiver
 * 
 * @details Configures the primary GPS simulation instance used for navigation
 *          state generation. The GPS simulator provides position, velocity,
 *          and timing information consistent with the vehicle dynamics model.
 * 
 * @note GPS simulation includes realistic signal characteristics such as
 *       multipath effects, satellite visibility, and atmospheric delays
 */
void set_gps0(SITL::GPS *_gps) { gps[0] = _gps; }
#endif
```

Configures the primary GPS simulation instance for navigation sensor emulation. The GPS simulator generates realistic GNSS signals including satellite constellation effects, atmospheric delays, and position accuracy variations.

## Sensor Simulation Framework

### Rangefinder Simulation Array

SIMState supports comprehensive rangefinder simulation covering multiple sensor types and communication protocols:

#### Supported Rangefinder Types

| Sensor Type | Communication Protocol | Measurement Range | Update Rate |
|-------------|----------------------|------------------|-------------|
| **Benewake TF02** | Serial UART | 0.3-22m | 100Hz |
| **Benewake TF03** | Serial UART | 0.1-180m | 100Hz |
| **Benewake TFmini** | Serial UART | 0.3-12m | 100Hz |
| **NoopLoop TOFSense** | Serial UART | 0.1-25m | 50Hz |
| **TeraRanger Serial** | Serial UART | 0.2-14m | 600Hz |
| **LightWare Serial** | Serial UART | 0-100m | 200Hz |
| **LightWare Binary** | Serial Binary | 0-100m | 200Hz |
| **Lanbao CM8JL65** | Serial UART | 0.1-8m | 10Hz |
| **Blue Robotics Ping** | Serial UART | 0.5-30m | 20Hz |
| **LeddarOne** | Serial Modbus | 0.1-50m | 40Hz |
| **RDS02UF** | Serial UART | 0.2-8m | 10Hz |
| **USD1 v0/v1** | Serial UART | 0.2-4.5m | 50Hz |
| **MaxSonar Serial** | Serial UART | 0.2-7.65m | 20Hz |
| **Wasp LRF** | Serial UART | 5-1000m | 4Hz |
| **NMEA Protocol** | Serial UART | Variable | Variable |
| **MAVLink Range** | MAVLink Protocol | Variable | Variable |
| **GYUS42v2** | Serial I2C | 0.02-4m | 100Hz |

#### Rangefinder Integration

All rangefinder simulators receive range data from the vehicle dynamics model and generate realistic sensor output including:
- **Environmental Effects**: Range accuracy affected by target material, angle, and ambient conditions
- **Sensor Noise**: Realistic measurement uncertainty and random variations
- **Protocol Compliance**: Exact emulation of actual sensor communication protocols
- **Timing Behavior**: Accurate simulation of sensor update rates and response times

### Advanced Sensor Systems

#### Proximity Sensors

```cpp
#if AP_SIM_PS_RPLIDARA2_ENABLED
SITL::PS_RPLidarA2 *rplidara2;  ///< RPLidar A2 360-degree laser scanner simulation
#endif

#if AP_SIM_PS_LIGHTWARE_SF45B_ENABLED  
SITL::PS_LightWare_SF45B *sf45b;  ///< LightWare SF45B rotating lidar simulation
#endif

#if AP_SIM_PS_TERARANGERTOWER_ENABLED
SITL::PS_TeraRangerTower *terarangertower;  ///< TeraRanger Tower multi-directional sensor
#endif
```

Advanced proximity sensors provide 360-degree obstacle detection and mapping capabilities essential for autonomous navigation and collision avoidance testing.

#### Inertial Navigation Systems

```cpp
SITL::VectorNav *vectornav;        ///< VectorNav INS simulation with GNSS integration
SITL::MicroStrain5 *microstrain5;  ///< MicroStrain Series 5 INS simulation  
SITL::MicroStrain7 *microstrain7;  ///< MicroStrain Series 7 INS simulation
SITL::InertialLabs *inertiallabs;  ///< InertialLabs INS simulation
```

High-precision inertial navigation system simulators provide integrated IMU and GNSS solutions for testing advanced navigation algorithms requiring centimeter-level accuracy.

## Flight Dynamics Integration

### Vehicle Model Support

SIMState automatically selects the appropriate vehicle dynamics model based on the build configuration:

```cpp
// Vehicle model selection based on build type
#if APM_BUILD_TYPE(APM_BUILD_ArduCopter)
#define AP_SIM_FRAME_CLASS MultiCopter
#define AP_SIM_FRAME_STRING "+"

#elif APM_BUILD_TYPE(APM_BUILD_Heli)  
#define AP_SIM_FRAME_CLASS Helicopter
#define AP_SIM_FRAME_STRING "heli"

#elif APM_BUILD_TYPE(APM_BUILD_ArduPlane)
#define AP_SIM_FRAME_CLASS Plane  
#define AP_SIM_FRAME_STRING "plane"

#elif APM_BUILD_TYPE(APM_BUILD_Rover)
#define AP_SIM_FRAME_CLASS SimRover
#define AP_SIM_FRAME_STRING "rover"

#elif APM_BUILD_TYPE(APM_BUILD_ArduSub)
#define AP_SIM_FRAME_CLASS Submarine
#define AP_SIM_FRAME_STRING "sub"

#elif APM_BUILD_TYPE(APM_BUILD_Blimp)
#define AP_SIM_FRAME_CLASS Blimp
#define AP_SIM_FRAME_STRING "blimp"
#endif
```

Each vehicle model implements physics-accurate dynamics including:
- **Aerodynamic/Hydrodynamic Forces**: Realistic force and moment generation
- **Propulsion Modeling**: Motor/engine thrust and torque characteristics  
- **Environmental Interaction**: Wind effects, ground interaction, water dynamics
- **Structural Dynamics**: Mass properties, flexibility, and inertial effects

### Servo Input Processing

```cpp
/**
 * @brief Converts PWM outputs to simulation model actuator inputs
 * 
 * @param[out] input Simulation input structure containing actuator commands
 * 
 * @details Processes the current PWM output values and converts them to 
 *          appropriate actuator commands for the vehicle dynamics model.
 *          Includes wind modeling, battery simulation, and environmental
 *          effects integration.
 * 
 * @note Wind effects are delayed 5 seconds after simulation start to allow
 *       airspeed sensor calibration at zero wind conditions
 */
void _simulator_servos(struct sitl_input &input);
```

Converts ArduPilot PWM output commands into simulation model inputs with realistic actuator response characteristics and environmental effect modeling.

## Height Above Ground Calculation

### Terrain Integration

```cpp
/**
 * @brief Updates height above ground level (AGL) using terrain data
 * 
 * @details Calculates the vehicle's height above the terrain surface using
 *          either AP_Terrain database integration or a flat earth model.
 *          The terrain-aware calculation provides realistic ground clearance
 *          information essential for autonomous landing and terrain following.
 * 
 * @note When AP_Terrain is available and enabled via SITL parameters,
 *       terrain height data is queried for the current vehicle position.
 *       Otherwise, a flat earth model relative to the home altitude is used.
 * 
 * @warning Terrain database queries may fail in areas without coverage,
 *          falling back to flat earth model automatically
 */
void set_height_agl(void);
```

Provides accurate height above ground calculations essential for autonomous landing, terrain following, and obstacle avoidance algorithm testing.

### Implementation Details

The height AGL calculation uses a two-tier approach:

1. **Terrain Database Integration**: When `AP_TERRAIN_AVAILABLE` is enabled and terrain data is available:
   ```cpp
   AP_Terrain *_terrain = AP_Terrain::get_singleton();
   if (_terrain != nullptr && 
       _terrain->height_amsl(location, terrain_height_amsl)) {
       _sitl->state.height_agl = _sitl->state.altitude - terrain_height_amsl;
       return;
   }
   ```

2. **Flat Earth Fallback**: When terrain data is unavailable:
   ```cpp
   // Fall back to flat earth model  
   _sitl->state.height_agl = _sitl->state.altitude - home_alt;
   ```

This approach ensures robust operation across all simulation environments while providing realistic terrain interaction when detailed elevation data is available.

## Simulation Timing and Synchronization

### Scheduler Integration

```cpp
// Update simulation time synchronization
if (_sitl) {
    hal.scheduler->stop_clock(_sitl->state.timestamp_us);
} else {
    hal.scheduler->stop_clock(AP_HAL::micros64()+100);
}
```

SIMState integrates with the AP_HAL scheduler to maintain precise timing synchronization between simulation time and real-time system operation. This ensures:

- **Deterministic Simulation**: Consistent timing relationships between sensor updates and control loop execution
- **Real-time Compatibility**: Simulation runs synchronously with actual flight controller timing
- **Reproducible Results**: Identical initial conditions produce identical simulation outcomes

### Time Step Management

The simulation uses discrete time steps synchronized with the main scheduler:

1. **Model Update**: Vehicle dynamics advanced by one time step using current actuator inputs
2. **Sensor Update**: All sensor simulators updated with new vehicle state
3. **Scheduler Sync**: Simulation time synchronized with scheduler clock
4. **State Propagation**: Updated state made available to control algorithms

## Communication Protocol Integration

### Telemetry System Support

```cpp
SITL::Frsky_D *frsky_d;        ///< FrSky D-series telemetry simulation

#if AP_SIM_CRSF_ENABLED  
SITL::CRSF *crsf;              ///< CRSF telemetry protocol simulation
#endif
```

Comprehensive telemetry protocol simulation enables testing of ground station integration and remote monitoring systems.

### ESC Communication

```cpp
SITL::FETtecOneWireESC *fetteconewireesc;  ///< FETtec OneWire ESC simulation
```

Advanced ESC simulation including bidirectional communication protocols for testing ESC telemetry integration and advanced motor control features.

## Environment Modeling

### Wind System Integration

The simulation includes comprehensive wind modeling with multiple wind types:

```cpp
// Wind type implementations
switch (_sitl->wind_type) {
case SITL::SIM::WIND_TYPE_SQRT:
    if (altitude < _sitl->wind_type_alt) {
        wind_speed *= sqrtf(MAX(altitude / _sitl->wind_type_alt, 0));
    }
    break;

case SITL::SIM::WIND_TYPE_COEF:  
    wind_speed += (altitude - _sitl->wind_type_alt) * _sitl->wind_type_coef;
    break;
}
```

Wind modeling includes:
- **Altitude-Dependent Wind**: Wind speed varies with altitude using configurable profiles
- **Turbulence Effects**: Random wind variations simulating atmospheric turbulence
- **Wind Gradient**: Smooth wind speed transitions preventing EKF instability
- **3D Wind Vectors**: Full three-dimensional wind field including vertical components

### Battery Simulation

```cpp
// Battery voltage/current simulation  
if (_sitl->state.battery_voltage <= 0) {
    // Use default battery modeling
} else {
    // FDM provides voltage and current
    voltage = _sitl->state.battery_voltage;
    _current = _sitl->state.battery_current;
}

// Scale for 3DR power brick simulation
voltage_pin_value = ((voltage / 10.1f) / 5.0f) * 1024;
current_pin_value = ((_current / 17.0f) / 5.0f) * 1024;
```

Realistic battery simulation includes:
- **Voltage/Current Modeling**: Accurate battery discharge characteristics
- **Power Brick Emulation**: Simulation of actual power sensing hardware
- **Multi-Battery Support**: Primary and secondary battery simulation
- **Load-Dependent Behavior**: Battery performance varies with current draw

## Usage Examples

### Basic SITL Integration

```cpp
#include <AP_HAL/SIMState.h>

// Access the global SIMState instance
AP_HAL::SIMState *sim_state = hal.sitl_state();
if (sim_state != nullptr) {
    // Update simulation for current time step
    sim_state->update();
    
    // Access simulated sensor values
    uint16_t sonar_range = sim_state->sonar_pin_value;
    uint16_t battery_voltage = sim_state->voltage_pin_value;
    
    // Set PWM outputs for simulation
    for (uint8_t i = 0; i < 8; i++) {
        sim_state->pwm_output[i] = servo_values[i];
    }
}
```

### GPS Simulation Setup

```cpp
#if AP_SIM_GPS_ENABLED
// Configure GPS simulation
SITL::GPS *gps_sim = new SITL::GPS();
sim_state->set_gps0(gps_sim);
#endif
```

### Terrain-Aware Operations

```cpp
// Enable terrain integration for realistic height AGL
// Set SITL parameter SIM_TERRAIN=1 to enable terrain database usage
// Height AGL automatically calculated in update() method
float height_agl = sitl->state.height_agl;
```

## Safety Considerations

### Simulation Reliability

- **Deterministic Behavior**: Simulation produces consistent results for identical inputs
- **Bounded Operation**: All simulated values remain within realistic sensor ranges  
- **Graceful Degradation**: Simulation continues with reduced fidelity if components fail
- **Resource Management**: Memory and CPU usage remain bounded during extended operation

### Development Guidelines

- **Regular Updates**: Call `update()` method consistently from main simulation loop
- **Timing Sensitivity**: Maintain consistent timing intervals for stable simulation
- **Parameter Validation**: Verify SITL parameters before simulation start
- **Error Handling**: Check for null pointers before accessing simulation components

### Performance Optimization

- **Conditional Compilation**: Unused sensors disabled at compile time to reduce overhead
- **Efficient Updates**: Sensor simulators only update when actively configured
- **Memory Efficiency**: Static allocation patterns minimize runtime memory usage
- **Computational Load**: Simulation complexity scales with enabled sensor count

## Integration with ArduPilot Systems

### EKF Integration

SIMState provides sensor data that integrates seamlessly with ArduPilot's Extended Kalman Filter implementation:
- **IMU Data**: High-rate gyroscope and accelerometer simulation
- **GPS Updates**: Position and velocity data with realistic accuracy characteristics
- **Magnetometer**: Magnetic field simulation including declination and interference
- **Barometer**: Pressure altitude with temperature compensation and noise

### Mission Planning Support

The simulation framework supports comprehensive mission testing:
- **Waypoint Navigation**: Precise position control testing
- **Altitude Commands**: Accurate altitude hold and climb/descent simulation
- **Speed Control**: Realistic airspeed and ground speed behavior
- **Autonomous Modes**: Complete AUTO mode simulation including takeoff and landing

### Failsafe Testing

SIMState enables comprehensive failsafe system validation:
- **GPS Loss**: Configurable GPS signal degradation and loss scenarios
- **Battery Failsafe**: Realistic battery discharge simulation
- **RC Signal Loss**: Transmitter range and interference simulation
- **Sensor Failures**: Individual sensor failure and recovery testing

## Related Documentation

- [HAL Architecture Overview](overview.md) - Hardware abstraction design patterns
- [Scheduler API](Scheduler.md) - Real-time scheduling interface
- [GPS Integration](../integration_guide.md) - GPS sensor integration patterns
- [SITL User Guide](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html) - Complete SITL usage documentation

---

**Source Reference**: Implementation details derived from `libraries/AP_HAL/SIMState.h` and `libraries/AP_HAL/SIMState.cpp`

**Integration Context**: Part of the AP_HAL Hardware Abstraction Layer providing cross-platform simulation capabilities for ArduPilot development and testing workflows.