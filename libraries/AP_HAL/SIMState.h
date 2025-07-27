/**
 * @file SIMState.h
 * @brief Software-In-The-Loop (SITL) simulation state management for ArduPilot
 *
 * This file contains the AP_HAL::SIMState class which provides the primary interface
 * for SITL simulation in ArduPilot, enabling comprehensive testing and development
 * without physical hardware. The simulation system emulates sensors, actuators,
 * and vehicle dynamics to create a realistic flight environment.
 *
 * @note This file is only compiled when AP_SIM_ENABLED is defined
 * @warning SITL-only compilation - not available on real hardware
 */

#pragma once

#include <SITL/SITL.h>

#if AP_SIM_ENABLED

#include <AP_HAL/AP_HAL.h>

#include <SITL/SITL_Input.h>
#include <SITL/SIM_SoloGimbal.h>
#include <SITL/SIM_ADSB.h>
#include <SITL/SIM_Vicon.h>
#include <SITL/SIM_RF_Benewake_TF02.h>
#include <SITL/SIM_RF_Benewake_TF03.h>
#include <SITL/SIM_RF_Benewake_TFmini.h>
#include <SITL/SIM_RF_NoopLoop.h>
#include <SITL/SIM_RF_TeraRanger_Serial.h>
#include <SITL/SIM_RF_LightWareSerial.h>
#include <SITL/SIM_RF_LightWareSerialBinary.h>
#include <SITL/SIM_RF_Lanbao.h>
#include <SITL/SIM_RF_BLping.h>
#include <SITL/SIM_RF_LeddarOne.h>
#include <SITL/SIM_RF_RDS02UF.h>
#include <SITL/SIM_RF_USD1_v0.h>
#include <SITL/SIM_RF_USD1_v1.h>
#include <SITL/SIM_RF_MaxsonarSerialLV.h>
#include <SITL/SIM_RF_Wasp.h>
#include <SITL/SIM_RF_NMEA.h>
#include <SITL/SIM_RF_MAVLink.h>
#include <SITL/SIM_RF_GYUS42v2.h>
#include <SITL/SIM_VectorNav.h>
#include <SITL/SIM_MicroStrain.h>
#include <SITL/SIM_InertialLabs.h>
#include <SITL/SIM_AIS.h>
#include <SITL/SIM_GPS.h>

#include <SITL/SIM_EFI_Hirth.h>

#include <SITL/SIM_Frsky_D.h>
#include <SITL/SIM_CRSF.h>
#include <SITL/SIM_PS_RPLidarA2.h>
#include <SITL/SIM_PS_TeraRangerTower.h>
#include <SITL/SIM_PS_LightWare_SF45B.h>

#include <SITL/SIM_RichenPower.h>
#include <SITL/SIM_Loweheiser.h>
#include <SITL/SIM_FETtecOneWireESC.h>
#include <AP_HAL/utility/Socket_native.h>

#include <AP_HAL/AP_HAL_Namespace.h>

/**
 * @brief Software-In-The-Loop (SITL) simulation state manager
 *
 * The SIMState class provides the central interface for SITL simulation in ArduPilot,
 * managing simulated sensors, actuators, and vehicle dynamics. This class enables
 * comprehensive testing and development without physical hardware by emulating
 * real-world flight conditions and sensor responses.
 *
 * Key capabilities include:
 * - Sensor simulation (GPS, IMU, compass, barometer, rangefinders)
 * - Actuator emulation (motors, servos, ESCs)
 * - External system integration (FlightGear visualization, companion computers)
 * - Physics modeling (aerodynamics, wind, turbulence)
 * - Communication protocol simulation (MAVLink, RC, telemetry)
 *
 * @note Simulation accuracy depends on model fidelity and update rates
 * @warning Only available when compiled with AP_SIM_ENABLED flag
 */
class AP_HAL::SIMState {
public:

    /**
     * @brief Simulated analog sensor pin values for ADC emulation
     *
     * These values represent the ADC readings that would be obtained from
     * physical sensors connected to analog pins. The simulation updates
     * these values based on the current vehicle state and environmental
     * conditions to provide realistic sensor feedback.
     *
     * @note Pin assignments match standard ArduPilot ADC configurations
     * @warning Values are simulation-only and do not represent real voltages
     */
    
    /** @brief Simulated sonar/rangefinder reading on pin 0 (0-5V range scaled to 0-1023) */
    uint16_t sonar_pin_value;
    
    /** @brief Simulated airspeed sensor readings on pins 1-2 (differential pressure sensors) */
    uint16_t airspeed_pin_value[2];
    
    /** @brief Primary battery voltage reading on pin 13 (scaled for ADC range) */
    uint16_t voltage_pin_value;
    
    /** @brief Primary battery current reading on pin 12 (current sensor output) */
    uint16_t current_pin_value;
    
    /** @brief Secondary battery voltage reading on pin 15 (dual-battery systems) */
    uint16_t voltage2_pin_value;
    
    /** @brief Secondary battery current reading on pin 14 (dual-battery systems) */
    uint16_t current2_pin_value;

    /**
     * @brief Main SITL simulation update cycle
     *
     * This method performs the core simulation update, advancing the vehicle state
     * by one simulation time step. It coordinates all simulated subsystems including
     * sensors, actuators, physics models, and external interfaces.
     *
     * The update process includes:
     * - Physics model integration (vehicle dynamics, aerodynamics)
     * - Sensor data generation (GPS, IMU, compass, barometer, rangefinders)
     * - Environmental effects (wind, turbulence, magnetic field variations)
     * - Actuator response simulation (motor/servo outputs)
     * - Communication interface updates (MAVLink, RC, telemetry)
     * - External visualization updates (FlightGear, companion computers)
     *
     * @note Called at the main loop rate (typically 400Hz) for real-time simulation
     * @warning Must maintain consistent timing for stable physics simulation
     */
    void update();

#if AP_SIM_GPS_ENABLED
    /**
     * @brief Set primary GPS simulation instance
     *
     * Configures the primary GPS simulator for position and navigation data generation.
     * The GPS simulator provides realistic satellite constellation modeling, signal
     * degradation effects, and accuracy variations based on environmental conditions.
     *
     * @param[in] _gps Pointer to GPS simulation instance to use for primary GPS
     *
     * @note Only available when AP_SIM_GPS_ENABLED is defined
     * @warning GPS simulation accuracy depends on constellation model fidelity
     */
    void set_gps0(SITL::GPS *_gps) { gps[0] = _gps; }
#endif

    /**
     * @brief PWM output values for simulated motor/servo channels
     *
     * Array containing the current PWM output values (in microseconds) for all
     * simulated motor and servo channels. These values represent the control
     * signals that would be sent to physical actuators, used by the physics
     * model to determine vehicle response.
     *
     * Standard PWM ranges:
     * - Motors: 1000-2000 microseconds (ESC control)
     * - Servos: 1000-2000 microseconds (position control)
     * - Digital: 1000 = off, 2000 = on
     *
     * @note Array size matches maximum supported channel count (32)
     * @warning Values outside valid PWM range may cause simulation instability
     */
    uint16_t pwm_output[32];  // was SITL_NUM_CHANNELS

private:
    /**
     * @brief Set default parameter value for SITL configuration
     *
     * Establishes default parameter values specific to SITL operation,
     * ensuring consistent simulation behavior across different test scenarios.
     * This method is called during initialization to configure parameters
     * that may differ from hardware defaults.
     *
     * @param[in] parm Parameter name string to set default value for
     *
     * @note Only affects parameters not already set by user configuration
     * @warning Invalid parameter names are silently ignored
     */
    void _set_param_default(const char *parm);

    /**
     * @brief Initialize SITL simulation environment
     *
     * Performs comprehensive setup of the SITL simulation environment including
     * parameter loading, model initialization, sensor configuration, and external
     * interface setup. This method establishes the simulation's home location
     * and initial conditions.
     *
     * @param[in] home_str Home location string in format "lat,lon,alt,hdg" (degrees,meters)
     *
     * @note Called once during SITL startup before main simulation loop
     * @warning Invalid home location string will use default location
     */
    void _sitl_setup(const char *home_str);

    /**
     * @brief Configure simulation timing and scheduling
     *
     * Sets up the high-resolution timer system used for simulation timing,
     * ensuring consistent update rates and proper synchronization between
     * physics model updates and sensor data generation.
     *
     * @note Critical for maintaining real-time simulation performance
     * @warning Timer configuration affects entire simulation timing accuracy
     */
    void _setup_timer(void);

    /**
     * @brief Initialize analog-to-digital converter simulation
     *
     * Configures the simulated ADC system for realistic sensor value generation,
     * including noise modeling, resolution limits, and conversion timing that
     * matches real hardware characteristics.
     *
     * @note Simulates hardware ADC characteristics (resolution, noise, timing)
     * @warning ADC simulation accuracy affects sensor realism
     */
    void _setup_adc(void);

    /**
     * @brief Calculate and update height above ground level (AGL)
     *
     * Determines the vehicle's height above the local terrain using available
     * terrain databases or simplified ground models. This calculation is essential
     * for realistic rangefinder simulation and ground proximity detection.
     *
     * @note Uses terrain database when available, otherwise assumes flat ground
     * @warning Terrain database accuracy directly affects AGL calculation precision
     */
    void set_height_agl(void);

    /**
     * @brief Configure UNIX signal handlers for simulation control
     *
     * Sets up signal handlers for graceful simulation termination and debugging
     * support, allowing external control of the simulation process through
     * standard UNIX signals.
     *
     * @note Enables Ctrl+C termination and debugging signal support
     * @warning Signal handler configuration is platform-specific
     */
    void _set_signal_handlers(void) const;

    /**
     * @brief Update simulated airspeed sensor readings
     *
     * Generates realistic airspeed sensor data based on current vehicle dynamics,
     * atmospheric conditions, and sensor characteristics. Includes effects of
     * wind, turbulence, and sensor noise for accurate simulation.
     *
     * @param[in] airspeed Current true airspeed in meters per second
     *
     * @note Simulates differential pressure sensor characteristics
     * @warning Airspeed simulation accuracy depends on atmospheric model fidelity
     */
    void _update_airspeed(float airspeed);

    /**
     * @brief Process servo/motor output commands for physics simulation
     *
     * Converts PWM output commands into control inputs for the physics model,
     * handling motor mixing, servo positioning, and actuator dynamics to
     * provide realistic vehicle response characteristics.
     *
     * @param[in,out] input Servo input structure containing PWM values and environmental data
     *
     * @note Handles motor mixing and actuator dynamics simulation
     * @warning Invalid PWM values may cause unstable physics simulation
     */
    void _simulator_servos(struct sitl_input &input);

    /**
     * @brief Perform flight dynamics model integration step
     *
     * Advances the vehicle's flight dynamics model by one time step, integrating
     * forces and moments to update position, velocity, and attitude. This is the
     * core physics simulation update that determines vehicle motion.
     *
     * @note Called at high frequency for stable numerical integration
     * @warning Integration stability depends on time step size and model complexity
     */
    void _fdm_input_step(void);

    /**
     * @brief Process local flight dynamics model inputs
     *
     * Handles flight dynamics model inputs from local sources including
     * simulated sensors, environmental effects, and control surface positions.
     * This method coordinates data flow into the physics simulation.
     *
     * @note Processes all local simulation inputs before physics update
     * @warning Input validation is critical for simulation stability
     */
    void fdm_input_local(void);

    /**
     * @brief Wait for specified simulation time to maintain real-time operation
     *
     * Implements precise timing control to maintain real-time simulation
     * performance, synchronizing the simulation loop with wall-clock time
     * or external timing references.
     *
     * @param[in] wait_time_usec Time to wait in microseconds
     *
     * @note Critical for maintaining consistent simulation timing
     * @warning Excessive wait times may indicate performance issues
     */
    void wait_clock(uint64_t wait_time_usec);

    /**
     * @brief RC input channel values from simulated radio control system
     *
     * Array containing PWM values (in microseconds) for simulated RC input channels.
     * These values represent the pilot's control inputs as they would be received
     * from a physical radio control receiver.
     *
     * @note Standard RC PWM range: 1000-2000 microseconds
     * @warning Channel count limited to 16 for performance reasons
     */
    uint16_t pwm_input[16];  // was SITL_RC_INPUT_CHANNELS

    /**
     * @brief Internal simulation state management variables
     *
     * These members maintain the internal state of the SITL simulation including
     * instance identification, communication ports, process management, and
     * performance tracking.
     */

    /** @brief SITL instance identifier for multi-instance simulation support */
    uint8_t _instance;
    
    /** @brief Base network port number for simulation communication interfaces */
    uint16_t _base_port;
    
    /** @brief Parent process ID for simulation lifecycle management */
    pid_t _parent_pid;
    
    /** @brief Total simulation update cycle count for performance monitoring */
    uint32_t _update_count;

    /**
     * @brief Core SITL simulation parameter and configuration manager
     *
     * Pointer to the main SITL configuration object that manages simulation
     * parameters, environmental conditions, and global simulation settings.
     *
     * @note Central configuration hub for all simulation parameters
     * @warning Null pointer indicates initialization failure
     */
    SITL::SIM *_sitl;

    /** @brief Network port for RC input simulation (UDP) */
    uint16_t _rcin_port;
    
    /** @brief FlightGear visualization output port for external display */
    uint16_t _fg_view_port;
    
    /** @brief IR-LOCK precision landing system simulation port */
    uint16_t _irlock_port;
    
    /** @brief Current battery current consumption in amperes */
    float _current;

    /** @brief Enable RTS/CTS hardware flow control for serial communications */
    bool _use_rtscts;
    
    /** @brief Enable FlightGear external visualization output */
    bool _use_fg_view;
    
    /** @brief FlightGear server IP address for visualization connection */
    const char *_fg_address;

    /**
     * @brief Primary aircraft physics model instance
     *
     * Pointer to the active aircraft dynamics model that simulates vehicle
     * physics, aerodynamics, and environmental interactions. Different vehicle
     * types use specialized model implementations (plane, copter, rover, etc.).
     *
     * @note Model selection determines simulation fidelity and behavior
     * @warning Model must match vehicle type for realistic simulation
     */
    SITL::Aircraft *sitl_model;

#if AP_SIM_SOLOGIMBAL_ENABLED
    /**
     * @brief Simulated Solo gimbal system for camera stabilization
     *
     * Provides realistic gimbal simulation including attitude stabilization,
     * camera pointing control, and mechanical gimbal dynamics. Emulates the
     * 3DR Solo gimbal system for comprehensive testing of camera stabilization
     * and autonomous pointing functionality.
     *
     * @note Only compiled when AP_SIM_SOLOGIMBAL_ENABLED is defined
     * @warning Gimbal simulation requires additional computational resources
     */
    
    /** @brief Enable/disable gimbal simulation during runtime */
    bool enable_gimbal;
    
    /** @brief Solo gimbal simulation instance for camera stabilization */
    SITL::SoloGimbal *gimbal;
#endif

#if AP_SIM_ADSB_ENABLED
    /**
     * @brief Simulated ADS-B (Automatic Dependent Surveillance-Broadcast) transponder
     *
     * Simulates ADS-B transponder functionality for collision avoidance testing,
     * including aircraft identification, position reporting, and traffic conflict
     * detection. Enables comprehensive testing of see-and-avoid algorithms.
     *
     * @note Only available when AP_SIM_ADSB_ENABLED is defined
     * @warning ADS-B simulation includes synthetic traffic generation
     */
    SITL::ADSB *adsb;
#endif  // AP_SIM_ADSB_ENABLED

    /**
     * @brief Simulated Vicon motion capture system
     *
     * Provides high-precision position and attitude data simulation mimicking
     * indoor motion capture systems like Vicon. Used for testing precision
     * flight modes and indoor navigation algorithms with centimeter-level
     * position accuracy.
     *
     * @note Simulates indoor motion capture with high update rates
     * @warning Position accuracy simulation may exceed real system capabilities
     */
    SITL::Vicon *vicon;

    /**
     * @brief Comprehensive rangefinder simulation ecosystem
     *
     * ArduPilot SITL provides extensive rangefinder simulation supporting
     * multiple manufacturer protocols and sensor characteristics. Each
     * simulated rangefinder includes realistic noise modeling, beam patterns,
     * environmental effects, and protocol-specific communication behaviors.
     *
     * Range accuracy simulation includes:
     * - Environmental factors (temperature, humidity, surface reflectivity)
     * - Beam divergence and multipath effects
     * - Noise characteristics and update rates
     * - Protocol-specific limitations and behaviors
     *
     * @note Individual rangefinder instances can be enabled/disabled independently
     * @warning Simulation accuracy varies by sensor type and environmental conditions
     */
    
    /** @brief Benewake TF02 LiDAR rangefinder simulation (I2C/UART, 0.3-22m range) */
    SITL::RF_Benewake_TF02 *benewake_tf02;
    
    /** @brief Benewake TF03 long-range LiDAR simulation (I2C/UART, 0.1-180m range) */
    SITL::RF_Benewake_TF03 *benewake_tf03;
    
    /** @brief Benewake TFmini micro LiDAR simulation (UART, 0.3-12m range) */
    SITL::RF_Benewake_TFmini *benewake_tfmini;
    
    /** @brief NoopLoop TOFSense time-of-flight rangefinder simulation (I2C, 0.05-8m) */
    SITL::RF_Nooploop *nooploop;
    
    /** @brief TeraRanger serial communication rangefinder simulation (I2C/UART) */
    SITL::RF_TeraRanger_Serial *teraranger_serial;

    /** @brief LightWare legacy protocol rangefinder simulation (serial ASCII) */
    SITL::RF_LightWareSerial *lightwareserial;
    
    /** @brief LightWare binary protocol rangefinder simulation (serial binary) */
    SITL::RF_LightWareSerialBinary *lightwareserial_binary;
    
    /** @brief Lanbao PSK-CM8JL65-CC5 rangefinder simulation (UART, 0.17-8m) */
    SITL::RF_Lanbao *lanbao;
    
    /** @brief Blue Robotics Ping sonar simulation (I2C/UART, underwater) */
    SITL::RF_BLping *blping;
    
    /** @brief LeddarOne LiDAR rangefinder simulation (I2C/serial, 0.01-40m) */
    SITL::RF_LeddarOne *leddarone;
    
    /** @brief RDS02UF ultrasonic rangefinder simulation (UART, 0.3-15m) */
    SITL::RF_RDS02UF *rds02uf;
    
    /** @brief USD1 v0 ultrasonic sensor simulation (CAN, 0.3-7.65m) */
    SITL::RF_USD1_v0 *USD1_v0;
    
    /** @brief USD1 v1 ultrasonic sensor simulation (CAN, improved version) */
    SITL::RF_USD1_v1 *USD1_v1;
    
    /** @brief MaxSonar MB1240 ultrasonic rangefinder simulation (serial, 0.3-7.65m) */
    SITL::RF_MaxsonarSerialLV *maxsonarseriallv;
    
    /** @brief Wasp200 LiDAR rangefinder simulation (serial, 0.1-40m) */
    SITL::RF_Wasp *wasp;
    
    /** @brief NMEA depth sounder simulation (serial NMEA protocol) */
    SITL::RF_NMEA *nmea;
    
    /** @brief MAVLink-based rangefinder simulation (MAVLink DISTANCE_SENSOR) */
    SITL::RF_MAVLink *rf_mavlink;
    
    /** @brief GYUS42v2 ultrasonic rangefinder simulation (I2C, 0.02-7m) */
    SITL::RF_GYUS42v2 *gyus42v2;

    /**
     * @brief Simulated FrSky telemetry system (D-series protocol)
     *
     * Emulates FrSky D-series telemetry transmission for RC integration testing,
     * including bidirectional telemetry data exchange, alarm generation, and
     * voice announcement capabilities typical of FrSky radio systems.
     *
     * @note Supports FrSky D-series protocol specifications
     * @warning Telemetry simulation requires compatible RC transmitter simulation
     */
    SITL::Frsky_D *frsky_d;
    // SITL::Frsky_SPort *frsky_sport;  // Future S.PORT implementation
    // SITL::Frsky_SPortPassthrough *frsky_sportpassthrough;  // Future passthrough mode

#if AP_SIM_PS_RPLIDARA2_ENABLED
    /**
     * @brief Simulated RPLidar A2 360-degree laser scanner
     *
     * Comprehensive simulation of the RPLidar A2 scanning LiDAR system,
     * providing 360-degree environmental mapping for obstacle avoidance
     * and SLAM applications. Includes realistic scan patterns, noise
     * characteristics, and environmental interaction effects.
     *
     * @note Only available when AP_SIM_PS_RPLIDARA2_ENABLED is defined
     * @warning High computational overhead due to ray-tracing calculations
     */
    SITL::PS_RPLidarA2 *rplidara2;
#endif

    /**
     * @brief Simulated FETtec OneWire ESC communication system
     *
     * Emulates FETtec OneWire ESC protocol for advanced motor control testing,
     * including bidirectional communication, telemetry feedback, and
     * configuration capabilities specific to FETtec ESC systems.
     *
     * @note Supports FETtec OneWire ESC protocol specifications
     * @warning ESC simulation timing critical for proper motor control
     */
    SITL::FETtecOneWireESC *fetteconewireesc;

#if AP_SIM_PS_LIGHTWARE_SF45B_ENABLED
    /**
     * @brief Simulated LightWare SF45B 360-degree proximity sensor
     *
     * Advanced simulation of the LightWare SF45B scanning proximity sensor,
     * providing 360-degree obstacle detection with configurable scan patterns,
     * detection zones, and environmental interaction modeling.
     *
     * @note Only compiled when AP_SIM_PS_LIGHTWARE_SF45B_ENABLED is defined
     * @warning Proximity simulation accuracy depends on environmental model fidelity
     */
    SITL::PS_LightWare_SF45B *sf45b;
#endif

#if AP_SIM_PS_TERARANGERTOWER_ENABLED
    /**
     * @brief Simulated TeraRanger Tower multi-directional proximity array
     *
     * Simulation of TeraRanger Tower proximity sensing system with multiple
     * directional sensors providing comprehensive obstacle detection coverage.
     * Includes individual sensor modeling and array coordination algorithms.
     *
     * @note Only available when AP_SIM_PS_TERARANGERTOWER_ENABLED is defined
     * @warning Multi-sensor array simulation increases computational complexity
     */
    SITL::PS_TeraRangerTower *terarangertower;
#endif

#if AP_SIM_CRSF_ENABLED
    /**
     * @brief Simulated CRSF (Crossfire) telemetry and RC system
     *
     * Comprehensive simulation of TBS Crossfire telemetry system including
     * long-range RC control, bidirectional telemetry, and advanced configuration
     * capabilities. Enables testing of modern RC systems with extended range
     * and telemetry features.
     *
     * @note Only compiled when AP_SIM_CRSF_ENABLED is defined
     * @warning CRSF simulation requires proper timing for stable operation
     */
    SITL::CRSF *crsf;
#endif

    /**
     * @brief Simulated VectorNav inertial navigation system
     *
     * High-fidelity simulation of VectorNav INS/GPS systems providing
     * precision inertial navigation, GNSS integration, and attitude
     * determination. Includes advanced filtering algorithms and sensor
     * fusion capabilities typical of commercial-grade INS systems.
     *
     * @note Simulates VectorNav VN-100/200/300 series characteristics
     * @warning INS simulation complexity may impact real-time performance
     */
    SITL::VectorNav *vectornav;

    /**
     * @brief Simulated MicroStrain Series 5 inertial measurement unit
     *
     * Comprehensive simulation of MicroStrain 3DM-GX5 series IMU/AHRS/GPS
     * systems including advanced filtering, environmental compensation, and
     * multi-sensor fusion capabilities for high-precision applications.
     *
     * @note Emulates MicroStrain Series 5 protocol and performance characteristics
     * @warning High-rate IMU simulation may require additional computational resources
     */
    SITL::MicroStrain5 *microstrain5;

    /**
     * @brief Simulated MicroStrain Series 7 inertial navigation system
     *
     * Advanced simulation of MicroStrain 3DM-CV7 series INS with integrated
     * GNSS, providing tactical-grade inertial navigation performance with
     * advanced filtering algorithms and environmental adaptation.
     *
     * @note Represents next-generation MicroStrain INS capabilities
     * @warning Series 7 simulation includes advanced filtering algorithms
     */
    SITL::MicroStrain7 *microstrain7;

    /**
     * @brief Simulated InertialLabs INS-U inertial navigation system
     *
     * High-performance simulation of InertialLabs INS-U integrated navigation
     * system combining inertial sensors, GNSS, and advanced Kalman filtering
     * for precision navigation applications.
     *
     * @note Emulates InertialLabs INS-U performance and protocol characteristics
     * @warning Precision INS simulation requires careful timing and noise modeling
     */
    SITL::InertialLabs *inertiallabs;

#if AP_SIM_JSON_MASTER_ENABLED
    /**
     * @brief JSON-based external simulation interface master controller
     *
     * Provides a JSON-based communication interface for external simulation
     * environments (MATLAB/Simulink, Python, etc.) to drive ArduPilot SITL.
     * Enables "ride-along" simulations where external tools provide physics
     * while ArduPilot provides flight control algorithms.
     *
     * @note Only available when AP_SIM_JSON_MASTER_ENABLED is defined
     * @warning JSON communication timing critical for stable simulation
     */
    SITL::JSON_Master ride_along;
#endif  // AP_SIM_JSON_MASTER_ENABLED

#if AP_SIM_AIS_ENABLED
    /**
     * @brief Simulated Automatic Identification System (AIS) for marine applications
     *
     * Comprehensive AIS simulation for marine vehicle testing, including
     * vessel identification, position reporting, and collision avoidance
     * data streams typical of maritime navigation systems.
     *
     * @note Only compiled when AP_SIM_AIS_ENABLED is defined
     * @warning AIS simulation designed primarily for marine vehicle testing
     */
    SITL::AIS *ais;
#endif

    /**
     * @brief Simulated EFI MegaSquirt engine management system
     *
     * Comprehensive simulation of MegaSquirt electronic fuel injection
     * system for testing engine management integration, including fuel
     * flow monitoring, engine parameters, and control interfaces.
     *
     * @note Supports MegaSquirt EFI protocol specifications
     * @warning Engine simulation affects vehicle dynamics and fuel modeling
     */
    SITL::EFI_MegaSquirt *efi_ms;

    /**
     * @brief Simulated EFI Hirth engine management system
     *
     * Detailed simulation of Hirth electronic fuel injection system
     * including engine telemetry, fuel management, and control protocol
     * emulation for comprehensive engine integration testing.
     *
     * @note Emulates Hirth EFI system characteristics and protocols
     * @warning Engine simulation parameters affect flight dynamics modeling
     */
    SITL::EFI_Hirth *efi_hirth;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    /**
     * @brief FlightGear external visualization socket interface
     *
     * Native socket connection for real-time data streaming to FlightGear
     * flight simulator for external 3D visualization. Provides continuous
     * vehicle state updates including position, attitude, and control surface
     * positions for comprehensive visual simulation.
     *
     * Data transmitted includes:
     * - Aircraft position (latitude, longitude, altitude)
     * - Attitude (roll, pitch, yaw)
     * - Control surface positions (elevator, aileron, rudder, throttle)
     * - Landing gear and other animation states
     *
     * @note Only available when compiled for SITL target (HAL_BOARD_SITL)
     * @warning FlightGear connection failure does not affect core simulation
     */
    SocketAPM_native fg_socket{true};
#endif

    /**
     * @brief Default parameter file path for SITL configuration
     *
     * Path to the default parameter file containing SITL-specific parameter
     * values that differ from hardware defaults. This file is loaded during
     * initialization to establish consistent simulation behavior.
     *
     * @note Path defined by HAL_PARAM_DEFAULTS_PATH compile-time constant
     * @warning Invalid path results in using built-in parameter defaults
     */
    const char *defaults_path = HAL_PARAM_DEFAULTS_PATH;

    /**
     * @brief Home location string for simulation initialization
     *
     * String containing the simulation's home location in the format
     * "latitude,longitude,altitude,heading" used to establish the initial
     * vehicle position and reference point for return-to-launch operations.
     *
     * @note Format: "lat,lon,alt,hdg" where alt is meters MSL, hdg is degrees
     * @warning Invalid format will result in default location being used
     */
    const char *_home_str;

    /**
     * @brief Wind effect startup delay in microseconds
     *
     * Configurable delay before wind effects are applied to the simulation,
     * allowing for stable initialization before environmental factors are
     * introduced. This prevents initial transients from affecting early
     * flight phases.
     *
     * @note Delay allows vehicle to stabilize before wind effects begin
     * @warning Zero delay may cause initialization instability in some models
     */
    uint32_t wind_start_delay_micros;

#if AP_SIM_GPS_ENABLED
    /**
     * @brief Simulated GPS receiver instances
     *
     * Array of simulated GPS receivers providing position, velocity, and
     * timing information with realistic satellite constellation modeling,
     * atmospheric effects, and accuracy variations. Supports dual-GPS
     * configurations for redundancy testing.
     *
     * Features simulated:
     * - Satellite constellation and geometry effects
     * - Atmospheric delay and multipath interference
     * - Receiver noise and quantization effects
     * - Dilution of Precision (DOP) calculations
     * - RTK corrections and precision modes
     *
     * @note Array size constrained by number of available parameter sets
     * @warning GPS simulation accuracy depends on constellation model fidelity
     */
    SITL::GPS *gps[2];  // constrained by # of parameter sets
#endif
};

/**
 * @brief SITL Simulation System Summary and Important Considerations
 *
 * The ArduPilot SITL (Software-In-The-Loop) simulation system provides a comprehensive
 * testing environment that emulates the complete autopilot system without requiring
 * physical hardware. This documentation covers the SIMState class which serves as
 * the central coordinator for all simulation activities.
 *
 * @section sitl_build_flags Simulation-Specific Build Flags
 *
 * The SITL system uses several compile-time flags to control feature availability:
 * - AP_SIM_ENABLED: Master flag enabling all SITL functionality
 * - AP_SIM_GPS_ENABLED: Enable GPS simulation subsystem
 * - AP_SIM_SOLOGIMBAL_ENABLED: Enable Solo gimbal simulation
 * - AP_SIM_ADSB_ENABLED: Enable ADS-B transponder simulation
 * - AP_SIM_PS_RPLIDARA2_ENABLED: Enable RPLidar A2 proximity sensor
 * - AP_SIM_CRSF_ENABLED: Enable CRSF telemetry system simulation
 * - AP_SIM_JSON_MASTER_ENABLED: Enable JSON external interface
 * - AP_SIM_AIS_ENABLED: Enable marine AIS system simulation
 *
 * @section sitl_sensor_control Sensor Enable/Disable Options
 *
 * Individual sensors can be enabled or disabled through SITL parameters:
 * - SIM_GPS_DISABLE: Disable GPS simulation
 * - SIM_BARO_DISABLE: Disable barometer simulation
 * - SIM_MAG_DISABLE: Disable magnetometer simulation
 * - SIM_ARSPD_DISABLE: Disable airspeed sensor simulation
 * - SIM_ACC_DISABLE: Disable accelerometer simulation
 * - SIM_GYR_DISABLE: Disable gyroscope simulation
 *
 * @section sitl_timing_considerations Simulation Timing Constraints
 *
 * SITL simulation timing is critical for stability and realism:
 * - Main update loop must maintain consistent timing (typically 400Hz)
 * - Physics integration requires small time steps for numerical stability
 * - Sensor update rates should match real hardware characteristics
 * - Network communication introduces timing jitter that must be handled
 *
 * @section sitl_accuracy_limitations Sensor Accuracy Limitations
 *
 * Simulated sensors provide approximations of real hardware behavior:
 * - Noise models are statistical approximations, not exact replicas
 * - Environmental effects (temperature, vibration) are simplified
 * - Cross-coupling between sensors may not be fully modeled
 * - Aging and drift effects are typically not simulated
 * - Quantization and digital filtering effects may differ from hardware
 *
 * @note SITL simulation provides excellent functional testing but cannot
 *       completely replace hardware validation for production systems
 *
 * @warning This entire subsystem is only available when compiled with
 *          AP_SIM_ENABLED defined and is not present in production firmware
 *
 * @warning Simulation timing accuracy is dependent on host system performance
 *          and may not achieve real-time execution on slower computers
 *
 * @warning Sensor simulation accuracy varies significantly between different
 *          sensor types and environmental conditions - always validate critical
 *          algorithms on real hardware before deployment
 *
 * @see SITL::SIM for main simulation parameter management
 * @see SITL::Aircraft for vehicle physics model implementations
 * @see AP_HAL for hardware abstraction layer interface definitions
 */

#endif // AP_SIM_ENABLED
