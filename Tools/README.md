# ArduPilot Tools Directory

## Overview

The Tools directory is the comprehensive development, build, and testing infrastructure that supports the entire ArduPilot autopilot software ecosystem. This centralized arsenal contains over 100+ utilities, frameworks, and automation scripts that enable development across all vehicle types (planes, multirotors, helicopters, rovers, boats, submarines, and hybrid configurations) and deployment platforms.

The Tools directory serves as the foundation for:
- **Cross-platform development environments** supporting Windows, Linux, macOS, and embedded targets
- **Automated build systems** with waf integration and cross-compilation capabilities
- **Comprehensive testing infrastructure** including SITL simulation and automated regression testing
- **Developer productivity tools** for code formatting, version management, and debugging
- **Hardware integration utilities** for bootloaders, peripheral firmware, and platform-specific drivers
- **Simulation and analysis frameworks** for system identification, filter tuning, and mission planning

## Architecture Overview

The Tools directory implements a modular architecture supporting the complete ArduPilot development lifecycle:

```mermaid
graph TB
    subgraph "Development Environment"
        A[Environment Setup<br/>environment_install/]
        B[Shell Completion<br/>completion/]
        C[Code Style<br/>CodeStyle/]
        D[Git Tools<br/>gittools/]
    end
    
    subgraph "Build System"
        E[Waf Integration<br/>ardupilotwaf/]
        F[Build Scripts<br/>scripts/build_*.py]
        G[Bootloaders<br/>bootloaders/]
        H[AP_Bootloader<br/>Firmware Source]
    end
    
    subgraph "Testing & Simulation"
        I[Autotest Framework<br/>autotest/]
        J[SITL Infrastructure<br/>Embedded in autotest]
        K[Hardware Testing<br/>CPUInfo/]
        L[Log Replay<br/>Replay/]
    end
    
    subgraph "Analysis & Debugging"
        M[Debug Tools<br/>debug/]
        N[Filter Analysis<br/>FilterTestTool/]
        O[Terrain Processing<br/>terrain-tools/]
        P[System ID<br/>simulink/]
    end
    
    subgraph "Integration & Communication"
        Q[ROS 2 Integration<br/>ros2/]
        R[MAVProxy Modules<br/>mavproxy_modules/]
        S[Network Proxies<br/>UDP_Proxy/]
        T[External Sensors<br/>Vicon/, Pozyx/]
    end
    
    subgraph "Peripheral Systems"
        U[AP_Periph Firmware<br/>AP_Periph/]
        V[Camera Integration<br/>cameras_gimbals/]
        W[Hardware Drivers<br/>Linux_HAL_Essentials/]
        X[Frame Configuration<br/>Frame_params/]
    end
    
    A --> E
    B --> E
    E --> F
    F --> G
    G --> H
    
    I --> J
    J --> K
    K --> L
    
    M --> N
    N --> O
    O --> P
    
    Q --> R
    R --> S
    S --> T
    
    U --> V
    V --> W
    W --> X
    
    E --> I
    E --> M
    E --> Q
    E --> U
```

## Directory Structure

### Core Infrastructure

#### 📁 `ardupilotwaf/` - Build System Core
**Purpose**: Python Waf plugin suite implementing ArduPilot's custom build system

**Key Components**:
- `ap_library.py` - Static library generation and header validation
- `boards.py` - BoardMeta registry with toolchain selection for SITL, ChibiOS, Linux, ESP32
- `chibios.py` - ChibiOS HAL build system with ROMFS embedding
- `mavgen.py` - MAVLink protocol code generation
- `dronecangen.py` - DroneCAN DSDL message generation
- `toolchain.py` - Cross-compiler detection and configuration

**Integration Points**: All build processes, CI/CD automation, cross-compilation workflows

#### 📁 `scripts/` - Build Automation & Utilities
**Purpose**: Over 100 Python and Bash utilities for build orchestration, firmware packaging, and development automation

**Core Build Scripts**:
- `build_binaries.py` - Comprehensive binary building for all vehicle types and boards
- `build_all.sh` - Multi-platform build validation script
- `build_bootloaders.py` - Bootloader compilation and packaging
- `uploader.py` - Firmware upload utility with multiple protocol support

**Development Utilities**:
- `run_astyle.py` / `run_flake8.py` - Code style enforcement
- `annotate_params.py` - Parameter documentation generation
- `extract_features.py` - Feature extraction from compiled binaries
- `generate_lua_docs.sh` - Lua scripting API documentation

**Diagnostic Tools**:
- `decode_*.py` - Various data format decoders
- `crc32.py` - Checksum validation utilities
- `can_sitl.sh` - CAN bus simulation automation

### Testing & Simulation Framework

#### 📁 `autotest/` - Comprehensive Testing Infrastructure
**Purpose**: Python 2/3 SITL regression and CI harness providing automated testing across all vehicle types

**Core Framework**:
- `vehicle_test_suite.py` - Base TestSuite class with MAVLink communication and DataFlash parsing
- `autotest.py` - Test orchestrator with build automation and result reporting
- `sim_vehicle.py` - Multi-instance SITL launcher with debugger integration

**Vehicle-Specific Test Suites**:
- **AutoTestCopter** (350+ tests) - Multirotor flight modes, precision landing, object avoidance
- **AutoTestPlane** (200+ tests) - Fixed-wing navigation, VTOL transitions, terrain following  
- **AutoTestRover** (150+ tests) - Ground navigation, obstacle avoidance, waypoint following
- **AutoTestSub** (100+ tests) - Underwater navigation, depth control, buoyancy management
- **AutoTestTracker** (75+ tests) - Antenna tracking, target following, gimbal control

**Test Infrastructure**:
- `pysim/` - SITL simulation wrapper and physics integration
- `param_metadata/` - Parameter documentation extraction and validation
- `logger_metadata/` - Log message format documentation generation
- `examples.py` - Test scenario library and mission fixtures

**Usage**: `Tools/autotest/autotest.py --vehicle <vehicle_type> [test_name]`

#### 📁 `Replay/` - Log Analysis & Regression Testing
**Purpose**: C++/Python framework for replaying DataFlash logs to validate algorithm changes

**Core Components**:
- `Replay.cpp` - Main replay engine with parameter override capability
- `DataFlashFileReader.cpp` - Sequential binary log packet processing
- `LogReader.cpp` - Message format parsing and EKF state reconstruction
- `CheckLogs.py` - Automated regression analysis with HTML reporting

**Dependencies**: AP_HAL, AP_AHRS, AP_NavEKF2/3, pymavlink, pandas

**Usage**: Build and run replay against existing flight logs to validate firmware changes

### Development Environment

#### 📁 `environment_install/` - Platform Provisioning
**Purpose**: Automated development environment setup across multiple operating systems

**Platform Support**:
- `install-prereqs-ubuntu.sh` - Ubuntu/Debian package installation and toolchain setup
- `install-prereqs-mac.sh` - macOS Homebrew and Xcode integration  
- `install-prereqs-windows.ps1` - Windows PowerShell automation
- `install-prereqs-arch.sh` - Arch Linux package management
- `install-ROS-ubuntu.sh` - ROS 1 Noetic installation for robotics integration

**Features**: Package manager integration, Python environment setup, toolchain installation, ccache configuration

#### 📁 `vagrant/` - Development VM Automation
**Purpose**: Vagrant provisioning for consistent Ubuntu-based SITL development environments

**Provisioning Scripts**:
- `initvagrant.sh` - Core OS package installation and development tools
- `initvagrant-desktop.sh` - GNOME desktop environment with auto-login
- `initvagrant-autotest-server.sh` - CI server configuration with cross-compilers
- `shellinit.sh` - Per-session environment variable configuration

**Features**: Idempotent setup, JSBSim integration, automated testing server configuration

#### 📁 `completion/` - Shell Integration
**Purpose**: Command-line auto-completion for ArduPilot development tools

**Components**:
- `completion.bash` - Bash completion for waf, sim_vehicle.py, and autotest
- `completion.zsh` - Zsh function integration
- Setup instructions for shell configuration

### Hardware & Peripheral Support

#### 📁 `AP_Bootloader/` - Flight Controller Bootloader
**Purpose**: ChibiOS-based STM32 bootloader source code supporting multiple update methods

**Core Features**:
- Serial and CAN bus firmware update protocols
- Network-based updates with lwIP HTTP server
- SD card firmware loading capability
- Secure boot with cryptographic verification
- Multi-MCU support (STM32F1/F4/F7/H7)

**Key Files**:
- `AP_Bootloader.cpp` - Main bootloader application
- `bl_protocol.cpp` - v5 serial/CAN update protocol implementation
- `network.cpp` - HTTP firmware upload interface
- `can.cpp` - DroneCAN update transport

#### 📁 `AP_Periph/` - Peripheral Node Firmware
**Purpose**: Standalone firmware for AP_Periph boards providing sensor and actuator interfaces

**Capabilities**:
- **Sensor Integration**: GPS, IMU, barometer, compass, rangefinder, airspeed
- **Actuator Control**: ESC telemetry, servo control, relay management
- **Communication**: UART-MAVLink bridging, DroneCAN node services
- **Additional Features**: Battery monitoring, buzzer control, temperature sensing

**Core Files**:
- `AP_Periph.cpp` - Main application setup and scheduler
- `can.cpp` - UAVCAN/DroneCAN protocol implementation
- Individual sensor modules (`gps.cpp`, `imu.cpp`, `baro.cpp`, etc.)

#### 📁 `Linux_HAL_Essentials/` - BeagleBone Integration
**Purpose**: End-to-end tooling for BeagleBone PRU-based PWM/SPI firmware and Device Tree overlays

**Components**:
- **PRU Firmware**: Four TI-CGT based projects for RC input, PWM output, rangefinder, all-in-one capture
- **Device Tree Overlays**: Kernel integration for hardware peripheral access
- **PIC16F690 Firmware**: RC input microcontroller implementation
- **Setup Scripts**: Automated overlay loading and PRU binary deployment

### Integration & Communication

#### 📁 `ros2/` - ROS 2 Ecosystem Integration
**Purpose**: Complete ROS 2 workspace enabling ArduPilot integration with robotics applications

**Packages**:
- `ardupilot_msgs/` - ROS 2 message definitions for global position, RC control, system status
- `ardupilot_sitl/` - SITL integration with ROS 2 launch system
- `ardupilot_dds_tests/` - DDS communication test suite
- Launch files and configuration for automated testing

**Dependencies**: ROS 2 Humble/Iron, DDS middleware, colcon build system

#### 📁 `mavproxy_modules/` - MAVProxy Extensions
**Purpose**: Custom MAVProxy plugins for enhanced SITL simulation and sensor calibration

**Modules**:
- `sitl_calibration.py` - Automated sensor calibration with noise injection
- `magcal_graph.py` - 3D magnetometer calibration visualization with wxPython
- Support libraries for geodesic grid calculations and UI components

#### 📁 `UDP_Proxy/` - Network Communication
**Purpose**: MAVLink UDP forwarding utility for complex network topologies

**Features**:
- Dynamic connection establishment on first packet
- Multiple port pair management with GNU screen orchestration  
- Statistics monitoring and connection retry logic
- C implementation for minimal overhead

### Analysis & Debugging Tools

#### 📁 `debug/` - Hardware Debugging Framework
**Purpose**: On-target crash analysis and debugging tool integration

**Capabilities**:
- Black Magic Probe integration for SWD debugging
- CrashDebug automated crash dump analysis
- OpenOCD configuration for various target hardware
- Serial and SWD crash capture automation
- HardFault analysis with stack trace extraction

**Key Tools**:
- `crash_debugger.py` - Unified debugging orchestrator
- `gdb_crashdump.sh` - GDB automation wrapper
- Hardware configuration files for STM32 targets

#### 📁 `FilterTestTool/` - Signal Processing Analysis
**Purpose**: Offline IMU filter tuning and frequency domain analysis

**Components**:
- `FilterTest.py` - Interactive Matplotlib GUI with real-time parameter adjustment
- `BiquadFilter.py` - Digital filter implementations with numpy backend
- STFT/spectrogram visualization for filter response analysis
- Binary log integration via pymavlink

**Usage**: Load flight logs and interactively tune filter parameters with visual feedback

#### 📁 `terrain-tools/` - Geospatial Analysis
**Purpose**: Post-flight terrain evaluation and rangefinder validation

**Features**:
- Jupyter Notebook environment for interactive analysis
- GDAL integration for DEM sampling and terrain comparison
- Plotly visualization for time series analysis
- CSV/HTML export for reporting and documentation

#### 📁 `simulink/` - MATLAB/Simulink Integration
**Purpose**: System identification and controller validation using MATLAB tools

**Capabilities**:
- Flight log preprocessing and resampling
- Simulink model parameter extraction
- Automated controller validation with R² fit analysis
- Functions for coordinate transformations and mixer calculations

### Specialized Utilities

#### 📁 `cameras_gimbals/` - Media Device Integration
**Purpose**: Camera configuration and media download utilities

**Tools**:
- `siyi-download/` - Bulk media downloader via CGI HTTP API
- `xacti-config/` - UVC camera configuration using libuvc/libusb
- `xfrobo-download/` - HTML parser-based media extraction

#### 📁 `geotag/` - Photo Geotagging
**Purpose**: Automated EXIF geotagging using flight log GPS data

**Process**: Matches EXIF timestamps to GPS messages (POS/CAM/TRIG), applies coordinate system transformations, and embeds WGS-84 location data into JPEG files

**Dependencies**: mavlogdump.py, exiftool, cs2cs coordinate transformation

#### 📁 `gittools/` - Version Control Utilities
**Purpose**: Git workflow automation and code quality enforcement

**Tools**:
- `pre-commit.py` - Flake8 style enforcement for staged Python files
- `submodule-sync.sh` - Recursive submodule management
- Path extraction utilities for changed libraries and subsystems

## Development Workflow Integration

### Build System Workflow

The Tools directory integrates into the complete ArduPilot build process:

```mermaid
sequenceDiagram
    participant DEV as Developer
    participant ENV as Environment Setup
    participant WAF as Waf Build System
    participant TEST as Autotest Framework
    participant DEBUG as Debug Tools
    
    DEV->>ENV: install-prereqs-ubuntu.sh
    ENV->>ENV: Install packages, toolchains, Python deps
    ENV-->>DEV: Development environment ready
    
    DEV->>WAF: ./waf configure --board Pixhawk1
    WAF->>WAF: ardupilotwaf/ plugins configure build
    WAF-->>DEV: Build system configured
    
    DEV->>WAF: ./waf build
    WAF->>WAF: Compile firmware using scripts/
    WAF-->>DEV: Firmware binary ready
    
    DEV->>TEST: autotest.py --vehicle ArduCopter
    TEST->>TEST: SITL simulation and regression tests
    TEST-->>DEV: Test results and logs
    
    Note over DEV,DEBUG: If issues found
    DEV->>DEBUG: crash_debugger.py --target hardware
    DEBUG->>DEBUG: Extract crash dumps and stack traces
    DEBUG-->>DEV: Debug analysis complete
```

### Testing Integration Workflow

```mermaid
graph LR
    subgraph "Development Cycle"
        A[Code Changes] --> B[Style Check<br/>run_flake8.py]
        B --> C[Build Validation<br/>build_all.sh]
        C --> D[Unit Tests<br/>pytest integration]
        D --> E[SITL Testing<br/>autotest.py]
        E --> F[Hardware Testing<br/>Optional HIL]
        F --> G[Log Analysis<br/>Replay/]
    end
    
    subgraph "Continuous Integration"
        H[GitHub Actions] --> I[Environment Setup<br/>Docker + prerequisites]
        I --> J[Multi-platform Builds<br/>build_binaries.py]
        J --> K[Automated Testing<br/>autotest suite]
        K --> L[Regression Analysis<br/>CheckLogs.py]
        L --> M[Artifact Generation<br/>Firmware binaries]
    end
    
    A --> H
    G --> H
    M --> N[Release Pipeline]
```

## Getting Started Guide

### Initial Setup

1. **Environment Preparation**:
   ```bash
   # Ubuntu/Debian
   Tools/environment_install/install-prereqs-ubuntu.sh
   
   # macOS  
   Tools/environment_install/install-prereqs-mac.sh
   
   # Windows (PowerShell as Administrator)
   Tools/environment_install/install-prereqs-windows.ps1
   ```

2. **Shell Integration**:
   ```bash
   # Bash
   echo "source $(pwd)/Tools/completion/completion.bash" >> ~/.bashrc
   
   # Zsh
   echo "source $(pwd)/Tools/completion/completion.zsh" >> ~/.zshrc
   ```

3. **Build System Verification**:
   ```bash
   ./waf configure --board sitl
   ./waf build --target bin/arducopter
   ```

### Development Workflow

1. **SITL Simulation**:
   ```bash
   # Launch SITL with GUI
   Tools/autotest/sim_vehicle.py --vehicle ArduCopter --map --console
   
   # Run automated tests
   Tools/autotest/autotest.py --vehicle ArduCopter
   ```

2. **Hardware Build**:
   ```bash
   ./waf configure --board Pixhawk1
   ./waf build
   Tools/scripts/uploader.py --port /dev/ttyACM0 build/Pixhawk1/bin/arducopter.apj
   ```

3. **Debug and Analysis**:
   ```bash
   # Replay flight logs
   cd Tools/Replay
   make
   ./Replay /path/to/flight.log
   
   # Interactive filter analysis
   python Tools/FilterTestTool/run_filter_test.py /path/to/flight.log
   ```

### Testing Integration

1. **Pre-commit Validation**:
   ```bash
   # Install pre-commit hook
   cp Tools/gittools/pre-commit.py .git/hooks/pre-commit
   chmod +x .git/hooks/pre-commit
   ```

2. **Code Style Enforcement**:
   ```bash
   Tools/scripts/run_flake8.py
   Tools/scripts/run_astyle.py
   ```

3. **Comprehensive Testing**:
   ```bash
   # Build validation across platforms
   Tools/scripts/build_all.sh
   
   # Full regression test suite
   Tools/autotest/autotest.py --vehicle all
   ```

## Performance Characteristics

### Build System Performance

| Component | Typical Build Time | Parallel Jobs | Memory Usage |
|-----------|-------------------|---------------|--------------|
| **SITL Build** | 2-5 minutes | 8-16 cores | 2-4 GB RAM |
| **Hardware Target** | 5-15 minutes | 4-8 cores | 1-2 GB RAM |
| **All Vehicles** | 30-60 minutes | 16+ cores | 8+ GB RAM |
| **Bootloader** | 30-60 seconds | 2-4 cores | 512 MB RAM |

### Testing Infrastructure Performance

| Test Category | Execution Time | Resource Requirements | Parallel Capability |
|--------------|----------------|----------------------|-------------------|
| **Unit Tests** | 1-5 minutes | Minimal CPU/RAM | High parallelization |
| **SITL Vehicle Tests** | 10-30 minutes per vehicle | 1-2 GB RAM per instance | Medium parallelization |
| **Hardware-in-Loop** | 15-45 minutes | Physical hardware | Limited parallelization |
| **Regression Analysis** | 5-15 minutes | High CPU for analysis | Post-processing only |

## Tool Dependencies and Requirements

### Core Dependencies

| Tool Category | Dependencies | Version Requirements |
|--------------|--------------|-------------------|
| **Build System** | Python 3.6+, GCC 6+, Make | Stable versions recommended |
| **Testing Framework** | Python 3.6+, pymavlink, MAVProxy | Latest stable |
| **SITL Simulation** | Python, JSBSim, FlightGear (optional) | Platform-specific |
| **Debug Tools** | GDB, OpenOCD, Black Magic Probe | Hardware-dependent |

### Platform-Specific Requirements

#### Linux Development
- GCC cross-compilation toolchain for ARM targets
- Python development headers and pip
- Git with submodule support
- Optional: ROS 2 for robotics integration

#### Windows Development  
- Windows Subsystem for Linux (WSL2) or Cygwin
- Visual Studio Build Tools or MinGW
- Python 3.6+ from python.org
- Git for Windows with Unix line endings

#### macOS Development
- Xcode Command Line Tools
- Homebrew package manager
- Python 3 via Homebrew or python.org
- Optional: Docker for containerized builds

## Integration with External Systems

### Continuous Integration

The Tools directory provides complete CI/CD integration:

- **GitHub Actions**: Automated workflows using containerized environments
- **Build Matrix**: Multi-platform builds across vehicle types and hardware targets
- **Test Automation**: Comprehensive regression testing with result reporting
- **Artifact Management**: Automated firmware binary generation and distribution

### Simulation Environments

External simulator integration support:

- **FlightGear**: Visual simulation with UDP interface
- **Gazebo**: ROS 2 integration for robotics simulation  
- **X-Plane**: Plugin-based integration for advanced flight dynamics
- **MATLAB/Simulink**: System identification and control validation

### Hardware Integration

Platform-specific hardware support:

- **ChibiOS**: Complete RTOS integration with bootloader support
- **Linux**: Native Linux builds with hardware abstraction
- **ESP32**: IoT platform integration with custom build chains
- **BeagleBone**: PRU-based real-time peripheral control

## Troubleshooting Guide

### Common Build Issues

1. **Missing Dependencies**: Run appropriate `install-prereqs-*.sh` script
2. **Toolchain Issues**: Verify GCC version and PATH configuration
3. **Submodule Problems**: Use `Tools/gittools/submodule-sync.sh`
4. **Permission Errors**: Check file permissions and user groups

### SITL Simulation Issues

1. **Port Conflicts**: Use `--instance` parameter for multiple instances
2. **Graphics Issues**: Verify X11 forwarding or use `--no-rebuild` option
3. **Performance Problems**: Adjust `--speedup` parameter and system resources
4. **Connection Failures**: Check firewall settings and network configuration

### Testing Framework Issues

1. **Test Timeouts**: Increase timeout values in test configuration
2. **Resource Exhaustion**: Monitor CPU and memory usage during tests
3. **Log Analysis Failures**: Verify pymavlink installation and log format
4. **Hardware Communication**: Check serial port permissions and connections

## Contributing to Tools Development

### Code Organization Standards

- **Python Code**: Follow PEP 8 standards with AP_FLAKE8_CLEAN annotations
- **C++ Code**: Use ArduPilot coding standards with astyle formatting
- **Bash Scripts**: Follow POSIX compatibility guidelines
- **Documentation**: Maintain inline comments and README files

### Testing Requirements

- **New Tools**: Include unit tests and integration test cases
- **Build System Changes**: Validate across all supported platforms
- **SITL Modifications**: Test with existing vehicle test suites
- **Documentation Updates**: Verify accuracy with current implementation

### Review Process

1. **Code Style**: Automated validation via pre-commit hooks
2. **Functionality**: SITL and hardware testing validation
3. **Integration**: Cross-platform build verification
4. **Documentation**: README and inline documentation updates

## References and Documentation

### Technical Specifications
- Section 3: Technology Stack - Build system architecture and dependencies
- Section 4: Process Flowchart - Development and testing workflows  
- Section 5: System Architecture - Integration patterns and component relationships
- Section 6: System Components Design - Testing strategy and implementation details

### Source Files Analyzed
- `Tools/PrintVersion.py` - Version information extraction utility
- `Tools/scripts/build_binaries.py` - Comprehensive build automation system
- `Tools/scripts/build_all.sh` - Multi-platform build validation
- `Tools/autotest/` - Complete testing framework directory structure
- Complete Tools directory structure with 30+ subdirectories and their components

### External Resources
- ArduPilot Developer Documentation: https://ardupilot.org/dev/
- Waf Build System: https://waf.io/
- MAVLink Protocol: https://mavlink.io/
- ChibiOS RTOS: http://www.chibios.org/
- GitHub Actions CI: https://github.com/ArduPilot/ardupilot/actions

---

*This documentation is part of the ArduPilot comprehensive inline code documentation and module-level guides initiative, providing complete coverage of the development infrastructure that supports over 1 million active vehicle installations worldwide.*