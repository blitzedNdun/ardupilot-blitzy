# ArduPilot Waf Build System

## Overview

The ArduPilot Waf build system is a sophisticated Python-based build orchestration framework that manages cross-platform compilation, board-specific configuration, and deployment processes for the ArduPilot autonomous vehicle control software. This modular system enables building firmware for diverse hardware platforms including ARM Cortex-M microcontrollers, Linux systems, ESP32 SoCs, and simulation environments while maintaining a unified codebase.

**Key Capabilities:**
- **Cross-Platform Compilation**: Native and cross-compilation support for ARM, x86_64, Xtensa, and Hexagon architectures
- **Board Abstraction**: Hardware-agnostic build configuration with board-specific optimizations
- **Library Management**: Automated dependency resolution and modular compilation of 35+ ArduPilot libraries
- **Third-Party Integration**: Seamless integration with CMake, Git submodules, and external development tools
- **Toolchain Flexibility**: Support for GCC, Clang, and platform-specific toolchains
- **Deployment Automation**: Automated firmware packaging, signing, and upload capabilities

## Architecture Overview

The build system comprises 22 specialized Python modules that orchestrate the complete build pipeline from source configuration through firmware deployment:

```mermaid
graph TB
    subgraph "Core Build Framework"
        A[ardupilotwaf.py<br/>Core Extensions]
        B[boards.py<br/>Board Abstraction]
        C[toolchain.py<br/>Compiler Selection]
        D[ap_library.py<br/>Library Management]
    end
    
    subgraph "Platform Support"
        E[chibios.py<br/>STM32/ARM Cortex]
        F[linux.py<br/>Linux Systems]
        G[esp32.py<br/>ESP32/ESP32-S3]
        H[qurt.py<br/>Qualcomm Hexagon]
    end
    
    subgraph "External Integrations"
        I[cmake.py<br/>CMake Integration]
        J[git_submodule.py<br/>Dependency Management]
        K[mavgen.py<br/>MAVLink Generation]
        L[dronecangen.py<br/>DroneCAN Generation]
    end
    
    subgraph "Development Tools"
        M[gtest.py<br/>Unit Testing]
        N[gbenchmark.py<br/>Performance Testing]
        O[vscode_helper.py<br/>IDE Integration]
        P[build_summary.py<br/>Build Analysis]
    end
    
    subgraph "Utilities & Features"
        Q[embed.py<br/>Resource Embedding]
        R[static_linking.py<br/>Link Configuration]
        S[ap_persistent.py<br/>Build Caching]
        T[cxx_checks.py<br/>Feature Detection]
        U[littlefs.py<br/>Filesystem Support]
    end
    
    A --> B
    A --> C
    A --> D
    B --> E
    B --> F
    B --> G
    B --> H
    C --> E
    C --> F
    C --> G
    I --> E
    I --> G
    J --> K
    J --> L
    D --> M
    D --> N
```

## Core Components

### 1. Core Build Framework

#### ardupilotwaf.py - Build System Core
**Purpose**: Central orchestrator providing ArduPilot-specific Waf extensions, custom build commands, and task management.

**Key Features:**
- **Custom Context Management**: `ap_autoconfigure` decorator ensures proper environment loading and variant validation
- **Program Definition**: `ap_program()` method for defining vehicle binaries with automatic feature integration
- **Library Integration**: `ap_stlib()` method for static library creation with dependency management
- **Test Discovery**: Automated unit test and benchmark discovery with Google Test/Benchmark integration
- **Symbol Validation**: ELF symbol checking to prevent C++ exceptions and dynamic allocation in safety-critical code
- **Upload Automation**: BlueOS integration for automated firmware deployment

**Usage Example:**
```python
# Define a vehicle program
bld.ap_program(
    program_groups=['bin'],
    source=['Copter.cpp', 'mode.cpp'],
    use='AP_Vehicle',
    program_name='arducopter'
)

# Define a static library
bld.ap_stlib(
    name='copter',
    ap_vehicle='Copter',
    ap_libraries=['AP_Motors', 'AC_AttitudeControl']
)
```

#### boards.py - Hardware Abstraction Layer
**Purpose**: Board abstraction layer providing hardware-specific configuration and feature enablement.

**Architecture:**
- **Meta-Programming**: `BoardMeta` metaclass automatically registers board classes
- **Inheritance Hierarchy**: Abstract `Board` base class with platform-specific implementations
- **Dynamic Discovery**: Automatic board detection from hardware definition files
- **Feature Management**: Conditional compilation of features based on hardware capabilities

**Board Class Hierarchy:**
```mermaid
classDiagram
    class Board {
        <<abstract>>
        +configure(cfg)
        +configure_env(cfg, env)
        +pre_build(bld)
        +build(bld)
    }
    
    class ChibiOS {
        +toolchain: arm-none-eabi
        +configure_flash_size()
        +setup_optimization()
    }
    
    class Linux {
        +toolchain: native
        +configure_networking()
        +setup_debugging()
    }
    
    class SITL {
        +toolchain: native  
        +configure_simulation()
        +setup_sensors()
    }
    
    class ESP32 {
        +toolchain: xtensa-esp32-elf
        +configure_wifi()
        +setup_idf()
    }
    
    Board <|-- ChibiOS
    Board <|-- Linux
    Board <|-- SITL
    Board <|-- ESP32
```

#### toolchain.py - Compiler Management
**Purpose**: Intelligent toolchain selection and cross-compilation configuration.

**Features:**
- **Automatic Detection**: Discovers and configures GCC/Clang toolchains
- **Cross-Compilation**: Automatic cross-compiler prefix and sysroot configuration
- **Platform Adaptation**: OS-specific toolchain handling (Linux, macOS, Windows, Cygwin)
- **Clang Integration**: Advanced Clang cross-compilation support with GCC toolchain backing

**Toolchain Selection Logic:**
```python
def find_gcc(conf):
    """
    Locates and configures the C compiler based on TOOLCHAIN environment variable.
    
    @param conf: Waf configuration context
    
    For native builds: searches for 'gcc', 'cc'
    For cross-compilation: searches for '<toolchain>-gcc', '<toolchain>-cc'
    """
    names = ['gcc', 'cc']
    if conf.env.TOOLCHAIN != 'native':
        names = ['%s-%s' % (conf.env.TOOLCHAIN, n) for n in names]
    cc = conf.find_program(names, var='CC')
    conf.get_cc_version(cc, gcc=True)
    conf.env.CC_NAME = 'gcc'
```

#### ap_library.py - Library Orchestration
**Purpose**: Manages compilation of ArduPilot's 35+ modular libraries with vehicle-specific filtering.

**Key Concepts:**
- **Vehicle Dependency Filtering**: Automatically detects vehicle-specific code using macro analysis
- **Dual Task Generation**: Creates both common and vehicle-specific object files
- **Header Safety Validation**: Prevents inclusion of vehicle-specific headers in common libraries
- **Compilation Database**: Generates `compile_commands.json` for IDE integration

**Library Processing Pipeline:**
```mermaid
sequenceDiagram
    participant BS as Build System
    participant AL as ap_library
    participant VF as Vehicle Filter
    participant CDB as Compile DB
    
    BS->>AL: ap_library('AP_Motors', 'Copter')
    AL->>AL: Scan source files
    AL->>VF: Check vehicle dependencies
    VF-->>AL: Vehicle-specific sources
    AL->>AL: Create common objects
    AL->>AL: Create vehicle objects
    AL->>CDB: Generate compile commands
    CDB-->>BS: Update compile_commands.json
```

### 2. Platform Support Modules

#### chibios.py - STM32/ARM Cortex Support
**Purpose**: Complete ChibiOS RTOS integration for ARM Cortex-M microcontrollers.

**Build Pipeline:**
1. **Hardware Definition Processing**: Processes `hwdef.dat` files into board-specific headers
2. **RTOS Integration**: Compiles ChibiOS kernel and HAL drivers
3. **Flash Layout Management**: Handles internal/external flash partitioning
4. **Firmware Packaging**: Creates APJ files with CRC validation and optional cryptographic signing
5. **Upload Automation**: Supports USB, serial, and WSL2 upload workflows

**APJ Firmware Format:**
```mermaid
graph LR
    A[ELF Binary] --> B[Binary Extraction]
    B --> C[Flash Splitting]
    C --> D[CRC Calculation]
    D --> E[Signature Generation]
    E --> F[APJ Packaging]
    F --> G[Upload Ready]
    
    subgraph "APJ Structure"
        H[JSON Header]
        I[Binary Data]
        J[CRC32]
        K[Signature]
    end
    
    F --> H
    F --> I
    F --> J
    F --> K
```

#### linux.py - Linux Platform Support
**Purpose**: Native Linux builds with hardware definition generation and dynamic environment management.

**Configuration Process:**
- Generates `hwdef.h` using Linux-specific hardware definition scripts
- Supports environment override via `env.py` pickle files
- Enables board-specific features (CAN, LittleFS, networking)
- Provides subprocess output redirection for clean build logs

#### esp32.py - ESP32/ESP32-S3 Integration
**Purpose**: Espressif ESP32 platform support with ESP-IDF integration.

**CMake Integration:**
- Leverages ESP-IDF's CMake-based build system
- Generates include path lists from ESP-IDF build
- Handles sdkconfig management and regeneration
- Supports OTA firmware updates and UART flashing

### 3. External Integrations

#### cmake.py - CMake Build Integration
**Purpose**: Seamless CMake project integration within Waf builds.

**Features:**
- **Configuration Management**: Handles CMake variable passing and generator selection
- **Build Orchestration**: Manages configure and build phases with proper dependency tracking
- **Output Globbing**: Automatic discovery of CMake build outputs
- **Cross-Platform**: Supports Unix Makefiles, Ninja, and NMake generators

**CMake Integration Pattern:**
```python
# Configure CMake project
cmake_config = bld.cmake(
    name='external_lib',
    cmake_src='external/CMakeLists.txt',
    cmake_vars={
        'CMAKE_BUILD_TYPE': 'Release',
        'BUILD_SHARED_LIBS': 'OFF'
    }
)

# Build specific target
bld.cmake_build(
    cmake_config=cmake_config,
    cmake_target='my_library',
    cmake_output=['lib/libmy_library.a']
)
```

#### git_submodule.py - Dependency Management
**Purpose**: Automated Git submodule initialization and updates with build integration.

**Submodule Workflow:**
```mermaid
graph TB
    A[Submodule Declaration] --> B[Update Check]
    B --> C{Fast-Forward?}
    C -->|Yes| D[Update Submodule]
    C -->|No| E[Warning + Manual Resolution]
    D --> F[Dynamic Source Generation]
    F --> G[Main Build]
    E --> H[Build with Existing]
```

#### mavgen.py & dronecangen.py - Protocol Generation
**Purpose**: Automatic code generation for MAVLink and DroneCAN communication protocols.

**Code Generation Pipeline:**
- **Dependency Scanning**: Analyzes XML includes and dependencies
- **Python Tool Integration**: Leverages pymavlink and dronecan_dsdlc generators
- **Header Management**: Manages generated header caching and incremental builds
- **Cross-Reference Resolution**: Handles protocol interdependencies

## Build Workflow

### 1. Configuration Phase

```mermaid
flowchart TD
    A[waf configure --board=<target>] --> B[Board Detection]
    B --> C[Board.configure()]
    C --> D[Toolchain Setup]
    D --> E[Feature Detection]
    E --> F[Library Scanning]
    F --> G[Submodule Updates]
    G --> H[Hardware Definition]
    H --> I[Environment Serialization]
    
    subgraph "Board Configuration"
        J[Load hwdef.dat]
        K[Process Build Options]
        L[Configure Features]
        M[Setup Toolchain Flags]
    end
    
    C --> J
    J --> K
    K --> L
    L --> M
    M --> D
```

**Configuration Steps:**

1. **Board Selection**: Validates and instantiates the target board class
2. **Toolchain Detection**: Locates and configures compilers and tools
3. **Feature Detection**: Probes for available libraries and capabilities
4. **Environment Setup**: Configures build flags, defines, and paths
5. **Dependency Resolution**: Updates Git submodules and external dependencies
6. **Hardware Definition**: Processes board-specific configuration files

### 2. Build Phase

```mermaid
flowchart TD
    A[waf build] --> B[Submodule Updates]
    B --> C[Dynamic Source Generation]
    C --> D[Library Compilation]
    D --> E[Vehicle Binary Linking]
    E --> F[Post-Link Processing]
    F --> G[Firmware Packaging]
    G --> H[Upload/Deploy]
    
    subgraph "Library Build"
        I[Common Objects]
        J[Vehicle Objects]
        K[Static Libraries]
    end
    
    subgraph "Code Generation"
        L[MAVLink Headers]
        M[DroneCAN Headers]
        N[Hardware Definitions]
    end
    
    D --> I
    I --> J
    J --> K
    C --> L
    C --> M
    C --> N
```

**Build Pipeline:**

1. **Dependency Updates**: Ensures all Git submodules are current
2. **Code Generation**: Creates protocol headers and hardware definitions
3. **Library Compilation**: Builds common and vehicle-specific object files
4. **Binary Linking**: Links final executable with all dependencies
5. **Symbol Validation**: Checks for prohibited symbols (exceptions, dynamic allocation)
6. **Firmware Packaging**: Creates deployment-ready firmware files
7. **Optional Upload**: Deploys firmware to target hardware

### 3. Common Build Scenarios

#### Hardware Target Build
```bash
# Configure for CubePilot Orange
./waf configure --board=CubeOrangePlus

# Build ArduCopter firmware
./waf copter

# Build and upload
./waf copter --upload
```

#### SITL (Software-in-the-Loop) Build
```bash
# Configure for simulation
./waf configure --board=sitl

# Build all vehicles
./waf build

# Build specific vehicle
./waf copter
```

#### Cross-Compilation Example
```bash
# Configure for ARM Linux
./waf configure --board=linux --toolchain=arm-linux-gnueabihf

# Build with custom defines
./waf copter --define="CUSTOM_FEATURE=1"
```

## Integration Guides

### IDE Integration

#### Visual Studio Code
The build system provides automatic VSCode integration:

- **IntelliSense Configuration**: Automatically updates `compile_commands.json`
- **Debug Configuration**: Generates board-specific debug settings
- **OpenOCD Scripts**: Creates hardware-specific debugging configurations

**Automatic Configuration:**
```json
{
    "configurations": [
        {
            "compileCommands": "${workspaceFolder}/build/sitl/compile_commands.json",
            "cppStandard": "c++14"
        }
    ]
}
```

#### CLion/Qt Creator
CMake-based IDEs can import the project using:
```bash
./waf configure --board=sitl
# Import build/sitl/compile_commands.json in IDE
```

### Continuous Integration

#### GitHub Actions Integration
```yaml
name: Build ArduPilot
on: [push, pull_request]
jobs:
  build:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v3
        with:
          submodules: recursive
      - name: Configure
        run: ./waf configure --board=sitl
      - name: Build
        run: ./waf build
      - name: Test
        run: ./waf check
```

#### Docker Integration
```dockerfile
FROM ubuntu:20.04
RUN apt-get update && apt-get install -y \
    python3 python3-pip git \
    gcc-arm-none-eabi
WORKDIR /ardupilot
COPY . .
RUN git submodule update --init --recursive
RUN ./waf configure --board=CubeOrange
RUN ./waf copter
```

### External Tool Integration

#### CMake Projects
```python
# In wscript
def build(bld):
    # Configure external CMake project
    cmake_cfg = bld.cmake(
        name='external_lib',
        cmake_src='external/project',
        cmake_vars={'BUILD_TYPE': 'Release'}
    )
    
    # Build and use the library
    bld.cmake_build(
        cmake_config=cmake_cfg,
        cmake_target='mylib'
    )
```

#### Custom Code Generators
```python
# Register custom generator
@feature('custom_gen')
def process_custom_gen(self):
    task = self.create_task('custom_gen_task')
    task.set_inputs(self.path.ant_glob('*.xml'))
    task.set_outputs(self.path.find_or_declare('generated.h'))
```

## Troubleshooting Guide

### Common Configuration Issues

#### Board Not Found
```bash
$ ./waf configure --board=InvalidBoard
Error: Board 'InvalidBoard' not found
Available boards: sitl, linux, CubeOrange, MatekH743, ...
```
**Solution**: Use `./waf list_boards` to see available boards.

#### Toolchain Detection Failure
```bash
Error: Toolchain arm-none-eabi-gcc not found
```
**Solutions:**
1. Install the toolchain: `sudo apt-get install gcc-arm-none-eabi`
2. Add to PATH: `export PATH=/opt/gcc-arm-none-eabi/bin:$PATH`
3. Use custom toolchain: `./waf configure --toolchain=/path/to/gcc`

#### Submodule Issues
```bash
Error: modules/mavlink not found
```
**Solutions:**
1. Initialize submodules: `git submodule update --init --recursive`
2. Force update: `./waf configure --clean-all-sigs`

### Build Failures

#### Missing Dependencies
```bash
Error: Cannot find libdrm development headers
```
**Solution**: Install development packages:
```bash
# Ubuntu/Debian
sudo apt-get install libdrm-dev

# CentOS/RHEL  
sudo yum install libdrm-devel
```

#### Out of Memory
```bash
Error: Killed (out of memory)
```
**Solutions:**
1. Reduce parallel jobs: `./waf build -j2`
2. Add swap space or use a machine with more RAM
3. Build specific targets: `./waf copter` instead of `./waf build`

#### Incremental Build Issues
```bash
Error: Signature mismatch for <file>
```
**Solutions:**
1. Clean build: `./waf clean build`
2. Clean signatures: `./waf clean --clean-all-sigs`
3. Reconfigure: `./waf configure`

### Platform-Specific Issues

#### Windows/WSL2
```bash
Error: USB device not accessible from WSL2
```
**Solution**: The build system automatically detects WSL2 and uses Windows Python for USB operations.

#### macOS
```bash
Error: xcrun error
```
**Solution**: Install Xcode command line tools:
```bash
xcode-select --install
```

#### ESP32 Platform
```bash
Error: IDF_PATH not set
```
**Solutions:**
1. Set environment: `export IDF_PATH=/path/to/esp-idf`
2. Use default: Build system uses `modules/esp_idf` by default

### Performance Optimization

#### Faster Builds
```bash
# Use more CPU cores
./waf build -j$(nproc)

# Build only changed files
./waf build

# Build specific vehicle
./waf copter

# Skip tests
./waf configure --disable-tests
```

#### Disk Space Management
```bash
# Clean build outputs
./waf clean

# Clean everything including signatures
./waf clean --clean-all-sigs

# Remove all build directories
./waf distclean
```

## Advanced Features

### Custom Board Definition

Create a new board by defining a Python class:

```python
# In Tools/ardupilotwaf/boards.py
class CustomBoard(Board):
    name = 'custom'
    toolchain = 'arm-none-eabi'
    
    def configure_env(self, cfg, env):
        super().configure_env(cfg, env)
        env.DEFINES.update(
            CUSTOM_BOARD=1,
            BOARD_FLASH_SIZE=1024*1024
        )
        
    def build(self, bld):
        super().build(bld)
        # Custom build logic
```

### Build Hooks

Add custom build steps:

```python
@feature('custom_feature')
@after_method('process_source')
def custom_processing(self):
    """Custom build step after source processing"""
    task = self.create_task('custom_task')
    task.set_inputs(self.compiled_tasks[0].outputs)
```

### Environment Overrides

Platform-specific overrides via `env.py`:

```python
# build/sitl/env.py
import pickle

env_vars = {
    'CXXFLAGS': ['-O0', '-g3'],  # Debug build
    'DEFINES': {'DEBUG_ENABLED': 1}
}

with open('env.py', 'wb') as f:
    pickle.dump(env_vars, f)
```

## Performance Characteristics

### Build Times (Typical)

| Target | Configuration | Full Build | Incremental |
|--------|---------------|------------|-------------|
| SITL | Debug | 2-3 minutes | 10-30 seconds |
| CubeOrange | Release | 3-5 minutes | 15-45 seconds |
| ESP32 | Release | 4-6 minutes | 20-60 seconds |

### Resource Usage

| Phase | CPU Cores | Memory | Disk I/O |
|-------|-----------|--------|----------|
| Configure | 1 | 100MB | Low |
| Compile | N (parallel) | 2-4GB | High |
| Link | 1 | 500MB | Medium |

### Optimization Tips

1. **Use SSD storage** for build directories
2. **Enable ccache** for faster recompilation
3. **Limit parallel jobs** on memory-constrained systems
4. **Use incremental builds** for development
5. **Clean selectively** to preserve build cache

## Module Reference

### Core Framework
- **ardupilotwaf.py**: Core build extensions and vehicle program definitions
- **boards.py**: Hardware abstraction and board configuration
- **toolchain.py**: Compiler detection and cross-compilation setup
- **ap_library.py**: Library compilation and dependency management

### Platform Support  
- **chibios.py**: STM32/ARM Cortex-M support with ChibiOS RTOS
- **linux.py**: Linux platform builds with hardware abstraction
- **esp32.py**: ESP32/ESP32-S3 support with ESP-IDF integration
- **qurt.py**: Qualcomm Hexagon (QURT) platform support

### External Integrations
- **cmake.py**: CMake project integration within Waf builds
- **git_submodule.py**: Automated Git submodule management
- **mavgen.py**: MAVLink protocol code generation
- **dronecangen.py**: DroneCAN/UAVCAN protocol generation

### Development Tools
- **gtest.py**: Google Test framework integration
- **gbenchmark.py**: Google Benchmark performance testing
- **vscode_helper.py**: Visual Studio Code IDE integration
- **build_summary.py**: Build size analysis and reporting

### Utilities
- **embed.py**: Static resource embedding for ROMFS
- **static_linking.py**: Static linking configuration
- **ap_persistent.py**: Build cache persistence across clean operations
- **cxx_checks.py**: Feature detection and capability probing
- **littlefs.py**: LittleFS embedded filesystem support

## Contributing

### Adding New Boards

1. **Create board definition** in `boards.py`
2. **Add hardware definition** files if needed
3. **Test configuration and build**
4. **Update documentation**

### Adding Build Features

1. **Create feature module** following existing patterns
2. **Register with main build system**
3. **Add configuration options**
4. **Document usage and integration**

### Best Practices

- **Follow existing code patterns** and naming conventions
- **Add comprehensive error handling** and user feedback
- **Document all public interfaces** with docstrings
- **Test across multiple platforms** and configurations
- **Maintain backward compatibility** when possible

---

*This documentation provides comprehensive coverage of the ArduPilot Waf build system architecture. For specific implementation details, refer to the individual module source files and their inline documentation.*