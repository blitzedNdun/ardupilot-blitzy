# AP_Param Tools Documentation

## Overview

The AP_Param tools directory provides specialized utilities for analyzing, debugging, and managing ArduPilot parameter storage. These tools are essential for developers working with parameter system internals, diagnosing EEPROM storage issues, and performing forensic analysis of parameter data from flight controllers.

### Purpose and Scope

The tools in this directory serve multiple critical functions:

- **Parameter Forensics**: Extract and analyze parameter data from EEPROM dumps
- **Storage Debugging**: Diagnose parameter storage corruption and integrity issues
- **Development Support**: Assist developers in understanding parameter layout and encoding
- **System Recovery**: Enable parameter recovery from damaged or corrupted storage

### Tool Inventory

| Tool | Purpose | Input | Output | Status |
|------|---------|-------|--------|--------|
| **eedump_ap_param** | EEPROM parameter extraction | Binary EEPROM dump | Formatted parameter listing | Active |

## EEPROM Parameter Dump Tool (eedump_ap_param)

### Tool Description

The `eedump_ap_param` utility is a command-line tool that extracts and displays ArduPilot parameter data from binary EEPROM dumps. This tool is invaluable for parameter system debugging, forensic analysis, and understanding the low-level storage format used by AP_Param.

**Source File**: `libraries/AP_Param/tools/eedump_apparam.c`

### Key Features

- **Binary Format Parsing**: Interprets the native AP_Param EEPROM storage format
- **Header Validation**: Verifies EEPROM magic numbers and revision compatibility
- **Multi-Type Support**: Handles all supported parameter types (INT8, INT16, INT32, FLOAT, VECTOR3F, VECTOR6F, MATRIX3F)
- **Structured Output**: Provides formatted parameter listings with type information and raw hex data
- **Error Detection**: Identifies corrupted headers, missing sentinels, and format violations

### EEPROM Storage Format

The tool operates on ArduPilot's standardized EEPROM parameter storage format:

#### Header Structure
```c
struct EEPROM_header {
    uint8_t magic[2];      // Magic bytes: 0x50, 0x41 ('PA')
    uint8_t revision;      // Format revision: 6
    uint8_t spare;         // Reserved for future use
};
```

#### Parameter Entry Structure
```c
struct Param_header {
    uint32_t key_low : 8;       // Lower 8 bits of parameter key
    uint32_t type : 5;          // Parameter type (AP_PARAM_*)
    uint32_t key_high : 1;      // Upper bit of parameter key (9-bit total)
    uint32_t group_element : 18; // Group element identifier
};
```

#### Supported Parameter Types

| Type | Enum Value | Size (bytes) | Description |
|------|------------|--------------|-------------|
| **AP_PARAM_INT8** | 1 | 1 | 8-bit signed integer |
| **AP_PARAM_INT16** | 2 | 2 | 16-bit signed integer |
| **AP_PARAM_INT32** | 3 | 4 | 32-bit signed integer |
| **AP_PARAM_FLOAT** | 4 | 4 | 32-bit floating point |
| **AP_PARAM_VECTOR3F** | 5 | 12 | 3D vector (3 floats) |
| **AP_PARAM_VECTOR6F** | 6 | 24 | 6D vector (6 floats) |
| **AP_PARAM_MATRIX3F** | 7 | 36 | 3x3 matrix (9 floats) |
| **AP_PARAM_GROUP** | 8 | 0 | Parameter group marker |

## Build Instructions

### Prerequisites

The tools require a standard C development environment with:

- **Compiler**: GCC or compatible C compiler
- **Standard Libraries**: stdio.h, stdlib.h, stdint.h
- **Platform**: POSIX-compatible system (Linux, macOS, Windows with MinGW)

### Basic Build

```bash
# Navigate to ArduPilot root directory
cd ardupilot

# Build the EEPROM dump tool
gcc -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c

# Build with debugging symbols (recommended for development)
gcc -g -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c
```

### Advanced Build Options

```bash
# Optimized release build
gcc -O2 -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c

# Static linking for distribution
gcc -static -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c

# Cross-compilation example (for ARM targets)
arm-linux-gnueabihf-gcc -o eedump_ap_param_arm libraries/AP_Param/tools/eedump_apparam.c
```

### Development Environment Setup

For developers working on parameter tools:

```bash
# Create tools build directory
mkdir -p build/tools

# Build all tools with debugging
gcc -g -Wall -Wextra -o build/tools/eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c

# Add to PATH for convenient access
export PATH=$PATH:$(pwd)/build/tools
```

## Usage Guide

### Basic Usage

```bash
# Extract parameters from EEPROM dump
./eedump_ap_param eeprom.bin

# Redirect output to file for analysis
./eedump_ap_param eeprom.bin > parameters.txt
```

### Input Requirements

The tool expects a binary EEPROM dump file containing:

- **File Size**: Exactly 4096 bytes (0x1000)
- **Format**: Raw binary data from ArduPilot flight controller EEPROM
- **Header**: Valid AP_Param magic numbers and revision
- **Encoding**: Little-endian byte ordering

### Output Format

The tool produces structured output for each parameter:

```
Header OK
0004: type 4 (FLOAT) key 1 group_element 0 size 4 value 1.500000
 3f c0 00 00
0010: type 2 (INT16) key 5 group_element 0 size 2 value 100
 64 00
001c: type 5 (VECTOR3F) key 12 group_element 0 size 12 value 1.000000 0.000000 0.000000
 3f 80 00 00 00 00 00 00 00 00 00 00
end sentinel at 0028
```

**Output Fields Explanation**:
- **Address**: Hex offset within EEPROM (e.g., `0004`)
- **Type**: Numeric type ID and human-readable name (e.g., `4 (FLOAT)`)
- **Key**: Parameter key identifier (9-bit value)
- **Group Element**: Hierarchical parameter group information
- **Size**: Parameter data size in bytes
- **Value**: Decoded parameter value(s)
- **Hex Data**: Raw bytes in hexadecimal format

### EEPROM Dump Acquisition

To obtain EEPROM dumps for analysis:

#### Mission Planner Method
1. Connect flight controller to Mission Planner
2. Navigate to **Config/Tuning → Full Parameter Tree**
3. Right-click → **Save to File** → Select binary format
4. Save as `eeprom.bin`

#### MAVProxy Method
```bash
# Connect to flight controller
mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600

# Download parameter backup
param save eeprom.bin
```

#### Direct EEPROM Access (Advanced)
```bash
# Using flash programming tools (STM32 example)
st-flash read eeprom.bin 0x08000000 4096
```

## Integration with AP_Param System

### Parameter Storage Architecture

The tools operate within ArduPilot's comprehensive parameter management architecture:

```mermaid
graph TB
    subgraph "Parameter Storage Hierarchy"
        A[Parameter Declaration<br/>@Param Tags] --> B[AP_Param Library<br/>Runtime Management]
        B --> C[StorageManager<br/>EEPROM Abstraction]
        C --> D[Hardware Abstraction Layer<br/>Platform-Specific I/O]
        D --> E[Physical EEPROM/Flash<br/>Persistent Storage]
    end
    
    subgraph "Analysis Tools"
        F[EEPROM Dump<br/>Binary Data] --> G[eedump_ap_param<br/>Parser Tool]
        G --> H[Formatted Output<br/>Human-Readable]
    end
    
    E --> F
    
    style A fill:#e1f5fe
    style B fill:#f3e5f5
    style C fill:#e8f5e8
    style D fill:#fff3e0
    style E fill:#ffebee
    style F fill:#f1f8e9
    style G fill:#fce4ec
    style H fill:#e0f2f1
```

### Key Integration Points

| Component | Integration Method | Purpose |
|-----------|-------------------|---------|
| **AP_Param Core** | Binary format compliance | Ensures tool compatibility with runtime storage |
| **StorageManager** | EEPROM layout standards | Maintains consistent storage organization |
| **Parameter Schema** | Type system alignment | Supports all declared parameter types |
| **GCS Integration** | MAVLink parameter protocol | Enables parameter backup/restore workflows |

### Workflow Integration

The tools integrate into standard ArduPilot development workflows:

#### Development Workflow
1. **Parameter Development**: Define parameters with @Param tags
2. **Testing**: Deploy firmware and configure parameters
3. **Analysis**: Extract EEPROM dump using tools
4. **Debugging**: Analyze parameter storage and detect issues
5. **Validation**: Verify parameter persistence and integrity

#### Support Workflow
1. **Issue Reporting**: User reports parameter-related problems
2. **Data Collection**: Request EEPROM dump from affected system
3. **Analysis**: Use tools to examine parameter storage
4. **Diagnosis**: Identify corruption, version mismatches, or configuration errors
5. **Resolution**: Provide parameter reset or migration procedures

## Advanced Usage Scenarios

### Forensic Parameter Analysis

```bash
# Comprehensive parameter audit
./eedump_ap_param crash_dump.bin | grep -E "(FLOAT|INT)" > parameter_inventory.txt

# Identify specific parameter values
./eedump_ap_param eeprom.bin | grep "key 25" # Find parameter with key 25

# Check for parameter corruption
./eedump_ap_param suspicious.bin 2>&1 | grep -i error
```

### Batch Processing

```bash
# Process multiple EEPROM dumps
for dump in *.bin; do
    echo "Processing $dump"
    ./eedump_ap_param "$dump" > "${dump%.bin}_params.txt"
done

# Compare parameter sets between dumps
diff -u baseline_params.txt modified_params.txt > parameter_changes.diff
```

### Integration with Scripts

```python
import subprocess
import json

def extract_parameters(eeprom_file):
    """Extract parameters from EEPROM dump using eedump_ap_param"""
    try:
        result = subprocess.run(['./eedump_ap_param', eeprom_file], 
                              capture_output=True, text=True, check=True)
        return parse_parameter_output(result.stdout)
    except subprocess.CalledProcessError as e:
        raise Exception(f"Parameter extraction failed: {e.stderr}")

def parse_parameter_output(output):
    """Parse eedump_ap_param output into structured data"""
    parameters = {}
    for line in output.split('\n'):
        if line.startswith('Header OK') or line.startswith('end sentinel'):
            continue
        if ':' in line and 'type' in line:
            # Parse parameter entry
            # Implementation details...
            pass
    return parameters
```

## Troubleshooting

### Common Issues and Solutions

#### Issue: "bad magic in EEPROM file"
**Cause**: EEPROM dump is corrupted or not from ArduPilot system
**Solution**:
```bash
# Verify file size and content
ls -la eeprom.bin
hexdump -C eeprom.bin | head -2

# Expected header: 50 41 06 00 (magic: 0x50, 0x41, revision: 6)
```

#### Issue: "unsupported EEPROM format revision"
**Cause**: EEPROM dump from different firmware version with incompatible format
**Solution**: 
- Update tool source code to support new revision
- Use firmware-specific version of tool
- Convert dump format using migration utilities

#### Issue: "missing end sentinel"
**Cause**: EEPROM corruption or truncated dump file
**Solution**:
```bash
# Check file integrity
wc -c eeprom.bin  # Should be exactly 4096 bytes

# Examine suspected corruption area
hexdump -C eeprom.bin | tail -10
```

#### Issue: Tool compilation errors
**Cause**: Missing development dependencies or compiler issues
**Solution**:
```bash
# Install build dependencies (Ubuntu/Debian)
sudo apt-get install build-essential

# Verify compiler availability
gcc --version

# Check for missing headers
find /usr/include -name "stdint.h"
```

### Debugging Tool Issues

#### Enable Verbose Output
```bash
# Add debugging printf statements to source
gcc -DDEBUG -g -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c

# Run with debugger
gdb ./eedump_ap_param
(gdb) run eeprom.bin
(gdb) bt  # Show backtrace on crash
```

#### Memory Analysis
```bash
# Check for memory issues
valgrind ./eedump_ap_param eeprom.bin

# Profile memory usage
valgrind --tool=massif ./eedump_ap_param eeprom.bin
```

### Parameter Storage Validation

#### Verify EEPROM Health
```bash
# Check for valid parameter structure
./eedump_ap_param eeprom.bin | grep -c ":"  # Count parameter entries

# Validate parameter types
./eedump_ap_param eeprom.bin | cut -d' ' -f3 | sort | uniq -c  # Type distribution

# Check for orphaned parameters
./eedump_ap_param eeprom.bin | grep "key 511"  # Invalid key range
```

## Development and Contributing

### Adding New Tools

To add new parameter analysis tools:

1. **Create Source File**: Add new `.c` file in `libraries/AP_Param/tools/`
2. **Follow Conventions**: Use existing code style and error handling patterns
3. **Update Documentation**: Add tool description to this README
4. **Add Build Instructions**: Include compilation commands and dependencies
5. **Test Thoroughly**: Validate with multiple EEPROM dump formats

### Code Standards

- **Language**: Standard C (C99 or later)
- **Dependencies**: Minimize external dependencies, prefer standard library
- **Error Handling**: Use descriptive error messages and appropriate exit codes
- **Output Format**: Maintain human-readable output with optional machine-readable modes
- **Portability**: Ensure compatibility across POSIX-compliant platforms

### Testing Requirements

- **Format Compatibility**: Test with EEPROM dumps from different firmware versions
- **Error Conditions**: Validate behavior with corrupted or invalid input files
- **Edge Cases**: Test with minimal, maximal, and boundary parameter configurations
- **Performance**: Ensure reasonable performance with large parameter sets

## Related Documentation

### AP_Param System Documentation
- **[AP_Param Architecture](../architecture.md)**: Internal design and system interactions
- **[Storage Format Specification](../storage_format.md)**: Detailed EEPROM layout documentation
- **[Parameter Schema Guide](../parameter_schema.md)**: Parameter type definitions and @Param tags
- **[Integration Guide](../integration_guide.md)**: Adding parameters to new modules

### ArduPilot Core Documentation
- **[Parameter Management System](../../../../docs/parameter_management.md)**: System-wide parameter handling
- **[StorageManager Documentation](../../../StorageManager/docs/README.md)**: EEPROM abstraction layer
- **[Hardware Abstraction Layer](../../../AP_HAL/docs/README.md)**: Platform-specific I/O implementation

### External Resources
- **[ArduPilot Parameter Lists](https://ardupilot.org/copter/docs/parameters.html)**: Complete parameter reference
- **[Mission Planner Documentation](https://ardupilot.org/planner/)**: Ground control station parameter management
- **[MAVLink Parameter Protocol](https://mavlink.io/en/services/parameter.html)**: Parameter synchronization protocol

## Support and Community

### Getting Help

- **Community Forum**: [ArduPilot Discuss](https://discuss.ardupilot.org/)
- **Developer Chat**: [ArduPilot Discord](https://ardupilot.org/discord)
- **Bug Reports**: [GitHub Issues](https://github.com/ArduPilot/ardupilot/issues)
- **Documentation**: [ArduPilot Documentation](https://ardupilot.org/dev/)

### Contributing

Contributions to the parameter tools are welcome:

1. **Issue Reports**: Report bugs or request new features
2. **Code Contributions**: Submit pull requests with improvements
3. **Documentation**: Improve tool documentation and examples
4. **Testing**: Validate tools with diverse EEPROM dumps and use cases

---

**Source**: /libraries/AP_Param/tools/  
**Maintained by**: ArduPilot Development Team  
**Last Updated**: Generated from source code analysis  
**License**: GPL v3 (consistent with ArduPilot project)