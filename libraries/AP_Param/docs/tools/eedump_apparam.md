# ArduPilot EEPROM Parameter Dump Analysis Tool

## Overview

The `eedump_apparam.c` utility is a specialized debugging and analysis tool designed to parse and display ArduPilot parameter data from EEPROM binary dump files. This tool provides essential functionality for firmware developers, system integrators, and advanced users who need to analyze parameter storage issues, debug configuration problems, or perform forensic analysis of flight controller parameter states.

**Key Capabilities:**
- Parse binary EEPROM dump files containing ArduPilot parameter data
- Validate EEPROM header integrity and format compatibility
- Display detailed parameter information including types, keys, values, and raw hex data
- Support for all ArduPilot parameter data types with proper value interpretation
- Comprehensive error reporting for corrupted or invalid EEPROM data

**Source Location:** `libraries/AP_Param/tools/eedump_apparam.c`

## Build Instructions

### Prerequisites

- GCC compiler (or compatible C compiler)
- Standard C library headers
- Access to ArduPilot source tree

### Compilation Commands

**Basic Build:**
```bash
# From ArduPilot root directory
gcc -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c
```

**Build with Debugging Symbols:**
```bash
# For development and debugging purposes
gcc -g -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c
```

**Optimized Build:**
```bash
# For performance-critical analysis of large EEPROM dumps
gcc -O2 -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c
```

### Cross-Platform Compilation

**Linux/Unix Systems:**
```bash
gcc -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c
```

**Windows (MinGW):**
```bash
gcc -o eedump_ap_param.exe libraries/AP_Param/tools/eedump_apparam.c
```

**macOS:**
```bash
clang -o eedump_ap_param libraries/AP_Param/tools/eedump_apparam.c
```

## Usage Instructions

### Basic Command Syntax

```bash
./eedump_ap_param <eeprom_dump_file>
```

**Parameters:**
- `<eeprom_dump_file>`: Path to the binary EEPROM dump file to analyze

### Command-Line Examples

**Analyze a Standard EEPROM Dump:**
```bash
./eedump_ap_param flight_controller_eeprom.bin
```

**Process Multiple Dump Files:**
```bash
for file in *.bin; do
    echo "Processing $file:"
    ./eedump_ap_param "$file"
    echo "---"
done
```

**Redirect Output to File:**
```bash
./eedump_ap_param eeprom.bin > parameter_analysis.txt 2>&1
```

**Extract Only Parameter Values:**
```bash
./eedump_ap_param eeprom.bin | grep "value" > extracted_values.txt
```

## EEPROM Structure and Validation

### EEPROM Header Format

The tool validates a 4-byte header structure at the beginning of every EEPROM dump:

```c
struct EEPROM_header {
    uint8_t magic[2];    // Magic numbers: 0x50, 0x41 ("PA")
    uint8_t revision;    // Format revision: 6
    uint8_t spare;       // Reserved byte (currently unused)
};
```

**Header Validation Process:**
1. **Magic Number Check**: Verifies bytes 0x50, 0x41 ("PA" - Parameter ArduPilot)
2. **Revision Validation**: Ensures compatibility with format revision 6
3. **Structure Integrity**: Confirms proper header alignment and accessibility

**Error Conditions:**
- `"bad magic in EEPROM file"`: Invalid magic numbers detected
- `"unsupported EEPROM format revision"`: Incompatible format version
- `"can't read EEPROM file"`: File read error or insufficient data

### Parameter Entry Structure

Each parameter entry follows this binary layout:

```c
struct Param_header {
    uint32_t key_low : 8;        // Lower 8 bits of parameter key
    uint32_t type : 5;           // Parameter type identifier (0-7)
    uint32_t key_high : 1;       // Upper bit of parameter key (9-bit total)
    uint32_t group_element : 18; // Group element identifier
};
```

**Field Descriptions:**
- **Key (9 bits)**: Unique parameter identifier reconstructed from `key_high` and `key_low`
- **Type (5 bits)**: Parameter data type (see supported types below)
- **Group Element (18 bits)**: Hierarchical parameter grouping information

## Supported Parameter Types

### Type Enumeration

```c
enum ap_var_type {
    AP_PARAM_NONE    = 0,  // No data/invalid
    AP_PARAM_INT8    = 1,  // 8-bit signed integer
    AP_PARAM_INT16   = 2,  // 16-bit signed integer
    AP_PARAM_INT32   = 3,  // 32-bit signed integer
    AP_PARAM_FLOAT   = 4,  // IEEE 754 32-bit floating point
    AP_PARAM_VECTOR3F = 5, // 3D vector (3x float)
    AP_PARAM_VECTOR6F = 6, // 6D vector (6x float)
    AP_PARAM_MATRIX3F = 7, // 3x3 matrix (9x float)
    AP_PARAM_GROUP   = 8   // Parameter group container
};
```

### Type-Specific Data Formats

#### AP_PARAM_INT8 (Type 1)
- **Size**: 1 byte
- **Range**: -128 to 127
- **Format**: Signed 8-bit integer
- **Example Output**: `type 1 (INT8) key 15 group_element 0 size 1 value 42`

#### AP_PARAM_INT16 (Type 2)
- **Size**: 2 bytes
- **Range**: -32,768 to 32,767
- **Format**: Signed 16-bit integer (little-endian)
- **Example Output**: `type 2 (INT16) key 23 group_element 0 size 2 value 1500`

#### AP_PARAM_INT32 (Type 3)
- **Size**: 4 bytes
- **Range**: -2,147,483,648 to 2,147,483,647
- **Format**: Signed 32-bit integer (little-endian)
- **Example Output**: `type 3 (INT32) key 45 group_element 0 size 4 value 1000000`

#### AP_PARAM_FLOAT (Type 4)
- **Size**: 4 bytes
- **Format**: IEEE 754 single-precision floating point
- **Precision**: ~7 decimal digits
- **Example Output**: `type 4 (FLOAT) key 67 group_element 0 size 4 value 3.141593`

#### AP_PARAM_VECTOR3F (Type 5)
- **Size**: 12 bytes (3 × 4-byte floats)
- **Format**: Three consecutive IEEE 754 floats
- **Usage**: 3D coordinates, attitude angles, acceleration vectors
- **Example Output**: `type 5 (VECTOR3F) key 89 group_element 0 size 12 value 1.500000 2.750000 -0.500000`

#### AP_PARAM_VECTOR6F (Type 6)
- **Size**: 24 bytes (6 × 4-byte floats)
- **Format**: Six consecutive IEEE 754 floats
- **Usage**: Extended state vectors, 6DOF parameters
- **Example Output**: `type 6 (VECTOR6F) key 91 group_element 0 size 24 value 1.0 2.0 3.0 4.0 5.0 6.0`

#### AP_PARAM_MATRIX3F (Type 7)
- **Size**: 36 bytes (9 × 4-byte floats)
- **Format**: Nine consecutive IEEE 754 floats (3×3 matrix)
- **Usage**: Rotation matrices, transformation matrices, calibration matrices
- **Layout**: Row-major order (row1: elements 0-2, row2: elements 3-5, row3: elements 6-8)
- **Example Output**: `type 7 (MATRIX3F) key 93 group_element 0 size 36 value 1.0 0.0 0.0 0.0 1.0 0.0 0.0 0.0 1.0`

## Parameter Parsing Algorithm

### Sequential Processing Flow

```mermaid
flowchart TD
    A[Read EEPROM Dump File] --> B[Validate Header]
    B --> C{Header Valid?}
    C -->|No| D[Exit with Error]
    C -->|Yes| E[Initialize Index = 4]
    E --> F[Read Parameter Header]
    F --> G{Sentinel Found?}
    G -->|Yes| H[End Processing]
    G -->|No| I[Extract Parameter Fields]
    I --> J[Determine Type Size]
    J --> K[Read Parameter Value]
    K --> L[Format and Display]
    L --> M[Advance Index]
    M --> N{Index < EEPROM Size?}
    N -->|Yes| F
    N -->|No| O[Missing Sentinel Error]
```

### Key Reconstruction Logic

The 9-bit parameter key is split across two fields in the parameter header:

```c
const uint16_t key = ((uint16_t)var->key_high)<<8 | var->key_low;
```

**Key Composition:**
- Bits 0-7: `key_low` field (8 bits)
- Bit 8: `key_high` field (1 bit)
- Valid range: 0-511 (0x000-0x1FF)

### Sentinel Detection

The parsing algorithm identifies the end of parameter data using sentinel values:

```c
static const uint16_t _sentinal_key   = 0x1FF;  // Maximum 9-bit value
static const uint8_t  _sentinal_type  = 0x1F;   // Maximum 5-bit value
static const uint8_t  _sentinal_group = 0xFF;   // Maximum group value
```

**End Conditions:**
- Parameter key equals 0x1FF (511)
- Parameter type equals 0x1F (31)
- Reaching end of EEPROM without finding sentinel (error condition)

## Expected Output Format

### Successful Processing Example

```
Header OK
0004: type 4 (FLOAT) key 15 group_element 0 size 4 value 0.500000
 3f 00 00 00
0008: type 1 (INT8) key 23 group_element 0 size 1 value 42
 2a
000c: type 5 (VECTOR3F) key 45 group_element 0 size 12 value 1.000000 0.500000 -2.000000
 3f 80 00 00 3f 00 00 00 c0 00 00 00
0018: type 2 (INT16) key 67 group_element 0 size 2 value 1500
 dc 05
end sentinel at 28
```

### Output Field Descriptions

**Line Format:**
```
<offset>: type <type_id> (<type_name>) key <key_value> group_element <group_id> size <bytes> value <interpreted_value>
 <hex_bytes>
```

**Field Explanations:**
- `<offset>`: Hexadecimal byte offset within EEPROM
- `<type_id>`: Numeric type identifier (0-7)
- `<type_name>`: Human-readable type name
- `<key_value>`: Reconstructed 9-bit parameter key
- `<group_id>`: Parameter group element identifier
- `<bytes>`: Size of parameter data in bytes
- `<interpreted_value>`: Type-specific formatted value
- `<hex_bytes>`: Raw hexadecimal representation of parameter data

## Common Use Cases and Workflows

### Debugging Parameter Storage Issues

**Problem**: Parameters not saving correctly to EEPROM
**Workflow:**
1. Extract EEPROM dump from flight controller using debugging tools
2. Run eedump_apparam to verify parameter structure integrity
3. Check for missing parameters or corrupted values
4. Compare with expected parameter set

```bash
# Extract and analyze parameter dump
./eedump_ap_param suspected_corrupt.bin > analysis.txt
grep "FLOAT" analysis.txt | grep "key 45"  # Check specific parameter
```

### Firmware Development and Testing

**Problem**: Validating parameter system changes
**Workflow:**
1. Create EEPROM dumps before and after firmware changes
2. Compare parameter structures and values
3. Verify new parameter types are stored correctly
4. Ensure backward compatibility with existing parameter data

```bash
# Compare parameter dumps
./eedump_ap_param old_firmware.bin > old_params.txt
./eedump_ap_param new_firmware.bin > new_params.txt
diff old_params.txt new_params.txt
```

### Flight Controller Forensic Analysis

**Problem**: Investigating flight anomalies related to configuration
**Workflow:**
1. Extract EEPROM dump from flight controller after incident
2. Analyze parameter values that may have contributed to issue
3. Compare with known-good configuration
4. Document findings for incident report

```bash
# Forensic analysis workflow
./eedump_ap_param post_incident.bin > forensic_analysis.txt
grep -E "(PID|RATE|STAB)" forensic_analysis.txt  # Extract control parameters
```

### Parameter Migration and Conversion

**Problem**: Converting parameters between firmware versions
**Workflow:**
1. Dump parameters from old firmware version
2. Analyze parameter structure and identify changes needed
3. Create conversion mapping for parameter keys and types
4. Validate converted parameter set

```bash
# Migration analysis
./eedump_ap_param old_version.bin | grep -v "NONE" > parameter_inventory.txt
# Manual analysis of parameter inventory for migration planning
```

## Troubleshooting Guide

### Common Error Messages and Solutions

#### "missing EEPROM file name"
**Cause**: No filename provided as command-line argument
**Solution**: Provide valid EEPROM dump filename
```bash
# Incorrect usage
./eedump_ap_param

# Correct usage
./eedump_ap_param eeprom_dump.bin
```

#### "can't open EEPROM file"
**Cause**: File not found, insufficient permissions, or invalid path
**Solutions:**
- Verify file exists: `ls -la eeprom_dump.bin`
- Check file permissions: `chmod 644 eeprom_dump.bin`
- Use absolute path: `/full/path/to/eeprom_dump.bin`

#### "can't read EEPROM file"
**Cause**: File is smaller than expected EEPROM size (4096 bytes) or read error
**Solutions:**
- Verify file size: `ls -la eeprom_dump.bin` (should be 4096 bytes)
- Check file integrity: `hexdump -C eeprom_dump.bin | head`
- Ensure complete dump was extracted from flight controller

#### "bad magic in EEPROM file"
**Cause**: Invalid or corrupted EEPROM header
**Investigation Steps:**
1. Check first 4 bytes: `hexdump -C eeprom_dump.bin | head -1`
2. Expected pattern: `00000000  50 41 06 xx` (where xx is spare byte)
3. If different, EEPROM may be corrupted or not an ArduPilot parameter dump

**Solutions:**
- Re-extract EEPROM dump from flight controller
- Verify dump extraction procedure
- Check if file contains different data format

#### "unsupported EEPROM format revision"
**Cause**: EEPROM format version mismatch
**Current Version**: Revision 6 (0x06)
**Solutions:**
- Update eedump_apparam.c to support newer revision
- Use compatible version of the tool
- Check ArduPilot firmware version compatibility

#### "missing end sentinel"
**Cause**: EEPROM data extends beyond expected boundaries without proper termination
**Investigation:**
- Indicates potential data corruption
- May suggest incomplete parameter write operations
- Could indicate EEPROM overflow condition

**Solutions:**
- Examine parameter count and total size
- Verify EEPROM capacity is sufficient for parameter set
- Check for parameter duplication or corruption

### Advanced Debugging Techniques

#### Hexadecimal Analysis
For corrupted EEPROM dumps, examine raw hex data:
```bash
hexdump -C eeprom_dump.bin | less
# Look for:
# - Header: 50 41 06 xx at offset 0
# - Sentinel: ff 1f (at parameter boundaries)
# - Unusual data patterns or repetition
```

#### Parameter Count Verification
Count parameters in dump:
```bash
./eedump_ap_param eeprom.bin | grep "type" | wc -l
# Compare with expected parameter count for firmware version
```

#### Size Analysis
Verify parameter storage efficiency:
```bash
./eedump_ap_param eeprom.bin | grep "size" | awk '{sum += $8} END {print "Total parameter bytes:", sum}'
```

#### Type Distribution Analysis
Analyze parameter type usage:
```bash
./eedump_ap_param eeprom.bin | grep "type" | awk '{print $2}' | sort | uniq -c
```

### Recovery Procedures

#### Corrupted EEPROM Recovery
1. **Backup Current State**: Always preserve original corrupted dump
2. **Parameter Reset**: Use flight controller parameter reset procedures
3. **Selective Recovery**: Extract uncorrupted parameters from dump
4. **Manual Reconstruction**: Rebuild parameter set from known-good values

#### Data Validation Workflow
```bash
# Create backup
cp corrupted_eeprom.bin backup_$(date +%Y%m%d_%H%M%S).bin

# Analyze corruption extent
./eedump_ap_param corrupted_eeprom.bin 2>&1 | tee analysis_report.txt

# Extract readable parameters
./eedump_ap_param corrupted_eeprom.bin | grep "value" > recoverable_params.txt
```

## Integration with ArduPilot Parameter Debugging

### Related Tools and Utilities

**Parameter Management Ecosystem:**
- **MAVLink Parameter Protocol**: Runtime parameter access via ground control stations
- **AP_Param Library**: Core parameter storage and retrieval system
- **Parameter Documentation**: Auto-generated parameter reference
- **Ground Control Station Tools**: Mission Planner, QGroundControl parameter editors

### Development Workflow Integration

**Pre-Development Analysis:**
```bash
# Extract baseline parameter set
./eedump_ap_param baseline_eeprom.bin > baseline_params.txt

# Document current parameter structure
grep -E "key [0-9]+" baseline_params.txt | sort -k5 -n > parameter_key_map.txt
```

**Post-Development Validation:**
```bash
# Verify parameter changes
./eedump_ap_param modified_eeprom.bin > modified_params.txt
diff baseline_params.txt modified_params.txt > parameter_changes.diff
```

**Continuous Integration Testing:**
```bash
# Automated parameter validation
if ./eedump_ap_param test_eeprom.bin > /dev/null 2>&1; then
    echo "EEPROM structure validation: PASSED"
else
    echo "EEPROM structure validation: FAILED"
    exit 1
fi
```

### Parameter Key Documentation

**Key Allocation Guidelines:**
- Keys 0-99: Reserved for core vehicle parameters
- Keys 100-199: Navigation and control parameters
- Keys 200-299: Sensor calibration parameters
- Keys 300-399: Communication and telemetry parameters
- Keys 400-511: Vehicle-specific and experimental parameters

**Group Element Usage:**
- Group element 0: Primary parameter value
- Group elements 1-N: Array elements or sub-parameters
- Group elements with high values: Nested parameter groups

## Technical Specifications

### Memory Layout Assumptions
- **EEPROM Size**: 4096 bytes (0x1000)
- **Header Size**: 4 bytes
- **Maximum Parameters**: Limited by EEPROM capacity and parameter sizes
- **Alignment**: No specific alignment requirements for parameter data

### Endianness Considerations
- **Data Format**: Little-endian for multi-byte values
- **Compatibility**: Matches ArduPilot target hardware endianness
- **Float Format**: IEEE 754 standard representation

### Limitations and Constraints
- **File Size Limit**: Fixed 4096-byte EEPROM image
- **Format Support**: Only EEPROM revision 6
- **Parameter Types**: Limited to defined enum values (0-7)
- **Error Recovery**: Minimal - tool exits on first major error

### Performance Characteristics
- **Processing Speed**: Processes 4KB EEPROM in <1ms on modern hardware
- **Memory Usage**: Minimal - loads entire EEPROM into single buffer
- **Output Size**: Varies with parameter count (typically <100KB text output)

## Future Enhancements and Development

### Planned Improvements
- Support for newer EEPROM format revisions
- Enhanced error recovery and partial parsing capability
- JSON/XML output formats for automated processing
- Parameter value validation against known ranges
- Integration with parameter documentation system

### Development Contributions
**Code Location**: `libraries/AP_Param/tools/eedump_apparam.c`
**Testing**: Validate against multiple EEPROM dumps from different firmware versions
**Documentation**: Update this guide when adding new features or parameter types

### Extension Points
- **Custom Parameter Types**: Add support for new parameter data types
- **Output Formats**: Implement alternative output formats (JSON, CSV, XML)
- **Validation Rules**: Add parameter-specific validation logic
- **Interactive Mode**: Command-line interface for selective parameter analysis

---

*This documentation covers version 1.0 of the eedump_apparam utility as integrated with ArduPilot's AP_Param parameter management system. For the latest updates and enhancements, refer to the ArduPilot development documentation and source code repository.*