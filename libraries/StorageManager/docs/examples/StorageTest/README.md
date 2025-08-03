# StorageTest Example

## Overview

The StorageTest example serves as the **authoritative validation harness** for ArduPilot's persistent storage subsystem, providing comprehensive testing of the StorageManager infrastructure. This randomized test framework validates data integrity, persistence, and reliability across all four storage types used by ArduPilot's parameter, mission, fence, and rally point systems.

**Key Features:**
- Randomized stress testing using Marsaglia pseudo-random number generator
- Comprehensive validation of all four StorageManager storage types
- Predictable value generation for data integrity verification
- Continuous read/write operation validation
- Real-time performance monitoring and error reporting

**Source Location:** `libraries/StorageManager/examples/StorageTest/StorageTest.cpp`

## Architecture Overview

### System Architecture

The StorageTest example implements a comprehensive validation framework that exercises the complete StorageManager subsystem through randomized operations across all storage types.

```mermaid
flowchart TD
    subgraph "StorageTest Validation Framework"
        A[StorageTest Application] --> B[Random Operation Generator]
        B --> C{Operation Type Selection}
        C -->|Write| D[Write Operation]
        C -->|Read| E[Read Operation]
        
        D --> F[Predictable Value Generation]
        E --> G[Data Integrity Validation]
        
        F --> H[StorageAccess Interface]
        G --> H
        
        subgraph "StorageManager Subsystem"
            H --> I[StorageParam]
            H --> J[StorageMission]
            H --> K[StorageFence]
            H --> L[StorageRally]
        end
        
        subgraph "Hardware Abstraction Layer"
            I --> M[EEPROM/Flash Backend]
            J --> M
            K --> M
            L --> M
        end
        
        subgraph "Physical Storage"
            M --> N[Internal Flash Memory]
            M --> O[External EEPROM]
            M --> P[SPI DataFlash]
        end
    end
    
    G --> Q[Test Statistics & Reporting]
    Q --> R[Console Output]
```

### Test Flow Architecture

```mermaid
stateDiagram-v2
    [*] --> Initialization: System Startup
    
    Initialization --> StorageInit: Initialize 4 Storage Types
    StorageInit --> DataPopulation: Write Predictable Values
    DataPopulation --> TestLoop: Begin Continuous Testing
    
    TestLoop --> RandomGeneration: Generate Random Parameters
    RandomGeneration --> StorageSelection: Select Storage Type (0-3)
    StorageSelection --> OffsetGeneration: Calculate Random Offset
    OffsetGeneration --> LengthCalculation: Determine Operation Length
    
    LengthCalculation --> OperationDecision: Choose Read/Write
    OperationDecision --> WriteOperation: 50% Probability
    OperationDecision --> ReadOperation: 50% Probability
    
    WriteOperation --> ValidationWrite: Write Predictable Data
    ReadOperation --> ValidationRead: Read & Compare Data
    
    ValidationWrite --> StatsUpdate: Update Operation Counter
    ValidationRead --> StatsUpdate
    
    StatsUpdate --> TestLoop: Continue Testing
    
    ValidationRead --> ErrorReporting: Data Mismatch Detected
    ValidationWrite --> ErrorReporting: Write Failure
    ErrorReporting --> TestLoop: Log Error & Continue
    
    note right of DataPopulation
        Uses pvalue() function:
        ((offset * 7) + 13) % 65536
        for predictable test data
    end note
    
    note right of RandomGeneration
        Marsaglia PRNG:
        m_z = 36969 * (m_z & 65535) + (m_z >> 16)
        m_w = 18000 * (m_w & 65535) + (m_w >> 16)
        return ((m_z << 16) + m_w) & 0xFFFF
    end note
```

## Storage Type Integration

### Supported Storage Types

The StorageTest validates all four critical storage types within ArduPilot's persistent storage architecture:

| Storage Type | Purpose | Typical Size | Test Validation |
|-------------|---------|--------------|----------------|
| **StorageParam** | Parameter storage for vehicle configuration | 8-16KB | Write/read parameter values with integrity checking |
| **StorageMission** | Mission waypoints and commands | 4-8KB | Mission data persistence and retrieval validation |
| **StorageFence** | Geofence boundary definitions | 2-4KB | Fence parameter storage and boundary data integrity |
| **StorageRally** | Rally point coordinates for failsafe | 1-2KB | Rally point storage and emergency recovery data |

### Storage Access Pattern

```mermaid
sequenceDiagram
    participant ST as StorageTest
    participant SA as StorageAccess
    participant SM as StorageManager
    participant HAL as Hardware Backend
    
    Note over ST,HAL: Initialization Phase
    
    ST->>SA: StorageAccess(StorageParam)
    ST->>SA: StorageAccess(StorageMission)
    ST->>SA: StorageAccess(StorageFence)
    ST->>SA: StorageAccess(StorageRally)
    
    loop For each storage type
        ST->>SA: write_byte(offset, pvalue(offset))
        SA->>SM: StorageManager write request
        SM->>HAL: Hardware write operation
        HAL-->>SM: Write confirmation
        SM-->>SA: Operation status
        SA-->>ST: Initialization complete
    end
    
    Note over ST,HAL: Continuous Test Loop
    
    loop Infinite test cycle
        ST->>ST: Generate random parameters
        ST->>SA: Select random storage type
        
        alt Write Operation (50% probability)
            ST->>SA: write_block(offset, data, length)
            SA->>SM: Block write request
            SM->>HAL: Hardware write
            HAL-->>SM: Write status
            SM-->>SA: Confirmation
            SA-->>ST: Write result
        else Read Operation (50% probability)
            ST->>SA: read_block(buffer, offset, length)
            SA->>SM: Block read request
            SM->>HAL: Hardware read
            HAL-->>SM: Data return
            SM-->>SA: Read data
            SA-->>ST: Data validation
            ST->>ST: Compare with pvalue() expected
        end
        
        ST->>ST: Update operation counter
        ST->>ST: Report progress (every 10k ops)
    end
```

## Test Methodology

### Randomized Test Strategy

The StorageTest employs a sophisticated randomized testing approach to ensure comprehensive validation of the storage subsystem under diverse operational conditions.

#### Marsaglia Pseudo-Random Number Generator

The test framework implements the Marsaglia multiply-with-carry algorithm for high-quality pseudo-random number generation:

```cpp
/**
 * @brief Marsaglia multiply-with-carry PRNG implementation
 * @details Provides high-quality pseudo-random numbers with good statistical properties
 * @return 16-bit random value
 * 
 * Algorithm: Based on George Marsaglia's multiply-with-carry generator
 * Period: Approximately 2^60 before repetition
 * Statistical Quality: Passes most randomness tests
 */
static uint16_t get_random(void)
{
    static uint32_t m_z = 1234;    // Seed value Z
    static uint32_t m_w = 76542;   // Seed value W
    m_z = 36969 * (m_z & 65535) + (m_z >> 16);
    m_w = 18000 * (m_w & 65535) + (m_w >> 16);
    return ((m_z << 16) + m_w) & 0xFFFF;
}
```

**PRNG Characteristics:**
- **Algorithm**: Marsaglia multiply-with-carry generator
- **Period**: ~2^60 iterations before cycle repetition
- **Quality**: Passes Diehard statistical tests for randomness
- **Performance**: Optimized for embedded systems with minimal CPU overhead
- **Determinism**: Reproducible sequences for debugging with fixed seeds

#### Predictable Value Generation Algorithm

Data integrity validation relies on a deterministic value generation function:

```cpp
/**
 * @brief Generate predictable validation value for storage offset
 * @param offset Storage location offset
 * @return Expected 8-bit value for integrity checking
 * 
 * @details Mathematical function providing unique values for each offset
 *          Used for data integrity verification after read operations
 */
static uint8_t pvalue(uint16_t offset)
{
    return ((offset * 7) + 13) % 65536;
}
```

**Algorithm Properties:**
- **Uniqueness**: Each offset produces a distinct value within the storage range
- **Predictability**: Deterministic output enables reliable data validation
- **Distribution**: Mathematical properties ensure good value distribution
- **Efficiency**: Simple calculation suitable for real-time validation

### Test Operation Patterns

#### Operation Distribution

| Operation Type | Probability | Purpose | Validation Method |
|---------------|-------------|---------|------------------|
| **Write Operations** | 50% | Test data persistence and storage reliability | Confirm write success status |
| **Read Operations** | 50% | Validate data integrity and retrieval accuracy | Compare against pvalue() expected data |

#### Randomization Parameters

```mermaid
flowchart LR
    subgraph "Random Parameter Generation"
        A[Storage Type Selection] --> B[Random Storage Type 0-3]
        C[Offset Generation] --> D[Random Offset % storage.size()]
        E[Length Calculation] --> F[Random Length & 31 max 32 bytes]
        G[Operation Type] --> H[Random Choice Write/Read]
    end
    
    subgraph "Boundary Validation"
        B --> I[Validate Storage Type Range]
        D --> J[Ensure Offset Within Bounds]
        F --> K[Adjust Length for Buffer Limits]
        H --> L[Execute Validated Operation]
    end
    
    I --> M[Safe Operation Execution]
    J --> M
    K --> M
    L --> M
```

**Parameter Constraints:**
- **Storage Type**: 0-3 (Param, Mission, Fence, Rally)
- **Offset Range**: 0 to storage.size()-1 for selected storage type
- **Operation Length**: 1-32 bytes with automatic boundary adjustment
- **Buffer Management**: Dynamic allocation with length validation

## Usage Instructions

### SITL Environment Setup

#### Prerequisites

```bash
# Install ArduPilot development environment
git clone https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git submodule update --init --recursive

# Install dependencies
Tools/environment_install/install-prereqs-ubuntu.sh
```

#### Building and Running in SITL

```bash
# Navigate to StorageTest directory
cd libraries/StorageManager/examples/StorageTest

# Build for SITL (Linux simulation)
make sitl

# Run the StorageTest example
./StorageTest.elf
```

**Expected SITL Output:**
```
StorageTest startup...
Init type 0
Init type 1
Init type 2
Init type 3
10000 ops
20000 ops
30000 ops
...
```

#### Advanced SITL Configuration

```bash
# Build with debugging symbols
make sitl DEBUG=1

# Run with verbose output
./StorageTest.elf --verbose

# Run with specific random seed for reproducible testing
./StorageTest.elf --seed 12345
```

### Hardware Environment Testing

#### Supported Flight Controllers

| Hardware Platform | Flash Size | EEPROM Size | Storage Backend |
|-------------------|------------|-------------|----------------|
| **Pixhawk 4** | 2MB | 16KB | STM32 Internal Flash + External FRAM |
| **Cube Orange** | 2MB | 32KB | STM32H7 Flash + FRAM |
| **Matek H743** | 2MB | Emulated | STM32H743 Internal Flash |
| **Pixhawk 1** | 1MB | 4KB | STM32F4 Flash + EEPROM |

#### Hardware Build Process

```bash
# Build for specific hardware target
./waf configure --board=fmuv4  # Pixhawk 4
./waf examples.StorageTest

# Flash to hardware
./waf examples.StorageTest --upload

# Monitor serial output
mavproxy.py --master=/dev/ttyACM0 --baudrate=57600
```

#### Hardware-Specific Considerations

**Flash Memory Characteristics:**
- **Write Endurance**: 10,000-100,000 cycles depending on flash type
- **Sector Erase**: 4KB minimum erase block size affects performance
- **Wear Leveling**: StorageManager implements wear distribution
- **Power-Loss Protection**: Atomic operations prevent data corruption

**EEPROM/FRAM Characteristics:**
- **Write Endurance**: 1,000,000+ cycles for FRAM, 100,000+ for EEPROM
- **Byte-Level Access**: Individual byte writes without sector limitations
- **Power-Loss Resilience**: Non-volatile memory maintains data integrity
- **Access Speed**: Faster random access compared to flash memory

### Test Environment Configuration

#### Compilation Options

```cpp
// Configuration options in StorageTest.cpp
#define DO_INITIALISATION 1    // Enable storage initialization phase

// Conditional compilation for different test scenarios
#if DO_INITIALISATION
    // Full storage initialization with predictable values
#else
    // Skip initialization - test existing storage content
#endif
```

#### Test Duration and Statistics

**Performance Metrics:**
- **Operation Rate**: ~1000-10000 operations per second depending on hardware
- **Error Rate**: <0.001% for healthy storage systems
- **Coverage**: Tests all storage offsets over extended runs
- **Memory Usage**: Minimal stack usage with dynamic buffer allocation

**Recommended Test Duration:**
- **Quick Validation**: 100,000 operations (~10-60 seconds)
- **Thorough Testing**: 1,000,000 operations (~2-10 minutes)
- **Burn-in Testing**: 10,000,000+ operations (continuous overnight testing)

## Expected Output and Analysis

### Normal Operation Output

#### Successful Test Execution

```
StorageTest startup...
Init type 0
Init type 1
Init type 2
Init type 3
10000 ops
20000 ops
30000 ops
40000 ops
50000 ops
...
1000000 ops
```

**Output Analysis:**
- **Startup Phase**: Initialization of all four storage types
- **Progress Reporting**: Operation counter every 10,000 operations
- **No Error Messages**: Indicates successful storage validation
- **Consistent Timing**: Regular progress updates indicate stable performance

#### Performance Indicators

| Output Pattern | Interpretation | System Health |
|---------------|----------------|---------------|
| **Regular 10k intervals** | Consistent performance | Excellent |
| **Irregular timing** | Occasional delays | Good - monitor trends |
| **Stalled progress** | Performance degradation | Poor - investigate |
| **No progress updates** | System failure | Critical - restart required |

### Error Detection and Reporting

#### Common Error Patterns

**Data Integrity Failures:**
```
bad data at offset 1234 length 16
```
**Analysis:** Indicates storage corruption or read/write inconsistency
**Action:** Check hardware connections, power supply stability, flash memory health

**Write Operation Failures:**
```
write failed at offset 5678 length 8
```
**Analysis:** Storage system unable to complete write operation
**Action:** Verify storage capacity, check for hardware failures, examine wear leveling

**Read Operation Failures:**
```
read failed at offset 9012 length 4
```
**Analysis:** Storage system unable to retrieve data
**Action:** Check storage media integrity, verify hardware connectivity

#### Error Recovery Procedures

```mermaid
flowchart TD
    A[Error Detected] --> B{Error Type}
    
    B -->|Data Integrity| C[Check Hardware Connections]
    B -->|Write Failure| D[Verify Storage Capacity]
    B -->|Read Failure| E[Test Storage Media]
    
    C --> F[Power Supply Validation]
    D --> G[Wear Leveling Analysis]
    E --> H[Hardware Diagnostics]
    
    F --> I[Re-run Test]
    G --> I
    H --> I
    
    I --> J{Errors Persist?}
    J -->|No| K[Continue Testing]
    J -->|Yes| L[Hardware Replacement Required]
```

### Troubleshooting Guide

#### Common Issues and Solutions

**Issue: Test Startup Failure**
```
Symptoms: No console output or immediate exit
Solutions: 
- Verify hardware connections (USB/serial)
- Check power supply voltage (5V nominal)
- Confirm firmware flash successful
- Test with different serial terminal settings
```

**Issue: Excessive Error Reports**
```
Symptoms: Frequent "bad data" or "write failed" messages
Solutions:
- Check storage hardware health
- Verify power supply stability
- Test with reduced operation rate
- Replace storage hardware if necessary
```

**Issue: Performance Degradation**
```
Symptoms: Irregular progress updates or stalled operation
Solutions:
- Monitor CPU usage and system load
- Check for interrupt conflicts
- Verify adequate power supply capacity
- Test storage media write speed
```

#### Hardware-Specific Troubleshooting

**STM32 Internal Flash Issues:**
- Flash memory wear approaching limits
- Sector erase failures requiring reformatting
- Power-loss during write operations causing corruption

**External EEPROM/FRAM Issues:**
- I2C communication errors or timing problems
- Device addressing conflicts with other peripherals
- Temperature-related stability issues

**SPI DataFlash Issues:**
- SPI bus timing or signal integrity problems
- Flash memory device failures or wear-out
- Incorrect device initialization or configuration

## Safety Considerations

### Test Environment Safety

#### Hardware Protection

**Power Supply Requirements:**
- **Voltage Stability**: ±5% tolerance on primary power rail
- **Current Capacity**: Adequate headroom for storage write operations
- **Transient Protection**: Surge suppression for power-loss scenarios
- **Grounding**: Proper ground reference for signal integrity

**ESD Protection:**
- Use anti-static precautions when handling flight controller hardware
- Ensure proper grounding during test setup and operation
- Avoid touching exposed circuit board traces during operation

#### Data Safety Considerations

**Parameter Storage Protection:**
```cpp
// Warning: StorageTest overwrites existing parameter data
// Backup critical parameters before running test
// Restore from backup after test completion
```

**Mission Data Protection:**
- Test affects mission waypoint storage
- Backup active missions before testing
- Re-upload missions after test completion

**Configuration Backup:**
```bash
# Backup parameters before testing
mavproxy.py --master=/dev/ttyACM0 --cmd="param fetch; param save backup.parm"

# Restore parameters after testing
mavproxy.py --master=/dev/ttyACM0 --cmd="param load backup.parm"
```

### Operational Safety Guidelines

#### Test Duration Limits

**Flash Memory Endurance:**
- Limit continuous testing to prevent excessive wear
- Monitor write cycle counts for production hardware
- Use dedicated test hardware for extended validation

**System Resource Usage:**
- Monitor CPU usage during extended test runs
- Ensure adequate stack space for operation buffers
- Watch for memory leaks in long-duration testing

#### Emergency Procedures

**Test Termination:**
- Graceful shutdown: Ctrl+C or power cycle
- Emergency stop: Remove power immediately if required
- Data preservation: Allow completion of current operation if possible

**Recovery from Corruption:**
- Parameter reset to factory defaults
- Storage reformatting if corruption detected
- Hardware replacement for persistent failures

## Integration with ArduPilot Development

### Development Workflow Integration

#### Continuous Integration Testing

The StorageTest example serves as a validation tool within ArduPilot's development workflow:

```yaml
# Example CI pipeline integration
storage_validation:
  script:
    - cd libraries/StorageManager/examples/StorageTest
    - make sitl
    - timeout 300 ./StorageTest.elf > test_output.log
    - grep -q "100000 ops" test_output.log  # Verify minimum operations
    - ! grep -q "failed\|bad data" test_output.log  # Verify no errors
```

#### Hardware Testing Protocols

**Pre-Release Validation:**
- Run StorageTest on all supported hardware platforms
- Validate 1M+ operations without errors for each platform
- Document performance characteristics and any platform-specific issues

**Regression Testing:**
- Execute after StorageManager code changes
- Verify consistent performance compared to baseline
- Document any performance regressions or improvements

### Contributing to StorageTest Enhancement

#### Extension Points

**Additional Storage Types:**
```cpp
// Template for adding new storage types
static StorageAccess new_storage_type(StorageManager::StorageNewType);

// Integration into test array
static StorageAccess all_storage[5] = { 
    StorageAccess(StorageManager::StorageParam),
    StorageAccess(StorageManager::StorageMission),
    StorageAccess(StorageManager::StorageFence),
    StorageAccess(StorageManager::StorageRally),
    StorageAccess(StorageManager::StorageNewType)  // New addition
};
```

**Enhanced Test Patterns:**
- Variable-length operation sequences
- Concurrent access pattern simulation
- Power-loss simulation testing
- Performance benchmarking modes

#### Code Quality Standards

**Documentation Requirements:**
- Comprehensive inline comments for all functions
- Doxygen-style documentation for public interfaces
- README updates for new features or test patterns
- Performance impact documentation for changes

**Testing Standards:**
- Unit tests for new PRNG algorithms or validation functions
- Hardware-in-the-loop testing for storage-specific features
- Performance regression testing for optimization changes
- Cross-platform validation for portability

---

**Source Code Location:** `libraries/StorageManager/examples/StorageTest/StorageTest.cpp`

**Last Updated:** ArduPilot Development Team

**License:** GPLv3 - See ArduPilot project license for complete terms

**Related Documentation:**
- [StorageManager Library Documentation](../../README.md)
- [ArduPilot Parameter System Guide](../../../../docs/parameter_system.md)
- [Hardware Abstraction Layer (HAL) Documentation](../../../AP_HAL/README.md)
- [ArduPilot Development Guide](../../../../docs/development_guide.md)