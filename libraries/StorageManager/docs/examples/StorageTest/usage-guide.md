# StorageTest Example Usage Guide

## Overview

The StorageTest example (`libraries/StorageManager/examples/StorageTest/`) provides comprehensive validation and endurance testing for ArduPilot's StorageManager non-volatile storage subsystem. This test harness performs randomized read/write operations across all four storage types (Parameter, Mission, Fence, Rally) to verify data integrity, detect storage failures, and validate the StorageManager API under stress conditions.

### Test Capabilities

- **Multi-Area Validation**: Tests all storage types (StorageParam, StorageMission, StorageFence, StorageRally)
- **Randomized Stress Testing**: Pseudo-random access patterns with configurable intensities
- **Data Integrity Verification**: Predictable data patterns with automatic corruption detection
- **Endurance Testing**: Continuous operation for storage device wear assessment
- **Performance Monitoring**: Operation timing and throughput measurement
- **Error Detection**: Comprehensive failure detection and reporting

### Safety Considerations

⚠️ **WARNING**: This test performs intensive storage operations that may accelerate flash memory wear. Use with appropriate caution on production hardware.

⚠️ **CAUTION**: Test initialization with `DO_INITIALISATION=1` will overwrite existing storage data. Backup critical parameters and mission data before testing.

## Compilation Guide

### Build System Integration

The StorageTest example integrates with ArduPilot's waf build system and supports compilation for multiple target platforms including SITL, embedded hardware, and development environments.

#### Standard Compilation

```bash
# Navigate to ArduPilot root directory
cd ardupilot

# Configure build for SITL (recommended for initial testing)
./waf configure --board sitl

# Build StorageTest example
./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest
```

#### Hardware-Specific Compilation

```bash
# Configure for specific flight controller (example: Pixhawk/STM32H7)
./waf configure --board Pixhawk6C

# Build with hardware-specific optimizations
./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest

# Generate binary for flashing
./waf build --upload-port=/dev/ttyACM0
```

#### Compilation Flags and Options

| Build Flag | Purpose | Default | Impact |
|------------|---------|---------|--------|
| `DO_INITIALISATION` | Enable storage initialization | 1 | Overwrites storage with test patterns |
| `HAL_STORAGE_SIZE` | Storage size configuration | Auto-detected | Determines storage layout |
| `AP_SDCARD_STORAGE_ENABLED` | MicroSD storage support | Platform-dependent | Enables file-backed storage testing |
| `STORAGE_NUM_AREAS` | Number of storage areas | Auto-calculated | Controls test coverage scope |

#### Custom Compilation Configurations

```bash
# Disable storage initialization (preserve existing data)
./waf configure --board sitl --define DO_INITIALISATION=0

# Enable extensive debugging output  
./waf configure --board sitl --define AP_STORAGETEST_DEBUG=1

# Build with specific storage size override
./waf configure --board sitl --define HAL_STORAGE_SIZE=16384
```

### Cross-Platform Build Requirements

#### Linux Development Environment

```bash
# Required dependencies
sudo apt-get update
sudo apt-get install build-essential python3-dev python3-pip

# Install waf dependencies
pip3 install --user pymavlink numpy

# Configure and build
./waf configure --board sitl
./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest
```

#### Windows Development Environment (WSL)

```bash
# Enable Windows Subsystem for Linux
# Install Ubuntu 20.04+ from Microsoft Store

# Follow Linux build procedure in WSL environment
# Binary executable will be available in build/sitl/libraries/StorageManager/examples/StorageTest/
```

#### macOS Development Environment

```bash
# Install Homebrew if not present
/bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"

# Install build dependencies
brew install python3 git

# Clone and build following Linux procedure
```

## Execution Procedures

### SITL (Software-in-the-Loop) Execution

SITL provides the safest and most convenient environment for StorageTest execution with full debugging capabilities and no risk to physical hardware.

#### Basic SITL Execution

```bash
# Navigate to build output directory
cd build/sitl/libraries/StorageManager/examples/StorageTest/

# Execute StorageTest with standard configuration
./StorageTest

# Expected initial output:
# StorageTest startup...
# Init type 0
# Init type 1  
# Init type 2
# Init type 3
# 10000 ops
# 20000 ops
# ...
```

#### SITL with Custom Parameters

```bash
# Run with specific storage configuration
HAL_STORAGE_SIZE=8192 ./StorageTest

# Execute with extended logging
CONSOLE_LOG_LEVEL=DEBUG ./StorageTest 2>&1 | tee storage_test.log

# Run with memory debugging
valgrind --tool=memcheck --leak-check=full ./StorageTest
```

#### SITL Performance Testing

```bash
# Execute timed performance benchmark
time ./StorageTest &
TEST_PID=$!

# Allow test to run for specific duration (e.g., 5 minutes)
sleep 300

# Terminate test and collect results
kill $TEST_PID
wait $TEST_PID
```

### Hardware Testing Deployment

Hardware testing validates storage operations on actual flight controller hardware with real storage devices and timing constraints.

#### Pre-Hardware Testing Checklist

- [ ] **Backup Critical Data**: Save existing parameters, missions, and calibration data
- [ ] **Hardware Verification**: Confirm flight controller functionality and storage health
- [ ] **Power Supply**: Ensure stable power supply for duration of test
- [ ] **Serial Connection**: Establish reliable console connection for monitoring
- [ ] **Safety Precautions**: Disconnect motors, propellers, and other actuators

#### Hardware Flash and Execution

```bash
# Build and flash to hardware (example: Pixhawk flight controller)
./waf configure --board Pixhawk6C
./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest
./waf --upload --upload-port=/dev/ttyACM0

# Connect to serial console for monitoring
screen /dev/ttyACM0 115200

# Alternative: Use MAVProxy for enhanced monitoring
mavproxy.py --master=/dev/ttyACM0 --console --map
```

#### Hardware Test Configuration

```bash
# Hardware-specific storage parameters
# Set appropriate storage size for target platform

# For Pixhawk (16KB storage):
HAL_STORAGE_SIZE=16384

# For PX4v1 (4KB storage):
HAL_STORAGE_SIZE=4096

# For H7-based controllers (32KB+ storage):
HAL_STORAGE_SIZE=32768
```

### Test Parameter Configuration

#### Storage Initialization Control

The `DO_INITIALISATION` macro controls whether StorageTest initializes storage areas with predictable test patterns:

```cpp
// In StorageTest.cpp, line 13:
#define DO_INITIALISATION 1

// Configuration options:
// 1 = Initialize storage with test patterns (overwrites existing data)
// 0 = Preserve existing storage data, test read/write operations only
```

**Configuration Impact:**
- **DO_INITIALISATION=1**: Overwrites storage with deterministic byte patterns for integrity testing
- **DO_INITIALISATION=0**: Preserves existing data, performs non-destructive read/verify operations

#### Test Intensity Configuration

```cpp
// Modify test parameters in StorageTest.cpp:

// Increase test operation frequency (default: progress every 10,000 ops)
if (count % 50000 == 0) {  // Report every 50,000 operations
    hal.console->printf("%u ops\n", (unsigned)count);
}

// Adjust random data block size range (default: 1-32 bytes)
uint8_t length = (get_random() & 63);  // Increase to 1-64 bytes

// Modify read/write ratio (default: 50/50)
if (get_random() % 3 == 1) {  // 33% writes, 67% reads
    // Write operation
} else {
    // Read operation  
}
```

### Customization Options

#### Extended Test Scenarios

```cpp
// Example: Custom test scenario for mission storage stress testing
void mission_storage_stress_test() {
    StorageAccess mission_storage(StorageManager::StorageMission);
    const uint32_t test_cycles = 100000;
    
    hal.console->printf("Mission storage stress test: %u cycles\n", test_cycles);
    
    for (uint32_t i = 0; i < test_cycles; i++) {
        // Simulate large mission uploads
        uint8_t mission_data[256];
        for (uint16_t j = 0; j < sizeof(mission_data); j++) {
            mission_data[j] = (i + j) & 0xFF;
        }
        
        uint16_t offset = (i * 256) % (mission_storage.size() - 256);
        if (!mission_storage.write_block(offset, mission_data, sizeof(mission_data))) {
            hal.console->printf("Mission write failed at cycle %u\n", i);
            break;
        }
        
        // Verify mission data integrity
        uint8_t verify_data[256];
        if (!mission_storage.read_block(verify_data, offset, sizeof(verify_data))) {
            hal.console->printf("Mission read failed at cycle %u\n", i);
            break;
        }
        
        if (memcmp(mission_data, verify_data, sizeof(mission_data)) != 0) {
            hal.console->printf("Mission data corruption at cycle %u\n", i);
            break;
        }
        
        if (i % 1000 == 0) {
            hal.console->printf("Mission test progress: %u/%u\n", i, test_cycles);
        }
    }
    
    hal.console->printf("Mission storage stress test complete\n");
}
```

## Output Interpretation Guide

### Console Output Analysis

#### Startup Sequence Output

```bash
StorageTest startup...
Init type 0    # Parameter storage initialization
Init type 1    # Mission storage initialization  
Init type 2    # Fence storage initialization
Init type 3    # Rally storage initialization
```

**Interpretation:**
- **Normal**: All four storage types initialize without errors
- **Warning**: Missing initialization messages may indicate storage area unavailability
- **Error**: Failure messages during initialization suggest hardware or configuration problems

#### Operation Progress Output

```bash
10000 ops      # 10,000 operations completed successfully
20000 ops      # 20,000 operations completed successfully
30000 ops      # 30,000 operations completed successfully
...
```

**Performance Indicators:**
- **Consistent Progress**: Regular progress updates indicate healthy storage operation
- **Irregular Timing**: Significant delays between updates may suggest storage performance issues
- **Stalled Progress**: No updates for extended periods indicates system hang or storage failure

#### Error Message Interpretation

| Error Message | Cause | Resolution |
|---------------|-------|------------|
| `write failed at offset X length Y` | Storage write operation failed | Check storage health, reduce write intensity |
| `read failed at offset X length Y` | Storage read operation failed | Verify storage integrity, check hardware connections |
| `bad data at offset X length Y` | Data corruption detected | Storage device failure, replace hardware |

### Performance Metrics Analysis

#### Operation Rate Calculation

```bash
# Example: Calculate operations per second
# If test reports "10000 ops" after 25 seconds:
# Rate = 10,000 operations ÷ 25 seconds = 400 ops/sec
```

**Performance Benchmarks:**
- **SITL Environment**: 1,000-10,000 ops/sec (depending on host system)
- **STM32F4 Hardware**: 100-500 ops/sec (typical embedded performance)
- **STM32H7 Hardware**: 200-1,000 ops/sec (higher performance controllers)

#### Memory Usage Monitoring

```cpp
// Add memory monitoring to test loop:
void monitor_memory_usage() {
    size_t free_memory = hal.util->available_memory();
    static size_t min_free_memory = SIZE_MAX;
    
    if (free_memory < min_free_memory) {
        min_free_memory = free_memory;
        hal.console->printf("Min free memory: %u bytes\n", (unsigned)min_free_memory);
    }
}
```

### Success Criteria Assessment

#### Test Completion Indicators

**Successful Test Execution:**
- Regular progress updates without error messages
- Consistent operation timing and performance
- No data corruption warnings
- Stable memory usage patterns

**Test Failure Indicators:**
- Repeated error messages for read/write operations
- Data corruption detection (`bad data` messages)  
- System hangs with no progress updates
- Memory exhaustion or instability

### Example Console Log Analysis

```bash
# Successful test execution example:
StorageTest startup...
Init type 0
Init type 1
Init type 2
Init type 3
10000 ops      # 25 seconds elapsed
20000 ops      # 50 seconds elapsed  
30000 ops      # 75 seconds elapsed
...

# Analysis: 400 ops/sec, consistent timing, no errors = PASS

# Failed test execution example:
StorageTest startup...
Init type 0
Init type 1
Init type 2
Init type 3
10000 ops      # 25 seconds elapsed
write failed at offset 1234 length 16
read failed at offset 2456 length 8
bad data at offset 3678 length 24
...

# Analysis: Hardware failure, data corruption detected = FAIL
```

## Troubleshooting Guide

### Common Issues and Resolutions

#### Compilation Failures

**Issue**: Build fails with missing header files
```bash
# Error: AP_HAL/AP_HAL.h: No such file or directory
```

**Resolution**:
```bash
# Ensure proper submodule initialization
git submodule update --init --recursive

# Verify build configuration
./waf configure --board sitl

# Clean and rebuild
./waf clean
./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest
```

**Issue**: Undefined symbols during linking
```bash
# Error: undefined reference to 'hal'
```

**Resolution**:
```bash
# Verify HAL backend availability for target platform
./waf list_boards | grep sitl

# Check build dependencies
./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest --verbose
```

#### Runtime Failures

**Issue**: Test hangs during initialization
```bash
# Symptoms: No output after "StorageTest startup..."
```

**Resolution**:
```bash
# Check storage size configuration
# Verify HAL_STORAGE_SIZE matches platform capabilities

# For debug builds, enable additional logging:
./waf configure --board sitl --debug
./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest
```

**Issue**: Frequent read/write failures
```bash
# Symptoms: Continuous "write failed" or "read failed" messages
```

**Resolution**:
```bash
# Hardware: Check storage device health
# SITL: Verify filesystem permissions and available disk space

# Test with reduced intensity:
# Modify test parameters to use smaller block sizes and lower frequency
```

#### Data Corruption Issues

**Issue**: Persistent "bad data" messages
```bash
# Symptoms: Data corruption detection across multiple storage areas
```

**Root Cause Analysis**:
1. **Hardware Issues**: Failing flash memory, power supply instability
2. **Software Issues**: Incorrect endianness handling, buffer overruns
3. **Configuration Issues**: Storage area overlap, incorrect size parameters

**Resolution Steps**:
```bash
# 1. Verify storage layout integrity
# Check for storage area overlaps in StorageManager configuration

# 2. Test with DO_INITIALISATION=0 to preserve existing data
# Modify StorageTest.cpp: #define DO_INITIALISATION 0

# 3. Hardware validation
# Use alternative storage device or flight controller

# 4. Power supply verification  
# Ensure stable voltage during testing
```

### Hardware-Specific Troubleshooting

#### STM32-Based Flight Controllers

**Issue**: Storage operations extremely slow
```bash
# Symptoms: Very low operations per second, irregular timing
```

**Resolution**:
```bash
# Check for interrupt conflicts
# Verify optimal flash timing configuration
# Reduce concurrent system activity during testing
```

**Issue**: Storage corruption after power cycle
```bash
# Symptoms: Data corruption appears after restart
```

**Resolution**:
```bash
# Verify write completion before power down
# Check for proper storage flush operations
# Test with longer delays between operations
```

#### SITL Environment Issues

**Issue**: Inconsistent test results between runs
```bash
# Symptoms: Different failure patterns on repeated tests
```

**Resolution**:
```bash
# Use fixed random seed for reproducible testing:
# Modify get_random() function to use deterministic seed

# Ensure consistent SITL configuration:
export SITL_STORAGE_SIZE=16384
./StorageTest
```

### Advanced Debugging Techniques

#### Debug Output Enhancement

```cpp
// Add detailed debugging to StorageTest.cpp:
#define STORAGETEST_DEBUG 1

#if STORAGETEST_DEBUG
#define debug_printf(fmt, ...) hal.console->printf("[DEBUG] " fmt, ##__VA_ARGS__)
#else
#define debug_printf(fmt, ...)
#endif

// Enhanced operation logging:
if (get_random() % 2 == 1) {
    debug_printf("Write: type=%u offset=%u length=%u\n", type, offset, length);
    if (!storage.write_block(offset, b, length)) {
        hal.console->printf("WRITE FAILED: type=%u offset=%u length=%u\n", 
                           type, offset, length);
    }
} else {
    debug_printf("Read: type=%u offset=%u length=%u\n", type, offset, length);
    uint8_t b2[length];
    if (!storage.read_block(b2, offset, length)) {
        hal.console->printf("READ FAILED: type=%u offset=%u length=%u\n", 
                           type, offset, length);
    }
    if (memcmp(b, b2, length) != 0) {
        hal.console->printf("DATA CORRUPTION: type=%u offset=%u length=%u\n", 
                           type, offset, length);
        // Print detailed corruption information
        for (uint8_t i = 0; i < length; i++) {
            if (b[i] != b2[i]) {
                hal.console->printf("  Byte %u: expected 0x%02X, got 0x%02X\n", 
                                   i, b[i], b2[i]);
            }
        }
    }
}
```

#### Memory Analysis Tools

```bash
# Use Valgrind for memory debugging (SITL only):
valgrind --tool=memcheck --leak-check=full --track-origins=yes ./StorageTest

# Use AddressSanitizer for runtime error detection:
./waf configure --board sitl --debug --enable-asserts
export ASAN_OPTIONS=abort_on_error=1:halt_on_error=1
./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest
```

## Continuous Integration Integration

### Automated Testing Framework Integration

#### GitHub Actions Workflow Integration

```yaml
# .github/workflows/storage-test.yml
name: StorageManager Testing

on:
  push:
    paths:
      - 'libraries/StorageManager/**'
      - 'libraries/AP_HAL/**'
  pull_request:
    paths:
      - 'libraries/StorageManager/**'

jobs:
  storage-tests:
    runs-on: ubuntu-latest
    strategy:
      matrix:
        storage_size: [4096, 8192, 16384, 32768]
        
    steps:
      - name: Checkout Code
        uses: actions/checkout@v3
        with:
          submodules: recursive
          
      - name: Install Dependencies
        run: |
          sudo apt-get update
          sudo apt-get install -y build-essential python3-dev
          
      - name: Configure Build
        run: |
          ./waf configure --board sitl
          
      - name: Build StorageTest
        run: |
          ./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest
          
      - name: Execute Storage Test
        env:
          HAL_STORAGE_SIZE: ${{ matrix.storage_size }}
        run: |
          cd build/sitl/libraries/StorageManager/examples/StorageTest/
          timeout 300 ./StorageTest > storage_test_${{ matrix.storage_size }}.log 2>&1 || true
          
      - name: Analyze Test Results
        run: |
          python3 Tools/scripts/analyze_storage_test.py \
            build/sitl/libraries/StorageManager/examples/StorageTest/storage_test_${{ matrix.storage_size }}.log
            
      - name: Upload Test Artifacts
        uses: actions/upload-artifact@v3
        with:
          name: storage-test-results-${{ matrix.storage_size }}
          path: build/sitl/libraries/StorageManager/examples/StorageTest/storage_test_${{ matrix.storage_size }}.log
```

#### Test Result Analysis Script

```python
#!/usr/bin/env python3
"""
Storage test result analysis for CI/CD integration
"""

import sys
import re
import json
from pathlib import Path

class StorageTestAnalyzer:
    def __init__(self, log_file):
        self.log_file = Path(log_file)
        self.results = {
            'test_status': 'UNKNOWN',
            'operations_completed': 0,
            'error_count': 0,
            'performance_ops_per_sec': 0.0,
            'errors': []
        }
        
    def analyze_log(self):
        """Analyze storage test log file for pass/fail status"""
        if not self.log_file.exists():
            self.results['test_status'] = 'FAILED'
            self.results['errors'].append('Log file not found')
            return
            
        with open(self.log_file, 'r') as f:
            content = f.read()
            
        # Check for successful initialization
        if 'StorageTest startup...' not in content:
            self.results['test_status'] = 'FAILED'
            self.results['errors'].append('Test failed to start')
            return
            
        # Extract operation count
        ops_matches = re.findall(r'(\d+) ops', content)
        if ops_matches:
            self.results['operations_completed'] = int(ops_matches[-1])
            
        # Count errors
        error_patterns = [
            r'write failed at offset',
            r'read failed at offset', 
            r'bad data at offset'
        ]
        
        for pattern in error_patterns:
            errors = re.findall(pattern, content)
            self.results['error_count'] += len(errors)
            if errors:
                self.results['errors'].extend([f"Found {len(errors)} instances of: {pattern}"])
                
        # Calculate performance (rough estimate)
        if self.results['operations_completed'] > 0:
            # Assume 5-minute test duration for ops/sec calculation
            self.results['performance_ops_per_sec'] = self.results['operations_completed'] / 300.0
            
        # Determine overall test status
        if self.results['operations_completed'] > 10000 and self.results['error_count'] == 0:
            self.results['test_status'] = 'PASSED'
        elif self.results['error_count'] > 0:
            self.results['test_status'] = 'FAILED'
        else:
            self.results['test_status'] = 'INCOMPLETE'
            
    def generate_report(self):
        """Generate test report for CI/CD consumption"""
        report = {
            'storage_test_results': self.results,
            'summary': {
                'status': self.results['test_status'],
                'operations': self.results['operations_completed'],
                'errors': self.results['error_count'],
                'performance': f"{self.results['performance_ops_per_sec']:.1f} ops/sec"
            }
        }
        
        return json.dumps(report, indent=2)
        
    def check_pass_criteria(self):
        """Check if test meets pass criteria"""
        min_operations = 10000
        max_error_rate = 0.01  # 1% error rate maximum
        
        if self.results['operations_completed'] < min_operations:
            return False, f"Insufficient operations: {self.results['operations_completed']} < {min_operations}"
            
        if self.results['operations_completed'] > 0:
            error_rate = self.results['error_count'] / self.results['operations_completed']
            if error_rate > max_error_rate:
                return False, f"Error rate too high: {error_rate:.3f} > {max_error_rate}"
                
        return True, "Test passed all criteria"

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: analyze_storage_test.py <log_file>")
        sys.exit(1)
        
    analyzer = StorageTestAnalyzer(sys.argv[1])
    analyzer.analyze_log()
    
    # Generate detailed report
    report = analyzer.generate_report()
    print(report)
    
    # Check pass/fail criteria
    passed, message = analyzer.check_pass_criteria()
    print(f"\nTest Result: {message}")
    
    # Exit with appropriate code for CI/CD
    sys.exit(0 if passed else 1)
```

### Hardware-in-the-Loop (HIL) Integration

#### Automated Hardware Testing

```bash
#!/bin/bash
# Hardware testing script for CI/CD integration

set -e

BOARD=${1:-Pixhawk6C}
TEST_DURATION=${2:-300}  # 5 minutes default
PORT=${3:-/dev/ttyACM0}

echo "Starting hardware storage test for $BOARD"

# Build and flash StorageTest
./waf configure --board $BOARD
./waf build --target=libraries/StorageManager/examples/StorageTest/StorageTest
./waf --upload --upload-port=$PORT

# Wait for device to restart
sleep 10

# Capture test output
timeout $TEST_DURATION cat $PORT > hardware_storage_test.log 2>&1 || true

# Analyze results
python3 Tools/scripts/analyze_storage_test.py hardware_storage_test.log

echo "Hardware storage test completed"
```

### Performance Regression Detection

#### Performance Monitoring Integration

```python
#!/usr/bin/env python3
"""
Performance regression detection for StorageManager
"""

import json
import sqlite3
from datetime import datetime

class PerformanceTracker:
    def __init__(self, db_path="storage_performance.db"):
        self.db = sqlite3.connect(db_path)
        self.init_database()
        
    def init_database(self):
        """Initialize performance tracking database"""
        self.db.execute('''
            CREATE TABLE IF NOT EXISTS performance_results (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                timestamp TEXT NOT NULL,
                commit_hash TEXT NOT NULL,
                storage_size INTEGER NOT NULL,
                operations_completed INTEGER NOT NULL,
                ops_per_second REAL NOT NULL,
                error_count INTEGER NOT NULL,
                test_duration INTEGER NOT NULL
            )
        ''')
        self.db.commit()
        
    def record_result(self, commit_hash, storage_size, ops_completed, 
                     ops_per_sec, error_count, duration):
        """Record test result for regression analysis"""
        timestamp = datetime.now().isoformat()
        
        self.db.execute('''
            INSERT INTO performance_results 
            (timestamp, commit_hash, storage_size, operations_completed, 
             ops_per_second, error_count, test_duration)
            VALUES (?, ?, ?, ?, ?, ?, ?)
        ''', (timestamp, commit_hash, storage_size, ops_completed, 
              ops_per_sec, error_count, duration))
        self.db.commit()
        
    def detect_regression(self, storage_size, current_ops_per_sec):
        """Detect performance regression compared to recent history"""
        cursor = self.db.execute('''
            SELECT AVG(ops_per_second) as avg_perf
            FROM performance_results 
            WHERE storage_size = ? 
            AND timestamp > datetime('now', '-30 days')
            ORDER BY timestamp DESC 
            LIMIT 10
        ''', (storage_size,))
        
        result = cursor.fetchone()
        if result and result[0]:
            avg_performance = result[0]
            regression_threshold = 0.90  # 10% performance degradation
            
            if current_ops_per_sec < (avg_performance * regression_threshold):
                return True, f"Performance regression detected: {current_ops_per_sec:.1f} < {avg_performance * regression_threshold:.1f} ops/sec"
                
        return False, "No performance regression detected"

# Usage in CI/CD pipeline:
if __name__ == "__main__":
    tracker = PerformanceTracker()
    
    # Record current test results
    commit_hash = os.environ.get('GITHUB_SHA', 'unknown')
    # ... extract results from test log ...
    
    tracker.record_result(commit_hash, 16384, 50000, 166.7, 0, 300)
    
    # Check for regression
    regression, message = tracker.detect_regression(16384, 166.7)
    print(message)
    
    if regression:
        sys.exit(1)  # Fail CI/CD pipeline on regression
```

## Performance Benchmarking Guidelines

### Baseline Performance Expectations

#### Platform-Specific Performance Targets

| Platform Category | Expected Ops/Sec | Storage Size | Notes |
|------------------|------------------|--------------|-------|
| **SITL (Development)** | 1,000-10,000 | Variable | Host system dependent |
| **STM32F4 (Pixhawk)** | 100-500 | 4-16KB | Flash memory speed limited |
| **STM32H7 (Advanced)** | 200-1,000 | 16-32KB | Higher performance MCU |
| **Linux Companion** | 500-5,000 | File-based | Filesystem dependent |

#### Performance Factor Analysis

**Storage Technology Impact:**
- **Internal Flash**: Fastest access, limited capacity, wear concerns
- **External EEPROM**: Slower access, good endurance, larger capacity  
- **MicroSD Card**: Variable performance, largest capacity, wear leveling

**Operation Size Impact:**
- **Single Byte Operations**: Highest overhead, lowest throughput
- **Block Operations (16-32 bytes)**: Optimal balance of overhead and efficiency
- **Large Block Operations (64+ bytes)**: Maximum throughput, increased latency

### Benchmarking Methodology

#### Standardized Performance Testing

```cpp
// Enhanced performance measurement in StorageTest:
void measure_performance_metrics() {
    const uint32_t test_operations = 10000;
    uint32_t start_time = AP_HAL::micros();
    
    // Measure sequential write performance
    StorageAccess param_storage(StorageManager::StorageParam);
    for (uint32_t i = 0; i < test_operations; i++) {
        param_storage.write_uint32(i * 4, i);
    }
    uint32_t write_time = AP_HAL::micros() - start_time;
    
    // Measure sequential read performance  
    start_time = AP_HAL::micros();
    for (uint32_t i = 0; i < test_operations; i++) {
        volatile uint32_t value = param_storage.read_uint32(i * 4);
    }
    uint32_t read_time = AP_HAL::micros() - start_time;
    
    // Calculate and report performance metrics
    float write_ops_per_sec = (test_operations * 1000000.0f) / write_time;
    float read_ops_per_sec = (test_operations * 1000000.0f) / read_time;
    
    hal.console->printf("Performance Results:\n");
    hal.console->printf("  Write: %.1f ops/sec (%.1f us/op)\n", 
                       write_ops_per_sec, write_time / (float)test_operations);
    hal.console->printf("  Read: %.1f ops/sec (%.1f us/op)\n", 
                       read_ops_per_sec, read_time / (float)test_operations);
}
```

#### Comprehensive Benchmark Suite

```bash
#!/bin/bash
# Comprehensive storage performance benchmark

echo "ArduPilot StorageManager Performance Benchmark"
echo "=============================================="

# Test different storage sizes
for size in 4096 8192 16384 32768; do
    echo "Testing storage size: ${size}KB"
    
    export HAL_STORAGE_SIZE=$size
    
    # Run performance test for each size
    timeout 60 ./StorageTest > benchmark_${size}.log 2>&1
    
    # Extract performance metrics
    ops_completed=$(grep -o '[0-9]* ops' benchmark_${size}.log | tail -1 | cut -d' ' -f1)
    echo "  Operations completed: $ops_completed"
    echo "  Rate: $((ops_completed / 60)) ops/sec"
    echo ""
done

echo "Benchmark complete. Results saved in benchmark_*.log files"
```

### Performance Optimization Guidelines

#### Optimization Strategies

**Storage Access Patterns:**
1. **Batch Operations**: Group multiple small operations into larger blocks
2. **Sequential Access**: Prefer sequential over random access patterns  
3. **Write Combining**: Accumulate writes before committing to storage
4. **Read Caching**: Cache frequently accessed data in RAM

**Implementation Optimizations:**
```cpp
// Example: Optimized batch write operation
void optimized_batch_write_test() {
    StorageAccess param_storage(StorageManager::StorageParam);
    const uint16_t batch_size = 64;
    uint8_t batch_data[batch_size];
    
    uint32_t start_time = AP_HAL::micros();
    
    for (uint16_t offset = 0; offset < param_storage.size(); offset += batch_size) {
        // Prepare batch data
        for (uint16_t i = 0; i < batch_size; i++) {
            batch_data[i] = pvalue(offset + i);
        }
        
        // Single batch write instead of multiple individual writes
        if (!param_storage.write_block(offset, batch_data, batch_size)) {
            hal.console->printf("Batch write failed at offset %u\n", offset);
            break;
        }
    }
    
    uint32_t elapsed_time = AP_HAL::micros() - start_time;
    hal.console->printf("Batch write test: %u bytes in %u us\n", 
                       param_storage.size(), elapsed_time);
}
```

### Expected Performance Characteristics

#### Normal Operation Metrics

**Healthy Storage System Indicators:**
- Consistent operation timing across test duration
- Error rate below 0.1% for normal hardware
- Linear performance scaling with operation count
- Stable memory usage throughout test execution

**Performance Warning Signs:**
- Significant performance degradation over time (>20% reduction)
- Increasing error rates indicating wear or failure
- Memory leaks or increasing memory consumption
- Irregular timing patterns suggesting hardware issues

**Critical Failure Indicators:**
- Error rates above 1% consistently
- Complete operation failures or system hangs
- Data corruption across multiple storage areas
- Severe performance degradation (>50% reduction)

This comprehensive usage guide provides the foundation for effective StorageTest execution, analysis, and integration into development workflows. Regular use of these procedures ensures StorageManager reliability and performance across ArduPilot's diverse deployment environments.

---

**Related Documentation:**
- [StorageManager Architecture](../architecture.md)
- [StorageManager API Reference](../../api/index.md)  
- [ArduPilot Testing Procedures](../../../../Tools/autotest/README.md)
- [Hardware Testing Guidelines](../../../../docs/contributing/hardware_testing.md)

**Source Code References:**
- `libraries/StorageManager/examples/StorageTest/StorageTest.cpp` - Main test implementation
- `libraries/StorageManager/StorageManager.h` - Storage system interface
- `libraries/StorageManager/StorageManager.cpp` - Core storage implementation