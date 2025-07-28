# AP_Logger Troubleshooting Guide

## Overview

The AP_Logger system is a critical component of ArduPilot responsible for high-rate data logging, telemetry streaming, and system diagnostics. This guide provides comprehensive troubleshooting procedures for common issues, performance problems, and debugging techniques.

## Table of Contents

1. [Common Issues and Quick Solutions](#common-issues-and-quick-solutions)
2. [Performance Problems](#performance-problems)
3. [Storage Backend Issues](#storage-backend-issues)
4. [Memory and Resource Limitations](#memory-and-resource-limitations)
5. [Log Corruption and Recovery](#log-corruption-and-recovery)
6. [Diagnostic Tools and Techniques](#diagnostic-tools-and-techniques)
7. [Parameter Configuration Issues](#parameter-configuration-issues)
8. [Advanced Debugging](#advanced-debugging)

## Common Issues and Quick Solutions

### Logging Not Starting

**Symptoms:**
- No log files created despite armed operation
- Missing telemetry data in ground control station
- LOG_BACKEND_TYPE parameter shows enabled backends but no activity

**Quick Diagnosis:**
```cpp
// Check in Mission Planner or QGroundControl:
// 1. Verify LOG_BACKEND_TYPE parameter (Bitmask: 0:File,1:MAVLink,2:Block)
// 2. Check LOG_BITMASK parameter (must be non-zero)
// 3. Verify filesystem mount status for File backend
```

**Solutions:**
1. **Enable logging backends**: Set `LOG_BACKEND_TYPE` to appropriate value (1=File, 2=MAVLink, 4=Block, or combinations)
2. **Set log bitmask**: Ensure `LOG_BITMASK` is not zero (default: 830462)
3. **Check arming state**: Logging often requires vehicle to be armed
4. **Verify storage media**: For File backend, ensure SD card is properly inserted and formatted

### Log Files Not Appearing

**Symptoms:**
- System reports logging enabled but no files on SD card
- Error messages about failed to create log directory
- Intermittent logging behavior

**Diagnostic Steps:**
```bash
# Check filesystem status
ls -la /logs/  # or appropriate log directory
df -h          # Check available space
mount          # Verify filesystem mount status
```

**Solutions:**
1. **Directory creation failure**: Check SD card write permissions and filesystem format
2. **Insufficient space**: Verify `LOG_FILE_MB_FREE` parameter allows sufficient free space
3. **Filesystem corruption**: Reformat SD card (FAT32 recommended for cards >32GB)
4. **Hardware issues**: Test SD card in another device to verify functionality

### Poor Logging Performance

**Symptoms:**
- Dropped messages in log analysis
- High `_dropped` counter in DF statistics
- Stuttering or delayed response during high-rate logging

**Quick Solutions:**
1. **Increase buffer size**: Adjust `LOG_FILE_BUFSIZE` parameter (default varies by memory class)
2. **Reduce logging rate**: Lower update rates for non-critical message types
3. **Check SD card speed**: Use Class 10 or better SD cards for high-rate logging
4. **Memory optimization**: Reduce other memory-intensive features if running low-memory hardware

## Performance Problems

### High Drop Rate Issues

The AP_Logger system tracks dropped messages when the write buffer becomes full. High drop rates indicate performance bottlenecks.

**Diagnosis:**
```cpp
// Monitor performance metrics in telemetry:
// - DF.Dp (Dropped messages count)
// - DF.Blk (Blocks written)
// - DF.Bytes (Total bytes written)
// - DF.FMn (Free memory minimum)
```

**Root Causes and Solutions:**

#### 1. Insufficient Buffer Memory
```cpp
// Problem: HAL_LOGGING_FILE_BUFSIZE too small for logging requirements
// Memory class determines default buffer size:
// - HAL_MEM_CLASS_1000: 200KB buffer
// - HAL_MEM_CLASS_500:  80KB buffer  
// - HAL_MEM_CLASS_300:  50KB buffer
// - Default:            16KB buffer

// Solution: Increase LOG_FILE_BUFSIZE parameter
// Typical values: 16-200 (KB), depending on available RAM
```

#### 2. Storage Write Performance
```cpp
// Problem: SD card write speed insufficient for data rate
// Symptoms: Good buffer space but still dropping messages

// Solutions:
// 1. Use high-speed SD card (Class 10, U3, or better)
// 2. Enable write coalescing in filesystem backend
// 3. Reduce concurrent file operations during logging
```

#### 3. Message Rate Overload
```cpp
// Problem: Combined message rates exceed system capacity
// High-rate messages that commonly cause issues:
// - IMU: Up to 1000Hz (gyro/accel data)
// - Control outputs: 400-800Hz
// - EKF estimates: 25-50Hz

// Solutions:
// 1. Selective message enabling via LOG_BITMASK
// 2. Rate limiting for diagnostic messages
// 3. Burst logging for critical events only
```

### Write Performance Optimization

#### Buffer Management Strategy
```cpp
// The logging system uses a circular buffer with these characteristics:
// - Non-blocking writes when space available
// - Critical message priority reservation
// - Background flush to storage media

// Optimization parameters:
// LOG_FILE_BUFSIZE: Primary buffer size (16-200 KB)
// LOG_FILE_TIMEOUT: Write timeout (default: 5 seconds)
```

#### Critical Message Handling
```cpp
// Critical messages (safety-related) get priority buffer space:
// - Failsafe activations
// - Error conditions  
// - Emergency procedures
// 
// Reserved space calculation:
// critical_space = buffer_size / 4  // 25% reserved for critical messages
```

## Storage Backend Issues

### File Backend Problems

The File backend (SD card logging) is the most common but also most problematic due to hardware dependencies.

#### SD Card Initialization Failures

**Symptoms:**
```
Failed to create log directory /logs : No such file or directory
AP_Logger_File: reduced buffer 16384/32768
```

**Diagnosis Process:**
```bash
# Check SD card mounting
mount | grep -i sd
ls -la /logs/

# Test write permissions
touch /logs/test.txt
rm /logs/test.txt

# Check filesystem integrity
fsck /dev/mmcblk0p1  # Adjust device path as needed
```

**Solutions:**
1. **Reformat SD card**: Use FAT32 for compatibility
   ```bash
   # Linux: mkfs.fat -F 32 /dev/sdX1
   # Windows: Format as FAT32
   # Ensure 4KB allocation unit size for optimal performance
   ```

2. **Check filesystem type compatibility**:
   - FAT32: Best compatibility, files limited to 4GB
   - exFAT: Supports large files but requires specific support
   - LittleFS: For on-board flash memory only

3. **Hardware troubleshooting**:
   - Verify SD card insertion and contact
   - Test card in another device
   - Check for physical damage or wear

#### File Write Errors

**Common Error Messages:**
```
Short write to log file
Failed to write log block: errno=28 (No space left on device)
Log write failed: errno=5 (Input/output error)
```

**Error Code Analysis:**
- `errno=28 (ENOSPC)`: Insufficient disk space
- `errno=5 (EIO)`: Hardware I/O error, possibly bad SD card
- `errno=13 (EACCES)`: Permission denied, filesystem issues
- `errno=2 (ENOENT)`: Log directory missing or corrupted

**Recovery Procedures:**
1. **Space management**:
   ```cpp
   // Automatic log rotation parameters:
   // LOG_FILE_MB_FREE: Minimum free space (default: 500MB on SD)
   // LOG_MAX_FILES: Maximum log files to keep (default: 500)
   ```

2. **I/O error recovery**:
   - Stop logging immediately to prevent corruption
   - Verify SD card integrity with filesystem check
   - Replace SD card if hardware errors persist

### DataFlash Backend Problems

DataFlash backend uses on-board SPI flash memory for high-performance logging.

#### Flash Memory Issues

**Symptoms:**
```
DataFlash: Unable to detect chip
Flash chip initialization failed
DataFlash erase failed
```

**Diagnosis:**
```cpp
// Check flash chip detection in bootup messages:
// "DataFlash: Using DataFlash: [chip_model]"
// If missing, indicates hardware or SPI communication problem
```

**Solutions:**
1. **SPI communication problems**:
   - Check electrical connections to flash chip
   - Verify SPI clock rate compatibility
   - Test with slower SPI speeds if available

2. **Flash chip wear**:
   - Flash memory has limited erase cycles (typically 10,000-100,000)
   - Implement wear leveling if not already present
   - Replace hardware if end-of-life reached

3. **Flash corruption**:
   - Perform full chip erase and reinitialize
   - May require firmware reflash if bootloader affected

### MAVLink Backend Issues

MAVLink backend streams log data to ground control stations in real-time.

#### Streaming Performance Problems

**Symptoms:**
- Gaps in real-time telemetry
- "LOG backend overflowed" messages
- Ground station reports missing data

**Solutions:**
1. **Bandwidth limitations**:
   ```cpp
   // Adjust streaming parameters:
   // LOG_MAV_BUFSIZE: MAVLink log buffer size (default: 8KB)
   // Reduce message rates for telemetry links
   ```

2. **Radio link reliability**:
   - Use error-correcting protocols when available
   - Implement message acknowledgment for critical data
   - Prioritize essential messages during bandwidth constraints

## Memory and Resource Limitations

### Buffer Allocation Failures

**Symptoms:**
```
AP_Logger_File: reduced buffer 16384/65536
Out of memory for logging
```

**Memory Analysis:**
```cpp
// Memory allocation follows this strategy:
// 1. Attempt full requested buffer size
// 2. Reduce by 10% and retry if allocation fails
// 3. Continue until minimum viable size reached
// 4. Fail initialization if insufficient memory

// Minimum viable buffer size:
// _writebuf_chunk = 1024 bytes (minimum functional buffer)
```

**Solutions:**
1. **Reduce buffer size**:
   - Lower `LOG_FILE_BUFSIZE` parameter
   - Balance between performance and memory usage
   - Monitor drop rates to ensure adequate performance

2. **Free up system memory**:
   - Disable unused features via feature compilation flags
   - Reduce other subsystem buffer sizes
   - Consider hardware with more RAM for demanding applications

### Resource Monitoring

#### Memory Pressure Detection
```cpp
// Monitor these telemetry values:
// - Free heap memory (varies by platform)
// - Stack high water marks
// - Buffer utilization percentages
// - Memory allocation failure counts
```

#### Performance Impact Assessment
```cpp
// Key performance indicators:
// 1. Message drop rate: Should be <1% under normal conditions
// 2. Write buffer utilization: Should not consistently exceed 80%
// 3. File system response time: Should complete writes within timeout
// 4. Critical message delivery: Must be 100% for safety systems
```

## Log Corruption and Recovery

### Corruption Detection

**Signs of Corruption:**
```
LOG: Bad FMT header
Invalid message length in log
Unexpected end of log file
Checksum mismatch in log structure
```

**Diagnostic Procedures:**
```cpp
// Log structure validation:
// 1. Check FMT message integrity at file start
// 2. Verify message headers throughout file
// 3. Validate message length consistency
// 4. Check for proper file termination
```

### Recovery Techniques

#### Partial Corruption Recovery
```cpp
// When log files are partially corrupted:
// 1. Extract readable portions before corruption point
// 2. Use log analysis tools with error tolerance
// 3. Reconstruct timeline from available data
// 4. Cross-reference with other data sources (telemetry, video)
```

#### Prevention Strategies
```cpp
// Corruption prevention measures:
// 1. Atomic writes: Complete message writes or nothing
// 2. Buffer flushing: Regular sync to storage media
// 3. Power loss protection: Graceful shutdown procedures
// 4. Error detection: CRC checks on critical structures
```

#### Recovery Procedures
1. **Immediate actions**:
   - Stop logging to prevent further corruption
   - Backup corrupted files before recovery attempts
   - Document symptoms and error messages

2. **File-level recovery**:
   ```bash
   # Attempt filesystem repair
   fsck -r /dev/mmcblk0p1
   
   # Extract partial data with specialized tools
   dd if=corrupted.BIN of=partial.BIN bs=1024 count=N
   ```

3. **Data reconstruction**:
   - Use Mission Planner log recovery features
   - Extract timestamp-based segments
   - Correlate with external data sources

## Diagnostic Tools and Techniques

### Built-in Diagnostics

#### DF Statistics Messages
```cpp
// Real-time logging statistics (DF message):
// DF.TimeUS: Timestamp
// DF.Dp: Dropped message count  
// DF.Blk: Blocks written to storage
// DF.Bytes: Total bytes written
// DF.FMn: Free memory minimum
// DF.FMx: Free memory maximum  
// DF.FAv: Free memory average
```

#### Error Reporting
```cpp
// Internal error reporting system:
// AP_InternalError::error_t::logger_logwrite_missingfmt
// AP_InternalError::error_t::logger_too_many_deletions  
// AP_InternalError::error_t::logger_bad_getfilename

// These errors indicate serious system problems requiring investigation
```

### External Analysis Tools

#### Mission Planner Log Analysis
```
Tools → Log Analysis
- Automatic corruption detection
- Performance metrics visualization  
- Message rate analysis
- Error pattern recognition
```

#### MAVExplorer Python Tools
```python
# Load and analyze log files programmatically
from pymavlink import mavutil
import matplotlib.pyplot as plt

# Load log file
mlog = mavutil.mavlink_connection('flight.bin')

# Extract performance data
dropped_msgs = []
while True:
    msg = mlog.recv_match(type='DF')
    if msg is None:
        break
    dropped_msgs.append(msg.Dp)

# Analyze drop patterns
plt.plot(dropped_msgs)
plt.title('Message Drop Analysis')
plt.show()
```

#### Command Line Diagnostics
```bash
# Log file integrity check
mavlogdump.py --format=json flight.BIN | head -100

# Message rate analysis  
mavlogdump.py --types=IMU flight.BIN | wc -l

# Error message extraction
mavlogdump.py --types=ERR flight.BIN

# Performance statistics
mavlogdump.py --types=DF flight.BIN
```

### Performance Profiling

#### Real-time Monitoring
```cpp
// Enable detailed performance tracking:
// 1. Set LOG_BITMASK to include performance messages
// 2. Monitor scheduler task timing
// 3. Track memory allocation patterns
// 4. Measure storage I/O latency
```

#### Bottleneck Identification
```cpp
// Common performance bottlenecks:
// 1. Storage write speed limitation
// 2. Memory allocation failures
// 3. Message queue overflow
// 4. Filesystem operation delays
// 5. Hardware interrupt conflicts
```

## Parameter Configuration Issues

### Backend Selection Problems

#### Multiple Backend Coordination
```cpp
// LOG_BACKEND_TYPE bitmask values:
// 0: None
// 1: File (SD card)
// 2: MAVLink (telemetry streaming)  
// 4: Block (DataFlash)

// Common combinations:
// 1: File only (most common)
// 3: File + MAVLink (logging + streaming)
// 5: File + Block (dual storage)
// 7: All backends (maximum redundancy)
```

**Configuration Issues:**
- Backend conflicts when insufficient resources
- Inconsistent message sets between backends
- Performance degradation with multiple active backends

**Solutions:**
```cpp
// Backend-specific optimization:
// 1. Prioritize critical backend for resource allocation
// 2. Use different message rates per backend
// 3. Implement graceful degradation for resource conflicts
```

### Message Selection Configuration

#### LOG_BITMASK Parameter Tuning
```cpp
// LOG_BITMASK controls which message types are logged:
// Bit 0: ATTITUDE_FAST, ATTITUDE_MED, GPS, PM, IMU, CMD, CURRENT, COMPASS, TECS, CAMERA, RC, IMU2
// Bit 1: IMU3, COMPASS2, COMPASS3, IMU4, IMU5, IMU6  
// Bit 2: CTUN, NTUN, MODE, GPS2, GPS_RAW, SIM, OPTFLOW, RANGEFINDER, COMPASS4, BEACON
// ... (continues for safety, critical, and diagnostic categories)

// Default: 830462 (includes essential flight data)
// Full logging: 4294967295 (all messages enabled)
// Minimal: 1 (basic attitude and GPS only)
```

**Optimization Strategies:**
1. **Performance-critical systems**: Enable only essential messages
2. **Debug scenarios**: Temporarily enable comprehensive logging
3. **Long-duration flights**: Balance detail with storage capacity
4. **Bandwidth-limited telemetry**: Prioritize critical real-time data

### Rate Limiting Configuration

#### Message Rate Control
```cpp
// Individual message rate limits:
// - IMU messages: Up to 1000Hz (hardware dependent)
// - GPS updates: Typically 5-25Hz  
// - Control outputs: 50-400Hz
// - Attitude estimates: 25-100Hz
// - Navigation data: 10-50Hz

// Rate limiting strategies:
// 1. Adaptive rates based on flight phase
// 2. Burst logging for critical events
// 3. Reduced rates during bandwidth constraints
```

## Advanced Debugging

### Source Code Debugging

#### Debug Compilation Options
```cpp
// Enable additional debugging in compilation:
// #define DEBUG_LOG_STRUCTURES 1
// #define HAL_LOGGING_DATAFLASH_DRIVER AP_Logger_Flash_JEDEC
// #define HAL_LOGGING_STACK_SIZE 1580

// This enables:
// - Detailed log structure validation
// - Enhanced error reporting  
// - Performance profiling hooks
// - Memory allocation tracking
```

#### Custom Debug Messages
```cpp
// Add custom debugging to AP_Logger code:
void AP_Logger_Backend::debug_performance_issue(const char* issue) {
    Debug("Logger performance: %s, dropped=%u, space=%u", 
          issue, _dropped, bufferspace_available());
    
    // Log to internal error system for post-flight analysis
    INTERNAL_ERROR(AP_InternalError::error_t::logger_performance_issue);
}
```

### System Integration Debugging

#### Cross-Subsystem Analysis
```cpp
// Common interaction issues:
// 1. Scheduler task timing conflicts
// 2. Memory fragmentation from other subsystems
// 3. Storage filesystem contention
// 4. Hardware resource sharing (SPI bus, etc.)

// Debugging approach:
// 1. Enable scheduler performance logging
// 2. Monitor memory allocation patterns  
// 3. Track filesystem operation timing
// 4. Analyze hardware resource utilization
```

#### Hardware-Level Debugging
```cpp
// Low-level hardware debugging:
// 1. SPI bus timing analysis for DataFlash
// 2. SD card electrical signal quality
// 3. Power supply stability during write operations
// 4. Temperature effects on storage performance
// 5. Vibration impact on SD card connections
```

### Recovery and Mitigation Strategies

#### Graceful Degradation
```cpp
// Implement progressive fallback modes:
// 1. Reduce message rates when buffers fill
// 2. Switch to critical-only logging under memory pressure  
// 3. Disable non-essential backends during resource conflicts
// 4. Implement emergency log preservation for critical events
```

#### Emergency Procedures
```cpp
// When logging system fails completely:
// 1. Preserve critical flight data in emergency buffers
// 2. Switch to minimal telemetry-only mode
// 3. Enable enhanced real-time monitoring
// 4. Document failure mode for post-flight analysis
// 5. Implement safe flight mode if logging is safety-critical
```

## Conclusion

The AP_Logger system's reliability is crucial for flight safety, performance analysis, and regulatory compliance. This troubleshooting guide provides systematic approaches to identify, diagnose, and resolve common issues. When in doubt, prioritize flight safety over data collection - a safely completed flight with minimal logging is preferable to a compromised mission due to logging system issues.

For additional support:
- Consult the ArduPilot community forums for specific hardware configurations
- Review flight controller documentation for platform-specific logging capabilities  
- Consider professional support for safety-critical applications requiring guaranteed logging performance

**Always test logging system changes thoroughly in simulation before deploying to operational vehicles.**