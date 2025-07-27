# AP_HAL::WSPIDevice API Reference

## Overview

The Wide SPI (WSPI) device interface provides comprehensive support for high-speed multi-lane SPI operations including QuadSPI and OctoSPI protocols. This interface enables direct communication with advanced SPI memory devices, flash storage chips, and other peripherals that support multi-lane data transfer modes for enhanced bandwidth and performance.

**Key Features:**
- QuadSPI (4-lane) and OctoSPI (8-lane) protocol support
- Command phase programming with complex instruction sequences
- Configurable address, alternate, and data phases
- DDR (Double Data Rate) operation support
- Memory-mapped execution in place (XIP) capabilities
- Busy status polling and semaphore-based synchronization
- Hardware abstraction across multiple embedded platforms

## Architecture Overview

```mermaid
classDiagram
    Device <|-- WSPIDevice
    WSPIDevice --> CommandHeader
    WSPIDeviceManager --> WSPIDevice
    
    class Device {
        +BusType bus_type()
        +transfer()
        +get_semaphore()
        +set_cmd_header()
    }
    
    class WSPIDevice {
        +transfer()
        +set_cmd_header()
        +is_busy()
        +get_semaphore()
        #_trx_flags
    }
    
    class WSPIDeviceManager {
        +get_device()
        +get_count()
        +get_device_name()
    }
    
    class CommandHeader {
        +cmd : uint32_t
        +cfg : uint32_t
        +addr : uint32_t
        +alt : uint32_t
        +dummy : uint32_t
    }
```

## Configuration Constants

### QuadSPI Configuration (HAL_USE_QUADSPI)

The QuadSPI configuration constants define bit field masks and values for configuring 4-lane SPI operations:

#### Command Phase Configuration
```cpp
constexpr uint32_t CFG_CMD_MODE_MASK        = (3LU << 8LU);   // Command mode mask
constexpr uint32_t CFG_CMD_MODE_NONE        = (0LU << 8LU);   // No command phase
constexpr uint32_t CFG_CMD_MODE_ONE_LINE    = (1LU << 8LU);   // Single-lane command
constexpr uint32_t CFG_CMD_MODE_TWO_LINES   = (2LU << 8LU);   // Dual-lane command
constexpr uint32_t CFG_CMD_MODE_FOUR_LINES  = (3LU << 8LU);   // Quad-lane command

constexpr uint32_t CFG_CMD_SIZE_MASK        = 0LU;            // Command size mask
constexpr uint32_t CFG_CMD_SIZE_8           = 0LU;            // 8-bit command
```

#### Address Phase Configuration
```cpp
constexpr uint32_t CFG_ADDR_MODE_MASK       = (3LU << 10LU);  // Address mode mask
constexpr uint32_t CFG_ADDR_MODE_NONE       = (0LU << 10LU);  // No address phase
constexpr uint32_t CFG_ADDR_MODE_ONE_LINE   = (1LU << 10LU);  // Single-lane address
constexpr uint32_t CFG_ADDR_MODE_TWO_LINES  = (2LU << 10LU);  // Dual-lane address
constexpr uint32_t CFG_ADDR_MODE_FOUR_LINES = (3LU << 10LU);  // Quad-lane address

constexpr uint32_t CFG_ADDR_SIZE_MASK       = (3LU << 12LU);  // Address size mask
constexpr uint32_t CFG_ADDR_SIZE_8          = (0LU << 12LU);  // 8-bit address
constexpr uint32_t CFG_ADDR_SIZE_16         = (1LU << 12LU);  // 16-bit address
constexpr uint32_t CFG_ADDR_SIZE_24         = (2LU << 12LU);  // 24-bit address
constexpr uint32_t CFG_ADDR_SIZE_32         = (3LU << 12LU);  // 32-bit address
```

#### Alternate Phase Configuration
```cpp
constexpr uint32_t CFG_ALT_MODE_MASK        = (3LU << 14LU);  // Alternate mode mask
constexpr uint32_t CFG_ALT_MODE_NONE        = (0LU << 14LU);  // No alternate phase
constexpr uint32_t CFG_ALT_MODE_ONE_LINE    = (1LU << 14LU);  // Single-lane alternate
constexpr uint32_t CFG_ALT_MODE_TWO_LINES   = (2LU << 14LU);  // Dual-lane alternate
constexpr uint32_t CFG_ALT_MODE_FOUR_LINES  = (3LU << 14LU);  // Quad-lane alternate

constexpr uint32_t CFG_ALT_DDR              = (1LU << 31LU);  // Alternate DDR mode
constexpr uint32_t CFG_ALT_SIZE_MASK        = (3LU << 16LU);  // Alternate size mask
constexpr uint32_t CFG_ALT_SIZE_8           = (0LU << 16LU);  // 8-bit alternate
constexpr uint32_t CFG_ALT_SIZE_16          = (1LU << 16LU);  // 16-bit alternate
constexpr uint32_t CFG_ALT_SIZE_24          = (2LU << 16LU);  // 24-bit alternate
constexpr uint32_t CFG_ALT_SIZE_32          = (3LU << 16LU);  // 32-bit alternate
```

#### Data Phase Configuration
```cpp
constexpr uint32_t CFG_DATA_MODE_MASK       = (3LU << 24LU);  // Data mode mask
constexpr uint32_t CFG_DATA_MODE_NONE       = (0LU << 24LU);  // No data phase
constexpr uint32_t CFG_DATA_MODE_ONE_LINE   = (1LU << 24LU);  // Single-lane data
constexpr uint32_t CFG_DATA_MODE_TWO_LINES  = (2LU << 24LU);  // Dual-lane data
constexpr uint32_t CFG_DATA_MODE_FOUR_LINES = (3LU << 24LU);  // Quad-lane data

constexpr uint32_t CFG_DATA_DDR             = (1LU << 31LU);  // Data DDR mode
constexpr uint32_t CFG_SIOO                 = (1LU << 28LU);  // Send instruction only once
```

### OctoSPI Configuration (OCTOSPI)

The OctoSPI configuration extends QuadSPI capabilities to support 8-lane operations:

#### Command Phase Configuration (OctoSPI)
```cpp
constexpr uint32_t CFG_CMD_MODE_MASK        = (7LU << 0LU);   // Command mode mask
constexpr uint32_t CFG_CMD_MODE_NONE        = (0LU << 0LU);   // No command phase
constexpr uint32_t CFG_CMD_MODE_ONE_LINE    = (1LU << 0LU);   // Single-lane command
constexpr uint32_t CFG_CMD_MODE_TWO_LINES   = (2LU << 0LU);   // Dual-lane command
constexpr uint32_t CFG_CMD_MODE_FOUR_LINES  = (3LU << 0LU);   // Quad-lane command
constexpr uint32_t CFG_CMD_MODE_EIGHT_LINES = (4LU << 0LU);   // Octo-lane command

constexpr uint32_t CFG_CMD_SIZE_MASK        = (3LU << 4LU);   // Command size mask
constexpr uint32_t CFG_CMD_SIZE_8           = (0LU << 4LU);   // 8-bit command
```

#### Extended Lane Support
OctoSPI extends all phase configurations with 8-lane support:
- Address phases support `CFG_ADDR_MODE_EIGHT_LINES`
- Alternate phases support `CFG_ALT_MODE_EIGHT_LINES`
- Data phases support `CFG_DATA_MODE_EIGHT_LINES`

## Classes

### AP_HAL::WSPIDevice

The `WSPIDevice` class extends the base `Device` class to provide Wide SPI-specific functionality for high-speed multi-lane communication with memory devices and peripherals.

**Source**: `libraries/AP_HAL/WSPIDevice.h`  
**Inheritance**: `AP_HAL::Device` → `AP_HAL::WSPIDevice`  
**Bus Type**: `BUS_TYPE_WSPI`

#### Constructor

```cpp
/**
 * @brief Constructs a Wide SPI device interface
 * 
 * @details Initializes the WSPIDevice with BUS_TYPE_WSPI bus type,
 *          preparing it for multi-lane SPI operations including
 *          QuadSPI and OctoSPI protocols.
 */
WSPIDevice()
```

**Usage Example**:
```cpp
// WSPIDevice is typically instantiated by WSPIDeviceManager
auto wspi_device = hal.wspi->get_device("external_flash");
if (wspi_device != nullptr) {
    // Device ready for WSPI operations
}
```

#### Public Methods

##### transfer()

```cpp
/**
 * @brief Performs a Wide SPI data transfer operation
 * 
 * @details Executes a complete WSPI transaction using the previously
 *          configured command header. The transfer supports various
 *          multi-lane protocols and can handle complex command sequences
 *          typical of SPI memory operations.
 * 
 * @param[in]  send      Pointer to data buffer to transmit
 * @param[in]  send_len  Number of bytes to transmit (0 for receive-only)
 * @param[out] recv      Pointer to buffer for received data
 * @param[in]  recv_len  Number of bytes to receive (0 for transmit-only)
 * 
 * @return true if transfer completed successfully, false on failure
 * 
 * @note Command header must be configured via set_cmd_header() before transfer
 * @warning Ensure device is not busy before initiating transfer
 * 
 * @see set_cmd_header(), is_busy()
 */
virtual bool transfer(const uint8_t *send, uint32_t send_len,
                      uint8_t *recv, uint32_t recv_len) override = 0;
```

**Usage Example**:
```cpp
// Read device ID from SPI flash memory
uint8_t device_id[3];
CommandHeader cmd_header;
cmd_header.cmd = 0x9F;  // JEDEC ID command
cmd_header.cfg = CFG_CMD_MODE_ONE_LINE | CFG_DATA_MODE_ONE_LINE;
cmd_header.addr = 0;
cmd_header.alt = 0;
cmd_header.dummy = 0;

wspi_device->set_cmd_header(cmd_header);
bool success = wspi_device->transfer(nullptr, 0, device_id, sizeof(device_id));
```

##### set_cmd_header()

```cpp
/**
 * @brief Configures the command header for upcoming WSPI transfers
 * 
 * @details Sets up the complete command sequence including command phase,
 *          address phase, alternate phase, and dummy cycles. This configuration
 *          defines the protocol behavior for subsequent transfer() calls.
 * 
 * @param[in] cmd_hdr Complete command header configuration
 * 
 * @note The command header remains active until explicitly changed
 * @warning Invalid configurations may cause transfer failures
 * 
 * Command Header Fields:
 * - cmd: Command byte to send during command phase
 * - cfg: Transfer configuration (lane modes, sizes, DDR settings)
 * - addr: Address value for address phase
 * - alt: Alternate bytes for alternate phase
 * - dummy: Number of dummy clock cycles between phases
 * 
 * @see AP_HAL::Device::CommandHeader
 */
virtual void set_cmd_header(const CommandHeader& cmd_hdr) override = 0;
```

**Usage Example**:
```cpp
// Configure for quad-lane page program operation
CommandHeader cmd_header;
cmd_header.cmd = 0x32;  // Quad input page program command
cmd_header.cfg = CFG_CMD_MODE_ONE_LINE |     // Command on single lane
                 CFG_ADDR_MODE_ONE_LINE |     // Address on single lane
                 CFG_ADDR_SIZE_24 |           // 24-bit address
                 CFG_DATA_MODE_FOUR_LINES;    // Data on quad lanes
cmd_header.addr = flash_address;
cmd_header.alt = 0;
cmd_header.dummy = 0;

wspi_device->set_cmd_header(cmd_header);
```

##### is_busy()

```cpp
/**
 * @brief Checks if the WSPI device is currently busy
 * 
 * @details Queries the hardware peripheral status to determine if a
 *          transfer operation is currently in progress. This is essential
 *          for proper synchronization in multi-threaded environments.
 * 
 * @return true if device is busy with ongoing transfer, false if idle
 * 
 * @note Always check busy status before initiating new transfers
 * @warning Initiating transfers while busy may cause data corruption
 * 
 * Typical busy conditions:
 * - DMA transfer in progress
 * - Hardware FIFO operations
 * - Memory device internal operations
 */
virtual bool is_busy() = 0;
```

**Usage Example**:
```cpp
// Wait for device to become available
while (wspi_device->is_busy()) {
    hal.scheduler->delay_microseconds(10);
}

// Safe to proceed with new transfer
wspi_device->transfer(data, data_len, nullptr, 0);
```

##### get_semaphore()

```cpp
/**
 * @brief Retrieves the semaphore for thread-safe WSPI access
 * 
 * @details Returns the semaphore associated with this WSPI device for
 *          coordinating access between multiple threads or interrupt
 *          contexts. Proper semaphore usage is essential for reliable
 *          multi-threaded operation.
 * 
 * @return Pointer to device semaphore for synchronization
 * 
 * @note Semaphore must be taken before any device operations
 * @warning Failing to use semaphore may cause data corruption
 * 
 * @see AP_HAL::Semaphore
 */
virtual AP_HAL::Semaphore* get_semaphore() override = 0;
```

**Usage Example**:
```cpp
// Thread-safe WSPI operation
auto sem = wspi_device->get_semaphore();
if (sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
    // Critical section - exclusive device access
    wspi_device->set_cmd_header(cmd_header);
    bool result = wspi_device->transfer(tx_data, tx_len, rx_data, rx_len);
    sem->give();
    
    if (result) {
        // Process received data
    }
}
```

#### Protected Members

```cpp
/**
 * @brief Transfer flags for WSPI-specific operations
 * 
 * @details Stores device-specific flags that modify transfer behavior.
 *          These flags may control features like DMA usage, interrupt
 *          handling, or protocol-specific optimizations.
 */
uint32_t _trx_flags;
```

### AP_HAL::WSPIDeviceManager

The `WSPIDeviceManager` class provides factory methods for creating and managing WSPI device instances across the system.

**Source**: `libraries/AP_HAL/WSPIDevice.h`

#### Public Methods

##### get_device()

```cpp
/**
 * @brief Creates or retrieves a WSPI device instance by name
 * 
 * @details Factory method that returns a WSPI device instance configured
 *          for the specified device name. The device name typically
 *          corresponds to hardware configurations defined in board
 *          definition files.
 * 
 * @param[in] name Device name string (e.g., "external_flash", "fram")
 * 
 * @return Smart pointer to WSPIDevice instance, nullptr if device not found
 * 
 * @note Device names are platform-specific and defined in HAL implementation
 * @warning Always check for nullptr before using returned device
 * 
 * Common device names:
 * - "external_flash" - External SPI NOR flash memory
 * - "fram" - Ferroelectric RAM devices
 * - "psram" - Pseudo-static RAM
 */
virtual OwnPtr<WSPIDevice> get_device(const char *name)
```

**Usage Example**:
```cpp
// Get external flash device
auto flash_device = hal.wspi->get_device("external_flash");
if (flash_device != nullptr) {
    // Configure for read operation
    CommandHeader cmd_header;
    cmd_header.cmd = 0x03;  // Read data command
    cmd_header.cfg = CFG_CMD_MODE_ONE_LINE | CFG_ADDR_MODE_ONE_LINE | 
                     CFG_ADDR_SIZE_24 | CFG_DATA_MODE_ONE_LINE;
    
    flash_device->set_cmd_header(cmd_header);
    // Device ready for operations
} else {
    // Handle device not available
    hal.console->printf("WSPI flash device not available\n");
}
```

##### get_count()

```cpp
/**
 * @brief Returns the number of registered WSPI devices
 * 
 * @details Provides the total count of WSPI devices currently
 *          registered with the device manager. This is useful
 *          for enumeration and diagnostic purposes.
 * 
 * @return Number of available WSPI devices (0 if none available)
 * 
 * @note Count includes all registered devices regardless of availability
 */
virtual uint8_t get_count() const
```

**Usage Example**:
```cpp
// Enumerate all WSPI devices
uint8_t device_count = hal.wspi->get_count();
hal.console->printf("Found %u WSPI devices:\n", device_count);

for (uint8_t i = 0; i < device_count; i++) {
    const char* device_name = hal.wspi->get_device_name(i);
    if (device_name != nullptr) {
        hal.console->printf("  [%u]: %s\n", i, device_name);
    }
}
```

##### get_device_name()

```cpp
/**
 * @brief Retrieves the name of a WSPI device by index
 * 
 * @details Returns the device name string for the device at the
 *          specified index. This enables enumeration of all
 *          available WSPI devices in the system.
 * 
 * @param[in] idx Device index (0 to get_count()-1)
 * 
 * @return Device name string, nullptr if index is invalid
 * 
 * @note Index must be less than value returned by get_count()
 * @warning Always validate index bounds before calling
 */
virtual const char *get_device_name(uint8_t idx) const
```

## Integration Examples

### High-Speed Flash Memory Operations

```cpp
/**
 * Example: High-performance flash memory read using QuadSPI
 */
class FlashMemoryInterface {
private:
    OwnPtr<WSPIDevice> flash_device;
    
public:
    bool initialize() {
        // Get flash device from WSPI manager
        flash_device = hal.wspi->get_device("external_flash");
        if (flash_device == nullptr) {
            return false;
        }
        
        // Verify device is accessible
        if (!read_device_id()) {
            return false;
        }
        
        return true;
    }
    
    bool read_device_id() {
        uint8_t device_id[3];
        CommandHeader cmd_header;
        
        // Configure JEDEC ID read command
        cmd_header.cmd = 0x9F;
        cmd_header.cfg = CFG_CMD_MODE_ONE_LINE | CFG_DATA_MODE_ONE_LINE;
        cmd_header.addr = 0;
        cmd_header.alt = 0;
        cmd_header.dummy = 0;
        
        auto sem = flash_device->get_semaphore();
        if (!sem->take(1000)) {
            return false;
        }
        
        flash_device->set_cmd_header(cmd_header);
        bool result = flash_device->transfer(nullptr, 0, device_id, sizeof(device_id));
        
        sem->give();
        
        if (result) {
            hal.console->printf("Flash ID: %02X %02X %02X\n", 
                               device_id[0], device_id[1], device_id[2]);
        }
        
        return result;
    }
    
    bool quad_read(uint32_t address, uint8_t* buffer, uint32_t length) {
        CommandHeader cmd_header;
        
        // Configure quad-lane fast read
        cmd_header.cmd = 0xEB;  // Fast read quad I/O
        cmd_header.cfg = CFG_CMD_MODE_ONE_LINE |     // Command single lane
                         CFG_ADDR_MODE_FOUR_LINES |   // Address quad lanes
                         CFG_ADDR_SIZE_24 |           // 24-bit address
                         CFG_ALT_MODE_FOUR_LINES |    // Mode bits quad lanes
                         CFG_ALT_SIZE_8 |             // 8-bit mode
                         CFG_DATA_MODE_FOUR_LINES;    // Data quad lanes
        cmd_header.addr = address;
        cmd_header.alt = 0xFF;  // Mode bits for enhanced performance
        cmd_header.dummy = 4;   // 4 dummy cycles
        
        auto sem = flash_device->get_semaphore();
        if (!sem->take(1000)) {
            return false;
        }
        
        // Wait for device ready
        while (flash_device->is_busy()) {
            hal.scheduler->delay_microseconds(1);
        }
        
        flash_device->set_cmd_header(cmd_header);
        bool result = flash_device->transfer(nullptr, 0, buffer, length);
        
        sem->give();
        
        return result;
    }
};
```

### Memory-Mapped Operations

```cpp
/**
 * Example: Execute-in-place (XIP) mode for direct code execution
 */
class XIPFlashInterface {
private:
    OwnPtr<WSPIDevice> flash_device;
    void* xip_memory_map;
    
public:
    bool enter_xip_mode() {
        CommandHeader cmd_header;
        
        // Configure for memory-mapped access
        cmd_header.cmd = 0xEB;  // Fast read quad I/O
        cmd_header.cfg = CFG_CMD_MODE_ONE_LINE |
                         CFG_ADDR_MODE_FOUR_LINES |
                         CFG_ADDR_SIZE_24 |
                         CFG_ALT_MODE_FOUR_LINES |
                         CFG_ALT_SIZE_8 |
                         CFG_DATA_MODE_FOUR_LINES |
                         CFG_SIOO;  // Send instruction only once
        cmd_header.addr = 0;
        cmd_header.alt = 0xA0;  // XIP mode bits
        cmd_header.dummy = 4;
        
        auto sem = flash_device->get_semaphore();
        if (!sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
            return false;
        }
        
        flash_device->set_cmd_header(cmd_header);
        bool result = flash_device->enter_xip_mode(&xip_memory_map);
        
        sem->give();
        
        if (result && xip_memory_map != nullptr) {
            hal.console->printf("XIP mode enabled, mapped at %p\n", xip_memory_map);
            return true;
        }
        
        return false;
    }
    
    void exit_xip_mode() {
        if (xip_memory_map != nullptr) {
            auto sem = flash_device->get_semaphore();
            if (sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
                flash_device->exit_xip_mode();
                sem->give();
                xip_memory_map = nullptr;
            }
        }
    }
    
    // Direct memory access to flash contents
    const uint8_t* get_memory_pointer(uint32_t offset) {
        if (xip_memory_map != nullptr) {
            return static_cast<const uint8_t*>(xip_memory_map) + offset;
        }
        return nullptr;
    }
};
```

## Error Handling and Best Practices

### Synchronization Patterns

```cpp
/**
 * Safe WSPI operation with timeout handling
 */
bool safe_wspi_operation(WSPIDevice* device, 
                        const CommandHeader& cmd_header,
                        const uint8_t* tx_data, uint32_t tx_len,
                        uint8_t* rx_data, uint32_t rx_len) {
    
    // Get semaphore with timeout
    auto sem = device->get_semaphore();
    if (!sem->take(1000)) {  // 1000ms timeout
        hal.console->printf("WSPI: Failed to acquire semaphore\n");
        return false;
    }
    
    // Check device availability
    uint32_t busy_timeout = 1000;  // 1ms timeout for busy check
    while (device->is_busy() && busy_timeout > 0) {
        hal.scheduler->delay_microseconds(1);
        busy_timeout--;
    }
    
    if (busy_timeout == 0) {
        hal.console->printf("WSPI: Device busy timeout\n");
        sem->give();
        return false;
    }
    
    // Configure and execute transfer
    device->set_cmd_header(cmd_header);
    bool result = device->transfer(tx_data, tx_len, rx_data, rx_len);
    
    // Always release semaphore
    sem->give();
    
    if (!result) {
        hal.console->printf("WSPI: Transfer failed\n");
    }
    
    return result;
}
```

### Performance Optimization

```cpp
/**
 * Optimized bulk data transfer using DDR mode
 */
bool high_speed_bulk_read(WSPIDevice* device, uint32_t address, 
                         uint8_t* buffer, uint32_t length) {
    
    CommandHeader cmd_header;
    
    // Configure for maximum performance
    cmd_header.cmd = 0xED;  // DDR quad I/O read
    cmd_header.cfg = CFG_CMD_MODE_ONE_LINE |
                     CFG_ADDR_MODE_FOUR_LINES |
                     CFG_ADDR_SIZE_32 |           // 32-bit addressing
                     CFG_ALT_MODE_FOUR_LINES |
                     CFG_ALT_SIZE_8 |
                     CFG_ALT_DDR |                // DDR alternate phase
                     CFG_DATA_MODE_FOUR_LINES |
                     CFG_DATA_DDR;                // DDR data phase
    cmd_header.addr = address;
    cmd_header.alt = 0xFF;
    cmd_header.dummy = 6;  // Additional dummy cycles for DDR
    
    return safe_wspi_operation(device, cmd_header, nullptr, 0, buffer, length);
}
```

## Platform-Specific Considerations

### STM32 QUADSPI/OCTOSPI Integration

The WSPI interface integrates with STM32 QUADSPI and OCTOSPI peripherals:

- **Memory Mapping**: Direct memory access through AHB interface
- **DMA Support**: High-performance transfers with DMA assistance
- **Interrupt Handling**: Asynchronous operation with completion callbacks
- **Clock Configuration**: Peripheral clock optimization for maximum bandwidth

### ChibiOS Integration

WSPI devices integrate with ChibiOS HAL drivers:

- **Thread Safety**: Built-in synchronization with ChibiOS semaphores
- **Power Management**: Integration with STM32 low-power modes
- **Error Handling**: ChibiOS error reporting and recovery mechanisms

## Related Documentation

- [Device.md](Device.md) - Base device interface and common functionality
- [HAL Architecture](../architecture/HAL.md) - Hardware abstraction layer overview
- [Memory Management](../guides/memory.md) - Memory device integration patterns
- [Platform Integration](../platforms/stm32.md) - STM32-specific WSPI implementation

## References

**Source Files**:
- `libraries/AP_HAL/WSPIDevice.h` - WSPI interface definitions
- `libraries/AP_HAL/Device.h` - Base device class implementation
- `libraries/AP_HAL_ChibiOS/WSPIDevice.cpp` - ChibiOS WSPI implementation
- `libraries/AP_HAL_ChibiOS/WSPIDevice.h` - ChibiOS-specific WSPI extensions

**Technical Standards**:
- JEDEC Standard JESD216 - Serial Flash Discoverable Parameters (SFDP)
- JEDEC Standard JESD251 - Unified Flash Storage (UFS) specification
- STMicroelectronics Application Note AN4760 - QUADSPI interface usage
- ARM® AMBA® AXI and ACE Protocol Specification for memory mapping

**Hardware References**:
- STM32H7xx Reference Manual - OCTOSPI peripheral documentation
- STM32F7xx Reference Manual - QUADSPI peripheral documentation
- W25Q256JV Datasheet - Example Quad SPI NOR Flash implementation
- IS25LP256D Datasheet - Example Octal SPI NOR Flash implementation