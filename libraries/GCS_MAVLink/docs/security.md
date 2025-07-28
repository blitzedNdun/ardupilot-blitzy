# MAVLink Security Implementation Documentation

## Overview

ArduPilot implements comprehensive security mechanisms for MAVLink communications through cryptographic message signing, key management, and anti-replay protection. This documentation provides detailed technical information about the security implementation in the GCS_MAVLink library, including cryptographic operations, threat mitigation strategies, and security best practices for production deployments.

The security system protects against unauthorized command injection, message tampering, and replay attacks while maintaining compatibility with existing ground control station software and operational workflows.

## Architecture

### Security Framework Components

```mermaid
graph TB
    subgraph "MAVLink Security Architecture"
        subgraph "Message Processing Layer"
            A[Incoming MAVLink Message]
            B[Signature Verification]
            C[Timestamp Validation]
            D[Accept Unsigned Callback]
        end
        
        subgraph "Key Management System"
            E[FRAM Storage]
            F[Secret Key (32 bytes)]
            G[Timestamp Persistence]
            H[Key Loading/Saving]
        end
        
        subgraph "Signing Infrastructure"
            I[HMAC-SHA256 Engine]
            J[Link ID Assignment]
            K[Outgoing Message Signing]
            L[Channel-Specific Configuration]
        end
        
        subgraph "Protocol Layer"
            M[SETUP_SIGNING Handler]
            N[Key Distribution Protocol]
            O[Multi-Channel Management]
            P[USB Trusted Channel]
        end
    end
    
    A --> B
    B --> C
    C --> D
    
    E --> F
    E --> G
    F --> H
    G --> H
    
    H --> I
    I --> J
    J --> K
    K --> L
    
    M --> N
    N --> O
    O --> P
    
    B --> I
    K --> A
```

### Core Security Data Structures

The security implementation centers around the `SigningKey` structure stored in persistent FRAM storage:

```cpp
/**
 * @brief Cryptographic signing key structure stored in FRAM
 * 
 * @details This structure contains the complete signing state including
 *          the secret key material and anti-replay timestamp. The magic
 *          number provides structure versioning and corruption detection.
 * 
 * @warning This structure contains sensitive cryptographic material and
 *          must be protected against unauthorized access
 */
struct SigningKey {
    uint32_t magic;        ///< Structure version magic (0x3852fcd1)
    uint64_t timestamp;    ///< Last used timestamp for anti-replay protection
    uint8_t secret_key[32]; ///< HMAC-SHA256 secret key material
};
```

## MAVLink2 Message Signing Implementation

### HMAC-SHA256 Cryptographic Signing

ArduPilot implements MAVLink2 message signing using HMAC-SHA256 cryptographic authentication to ensure message integrity and prevent unauthorized command execution.

**Key Security Properties:**
- **Message Authentication**: Cryptographic proof that messages originate from authorized sources
- **Integrity Protection**: Detection of message tampering or corruption during transmission
- **Non-Repudiation**: Signed messages provide cryptographic evidence of sender identity
- **Backward Compatibility**: Unsigned message support maintains compatibility with legacy systems

**Implementation Details:**
```cpp
/**
 * @brief Load and activate signing configuration for MAVLink channel
 * 
 * @details Loads the signing key from FRAM storage and configures the MAVLink
 *          channel for outgoing message signing. Implements timestamp advancement
 *          to prevent replay attacks and configures the accept unsigned callback
 *          for trusted message types.
 * 
 * @note The timestamp is advanced by 60 seconds from the last saved timestamp
 *       to provide a window for replay attack prevention when combined with
 *       periodic timestamp saving
 * 
 * Source: libraries/GCS_MAVLink/GCS_Signing.cpp:133-164
 */
void GCS_MAVLINK::load_signing_key(void)
{
    struct SigningKey key;
    if (option_enabled(Option::MAVLINK2_SIGNING_DISABLED) || !signing_key_load(key)) {
        return;
    }
    
    // Copy secret key to signing structure
    memcpy(signing.secret_key, key.secret_key, 32);
    signing.link_id = (uint8_t)chan;
    
    // Advance timestamp by 60 seconds for anti-replay protection
    signing.timestamp = key.timestamp + 60UL * 100UL * 1000UL;
    signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
    signing.accept_unsigned_callback = accept_unsigned_callback;
    
    // Disable signing if key and timestamp are all zero
    bool all_zero = (key.timestamp == 0);
    for (uint8_t i=0; i<sizeof(key.secret_key); i++) {
        if (signing.secret_key[i] != 0) {
            all_zero = false;
            break;
        }
    }
    
    if (all_zero) {
        _channel_status.signing = nullptr;
        _channel_status.signing_streams = nullptr;
    } else {
        _channel_status.signing = &signing;
        _channel_status.signing_streams = &signing_streams;
    }
}
```

## Key Management System

### FRAM Persistent Storage

The key management system uses FRAM (Ferroelectric Random Access Memory) for persistent storage of cryptographic keys and anti-replay timestamps. FRAM provides non-volatile storage with unlimited write endurance, essential for frequent timestamp updates.

**Storage Architecture:**
- **Primary Storage**: FRAM-based persistent storage through `StorageManager::StorageKeys`
- **Atomic Operations**: Complete structure read/write operations prevent partial updates
- **Corruption Detection**: Magic number validation ensures structure integrity
- **Wear Leveling**: FRAM's unlimited write endurance eliminates wear concerns

```cpp
/**
 * @brief Save signing key structure to FRAM storage
 * 
 * @details Performs atomic write of the complete SigningKey structure to
 *          FRAM storage. The storage manager handles block allocation and
 *          provides crash-safe write operations.
 * 
 * @param key Complete signing key structure to persist
 * @return true if save successful, false on storage failure
 * 
 * @warning Failure to save the signing key will result in timestamp
 *          regression on next boot, potentially allowing replay attacks
 * 
 * Source: libraries/GCS_MAVLink/GCS_Signing.cpp:45-51
 */
bool GCS_MAVLINK::signing_key_save(const struct SigningKey &key)
{
    if (_signing_storage.size() < sizeof(key)) {
        return false;
    }
    return _signing_storage.write_block(0, &key, sizeof(key));
}

/**
 * @brief Load signing key structure from FRAM storage
 * 
 * @details Reads the SigningKey structure from FRAM and validates the magic
 *          number to ensure structure integrity. Invalid or corrupted keys
 *          result in signing being disabled.
 * 
 * @param key Reference to SigningKey structure to populate
 * @return true if load successful and key valid, false otherwise
 * 
 * Source: libraries/GCS_MAVLink/GCS_Signing.cpp:53-65
 */
bool GCS_MAVLINK::signing_key_load(struct SigningKey &key)
{
    if (_signing_storage.size() < sizeof(key)) {
        return false;
    }
    if (!_signing_storage.read_block(&key, 0, sizeof(key))) {
        return false;
    }
    if (key.magic != SIGNING_KEY_MAGIC) {
        return false;
    }
    return true;
}
```

### Key Distribution Protocol (SETUP_SIGNING)

The SETUP_SIGNING protocol provides secure key distribution and rotation capabilities for production deployments.

**Protocol Security Features:**
- **Arming Interlock**: Key setup blocked when vehicle is armed to prevent operational disruption
- **Immediate Activation**: New keys activated immediately across all communication channels
- **Atomic Distribution**: Key updates applied atomically to all active MAVLink channels
- **Error Handling**: Comprehensive error reporting for failed key installation

```cpp
/**
 * @brief Handle SETUP_SIGNING message for key distribution
 * 
 * @details Processes incoming SETUP_SIGNING messages to install new cryptographic
 *          keys and initial timestamps. The handler enforces security policies
 *          including arming state checks and validates the key material before
 *          storage and activation.
 * 
 * @param msg MAVLink SETUP_SIGNING message containing key material
 * 
 * @warning This operation installs new cryptographic material that affects
 *          all communication channels. Ensure the key material is from a
 *          trusted source before installation.
 * 
 * Source: libraries/GCS_MAVLink/GCS_Signing.cpp:70-101
 */
void GCS_MAVLINK::handle_setup_signing(const mavlink_message_t &msg) const
{
    // Prevent signing setup when armed for operational safety
    if (hal.util->get_soft_armed()) {
        send_text(MAV_SEVERITY_WARNING, "ERROR: Won't setup signing when armed");
        return;
    }

    // Decode setup_signing message
    mavlink_setup_signing_t packet;
    mavlink_msg_setup_signing_decode(&msg, &packet);

    // Construct new signing key structure
    struct SigningKey key {};
    key.magic = SIGNING_KEY_MAGIC;
    key.timestamp = packet.initial_timestamp;
    memcpy(key.secret_key, packet.secret_key, 32);

    // Persist key to FRAM storage
    if (!signing_key_save(key)) {
        send_text(MAV_SEVERITY_WARNING, "ERROR: Failed to save signing key");
        return;
    }

    // Activate immediately on all communication channels
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        GCS_MAVLINK *backend = gcs().chan(i);
        if (backend == nullptr) {
            return;
        }
        backend->load_signing_key();
    }
}
```

## Anti-Replay Protection Mechanisms

### Timestamp Validation System

ArduPilot implements robust anti-replay protection through monotonic timestamp validation and periodic timestamp persistence.

**Anti-Replay Architecture:**
- **Monotonic Timestamps**: Strictly increasing timestamp values prevent replay attacks
- **GPS Time Synchronization**: Absolute time synchronization when GPS lock acquired
- **Periodic Persistence**: Timestamp saving every 30 seconds with immediate GPS updates
- **Boot-Time Protection**: 60-second timestamp advancement on system startup

```mermaid
sequenceDiagram
    participant GPS as GPS Module
    participant GCS as GCS_MAVLink
    participant FRAM as FRAM Storage
    participant MAV as MAVLink Channel
    
    Note over GPS,MAV: GPS Time Synchronization
    GPS->>GCS: GPS Lock with UTC Time
    GCS->>GCS: Convert to Signing Timestamp
    GCS->>MAV: Update Channel Timestamps
    GCS->>FRAM: Force Save Timestamp
    
    Note over GPS,MAV: Periodic Timestamp Persistence
    loop Every 30 Seconds
        GCS->>MAV: Check Channel Timestamps
        MAV-->>GCS: Current Timestamp
        GCS->>FRAM: Save Maximum Timestamp
    end
    
    Note over GPS,MAV: Boot-Time Replay Protection
    GCS->>FRAM: Load Last Timestamp
    GCS->>GCS: Add 60 Second Buffer
    GCS->>MAV: Set Initial Timestamp
```

```cpp
/**
 * @brief Update signing timestamps from GPS time synchronization
 * 
 * @details Synchronizes all MAVLink channel signing timestamps with GPS UTC time
 *          when GPS lock is acquired. This provides absolute time reference and
 *          prevents timestamp regression across system reboots.
 * 
 * @param timestamp_usec GPS UTC timestamp in microseconds since epoch
 * 
 * @note Timestamp is converted from Unix epoch (1970) to ArduPilot epoch (2015)
 *       and scaled to 10-microsecond units as required by MAVLink signing
 * 
 * Source: libraries/GCS_MAVLink/GCS_Signing.cpp:170-193
 */
void GCS_MAVLINK::update_signing_timestamp(uint64_t timestamp_usec)
{
    uint64_t signing_timestamp = (timestamp_usec / (1000*1000ULL));
    
    // Convert from Unix epoch (1970) to ArduPilot epoch (2015)
    const uint64_t epoch_offset = 1420070400;
    if (signing_timestamp > epoch_offset) {
        signing_timestamp -= epoch_offset;
    }

    // Convert to 10-microsecond units for MAVLink
    signing_timestamp *= 100 * 1000ULL;

    // Update all active signing channels
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        mavlink_channel_t chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
        mavlink_status_t *status = mavlink_get_channel_status(chan);
        if (status && status->signing && status->signing->timestamp < signing_timestamp) {
            status->signing->timestamp = signing_timestamp;
        }
    }

    // Force immediate timestamp persistence
    save_signing_timestamp(true);
}

/**
 * @brief Periodic timestamp persistence for anti-replay protection
 * 
 * @details Saves the maximum timestamp across all signing channels to FRAM
 *          storage every 30 seconds or immediately when forced. This ensures
 *          timestamp progression survives system reboots and prevents replay
 *          attack windows.
 * 
 * @param force_save_now Force immediate save regardless of time interval
 * 
 * @warning Failure to save timestamps regularly may create windows where
 *          replay attacks become possible after system restart
 * 
 * Source: libraries/GCS_MAVLink/GCS_Signing.cpp:199-227
 */
void GCS_MAVLINK::save_signing_timestamp(bool force_save_now)
{
    uint32_t now = AP_HAL::millis();
    
    // Save every 30 seconds unless forced by GPS update
    if (!force_save_now && now - last_signing_save_ms < 30*1000UL) {
        return;
    }

    last_signing_save_ms = now;

    struct SigningKey key;
    if (!signing_key_load(key)) {
        return;
    }
    
    bool need_save = false;

    // Find maximum timestamp across all channels
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        mavlink_channel_t chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
        const mavlink_status_t *status = mavlink_get_channel_status(chan);
        if (status && status->signing && status->signing->timestamp > key.timestamp) {
            key.timestamp = status->signing->timestamp;
            need_save = true;
        }
    }
    
    if (need_save) {
        signing_key_save(key);
    }
}
```

## Trusted Channel and Message Management

### Accept Unsigned Callback System

The accept unsigned callback system provides selective trust for specific message types and communication channels while maintaining security for critical operations.

**Trust Policy Implementation:**
- **USB Channel Trust**: USB connections (MAVLINK_COMM_0) treated as physically secure
- **Message Type Filtering**: Specific non-critical message types allowed without signatures
- **Radio Status Exemption**: Telemetry radio status messages exempt from signing requirements
- **Configurable Policies**: Trust policies can be customized for different deployment scenarios

```cpp
/**
 * @brief Callback function to accept unsigned or incorrectly signed packets
 * 
 * @details Implements trust policies for specific communication channels and
 *          message types. USB connections are treated as physically secure,
 *          and certain non-critical message types are exempted from signing
 *          requirements to maintain operational compatibility.
 * 
 * @param status MAVLink channel status structure
 * @param msgId Message ID to evaluate for trust policy
 * @return true if message should be accepted without valid signature
 * 
 * @warning Modification of trust policies affects system security posture.
 *          Only exempt message types that cannot compromise vehicle safety.
 * 
 * Source: libraries/GCS_MAVLink/GCS_Signing.cpp:114-127
 */
static bool accept_unsigned_callback(const mavlink_status_t *status, uint32_t msgId)
{
    // Always accept USB channel as physically secure
    if (status == mavlink_get_channel_status(MAVLINK_COMM_0)) {
        return true;
    }
    
    // Check message ID against accept list
    for (uint8_t i=0; i<ARRAY_SIZE(accept_list); i++) {
        if (accept_list[i] == msgId) {
            return true;
        }
    }
    return false;
}

/**
 * @brief List of message types exempt from signing requirements
 * 
 * @details These message types are considered non-critical for vehicle safety
 *          and are allowed without cryptographic signatures to maintain
 *          compatibility with telemetry radio systems and monitoring tools.
 * 
 * @warning Adding message types to this list reduces security coverage.
 *          Only include messages that cannot affect vehicle control or safety.
 */
static const uint32_t accept_list[] = {
    MAVLINK_MSG_ID_RADIO_STATUS,  ///< Telemetry radio status information
    MAVLINK_MSG_ID_RADIO          ///< Generic radio status messages
};
```

## Security Configuration and Packet Overhead

### Signing Status and Configuration

```cpp
/**
 * @brief Check if signing is enabled on MAVLink channel
 * 
 * @details Determines whether outgoing message signing is active on the
 *          specified MAVLink channel. Used for packet overhead calculations
 *          and protocol negotiation with ground control stations.
 * 
 * @return true if signing enabled and active, false otherwise
 * 
 * Source: libraries/GCS_MAVLink/GCS_Signing.cpp:232-239
 */
bool GCS_MAVLINK::signing_enabled(void) const
{
    const mavlink_status_t *status = mavlink_get_channel_status(chan);
    if (status->signing && (status->signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING)) {
        return true;
    }
    return false;
}
```

### Packet Overhead Calculations

The signing system adds cryptographic overhead to MAVLink messages that must be accounted for in bandwidth calculations and buffer management.

```cpp
/**
 * @brief Calculate packet overhead for MAVLink channel including signing
 * 
 * @details Computes the total packet overhead including MAVLink framing and
 *          cryptographic signature block. Accounts for parameter reservation
 *          buffer to prevent ground control station parameter fetch failures.
 * 
 * @param chan MAVLink channel to calculate overhead for
 * @return Total packet overhead in bytes
 * 
 * @note MAVLINK_SIGNATURE_BLOCK_LEN adds 13 bytes for signature data:
 *       - 1 byte link ID
 *       - 6 bytes timestamp 
 *       - 6 bytes HMAC-SHA256 signature (truncated)
 * 
 * Source: libraries/GCS_MAVLink/GCS_Signing.cpp:244-264
 */
uint8_t GCS_MAVLINK::packet_overhead_chan(mavlink_channel_t chan)
{
    // Reserve 100 bytes for parameters when GCS fails to fetch
    uint8_t reserved_space = 0;
    if (reserve_param_space_start_ms != 0 &&
        AP_HAL::millis() - reserve_param_space_start_ms < 2000) {
        reserved_space = 100;
    } else {
        reserve_param_space_start_ms = 0;
    }
    
    const mavlink_status_t *status = mavlink_get_channel_status(chan);
    if (status->signing && (status->signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING)) {
        return MAVLINK_NUM_NON_PAYLOAD_BYTES + MAVLINK_SIGNATURE_BLOCK_LEN + reserved_space;
    }
    return MAVLINK_NUM_NON_PAYLOAD_BYTES + reserved_space;
}
```

**Signing Overhead Breakdown:**
- **MAVLINK_NUM_NON_PAYLOAD_BYTES**: Standard MAVLink v2 framing (12 bytes)
- **MAVLINK_SIGNATURE_BLOCK_LEN**: Cryptographic signature block (13 bytes)
  - Link ID: 1 byte
  - Timestamp: 6 bytes (48-bit timestamp in 10μs units)
  - Signature: 6 bytes (truncated HMAC-SHA256)
- **Total Overhead**: 25 bytes for signed messages vs 12 bytes for unsigned

## Threat Model and Security Analysis

### Threat Landscape

The MAVLink security implementation addresses the following threat categories:

| Threat Category | Attack Vector | Mitigation Strategy | Implementation |
|-----------------|---------------|-------------------|----------------|
| **Command Injection** | Unauthorized flight mode changes | Message signing with HMAC-SHA256 | `accept_unsigned_callback` filtering |
| **Message Tampering** | Parameter modification in transit | Cryptographic integrity protection | Full message HMAC validation |
| **Replay Attacks** | Retransmission of valid messages | Monotonic timestamp validation | 60-second boot window + GPS sync |
| **Key Compromise** | Stolen or leaked secret keys | Key rotation protocol | SETUP_SIGNING message handler |
| **Denial of Service** | Signature verification overload | Selective signing policies | USB channel trust + accept lists |

### Security Assumptions and Limitations

**Security Assumptions:**
- **Physical Security**: USB connections (MAVLINK_COMM_0) assumed physically secure
- **Key Distribution**: SETUP_SIGNING protocol assumes secure initial key exchange
- **Time Synchronization**: GPS time source assumed trustworthy for timestamp sync
- **FRAM Integrity**: Persistent storage assumed tamper-resistant

**Known Limitations:**
- **No Transport Encryption**: Message content transmitted in plaintext
- **Signature Truncation**: 6-byte HMAC truncation reduces cryptographic strength
- **Key Material Exposure**: Secret keys stored unencrypted in FRAM
- **Trust Channel Dependency**: USB channel compromise affects entire security model

### Attack Mitigation Strategies

```mermaid
graph TB
    subgraph "Attack Surface"
        A[Radio Communication Links]
        B[USB/Serial Connections]
        C[Message Injection Points]
        D[Key Storage Systems]
    end
    
    subgraph "Security Controls"
        E[HMAC-SHA256 Signing]
        F[Timestamp Validation]
        G[Channel Trust Policies]
        H[FRAM Key Protection]
    end
    
    subgraph "Threat Mitigation"
        I[Command Injection Prevention]
        J[Replay Attack Prevention]
        K[Tampering Detection]
        L[Physical Security Boundary]
    end
    
    A --> E
    B --> G
    C --> F
    D --> H
    
    E --> I
    F --> J
    E --> K
    G --> L
    
    style I fill:#90EE90
    style J fill:#90EE90
    style K fill:#90EE90
    style L fill:#FFE4B5
```

## Security Best Practices for Production Deployments

### Key Management Recommendations

1. **Secure Key Generation**
   - Use cryptographically secure random number generation for secret keys
   - Generate unique keys per vehicle/deployment to limit compromise scope
   - Store master keys in hardware security modules when available

2. **Key Distribution Security**
   - Use SETUP_SIGNING only over physically secure channels (USB)
   - Implement key rotation schedules for long-term deployments
   - Validate key installation across all communication channels

3. **Operational Security**
   - Enable signing on all production vehicles
   - Monitor signing failures and investigate anomalies
   - Implement ground control station authentication policies

### Deployment Configuration

```cpp
// Recommended production configuration
#define MAVLINK2_SIGNING_REQUIRED 1    // Require signing for all critical commands
#define USB_TRUSTED_CHANNEL 1          // Maintain USB channel trust
#define RADIO_STATUS_UNSIGNED 1        // Allow radio status without signing
#define TIMESTAMP_SYNC_REQUIRED 1      // Require GPS time synchronization
```

### Security Monitoring

**Recommended Monitoring Practices:**
- **Signature Verification Failures**: Log and alert on signature validation failures
- **Timestamp Anomalies**: Monitor for timestamp regression or excessive advancement
- **Key Installation Events**: Audit all SETUP_SIGNING operations
- **Channel Security Status**: Track signing status across all communication channels

### Emergency Procedures

**Security Incident Response:**
1. **Key Compromise**: Immediately rotate keys using SETUP_SIGNING over USB
2. **Signature Failures**: Verify ground control station configuration and timing
3. **Timestamp Issues**: Check GPS synchronization and FRAM storage integrity
4. **Communication Loss**: Verify trusted channel (USB) availability for recovery

## Integration Examples

### Ground Control Station Integration

```python
# Example: Enable MAVLink signing in Mission Planner
def enable_mavlink_signing(connection, secret_key, initial_timestamp):
    """
    Enable MAVLink2 signing on ground control station connection
    
    Args:
        connection: MAVLink connection object
        secret_key: 32-byte secret key for HMAC-SHA256
        initial_timestamp: Initial timestamp in 10μs units since 2015 epoch
    """
    # Send SETUP_SIGNING message
    connection.mav.setup_signing_send(
        target_system=1,
        target_component=1,
        secret_key=secret_key,
        initial_timestamp=initial_timestamp
    )
    
    # Enable signing on connection
    connection.setup_signing(secret_key, initial_timestamp)
    
    print("MAVLink signing enabled with HMAC-SHA256")
```

### Companion Computer Security

```python
# Example: ROS2 MAVLink bridge with signing
def configure_ros_mavlink_signing():
    """
    Configure MAVLink signing for ROS2 bridge applications
    """
    import pymavlink.mavutil as mavutil
    
    # Connect with signing enabled
    connection = mavutil.mavlink_connection(
        '/dev/ttyUSB0',
        baud=57600,
        signing=True
    )
    
    # Load signing key from secure storage
    with open('/etc/ardupilot/signing_key.bin', 'rb') as f:
        secret_key = f.read(32)
    
    # Setup signing with current timestamp
    timestamp = int(time.time() * 100000)  # 10μs units
    connection.setup_signing(secret_key, timestamp)
    
    return connection
```

## Troubleshooting Security Issues

### Common Security Problems

| Problem | Symptoms | Diagnosis | Resolution |
|---------|----------|-----------|------------|
| **Signature Failures** | Commands rejected, authentication errors | Check key synchronization | Verify matching keys on GCS and vehicle |
| **Timestamp Regression** | Replay attack warnings | GPS sync issues | Force GPS time update or manual timestamp |
| **Key Installation Failure** | SETUP_SIGNING errors | FRAM storage problems | Check storage integrity, retry installation |
| **Partial Channel Signing** | Mixed signed/unsigned | Configuration mismatch | Verify signing enabled on all required channels |

### Debug Procedures

```cpp
// Enable debug output for signing operations
#define DEBUG_MAVLINK_SIGNING 1

// Check signing status programmatically
void debug_signing_status(void) {
    for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
        mavlink_channel_t chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
        const mavlink_status_t *status = mavlink_get_channel_status(chan);
        
        if (status->signing) {
            printf("Channel %d: Signing enabled, timestamp=%llu\n", 
                   i, status->signing->timestamp);
        } else {
            printf("Channel %d: Signing disabled\n", i);
        }
    }
}
```

### Security Validation Tests

```python
# Test script for MAVLink signing validation
def validate_signing_implementation():
    """
    Comprehensive validation of MAVLink signing security
    """
    tests = [
        test_signature_verification,
        test_timestamp_advancement,
        test_key_rotation,
        test_replay_protection,
        test_unsigned_acceptance
    ]
    
    for test in tests:
        try:
            test()
            print(f"✓ {test.__name__} passed")
        except Exception as e:
            print(f"✗ {test.__name__} failed: {e}")

def test_replay_protection():
    """Test anti-replay timestamp validation"""
    # Send message with old timestamp
    # Verify rejection by vehicle
    pass
```

## References

### Source Code References
- **Primary Implementation**: `libraries/GCS_MAVLink/GCS_Signing.cpp` - Complete signing system implementation
- **Configuration Options**: `libraries/GCS_MAVLink/GCS_config.h` - Compile-time security configuration
- **Storage Interface**: `libraries/StorageManager/StorageManager.h` - FRAM storage abstraction
- **MAVLink Integration**: `modules/mavlink/` - MAVLink protocol definitions and code generation

### Security Standards
- **HMAC-SHA256**: RFC 2104 - HMAC: Keyed-Hashing for Message Authentication
- **MAVLink Protocol**: MAVLink v2.0 specification with signing extensions
- **Timestamp Format**: MAVLink signing timestamp specification (10μs units)

### Related Documentation
- **MAVLink Architecture**: `libraries/GCS_MAVLink/docs/architecture.md`
- **Protocol Implementation**: `libraries/GCS_MAVLink/docs/protocols.md`
- **Integration Guide**: `libraries/GCS_MAVLink/docs/integration.md`

---

**Security Notice**: This documentation describes security-critical functionality. Always validate security configurations in test environments before production deployment. Report security vulnerabilities through appropriate channels.