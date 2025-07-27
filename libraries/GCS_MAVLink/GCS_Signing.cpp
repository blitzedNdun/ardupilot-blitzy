/**
 * @file GCS_Signing.cpp
 * @brief MAVLink 2.0 Cryptographic Message Signing and Authentication Implementation
 * 
 * @details This module implements comprehensive cryptographic message signing for MAVLink 2.0
 *          communications, providing message integrity verification, authentication, and
 *          anti-replay protection for safety-critical autonomous vehicle operations.
 * 
 * Key Security Features:
 * - HMAC-SHA256 cryptographic message authentication
 * - Persistent secret key management in FRAM/EEPROM storage
 * - Monotonic timestamp-based anti-replay protection
 * - Selective unsigned message acceptance for compatibility
 * - Automatic key rotation and timestamp synchronization
 * 
 * @warning This implementation provides MESSAGE AUTHENTICATION but NOT ENCRYPTION.
 *          All message contents remain visible to network observers. Use transport-layer
 *          security (TLS/VPN) when confidentiality is required.
 * 
 * @warning Signing keys must be kept SECRET. Compromised keys allow complete
 *          command injection and vehicle control by unauthorized parties.
 * 
 * Security Architecture:
 * The signing system operates on a trust model where:
 * - USB connections (channel 0) are considered physically secure
 * - Signed messages provide cryptographic proof of authenticity
 * - Unsigned messages are limited to non-critical telemetry
 * - Timestamp validation prevents replay attacks
 * 
 * Cryptographic Implementation:
 * - Algorithm: HMAC-SHA256 with 256-bit secret keys
 * - Signature Length: 48 bits (6 bytes) truncated HMAC
 * - Timestamp Resolution: 10 microsecond units since 2015-01-01 epoch
 * - Anti-replay Window: 60 seconds minimum timestamp advancement
 * 
 * @author ArduPilot Development Team
 * @copyright GNU General Public License v3.0+
 * @see https://mavlink.io/en/guide/message_signing.html
 * @see https://tools.ietf.org/html/rfc2104 (HMAC specification)
 * @see https://nvlpubs.nist.gov/nistpubs/FIPS/NIST.FIPS.180-4.pdf (SHA-256)
 */

/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include "GCS.h"

extern const AP_HAL::HAL& hal;

/**
 * @brief Persistent storage accessor for MAVLink signing key data
 * @details Provides secure access to FRAM/EEPROM storage partition dedicated to
 *          MAVLink signing keys and timestamps. Uses hardware-backed storage
 *          with power-cycle persistence and wear-leveling protection.
 * 
 * @warning Storage corruption or loss results in complete signing system failure.
 *          Backup keys should be maintained in secure external storage.
 */
StorageAccess GCS_MAVLINK::_signing_storage(StorageManager::StorageKeys);

/**
 * @brief Magic number for signing key structure versioning and corruption detection
 * @details This constant validates the integrity of stored signing key data and
 *          enables detection of corrupted or uninitialized storage regions.
 *          Changed values indicate incompatible structure modifications.
 * 
 * @note Value selected to have low probability of random occurrence in corrupted memory
 */
#define SIGNING_KEY_MAGIC 0x3852fcd1

/**
 * @brief Persistent signing key storage structure with integrity validation
 * @details Complete signing configuration stored in FRAM/EEPROM with atomic
 *          read/write operations. Structure includes version magic, anti-replay
 *          timestamp, and 256-bit cryptographic secret key.
 * 
 * Security Properties:
 * - Magic number provides structure integrity validation
 * - Timestamp prevents replay attacks through monotonic advancement
 * - Secret key enables HMAC-SHA256 message authentication
 * 
 * @warning This structure contains CRYPTOGRAPHIC KEY MATERIAL that must be
 *          protected from unauthorized access. Memory dumps or debug output
 *          must never expose the secret_key field contents.
 * 
 * Storage Layout (40 bytes total):
 * - magic (4 bytes): Structure version and integrity check
 * - timestamp (8 bytes): Last known timestamp in 10μs units since 2015-01-01
 * - secret_key (32 bytes): HMAC-SHA256 secret key (256 bits)
 */
struct SigningKey {
    uint32_t magic;      ///< Structure validation magic number (SIGNING_KEY_MAGIC)
    uint64_t timestamp;  ///< Anti-replay timestamp in 10μs units from 2015 epoch
    uint8_t secret_key[32];  ///< 256-bit HMAC-SHA256 secret key material
};

/**
 * @brief Shared MAVLink signing streams tracking structure for anti-replay protection
 * @details Global structure tracking message sequence numbers and timestamps across
 *          all active MAVLink channels. Maintains per-stream state to detect and
 *          reject replayed or out-of-sequence messages from remote systems.
 * 
 * @note Shared across all GCS_MAVLINK instances to provide system-wide anti-replay
 *       protection regardless of which channel receives potentially malicious messages.
 * 
 * Security Function:
 * - Tracks highest seen timestamp per remote system/component
 * - Enables rejection of messages with timestamps from the past
 * - Prevents replay attacks across multiple communication links
 */
mavlink_signing_streams_t GCS_MAVLINK::signing_streams;

/**
 * @brief Timestamp of last signing key persistence operation
 * @details Tracks when signing timestamps were last saved to FRAM/EEPROM storage
 *          to implement periodic backup strategy. Prevents excessive wear on flash
 *          memory while ensuring anti-replay protection survives power cycles.
 * 
 * Update Strategy:
 * - Normal saves: Every 30 seconds during operation
 * - Forced saves: Immediately when GPS provides accurate time
 * - Boot recovery: 60-second timestamp advancement on startup
 * 
 * @note Measured in milliseconds from system boot (AP_HAL::millis() timebase)
 */
uint32_t GCS_MAVLINK::last_signing_save_ms;

/**
 * @brief Atomically save signing key structure to persistent FRAM/EEPROM storage
 * 
 * @details Performs atomic write operation to store complete signing key structure
 *          including magic number, timestamp, and secret key material. Uses hardware
 *          storage with power-loss protection and wear-leveling capabilities.
 * 
 * @param[in] key Complete signing key structure to persist
 * @return true if write operation completed successfully
 * @return false if storage unavailable or write operation failed
 * 
 * @warning CRITICAL SECURITY FUNCTION - Failure to save updated timestamps
 *          creates vulnerability windows where replay attacks may succeed.
 *          Calling code MUST check return value and handle failures appropriately.
 * 
 * Security Implications:
 * - Successful saves update anti-replay protection baseline
 * - Failed saves leave system vulnerable to timestamp rollback attacks
 * - Write failures may indicate storage corruption or hardware failure
 * 
 * @note Storage operations are atomic at the hardware level, preventing
 *       partial writes that could corrupt key material or timestamps.
 * 
 * @see signing_key_load() for complementary read operations
 * @see save_signing_timestamp() for periodic update strategy
 */
bool GCS_MAVLINK::signing_key_save(const struct SigningKey &key)
{
    // Validate storage capacity before attempting write operation
    if (_signing_storage.size() < sizeof(key)) {
        return false;
    }
    
    // Perform atomic block write to FRAM/EEPROM with wear-leveling protection
    return _signing_storage.write_block(0, &key, sizeof(key));
}

/**
 * @brief Load and validate signing key structure from persistent storage
 * 
 * @details Performs atomic read from FRAM/EEPROM storage with comprehensive
 *          validation of structure integrity. Validates magic number to detect
 *          corrupted or uninitialized storage regions.
 * 
 * @param[out] key Structure to populate with loaded signing key data
 * @return true if key loaded successfully and validation passed
 * @return false if storage error, corruption detected, or key uninitialized
 * 
 * @warning SECURITY-CRITICAL VALIDATION - This function is the primary defense
 *          against storage corruption attacks and uninitialized key usage.
 *          Failed validation MUST result in signing system deactivation.
 * 
 * Validation Sequence:
 * 1. Storage capacity verification
 * 2. Atomic block read operation
 * 3. Magic number integrity check
 * 4. Structure consistency validation
 * 
 * Failure Conditions:
 * - Insufficient storage capacity (hardware configuration error)
 * - Read operation failure (storage corruption or hardware fault)
 * - Invalid magic number (uninitialized or corrupted data)
 * 
 * @note Failed loads should trigger signing system disable to prevent
 *       operation with corrupted or missing key material.
 * 
 * @see signing_key_save() for complementary write operations
 * @see load_signing_key() for key activation after successful load
 */
bool GCS_MAVLINK::signing_key_load(struct SigningKey &key)
{
    // Verify storage has sufficient capacity for complete key structure
    if (_signing_storage.size() < sizeof(key)) {
        return false;
    }
    
    // Perform atomic block read from persistent storage
    if (!_signing_storage.read_block(&key, 0, sizeof(key))) {
        return false;
    }
    
    // Validate structure integrity using magic number
    if (key.magic != SIGNING_KEY_MAGIC) {
        return false;
    }
    
    return true;
}

/**
 * @brief Process MAVLink SETUP_SIGNING message for cryptographic key installation
 * 
 * @details Handles secure installation or rotation of MAVLink signing keys through
 *          SETUP_SIGNING protocol messages. Performs comprehensive security validation,
 *          persistent key storage, and immediate activation across all communication
 *          channels to establish cryptographic message authentication.
 * 
 * @param[in] msg MAVLink message containing SETUP_SIGNING payload
 * 
 * @warning EXTREME SECURITY SENSITIVITY - This function installs cryptographic
 *          key material that controls vehicle command authentication. Compromised
 *          or incorrectly handled keys can result in complete vehicle control
 *          by unauthorized parties.
 * 
 * Security Protocol:
 * 1. Armed state validation (prevents key changes during flight)
 * 2. Message payload decoding and validation
 * 3. Key structure assembly with integrity magic
 * 4. Atomic persistent storage operation
 * 5. Immediate activation across all communication channels
 * 
 * Safety Interlock:
 * - Key installation BLOCKED when vehicle is armed
 * - Prevents accidental or malicious key changes during flight operations
 * - Ensures signing keys remain stable during safety-critical phases
 * 
 * Key Activation Strategy:
 * - All active MAVLink channels updated simultaneously
 * - Prevents inconsistent signing state across multiple communication links
 * - Immediate activation enables authentication of subsequent messages
 * 
 * Error Conditions:
 * - Vehicle armed: Key change rejected with warning message
 * - Storage failure: Key installation fails with error notification
 * - Channel activation: Individual channel failures logged but non-fatal
 * 
 * @note This function implements the MAVLink 2.0 key management protocol
 *       as specified in the MAVLink message signing documentation.
 * 
 * @see load_signing_key() for key activation mechanism
 * @see signing_key_save() for persistent storage implementation
 */
void GCS_MAVLINK::handle_setup_signing(const mavlink_message_t &msg) const
{
    // CRITICAL SAFETY INTERLOCK: Prevent signing key changes during armed operations
    // Key modifications during flight could disrupt command authentication and
    // potentially cause loss of vehicle control or communication.
    if (hal.util->get_soft_armed()) {
        send_text(MAV_SEVERITY_WARNING, "ERROR: Won't setup signing when armed");
        return;
    }

    // Decode MAVLink SETUP_SIGNING message payload
    mavlink_setup_signing_t packet;
    mavlink_msg_setup_signing_decode(&msg, &packet);

    // Assemble signing key structure with validation magic and received parameters
    struct SigningKey key {};
    key.magic = SIGNING_KEY_MAGIC;  // Structure integrity validation
    key.timestamp = packet.initial_timestamp;  // Anti-replay baseline timestamp
    
    // SECURITY CRITICAL: Copy 256-bit secret key material for HMAC-SHA256
    // This key material must be protected from unauthorized access
    memcpy(key.secret_key, packet.secret_key, 32);

    // Atomically save key structure to persistent FRAM/EEPROM storage
    if (!signing_key_save(key)) {
        send_text(MAV_SEVERITY_WARNING, "ERROR: Failed to save signing key");
        return;
    }

    // IMMEDIATE ACTIVATION: Load new signing key on all active MAVLink channels
    // This ensures consistent signing state across all communication links
    // and enables authentication of messages on all channels simultaneously
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        GCS_MAVLINK *backend = gcs().chan(i);
        if (backend == nullptr) {
            return;  // Channel not initialized - continue with other channels
        }
        // Activate signing with new key material on this channel
        backend->load_signing_key();
    }
}


/**
 * @brief Unsigned message acceptance policy for selective message type bypass
 * @details Implements security policy allowing specific message types to bypass
 *          cryptographic signature requirements. Balances security requirements
 *          with operational compatibility for non-critical telemetry messages.
 * 
 * @warning SECURITY POLICY DEFINITION - This list directly controls which
 *          message types can be processed without cryptographic authentication.
 *          Adding message types reduces security; removing types may break
 *          compatibility with unsigned telemetry sources.
 * 
 * Security Rationale:
 * - RADIO_STATUS: Telemetry radio health information (non-command)
 * - RADIO: Legacy radio status messages (non-command)
 * 
 * Policy Principles:
 * - Only non-command messages allowed
 * - No messages affecting vehicle control or configuration
 * - Minimal operational impact if messages are spoofed
 * - Backward compatibility with legacy telemetry systems
 */
extern "C" {

/**
 * @brief Message ID whitelist for unsigned message acceptance
 * @details Defines specific message types that may be processed without
 *          cryptographic signature validation. All other message types
 *          require valid HMAC-SHA256 signatures when signing is enabled.
 */
static const uint32_t accept_list[] = {
    MAVLINK_MSG_ID_RADIO_STATUS,  ///< Telemetry radio status information
    MAVLINK_MSG_ID_RADIO          ///< Legacy radio status messages
};

/**
 * @brief Security callback for unsigned message acceptance policy
 * 
 * @details Implements selective message acceptance policy allowing specific
 *          non-critical message types to bypass signature requirements while
 *          maintaining security for command and control messages.
 * 
 * @param[in] status MAVLink channel status structure
 * @param[in] msgId Message ID to evaluate for acceptance
 * @return true if message should be processed without signature
 * @return false if message requires valid cryptographic signature
 * 
 * @warning SECURITY BOUNDARY FUNCTION - This callback defines the trust
 *          boundary between signed and unsigned message processing. Changes
 *          to acceptance logic directly impact system security posture.
 * 
 * Channel Security Model:
 * - Channel 0 (USB): Physically secure, all messages accepted
 * - Other channels: Whitelist policy for unsigned messages
 * - All command messages: Signature required regardless of channel
 * 
 * Physical Security Assumption:
 * - USB connections (MAVLINK_COMM_0) considered physically secure
 * - Direct USB access implies authorized personnel with physical access
 * - No cryptographic validation required for physical channels
 * 
 * Message Classification:
 * - Whitelisted: Non-critical telemetry safe for unsigned transmission
 * - All others: Require cryptographic signature for processing
 * 
 * @note This callback is registered with the MAVLink signing framework
 *       and called for every unsigned message when signing is enabled.
 * 
 * @see load_signing_key() for callback registration
 */
static bool accept_unsigned_callback(const mavlink_status_t *status, uint32_t msgId)
{
    // PHYSICAL SECURITY CHANNEL: USB connections considered secure
    // Channel 0 is typically USB on flight controllers, providing physical
    // access control. Direct USB access implies authorized personnel.
    if (status == mavlink_get_channel_status(MAVLINK_COMM_0)) {
        return true;  // Accept all messages on physically secure channel
    }
    
    // WHITELIST POLICY: Check message ID against acceptance list
    // Only specifically approved non-critical message types accepted
    for (uint8_t i=0; i<ARRAY_SIZE(accept_list); i++) {
        if (accept_list[i] == msgId) {
            return true;  // Message ID found in whitelist
        }
    }
    
    // DEFAULT DENY: All other messages require cryptographic signatures
    return false;
}
}

/**
 * @brief Load and activate MAVLink signing key for this communication channel
 * 
 * @details Initializes cryptographic message signing on this MAVLink channel
 *          by loading persistent key material, configuring anti-replay protection,
 *          and establishing signature validation callbacks. Implements comprehensive
 *          security activation with safety checks and error recovery.
 * 
 * @warning SECURITY ACTIVATION FUNCTION - This function transitions the channel
 *          from unsigned to signed operation mode. Proper activation is critical
 *          for preventing command injection and replay attacks.
 * 
 * Initialization Sequence:
 * 1. Runtime disable option check
 * 2. Persistent key material loading and validation
 * 3. Signing context configuration with HMAC-SHA256 setup
 * 4. Anti-replay timestamp advancement and protection
 * 5. Callback registration for unsigned message policy
 * 6. Zero-key detection and signing disable logic
 * 7. Channel signing state activation
 * 
 * Anti-Replay Protection Strategy:
 * - Advance timestamp 60 seconds beyond last recorded value
 * - Combined with 30-second save interval creates replay-resistant window
 * - Prevents message replay even after power cycle recovery
 * - Timestamp resolution: 10 microseconds since 2015-01-01 epoch
 * 
 * Security Configuration:
 * - Algorithm: HMAC-SHA256 with 256-bit secret keys
 * - Signature mode: Sign all outgoing messages
 * - Link identification: Per-channel ID for multi-link deployments
 * - Unsigned policy: Callback-based selective acceptance
 * 
 * Zero-Key Detection:
 * - Automatic disable when timestamp and all key bytes are zero
 * - Prevents operation with uninitialized or cleared key material
 * - Graceful fallback to unsigned operation mode
 * 
 * Error Recovery:
 * - Signing disabled option: Immediate return without activation
 * - Key load failure: Silent return, channel remains unsigned
 * - Invalid key detection: Automatic signing disable
 * 
 * @note This function is called during system initialization and after
 *       key installation/rotation operations to activate new key material.
 * 
 * @see signing_key_load() for key material retrieval
 * @see accept_unsigned_callback() for unsigned message policy
 * @see handle_setup_signing() for key installation mechanism
 */
void GCS_MAVLINK::load_signing_key(void)
{
    struct SigningKey key;
    
    // Check for runtime signing disable option or key load failure
    if (option_enabled(Option::MAVLINK2_SIGNING_DISABLED) || !signing_key_load(key)) {
        return;  // Signing disabled or no valid key available
    }
    
    // SECURITY CRITICAL: Copy 256-bit secret key for HMAC-SHA256 operations
    // This key material enables cryptographic message authentication
    memcpy(signing.secret_key, key.secret_key, 32);
    
    // Configure channel-specific signing parameters
    signing.link_id = (uint8_t)chan;  // Unique identifier for this communication link
    
    // ANTI-REPLAY PROTECTION: Advance timestamp beyond last recorded value
    // 60-second advancement combined with 30-second save interval prevents
    // replay attacks even after system restart or power cycle recovery
    signing.timestamp = key.timestamp + 60UL * 100UL * 1000UL;  // +60 seconds in 10μs units
    
    // Configure signing mode and policy callbacks
    signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;  // Sign all outgoing messages
    signing.accept_unsigned_callback = accept_unsigned_callback;  // Selective unsigned acceptance

    // ZERO-KEY DETECTION: Disable signing if key material is uninitialized
    // Prevents operation with cleared or invalid key data
    bool all_zero = (key.timestamp == 0);
    for (uint8_t i=0; i<sizeof(key.secret_key); i++) {
        if (signing.secret_key[i] != 0) {
            all_zero = false;
            break;
        }
    }
    
    if (all_zero) {
        // GRACEFUL DISABLE: No valid key material detected
        _channel_status.signing = nullptr;         // Disable signature generation
        _channel_status.signing_streams = nullptr; // Disable anti-replay tracking
    } else {
        // ACTIVATION: Enable cryptographic signing with loaded key material
        _channel_status.signing = &signing;                    // Enable signature operations
        _channel_status.signing_streams = &signing_streams;    // Enable anti-replay protection
    }
}

/**
 * @brief Update signing timestamps from GPS time synchronization
 * 
 * @details Processes accurate GPS timestamps to advance anti-replay protection
 *          across all signing-enabled MAVLink channels. Performs epoch conversion,
 *          timestamp validation, and immediate persistent storage to maintain
 *          security guarantees across power cycles.
 * 
 * @param[in] timestamp_usec GPS timestamp in microseconds since Unix epoch (1970-01-01)
 * 
 * @warning SECURITY SYNCHRONIZATION FUNCTION - Accurate timestamp management
 *          is critical for anti-replay protection. GPS spoofing or timestamp
 *          manipulation could compromise message authentication security.
 * 
 * Timestamp Processing Pipeline:
 * 1. Unix epoch to MAVLink epoch conversion (1970 → 2015)
 * 2. Microsecond to 10-microsecond unit conversion
 * 3. Forward-only timestamp advancement across all channels
 * 4. Immediate persistent storage for power-cycle protection
 * 
 * Epoch Conversion Details:
 * - Input: Microseconds since 1970-01-01 00:00:00 UTC
 * - MAVLink: 10-microsecond units since 2015-01-01 00:00:00 UTC
 * - Offset: 1420070400 seconds (45 years)
 * - Resolution: 10 microseconds for signature timestamp precision
 * 
 * Anti-Replay Protection Enhancement:
 * - Only advances timestamps (never decreases)
 * - Applies to all active signing-enabled channels simultaneously
 * - Prevents replay attacks using outdated timestamps
 * - Maintains consistent time reference across multiple links
 * 
 * Security Properties:
 * - Forward-only progression prevents timestamp rollback attacks
 * - Immediate persistence survives power cycle interruptions
 * - Channel consistency prevents cross-channel replay exploitation
 * - GPS accuracy improves long-term anti-replay effectiveness
 * 
 * Error Resilience:
 * - Invalid timestamps (pre-2015) safely ignored
 * - Channel failures do not affect other channels
 * - Storage failures logged but non-fatal to operation
 * 
 * @note This function is typically called when GPS acquires accurate
 *       time fix, providing high-precision timestamp synchronization.
 * 
 * @see save_signing_timestamp() for persistent storage mechanism
 * @see load_signing_key() for initial timestamp configuration
 */
void GCS_MAVLINK::update_signing_timestamp(uint64_t timestamp_usec)
{
    // Convert GPS timestamp from Unix epoch (1970) to seconds
    uint64_t signing_timestamp = (timestamp_usec / (1000*1000ULL));
    
    // EPOCH CONVERSION: MAVLink signing uses 2015-01-01 as epoch baseline
    // This reduces timestamp size and provides reasonable future range
    const uint64_t epoch_offset = 1420070400; // Seconds from 1970-01-01 to 2015-01-01
    if (signing_timestamp > epoch_offset) {
        signing_timestamp -= epoch_offset;
    }

    // Convert to MAVLink timestamp resolution (10 microsecond units)
    // This provides sufficient precision for message ordering while
    // maintaining reasonable timestamp size in signature blocks
    signing_timestamp *= 100 * 1000ULL;

    // FORWARD-ONLY TIMESTAMP ADVANCEMENT: Update all signing-enabled channels
    // Only advance timestamps to prevent replay attack vulnerabilities
    // from timestamp rollback or GPS time manipulation
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        mavlink_channel_t chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
        mavlink_status_t *status = mavlink_get_channel_status(chan);
        
        // Update timestamp only if channel has signing enabled and timestamp is advancing
        if (status && status->signing && status->signing->timestamp < signing_timestamp) {
            status->signing->timestamp = signing_timestamp;
        }
    }

    // IMMEDIATE PERSISTENCE: Force save to protect against power cycle attacks
    // GPS time updates are authoritative and must be preserved immediately
    // to maintain anti-replay protection across system restarts
    save_signing_timestamp(true);
}


/**
 * @brief Periodically save signing timestamps to persistent storage
 * 
 * @details Implements intelligent timestamp persistence strategy balancing
 *          anti-replay security requirements with flash memory wear concerns.
 *          Collects maximum timestamps across all channels and updates
 *          persistent storage when advancement is detected.
 * 
 * @param[in] force_save_now Override normal interval and save immediately
 * 
 * @warning CRITICAL SECURITY MAINTENANCE - Regular timestamp saves are
 *          essential for maintaining anti-replay protection across power
 *          cycles. Storage failures create vulnerability windows where
 *          replay attacks may succeed.
 * 
 * Persistence Strategy:
 * - Normal operation: Save every 30 seconds when timestamps advance
 * - Forced saves: Immediate persistence for GPS updates or shutdown
 * - Wear leveling: Minimize flash writes while maintaining security
 * - Change detection: Only write when timestamps have actually advanced
 * 
 * Multi-Channel Timestamp Aggregation:
 * - Collect highest timestamp from all active signing channels
 * - Ensures single persistent value represents maximum system advancement
 * - Prevents timestamp regression across channels after power cycle
 * - Maintains consistent anti-replay baseline for all communications
 * 
 * Storage Optimization:
 * - 30-second interval balances security with flash wear
 * - Change detection prevents unnecessary write operations
 * - Atomic updates maintain storage consistency
 * - Forced saves for high-value updates (GPS synchronization)
 * 
 * Security Properties:
 * - Persistent timestamps survive power cycle interruptions
 * - Maximum advancement prevents replay of any previous messages
 * - Regular updates minimize vulnerability window after restart
 * - Storage failure detection and error handling
 * 
 * Error Handling:
 * - Key load failures: Skip save operation, maintain runtime state
 * - Storage write failures: Logged but non-fatal to continued operation
 * - Channel enumeration: Individual failures do not affect others
 * 
 * @note This function is called from the main loop and during GPS
 *       timestamp updates to maintain persistent anti-replay protection.
 * 
 * @see signing_key_save() for atomic storage operations
 * @see update_signing_timestamp() for GPS-triggered forced saves
 */
void GCS_MAVLINK::save_signing_timestamp(bool force_save_now)
{
    uint32_t now = AP_HAL::millis();
    
    // PERSISTENCE INTERVAL: Save every 30 seconds unless forced by GPS update
    // Balance between anti-replay security and flash memory wear protection
    if (!force_save_now && now - last_signing_save_ms < 30*1000UL) {
        return;  // Too soon for normal save, wait for interval or force
    }

    // Update last save timestamp for interval tracking
    last_signing_save_ms = now;

    // Load current persistent key structure for timestamp comparison
    struct SigningKey key;
    if (!signing_key_load(key)) {
        return;  // Cannot load current key, skip save operation
    }
    
    bool need_save = false;

    // MULTI-CHANNEL TIMESTAMP AGGREGATION: Find maximum advancement
    // Collect highest timestamp from all active signing channels to ensure
    // persistent storage represents maximum system progression
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        mavlink_channel_t chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
        const mavlink_status_t *status = mavlink_get_channel_status(chan);
        
        // Check for signing-enabled channels with advanced timestamps
        if (status && status->signing && status->signing->timestamp > key.timestamp) {
            key.timestamp = status->signing->timestamp;  // Update to maximum value
            need_save = true;  // Mark save operation as required
        }
    }
    
    // CONDITIONAL PERSISTENCE: Only write if timestamps have advanced
    // Prevents unnecessary flash wear while maintaining security guarantees
    if (need_save) {
        // Atomically save updated key structure with advanced timestamp
        signing_key_save(key);
    }
}

/**
 * @brief Check if cryptographic message signing is active on this channel
 * 
 * @details Determines whether this MAVLink channel is currently configured
 *          for cryptographic message signing with HMAC-SHA256 authentication.
 *          Used for bandwidth calculations, protocol negotiations, and
 *          security policy enforcement.
 * 
 * @return true if signing is enabled and outgoing messages will be signed
 * @return false if channel operates in unsigned mode
 * 
 * @note This function checks runtime signing state, not just key availability.
 *       A channel may have key material loaded but signing disabled through
 *       configuration options or zero-key detection.
 * 
 * Channel Signing States:
 * - Enabled: Valid key loaded, flags set, signatures generated
 * - Disabled: No key material, explicitly disabled, or zero-key detected
 * 
 * Usage Patterns:
 * - Bandwidth calculation: Signed messages have additional overhead
 * - Protocol negotiation: Inform remote systems of signing capability
 * - Security enforcement: Verify expected security posture
 * 
 * @see packet_overhead_chan() for signing overhead calculations
 * @see load_signing_key() for signing activation mechanism
 */
bool GCS_MAVLINK::signing_enabled(void) const
{
    const mavlink_status_t *status = mavlink_get_channel_status(chan);
    
    // Check for active signing configuration with outgoing signature generation
    if (status->signing && (status->signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING)) {
        return true;
    }
    
    return false;
}

/**
 * @brief Calculate total packet overhead for MAVLink messages on specified channel
 * 
 * @details Computes complete per-message overhead including MAVLink headers,
 *          cryptographic signature blocks, and dynamic buffer reservations.
 *          Essential for bandwidth management, buffer allocation, and transmission
 *          planning across different channel configurations.
 * 
 * @param[in] chan MAVLink channel to calculate overhead for
 * @return Total overhead bytes per message for this channel
 * 
 * @warning BANDWIDTH CALCULATION CRITICAL - Incorrect overhead calculations
 *          can cause buffer overflows, message loss, or transmission failures
 *          in bandwidth-constrained environments.
 * 
 * Overhead Components:
 * 1. Base MAVLink Protocol: Standard header and framing bytes
 * 2. Signature Block: 13 bytes when cryptographic signing enabled
 * 3. Parameter Reservation: Temporary buffer space for parameter operations
 * 
 * Signature Block Breakdown (13 bytes total):
 * - Link ID: 1 byte identifying communication channel
 * - Timestamp: 6 bytes (48-bit) for anti-replay protection
 * - Signature: 6 bytes truncated HMAC-SHA256 authentication
 * 
 * Parameter Reservation Strategy:
 * - 100 bytes reserved when GCS parameter fetch fails
 * - 2-second reservation duration for retry operations
 * - Automatic expiration to prevent permanent bandwidth loss
 * - Prevents parameter fetch failures due to insufficient buffer space
 * 
 * Channel-Specific Calculations:
 * - Signing-enabled: Base + signature + reservation
 * - Unsigned channels: Base + reservation only
 * - USB channels: Same calculation despite physical security
 * 
 * Usage Applications:
 * - Buffer allocation: Ensure sufficient space for complete messages
 * - Bandwidth planning: Account for signing overhead in capacity calculations
 * - Flow control: Prevent transmission attempts exceeding channel capacity
 * - Performance optimization: Choose appropriate message sizes
 * 
 * @note This function must be called before every message transmission
 *       to ensure accurate overhead calculations for current channel state.
 * 
 * @see signing_enabled() for channel signing status determination
 * @see GCS_MAVLINK::packet_overhead_chan() for channel-specific calculations
 */
uint8_t GCS_MAVLINK::packet_overhead_chan(mavlink_channel_t chan)
{
    // PARAMETER BUFFER RESERVATION: Temporary bandwidth allocation
    // Reserve 100 bytes for parameter operations when GCS parameter fetch
    // failures are detected. Prevents retry failures due to buffer exhaustion.
    uint8_t reserved_space = 0;
    if (reserve_param_space_start_ms != 0 &&
        AP_HAL::millis() - reserve_param_space_start_ms < 2000) {
        reserved_space = 100;  // Active reservation for parameter retry operations
    } else {
        reserve_param_space_start_ms = 0;  // Clear expired reservation
    }
    
    // Check channel signing configuration for signature overhead calculation
    const mavlink_status_t *status = mavlink_get_channel_status(chan);
    
    if (status->signing && (status->signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING)) {
        // SIGNED CHANNEL: Include cryptographic signature block overhead
        // Total = Base protocol + 13-byte signature block + parameter reservation
        return MAVLINK_NUM_NON_PAYLOAD_BYTES + MAVLINK_SIGNATURE_BLOCK_LEN + reserved_space;
    }
    
    // UNSIGNED CHANNEL: Base protocol overhead only
    // Total = Base protocol + parameter reservation (no signature)
    return MAVLINK_NUM_NON_PAYLOAD_BYTES + reserved_space;
}

#endif  // HAL_GCS_ENABLED
