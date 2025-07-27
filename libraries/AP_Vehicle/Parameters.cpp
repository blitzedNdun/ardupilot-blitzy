#include "AP_Vehicle.h"

#if AP_VEHICLE_ENABLED

#include <AP_Param/AP_Param.h>
#include <StorageManager/StorageManager.h>

/**
 * @brief Load vehicle parameters from persistent storage with firmware compatibility management
 * 
 * @details This function implements ArduPilot's parameter versioning and migration system,
 *          which ensures parameter compatibility across firmware updates. The system uses
 *          a format version number to detect when firmware changes require parameter
 *          schema updates or complete EEPROM erasure.
 * 
 *          The parameter loading process follows this critical workflow:
 *          1. Attempt to load the stored format_version from EEPROM
 *          2. Compare stored version with expected version for current firmware
 *          3. If mismatch detected, perform complete EEPROM reset and migration
 *          4. Load all parameters from persistent storage into runtime memory
 * 
 * @param[in,out] format_version    AP_Int16 parameter storing the firmware format version
 *                                  This parameter persists across power cycles and tracks
 *                                  the firmware version that last wrote parameters
 * @param[in] expected_format_version The format version expected by current firmware
 *                                    Typically incremented when parameter schemas change
 * 
 * @warning DESTRUCTIVE OPERATION: This function will completely erase all stored
 *          parameters, missions, and configuration data when a firmware change is detected.
 *          This cannot be undone and will reset the vehicle to factory defaults.
 * 
 * @note Integration Example:
 * @code
 *   // In vehicle-specific code (e.g., ArduCopter::Parameters.cpp)
 *   static constexpr uint16_t EXPECTED_FORMAT_VERSION = 120;
 *   AP_Int16 format_version{k_param_format_version, 0};
 *   
 *   void Parameters::load_vehicle_parameters() {
 *       load_parameters(format_version, EXPECTED_FORMAT_VERSION);
 *   }
 * @endcode
 * 
 * @see AP_Param::erase_all() - Complete parameter erasure implementation
 * @see AP_Param::load_all() - Parameter loading from persistent storage
 * @see StorageManager::erase() - Low-level EEPROM/Flash erasure
 */
void AP_Vehicle::load_parameters(AP_Int16 &format_version, const uint16_t expected_format_version)
{
    /*
     * PARAMETER VERSIONING AND FIRMWARE COMPATIBILITY DETECTION
     * 
     * The format_version parameter serves as ArduPilot's firmware compatibility
     * detection mechanism. Each firmware build defines an expected_format_version
     * that represents the parameter schema version for that build.
     * 
     * Version mismatch scenarios that trigger EEPROM erasure:
     * 1. First boot on new hardware (format_version.load() returns false)
     * 2. Firmware upgrade with parameter schema changes 
     * 3. Firmware downgrade to incompatible parameter format
     * 4. Corrupted parameter storage preventing version load
     */
    if (!format_version.load() ||
        format_version != expected_format_version) {

        /*
         * CRITICAL SAFETY WARNING - DESTRUCTIVE EEPROM OPERATION
         * 
         * The following operations will permanently erase ALL stored data:
         * - Vehicle configuration parameters (PID gains, calibration data)
         * - Mission waypoints and rally points
         * - Geofence definitions
         * - Pilot preferences and tuning parameters
         * - Hardware calibration data (compass, accelerometer, etc.)
         * 
         * This is intentionally destructive to prevent parameter corruption
         * and undefined behavior when parameter schemas change between
         * firmware versions.
         */
        
        // Inform operator of destructive operation via console output
        // This message appears on USB console, telemetry, and log files
        hal.console->printf("Firmware change: erasing EEPROM...\n");
        
        /*
         * TWO-STAGE EEPROM ERASURE PROCESS
         * 
         * ArduPilot uses a dual-layer storage architecture requiring
         * coordinated erasure of both storage management and parameter systems:
         */
        
        // Stage 1: Erase low-level storage layout and partition tables
        // StorageManager handles EEPROM/Flash layout including parameter areas,
        // mission storage, fence data, and rally points
        StorageManager::erase();
        
        // Stage 2: Erase parameter-specific data structures and indices
        // AP_Param::erase_all() clears parameter headers, key mappings, and
        // internal data structures used for parameter lookup and storage
        AP_Param::erase_all();

        /*
         * PARAMETER VERSION MIGRATION AND PERSISTENCE
         * 
         * After successful erasure, the new format version is immediately
         * saved to establish the firmware version baseline for future boots.
         * This prevents repeated erasure cycles and marks successful migration.
         */
        format_version.set_and_save(expected_format_version);
        
        // Console confirmation message for debugging and operator awareness
        // Critical for field troubleshooting and firmware update verification
        hal.console->printf("done.\n");
    }
    
    /*
     * PARAMETER DEFAULT VALUE ESTABLISHMENT
     * 
     * Regardless of whether erasure occurred, ensure the runtime format_version
     * parameter has the correct default value. This handles cases where the
     * parameter exists in EEPROM but wasn't properly initialized with defaults.
     */
    format_version.set_default(expected_format_version);

    /*
     * PARAMETER LOADING FROM PERSISTENT STORAGE
     * 
     * AP_Param::load_all() performs the critical operation of reading all
     * vehicle parameters from EEPROM/Flash into runtime memory structures.
     * This function:
     * 
     * 1. Scans the parameter storage area for valid parameter headers
     * 2. Validates parameter checksums and data integrity
     * 3. Loads parameter values into their corresponding runtime variables
     * 4. Applies default values for parameters not found in storage
     * 5. Builds internal lookup tables for parameter access by name/key
     * 
     * Error Handling:
     * - Corrupted parameters are skipped and defaults are used
     * - Storage read failures are logged but don't prevent system startup
     * - Missing parameters automatically receive their compiled-in defaults
     * - Parameter range validation occurs during individual parameter access
     * 
     * Performance Considerations:
     * - Parameter loading is synchronous and blocks vehicle initialization
     * - Large parameter sets may cause noticeable boot delays
     * - EEPROM read performance varies by hardware platform
     * - Parameter count affects lookup table build time
     */
    AP_Param::load_all();
    
    /*
     * POST-LOADING SYSTEM STATE
     * 
     * After successful parameter loading:
     * - All AP_Param variables contain either stored or default values
     * - Parameter change notifications are enabled for GCS integration
     * - Parameter validation and range checking become active
     * - Vehicle subsystems can safely access configuration data
     * 
     * Integration Notes for Developers:
     * - This function should be called early in vehicle initialization
     * - Dependent subsystems must not access parameters before this completes
     * - Format version increments require careful testing across upgrade paths
     * - Consider parameter migration functions for complex schema changes
     */
}

#endif  // AP_VEHICLE_ENABLED
