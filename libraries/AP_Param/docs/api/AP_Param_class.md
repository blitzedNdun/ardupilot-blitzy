# AP_Param Class API Reference

## Overview

The AP_Param class is the central persistent parameter management subsystem in ArduPilot, providing a comprehensive solution for managing and storing variables that are of general interest to the system. It enables strongly-typed hierarchical parameters with default-value handling, EEPROM and backup storage integration, dynamic scripting-based table extension, legacy parameter conversion, asynchronous write buffering, and ground-control station MAVLink synchronization.

This class implements a sophisticated parameter system that maintains deterministic performance while providing reliable persistence across power cycles, critical for safety-critical autonomous vehicle control systems.

## Public Methods

### System Initialization and Setup

#### setup()
```cpp
static bool setup();
```

**Brief**: Initialize the parameter system and validate EEPROM storage structure.

**Details**: This method performs comprehensive initialization of the parameter subsystem including:
- EEPROM header validation with magic number and revision checking
- Automatic backup region failover if primary storage is corrupted
- Storage region initialization if header validation fails
- Registration of asynchronous save handler with HAL scheduler
- Parameter table structure validation and consistency checks

**Return**: 
- `true` if initialization successful or restored from backup
- `false` if critical initialization failure occurred

**Warning**: Must be called once at system startup before any parameter operations. Failure to call this method will result in undefined behavior for all parameter operations.

**Note**: This method validates the EEPROM magic bytes (0x50, 0x41 = "AP") and revision number. If validation fails, it attempts restoration from backup storage before performing complete re-initialization.

---

#### initialised()
```cpp
static bool initialised(void);
```

**Brief**: Check if the AP_Param system has been properly initialized.

**Details**: Returns the initialization state of the parameter system. This method should be used to verify that setup() has been successfully called before attempting any parameter operations.

**Return**: 
- `true` if the parameter system is ready for use
- `false` if setup() has not been called or failed

**Note**: Called frequently during system initialization to ensure parameter system readiness before dependent subsystems start.

---

### Parameter Discovery and Access

#### find()
```cpp
static AP_Param* find(const char *name, enum ap_var_type *ptype, uint16_t *flags = nullptr);
```

**Brief**: Locate a parameter by its full hierarchical name.

**Details**: Performs comprehensive parameter lookup using case-insensitive string comparison. Searches through all parameter groups and nested structures to locate the specified parameter. Supports special handling for Vector3f parameters with _X, _Y, _Z suffixes.

**Parameters**:
- `name`: Full hierarchical parameter name (e.g., "SERVO1_MIN", "COMPASS_OFS_X")
- `ptype`: [out] Pointer to receive the parameter's data type (AP_PARAM_FLOAT, AP_PARAM_INT32, etc.)
- `flags`: [out] Optional pointer to receive parameter flags (AP_PARAM_FLAG_*)

**Return**: 
- Pointer to the AP_Param object if found
- `nullptr` if parameter does not exist or is disabled

**Note**: Parameter names are limited to AP_MAX_NAME_SIZE (16) characters including prefixes and suffixes. Search is case-insensitive for user convenience.

**Warning**: The returned pointer is only valid while the parameter table remains unchanged. Do not cache pointers across major system state changes.

---

#### find_by_index()
```cpp
static AP_Param* find_by_index(uint16_t idx, enum ap_var_type *ptype, ParamToken *token);
```

**Brief**: Locate a parameter by its enumeration index.

**Details**: Retrieves a parameter using its position in the parameter enumeration sequence. This method is primarily used by ground control stations for systematic parameter listing and MAVLink parameter protocol implementation.

**Parameters**:
- `idx`: Zero-based index in the parameter enumeration sequence
- `ptype`: [out] Pointer to receive the parameter's data type
- `token`: [out] ParamToken structure containing parameter metadata

**Return**: 
- Pointer to the AP_Param object at the specified index
- `nullptr` if index is out of range

**Note**: This operation has O(n) complexity as it must enumerate parameters from the beginning. Use sparingly in performance-critical code paths.

**Warning**: Parameter indices may change between firmware versions due to parameter additions or removals. Not suitable for persistent parameter identification.

---

#### find_by_name()
```cpp
static AP_Param* find_by_name(const char* name, enum ap_var_type *ptype, ParamToken *token);
```

**Brief**: Locate a parameter by name and retrieve its token information.

**Details**: Combines parameter lookup by name with token generation for efficient subsequent operations. This method is optimized to minimize string operations by comparing prefixes before performing full name resolution.

**Parameters**:
- `name`: Full hierarchical parameter name
- `ptype`: [out] Pointer to receive parameter data type
- `token`: [out] ParamToken for efficient future access to this parameter

**Return**: 
- Pointer to the AP_Param object if found
- `nullptr` if parameter does not exist

**Note**: The returned token can be used with other token-based APIs for improved performance when repeatedly accessing the same parameter.

---

#### find_object()
```cpp
static AP_Param* find_object(const char *name);
```

**Brief**: Locate a top-level parameter object or group by name.

**Details**: Searches only the top-level parameter table for objects and groups, not individual scalar parameters within groups. Used primarily for accessing entire parameter objects for bulk operations.

**Parameters**:
- `name`: Name of the top-level parameter object

**Return**: 
- Pointer to the AP_Param object representing the group
- `nullptr` if object not found at top level

**Note**: This method only searches the main parameter table, not nested groups or individual parameters within groups.

---

### Parameter Enumeration

#### first()
```cpp
static AP_Param* first(ParamToken *token, enum ap_var_type *ptype, float *default_val = nullptr);
```

**Brief**: Begin parameter enumeration by retrieving the first parameter.

**Details**: Initializes parameter enumeration state and returns the first accessible parameter in the system. Respects frame type filtering and disabled group hiding. Essential for ground control station parameter listing and system introspection.

**Parameters**:
- `token`: [out] ParamToken initialized to track enumeration state
- `ptype`: [out] Parameter data type of the first parameter
- `default_val`: [out] Optional pointer to receive the default value

**Return**: 
- Pointer to the first parameter in enumeration sequence
- `nullptr` if no accessible parameters exist

**Note**: The token must be maintained across next() calls to preserve enumeration state. Frame type filters and disabled group settings affect which parameters are visible.

**Warning**: Enumeration state is not thread-safe. Ensure exclusive access during parameter listing operations.

---

#### next()
```cpp
static AP_Param* next(ParamToken *token, enum ap_var_type *ptype, bool skip_disabled = false, float *default_val = nullptr);
```

**Brief**: Continue parameter enumeration to retrieve the next parameter.

**Details**: Advances the enumeration state to the next accessible parameter, including both scalar parameters and Vector3f elements. Automatically handles group nesting and parameter hierarchy traversal.

**Parameters**:
- `token`: [in/out] ParamToken with current enumeration state, updated to next position
- `ptype`: [out] Parameter data type of the next parameter  
- `skip_disabled`: If true, skip parameters in disabled groups
- `default_val`: [out] Optional pointer to receive the default value

**Return**: 
- Pointer to the next parameter in enumeration sequence
- `nullptr` if enumeration is complete

**Note**: Vector3f parameters are expanded into three separate Float elements (_X, _Y, _Z) during enumeration to support individual element access via MAVLink.

---

#### next_scalar()
```cpp
static AP_Param* next_scalar(ParamToken *token, enum ap_var_type *ptype, float *default_val = nullptr);
```

**Brief**: Continue parameter enumeration retrieving only scalar (non-group) parameters.

**Details**: Similar to next() but skips AP_PARAM_GROUP entries, returning only actual scalar parameters that can be set to specific values. Used when only settable parameters are needed.

**Parameters**:
- `token`: [in/out] ParamToken with current enumeration state
- `ptype`: [out] Parameter data type (never AP_PARAM_GROUP)
- `default_val`: [out] Optional pointer to receive the default value

**Return**: 
- Pointer to the next scalar parameter
- `nullptr` if no more scalar parameters exist

**Note**: This method is more efficient than next() when group parameters are not needed, as it skips group traversal overhead.

---

### Parameter Value Operations

#### get()
```cpp
static bool get(const char *name, float &value);
```

**Brief**: Retrieve a parameter value by name as a floating-point number.

**Details**: Performs parameter lookup and type conversion to return the current value as a float. Handles automatic type conversion from integer types with appropriate scaling and range checking.

**Parameters**:
- `name`: Full hierarchical parameter name
- `value`: [out] Reference to receive the parameter value as float

**Return**: 
- `true` if parameter found and value retrieved successfully
- `false` if parameter not found or conversion failed

**Note**: Integer parameters are converted to float with appropriate scaling. This method is commonly used by scripting interfaces and dynamic parameter access.

**Warning**: Floating-point conversion may introduce precision loss for large integer values. Use type-specific access methods when exact values are required.

---

#### set_by_name()
```cpp
static bool set_by_name(const char *name, float value);
```

**Brief**: Set a parameter value by name using automatic type conversion.

**Details**: Locates the parameter by name and sets its value using appropriate type conversion from the provided float. Includes validation against parameter ranges and type constraints.

**Parameters**:
- `name`: Full hierarchical parameter name
- `value`: New parameter value as floating-point number

**Return**: 
- `true` if parameter found and value set successfully
- `false` if parameter not found, read-only, or value invalid

**Note**: Value is converted to the parameter's native type with rounding for integer parameters. Includes bounds checking against valid ranges.

**Warning**: This method only sets the in-memory value. Call save() separately to persist changes to EEPROM.

---

#### set_and_save_by_name()
```cpp
static bool set_and_save_by_name(const char *name, float value);
```

**Brief**: Set a parameter value by name and immediately save to persistent storage.

**Details**: Combines parameter lookup, value setting, and EEPROM persistence in a single atomic operation. Provides convenient interface for parameter changes that must be immediately persistent.

**Parameters**:
- `name`: Full hierarchical parameter name
- `value`: New parameter value to set and save

**Return**: 
- `true` if parameter found, set, and saved successfully
- `false` if any operation failed

**Note**: This method uses asynchronous saving to avoid blocking the caller. The save operation is queued and completed by the scheduler's I/O handler.

**Warning**: Heavy use of this method can cause EEPROM wear. Consider batching parameter changes when possible.

---

#### set_and_save_by_name_ifchanged()
```cpp
static bool set_and_save_by_name_ifchanged(const char *name, float value);
```

**Brief**: Set and save a parameter only if the new value differs from current value.

**Details**: Performs value comparison before setting to avoid unnecessary EEPROM writes. Uses appropriate tolerance for floating-point comparisons to prevent spurious saves due to precision differences.

**Parameters**:
- `name`: Full hierarchical parameter name  
- `value`: New parameter value

**Return**: 
- `true` if parameter found and processed (whether changed or not)
- `false` if parameter not found or operation failed

**Note**: Uses FLT_EPSILON tolerance for floating-point comparison to avoid precision-related spurious writes. This method significantly reduces EEPROM wear for frequently updated parameters.

---

### Persistence Operations

#### load()
```cpp
bool load(void);
```

**Brief**: Load this parameter's value from EEPROM storage.

**Details**: Searches EEPROM for this parameter's stored value using its unique key and group element identifier. If found, updates the in-memory value with the stored data. Uses checksums and validation to ensure data integrity.

**Return**: 
- `true` if parameter value loaded successfully from EEPROM
- `false` if parameter not found in storage or corrupted

**Note**: If the parameter is not found in EEPROM, the current in-memory value (typically the default) is retained unchanged.

**Warning**: This method performs direct EEPROM access and may block briefly. Consider using load_all() for bulk loading operations.

---

#### load_all()
```cpp
static bool load_all();
```

**Brief**: Load all parameters from EEPROM storage into memory.

**Details**: Performs comprehensive parameter loading by scanning the entire EEPROM region and updating all found parameters. This method:
- Validates EEPROM header and magic numbers
- Sequentially reads all parameter entries until sentinel is found
- Updates in-memory values for all found parameters
- Leaves defaults for parameters not found in storage
- Registers the asynchronous save handler if not already registered
- Loads default values from external files or embedded data

**Return**: 
- `true` if EEPROM scan completed successfully and sentinel found
- `false` if EEPROM corruption detected or scan failed

**Note**: This method is typically called once during system initialization after setup(). It automatically handles loading defaults from files or embedded parameter tables.

---

#### save()
```cpp
void save(bool force_save=false);
```

**Brief**: Queue this parameter for asynchronous saving to EEPROM.

**Details**: Adds this parameter to the asynchronous save queue for background processing by the HAL scheduler's I/O handler. This non-blocking approach prevents main loop delays while ensuring parameter persistence.

**Parameters**:
- `force_save`: If true, save even if value equals default (normally default values are not saved to conserve EEPROM space)

**Note**: The actual EEPROM write occurs asynchronously. Use save_sync() if immediate persistence is required.

**Warning**: The save queue has limited capacity. Excessive save requests may result in queue overflow and parameter loss.

---

#### save_sync()
```cpp
void save_sync(bool force_save, bool send_to_gcs);
```

**Brief**: Immediately save this parameter to EEPROM (synchronous operation).

**Details**: Performs immediate EEPROM write operation, blocking the caller until completion. Includes validation, checksum calculation, and optional ground control station notification.

**Parameters**:
- `force_save`: If true, save even if value equals default value
- `send_to_gcs`: If true, notify ground control stations of the parameter change

**Warning**: This method blocks execution during EEPROM write operations (typically 1-10ms). Use sparingly in time-critical code paths to avoid affecting real-time performance.

**Note**: Direct EEPROM writes contribute to wear leveling concerns. Consider using the asynchronous save() method for non-critical operations.

---

#### flush()
```cpp
static void flush(void);
```

**Brief**: Force immediate processing of all pending asynchronous parameter saves.

**Details**: Processes the entire asynchronous save queue immediately, blocking until all pending saves are written to EEPROM. Used primarily during system shutdown to ensure parameter persistence.

**Warning**: This method can block for extended periods if many parameters are queued for saving. Only use during controlled shutdown sequences or when immediate persistence is critical.

**Note**: Called automatically during system reboot sequences to prevent parameter loss.

---

### Storage Management

#### erase_all()
```cpp
static void erase_all(void);
```

**Brief**: Erase all parameters from EEPROM and reset to factory defaults.

**Details**: Performs complete EEPROM region erasure and re-initialization:
- Writes new EEPROM header with current magic numbers and revision
- Places sentinel marker immediately after header
- Clears all stored parameter values
- Forces system to use default values for all parameters

**Warning**: This operation is irreversible and will permanently lose all stored parameter customizations. Use only for factory reset or corruption recovery scenarios.

**Note**: After calling this method, all parameters revert to their compile-time or file-specified default values. System restart is typically required for complete reset.

---

#### get_eeprom_full()
```cpp
static bool get_eeprom_full(void);
```

**Brief**: Check if EEPROM storage region is at capacity.

**Details**: Returns the current EEPROM utilization status, indicating whether additional parameter saves may fail due to insufficient storage space. Used by arming checks to prevent flight with full EEPROM.

**Return**: 
- `true` if EEPROM storage region is at or near capacity
- `false` if sufficient space remains for parameter saves

**Note**: This check is part of the pre-arm safety validation to ensure parameter changes can be saved during flight operations.

---

#### storage_used()
```cpp
static uint16_t storage_used();
```

**Brief**: Return the number of bytes currently used in EEPROM storage.

**Details**: Calculates storage utilization by returning the offset of the sentinel marker, representing the total space consumed by parameter data and headers.

**Return**: Number of bytes used in EEPROM parameter storage region

**Note**: This value includes both parameter data and the overhead of parameter headers. Useful for storage monitoring and capacity planning.

---

#### storage_size()
```cpp
static uint16_t storage_size();
```

**Brief**: Return the total size of the EEPROM parameter storage region.

**Details**: Returns the allocated storage region size as configured by the StorageManager. This represents the maximum available space for parameter storage.

**Return**: Total size in bytes of the parameter storage region

**Note**: The actual usable space is slightly less due to header overhead and sentinel marker requirements.

---

### Default Value Management

#### set_default_by_name()
```cpp
static bool set_default_by_name(const char *name, float value);
```

**Brief**: Set the default value for a parameter by name.

**Details**: Establishes a new default value for the specified parameter without changing its current value. The default is used when the parameter is not configured in EEPROM or during factory reset operations.

**Parameters**:
- `name`: Full hierarchical parameter name
- `value`: New default value to establish

**Return**: 
- `true` if parameter found and default value set
- `false` if parameter not found

**Note**: Default values are stored in a linked list structure for runtime access. This method is commonly used by default parameter files and hardware-specific configuration.

---

#### set_defaults_from_table()
```cpp
static void set_defaults_from_table(const struct defaults_table_struct *table, uint8_t count);
```

**Brief**: Load default values from a structured table.

**Details**: Processes an array of defaults_table_struct entries to set default values for multiple parameters efficiently. Each table entry contains a parameter name and its default value.

**Parameters**:
- `table`: Pointer to array of defaults_table_struct entries
- `count`: Number of entries in the table

**Note**: This method is used during system initialization to apply hardware-specific or vehicle-specific default parameter sets. Failed lookups are silently ignored to allow forward compatibility.

---

#### reload_defaults_file()
```cpp
static void reload_defaults_file(bool last_pass);
```

**Brief**: Reload default parameter values from external files or embedded data.

**Details**: Scans for and processes default parameter sources in priority order:
- Custom defaults file specified by HAL
- Embedded parameter data in firmware image  
- SITL command-line parameter overrides

**Parameters**:
- `last_pass`: If true, emit warnings for unrecognized parameters in defaults files

**Note**: This method is called during load_all() and when pointer parameters are allocated. Multiple passes allow for forward references to parameters not yet initialized.

---

### Parameter Conversion and Migration

#### convert_old_parameters()
```cpp
static void convert_old_parameters(const struct ConversionInfo *conversion_table, uint8_t table_size, uint8_t flags=0);
```

**Brief**: Convert legacy parameters to new parameter names and locations.

**Details**: Processes a conversion table to migrate parameters from old firmware versions to current parameter structure. Handles parameter renaming, type changes, and structural reorganization.

**Parameters**:
- `conversion_table`: Array of ConversionInfo structures defining old->new mappings
- `table_size`: Number of entries in conversion table
- `flags`: Conversion behavior flags (CONVERT_FLAG_REVERSE, CONVERT_FLAG_FORCE)

**Note**: This method enables firmware upgrades while preserving user parameter customizations. Conversion tables are vehicle-specific and version-specific.

**Warning**: Conversion is typically irreversible. Ensure conversion tables are thoroughly tested before deployment.

---

#### convert_old_parameters_scaled()
```cpp
static void convert_old_parameters_scaled(const ConversionInfo *conversion_table, uint8_t table_size, float scaler, uint8_t flags);
```

**Brief**: Convert legacy parameters with scaling factor applied.

**Details**: Similar to convert_old_parameters() but applies a uniform scaling factor to all converted values. Used when parameter units or ranges have changed between firmware versions.

**Parameters**:
- `conversion_table`: Array of parameter conversion definitions
- `table_size`: Number of conversion table entries
- `scaler`: Multiplicative scaling factor applied to all converted values
- `flags`: Conversion behavior flags

**Note**: Common scaling scenarios include unit changes (degrees to radians, percentage to decimal) or range adjustments.

---

#### convert_parameter_width()
```cpp
bool convert_parameter_width(ap_var_type old_ptype, float scale_factor=1.0);
```

**Brief**: Convert this parameter from a narrower to wider data type.

**Details**: Enables parameter type expansion (e.g., INT16 to INT32) while preserving the stored value and parameter index. Applies optional scaling during conversion.

**Parameters**:
- `old_ptype`: Previous parameter data type (AP_PARAM_INT8, AP_PARAM_INT16, etc.)
- `scale_factor`: Multiplicative factor applied during conversion (default 1.0)

**Return**: 
- `true` if parameter was successfully converted from old type
- `false` if no conversion was needed or conversion failed

**Note**: This method allows expanding parameter ranges without changing parameter indexes, maintaining compatibility with ground station software.

---

#### convert_centi_parameter()
```cpp
bool convert_centi_parameter(ap_var_type old_ptype);
```

**Brief**: Convert a parameter from centi-units to standard units.

**Details**: Convenience method for converting parameters stored in centi-units (hundredths) to standard units by applying a 0.01 scaling factor.

**Parameters**:
- `old_ptype`: Previous parameter data type in centi-units

**Return**: 
- `true` if parameter was converted from centi-units
- `false` if no conversion occurred

**Note**: Common for converting legacy angle parameters from centidegrees to degrees or PWM parameters from centi-microseconds to microseconds.

---

### Parameter Information and Validation

#### copy_name_token()
```cpp
void copy_name_token(const ParamToken &token, char *buffer, size_t bufferSize, bool force_scalar=false) const;
```

**Brief**: Generate the full hierarchical name for a parameter using its token.

**Details**: Constructs the complete parameter name including group prefixes and Vector3f element suffixes. The generated name matches what would be used with find() or set_by_name().

**Parameters**:
- `token`: ParamToken identifying the parameter
- `buffer`: Character buffer to receive the parameter name
- `bufferSize`: Size of the destination buffer
- `force_scalar`: If true, always include Vector3f element suffix

**Note**: Buffer size should be at least AP_MAX_NAME_SIZE (16) characters to accommodate the longest possible parameter names.

**Warning**: Buffer overflow protection is implemented, but ensure adequate buffer size to prevent name truncation.

---

#### configured()
```cpp
bool configured(void) const;
```

**Brief**: Check if this parameter has been explicitly configured (non-default value).

**Details**: Determines whether this parameter has a value stored in EEPROM or has been explicitly set to a non-default value through parameter files or runtime configuration.

**Return**: 
- `true` if parameter has been explicitly configured
- `false` if parameter is using its default value

**Note**: This check is useful for determining which parameters have been customized from their default values, important for parameter backup and validation operations.

---

#### is_read_only()
```cpp
bool is_read_only(void) const;
```

**Brief**: Check if this parameter is marked as read-only.

**Details**: Returns the read-only status as configured in defaults files using the @READONLY flag. Read-only parameters cannot be modified via MAVLink or ground control stations.

**Return**: 
- `true` if parameter is read-only
- `false` if parameter can be modified

**Note**: Read-only status is typically set for factory calibration values or safety-critical parameters that should not be modified by end users.

---

#### cast_to_float()
```cpp
float cast_to_float(enum ap_var_type type) const;
```

**Brief**: Convert this parameter's current value to floating-point representation.

**Details**: Performs type-appropriate conversion from the parameter's native type to float, handling integer scaling and special cases for different parameter types.

**Parameters**:
- `type`: The parameter's actual data type (AP_PARAM_INT8, AP_PARAM_FLOAT, etc.)

**Return**: Parameter value converted to floating-point representation

**Note**: Integer types are converted with appropriate scaling. This method is used internally by get() and scripting interfaces.

---

#### type_size()
```cpp
static uint8_t type_size(enum ap_var_type type);
```

**Brief**: Return the storage size in bytes for a parameter type.

**Details**: Returns the number of bytes required to store a parameter of the specified type in EEPROM or memory.

**Parameters**:
- `type`: Parameter data type (AP_PARAM_INT8, AP_PARAM_FLOAT, etc.)

**Return**: Size in bytes (1 for INT8, 2 for INT16, 4 for INT32/FLOAT, 12 for VECTOR3F)

**Note**: Used internally for EEPROM layout calculations and parameter enumeration. Vector3f requires 12 bytes (3 × 4-byte floats).

---

### Parameter Counting and Statistics

#### count_parameters()
```cpp
static uint16_t count_parameters(void);
```

**Brief**: Count the total number of accessible parameters in the system.

**Details**: Performs complete parameter enumeration to count all accessible parameters, respecting frame type filters and disabled group settings. Results are cached for performance.

**Return**: Total number of parameters accessible through the parameter system

**Note**: This count includes individual Vector3f elements as separate parameters. The count may vary based on frame type flags and enabled features.

**Warning**: First call after system changes may be slow due to complete enumeration. Results are cached for subsequent calls.

---

#### invalidate_count()
```cpp
static void invalidate_count(void);
```

**Brief**: Invalidate the cached parameter count to force recalculation.

**Details**: Clears the cached parameter count, forcing the next count_parameters() call to perform a complete enumeration. Called automatically when parameter structure changes.

**Note**: This method is called internally when parameters are added, removed, or when frame type flags change. Manual calls are rarely necessary.

---

### Frame Type and Visibility Control

#### set_frame_type_flags()
```cpp
static void set_frame_type_flags(uint16_t flags_to_set);
```

**Brief**: Enable parameters for specific vehicle frame types.

**Details**: Sets frame type flags that control parameter visibility based on vehicle configuration. Parameters tagged with frame-specific flags are only accessible when the corresponding frame type is enabled.

**Parameters**:
- `flags_to_set`: Bitwise OR of frame type flags (AP_PARAM_FRAME_COPTER, AP_PARAM_FRAME_PLANE, etc.)

**Note**: Frame type flags are additive - calling this method multiple times enables additional frame types rather than replacing previous settings.

---

#### check_frame_type()
```cpp
static bool check_frame_type(uint16_t flags);
```

**Brief**: Check if a parameter should be visible based on current frame type settings.

**Details**: Evaluates parameter flags against the current frame type configuration to determine visibility. Parameters without frame flags are always visible.

**Parameters**:
- `flags`: Parameter flags including frame type information

**Return**: 
- `true` if parameter should be visible for current frame type
- `false` if parameter is filtered out by frame type settings

**Note**: This method also handles the AP_PARAM_FLAG_HIDDEN flag which hides parameters on all frame types.

---

#### set_hide_disabled_groups()
```cpp
static void set_hide_disabled_groups(bool value);
```

**Brief**: Control visibility of parameters in disabled groups.

**Details**: Sets the global policy for showing parameters that belong to groups marked as disabled by their enable flags.

**Parameters**:
- `value`: If true, hide parameters from disabled groups; if false, show all parameters

**Note**: Disabled groups are determined by AP_PARAM_FLAG_ENABLE flags on group parameters. This setting affects parameter enumeration and MAVLink parameter lists.

---

### Dynamic Parameter Support

#### add_table()
```cpp
static bool add_table(uint8_t key, const char *prefix, uint8_t num_params);
```

**Brief**: Add a dynamic parameter table for scripting or runtime extensions.

**Details**: Creates a new parameter group at runtime with the specified prefix and capacity. Used primarily by scripting interfaces to add script-specific parameters dynamically.

**Parameters**:
- `key`: Unique identifier for this dynamic table (0-9)
- `prefix`: Parameter name prefix for this table
- `num_params`: Maximum number of parameters in this table

**Return**: 
- `true` if table created successfully
- `false` if key conflicts, resource exhaustion, or invalid parameters

**Note**: Dynamic tables are allocated from heap memory and never freed. The prefix is validated against existing tables to prevent conflicts.

**Warning**: Limited to AP_PARAM_MAX_DYNAMIC (10) dynamic tables system-wide. Each table consumes heap memory proportional to num_params.

---

#### add_param()
```cpp
static bool add_param(uint8_t key, uint8_t param_num, const char *pname, float default_value);
```

**Brief**: Add a parameter to a previously created dynamic table.

**Details**: Defines a new parameter within an existing dynamic table, assigning it a name, index, and default value. The resulting parameter behaves identically to static parameters.

**Parameters**:
- `key`: Dynamic table identifier (0-9)
- `param_num`: Parameter index within the table (1-63)
- `pname`: Parameter name (will be prefixed with table prefix)
- `default_value`: Default value for this parameter

**Return**: 
- `true` if parameter added successfully
- `false` if table doesn't exist, index conflicts, or invalid parameters

**Note**: Parameter names must not exceed AP_MAX_NAME_SIZE including the table prefix. Parameter indices must be unique within each table.

---

## Parameter Token Structure

The ParamToken structure is used to efficiently track parameter enumeration state and enable fast parameter access without repeated name lookups.

```cpp
typedef struct {
    uint32_t key : 9;           // Parameter key identifier
    uint32_t idx : 4;           // Index for array-type parameters  
    uint32_t group_element : 18; // Group nesting and element position
    uint32_t last_disabled : 1;  // Last enumerated parameter was disabled
} ParamToken;
```

**Usage**: ParamToken objects are used with enumeration methods (first(), next(), next_scalar()) and can be reused for efficient parameter access patterns.

## Safety-Critical Considerations

### EEPROM Write Endurance
The parameter system implements several mechanisms to minimize EEPROM wear:
- Default values are not saved to EEPROM (use force_save to override)
- set_and_save_ifchanged() prevents redundant writes
- Asynchronous saving queues writes to reduce frequency
- Backup storage regions provide redundancy

### Data Integrity Protection
- CRC checksums validate parameter data integrity
- EEPROM header magic numbers detect corruption
- Backup storage enables automatic recovery
- Parameter type validation prevents invalid data

### Real-time Performance
- Asynchronous saving prevents main loop blocking
- Parameter enumeration is optimized for GCS operations
- Token-based access reduces repeated name lookup overhead
- Frame type filtering reduces enumeration scope

### Thread Safety
- Parameter counting uses semaphores for thread safety
- Asynchronous save queue is thread-safe
- Parameter enumeration state should not be shared between threads

## Usage Examples

### Basic Parameter Access
```cpp
// Find and read a parameter
enum ap_var_type ptype;
AP_Param *param = AP_Param::find("SERVO1_MIN", &ptype);
if (param != nullptr) {
    float value = param->cast_to_float(ptype);
}

// Set and save a parameter
AP_Param::set_and_save_by_name("SERVO1_MIN", 1100.0f);
```

### Parameter Enumeration
```cpp
// Enumerate all parameters
AP_Param::ParamToken token;
enum ap_var_type ptype;
for (AP_Param *param = AP_Param::first(&token, &ptype);
     param != nullptr;
     param = AP_Param::next(&token, &ptype)) {
    
    char name[AP_MAX_NAME_SIZE];
    param->copy_name_token(token, name, sizeof(name));
    float value = param->cast_to_float(ptype);
    
    // Process parameter...
 }
```

### System Initialization
```cpp
// Initialize parameter system
if (!AP_Param::setup()) {
    // Handle initialization failure
}

// Load all parameters from EEPROM
if (!AP_Param::load_all()) {
    // Handle load failure
}
```

## See Also

- [Parameter Groups and Nested Structures](AP_Param_groups.md)
- [Parameter Type System](AP_Param_types.md)
- [EEPROM Storage Format](AP_Param_storage.md)
- [MAVLink Parameter Protocol](AP_Param_mavlink.md)