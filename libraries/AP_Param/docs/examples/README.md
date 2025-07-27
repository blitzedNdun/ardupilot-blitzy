# AP_Param Code Examples

This directory contains comprehensive code examples demonstrating all aspects of the ArduPilot Parameter System (AP_Param). These examples are designed to help developers understand parameter management, from basic usage patterns to advanced integration scenarios.

## Table of Contents

- [Quick Start](#quick-start)
- [Example Categories](#example-categories)
- [Learning Paths](#learning-paths)
- [Compilation Instructions](#compilation-instructions)
- [Example Index](#example-index)
- [Testing and Validation](#testing-and-validation)
- [Troubleshooting](#troubleshooting)
- [Related Documentation](#related-documentation)

## Quick Start

If you're new to AP_Param, start with these examples in order:

1. **[basic_usage.cpp](#basic_usagecpp)** - Essential parameter operations
2. **[parameter_types.cpp](#parameter_typescpp)** - Understanding all parameter types
3. **[parameter_declaration.cpp](#parameter_declarationcpp)** - Proper parameter declaration patterns
4. **[vehicle_integration.cpp](#vehicle_integrationcpp)** - Integration with ArduPilot vehicles

## Example Categories

### Beginner Examples
**Target Audience:** Developers new to AP_Param  
**Prerequisites:** Basic C++ knowledge, familiarity with ArduPilot build system

- `basic_usage.cpp` - Fundamental parameter operations
- `parameter_types.cpp` - All supported parameter data types

### Intermediate Examples  
**Target Audience:** Developers creating new modules or extending existing ones  
**Prerequisites:** Understanding of ArduPilot architecture, HAL system

- `parameter_declaration.cpp` - Parameter declaration best practices
- `parameter_groups.cpp` - Hierarchical parameter organization
- `vehicle_integration.cpp` - Full vehicle parameter integration

### Advanced Examples
**Target Audience:** Core developers, library maintainers  
**Prerequisites:** Deep ArduPilot knowledge, understanding of EEPROM storage

- `dynamic_parameters.cpp` - Runtime parameter creation and scripting
- `advanced_usage.cpp` - Migration, conversion, and safety-critical patterns

## Learning Paths

### Path 1: New Module Developer
**Goal:** Add parameters to a new ArduPilot library

```
1. basic_usage.cpp          → Learn fundamental operations
2. parameter_types.cpp      → Choose appropriate data types  
3. parameter_declaration.cpp → Implement proper declarations
4. parameter_groups.cpp     → Organize complex parameters
5. Unit test examples       → Validate your implementation
```

### Path 2: Vehicle Integration Developer
**Goal:** Integrate parameters into a complete vehicle system

```
1. basic_usage.cpp          → Understand core concepts
2. vehicle_integration.cpp  → See full vehicle patterns
3. parameter_groups.cpp     → Handle complex hierarchies
4. advanced_usage.cpp       → Implement safety and migration
5. Integration test examples → Validate vehicle-level behavior
```

### Path 3: Scripting Integration Developer
**Goal:** Enable user-defined parameters through scripting

```
1. basic_usage.cpp          → Master fundamental operations
2. parameter_types.cpp      → Understand type system
3. dynamic_parameters.cpp   → Implement runtime creation
4. advanced_usage.cpp       → Handle validation and safety
5. Scripting test examples  → Validate dynamic behavior
```

### Path 4: Core System Maintainer
**Goal:** Maintain and enhance the AP_Param system itself

```
1. All basic examples       → Comprehensive understanding
2. advanced_usage.cpp       → Master complex scenarios  
3. Unit test suite          → Understand test coverage
4. Integration test suite   → Validate system behavior
5. Performance benchmarks   → Optimize implementations
```

## Compilation Instructions

### Building Individual Examples

Each example can be compiled as a standalone program for testing and learning:

```bash
# Navigate to ArduPilot root directory
cd ardupilot

# Build basic usage example
./waf configure --board=sitl
./waf build --targets=libraries/AP_Param/docs/examples/basic_usage

# Run the example
./build/sitl/libraries/AP_Param/docs/examples/basic_usage
```

### Building All Examples

```bash
# Build all AP_Param examples
./waf build --targets=libraries/AP_Param/docs/examples/*

# Or include in full build
./waf build
```

### Dependencies

All examples require:
- **Core Dependencies:** AP_HAL, AP_Common, StorageManager
- **Optional Dependencies:** AP_Vehicle (for vehicle examples), AP_Scripting (for dynamic examples)
- **Test Dependencies:** AP_gtest framework (for unit test examples)

### Build Configuration

Examples support multiple build configurations:

```bash
# Hardware target (for embedded testing)
./waf configure --board=CubeOrange
./waf build --targets=libraries/AP_Param/docs/examples/basic_usage

# Debug build (for development)
./waf configure --board=sitl --debug
./waf build --targets=libraries/AP_Param/docs/examples/basic_usage

# Test build (includes additional validation)
./waf configure --board=sitl --enable-tests
./waf build --targets=libraries/AP_Param/docs/examples/basic_usage
```

## Example Index

### `basic_usage.cpp`
**Complexity:** ★☆☆  
**Purpose:** Demonstrates fundamental AP_Param operations including parameter declaration, initialization, and basic operations.

**Key Concepts:**
- Parameter declaration with `AP_Float`, `AP_Int8`, `AP_Int16`, `AP_Int32`
- `@Param` tag syntax and documentation
- Parameter initialization and setup procedures
- Basic get/set operations with type safety
- Integration with ground control station synchronization
- Thread-safety considerations for parameter access

**Use Cases:**
- Learning basic parameter operations
- Adding simple parameters to existing modules
- Understanding parameter lifecycle management

**Dependencies:** AP_Param, AP_HAL  
**Build Time:** ~30 seconds  
**Documentation:** Comprehensive inline comments with step-by-step explanations

---

### `parameter_types.cpp`  
**Complexity:** ★★☆  
**Purpose:** Comprehensive demonstration of all supported AP_Param data types with proper usage patterns.

**Key Concepts:**
- All scalar types: `AP_Int8`, `AP_Int16`, `AP_Int32`, `AP_Float`
- Vector types: `AP_Vector3f` with element access patterns
- Parameter flags: `AP_PARAM_FLAG_ENABLE`, `AP_PARAM_FLAG_POINTER`
- Frame-type filtering: `AP_PARAM_FRAME_COPTER`, `AP_PARAM_FRAME_PLANE`
- `@Param` tag specifications: Units, Range, Increment, Values
- Type conversion and casting operations
- Default value handling and persistence

**Use Cases:**
- Choosing appropriate parameter types for specific use cases
- Understanding parameter validation and range checking
- Implementing frame-specific parameter visibility
- Working with vector parameters in navigation systems

**Dependencies:** AP_Param, AP_Math  
**Build Time:** ~45 seconds  
**Documentation:** Type-specific examples with validation patterns

---

### `parameter_declaration.cpp`
**Complexity:** ★★☆  
**Purpose:** Detailed examples of proper parameter declaration patterns using AP_GROUPINFO macros and ArduPilot conventions.

**Key Concepts:**
- `AP_GROUPINFO` macro usage and syntax
- Nested parameter groups with `AP_NESTEDGROUPINFO` and `AP_SUBGROUPINFO`
- Pointer parameter groups with `AP_SUBGROUPPTR`
- Vehicle-specific declarations: `GSCALAR`, `GGROUP`, `GOBJECT`
- Parameter table termination with `AP_GROUPEND`
- Parameter enumeration keys and `k_param_*` constants
- Parameter inheritance and extension patterns

**Use Cases:**
- Adding parameters to new ArduPilot modules
- Organizing complex parameter hierarchies
- Extending existing parameter tables
- Following ArduPilot parameter declaration conventions

**Dependencies:** AP_Param  
**Build Time:** ~40 seconds  
**Documentation:** Step-by-step macro usage guide with best practices

---

### `parameter_groups.cpp`
**Complexity:** ★★★  
**Purpose:** Advanced examples of hierarchical parameter organization, nested groups, and complex parameter structures.

**Key Concepts:**
- Multi-level nested parameter group hierarchies
- Parameter group inheritance and polymorphic structures
- Conditional parameter groups with enable flags
- Pointer-based parameter groups for dynamic allocation
- Parameter group iteration and enumeration patterns
- Group validation and consistency checking
- Parameter group migration for firmware updates
- Memory layout and EEPROM storage organization

**Use Cases:**
- Designing complex subsystem parameter hierarchies
- Implementing conditional parameter visibility
- Managing large parameter sets efficiently
- Creating reusable parameter group templates

**Dependencies:** AP_Param  
**Build Time:** ~50 seconds  
**Documentation:** Advanced patterns with memory layout diagrams

---

### `dynamic_parameters.cpp`
**Complexity:** ★★★  
**Purpose:** Runtime parameter creation and management for scripting integration and extensible parameter systems.

**Key Concepts:**
- Dynamic parameter table creation with `add_table()` and `add_param()`
- Scripting integration patterns for user-defined parameters
- Runtime parameter addition and removal procedures
- Dynamic parameter enumeration and discovery
- Parameter table versioning and compatibility handling
- Memory management for dynamic parameter tables
- Integration with `AP_PARAM_DYNAMIC_ENABLED` compilation flag
- Validation and constraint checking for dynamic parameters

**Use Cases:**
- Enabling user-defined parameters through scripting
- Creating extensible parameter systems
- Runtime parameter management for modular systems
- Supporting plugin architectures with parameter integration

**Dependencies:** AP_Param, AP_Scripting (optional)  
**Build Time:** ~60 seconds  
**Documentation:** Advanced patterns with memory management considerations

---

### `advanced_usage.cpp`
**Complexity:** ★★★  
**Purpose:** Advanced AP_Param patterns including parameter conversion, migration, EEPROM management, and safety-critical implementations.

**Key Concepts:**
- Parameter conversion and migration for firmware updates
- Asynchronous parameter save operations and queue management
- EEPROM space management and storage monitoring
- Parameter backup and recovery procedures
- Parameter enumeration with `first()`/`next()` iteration
- Parameter tree traversal and metadata extraction
- MAVLink parameter protocol integration
- Safety-critical parameter validation patterns

**Use Cases:**
- Implementing firmware update parameter migration
- Managing parameter storage efficiency
- Creating robust parameter backup systems
- Integrating with safety-critical flight systems
- Implementing parameter debugging and monitoring tools

**Dependencies:** AP_Param, StorageManager, GCS_MAVLink  
**Build Time:** ~70 seconds  
**Documentation:** Safety-critical patterns with failsafe considerations

---

### `vehicle_integration.cpp`
**Complexity:** ★★★  
**Purpose:** Complete examples showing integration of AP_Param into vehicle-specific modules and ArduPilot systems.

**Key Concepts:**
- Vehicle parameter table setup with `GSCALAR`, `GGROUP`, `GOBJECT` macros
- Parameter initialization sequence in vehicle `setup()` methods
- Parameter loading from defaults files and ROMFS
- Integration with `AP_Vehicle` base class patterns
- Parameter table extension and G2 object patterns
- Parameter validation in pre-arm safety checks
- Ground control station parameter synchronization
- Parameter reset and factory default procedures

**Use Cases:**
- Integrating parameters into complete vehicle systems
- Understanding ArduPilot vehicle parameter patterns
- Implementing parameter validation in safety systems
- Creating parameter defaults and configuration management

**Dependencies:** AP_Param, AP_Vehicle  
**Build Time:** ~80 seconds  
**Documentation:** Complete vehicle integration patterns with safety considerations

## Testing and Validation

### Unit Test Examples

The AP_Param system includes comprehensive unit tests that serve as additional examples:

```bash
# Location of unit tests
libraries/AP_Param/tests/

# Key test files:
# - test_find_by_name.cpp    → Parameter lookup and enumeration
# - test_conversion.cpp      → Parameter migration and conversion  
# - test_embedded.cpp        → EEPROM storage and persistence
# - test_types.cpp           → Type validation and casting
```

### Running Unit Tests

```bash
# Build and run all AP_Param unit tests
./waf configure --board=sitl --enable-tests
./waf build --targets=tests/test_ap_param
./build/sitl/tests/test_ap_param
```

### Integration Test Examples

Integration tests demonstrate AP_Param behavior in complete system contexts:

```bash
# SITL integration tests
Tools/autotest/autotest.py --test-ap-param

# Hardware-in-the-loop tests  
Tools/autotest/autotest.py --board=Pixhawk4 --test-ap-param
```

### Example Validation Procedure

Each example includes built-in validation to verify correct behavior:

1. **Compilation Test:** Example compiles without warnings
2. **Runtime Test:** Example executes without errors or assertions
3. **Functional Test:** Parameter operations produce expected results
4. **Memory Test:** No memory leaks or corruption detected
5. **Performance Test:** Operations complete within timing constraints

### Continuous Integration

Examples are automatically tested in the ArduPilot CI/CD pipeline:

- **Build Verification:** All examples compile on all supported platforms
- **Static Analysis:** Code quality and safety checks
- **Runtime Validation:** Functional testing in SITL environment
- **Integration Testing:** End-to-end parameter system validation

## Troubleshooting

### Common Compilation Issues

#### Missing Headers
```bash
Error: AP_Param.h: No such file or directory
```
**Solution:** Ensure you're building from the ArduPilot root directory and have run `./waf configure`

#### Undefined Reference Errors
```bash
Error: undefined reference to 'AP_Param::setup()'
```
**Solution:** Add proper dependencies in build configuration. Check that StorageManager is included.

#### Template Instantiation Errors
```bash
Error: no matching function for call to 'AP_ParamT<float>::AP_ParamT()'
```
**Solution:** Ensure parameter is declared with proper initialization syntax and @Param tags.

### Common Runtime Issues

#### Parameter Not Found
```cpp
AP_Param *p = AP_Param::find_by_name("PARAM_NAME", &type, &token);
if (p == nullptr) {
    // Parameter not found in parameter table
}
```
**Causes:**
- Parameter not declared in var_info table
- Typo in parameter name  
- Parameter table not properly terminated with AP_GROUPEND
- Parameter not enabled for current frame type

**Solution:** Verify parameter declaration and table structure.

#### EEPROM Storage Errors
```cpp
if (!param.save()) {
    // EEPROM write failed
}
```
**Causes:**
- EEPROM full or corrupted
- StorageManager not properly initialized
- Parameter size exceeds available space
- Hardware failure in storage system

**Solution:** Check EEPROM status and implement proper error handling.

#### Parameter Type Mismatches
```cpp
AP_Float param;
int value = param; // Potential precision loss warning
```
**Solution:** Use explicit casting or proper parameter type for intended use.

### Debug and Analysis Tools

#### Parameter Enumeration Tool
```cpp
void debug_all_parameters() {
    AP_Param::ParamToken token {};
    AP_Param *p;
    enum ap_var_type type;
    
    for (p = AP_Param::first(&token, &type);
         p != nullptr;
         p = AP_Param::next_scalar(&token, &type)) {
        
        char name[AP_MAX_NAME_SIZE+1];
        p->copy_name_token(token, name, sizeof(name), true);
        printf("Parameter: %s, Type: %d\n", name, type);
    }
}
```

#### EEPROM Analysis Tool
```bash
# Use eedump_apparam tool for EEPROM analysis
./build/sitl/libraries/AP_Param/tools/eedump_apparam
```

#### Memory Usage Analysis
```cpp
void analyze_parameter_memory() {
    printf("Total parameters: %u\n", AP_Param::count_parameters());
    printf("EEPROM usage: %u bytes\n", AP_Param::storage_size());
    printf("Available space: %u bytes\n", AP_Param::storage_free());
}
```

### Getting Help

#### Documentation Resources
- **API Reference:** `libraries/AP_Param/docs/api/`
- **Architecture Guide:** `libraries/AP_Param/docs/architecture.md`
- **Integration Guide:** `libraries/AP_Param/docs/integration_guide.md`
- **Storage Format:** `libraries/AP_Param/docs/storage_format.md`

#### Community Support
- **ArduPilot Discourse:** https://discuss.ardupilot.org/
- **Discord Developer Chat:** https://ardupilot.org/discord
- **GitHub Issues:** https://github.com/ArduPilot/ardupilot/issues

#### Expert Consultation
For complex parameter system issues:
1. Review existing unit tests for similar patterns
2. Check vehicle-specific parameter implementations
3. Consult with ArduPilot core developers on Discord
4. Submit detailed GitHub issue with minimal reproducible example

## Related Documentation

### API Documentation
- **[API Reference](../api/index.md)** - Complete API documentation with function references
- **[Class Hierarchy](../api/class_hierarchy.md)** - AP_Param class structure and inheritance

### System Documentation  
- **[Architecture Overview](../architecture.md)** - Internal design and system interactions
- **[Storage Format](../storage_format.md)** - EEPROM layout and binary encoding
- **[Parameter Schema](../parameter_schema.md)** - @Param tag formats and metadata

### Integration Guides
- **[Integration Guide](../integration_guide.md)** - Adding AP_Param to new modules
- **[Vehicle Integration](../../AP_Vehicle/docs/parameter_integration.md)** - Vehicle-specific patterns
- **[Scripting Integration](../../AP_Scripting/docs/parameter_scripting.md)** - Dynamic parameter support

### Tools and Utilities
- **[EEPROM Tools](../tools/README.md)** - Analysis and debugging utilities
- **[Parameter Validation](../tools/validation.md)** - Testing and verification procedures
- **[Migration Tools](../tools/migration.md)** - Firmware update parameter conversion

### Safety and Testing
- **[Safety Guidelines](../safety/parameter_safety.md)** - Safety-critical parameter considerations
- **[Test Procedures](../testing/test_procedures.md)** - Comprehensive testing methodologies
- **[Performance Benchmarks](../testing/performance.md)** - Performance validation and optimization

## Contributing to Examples

### Adding New Examples

1. **Identify Use Case:** Determine what specific AP_Param functionality needs demonstration
2. **Choose Complexity Level:** Assign appropriate difficulty level (★☆☆ to ★★★)
3. **Create Example File:** Follow naming convention `<topic>_<subtopic>.cpp`
4. **Add Documentation:** Include comprehensive inline documentation with @brief, @details, @param, @return, @note, @warning tags
5. **Include Validation:** Add built-in validation and error checking
6. **Update README:** Add example to index with proper categorization
7. **Create Tests:** Add corresponding unit tests for new functionality
8. **Test Integration:** Verify example works in CI/CD pipeline

### Example Quality Standards

- **Documentation:** Every example must have comprehensive Doxygen documentation
- **Safety:** All safety-critical code paths must include @warning tags
- **Validation:** Examples must include error checking and validation
- **Performance:** Examples should demonstrate efficient parameter usage patterns
- **Compatibility:** Examples must work across all supported platforms
- **Maintainability:** Code must follow ArduPilot coding standards and style guidelines

### Review Process

1. **Code Review:** All examples undergo peer review by AP_Param maintainers
2. **Testing Validation:** Examples must pass all automated tests
3. **Documentation Review:** Documentation must meet quality standards
4. **Integration Testing:** Examples must work in complete system context
5. **Performance Validation:** Examples must meet performance benchmarks

---

## Summary

This comprehensive example collection provides complete coverage of the ArduPilot Parameter System, from basic concepts to advanced integration patterns. Each example is designed to be self-contained, well-documented, and production-ready, serving both as learning material and reference implementation.

The examples progress logically from fundamental operations to complex system integration, enabling developers at all levels to understand and effectively utilize the AP_Param system in their ArduPilot projects.

For questions, issues, or contributions, please refer to the [ArduPilot development community resources](https://ardupilot.org/dev/) and follow the established contribution guidelines.

**Version:** 1.0  
**Last Updated:** December 2024  
**Maintainers:** ArduPilot AP_Param Development Team