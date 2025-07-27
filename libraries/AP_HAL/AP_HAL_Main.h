/**
 * @file AP_HAL_Main.h
 * @brief Hardware Abstraction Layer main entry point generation macros
 * 
 * @details This file provides the core macros for generating standardized main() entry points
 *          across different ArduPilot vehicle platforms and operating systems. The macros handle
 *          C linkage generation, callback object binding, and HAL initialization while abstracting
 *          platform-specific entry point requirements.
 *          
 *          The file implements a callback-based architecture where vehicle applications provide
 *          setup() and loop() functions that are wrapped by the HAL main entry point. This design
 *          enables consistent application lifecycle management across embedded (ChibiOS), Linux,
 *          Windows, and SITL simulation platforms.
 *          
 *          Integration with the Hardware Abstraction Layer ensures that all platform-specific
 *          initialization, scheduler setup, and resource management occurs transparently before
 *          application code execution begins.
 *
 * @note This header must be included exactly once per application build to avoid duplicate
 *       symbol definitions. Multiple inclusions will result in linker errors.
 *       
 * @warning Modifying the callback function signatures or macro definitions can break
 *          compatibility with existing vehicle applications and HAL backend implementations.
 *
 * @author Intel Corporation
 * @copyright Copyright (C) 2016 Intel Corporation. All rights reserved.
 * @license GPL v3.0 or later
 */

/*
 * Copyright (C) 2016  Intel Corporation. All rights reserved.
 *
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include "HAL.h"

/**
 * @brief Main entry point function name definition for platform-specific customization
 * 
 * @details This macro allows customization of the main entry point function name to accommodate
 *          different platform requirements and testing scenarios. By default, it expands to the
 *          standard 'main' function, but can be redefined for specialized build configurations.
 *          
 *          Platform-specific variations include:
 *          - Standard platforms: main() - Standard C runtime entry point
 *          - Some embedded systems: custom entry point names for bootloader integration
 *          - Testing frameworks: test_main() or similar for isolated test execution
 *          - SITL simulation: may use alternate names for process isolation
 *
 * @note This definition must occur before any AP_HAL_MAIN* macro usage to ensure consistent
 *       function name generation across all entry point variants.
 *       
 * @warning Redefining AP_MAIN after inclusion of this header or after macro expansion will
 *          result in inconsistent entry point naming and potential linker errors.
 */
#ifndef AP_MAIN
#define AP_MAIN main
#endif

/**
 * @brief Standard HAL main entry point generator with automatic callback binding
 * 
 * @details This macro generates a complete main() function implementation that integrates with
 *          the ArduPilot Hardware Abstraction Layer. It automatically creates callback bindings
 *          for user-defined setup() and loop() functions, handles C linkage requirements, and
 *          delegates execution to the platform-specific HAL implementation.
 *          
 *          The generated main function performs the following operations:
 *          1. Creates AP_HAL::HAL::FunCallbacks object wrapping setup/loop functions
 *          2. Generates C-compatible main function with standard argc/argv parameters
 *          3. Calls hal.run() with command line arguments and callback object
 *          4. Returns 0 to indicate successful program termination
 *          
 *          This macro expects the following functions to be defined in the same compilation unit:
 *          - void setup(void): One-time initialization function called during startup
 *          - void loop(void): Continuous execution function called repeatedly by scheduler
 *          
 *          The HAL's run() method handles all platform-specific initialization including:
 *          - Hardware abstraction layer setup
 *          - Real-time scheduler initialization
 *          - Peripheral device enumeration and configuration
 *          - System-specific resource allocation
 *
 * @note This macro generates both function declaration and definition within C linkage scope
 *       to ensure compatibility with platform-specific startup code and bootloaders.
 *       
 * @note The macro requires exactly one usage per application to avoid duplicate symbol errors.
 *       Multiple inclusions in the same build will result in linker conflicts.
 *       
 * @warning The setup() and loop() functions must be defined before this macro is used, as the
 *          callback object is created with function pointer references during initialization.
 *          
 * @warning Modifying the callback function signatures (setup/loop) after macro expansion will
 *          result in compilation errors due to function pointer type mismatches.
 * 
 * Usage example:
 * @code{cpp}
 * #include <AP_HAL/AP_HAL.h>
 * #include <AP_HAL/AP_HAL_Main.h>
 * 
 * const AP_HAL::HAL& hal = AP_HAL::get_HAL();
 * 
 * void setup() {
 *     // Vehicle-specific initialization code
 *     hal.console->printf("ArduPilot starting up...\n");
 * }
 * 
 * void loop() {
 *     // Main vehicle control logic executed continuously
 *     hal.scheduler->delay(20);  // 50Hz loop rate
 * }
 * 
 * AP_HAL_MAIN();  // Generate main() entry point
 * @endcode
 */
#define AP_HAL_MAIN() \
    AP_HAL::HAL::FunCallbacks callbacks(setup, loop); \
    extern "C" {                               \
    int AP_MAIN(int argc, char* const argv[]); \
    int AP_MAIN(int argc, char* const argv[]) { \
        hal.run(argc, argv, &callbacks); \
        return 0; \
    } \
    }

/**
 * @brief Advanced HAL main entry point generator with custom callback object support
 * 
 * @details This macro provides advanced entry point generation capabilities for applications
 *          requiring custom callback object implementations beyond the standard function pointer
 *          approach. It enables sophisticated lifecycle management, state preservation, and
 *          object-oriented application architectures within the ArduPilot framework.
 *          
 *          The macro generates a C-compatible main function that accepts a user-provided callback
 *          object implementing the AP_HAL::HAL::Callbacks interface. This allows applications to:
 *          - Maintain persistent state between setup() and loop() calls
 *          - Implement complex initialization sequences with error handling
 *          - Use object-oriented design patterns for large-scale applications
 *          - Integrate with existing C++ class hierarchies and frameworks
 *          
 *          Custom callback objects must inherit from AP_HAL::HAL::Callbacks and implement:
 *          - virtual void setup() = 0: One-time initialization method
 *          - virtual void loop() = 0: Continuous execution method called by scheduler
 *          
 *          Advanced use cases include:
 *          - Multi-threaded applications with synchronization objects in callbacks
 *          - State machine implementations for complex autonomous behaviors
 *          - Integration with external frameworks requiring object lifecycle management
 *          - Testing frameworks with mock objects and dependency injection
 *
 * @param CALLBACKS Pointer to user-defined callback object implementing AP_HAL::HAL::Callbacks
 *                 interface. Must remain valid for the entire application lifetime.
 *
 * @note The callback object pointer must point to a valid, initialized object that will remain
 *       in scope for the entire program execution. Stack-allocated objects may cause undefined
 *       behavior if the stack frame is destroyed before program termination.
 *       
 * @note This macro is mutually exclusive with AP_HAL_MAIN() - only one entry point generator
 *       should be used per application to avoid duplicate symbol definitions.
 *       
 * @warning The callback object must be fully constructed and initialized before the macro
 *          expansion, as it is passed directly to hal.run() without additional validation.
 *          
 * @warning Callback object lifetime must extend beyond the hal.run() call completion. Using
 *          temporary objects or objects with automatic storage duration may result in undefined
 *          behavior during application execution.
 * 
 * Usage example:
 * @code{cpp}
 * #include <AP_HAL/AP_HAL.h>
 * #include <AP_HAL/AP_HAL_Main.h>
 * 
 * const AP_HAL::HAL& hal = AP_HAL::get_HAL();
 * 
 * class VehicleController : public AP_HAL::HAL::Callbacks {
 *     private:
 *         uint32_t loop_counter;
 *         bool initialization_complete;
 *         
 *     public:
 *         VehicleController() : loop_counter(0), initialization_complete(false) {}
 *         
 *         void setup() override {
 *             hal.console->printf("Advanced vehicle controller starting...\n");
 *             // Complex initialization with error handling
 *             initialization_complete = perform_advanced_setup();
 *         }
 *         
 *         void loop() override {
 *             if (initialization_complete) {
 *                 loop_counter++;
 *                 execute_control_algorithms();
 *             }
 *             hal.scheduler->delay(10);  // 100Hz loop rate
 *         }
 *         
 *     private:
 *         bool perform_advanced_setup() { return true; }
 *         void execute_control_algorithms() {}
 * };
 * 
 * static VehicleController controller;
 * AP_HAL_MAIN_CALLBACKS(&controller);  // Generate main() with custom callbacks
 * @endcode
 */
#define AP_HAL_MAIN_CALLBACKS(CALLBACKS) extern "C" { \
    int AP_MAIN(int argc, char* const argv[]); \
    int AP_MAIN(int argc, char* const argv[]) { \
        hal.run(argc, argv, CALLBACKS); \
        return 0; \
    } \
    }
