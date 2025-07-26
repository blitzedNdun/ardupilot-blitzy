/**
 * @file version.h
 * @brief ArduSub submarine autopilot firmware version definitions and build information
 *
 * @details This header file contains version constants, build metadata, and compatibility
 *          information for the ArduSub submarine autopilot system. ArduSub provides
 *          comprehensive underwater vehicle control including depth hold, position
 *          control, manual piloting modes, and autonomous mission execution.
 *
 *          Version information is used throughout the system for:
 *          - Ground control station compatibility verification
 *          - Parameter migration between firmware versions  
 *          - Feature availability determination
 *          - Build validation and debugging support
 *          - Telemetry reporting and system identification
 *
 * @note This file should never be included directly by user code. Use
 *       AP_Common/AP_FWVersion.h instead for accessing version information.
 *
 * @warning Modifying version constants can break compatibility with ground
 *          control stations and parameter loading systems.
 *
 * @author ArduPilot Development Team
 * @version 4.7.0-dev
 * @date 2024
 * 
 * @see AP_Common/AP_FWVersion.h - Public firmware version interface
 * @see AP_CheckFirmware/AP_CheckFirmwareDefine.h - Firmware validation system
 * @see https://ardupilot.org/dev/docs/submarine-code.html - ArduSub documentation
 * @see https://github.com/ArduPilot/ardupilot/blob/master/ArduSub/ReleaseNotes.txt - Version history
 */

#pragma once

#ifndef FORCE_VERSION_H_INCLUDE
#error version.h should never be included directly. You probably want to include AP_Common/AP_FWVersion.h
#endif

#include "ap_version.h"

/**
 * @brief Human-readable firmware identification string for ArduSub
 * 
 * @details This string provides complete firmware identification including
 *          vehicle type (ArduSub), major version (4.7.0), and development
 *          status indicator (-dev). Used by ground control stations for
 *          display and compatibility checking.
 * 
 *          Format: "ArduSub V<MAJOR>.<MINOR>.<PATCH>-<TYPE>"
 *          Where TYPE can be: dev, alpha, beta, rc1, rc2, or stable
 * 
 * @note This string is transmitted in MAVLink AUTOPILOT_VERSION messages
 *       and displayed in ground control station connection dialogs.
 * 
 * @warning Changes to this format may break parsing in external tools
 *          that depend on specific string structure.
 */
#define THISFIRMWARE "ArduSub V4.7.0-dev"

/**
 * @brief Comma-separated firmware version tuple for automated parsing
 * 
 * @details This macro provides version information in a structured format
 *          that can be parsed by autotest scripts, build systems, and
 *          compatibility checking routines. The format enables programmatic
 *          version comparison and feature detection.
 * 
 *          Components:
 *          - Major version: API compatibility level
 *          - Minor version: Feature additions within compatibility
 *          - Patch version: Bug fixes and minor improvements
 *          - Type: Development stage indicator
 * 
 * @note This line is specifically parsed by Tools/autotest/autotest.py
 *       for automated testing and validation workflows.
 * 
 * @warning Autotest scripts depend on exact formatting - do not modify
 *          the comment or structure without updating parsing logic.
 */
// the following line is parsed by the autotest scripts
#define FIRMWARE_VERSION 4,7,0,FIRMWARE_VERSION_TYPE_DEV

/**
 * @brief Major version number for API compatibility tracking
 * 
 * @details The major version indicates significant API changes that may
 *          break compatibility with existing ground control stations,
 *          parameter files, or mission plans. Increment indicates:
 *          - Major feature additions or architectural changes
 *          - Breaking parameter schema modifications
 *          - Significant behavioral changes to flight modes
 *          - Protocol version updates requiring GCS changes
 * 
 * @note Major version changes typically require parameter reset and
 *       mission file validation when upgrading firmware.
 * 
 * @see FW_MINOR, FW_PATCH for compatible version increments
 */
#define FW_MAJOR 4

/**
 * @brief Minor version number for feature additions within compatibility
 * 
 * @details The minor version indicates new features, flight modes, or
 *          capabilities added while maintaining backward compatibility
 *          with the same major version. Typical changes include:
 *          - New flight modes or autonomous behaviors
 *          - Additional sensor driver support
 *          - Enhanced telemetry or logging features
 *          - New MAVLink message support
 *          - Performance optimizations
 * 
 * @note Minor version upgrades should maintain parameter compatibility
 *       and not require mission file modifications.
 * 
 * @see FW_MAJOR for breaking changes, FW_PATCH for bug fixes
 */
#define FW_MINOR 7

/**
 * @brief Patch version number for bug fixes and minor improvements
 * 
 * @details The patch version indicates bug fixes, stability improvements,
 *          and minor enhancements that do not add new features or change
 *          existing behavior. Typical changes include:
 *          - Bug fixes in existing functionality
 *          - Stability and reliability improvements
 *          - Performance optimizations without API changes
 *          - Documentation and code quality improvements
 *          - Security vulnerability patches
 * 
 * @note Patch version upgrades should be fully compatible with existing
 *       configurations and require no user intervention.
 * 
 * @see FW_MAJOR, FW_MINOR for more significant changes
 */
#define FW_PATCH 0

/**
 * @brief Firmware development type and release status indicator
 * 
 * @details Indicates the development stage and stability level of the
 *          current firmware build. Used by ground control stations to
 *          display appropriate warnings and by automated systems for
 *          feature availability determination.
 * 
 *          Development Types:
 *          - FIRMWARE_VERSION_TYPE_DEV: Active development, unstable
 *          - FIRMWARE_VERSION_TYPE_ALPHA: Feature complete, testing
 *          - FIRMWARE_VERSION_TYPE_BETA: Release candidate, stabilization
 *          - FIRMWARE_VERSION_TYPE_RC: Release candidate, final testing
 *          - FIRMWARE_VERSION_TYPE_OFFICIAL: Stable production release
 * 
 * @note Development builds may contain experimental features and should
 *       be used with caution in operational environments.
 * 
 * @warning Non-official firmware may have reduced stability and should
 *          not be used for critical submarine operations without thorough
 *          testing and validation.
 * 
 * @see AP_Common/AP_FWVersion.h for type constant definitions
 */
#define FW_TYPE FIRMWARE_VERSION_TYPE_DEV

#include <AP_Common/AP_FWVersionDefine.h>
#include <AP_CheckFirmware/AP_CheckFirmwareDefine.h>
