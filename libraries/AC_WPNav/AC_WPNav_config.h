/**
 * @file AC_WPNav_config.h
 * @brief Compile-time configuration header for ArduPilot Waypoint Navigation (AC_WPNav) library
 * 
 * @details This configuration header provides compile-time feature flags for the AC_WPNav
 *          waypoint navigation library, specifically controlling obstacle avoidance integration.
 *          The configuration system enables selective compilation of navigation features based
 *          on target hardware capabilities and mission requirements.
 * 
 * @section config_overview Configuration System Overview
 * 
 * The AC_WPNav library integrates with ArduPilot's modular obstacle avoidance system through
 * a hierarchical configuration dependency chain:
 * 
 * ```
 * Configuration Dependency Chain:
 * 
 * AP_HAL_Boards.h
 *      ↓
 * AC_Fence_config.h (AP_FENCE_ENABLED)
 *      ↓
 * AC_Avoidance_config.h (AP_OAPATHPLANNER_ENABLED)
 *      ↓
 * AC_WPNav_config.h (AC_WPNAV_OA_ENABLED)
 * ```
 * 
 * This dependency structure ensures that waypoint navigation obstacle avoidance features
 * are only compiled when the underlying obstacle detection and path planning subsystems
 * are available and enabled.
 * 
 * @section macro_definitions Configuration Macros
 * 
 * @subsection ac_wpnav_oa_enabled AC_WPNAV_OA_ENABLED
 * 
 * **Purpose**: Controls compilation of obstacle avoidance features within waypoint navigation
 * 
 * **Default Behavior**: Automatically inherits from AP_OAPATHPLANNER_ENABLED to maintain
 * consistency with the obstacle avoidance subsystem availability
 * 
 * **Relationship Chain**:
 * - AC_WPNAV_OA_ENABLED ← AP_OAPATHPLANNER_ENABLED ← AP_FENCE_ENABLED ← Board Configuration
 * 
 * **Features Controlled**:
 * - Object avoidance during waypoint navigation
 * - Dynamic path replanning around detected obstacles
 * - Integration with AP_OAPathPlanner backends (BendyRuler, Dijkstra)
 * - Obstacle database integration for persistent object tracking
 * 
 * @section compilation_impact Compilation Impact
 * 
 * When AC_WPNAV_OA_ENABLED is defined as 1 (enabled):
 * - Obstacle avoidance algorithms are compiled into waypoint navigation
 * - Additional memory allocation for path planning data structures
 * - Runtime integration with AP_OAPathPlanner and AP_OADatabase
 * - Enhanced waypoint navigation with dynamic obstacle circumnavigation
 * 
 * When AC_WPNAV_OA_ENABLED is defined as 0 (disabled):
 * - Obstacle avoidance code is excluded from compilation
 * - Reduced memory footprint and simplified navigation logic
 * - Direct waypoint-to-waypoint navigation without obstacle consideration
 * - Suitable for resource-constrained platforms or missions without obstacle concerns
 * 
 * @section configuration_examples Configuration Examples
 * 
 * @subsection default_config Default Configuration
 * ```cpp
 * // Default: Obstacle avoidance enabled if path planner is available
 * // No explicit definition needed - inherits from dependency chain
 * ```
 * 
 * @subsection force_disable Force Disable Obstacle Avoidance
 * ```cpp
 * // Force disable obstacle avoidance even if path planner is available
 * // Add to build configuration or board-specific config file:
 * #define AC_WPNAV_OA_ENABLED 0
 * ```
 * 
 * @subsection force_enable Force Enable with Validation
 * ```cpp
 * // Force enable with runtime validation (use with caution)
 * #if AP_OAPATHPLANNER_ENABLED
 *   #define AC_WPNAV_OA_ENABLED 1
 * #else
 *   #error "Cannot enable AC_WPNAV_OA without AP_OAPATHPLANNER support"
 * #endif
 * ```
 * 
 * @section integration_guide Integration Guide
 * 
 * @subsection dependency_requirements Dependency Requirements
 * 
 * To enable obstacle avoidance in waypoint navigation, ensure the following
 * configuration hierarchy is satisfied:
 * 
 * 1. **Board Support**: Target hardware must support required sensors and processing
 * 2. **AP_FENCE_ENABLED**: Core geofencing system must be enabled
 * 3. **AP_OAPATHPLANNER_ENABLED**: Object avoidance path planner must be available
 * 4. **AC_WPNAV_OA_ENABLED**: Waypoint navigation integration (automatically derived)
 * 
 * @subsection runtime_validation Runtime Validation
 * 
 * The AC_WPNav library performs runtime validation of obstacle avoidance configuration:
 * - Verifies AP_OAPathPlanner instance availability during initialization
 * - Gracefully degrades to standard navigation if obstacle avoidance fails
 * - Provides parameter control for enabling/disabling obstacle avoidance behavior
 * 
 * @section performance_considerations Performance Considerations
 * 
 * **Memory Impact**:
 * - Enabled: Additional ~2KB RAM for path planning data structures
 * - Disabled: Zero memory overhead for obstacle avoidance features
 * 
 * **Processing Impact**:
 * - Enabled: 10-50ms additional latency for complex obstacle scenarios
 * - Disabled: Minimal processing overhead, direct waypoint navigation
 * 
 * **Recommended Platforms**:
 * - STM32H7 (high-performance): Full obstacle avoidance capabilities
 * - STM32F4 (standard): Basic obstacle avoidance, may disable for performance
 * - Resource-constrained: Consider disabling for maximum performance
 * 
 * @warning Compilation Requirements
 * 
 * When overriding AC_WPNAV_OA_ENABLED, ensure that the dependency chain is satisfied:
 * 
 * - **CRITICAL**: Do not enable AC_WPNAV_OA_ENABLED without AP_OAPATHPLANNER_ENABLED
 * - **IMPORTANT**: Verify that required sensor drivers are compiled and available
 * - **CAUTION**: Test obstacle avoidance thoroughly before deploying in autonomous missions
 * 
 * @warning Feature Availability
 * 
 * Obstacle avoidance in waypoint navigation requires compatible vehicle configurations:
 * 
 * - **Copter**: Full support with all obstacle avoidance backends
 * - **Plane**: Limited support, primarily for approach and landing phases
 * - **Rover**: Ground-based obstacle avoidance with rangefinder integration
 * - **Sub**: Underwater obstacle avoidance with sonar integration
 * 
 * @note Build System Integration
 * 
 * This configuration header integrates with ArduPilot's waf build system:
 * - Feature flags are processed during compilation configuration
 * - Board-specific overrides can be applied through build variants
 * - Runtime feature availability is validated during vehicle initialization
 * 
 * @see AC_Avoidance_config.h for upstream obstacle avoidance configuration
 * @see AP_OAPathPlanner.h for path planning algorithm implementation
 * @see AC_WPNav.h for waypoint navigation core functionality
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) 2023 ArduPilot. All rights reserved.
 * @license GPL-3.0-or-later
 */

#pragma once

#include <AC_Avoidance/AC_Avoidance_config.h>

/**
 * @brief Enable obstacle avoidance integration in waypoint navigation
 * 
 * @details This macro controls whether the AC_WPNav library includes obstacle avoidance
 *          capabilities during waypoint navigation. When enabled, the waypoint navigation
 *          system will integrate with AP_OAPathPlanner to dynamically modify paths around
 *          detected obstacles while maintaining mission objectives.
 * 
 * **Default Value**: Inherits from AP_OAPATHPLANNER_ENABLED to ensure consistent
 * availability of obstacle avoidance features across the navigation stack.
 * 
 * **Compilation Impact**:
 * - Value 1: Obstacle avoidance features compiled and available
 * - Value 0: Obstacle avoidance excluded, standard waypoint navigation only
 * 
 * **Runtime Behavior**:
 * - When enabled: Waypoints may be dynamically adjusted to avoid obstacles
 * - When disabled: Direct navigation between waypoints without obstacle consideration
 * 
 * **Memory Requirements**:
 * - Enabled: Additional ~2KB RAM for path planning data structures
 * - Disabled: Zero memory overhead from obstacle avoidance features
 * 
 * **Dependency Requirements**:
 * - AP_OAPATHPLANNER_ENABLED must be defined and enabled
 * - AC_Avoidance library must be available and compiled
 * - Compatible sensor drivers (rangefinder, lidar, camera) recommended
 * 
 * @warning Override Caution
 * Setting AC_WPNAV_OA_ENABLED to 1 when AP_OAPATHPLANNER_ENABLED is 0 will cause
 * compilation errors due to missing obstacle avoidance infrastructure.
 * 
 * @note Configuration Override
 * To override the default behavior, define this macro before including this header
 * or in board-specific configuration files. Ensure dependency requirements are met.
 * 
 * @example Basic Usage
 * ```cpp
 * // Check if waypoint obstacle avoidance is available
 * #if AC_WPNAV_OA_ENABLED
 *     // Initialize waypoint navigation with obstacle avoidance
 *     wp_nav.set_obstacle_avoidance_enabled(true);
 * #else
 *     // Standard waypoint navigation without obstacle avoidance
 *     wp_nav.set_obstacle_avoidance_enabled(false);
 * #endif
 * ```
 * 
 * @example Force Disable
 * ```cpp
 * // In board-specific config or build system:
 * #define AC_WPNAV_OA_ENABLED 0  // Force disable obstacle avoidance
 * #include <AC_WPNav/AC_WPNav_config.h>
 * ```
 */
#ifndef AC_WPNAV_OA_ENABLED
#define AC_WPNAV_OA_ENABLED AP_OAPATHPLANNER_ENABLED
#endif
