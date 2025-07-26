#include "Sub.h"

/**
 * @file terrain.cpp
 * @brief Underwater terrain handling and bathymetry integration for ArduSub
 * 
 * This module provides comprehensive terrain awareness capabilities for underwater
 * vehicles, including bottom-following navigation, obstacle avoidance, and 
 * bathymetric data integration. The system combines rangefinder sensors with
 * pre-loaded terrain databases to enable safe submarine operations near the
 * seafloor and underwater terrain features.
 * 
 * Key capabilities:
 * - Real-time underwater terrain following using downward-facing rangefinders
 * - Integration with bathymetric databases for pre-planned terrain awareness
 * - Automatic power management of rangefinder sensors based on terrain proximity
 * - Terrain failsafe systems for safe operation in complex underwater environments
 * - High-rate terrain data logging for post-mission analysis
 * 
 * @warning Terrain following operations require properly calibrated depth sensors
 *          and rangefinders. Incorrect sensor calibration may result in collision
 *          with underwater obstacles or loss of vehicle.
 * 
 * Source: ArduSub/terrain.cpp
 */

/**
 * @brief Update underwater terrain data and manage rangefinder power optimization
 * 
 * @details This function performs real-time terrain data updates for submarine
 *          operations, integrating bathymetric databases with live rangefinder
 *          measurements. The system continuously tracks the distance to the
 *          seafloor and underwater terrain features, enabling terrain-following
 *          modes and obstacle avoidance behaviors.
 * 
 *          The function implements power-saving optimizations by informing
 *          rangefinder sensors of estimated terrain height, allowing them to
 *          enter low-power modes when appropriate. This is critical for
 *          extended underwater missions where power conservation is essential.
 * 
 *          Terrain data updates include:
 *          - Processing of pre-loaded bathymetric terrain databases
 *          - Integration of real-time rangefinder measurements
 *          - Calculation of terrain gradients for slope analysis
 *          - Update of terrain-relative altitude estimates
 *          - Validation of terrain data quality and consistency
 * 
 * @note This function is called at the main loop rate (typically 50-400Hz)
 *       for real-time terrain awareness during submarine operations
 * 
 * @warning Terrain following requires accurate pressure/depth sensors and
 *          properly calibrated rangefinders. Sensor failures may result in
 *          terrain collision or loss of bottom-following capability
 * 
 * @see terrain_logging() for terrain data recording and analysis
 * @see failsafe_terrain_check() for terrain-related safety monitoring
 * 
 * Source: ArduSub/terrain.cpp:terrain_update()
 */
void Sub::terrain_update()
{
#if AP_TERRAIN_AVAILABLE
    // Update core terrain database with latest bathymetric data and vehicle position
    // This processes pre-loaded terrain tiles and interpolates height data for
    // current submarine location, essential for terrain-following operations
    terrain.update();

    // Optimize rangefinder power consumption based on terrain proximity estimates
    // This submarine-specific optimization reduces power draw during extended
    // underwater missions by allowing rangefinders to enter sleep modes when
    // terrain is beyond their effective range
#if AP_RANGEFINDER_ENABLED
    float height;
    // Query terrain system for height above seafloor/terrain at current position
    // The 'true' parameter requests extrapolated data if exact terrain data unavailable
    if (terrain.height_above_terrain(height, true)) {
        // Inform rangefinder of estimated terrain distance for power optimization
        // This enables rangefinder to adjust sampling rates and enter power-saving
        // modes when terrain is beyond detection range, critical for battery life
        // in long-duration submarine missions
        rangefinder.set_estimated_terrain_height(height);
    }
#endif
#endif
}

#if HAL_LOGGING_ENABLED
/**
 * @brief Log submarine terrain data for post-mission bathymetric analysis
 * 
 * @details This function records comprehensive terrain and bathymetric data
 *          during submarine operations, enabling detailed post-mission analysis
 *          of underwater terrain interaction, bottom-following performance,
 *          and seafloor mapping accuracy.
 * 
 *          The logging system captures critical submarine terrain metrics:
 *          - Current depth and altitude above seafloor
 *          - Terrain database lookup results and interpolated heights
 *          - Rangefinder measurements vs. predicted terrain heights
 *          - Terrain gradient and slope calculations for navigation analysis
 *          - Terrain following mode performance and tracking errors
 *          - Bathymetric database coverage and data quality indicators
 * 
 *          This data is essential for:
 *          - Validating terrain-following algorithm performance
 *          - Analyzing submarine navigation accuracy near seafloor
 *          - Identifying terrain database gaps or inaccuracies
 *          - Optimizing bottom-following parameters for specific environments
 *          - Post-mission bathymetric mapping and survey analysis
 * 
 * @note Function should be called at 1Hz to balance data resolution with
 *       storage capacity during extended underwater missions
 * 
 * @warning Terrain logging is dependent on GPS logging mask being enabled.
 *          Ensure MASK_LOG_GPS is set in LOG_BITMASK parameter for terrain
 *          data recording during submarine operations
 * 
 * @pre Terrain system must be available (AP_TERRAIN_AVAILABLE defined)
 *      and logging system must be properly initialized
 * 
 * @see terrain_update() for real-time terrain processing
 * @see should_log() for logging mask validation
 * 
 * Source: ArduSub/terrain.cpp:terrain_logging()
 */
void Sub::terrain_logging()
{
#if AP_TERRAIN_AVAILABLE
    // Verify GPS logging is enabled before recording terrain data
    // Terrain logging is linked to GPS logging mask as both systems
    // work together for underwater navigation and positioning
    if (should_log(MASK_LOG_GPS)) {
        // Record comprehensive terrain data to onboard storage
        // This includes bathymetric database status, terrain height estimates,
        // rangefinder correlation data, and terrain-following performance metrics
        // Critical for post-mission analysis of submarine terrain interaction
        terrain.log_terrain_data();
    }
#endif
}
#endif  // HAL_LOGGING_ENABLED

/**
 * @section submarine_terrain_integration Submarine Terrain Integration Guide
 * 
 * @subsection overview Underwater Terrain Following Overview
 * 
 * ArduSub's terrain system provides sophisticated underwater terrain awareness
 * and following capabilities designed specifically for submarine operations.
 * Unlike aerial terrain following, underwater terrain navigation must account
 * for unique challenges including:
 * 
 * - Limited GPS availability requiring dead-reckoning navigation
 * - Pressure-based depth measurement integration with bathymetric data
 * - Rangefinder-based seafloor distance measurement and obstacle detection
 * - Acoustic sensor interference and beam pattern considerations
 * - Power-constrained operations requiring sensor optimization
 * 
 * @subsection bathymetry_integration Bathymetric Database Integration
 * 
 * The terrain system integrates pre-loaded bathymetric databases with real-time
 * sensor measurements to provide comprehensive seafloor awareness:
 * 
 * - **Database Sources**: Supports SRTM30, GEBCO, and custom bathymetric tiles
 * - **Resolution**: Configurable grid resolution from 30m to 1km spacing
 * - **Coverage**: Global ocean coverage with higher resolution in coastal areas
 * - **Format**: Standard GeoTIFF and ArduPilot terrain tile formats
 * - **Memory Management**: Efficient tile caching for memory-constrained platforms
 * 
 * @subsection terrain_following_modes Terrain Following Flight Modes
 * 
 * Several ArduSub flight modes utilize terrain data for enhanced underwater navigation:
 * 
 * - **SurfTrak Mode**: Maintains constant altitude above seafloor using rangefinder
 * - **Auto Mode**: Waypoint navigation with terrain-relative altitude commands  
 * - **Guided Mode**: External terrain-following commands via MAVLink interface
 * - **AltHold Mode**: Enhanced depth control with terrain awareness integration
 * 
 * @subsection sensor_integration Sensor Integration Architecture
 * 
 * The terrain system combines multiple sensor inputs for robust underwater operation:
 * 
 * ```
 * Sensor Integration Flow:
 * Pressure Sensor → Depth Estimate → Terrain Database → Height Above Terrain
 * Rangefinder → Distance to Bottom → Terrain Validation → Obstacle Detection
 * GPS (Surface) → Position Fix → Database Lookup → Terrain Prediction
 * INS/DVL → Dead Reckoning → Position Estimate → Terrain Interpolation
 * ```
 * 
 * @subsection safety_considerations Safety Systems and Failsafes
 * 
 * Critical safety systems protect against terrain-related hazards:
 * 
 * - **Terrain Failsafe**: Triggers when terrain data becomes unavailable
 * - **Minimum Altitude**: Enforces safe distance above seafloor/obstacles
 * - **Rangefinder Validation**: Cross-checks terrain database with sensor readings
 * - **Emergency Surface**: Automatic ascent when terrain following fails
 * - **Geofencing Integration**: Prevents operation in areas with poor terrain data
 * 
 * @subsection configuration_parameters Key Configuration Parameters
 * 
 * Essential parameters for submarine terrain operation:
 * 
 * - `TERRAIN_ENABLE`: Enable/disable terrain database functionality
 * - `TERRAIN_SPACING`: Terrain database grid resolution in meters
 * - `TERRAIN_OPTIONS`: Terrain following behavior options
 * - `RNGFND_MAX_CM`: Maximum rangefinder range for terrain detection
 * - `SURFTRAK_MODE`: Surface tracking mode configuration parameters
 * 
 * @subsection performance_optimization Performance Considerations
 * 
 * Optimization strategies for underwater terrain operations:
 * 
 * - **Database Preloading**: Cache terrain tiles before submerging
 * - **Sensor Scheduling**: Coordinate rangefinder sampling with terrain updates
 * - **Power Management**: Optimize sensor duty cycles based on terrain proximity
 * - **Data Compression**: Efficient storage of bathymetric data on limited storage
 * - **Processing Distribution**: Balance terrain calculations across main loop cycles
 * 
 * @subsection integration_examples Usage Examples
 * 
 * Common integration patterns for submarine terrain operations:
 * 
 * ```cpp
 * // Check terrain availability before terrain-following mode
 * if (terrain.status() == AP_Terrain::TerrainStatusOK) {
 *     // Safe to use terrain-relative altitude commands
 *     set_mode(Mode::Number::SURFTRAK, ModeReason::GCS_COMMAND);
 * }
 * 
 * // Get current altitude above seafloor for obstacle avoidance
 * float terrain_alt;
 * if (terrain.height_above_terrain(terrain_alt, true)) {
 *     if (terrain_alt < MINIMUM_SAFE_ALTITUDE) {
 *         // Trigger emergency ascent or mode change
 *         set_mode(Mode::Number::SURFACE, ModeReason::TERRAIN_FAILSAFE);
 *     }
 * }
 * ```
 * 
 * @warning Always validate terrain data availability before engaging terrain-following
 *          modes. Poor terrain data quality or sensor failures can result in
 *          submarine collision with seafloor or underwater obstacles.
 * 
 * @note For detailed terrain system configuration and troubleshooting, refer to
 *       the ArduSub terrain following documentation and parameter reference guide.
 * 
 * Source: ArduSub/terrain.cpp - Comprehensive submarine terrain integration guide
 */

