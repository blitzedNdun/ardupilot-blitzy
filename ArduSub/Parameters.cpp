#include "Sub.h"

#include <AP_Gripper/AP_Gripper.h>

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

/*
 *  ArduSub parameter definitions
 *
 */

const AP_Param::Info Sub::var_info[] = {

    // @Param: SURFACE_DEPTH
    // @DisplayName: Depth reading at surface
    // @Description: The depth reading the external pressure sensor will provide when the vehicle is at the surface. This parameter calibrates the zero-depth reference for all depth measurements and is critical for accurate depth control. The value accounts for sensor mounting position, atmospheric pressure variations, and water density effects. In saltwater operations, this value may differ from freshwater due to density differences affecting pressure readings.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Surface Operations: Provides reference for surface mode and RTL operations
    // @Description: • Depth Control: Zero reference for all depth hold and altitude hold modes  
    // @Description: • Pressure Calibration: Compensates for atmospheric pressure variations
    // @Description: • Multi-Environment Use: Adjust when transitioning between fresh/saltwater
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Incorrect calibration causes depth control errors and potential surface collisions
    // @Description: • Regular recalibration needed when atmospheric conditions change
    // @Description: • Must be set accurately before any autonomous depth operations
    // @Description: • Consider wave action effects during surface calibration
    // @Description: 
    // @Description: Configuration Examples:
    // @Description: • Freshwater lake: Typically -5 to +5 cm from zero
    // @Description: • Ocean operations: -10 to +10 cm accounting for salinity
    // @Description: • High altitude operations: Adjust for reduced atmospheric pressure
    // @Description: • Sensor mounting below waterline: Negative values to compensate offset
    // @Units: cm
    // @Range: -100 0
    // @Increment: 1
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(surface_depth, "SURFACE_DEPTH", SURFACE_DEPTH_DEFAULT),

    // @Param: FORMAT_VERSION
    // @DisplayName: Eeprom format version number
    // @Description: This value is incremented when changes are made to the eeprom format
    // @User: Advanced
    GSCALAR(format_version, "FORMAT_VERSION",   0),

    // SYSID_THISMAV was here

    // SYSID_MYGCS was here

    // @Param: PILOT_THR_FILT
    // @DisplayName: Throttle filter cutoff
    // @Description: Throttle filter cutoff (Hz) - active whenever altitude control is inactive - 0 to disable
    // @User: Advanced
    // @Units: Hz
    // @Range: 0 10
    // @Increment: 0.5
    GSCALAR(throttle_filt,  "PILOT_THR_FILT",     0),

    // AP_SerialManager was here

    // @Param: GCS_PID_MASK
    // @DisplayName: GCS PID tuning mask
    // @Description: bitmask of PIDs to send MAVLink PID_TUNING messages for
    // @User: Advanced
    // @Bitmask: 0:Roll,1:Pitch,2:Yaw
    GSCALAR(gcs_pid_mask,           "GCS_PID_MASK",     0),

    // @Param: FS_GCS_ENABLE
    // @DisplayName: Ground Station Failsafe Enable
    // @Description: Controls the vehicle response when Ground Control Station (GCS) communication is lost. This is a critical safety system for underwater operations where communication loss can be catastrophic. The failsafe monitors MAVLink heartbeat messages and triggers when communication is lost for the timeout period specified by FS_GCS_TIMEOUT.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Tethered Operations: Essential safety when umbilical communication fails
    // @Description: • Wireless Operations: Critical for ROV operations beyond communication range
    // @Description: • Autonomous Missions: Backup safety when mission control is lost
    // @Description: • Emergency Recovery: Ensures vehicle recovery when operator contact lost
    // @Description: 
    // @Description: Action Descriptions:
    // @Description: • Disabled (0): No action taken - DANGEROUS for underwater operations
    // @Description: • Warn Only (1): Alert only, continue current operation - Use with caution
    // @Description: • Disarm (2): Immediately disarm motors - May cause uncontrolled descent
    // @Description: • Depth Hold (3): Maintain current depth and position - Safe holding pattern
    // @Description: • Surface Mode (4): Automatically ascend to surface - Safest recovery option
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Surface mode (4) recommended for most underwater operations
    // @Description: • Depth hold (3) suitable when surfacing may be hazardous (under ice, obstacles)
    // @Description: • Disarm (2) only in shallow water where uncontrolled descent is safe
    // @Description: • Never use Disabled (0) in operational underwater environments
    // @Description: • Consider obstacle avoidance when configured for surface mode
    // @Description: 
    // @Description: Configuration Recommendations:
    // @Description: • Open water operations: Set to 4 (Surface Mode) for immediate recovery
    // @Description: • Confined spaces/caves: Set to 3 (Depth Hold) to prevent surface collision
    // @Description: • Shallow water (<2m): Set to 2 (Disarm) if bottom landing is safe
    // @Description: • Training/testing: Set to 1 (Warn Only) with experienced operators present
    // @Values: 0:Disabled,1:Warn only,2:Disarm,3:Enter depth hold mode,4:Enter surface mode
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(failsafe_gcs, "FS_GCS_ENABLE", FS_GCS_DISARM),

    // @Param: FS_GCS_TIMEOUT
    // @DisplayName: GCS failsafe timeout
    // @Description: Time delay before Ground Control Station failsafe is triggered after losing communication. This timeout prevents false triggering due to temporary communication interruptions while ensuring prompt response to real communication failures. The value must balance network reliability against emergency response time.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Tethered Systems: Account for umbilical communication reliability
    // @Description: • Wireless Systems: Consider RF propagation limitations underwater
    // @Description: • Mission Critical: Balance false triggers vs emergency response time
    // @Description: • Network Latency: Account for system processing delays and network jitter
    // @Description: 
    // @Description: Timeout Selection Guidelines:
    // @Description: • 2-3 seconds: Reliable wired connections with low latency
    // @Description: • 5-8 seconds: Standard wireless RF connections (default range)
    // @Description: • 10-15 seconds: Long-range or unreliable communication links
    // @Description: • 15+ seconds: Autonomous missions where brief comm loss acceptable
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Too short: False triggers due to network delays or processing load
    // @Description: • Too long: Delayed emergency response when communication truly lost
    // @Description: • Network conditions: Adjust based on actual communication performance
    // @Description: • Mission profile: Shorter for manual operations, longer for autonomous
    // @Description: 
    // @Description: Environmental Factors:
    // @Description: • RF underwater: Extremely limited range, use shorter timeouts
    // @Description: • Tether operations: Very reliable, can use shorter timeouts (2-3s)
    // @Description: • Surface operations: Standard RF range, use default timeout (5s)
    // @Description: • Multi-hop networks: Increase timeout for relay communication delays
    // @Units: s
    // @Range: 1 30
    // @Increment: 1
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(failsafe_gcs_timeout, "FS_GCS_TIMEOUT", FS_GCS_TIMEOUT_S),

    // @Param: FS_LEAK_ENABLE
    // @DisplayName: Leak Failsafe Enable
    // @Description: Controls the vehicle response when water ingress is detected by leak sensors. This is the most critical safety system for underwater vehicles as water ingress can rapidly compromise electronics, buoyancy, and vehicle control. The system monitors leak detector sensors and triggers immediate protective actions to prevent vehicle loss and potential safety hazards.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Hull Integrity: Primary protection against pressure housing failures
    // @Description: • Electronics Protection: Prevents water damage to critical vehicle systems
    // @Description: • Buoyancy Control: Water ingress affects vehicle trim and stability
    // @Description: • Mission Preservation: Early detection allows mission abort before total loss
    // @Description: 
    // @Description: Action Descriptions:
    // @Description: • Disabled (0): No action taken - EXTREMELY DANGEROUS for underwater operations
    // @Description: • Warn Only (1): Alert operators but continue operation - Risk of catastrophic failure
    // @Description: • Surface Mode (2): Immediate emergency ascent to surface - Recommended setting
    // @Description: 
    // @Description: Safety Critical Considerations:
    // @Description: • Water ingress can cause rapid electronics failure and vehicle loss
    // @Description: • Immediate surfacing provides only option for vehicle recovery
    // @Description: • Continued operation after leak detection risks total vehicle loss
    // @Description: • Surface mode allows inspection and potential repair/recovery
    // @Description: • False positive better than missed actual leak detection
    // @Description: 
    // @Description: Sensor Integration:
    // @Description: • Install leak sensors in electronics compartments and critical areas
    // @Description: • Multiple sensors provide redundancy and location identification
    // @Description: • Regular sensor testing ensures proper failsafe operation
    // @Description: • Sensor placement critical for early leak detection
    // @Description: 
    // @Description: Emergency Response Protocol:
    // @Description: • Surface Mode (2): Vehicle immediately ascends to surface for recovery
    // @Description: • Warn Only (1): Use only during testing with constant operator monitoring
    // @Description: • Disabled (0): Only for sensor maintenance with vehicle on surface
    // @Description: • Post-surface: Immediate inspection and leak location identification required
    // @Description: 
    // @Description: Configuration Recommendations:
    // @Description: • Operational missions: Always set to 2 (Surface Mode) 
    // @Description: • Testing/maintenance: Use 1 (Warn Only) with constant supervision
    // @Description: • Never use 0 (Disabled) during underwater operations
    // @Description: • Ensure leak sensors properly connected before each mission
    // @Values: 0:Disabled,1:Warn only,2:Enter surface mode
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(failsafe_leak, "FS_LEAK_ENABLE", FS_LEAK_WARN_ONLY),

    // @Param: FS_PRESS_ENABLE
    // @DisplayName: Internal Pressure Failsafe Enable
    // @Description: Controls the vehicle response when internal pressure exceeds safe operating limits. This system monitors pressure inside electronics enclosures and triggers warnings when pressure buildup indicates potential seal failure, component heating, or gas expansion that could compromise electronics or pressure housing integrity.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Pressure Housing Integrity: Detects seal degradation before catastrophic failure
    // @Description: • Electronics Protection: Prevents component damage from pressure differential
    // @Description: • Thermal Management: High pressure may indicate overheating components
    // @Description: • Depth Operation Safety: Internal pressure increases with operating depth
    // @Description: 
    // @Description: Action Descriptions:
    // @Description: • Disabled (0): No monitoring - Acceptable for basic operations
    // @Description: • Warn Only (1): Alert operators of pressure buildup - Recommended setting
    // @Description: 
    // @Description: Pressure Monitoring Benefits:
    // @Description: • Early warning of impending pressure housing failure
    // @Description: • Component overheating detection through thermal expansion
    // @Description: • Quality assurance for pressure housing manufacturing
    // @Description: • Predictive maintenance scheduling for seals and gaskets
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • High internal pressure indicates potential catastrophic failure risk
    // @Description: • Pressure warnings should trigger immediate surface ascent for inspection
    // @Description: • Regular pressure monitoring helps identify developing problems
    // @Description: • Combine with temperature monitoring for comprehensive system health
    // @Description: 
    // @Description: Configuration Guidelines:
    // @Description: • Professional Operations: Enable (1) for pressure monitoring and maintenance
    // @Description: • Basic Operations: May disable (0) if pressure sensor not available
    // @Description: • Deep Water: Essential for operations below 50m depth
    // @Description: • Set FS_PRESS_MAX parameter based on housing specifications
    // @Description: 
    // @Description: Sensor Requirements:
    // @Description: • Internal pressure sensor installed in main electronics housing
    // @Description: • Calibrated pressure readings in Pascals (Pa)
    // @Description: • Regular sensor calibration for accurate pressure monitoring
    // @Description: • Environmental compensation for temperature effects
    // @Values: 0:Disabled,1:Warn only
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(failsafe_pressure, "FS_PRESS_ENABLE", FS_PRESS_DISABLED),

    // @Param: FS_TEMP_ENABLE
    // @DisplayName: Internal Temperature Failsafe Enable
    // @Description: Controls the vehicle response when internal electronics temperature exceeds safe operating limits. This system protects critical electronics from thermal damage and provides early warning of cooling system failures or excessive heat generation that could lead to electronics failure or reduced operational capability.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Electronics Protection: Prevents component damage from overheating
    // @Description: • Thermal Management: Monitors cooling system effectiveness
    // @Description: • Component Reliability: High temperatures reduce electronics lifespan
    // @Description: • Performance Impact: Overheating affects processor and sensor accuracy
    // @Description: 
    // @Description: Action Descriptions:
    // @Description: • Disabled (0): No temperature monitoring - Risk of thermal damage
    // @Description: • Warn Only (1): Alert operators of overheating - Recommended setting
    // @Description: 
    // @Description: Temperature Monitoring Benefits:
    // @Description: • Early detection of cooling system failures or blockages
    // @Description: • Protection of expensive electronics from thermal damage
    // @Description: • Performance optimization through thermal management
    // @Description: • Predictive maintenance for fans, heat sinks, and cooling systems
    // @Description: 
    // @Description: Safety and Performance Considerations:
    // @Description: • High temperatures can cause immediate electronics failure
    // @Description: • Thermal warnings should trigger reduced operational intensity
    // @Description: • Consider surface ascent if temperature continues rising
    // @Description: • Monitor correlation with internal pressure increases
    // @Description: 
    // @Description: Underwater Thermal Challenges:
    // @Description: • Limited heat dissipation in sealed pressure housings
    // @Description: • High-power electronics generate significant heat load
    // @Description: • Ambient water temperature affects cooling efficiency
    // @Description: • Thruster operation increases overall system heat generation
    // @Description: 
    // @Description: Configuration Guidelines:
    // @Description: • Professional Operations: Enable (1) for electronics protection
    // @Description: • High-power Systems: Essential for systems with significant heat generation
    // @Description: • Extended Missions: Important for long-duration underwater operations
    // @Description: • Set FS_TEMP_MAX based on component temperature specifications
    // @Description: 
    // @Description: Sensor Requirements:
    // @Description: • Internal temperature sensor in main electronics housing
    // @Description: • Sensor placement near heat-generating components
    // @Description: • Regular calibration for accurate temperature monitoring
    // @Description: • Integration with pressure monitoring for complete health assessment
    // @Values: 0:Disabled,1:Warn only
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(failsafe_temperature, "FS_TEMP_ENABLE", FS_TEMP_DISABLED),
    
#if AP_SUB_RC_ENABLED        
    // @Param: FS_THR_ENABLE
    // @DisplayName: Throttle Failsafe Enable
    // @Description: The throttle failsafe allows you to configure a software RC failsafe activated by a setting on the throttle input channel. It also enables RC failsafe on absence of RC signals being recieved.
    // @Values:  0:Disabled,1: Force effective control inputs to trim positions and prevent arming,2:Surface and hold on surface on failsafe 
    // @User: Standard
    GSCALAR(failsafe_throttle,  "FS_THR_ENABLE",   0),

    // @Param: FS_THR_VALUE
    // @DisplayName: Throttle Failsafe Value
    // @Description: The PWM level in microseconds on channel 3 below which throttle failsafe triggers
    // @Range: 910 1100
    // @Units: PWM
    // @Increment: 1
    // @User: Standard
    GSCALAR(failsafe_throttle_value, "FS_THR_VALUE",  FS_THR_VALUE_DEFAULT),
    
    // @Param: FLTMODE1
    // @DisplayName: Flight Mode 1
    // @Description: Flight mode selected when the PWM value of the flight mode channel (FLTMODE_CH) is 1230 microseconds or less. This represents the first position of a typical 6-position flight mode switch. Flight modes control how the autopilot interprets pilot inputs and manages vehicle movement underwater.
    // @Description: 
    // @Description: Underwater Flight Mode Applications:
    // @Description: • Manual (19): Direct thruster control, no assistance - Training and precision work
    // @Description: • Stabilize (0): Attitude stabilization with manual depth - Most common operational mode  
    // @Description: • AltHold (2): Depth hold with attitude stabilization - Hands-off depth control
    // @Description: • PosHold (16): Position and depth hold - Station-keeping mode
    // @Description: • Auto (3): Autonomous mission execution - Programmed operations
    // @Description: • Guided (4): External computer control - Advanced autonomy
    // @Description: 
    // @Description: Mode Selection Strategy:
    // @Description: • Position 1 (lowest PWM): Often set to Manual for emergency control
    // @Description: • Consider operator skill level and mission requirements
    // @Description: • Emergency modes should be easily accessible
    // @Description: • Common progression: Manual → Stabilize → AltHold → Auto
    // @Description: 
    // @Description: Underwater Mode Characteristics:
    // @Description: • Manual: Full pilot control, no automation - Requires skilled operator
    // @Description: • Stabilize: Attitude assistance, manual depth control - Good learning mode
    // @Description: • AltHold: Automatic depth control - Reduces pilot workload
    // @Description: • PosHold: Full position control - Ideal for inspection work
    // @Description: • Surface: Emergency ascent mode - Critical safety feature
    // @Description: • SurfTrak: Bottom-following mode - Specialized bottom operations
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Ensure operators are trained on selected flight modes
    // @Description: • Emergency modes (Manual, Surface) should be readily accessible
    // @Description: • Test mode transitions in safe environment before operations
    // @Description: • Consider including Surface mode in low switch positions for emergencies
    // @Values: 0:Stabilize,1:Acro,2:AltHold,3:Auto,4:Guided,7:Circle,9:Surface,16:PosHold,19:Manual,20:Motor Detect,21:SurfTrak
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(flight_mode1, "FLTMODE1",               (uint8_t)FLIGHT_MODE_1),

    // @Param: FLTMODE2
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 2
    // @Description: Flight mode when pwm of Flightmode channel(FLTMODE_CH) is >1230, <= 1360
    GSCALAR(flight_mode2, "FLTMODE2",               (uint8_t)FLIGHT_MODE_2),

    // @Param: FLTMODE3
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 3
    // @Description: Flight mode when pwm of Flightmode channel(FLTMODE_CH) is >1360, <= 1490
    GSCALAR(flight_mode3, "FLTMODE3",               (uint8_t)FLIGHT_MODE_3),

    // @Param: FLTMODE4
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 4
    // @Description: Flight mode when pwm of Flightmode channel(FLTMODE_CH) is >1490, <= 1620
    GSCALAR(flight_mode4, "FLTMODE4",               (uint8_t)FLIGHT_MODE_4),

    // @Param: FLTMODE5
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 5
    // @Description: Flight mode when pwm of Flightmode channel(FLTMODE_CH) is >1620, <= 1749
    GSCALAR(flight_mode5, "FLTMODE5",               (uint8_t)FLIGHT_MODE_5),

    // @Param: FLTMODE6
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 6
    // @Description: Flight mode when pwm of Flightmode channel(FLTMODE_CH) is >=1750
    GSCALAR(flight_mode6, "FLTMODE6",               (uint8_t)FLIGHT_MODE_6),

    // @Param: FLTMODE_CH
    // @DisplayName: Flightmode channel
    // @Description: RC Channel to use for flight mode control
    // @Values: 0:Disabled,5:Channel5,6:Channel6,7:Channel7,8:Channel8,9:Channel9,10:Channel 10,11:Channel 11,12:Channel 12,13:Channel 13,14:Channel 14,15:Channel 15
    // @User: Advanced
    GSCALAR(flight_mode_chan, "FLTMODE_CH",         0),

    // @Param: THR_ARM_POS
    // @DisplayName: Throttle arming position
    // @Description: Determines if throttle must be at min or within trim value to arm, if RC checks and RC_OPTION for "0" throttle are enabled.
    // @User: Standard
    // @Bitmask: 0:Throttle at or below min, 1: Throttle within a dead zone of RC trim value
    GSCALAR(thr_arming_position, "THR_ARM_POS", 1),    
#endif
    // @Param: FS_PRESS_MAX
    // @DisplayName: Internal Pressure Failsafe Threshold
    // @Description: Maximum allowable internal pressure in electronics enclosures before triggering failsafe warnings. This threshold detects pressure buildup that may indicate seal degradation, component overheating, or gas expansion that could compromise electronics or pressure housing integrity. The value should be set based on housing specifications and operating depth requirements.
    // @Description: 
    // @Description: Pressure Monitoring Context:
    // @Description: • Housing Integrity: Detects seal failure before catastrophic breach
    // @Description: • Component Safety: Prevents electronics damage from pressure differential
    // @Description: • Thermal Effects: High pressure may indicate component overheating
    // @Description: • Depth Correlation: Internal pressure increases with operating depth
    // @Description: 
    // @Description: Threshold Setting Guidelines:
    // @Description: • Consult pressure housing manufacturer specifications
    // @Description: • Consider maximum intended operating depth
    // @Description: • Account for thermal expansion of internal air
    // @Description: • Include safety margin above normal operating pressure
    // @Description: 
    // @Description: Pressure Sources and Causes:
    // @Description: • Seal Degradation: Slow pressure increase due to water ingress
    // @Description: • Thermal Expansion: Temperature-induced pressure rise
    // @Description: • Depth Effects: Ambient pressure affecting housing deformation
    // @Description: • Component Outgassing: Electronics releasing gases over time
    // @Description: 
    // @Description: Operating Depth Considerations:
    // @Description: • Surface Operations: Lower threshold suitable (100000-105000 Pa)
    // @Description: • Shallow Water (<50m): Moderate threshold (105000-110000 Pa)
    // @Description: • Deep Water (>50m): Higher threshold to account for depth effects
    // @Description: • Professional/Commercial: Set based on housing specifications
    // @Description: 
    // @Description: Safety and Maintenance:
    // @Description: • Regular monitoring helps predict housing failure
    // @Description: • Trending analysis more valuable than absolute thresholds  
    // @Description: • Rapid pressure increases indicate immediate attention needed
    // @Description: • Combine with temperature monitoring for complete assessment
    // @Description: 
    // @Description: Integration Requirements:
    // @Description: • Requires internal pressure sensor in main electronics housing
    // @Description: • Sensor calibration critical for accurate threshold detection
    // @Description: • Consider atmospheric pressure compensation
    // @Description: • Works with FS_PRESS_ENABLE to determine failsafe action
    // @Description: 
    // @Description: Typical Pressure Values:
    // @Description: • Sea level atmospheric: ~101325 Pa (standard atmosphere)
    // @Description: • Normal housing pressure: 101000-103000 Pa
    // @Description: • Warning threshold: 105000-110000 Pa (manufacturer dependent)
    // @Description: • Critical threshold: >110000 Pa (immediate attention required)
    // @Units: Pa
    // @Range: 100000 150000
    // @Increment: 1000
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(failsafe_pressure_max, "FS_PRESS_MAX", FS_PRESS_MAX_DEFAULT),

    // @Param: FS_TEMP_MAX
    // @DisplayName: Internal Temperature Failsafe Threshold
    // @Description: Maximum allowable internal electronics temperature before triggering failsafe warnings. This threshold protects critical electronics from thermal damage and provides early warning of cooling system failures or excessive heat generation. The value should be set below component maximum ratings with adequate safety margin.
    // @Description: 
    // @Description: Temperature Monitoring Context:
    // @Description: • Electronics Protection: Prevents component damage from overheating
    // @Description: • Performance Assurance: High temperatures degrade electronics performance
    // @Description: • Cooling System Health: Detects cooling system failures or blockages
    // @Description: • Component Lifespan: Thermal stress reduces electronics reliability
    // @Description: 
    // @Description: Threshold Setting Guidelines:
    // @Description: • Check component maximum operating temperature specifications
    // @Description: • Provide 10-20°C safety margin below component limits
    // @Description: • Consider ambient water temperature in operating environment
    // @Description: • Account for heat generation from high-power components
    // @Description: 
    // @Description: Heat Sources in Underwater Vehicles:
    // @Description: • Flight Control Computer: Primary heat source requiring cooling
    // @Description: • Power Electronics: ESCs and power distribution generate heat
    // @Description: • Camera/Video Systems: Significant heat generation during operation
    // @Description: • Communication Equipment: Radios and telemetry systems
    // @Description: 
    // @Description: Temperature Threshold Guidelines:
    // @Description: • 50-60°C: Conservative threshold for standard electronics
    // @Description: • 60-70°C: Standard operating threshold for most systems
    // @Description: • 70-80°C: Aggressive threshold for ruggedized components
    // @Description: • 80°C+: Only for military/industrial rated electronics
    // @Description: 
    // @Description: Environmental Considerations:
    // @Description: • Tropical Waters: Higher ambient temperature reduces cooling effectiveness
    // @Description: • Cold Water: Better cooling but consider condensation effects
    // @Description: • Shallow Operations: Higher solar heating effects
    // @Description: • Deep Operations: Stable low ambient temperature
    // @Description: 
    // @Description: Cooling System Integration:
    // @Description: • Passive Cooling: Heat sinks and thermal conduction to housing
    // @Description: • Active Cooling: Fans or water cooling systems
    // @Description: • Thermal Management: Component placement and airflow design
    // @Description: • Monitoring: Multiple temperature sensors for hotspot detection
    // @Description: 
    // @Description: Safety and Performance Impact:
    // @Description: • Immediate Risk: Component failure and system shutdown
    // @Description: • Performance Degradation: Reduced processing speed and accuracy
    // @Description: • Long-term Effects: Shortened component lifespan
    // @Description: • Mission Impact: Forced surface ascent for cooling
    // @Description: 
    // @Description: Response Actions:
    // @Description: • Reduce System Load: Disable non-essential systems
    // @Description: • Increase Cooling: Activate fans or reduce operational intensity
    // @Description: • Mission Modification: Move to cooler water or reduce depth
    // @Description: • Emergency Ascent: Surface for immediate cooling if temperature critical
    // @Description: 
    // @Description: Integration Requirements:
    // @Description: • Temperature sensor located near heat-generating components
    // @Description: • Multiple sensors for hotspot identification
    // @Description: • Works with FS_TEMP_ENABLE to determine failsafe action
    // @Description: • Consider correlation with internal pressure increases
    // @Units: degC
    // @Range: 40 100
    // @Increment: 5
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(failsafe_temperature_max, "FS_TEMP_MAX", FS_TEMP_MAX_DEFAULT),

    // @Param: SURFACE_MAX_THR
    // @DisplayName: Surface Maximum Throttle
    // @Description: Maximum throttle output for upward thrust when the vehicle is at or near the surface. This critical safety parameter prevents the vehicle from breaching the surface uncontrollably by progressively limiting upward thrust as the vehicle approaches the surface. The throttle limitation begins at 1 meter below surface and scales linearly to this maximum value at the surface.
    // @Description: 
    // @Description: Surface Operation Context:
    // @Description: • Breach Prevention: Prevents uncontrolled surface breaching during ascent
    // @Description: • Wave Interaction: Reduces impact of wave action on vehicle control
    // @Description: • Equipment Protection: Protects thrusters and sensors from air exposure
    // @Description: • Operator Safety: Prevents vehicle from launching out of water
    // @Description: 
    // @Description: Throttle Scaling Behavior:
    // @Description: • Depth > 1m: Full throttle authority (no limitation)
    // @Description: • Depth 0.5-1m: Progressive throttle reduction toward surface limit
    // @Description: • At Surface: Throttle limited to SURFACE_MAX_THR setting
    // @Description: • Only upward thrust limited, downward thrust remains unrestricted
    // @Description: 
    // @Description: Value Selection Guidelines:
    // @Description: • 0.05-0.1: Very conservative, minimal surface thrust - Good for calm conditions
    // @Description: • 0.1-0.2: Standard operation in moderate conditions (default range)
    // @Description: • 0.2-0.3: Rough surface conditions requiring more thrust authority
    // @Description: • 0.3+: Emergency situations or very rough sea states
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Too low: Vehicle may not maintain position in waves or current
    // @Description: • Too high: Risk of breaching surface and potential damage/injury
    // @Description: • Consider maximum wave height and surface conditions
    // @Description: • Account for vehicle buoyancy characteristics near surface
    // @Description: 
    // @Description: Environmental Factors:
    // @Description: • Calm water: Lower values (0.05-0.1) provide smooth surface approach
    // @Description: • Moderate waves: Medium values (0.1-0.2) for wave compensation
    // @Description: • Rough seas: Higher values (0.2-0.3) for maintaining control
    // @Description: • Strong surface current: May require higher values for station keeping
    // @Description: 
    // @Description: Integration with Other Systems:
    // @Description: • Works with surface detection based on depth sensors
    // @Description: • Coordinates with surface flight mode for automatic surfacing
    // @Description: • May interact with position hold systems during surface operations
    // @Description: • Consider GPS accuracy effects on surface position determination
    // @Description: 
    // @Description: Configuration Examples:
    // @Description: • Pool testing: 0.05 for very gentle surface interaction
    // @Description: • Calm lake operations: 0.1 (default) for standard surface control
    // @Description: • Ocean operations: 0.15-0.2 for wave compensation
    // @Description: • Heavy weather operations: 0.25-0.3 for maintaining surface position
    // @Range: 0.0 1.0
    // @Increment: 0.01
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(surface_max_throttle, "SURFACE_MAX_THR", 0.1f),

    // @Param: FS_TERRAIN_ENAB
    // @DisplayName: Terrain Failsafe Enable
    // @Description: Controls what action to take if terrain information is lost during AUTO mode
    // @Values: 0:Disarm, 1:Hold Position, 2:Surface
    // @User: Standard
    GSCALAR(failsafe_terrain, "FS_TERRAIN_ENAB", FS_TERRAIN_DISARM),

    // @Param: FS_PILOT_INPUT
    // @DisplayName: Pilot input failsafe action
    // @Description: Controls the vehicle response when no pilot input has been received for the timeout period specified by FS_PILOT_TIMEOUT. This failsafe prevents runaway vehicles when the operator becomes incapacitated or loses control of the input device. It is particularly critical for underwater operations where vehicle recovery may be impossible if control is lost.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Operator Safety: Detects when operator may be incapacitated or distracted
    // @Description: • Equipment Failure: Identifies joystick or control system malfunctions
    // @Description: • Communication Loss: Backup safety when pilot cannot send commands
    // @Description: • Autonomous Transition: Safe transition when switching to autonomous modes
    // @Description: 
    // @Description: Action Descriptions:
    // @Description: • Disabled (0): No action taken - Use only during autonomous operations
    // @Description: • Warn Only (1): Alert operators but continue current operation
    // @Description: • Disarm (2): Immediately disarm motors stopping all movement
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Disarm (2) recommended for most manual underwater operations
    // @Description: • Vehicle will stop all movement when pilot input is lost
    // @Description: • May cause vehicle to drift with current after disarming
    // @Description: • Consider buoyancy characteristics when selecting response
    // @Description: 
    // @Description: Operational Scenarios:
    // @Description: • Manual Operations: Disarm (2) prevents runaway vehicle
    // @Description: • Mixed Manual/Auto: Warn Only (1) during mode transitions
    // @Description: • Fully Autonomous: Disabled (0) when no pilot input expected
    // @Description: • Training: Disarm (2) for safety during learning operations
    // @Description: 
    // @Description: Input Detection:
    // @Description: • Monitors all pilot control inputs (roll, pitch, yaw, throttle)
    // @Description: • Small joystick movements reset the timeout timer
    // @Description: • Works with both joystick and traditional RC inputs
    // @Description: • Input filtering prevents false triggers from stick noise
    // @Description: 
    // @Description: Integration with Other Systems:
    // @Description: • Coordinates with other failsafe systems for comprehensive safety
    // @Description: • May be overridden by more critical failsafes (leak detection)
    // @Description: • Works with arming system to prevent unintended motor activation
    // @Description: • Logs failsafe activations for post-mission analysis
    // @Description: 
    // @Description: Configuration Recommendations:
    // @Description: • Manual Operations: Set to 2 (Disarm) for immediate motor shutdown
    // @Description: • Training: Always use 2 (Disarm) for maximum safety
    // @Description: • Autonomous Missions: Use 0 (Disabled) when no pilot input expected
    // @Description: • Testing: Use 1 (Warn Only) during system validation
    // @Description: 
    // @Description: Recovery Procedures:
    // @Description: • After disarm: Re-arm vehicle and resume operations
    // @Description: • Check pilot input system for malfunctions
    // @Description: • Verify operator alertness and capability
    // @Description: • Consider environmental factors affecting vehicle drift
    // @Values: 0:Disabled, 1:Warn Only, 2:Disarm
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(failsafe_pilot_input, "FS_PILOT_INPUT", FS_PILOT_INPUT_DISARM),

    // @Param: FS_PILOT_TIMEOUT
    // @DisplayName: Timeout for activation of pilot input failsafe
    // @Description: Maximum time interval without pilot input before the failsafe action is triggered. This timeout must balance preventing false triggers from brief operator pauses against prompt response to real control loss situations. The timeout should account for normal operator reaction times and control system characteristics.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Operator Attention: Accounts for normal pauses during complex operations
    // @Description: • Control System: Allows for joystick calibration and input processing delays
    // @Description: • Mission Profile: Different operations require different attention levels
    // @Description: • Emergency Response: Fast enough to prevent vehicle loss if operator incapacitated
    // @Description: 
    // @Description: Timeout Selection Guidelines:
    // @Description: • 0.5-1.0 seconds: Very sensitive, for continuous manual control operations
    // @Description: • 1.0-2.0 seconds: Standard setting balancing safety and false triggers
    // @Description: • 2.0-3.0 seconds: More permissive for operations requiring operator attention shifts
    // @Description: • 3.0 seconds: Maximum recommended for safety-critical operations
    // @Description: 
    // @Description: Operational Considerations:
    // @Description: • Precision Work: Longer timeout (2-3s) allows focused manipulation
    // @Description: • Rapid Maneuvering: Shorter timeout (1-2s) for continuous control
    // @Description: • Training Operations: Medium timeout (1.5-2.5s) balances safety and learning
    // @Description: • Multi-tasking: Longer timeout when operator attention divided
    // @Description: 
    // @Description: False Trigger Prevention:
    // @Description: • Too short may trigger during normal operation pauses
    // @Description: • Consider operator workload and attention requirements
    // @Description: • Account for time needed to switch between controls/displays
    // @Description: • Balance against need for prompt emergency response
    // @Description: 
    // @Description: Safety Balance:
    // @Description: • Shorter timeout: Faster emergency response but more false triggers
    // @Description: • Longer timeout: Fewer false triggers but delayed emergency response
    // @Description: • Consider consequences of both false triggers and missed emergencies
    // @Description: • Adjust based on operator experience and mission criticality
    // @Description: 
    // @Description: Integration Factors:
    // @Description: • Input processing delays in control system
    // @Description: • Communication latency between joystick and vehicle
    // @Description: • Operator reaction time and decision-making requirements
    // @Description: • Mission complexity and required operator attention division
    // @Description: 
    // @Description: Mission-Specific Recommendations:
    // @Description: • Scientific Sampling: 2.5-3.0s for detailed work requiring concentration
    // @Description: • Survey Operations: 2.0-2.5s for systematic coverage patterns
    // @Description: • Search and Recovery: 1.5-2.0s for dynamic maneuvering
    // @Description: • Emergency Response: 1.0-1.5s for rapid control requirements
    // @Description: • Training: 2.0-2.5s to reduce pressure on learning operators
    // @Units: s
    // @Range: 0.1 3.0
    // @Increment: 0.1
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(failsafe_pilot_input_timeout, "FS_PILOT_TIMEOUT", 3.0f),

    // @Param: XTRACK_ANG_LIM
    // @DisplayName: Crosstrack correction angle limit
    // @Description: Maximum allowed angle (in degrees) between current track and desired heading during waypoint navigation
    // @Range: 10 90
    // @User: Standard
    GSCALAR(xtrack_angle_limit,"XTRACK_ANG_LIM", 45),

    // @Param: WP_YAW_BEHAVIOR
    // @DisplayName: Yaw behaviour during missions
    // @Description: Determines how the autopilot controls the yaw during missions and RTL
    // @Values: 0:Never change yaw, 1:Face next waypoint, 2:Face next waypoint except RTL, 3:Face along GPS course, 4:Correct crosstrack error
    // @User: Standard
    GSCALAR(wp_yaw_behavior,  "WP_YAW_BEHAVIOR",    WP_YAW_BEHAVIOR_DEFAULT),

    // @Param: PILOT_SPEED_UP
    // @DisplayName: Pilot maximum vertical ascending speed
    // @Description: Maximum vertical ascending (upward) velocity that the pilot can command through joystick or RC input. This parameter directly affects ascent rate control and safety during underwater operations, particularly important for preventing rapid ascents that could cause decompression issues or surface breaching.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Emergency Ascent: Controls maximum rate for emergency surface procedures
    // @Description: • Pilot Workload: Limits accidental rapid ascents from aggressive stick inputs
    // @Description: • Buoyancy Control: Prevents overwhelming positive buoyancy during ascent
    // @Description: • Mission Safety: Ensures controlled ascent rates during normal operations
    // @Description: 
    // @Description: Speed Selection Guidelines:
    // @Description: • 50-100 cm/s: Conservative for precision work and training
    // @Description: • 100-200 cm/s: Standard operational range for most underwater missions
    // @Description: • 200-300 cm/s: Aggressive operations requiring rapid repositioning
    // @Description: • 300+ cm/s: Emergency situations only - risk of loss of control
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Rapid ascents can cause loss of vehicle control due to buoyancy changes
    // @Description: • High ascent rates may damage delicate equipment or payloads
    // @Description: • Consider maximum safe ascent rate for specific vehicle configuration
    // @Description: • Emergency surface mode may override this limit for safety
    // @Description: 
    // @Description: Operational Applications:
    // @Description: • Survey Operations: Lower speeds (50-100 cm/s) for precise maneuvering
    // @Description: • Search and Recovery: Medium speeds (100-200 cm/s) for efficient coverage
    // @Description: • Emergency Response: Higher speeds (200+ cm/s) for rapid repositioning
    // @Description: • Training: Conservative speeds (50-100 cm/s) for learning operations
    // @Description: 
    // @Description: Integration with Other Systems:
    // @Description: • Works with throttle deadzone (THR_DZ) for smooth control
    // @Description: • Coordinates with pilot acceleration (PILOT_ACCEL_Z) for comfort
    // @Description: • May be overridden by failsafe systems during emergencies
    // @Description: • Affects performance in AltHold and PosHold flight modes
    // @Units: cm/s
    // @Range: 20 500
    // @Increment: 10
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(pilot_speed_up,     "PILOT_SPEED_UP",   PILOT_VELZ_MAX),

    // @Param: PILOT_SPEED_DN
    // @DisplayName: Pilot maximum vertical descending speed
    // @Description: Maximum vertical descending (downward) velocity that the pilot can command through joystick or RC input. Controls descent rate during underwater operations and is critical for preventing uncontrolled dives, bottom collisions, and maintaining vehicle control during descent operations. A value of 0 uses the same limit as ascending speed.
    // @Description: 
    // @Description: Underwater Operation Context:
    // @Description: • Controlled Descent: Prevents rapid diving that could cause loss of control
    // @Description: • Bottom Approach: Controls approach speed to seafloor or structures
    // @Description: • Depth Transitions: Manages rate of change between operating depths
    // @Description: • Emergency Procedures: Limits descent speed during emergency operations
    // @Description: 
    // @Description: Speed Selection Guidelines:
    // @Description: • 0 cm/s: Uses PILOT_SPEED_UP value (symmetric ascent/descent limits)
    // @Description: • 50-100 cm/s: Conservative for precision bottom work and inspection
    // @Description: • 100-200 cm/s: Standard operational range for efficient depth changes
    // @Description: • 200+ cm/s: Rapid descent for time-critical operations
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Rapid descents increase risk of bottom collision and equipment damage
    // @Description: • High descent rates can overwhelm depth sensors and control systems
    // @Description: • Consider maximum safe descent rate for vehicle's buoyancy characteristics
    // @Description: • Bottom proximity sensors may override descent commands for safety
    // @Description: 
    // @Description: Operational Applications:
    // @Description: • Bottom Surveys: Slow descent (50-100 cm/s) for precise bottom approach
    // @Description: • Mid-water Operations: Medium descent (100-150 cm/s) for efficiency
    // @Description: • Deep Water Transit: Higher descent (150-200 cm/s) through empty water
    // @Description: • Emergency Dive: Rapid descent when surface conditions are hazardous
    // @Description: 
    // @Description: Integration Considerations:
    // @Description: • Works with rangefinder systems for bottom collision avoidance
    // @Description: • Coordinates with depth hold modes for smooth transitions
    // @Description: • May be limited by thruster power and vehicle hydrodynamics
    // @Description: • Consider water density effects on descent rate control
    // @Description: 
    // @Description: Configuration Recommendations:
    // @Description: • New operators: Set to 100 cm/s or less for safe learning
    // @Description: • Experienced operators: 150-200 cm/s for operational efficiency
    // @Description: • Precision work: 50-75 cm/s for delicate maneuvering
    // @Description: • Set to 0 for symmetric ascent/descent behavior
    // @Units: cm/s
    // @Range: 0 500
    // @Increment: 10
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(pilot_speed_dn,     "PILOT_SPEED_DN",   0),

    // @Param: PILOT_SPEED
    // @DisplayName: Pilot maximum horizontal speed
    // @Description: The maximum horizontal velocity the pilot may request in cm/s
    // @Units: cm/s
    // @Range: 10 500
    // @Increment: 10
    // @User: Standard
    GSCALAR(pilot_speed,     "PILOT_SPEED",   PILOT_SPEED_DEFAULT),

    // @Param: PILOT_ACCEL_Z
    // @DisplayName: Pilot vertical acceleration
    // @Description: The vertical acceleration used when pilot is controlling the altitude
    // @Units: cm/s/s
    // @Range: 50 500
    // @Increment: 10
    // @User: Standard
    GSCALAR(pilot_accel_z,  "PILOT_ACCEL_Z",    PILOT_ACCEL_Z_DEFAULT),

    // @Param: THR_DZ
    // @DisplayName: Throttle deadzone
    // @Description: The PWM deadzone in microseconds above and below mid throttle. Used in AltHold, Loiter, PosHold flight modes
    // @User: Standard
    // @Range: 0 300
    // @Units: PWM
    // @Increment: 1
    GSCALAR(throttle_deadzone,  "THR_DZ",    THR_DZ_DEFAULT),

    // @Param: LOG_BITMASK
    // @DisplayName: Log bitmask
    // @Description: 4 byte bitmap of log types to enable
    // @Bitmask: 0:ATTITUDE_FAST,1:ATTITUDE_MED,2:GPS,3:PM,4:CTUN,5:NTUN,6:RCIN,7:IMU,8:CMD,9:CURRENT,10:RCOUT,11:OPTFLOW,12:PID,13:COMPASS,14:INAV,15:CAMERA,17:MOTBATT,18:IMU_FAST,19:IMU_RAW
    // @User: Standard
    GSCALAR(log_bitmask,    "LOG_BITMASK",          DEFAULT_LOG_BITMASK),

    // @Param: ANGLE_MAX
    // @DisplayName: Angle Max
    // @Description: Maximum lean angle in all flight modes
    // @Units: cdeg
    // @Increment: 10
    // @Range: 1000 8000
    // @User: Advanced
    ASCALAR(angle_max, "ANGLE_MAX",                 DEFAULT_ANGLE_MAX),

    // @Param: FS_EKF_ACTION
    // @DisplayName: EKF Failsafe Action
    // @Description: Controls the action that will be taken when an EKF failsafe is invoked
    // @Values: 0:Disabled, 1:Warn only, 2:Disarm
    // @User: Advanced
    GSCALAR(fs_ekf_action, "FS_EKF_ACTION",    FS_EKF_ACTION_DEFAULT),

    // @Param: FS_EKF_THRESH
    // @DisplayName: EKF failsafe variance threshold
    // @Description: Allows setting the maximum acceptable compass and velocity variance
    // @Values: 0.6:Strict, 0.8:Default, 1.0:Relaxed
    // @User: Advanced
    GSCALAR(fs_ekf_thresh, "FS_EKF_THRESH",    FS_EKF_THRESHOLD_DEFAULT),

    // @Param: FS_CRASH_CHECK
    // @DisplayName: Crash check enable
    // @Description: This enables automatic crash checking. When enabled the motors will disarm if a crash is detected.
    // @Values: 0:Disabled,1:Warn only,2:Disarm
    // @User: Advanced
    GSCALAR(fs_crash_check, "FS_CRASH_CHECK",    FS_CRASH_DISABLED),

    // @Param: JS_GAIN_DEFAULT
    // @DisplayName: Default gain at boot
    // @Description: Default joystick gain applied at system startup, determining the sensitivity of pilot inputs to vehicle response. This parameter sets the initial control sensitivity balance between precise maneuvering and responsive control. The gain can be adjusted in flight using configured button functions, but this value provides the starting point for operations.
    // @Description: 
    // @Description: Underwater Control Context:
    // @Description: • Joystick Sensitivity: Controls how aggressively vehicle responds to stick inputs
    // @Description: • Precision vs Speed: Lower gains for precision work, higher for transit
    // @Description: • Operator Preference: Different operators may prefer different sensitivity levels
    // @Description: • Mission Requirements: Inspection work needs lower gains than search operations
    // @Description: 
    // @Description: Gain Level Guidelines:
    // @Description: • 0.1-0.3: Very low sensitivity for precision inspection and delicate work
    // @Description: • 0.3-0.5: Moderate sensitivity suitable for most general operations
    // @Description: • 0.5-0.7: Higher sensitivity for efficient maneuvering and transit
    // @Description: • 0.7-1.0: Maximum sensitivity for experienced operators and emergency situations
    // @Description: 
    // @Description: Operational Applications:
    // @Description: • Scientific Sampling: Low gain (0.2-0.4) for precise instrument positioning
    // @Description: • Visual Inspection: Medium gain (0.4-0.6) balancing precision and coverage
    // @Description: • Search Operations: Higher gain (0.6-0.8) for efficient area coverage
    // @Description: • Emergency Response: Maximum gain (0.8-1.0) for rapid maneuvering
    // @Description: 
    // @Description: Integration with Gain Control:
    // @Description: • Must be within JS_GAIN_MIN and JS_GAIN_MAX range limits
    // @Description: • Can be adjusted in flight using button functions or GCS commands
    // @Description: • Current gain value reported via MAVLink NAMED_VALUE_FLOAT message
    // @Description: • JS_GAIN_STEPS parameter controls how many adjustment levels are available
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Too low: May prevent adequate emergency response capability
    // @Description: • Too high: Risk of over-controlling and vehicle instability
    // @Description: • Consider operator experience level when setting default
    // @Description: • Ensure gain can be quickly adjusted for different mission phases
    // @Description: 
    // @Description: Operator Training Recommendations:
    // @Description: • New operators: Start with 0.3-0.4 for safe learning environment
    // @Description: • Experienced operators: 0.5-0.6 for balanced operational capability
    // @Description: • Experts: 0.6+ for maximum operational efficiency
    // @Description: • Always test gain settings in safe environment before operations
    // @User: Standard
    // @Range: 0.1 1.0
    // @Increment: 0.05
    // @RebootRequired: False
    GSCALAR(gain_default, "JS_GAIN_DEFAULT", 0.5),

    // @Param: JS_GAIN_MAX
    // @DisplayName: Maximum joystick gain
    // @Description: Maximum joystick gain
    // @User: Standard
    // @Range: 0.2 1.0
    GSCALAR(maxGain, "JS_GAIN_MAX", 1.0),

    // @Param: JS_GAIN_MIN
    // @DisplayName: Minimum joystick gain
    // @Description: Minimum joystick gain
    // @User: Standard
    // @Range: 0.1 0.8
    GSCALAR(minGain, "JS_GAIN_MIN", 0.25),

    // @Param: JS_GAIN_STEPS
    // @DisplayName: Gain steps
    // @Description: Controls the number of steps between minimum and maximum joystick gain when the gain is adjusted using buttons. Set to 1 to always use JS_GAIN_DEFAULT.
    // @User: Standard
    // @Range: 1 10
    GSCALAR(numGainSettings, "JS_GAIN_STEPS", 4),

    // @Param: JS_LIGHTS_STEPS
    // @DisplayName: Lights brightness steps
    // @Description: Number of discrete brightness levels available when adjusting LED lights using joystick buttons or assigned controls. This parameter determines the granularity of light control, affecting both precision of illumination adjustment and operational convenience during underwater missions.
    // @Description: 
    // @Description: Underwater Lighting Context:
    // @Description: • Visibility Control: Fine-tuning illumination for optimal visual conditions
    // @Description: • Camera Operations: Adjusting lighting for video recording and photography
    // @Description: • Power Management: Controlling LED power consumption for extended missions
    // @Description: • Marine Life: Minimizing disturbance through appropriate light levels
    // @Description: 
    // @Description: Step Count Guidelines:
    // @Description: • 3-4 steps: Basic control (Off, Low, Medium, High) - Simple operations
    // @Description: • 5-8 steps: Standard control providing good balance of precision and simplicity
    // @Description: • 8-10 steps: Fine control for professional photography and detailed inspection
    // @Description: • 10 steps: Maximum precision for scientific and commercial applications
    // @Description: 
    // @Description: Operational Applications:
    // @Description: • Scientific Work: More steps (8-10) for precise illumination control
    // @Description: • General Operations: Medium steps (5-7) for practical light adjustment
    // @Description: • Training: Fewer steps (3-5) to simplify controls for new operators
    // @Description: • Emergency: Ensure rapid access to maximum brightness when needed
    // @Description: 
    // @Description: Integration with Control Systems:
    // @Description: • Works with joystick button functions for light control
    // @Description: • Coordinated with servo output channels assigned to lights
    // @Description: • May integrate with automatic camera exposure systems
    • @Description: • Can be controlled via ground control station commands
    // @Description: 
    // @Description: Underwater Lighting Considerations:
    // @Description: • Water Absorption: Light intensity reduces rapidly with distance underwater
    // @Description: • Backscatter: High intensity lights can create glare in turbid water
    // @Description: • Color Temperature: LED color affects underwater visibility and camera quality
    // @Description: • Marine Life Impact: Excessive lighting may disturb sensitive organisms
    // @Description: 
    // @Description: Power Management:
    // @Description: • Lower brightness steps conserve battery power
    // @Description: • Stepped control allows balancing illumination needs with endurance
    // @Description: • Consider thermal effects of high-power LED operation
    // @Description: • Integration with battery monitoring for power-aware lighting
    // @Description: 
    // @Description: Button Assignment Workflow:
    // @Description: • Assign joystick buttons to lights_increase and lights_decrease functions
    // @Description: • Step through brightness levels by pressing assigned buttons
    // @Description: • Current brightness level may be displayed on GCS or OSD
    // @Description: • Brightness range defined by servo output channel configuration
    // @Description: 
    // @Description: Configuration Examples:
    // @Description: • Basic ROV: 4 steps (Off, 33%, 66%, 100%) for simple operation
    // @Description: • Scientific ROV: 8 steps providing 12.5% increments for precise control
    // @Description: • Professional ROV: 10 steps (10% increments) for maximum flexibility
    // @Description: • Training ROV: 3 steps (Off, 50%, 100%) to minimize complexity
    // @User: Standard
    // @Range: 1 10
    // @Increment: 1
    // @Units: steps
    // @RebootRequired: False
    GSCALAR(lights_steps, "JS_LIGHTS_STEPS", 8),

    // @Param: JS_THR_GAIN
    // @DisplayName: Throttle gain scalar
    // @Description: Scalar for gain on the throttle channel. Gets scaled with the current JS gain
    // @User: Standard
    // @Range: 0.5 4.0
    GSCALAR(throttle_gain, "JS_THR_GAIN", 1.0f),

    // @Param: FRAME_CONFIG
    // @DisplayName: Frame configuration
    // @Description: Defines the vehicle's thruster configuration and motor mixing algorithms. This critical parameter must match the physical thruster arrangement and determines how pilot inputs are translated into individual thruster commands. Incorrect configuration will result in unpredictable vehicle behavior and potential loss of control.
    // @Description: 
    // @Description: Frame Configuration Options:
    // @Description: • BlueROV1 (0): Original BlueROV with 4 horizontal + 2 vertical thrusters
    // @Description: • Vectored (1): Standard vectored thruster arrangement for full 6DOF control
    // @Description: • Vectored_6DOF (2): Full 6-degrees-of-freedom thruster configuration
    // @Description: • Vectored_6DOF_90 (3): 6DOF configuration rotated 90 degrees
    // @Description: • SimpleROV-3 (4): Simplified 3-thruster configuration for basic movement
    // @Description: • SimpleROV-4 (5): 4-thruster configuration for enhanced control
    // @Description: • SimpleROV-5 (6): 5-thruster configuration balancing complexity and capability
    // @Description: • Custom (7): User-defined thruster configuration requiring custom mixing
    // @Description: 
    // @Description: Thruster Configuration Impact:
    // @Description: • Controls mapping of pilot inputs (roll, pitch, yaw, throttle) to thrusters
    // @Description: • Determines vehicle's degrees of freedom and maneuverability
    // @Description: • Affects power distribution and efficiency characteristics
    // @Description: • Influences redundancy and fault tolerance capabilities
    // @Description: 
    // @Description: Configuration Selection Guidelines:
    // @Description: • BlueROV1: Original BlueROV hardware configuration
    // @Description: • Vectored: Most common configuration for general-purpose ROVs
    // @Description: • Vectored_6DOF: Full maneuverability for complex inspection tasks
    // @Description: • SimpleROV configurations: Cost-effective designs with reduced capability
    // @Description: • Custom: Advanced users with non-standard thruster arrangements
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • CRITICAL: Must match actual vehicle thruster configuration exactly
    // @Description: • Incorrect setting causes unpredictable movement and loss of control
    // @Description: • Test in safe environment after any configuration changes
    // @Description: • Verify thruster directions match expected movement patterns
    // @Description: • Requires reboot to take effect - plan configuration changes carefully
    // @Description: 
    // @Description: Degrees of Freedom by Configuration:
    // @Description: • SimpleROV-3/4: Limited DOF, typically forward/back, up/down, yaw
    // @Description: • Vectored: 5-6 DOF depending on thruster arrangement
    // @Description: • Vectored_6DOF: Full 6 DOF including lateral translation and roll
    // @Description: • Custom: Variable based on specific thruster configuration
    // @Description: 
    // @Description: Integration Requirements:
    // @Description: • Must coordinate with motor output channel assignments (SERVO functions)
    // @Description: • Requires proper ESC calibration for all configured thrusters
    // @Description: • Motor direction settings must match frame configuration expectations
    // @Description: • Thrust curve parameters should be optimized for chosen configuration
    // @Description: 
    // @Description: Configuration Testing Protocol:
    // @Description: • Use Motor Test function to verify each thruster direction
    // @Description: • Test all movement axes (forward/back, left/right, up/down, rotations)
    // @Description: • Verify movement directions match pilot input expectations
    // @Description: • Test in Stabilize mode before attempting advanced flight modes
    // @User: Standard
    // @RebootRequired: True
    // @Values: 0:BlueROV1, 1:Vectored, 2:Vectored_6DOF, 3:Vectored_6DOF_90, 4:SimpleROV-3, 5:SimpleROV-4, 6:SimpleROV-5, 7:Custom
    GSCALAR(frame_configuration, "FRAME_CONFIG", AP_Motors6DOF::SUB_FRAME_VECTORED),

    // @Group: BTN0_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_0,                   "BTN0_", JSButton),

    // @Group: BTN1_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_1,                   "BTN1_", JSButton),

    // @Group: BTN2_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_2,                   "BTN2_", JSButton),

    // @Group: BTN3_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_3,                   "BTN3_", JSButton),

    // @Group: BTN4_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_4,                   "BTN4_", JSButton),

    // @Group: BTN5_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_5,                   "BTN5_", JSButton),

    // @Group: BTN6_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_6,                   "BTN6_", JSButton),

    // @Group: BTN7_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_7,                   "BTN7_", JSButton),

    // @Group: BTN8_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_8,                   "BTN8_", JSButton),

    // @Group: BTN9_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_9,                   "BTN9_", JSButton),

    // @Group: BTN10_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_10,                   "BTN10_", JSButton),

    // @Group: BTN11_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_11,                   "BTN11_", JSButton),

    // @Group: BTN12_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_12,                   "BTN12_", JSButton),

    // @Group: BTN13_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_13,                   "BTN13_", JSButton),

    // @Group: BTN14_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_14,                   "BTN14_", JSButton),

    // @Group: BTN15_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_15,                   "BTN15_", JSButton),

    // @Group: BTN16_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_16,                   "BTN16_", JSButton),

    // @Group: BTN17_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_17,                   "BTN17_", JSButton),

    // @Group: BTN18_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_18,                   "BTN18_", JSButton),

    // @Group: BTN19_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_19,                   "BTN19_", JSButton),

    // @Group: BTN20_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_20,                   "BTN20_", JSButton),

    // @Group: BTN21_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_21,                   "BTN21_", JSButton),

    // @Group: BTN22_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_22,                   "BTN22_", JSButton),

    // @Group: BTN23_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_23,                   "BTN23_", JSButton),

    // @Group: BTN24_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_24,                   "BTN24_", JSButton),

    // @Group: BTN25_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_25,                   "BTN25_", JSButton),

    // @Group: BTN26_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_26,                   "BTN26_", JSButton),

    // @Group: BTN27_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_27,                   "BTN27_", JSButton),

    // @Group: BTN28_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_28,                   "BTN28_", JSButton),

    // @Group: BTN29_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_29,                   "BTN29_", JSButton),

    // @Group: BTN30_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_30,                   "BTN30_", JSButton),

    // @Group: BTN31_
    // @Path: ../libraries/AP_JSButton/AP_JSButton.cpp
    GGROUP(jbtn_31,                   "BTN31_", JSButton),

    // @Param: RC_SPEED
    // @DisplayName: ESC Update Speed
    // @Description: This is the speed in Hertz that your ESCs will receive updates
    // @Units: Hz
    // @Range: 50 490
    // @Increment: 1
    // @User: Advanced
    GSCALAR(rc_speed, "RC_SPEED",              RC_SPEED_DEFAULT),

    // @Param: ACRO_RP_P
    // @DisplayName: Acro Roll and Pitch P gain
    // @Description: Converts pilot roll and pitch into a desired rate of rotation in ACRO and SPORT mode.  Higher values mean faster rate of rotation.
    // @Range: 1 10
    // @User: Standard
    GSCALAR(acro_rp_p,                 "ACRO_RP_P",           ACRO_RP_P),

    // @Param: ACRO_YAW_P
    // @DisplayName: Acro Yaw P gain
    // @Description: Converts pilot yaw input into a desired rate of rotation.  Higher values mean faster rate of rotation.
    // @Range: 1 10
    // @User: Standard
    GSCALAR(acro_yaw_p,                 "ACRO_YAW_P",           ACRO_YAW_P),

    // @Param: ACRO_BAL_ROLL
    // @DisplayName: Acro Balance Roll
    // @Description: rate at which roll angle returns to level in acro mode.  A higher value causes the vehicle to return to level faster.
    // @Range: 0 3
    // @Increment: 0.1
    // @User: Advanced
    GSCALAR(acro_balance_roll,      "ACRO_BAL_ROLL",    ACRO_BALANCE_ROLL),

    // @Param: ACRO_BAL_PITCH
    // @DisplayName: Acro Balance Pitch
    // @Description: rate at which pitch angle returns to level in acro mode.  A higher value causes the vehicle to return to level faster.
    // @Range: 0 3
    // @Increment: 0.1
    // @User: Advanced
    GSCALAR(acro_balance_pitch,     "ACRO_BAL_PITCH",   ACRO_BALANCE_PITCH),

    // @Param: ACRO_TRAINER
    // @DisplayName: Acro Trainer
    // @Description: Type of trainer used in acro mode
    // @Values: 0:Disabled,1:Leveling,2:Leveling and Limited
    // @User: Advanced
    GSCALAR(acro_trainer,   "ACRO_TRAINER",     ACRO_TRAINER_LIMITED),

    // @Param: ACRO_EXPO
    // @DisplayName: Acro Expo
    // @Description: Acro roll/pitch Expo to allow faster rotation when stick at edges
    // @Values: 0:Disabled,0.1:Very Low,0.2:Low,0.3:Medium,0.4:High,0.5:Very High
    // @User: Advanced
    GSCALAR(acro_expo,  "ACRO_EXPO",    ACRO_EXPO_DEFAULT),

    // variables not in the g class which contain EEPROM saved variables

#if AP_CAMERA_ENABLED
    // @Group: CAM
    // @Path: ../libraries/AP_Camera/AP_Camera.cpp
    GOBJECT(camera, "CAM", AP_Camera),
#endif

#if AP_RELAY_ENABLED
    // @Group: RELAY
    // @Path: ../libraries/AP_Relay/AP_Relay.cpp
    GOBJECT(relay,                  "RELAY", AP_Relay),
#endif

    // @Group: COMPASS_
    // @Path: ../libraries/AP_Compass/AP_Compass.cpp
    GOBJECT(compass,        "COMPASS_", Compass),

    // @Group: INS
    // @Path: ../libraries/AP_InertialSensor/AP_InertialSensor.cpp
    GOBJECT(ins,            "INS", AP_InertialSensor),

    // @Group: WPNAV_
    // @Path: ../libraries/AC_WPNav/AC_WPNav.cpp
    GOBJECT(wp_nav, "WPNAV_",       AC_WPNav),

    // @Group: LOIT_
    // @Path: ../libraries/AC_WPNav/AC_Loiter.cpp
    GOBJECT(loiter_nav, "LOIT_", AC_Loiter),

#if CIRCLE_NAV_ENABLED
    // @Group: CIRCLE_
    // @Path: ../libraries/AC_WPNav/AC_Circle.cpp
    GOBJECT(circle_nav, "CIRCLE_",  AC_Circle),
#endif

    // @Group: ATC_
    // @Path: ../libraries/AC_AttitudeControl/AC_AttitudeControl.cpp,../libraries/AC_AttitudeControl/AC_AttitudeControl_Sub.cpp
    GOBJECT(attitude_control, "ATC_", AC_AttitudeControl_Sub),

    // @Group: PSC
    // @Path: ../libraries/AC_AttitudeControl/AC_PosControl.cpp
    GOBJECT(pos_control, "PSC", AC_PosControl),

    // @Group: AHRS_
    // @Path: ../libraries/AP_AHRS/AP_AHRS.cpp
    GOBJECT(ahrs,                   "AHRS_",    AP_AHRS),

#if HAL_MOUNT_ENABLED
    // @Group: MNT
    // @Path: ../libraries/AP_Mount/AP_Mount.cpp
    GOBJECT(camera_mount,           "MNT",  AP_Mount),
#endif

    // @Group: BATT
    // @Path: ../libraries/AP_BattMonitor/AP_BattMonitor.cpp
    GOBJECT(battery,                "BATT",         AP_BattMonitor),

    // @Group: ARMING_
    // @Path: AP_Arming_Sub.cpp,../libraries/AP_Arming/AP_Arming.cpp
    GOBJECT(arming, "ARMING_", AP_Arming_Sub),

    // @Group: BRD_
    // @Path: ../libraries/AP_BoardConfig/AP_BoardConfig.cpp
    GOBJECT(BoardConfig,            "BRD_",       AP_BoardConfig),

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    // @Group: CAN_
    // @Path: ../libraries/AP_CANManager/AP_CANManager.cpp
    GOBJECT(can_mgr,        "CAN_",       AP_CANManager),
#endif

#if AP_SIM_ENABLED
    // @Group: SIM_
    // @Path: ../libraries/SITL/SITL.cpp
    GOBJECT(sitl, "SIM_", SITL::SIM),
#endif

    // @Group: BARO
    // @Path: ../libraries/AP_Baro/AP_Baro.cpp
    GOBJECT(barometer, "BARO", AP_Baro),

    // GPS driver
    // @Group: GPS
    // @Path: ../libraries/AP_GPS/AP_GPS.cpp
    GOBJECT(gps, "GPS", AP_GPS),

    // Leak detector
    // @Group: LEAK
    // @Path: ../libraries/AP_LeakDetector/AP_LeakDetector.cpp
    GOBJECT(leak_detector, "LEAK", AP_LeakDetector),

    // @Group: SCHED_
    // @Path: ../libraries/AP_Scheduler/AP_Scheduler.cpp
    GOBJECT(scheduler, "SCHED_", AP_Scheduler),

#if AVOIDANCE_ENABLED
    // @Group: AVOID_
    // @Path: ../libraries/AC_Avoidance/AC_Avoid.cpp
    GOBJECT(avoid,      "AVOID_",   AC_Avoid),
#endif

#if HAL_RALLY_ENABLED
    // @Group: RALLY_
    // @Path: ../libraries/AP_Rally/AP_Rally.cpp
    GOBJECT(rally,      "RALLY_",   AP_Rally),
#endif

    // @Group: MOT_
    // @Path: ../libraries/AP_Motors/AP_Motors6DOF.cpp,../libraries/AP_Motors/AP_MotorsMulticopter.cpp
    GOBJECT(motors, "MOT_",         AP_Motors6DOF),

#if RCMAP_ENABLED
    // @Group: RCMAP_
    // @Path: ../libraries/AP_RCMapper/AP_RCMapper.cpp
    GOBJECT(rcmap, "RCMAP_",        RCMapper),
#endif

#if HAL_NAVEKF2_AVAILABLE
    // @Group: EK2_
    // @Path: ../libraries/AP_NavEKF2/AP_NavEKF2.cpp
    GOBJECTN(ahrs.EKF2, NavEKF2, "EK2_", NavEKF2),
#endif

#if HAL_NAVEKF3_AVAILABLE
    // @Group: EK3_
    // @Path: ../libraries/AP_NavEKF3/AP_NavEKF3.cpp
    GOBJECTN(ahrs.EKF3, NavEKF3, "EK3_", NavEKF3),
#endif

    // @Group: MIS_
    // @Path: ../libraries/AP_Mission/AP_Mission.cpp
    GOBJECT(mission, "MIS_",       AP_Mission),

#if AP_RANGEFINDER_ENABLED
    // @Group: RNGFND
    // @Path: ../libraries/AP_RangeFinder/AP_RangeFinder.cpp
    GOBJECT(rangefinder,   "RNGFND", RangeFinder),

    // @Param: RNGFND_SQ_MIN
    // @DisplayName: Rangefinder signal quality minimum
    // @Description: Minimum signal quality threshold for accepting rangefinder distance measurements. This parameter filters out poor-quality readings that could cause erratic behavior in altitude control, collision avoidance, and bottom-following modes. Signal quality is typically affected by target surface properties, beam angle, and environmental conditions.
    // @Description: 
    // @Description: Underwater Rangefinder Context:
    // @Description: • Bottom Detection: Critical for bottom-following and collision avoidance
    // @Description: • Surface Reflectance: Different bottom types produce varying signal quality
    // @Description: • Water Clarity: Turbidity and particles affect acoustic and optical sensors
    // @Description: • Mounting Position: Sensor angle and location influence signal quality
    // @Description: 
    // @Description: Signal Quality Factors:
    // @Description: • Target Surface: Hard, flat surfaces provide best signal quality
    // @Description: • Beam Angle: Perpendicular beams give strongest return signals
    // @Description: • Environmental Noise: Marine life, debris, and water movement affect readings
    // @Description: • Sensor Technology: Sonar vs optical sensors have different quality characteristics
    // @Description: 
    // @Description: Quality Threshold Guidelines:
    // @Description: • 0-20: Very permissive, accepts most readings - Use only in controlled environments
    // @Description: • 20-40: Moderate filtering, balances availability with accuracy
    // @Description: • 40-60: Standard filtering for most underwater operations (default range)
    // @Description: • 60-80: Strict filtering for precision applications
    // @Description: • 80-100: Very strict, only highest quality readings accepted
    // @Description: 
    // @Description: Operational Considerations:
    // @Description: • Rocky/uneven terrain: Lower thresholds to maintain readings
    // @Description: • Muddy/soft bottoms: May require lower thresholds due to poor reflection
    // @Description: • Clear water/hard bottom: Can use higher thresholds for accuracy
    // @Description: • Turbid water: Lower thresholds to maintain sensor functionality
    // @Description: 
    // @Description: Safety and Performance Impact:
    // @Description: • Too high: May lose bottom detection in challenging conditions
    // @Description: • Too low: Poor readings may cause erratic altitude control behavior
    // @Description: • Balance between sensor availability and measurement accuracy
    // @Description: • Critical for safe operation in bottom-following modes
    // @Description: 
    // @Description: Integration with Other Systems:
    // @Description: • Works with SURFTRAK mode for bottom-following operations
    // @Description: • Supports collision avoidance systems
    // @Description: • Integrates with altitude hold functionality
    // @Description: • May be used for precision landing operations
    // @Description: 
    // @Description: Sensor-Specific Recommendations:
    // @Description: • Acoustic sensors: 30-50 for most underwater applications
    // @Description: • Optical sensors: 40-60 depending on water clarity
    // @Description: • Multi-beam sonar: 20-40 due to multiple beam processing
    // @Description: • Test specific sensor performance in operational environment
    // @Range: 0 100
    // @Increment: 5
    // @User: Advanced
    // @RebootRequired: False
    GSCALAR(rangefinder_signal_min, "RNGFND_SQ_MIN", RANGEFINDER_SIGNAL_MIN_DEFAULT),

    // @Param: SURFTRAK_DEPTH
    // @DisplayName: SURFTRAK minimum depth
    // @Description: Minimum water depth required before SURFTRAK mode can be engaged. This safety parameter prevents activation of bottom-following mode when the vehicle is too close to the surface, which could cause surface breaching or loss of control. SURFTRAK mode maintains a constant altitude above the bottom using downward-facing rangefinder sensors.
    // @Description: 
    // @Description: SURFTRAK Mode Context:
    // @Description: • Bottom Following: Maintains constant altitude above seafloor or lake bottom
    // @Description: • Survey Operations: Enables consistent sensor distance for mapping and inspection
    // @Description: • Collision Avoidance: Prevents vehicle from contacting bottom during operations
    // @Description: • Automated Navigation: Allows autonomous bottom-following missions
    // @Description: 
    // @Description: Minimum Depth Safety:
    // @Description: • Surface Protection: Prevents mode activation when close to surface
    // @Description: • Sensor Range: Ensures adequate space for rangefinder operation
    // @Description: • Control Authority: Provides room for altitude corrections without surfacing
    // @Description: • Emergency Clearance: Allows space for emergency ascent if needed
    // @Description: 
    // @Description: Depth Selection Guidelines:
    // @Description: • 200-300 cm: Conservative setting for most operations (provides 2-3m clearance)
    // @Description: • 150-200 cm: Standard operational setting balancing safety and capability
    // @Description: • 100-150 cm: Aggressive setting for shallow water operations
    // @Description: • 300+ cm: Very conservative for deep water or training operations
    // @Description: 
    // @Description: Operational Considerations:
    // @Description: • Water Depth: Must have adequate total depth for safe operation
    // @Description: • Bottom Terrain: Consider maximum expected bottom variations
    // @Description: • Sensor Range: Ensure rangefinder can operate effectively at chosen depth
    // @Description: • Mission Profile: Survey work may require different depth than transit
    // @Description: 
    // @Description: Safety Considerations:
    // @Description: • Too shallow: Risk of surface breaching during bottom-following
    // @Description: • Too deep: May unnecessarily limit operational capability
    // @Description: • Consider maximum wave height when operating near surface
    // @Description: • Account for tidal variations in coastal operations
    // @Description: 
    // @Description: Integration Requirements:
    // @Description: • Requires functioning downward-facing rangefinder sensor
    // @Description: • Works with depth sensors for accurate depth determination
    // @Description: • Coordinates with altitude hold control systems
    // @Description: • May interact with collision avoidance systems
    // @Description: 
    // @Description: Environmental Factors:
    // @Description: • Lake Operations: Consider thermoclines affecting buoyancy
    // @Description: • Ocean Operations: Account for waves and surface conditions
    // @Description: • River Operations: Consider current effects on vehicle stability
    // @Description: • Confined Spaces: May need reduced depth for overhead clearance
    // @Description: 
    // @Description: Mission Applications:
    // @Description: • Benthic Surveys: Maintains consistent altitude above seafloor
    // @Description: • Pipeline Inspection: Follows bottom contours at safe altitude
    // @Description: • Archaeological Work: Precise bottom-following for artifact discovery
    // @Description: • Environmental Monitoring: Consistent sensor positioning above bottom
    // @Units: cm
    // @Range: 50 1000
    // @Increment: 10
    // @User: Standard
    // @RebootRequired: False
    GSCALAR(surftrak_depth, "SURFTRAK_DEPTH", SURFTRAK_DEPTH_DEFAULT),
#endif

#if AP_TERRAIN_AVAILABLE
    // @Group: TERRAIN_
    // @Path: ../libraries/AP_Terrain/AP_Terrain.cpp
    GOBJECT(terrain,                "TERRAIN_", AP_Terrain),
#endif

#if AP_OPTICALFLOW_ENABLED
    // @Group: FLOW
    // @Path: ../libraries/AP_OpticalFlow/AP_OpticalFlow.cpp
    GOBJECT(optflow,   "FLOW", AP_OpticalFlow),
#endif

#if OSD_ENABLED || OSD_PARAM_ENABLED
    // @Group: OSD
    // @Path: ../libraries/AP_OSD/AP_OSD.cpp
    GOBJECT(osd, "OSD", AP_OSD),
#endif

#if AP_RPM_ENABLED
    // @Group: RPM
    // @Path: ../libraries/AP_RPM/AP_RPM.cpp
    GOBJECT(rpm_sensor, "RPM", AP_RPM),
#endif

#if AP_RSSI_ENABLED
    // @Group: RSSI_
    // @Path: ../libraries/AP_RSSI/AP_RSSI.cpp
    GOBJECT(rssi, "RSSI_",  AP_RSSI),
#endif

    // @Group: NTF_
    // @Path: ../libraries/AP_Notify/AP_Notify.cpp
    GOBJECT(notify, "NTF_",  AP_Notify),

    // @Group:
    // @Path: Parameters.cpp
    GOBJECT(g2, "",  ParametersG2),

    // @Group:
    // @Path: ../libraries/AP_Vehicle/AP_Vehicle.cpp
    PARAM_VEHICLE_INFO,

#if HAL_GCS_ENABLED
    // @Group: MAV
    // @Path: ../libraries/GCS_MAVLink/GCS.cpp
    GOBJECT(_gcs,           "MAV",  GCS),
#endif

    AP_VAREND
};

/*
  2nd group of parameters
 */
const AP_Param::GroupInfo ParametersG2::var_info[] = {

    // 1 was AP_Stats

#if HAL_PROXIMITY_ENABLED
    // @Group: PRX
    // @Path: ../libraries/AP_Proximity/AP_Proximity.cpp
    AP_SUBGROUPINFO(proximity, "PRX", 2, ParametersG2, AP_Proximity),
#endif

    // 3 was AP_Gripper

    // @Group: SERVO
    // @Path: ../libraries/SRV_Channel/SRV_Channels.cpp
    AP_SUBGROUPINFO(servo_channels, "SERVO", 16, ParametersG2, SRV_Channels),

    // @Group: RC
    // @Path: ../libraries/RC_Channel/RC_Channels_VarInfo.h
    AP_SUBGROUPINFO(rc_channels, "RC", 17, ParametersG2, RC_Channels),

    // 18 was scripting

    // @Param: ORIGIN_LAT
    // @DisplayName: Backup latitude for EKF origin
    // @Description:  Backup EKF origin latitude used when not using a positioning system.
    // @Units: deg
    // @User: Standard
    AP_GROUPINFO("ORIGIN_LAT", 19, ParametersG2, backup_origin_lat, 0),

    // @Param: ORIGIN_LON
    // @DisplayName: Backup longitude for EKF origin
    // @Description:  Backup EKF origin longitude used when not using a positioning system.
    // @Units: deg
    // @User: Standard
    AP_GROUPINFO("ORIGIN_LON", 20, ParametersG2, backup_origin_lon, 0),

    // @Param: ORIGIN_ALT
    // @DisplayName: Backup altitude (MSL) for EKF origin
    // @Description:  Backup EKF origin altitude (MSL) used when not using a positioning system.
    // @Units: m
    // @User: Standard
    AP_GROUPINFO("ORIGIN_ALT", 21, ParametersG2, backup_origin_alt, 0),

    // @Param: SFC_NOBARO_THST
    // @DisplayName: Surface mode throttle output when no barometer is available
    // @Description: Surface mode throttle output when no borometer is available. 100% is full throttle. -100% is maximum throttle downwards
    // @Units: %
    // @User: Standard
    // @Range: -100 100
    AP_GROUPINFO("SFC_NOBARO_THST", 22, ParametersG2, surface_nobaro_thrust, 10),

    // @Group: ACTUATOR
    // @Path: ../ArduSub/actuators.cpp
    AP_SUBGROUPINFO(actuators, "ACTUATOR", 23, ParametersG2, Actuators),

    AP_GROUPEND
};

/*
  constructor for g2 object
 */
ParametersG2::ParametersG2()
{
    AP_Param::setup_object_defaults(this, var_info);
}

const AP_Param::ConversionInfo conversion_table[] = {
    { Parameters::k_param_fs_batt_voltage,   0,      AP_PARAM_FLOAT,  "BATT_LOW_VOLT" },
    { Parameters::k_param_fs_batt_mah,       0,      AP_PARAM_FLOAT,  "BATT_LOW_MAH" },
    { Parameters::k_param_failsafe_battery_enabled,       0,      AP_PARAM_INT8,  "BATT_FS_LOW_ACT" },
    { Parameters::k_param_compass_enabled_deprecated,       0,      AP_PARAM_INT8, "COMPASS_ENABLE" },
    { Parameters::k_param_arming,            2,     AP_PARAM_INT16,  "ARMING_CHECK" },
};

void Sub::load_parameters()
{
    AP_Vehicle::load_parameters(g.format_version, Parameters::k_format_version);

    AP_Param::convert_old_parameters(&conversion_table[0], ARRAY_SIZE(conversion_table));

    AP_Param::set_frame_type_flags(AP_PARAM_FRAME_SUB);

    convert_old_parameters();
    AP_Param::set_defaults_from_table(defaults_table, ARRAY_SIZE(defaults_table));
    // We should ignore this parameter since ROVs are neutral buoyancy
    AP_Param::set_by_name("MOT_THST_HOVER", 0.5);

    // PARAMETER_CONVERSION - Added: Mar-2022
#if AP_FENCE_ENABLED
    AP_Param::convert_class(g.k_param_fence_old, &fence, fence.var_info, 0, true);
#endif

    static const AP_Param::G2ObjectConversion g2_conversions[] {
#if AP_AIRSPEED_ENABLED
    // PARAMETER_CONVERSION - Added: JAN-2022
        { &airspeed, airspeed.var_info, 19 },
#endif
#if AP_STATS_ENABLED
    // PARAMETER_CONVERSION - Added: Jan-2024
        { &stats, stats.var_info, 1 },
#endif
#if AP_SCRIPTING_ENABLED
    // PARAMETER_CONVERSION - Added: Jan-2024
        { &scripting, scripting.var_info, 18 },
#endif
#if AP_GRIPPER_ENABLED
    // PARAMETER_CONVERSION - Added: Feb-2024
        { &gripper, gripper.var_info, 3 },
#endif
    };

    AP_Param::convert_g2_objects(&g2, g2_conversions, ARRAY_SIZE(g2_conversions));

    // PARAMETER_CONVERSION - Added: Feb-2024
#if HAL_LOGGING_ENABLED
    AP_Param::convert_class(g.k_param_logger, &logger, logger.var_info, 0, true);
#endif

    static const AP_Param::TopLevelObjectConversion toplevel_conversions[] {
#if AP_SERIALMANAGER_ENABLED
        // PARAMETER_CONVERSION - Added: Feb-2024
        { &serial_manager, serial_manager.var_info, Parameters::k_param_serial_manager_old },
#endif
    };

    AP_Param::convert_toplevel_objects(toplevel_conversions, ARRAY_SIZE(toplevel_conversions));

#if HAL_GCS_ENABLED
    // Move parameters into new MAV_ parameter namespace
    // PARAMETER_CONVERSION - Added: Mar-2025
    {
        static const AP_Param::ConversionInfo gcs_conversion_info[] {
            { Parameters::k_param_sysid_this_mav_old, 0, AP_PARAM_INT16,  "MAV_SYSID" },
            { Parameters::k_param_sysid_my_gcs_old, 0, AP_PARAM_INT16, "MAV_GCS_SYSID" },
        };
        AP_Param::convert_old_parameters(&gcs_conversion_info[0], ARRAY_SIZE(gcs_conversion_info));
    }
#endif  // HAL_GCS_ENABLED
}

void Sub::convert_old_parameters()
{
    // attitude control filter parameter changes from _FILT to FLTE or FLTD
    const AP_Param::ConversionInfo filt_conversion_info[] = {
        // move ATC_RAT_RLL/PIT_FILT to FLTD, move ATC_RAT_YAW_FILT to FLTE
        { Parameters::k_param_attitude_control, 385, AP_PARAM_FLOAT, "ATC_RAT_RLL_FLTE" },
        { Parameters::k_param_attitude_control, 386, AP_PARAM_FLOAT, "ATC_RAT_PIT_FLTE" },
        { Parameters::k_param_attitude_control, 387, AP_PARAM_FLOAT, "ATC_RAT_YAW_FLTE" },
    };
    AP_Param::convert_old_parameters(&filt_conversion_info[0], ARRAY_SIZE(filt_conversion_info));

    SRV_Channels::upgrade_parameters();
}
