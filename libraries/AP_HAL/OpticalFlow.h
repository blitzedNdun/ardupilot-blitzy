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
#pragma once

/**
 * @brief Hardware Abstraction Layer interface for optical flow sensors
 * 
 * @details This abstract interface provides a standardized API for optical flow
 *          sensors used in autonomous vehicle navigation systems. Optical flow
 *          sensors measure ground velocity by tracking visual features between
 *          consecutive image frames, providing crucial velocity estimation for
 *          GPS-denied navigation environments.
 * 
 *          The interface supports gyro-compensated optical flow measurements
 *          with bias correction, enabling accurate velocity estimation even
 *          during vehicle rotation. Measurements are provided as integrated
 *          pixel flows over configurable time intervals.
 * 
 * @note Optical flow sensors require proper mounting alignment with vehicle
 *       axes and calibration of field-of-view parameters for accurate
 *       velocity estimation
 * 
 * @warning Optical flow measurements are only valid over textured surfaces
 *          with adequate lighting conditions. Quality indicators must be
 *          monitored to ensure measurement reliability
 */
class AP_HAL::OpticalFlow {
public:
    /**
     * @brief Optical flow measurement data frame structure
     * 
     * @details Contains integrated optical flow measurements over a time interval,
     *          including gyro-compensated pixel flows and quality indicators.
     *          All measurements are accumulated over the delta_time period to
     *          provide high-resolution velocity estimation.
     * 
     * @note Pixel flow measurements are in radians, representing angular motion
     *       of image features. Convert to linear velocity using sensor height
     *       and field-of-view parameters
     * 
     * @warning Integration accuracy depends on consistent delta_time intervals
     *          and proper gyro bias compensation. Invalid measurements should
     *          be rejected based on quality thresholds
     */
    class Data_Frame {
    public:
        /**
         * @brief Integrated pixel flow in X direction (radians)
         * 
         * @details Accumulated optical flow measurement in the sensor's X axis
         *          over the delta_time interval. Positive values indicate motion
         *          of ground features to the right relative to the sensor.
         * 
         * @note X axis typically corresponds to vehicle's forward direction
         *       when sensor is mounted facing downward
         */
        float pixel_flow_x_integral;
        
        /**
         * @brief Integrated pixel flow in Y direction (radians)
         * 
         * @details Accumulated optical flow measurement in the sensor's Y axis
         *          over the delta_time interval. Positive values indicate motion
         *          of ground features backward relative to the sensor.
         * 
         * @note Y axis typically corresponds to vehicle's right direction
         *       when sensor is mounted facing downward
         */
        float pixel_flow_y_integral;
        
        /**
         * @brief Integrated gyro measurement in X direction (radians)
         * 
         * @details Accumulated gyroscope measurement in the sensor's X axis
         *          over the delta_time interval, used for motion compensation
         *          of optical flow measurements. Bias compensation should be
         *          applied before integration.
         * 
         * @warning Gyro integration drift accumulates over time. Regular
         *          bias updates are required for accurate compensation
         */
        float gyro_x_integral;
        
        /**
         * @brief Integrated gyro measurement in Y direction (radians)
         * 
         * @details Accumulated gyroscope measurement in the sensor's Y axis
         *          over the delta_time interval, used for motion compensation
         *          of optical flow measurements. Bias compensation should be
         *          applied before integration.
         * 
         * @warning Gyro integration drift accumulates over time. Regular
         *          bias updates are required for accurate compensation
         */
        float gyro_y_integral;
        
        /**
         * @brief Integration time interval (microseconds)
         * 
         * @details Time interval over which all integral measurements were
         *          accumulated. Used to convert integrated measurements to
         *          instantaneous rates and ensure proper scaling.
         * 
         * @note Typical integration intervals range from 1-100ms depending
         *       on sensor capabilities and system requirements
         * 
         * @warning Variable delta_time intervals can introduce measurement
         *          noise and should be minimized for optimal performance
         */
        uint32_t delta_time;
        
        /**
         * @brief Measurement quality indicator (0-255)
         * 
         * @details Quality metric indicating reliability of optical flow
         *          measurements. Higher values indicate better quality.
         *          Quality is typically based on feature tracking confidence,
         *          illumination conditions, and surface texture adequacy.
         * 
         * @note Quality thresholds should be tuned based on specific sensor
         *       characteristics and operational requirements
         * 
         * @warning Low quality measurements (typically <50) should be rejected
         *          to prevent navigation errors and maintain flight safety
         */
        uint8_t quality;
    };

    /**
     * @brief Initialize the optical flow sensor hardware and configuration
     * 
     * @details Performs hardware initialization including sensor power-up,
     *          configuration register setup, and initial calibration procedures.
     *          Must be called before any measurement operations. Establishes
     *          communication with the sensor and verifies proper operation.
     * 
     * @note Initialization may take several hundred milliseconds for sensor
     *       startup and self-test procedures. Call during system initialization
     *       phase before enabling flight operations
     * 
     * @warning Failure to properly initialize the sensor will result in
     *          invalid measurements and potential navigation failures. Verify
     *          initialization success through read() return values
     */
    virtual void init() = 0;
    
    /**
     * @brief Read current optical flow measurement data from sensor
     * 
     * @details Retrieves the latest integrated optical flow measurements,
     *          including pixel flows, gyro integrals, timing information,
     *          and quality indicators. Data represents accumulated measurements
     *          since the last successful read operation.
     * 
     * @param[out] frame Data structure to populate with measurement data
     * 
     * @return true if valid measurement data was successfully retrieved,
     *         false if no new data available or sensor communication failed
     * 
     * @note Reading frequency should match sensor update rate (typically 20-200Hz)
     *       to avoid data loss and maintain measurement accuracy
     * 
     * @warning Invalid or stale data indicated by false return value should
     *          not be used for navigation. Check quality field for measurement
     *          reliability even when return value is true
     */
    virtual bool read(Data_Frame& frame) = 0;
    
    /**
     * @brief Provide gyroscope data for optical flow motion compensation
     * 
     * @details Feeds external gyroscope measurements to the optical flow sensor
     *          for real-time motion compensation. Gyro data should be bias-corrected
     *          and synchronized with optical flow measurements for accurate
     *          velocity estimation during vehicle rotation.
     * 
     * @param[in] gyro_x Angular rate around X axis in radians per second
     * @param[in] gyro_y Angular rate around Y axis in radians per second  
     * @param[in] dt Time interval since last gyro update in seconds
     * 
     * @note Gyro data should be provided at higher frequency than optical flow
     *       measurements (typically 100-8000Hz) for effective motion compensation
     * 
     * @warning Gyro data must be properly aligned with optical flow sensor axes
     *          and bias-corrected to prevent systematic measurement errors.
     *          Inconsistent timing (dt) can degrade compensation accuracy
     */
    virtual void push_gyro(float gyro_x, float gyro_y, float dt) = 0;
    
    /**
     * @brief Update gyroscope bias compensation values
     * 
     * @details Provides updated gyroscope bias estimates for improved motion
     *          compensation accuracy. Bias values should be determined through
     *          calibration procedures or real-time estimation algorithms.
     *          Updated biases are applied to subsequent gyro measurements.
     * 
     * @param[in] gyro_bias_x Bias offset for X axis gyro in radians per second
     * @param[in] gyro_bias_y Bias offset for Y axis gyro in radians per second
     * 
     * @note Gyro bias typically varies with temperature and should be updated
     *       periodically during operation. Initial bias calibration should be
     *       performed when vehicle is stationary
     * 
     * @warning Incorrect bias values will introduce systematic errors in
     *          optical flow measurements, potentially causing navigation drift
     *          and compromising flight safety. Validate bias estimates before applying
     */
    virtual void push_gyro_bias(float gyro_bias_x, float gyro_bias_y) = 0;
};
