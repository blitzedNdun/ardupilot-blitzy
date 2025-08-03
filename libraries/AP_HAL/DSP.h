/*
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
 *
 * Code by Andy Piper
 */
/**
 * @file DSP.h
 * @brief Hardware Abstraction Layer interface for Digital Signal Processing devices
 * 
 * This file provides the abstract interface for DSP operations including
 * Fast Fourier Transform (FFT) analysis, frequency domain processing,
 * and spectral analysis capabilities used in ArduPilot for vibration
 * analysis and frequency-based sensor processing.
 */
#pragma once

#include <stdint.h>
#include "AP_HAL_Namespace.h"
#include <AP_HAL/utility/RingBuffer.h>

/**
 * @brief Memory region designation for DSP operations
 * @note DSP operations use fast memory region for optimal performance
 */
#define DSP_MEM_REGION AP_HAL::Util::MEM_FAST

/**
 * @brief Maximum tolerated number of cycles with missing signal
 * @note Used to detect sensor data gaps during FFT analysis
 */
#define FFT_MAX_MISSED_UPDATES 5

/**
 * @brief Abstract Digital Signal Processing interface for ArduPilot
 * 
 * @details This class provides hardware abstraction for DSP operations including
 *          Fast Fourier Transform analysis, frequency domain processing, and
 *          spectral analysis. Used primarily for vibration analysis, motor
 *          noise characterization, and frequency-based sensor filtering.
 * 
 * @warning This interface is only available when HAL_WITH_DSP is defined.
 *          Implementations must ensure real-time constraints are met for
 *          control loop integration.
 * 
 * @note DSP operations require careful memory management due to large buffer
 *       allocations. All dynamic memory should use DSP_MEM_REGION for
 *       optimal performance on embedded systems.
 */
class AP_HAL::DSP {
#if HAL_WITH_DSP
public:
    /**
     * @brief Enumeration of frequency peak types for spectral analysis
     * 
     * @details Defines the types of frequency peaks that can be tracked
     *          during FFT analysis, enabling identification of primary
     *          frequency components and their characteristics.
     */
    enum FrequencyPeak : uint8_t {
        CENTER = 0,         ///< Primary frequency peak (highest energy)
        LOWER_SHOULDER = 1, ///< Secondary peak below center frequency
        UPPER_SHOULDER = 2, ///< Secondary peak above center frequency
        MAX_TRACKED_PEAKS = 3, ///< Maximum number of simultaneous peaks
        NONE = 4            ///< No peak detected
    };

    /**
     * @brief Data structure containing frequency peak analysis results
     * 
     * @details Contains the results of frequency peak detection including
     *          interpolated frequency estimate, FFT bin location, and
     *          noise characteristics of the detected peak.
     */
    struct FrequencyPeakData {
        /// Interpolated frequency estimate in Hz using peak refinement algorithms
        float _freq_hz;
        /// FFT bin index containing maximum energy for this peak
        uint16_t _bin;
        /// Noise width of the peak in Hz, indicating spectral purity
        float _noise_width_hz;
    };

    /// Maximum size of sliding window for spectral averaging
    static const uint8_t MAX_SLIDING_WINDOW_SIZE = 8;

    /**
     * @brief FFT window state management class for spectral analysis
     * 
     * @details Manages all data structures and state information required for
     *          FFT analysis including input windowing, frequency domain data,
     *          peak detection results, and sliding window averaging. This class
     *          handles memory allocation for large FFT buffers and maintains
     *          analysis state across multiple processing cycles.
     * 
     * @note Memory allocation for FFT buffers can be substantial (several KB
     *       per instance). Ensure adequate heap space when creating instances.
     * 
     * @warning All buffer pointers must be allocated from DSP_MEM_REGION for
     *          optimal performance. Buffers are freed automatically in destructor.
     */
    class FFTWindowState {
    public:
        /// Frequency resolution per FFT bin in Hz (sample_rate / window_size)
        const float _bin_resolution;
        /// Number of usable FFT frequency bins (window_size / 2)
        const uint16_t _bin_count;
        /// Total number of stored frequencies including DC component
        const uint16_t _num_stored_freqs;
        /// Size of the FFT analysis window in samples
        const uint16_t _window_size;
        /// Size of sliding window for temporal averaging (0 = no averaging)
        const uint8_t _sliding_window_size;
        
        /// Primary frequency domain data buffer (magnitude spectrum)
        float* _freq_bins;
        /// Derivative calculation scratch space for peak detection
        float* _derivative_freq_bins;
        /// Intermediate real FFT data buffer for transform operations
        float* _rfft_data;
        /// Averaged frequency data using Welch's method for noise reduction
        float* _avg_freq_bins;
        /// Sliding window buffer containing multiple frequency frames
        float* _sliding_window;
        /// Analysis results for the three highest energy peaks
        FrequencyPeakData _peak_data[MAX_TRACKED_PEAKS];
        /// Hanning window coefficients for input sample windowing (reduces spectral leakage)
        float* _hanning_window;
        /// Window scaling factor for power spectral density calculation
        float _window_scale;
        /// Flag indicating whether averaging process is active
        bool _averaging;
        /// Number of samples accumulated in current average
        uint32_t _averaging_samples;
        /// Current slice index in sliding window buffer
        uint8_t _current_slice;
        /**
         * @brief Get frequency bin value from current or averaged data
         * @param idx Frequency bin index to retrieve
         * @return Frequency bin magnitude value
         * 
         * @details Returns frequency bin data from either the current frame
         *          (_freq_bins) when no sliding window is active, or from
         *          the averaged data (_avg_freq_bins) when averaging is enabled.
         */
        float get_freq_bin(uint16_t idx) { return _sliding_window == nullptr ? _freq_bins[idx] : _avg_freq_bins[idx]; }

        /**
         * @brief Free all dynamically allocated data structures
         * @note Called automatically by destructor, but can be called explicitly
         *       to release memory early if needed.
         */
        void free_data_structures();
        
        /**
         * @brief Virtual destructor ensuring proper cleanup of allocated buffers
         * @note Automatically calls free_data_structures() to release all memory
         */
        virtual ~FFTWindowState();
        
        /**
         * @brief Construct FFT window state with specified parameters
         * @param window_size Size of FFT analysis window in samples (must be power of 2)
         * @param sample_rate Sample rate in Hz for frequency resolution calculation
         * @param sliding_window_size Size of sliding window for averaging (0 = disabled)
         * 
         * @note Allocates substantial memory for FFT buffers. Ensure adequate heap space.
         * @warning window_size must be a power of 2 for efficient FFT computation
         */
        FFTWindowState(uint16_t window_size, uint16_t sample_rate, uint8_t sliding_window_size);
    };
    /**
     * @brief Initialize FFT analysis instance with specified parameters
     * @param window_size Size of FFT window in samples (must be power of 2)
     * @param sample_rate Sample rate in Hz for frequency resolution
     * @param sliding_window_size Size of sliding window for averaging (default: 0 = disabled)
     * @return Pointer to allocated FFTWindowState instance, nullptr on failure
     * 
     * @details Creates and initializes all data structures required for FFT analysis
     *          including input windowing, frequency domain buffers, and sliding
     *          window averaging if requested. Memory is allocated from DSP_MEM_REGION.
     * 
     * @note Large memory allocation (~4KB per instance typical). Check available heap.
     * @warning window_size must be power of 2. Implementation-specific maximum limits apply.
     */
    virtual FFTWindowState* fft_init(uint16_t window_size, uint16_t sample_rate, uint8_t sliding_window_size = 0) = 0;
    
    /**
     * @brief Start FFT analysis with input sample data
     * @param state Pointer to initialized FFTWindowState instance
     * @param samples FloatBuffer containing input sample data
     * @param advance Number of samples to advance in buffer after processing
     * 
     * @details Applies window function to input samples and performs forward FFT
     *          transform. This is the first step in the FFT analysis pipeline
     *          and must be followed by fft_analyse() to complete processing.
     * 
     * @warning Ensure samples buffer contains at least window_size elements
     * @note Processing occurs in-place where possible to minimize memory usage
     */
    virtual void fft_start(FFTWindowState* state, FloatBuffer& samples, uint16_t advance) = 0;
    
    /**
     * @brief Complete FFT analysis and detect frequency peaks
     * @param state Pointer to FFTWindowState with completed forward transform
     * @param start_bin First frequency bin to analyze (inclusive)
     * @param end_bin Last frequency bin to analyze (inclusive)
     * @param noise_att_cutoff Noise attenuation cutoff in dB for peak detection
     * @return Bin index of highest energy peak, 0 if no peaks found
     * 
     * @details Computes magnitude spectrum, performs peak detection, and calculates
     *          interpolated frequency estimates. Results are stored in the
     *          FFTWindowState peak_data array for retrieval.
     * 
     * @note Frequency range is limited by start_bin and end_bin for computational efficiency
     * @warning noise_att_cutoff affects peak sensitivity - lower values detect more peaks
     */
    virtual uint16_t fft_analyse(FFTWindowState* state, uint16_t start_bin, uint16_t end_bin, float noise_att_cutoff) = 0;
    
    /**
     * @brief Start sliding window averaging process
     * @param fft Pointer to FFTWindowState configured with sliding window
     * @return true if averaging started successfully, false otherwise
     * 
     * @details Initializes the sliding window averaging system using Welch's method
     *          for noise reduction in spectral analysis. Must be called before
     *          accumulating multiple FFT frames for averaging.
     * 
     * @warning Requires FFTWindowState configured with sliding_window_size > 0
     */
    bool fft_start_average(FFTWindowState* fft);
    
    /**
     * @brief Complete averaging process and detect peaks in averaged spectrum
     * @param fft Pointer to FFTWindowState with accumulated averaged data
     * @param start_bin First frequency bin for peak detection
     * @param end_bin Last frequency bin for peak detection  
     * @param peaks Output array to receive peak frequency values
     * @return Number of peaks detected and stored in peaks array
     * 
     * @details Finalizes the sliding window average and performs peak detection
     *          on the noise-reduced spectrum. Provides improved peak detection
     *          accuracy compared to single-frame analysis.
     * 
     * @note peaks array must have capacity for MAX_TRACKED_PEAKS elements
     */
    uint16_t fft_stop_average(FFTWindowState* fft, uint16_t start_bin, uint16_t end_bin, float* peaks);

protected:
    /**
     * @brief Compute magnitude spectrum from complex FFT data
     * @param fft Pointer to FFTWindowState containing complex FFT results
     * @param start_bin First bin to process for magnitude calculation
     * @param end_bin Last bin to process for magnitude calculation
     * @param noise_att_cutoff Noise attenuation threshold in dB
     * 
     * @details Converts complex frequency domain data to magnitude spectrum
     *          by computing sqrt(real^2 + imag^2) for each frequency bin.
     *          Applies noise attenuation filtering based on cutoff threshold.
     * 
     * @note This is step 3 in the FFT analysis pipeline after forward transform
     */
    void step_cmplx_mag(FFTWindowState* fft, uint16_t start_bin, uint16_t end_bin, float noise_att_cutoff);
    
    /**
     * @brief Calculate noise width characteristics of a detected frequency peak
     * @param freq_bins Frequency magnitude data array
     * @param start_bin Analysis window start bin
     * @param end_bin Analysis window end bin
     * @param max_energy_bin Bin index of peak maximum energy
     * @param cutoff Amplitude cutoff for width measurement (typically -3dB)
     * @param bin_resolution Frequency resolution per bin in Hz
     * @param peak_top Output parameter for upper frequency limit of peak
     * @param peak_bottom Output parameter for lower frequency limit of peak
     * @return Noise width of peak in Hz
     * 
     * @details Measures the frequency spread of a spectral peak by finding
     *          the points where amplitude drops below the cutoff threshold.
     *          Used to characterize peak sharpness and spectral purity.
     */
    float find_noise_width(float* freq_bins, uint16_t start_bin, uint16_t end_bin, uint16_t max_energy_bin, float cutoff,
        float bin_resolution, uint16_t& peak_top, uint16_t& peak_bottom) const;
    
    /**
     * @brief Find highest energy frequency bins and interpolate peak frequencies
     * @param fft Pointer to FFTWindowState with magnitude spectrum data
     * @param start_bin First bin for peak search
     * @param end_bin Last bin for peak search
     * @return Bin index of highest detected peak
     * 
     * @details Identifies the highest energy peaks in the specified frequency
     *          range and applies interpolation algorithms (Quinn's estimator,
     *          Jain's estimator) to refine frequency estimates beyond bin resolution.
     * 
     * @note This is step 4 in the FFT analysis pipeline, final processing step
     */
    uint16_t step_calc_frequencies(FFTWindowState* fft, uint16_t start_bin, uint16_t end_bin);
    
    /**
     * @brief Update averaged spectrum from sliding window buffer
     * @param fft Pointer to FFTWindowState with sliding window data
     * 
     * @details Computes the final averaged frequency spectrum using accumulated
     *          data from the sliding window buffer. Implements Welch's method
     *          for improved spectral estimation with reduced noise.
     */
    void update_average_from_sliding_window(FFTWindowState* fft);
    
    /**
     * @brief Calculate interpolated frequency for a single spectral peak
     * @param fft Pointer to FFTWindowState containing analysis data
     * @param start_bin Analysis window start bin
     * @param peak_bin Bin index of detected peak
     * @param end_bin Analysis window end bin
     * @return Interpolated frequency in Hz
     * 
     * @details Applies frequency interpolation algorithms to refine the
     *          frequency estimate beyond the basic bin resolution using
     *          neighboring bin information.
     */
    uint16_t calc_frequency(FFTWindowState* fft, uint16_t start_bin, uint16_t peak_bin, uint16_t end_bin);
    /**
     * @brief Find maximum value and index in float vector (Hardware accelerated)
     * @param vin Input vector of float values
     * @param len Number of elements in input vector
     * @param max_value Output pointer for maximum value found
     * @param max_index Output pointer for index of maximum value
     * 
     * @details Hardware-accelerated vector operation to find both the maximum
     *          value and its index position. Optimized for DSP hardware when
     *          available, falls back to software implementation otherwise.
     * 
     * @warning Input vector must contain at least len valid elements
     * @note Performance critical - may use SIMD or DSP acceleration
     */
    virtual void vector_max_float(const float* vin, uint16_t len, float* max_value, uint16_t* max_index) const = 0;
    
    /**
     * @brief Calculate mean value of float vector (Hardware accelerated)
     * @param vin Input vector of float values
     * @param len Number of elements in input vector
     * @return Mean value of all elements in vector
     * 
     * @details Computes arithmetic mean of vector elements using hardware
     *          acceleration when available. Used for DC component removal
     *          and signal normalization in spectral analysis.
     * 
     * @warning Input vector must contain at least len valid elements
     */
    virtual float vector_mean_float(const float* vin, uint16_t len) const = 0;
    
    /**
     * @brief Scale float vector by constant factor (Hardware accelerated)
     * @param vin Input vector of float values
     * @param scale Scaling factor to apply to all elements
     * @param vout Output vector for scaled results
     * @param len Number of elements to scale
     * 
     * @details Multiplies each element of input vector by scale factor,
     *          storing results in output vector. Used for window function
     *          application and amplitude normalization.
     * 
     * @warning Input and output vectors must not overlap unless identical
     * @note vout may be the same as vin for in-place operation
     */
    virtual void vector_scale_float(const float* vin, float scale, float* vout, uint16_t len) const = 0;
    
    /**
     * @brief Add two float vectors element-wise (Hardware accelerated)
     * @param vin1 First input vector
     * @param vin2 Second input vector  
     * @param vout Output vector for sum results
     * @param len Number of elements to add
     * 
     * @details Performs element-wise addition of two vectors: vout[i] = vin1[i] + vin2[i].
     *          Used for accumulating spectral data during averaging operations.
     * 
     * @warning All vectors must contain at least len valid elements
     * @note Hardware acceleration available on supported platforms
     */
    virtual void vector_add_float(const float* vin1, const float* vin2, float* vout, uint16_t len) const = 0;
    /**
     * @brief Advanced peak finding algorithm for noisy spectral data
     * @param input Input signal array for peak detection
     * @param length Number of elements in input array
     * @param output Smoothed output signal array
     * @param peaks Array to store detected peak indices
     * @param peaklen Maximum number of peaks to detect
     * @param slopeThreshold Minimum slope required for peak detection
     * @param ampThreshold Minimum amplitude threshold for valid peaks
     * @param smoothwidth Width of smoothing filter for noise reduction
     * @param peakgroup Minimum separation between detected peaks
     * @return Number of peaks detected and stored in peaks array
     * 
     * @details Implements sophisticated peak detection algorithm optimized for
     *          noisy spectral data. Uses derivative analysis, smoothing, and
     *          thresholding to reliably identify spectral peaks. Based on
     *          research from https://terpconnect.umd.edu/~toh/spectrum/PeakFindingandMeasurement.htm
     * 
     * @note Algorithm includes noise rejection and peak grouping to avoid false positives
     * @warning Requires peaks array with capacity >= peaklen
     */
    uint16_t find_peaks(const float* input, uint16_t length, float* output, uint16_t* peaks, uint16_t peaklen, 
        float slopeThreshold, float ampThreshold, uint16_t smoothwidth, uint16_t peakgroup) const;
    
    /**
     * @brief Find array index closest to specified value
     * @param vector Input array to search
     * @param n Number of elements in array
     * @param val Value to locate in array
     * @return Array index of closest matching element
     * 
     * @details Utility function for finding the array index containing
     *          the value closest to the specified target value. Used in
     *          peak detection and frequency interpolation algorithms.
     */
    uint16_t val2index(const float* vector, uint16_t n, float val) const;
    
    /**
     * @brief Calculate first derivative of input signal
     * @param input Input signal array
     * @param output Output array for derivative values
     * @param n Number of elements to process
     * 
     * @details Computes discrete first derivative using finite difference
     *          approximation. Used in peak detection to identify regions
     *          of changing slope in spectral data.
     * 
     * @note Output array must have capacity for n elements
     */
    void derivative(const float* input, float* output, uint16_t n) const;
    
    /**
     * @brief Fast smoothing filter for noise reduction
     * @param input Input signal array (modified in-place)
     * @param n Number of elements in array
     * @param smoothwidth Width of smoothing window
     * 
     * @details Applies fast smoothing filter to reduce noise in spectral
     *          data while preserving peak characteristics. Operates in-place
     *          to minimize memory usage during peak detection.
     * 
     * @warning Modifies input array in-place - make copy if original needed
     */
    void fastsmooth(float* input, uint16_t n, uint16_t smoothwidth) const;

    /**
     * @brief Quinn's second-order frequency interpolation estimator
     * @param fft Pointer to FFTWindowState containing analysis parameters
     * @param complex_fft Complex FFT data array
     * @param k Bin index of detected peak for interpolation
     * @return Refined frequency estimate in Hz
     * 
     * @details Implements Quinn's second-order estimator for accurate frequency
     *          interpolation beyond FFT bin resolution. Provides superior
     *          accuracy compared to simple peak interpolation methods by
     *          analyzing phase relationships between adjacent bins.
     * 
     * @note Requires complex FFT data (real and imaginary components)
     * @warning k must be valid bin index with valid neighboring bins
     */
    float calculate_quinns_second_estimator(const FFTWindowState* fft, const float* complex_fft, uint16_t k) const;
    
    /**
     * @brief Tau function for Quinn's frequency estimator
     * @param x Input parameter for tau calculation
     * @return Computed tau value
     * 
     * @details Mathematical helper function implementing the tau function
     *          required by Quinn's frequency estimation algorithm. Handles
     *          numerical stability and edge cases in the estimation process.
     */
    float tau(const float x) const;
    
    /**
     * @brief Jain's frequency interpolation estimator
     * @param fft Pointer to FFTWindowState containing analysis parameters
     * @param real_fft Real-valued FFT magnitude data
     * @param k_max Bin index of maximum energy peak
     * @return Interpolated frequency estimate in Hz
     * 
     * @details Implements Jain's frequency estimator using only magnitude
     *          information from FFT analysis. Provides good interpolation
     *          accuracy without requiring complex FFT data, making it
     *          computationally efficient for real-time applications.
     * 
     * @note Works with magnitude-only FFT data, more efficient than Quinn's method
     */
    float calculate_jains_estimator(const FFTWindowState* fft, const float* real_fft, uint16_t k_max);
    
    /**
     * @brief Initialize FFT averaging data structures
     * @param fft Pointer to FFTWindowState to initialize for averaging
     * @return true if initialization successful, false on error
     * 
     * @details Prepares FFT state for sliding window averaging by initializing
     *          buffers and resetting accumulation counters. Must be called
     *          before starting the averaging process.
     * 
     * @warning Requires FFTWindowState configured with sliding_window_size > 0
     */
    bool fft_init_average(FFTWindowState* fft);

#endif // HAL_WITH_DSP
};

/**
 * @note DSP functionality is only available when HAL_WITH_DSP is defined during compilation.
 *       This ensures that DSP operations are only included on platforms with adequate
 *       processing power and memory resources to support real-time spectral analysis.
 * 
 * @warning DSP operations require significant computational resources and memory allocation.
 *          Ensure adequate system resources before enabling DSP functionality in
 *          resource-constrained environments.
 */
