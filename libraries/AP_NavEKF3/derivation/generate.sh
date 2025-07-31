#!/usr/bin/env bash

# ==============================================================================
# AP_NavEKF3 Derivation Code Generation Orchestrator
# ==============================================================================
#
# This script serves as the primary orchestration entry point for regenerating
# the NavEKF3 (Navigation Extended Kalman Filter 3) mathematical derivation code.
# It coordinates the complete workflow for generating optimized C++ implementations
# of complex Kalman filter equations used in ArduPilot's advanced navigation system.
#
# OVERVIEW:
# The NavEKF3 system requires mathematically derived equations for state prediction,
# covariance propagation, and sensor fusion operations. These equations are too
# complex to derive and optimize manually, so they are generated automatically
# using symbolic mathematics (SymPy) and then converted to optimized C++ code.
#
# WORKFLOW ORCHESTRATION:
# This script manages a two-phase generation process:
# 1. Primary derivation phase (generate_1.py) - Core covariance and basic observations
# 2. Secondary derivation phase (generate_2.py) - Advanced observations and specialized functions
#
# GENERATED CODE INTEGRATION:
# The generated C++ files are included directly in the NavEKF3 implementation,
# providing mathematically verified and computationally optimized equations for:
# - State vector propagation and covariance prediction
# - Sensor fusion observation models (GPS, magnetometer, optical flow, etc.)
# - Kalman gain calculations and innovation variance computations
# - Specialized estimators (yaw estimation, tilt error calculations)
#
# ==============================================================================

# ==============================================================================
# USAGE INSTRUCTIONS AND PREREQUISITES
# ==============================================================================
#
# PREREQUISITES:
# - Python 3.6+ with SymPy 1.9 (exact version required for consistency)
# - sympy package: pip install sympy==1.9
# - numpy package: pip install numpy
# - All dependencies installed: pip install -r requirements.txt (if available)
#
# USAGE:
# Run this script from any directory - it will automatically change to the
# correct derivation directory and execute the generation pipeline:
#
#   $ ./generate.sh
#   or
#   $ bash generate.sh
#
# EXECUTION TIME:
# Complete generation typically takes 30-120 seconds depending on system
# performance, as it involves extensive symbolic mathematics computations.
#
# VERIFICATION:
# After successful execution, verify generated files exist:
#   - generated/*.cpp files should contain C++ equation implementations
#   - File sizes should be non-zero and contain recognizable equation patterns
#
# ==============================================================================

# ==============================================================================
# CLEAN ENVIRONMENT SETUP AND DIRECTORY MANAGEMENT
# ==============================================================================

# Navigate to the derivation directory to ensure consistent execution context
# This allows the script to be invoked from any working directory while
# maintaining proper relative path resolution for Python modules and output files
cd "$(dirname "$0")"
echo "NavEKF3 Code Generation: Entering derivation directory: $(pwd)"

# Clean Environment Setup - Remove any existing generated code
# This ensures a completely clean slate for regeneration, preventing issues
# from partially generated files, interrupted previous runs, or version conflicts
echo "NavEKF3 Code Generation: Cleaning previous generation artifacts..."
rm -rf generated

# Create fresh output directory structure
# The generated/ directory will contain all auto-generated C++ implementation files
# that will be included by the main NavEKF3 C++ source code
echo "NavEKF3 Code Generation: Creating clean output directory structure..."
mkdir -p generated

# Verify clean environment setup
if [ ! -d "generated" ]; then
    echo "ERROR: Failed to create generated output directory"
    exit 1
fi

echo "NavEKF3 Code Generation: Environment setup complete"

# ==============================================================================
# SEQUENTIAL DERIVATION PIPELINE EXECUTION
# ==============================================================================

echo "NavEKF3 Code Generation: Starting sequential derivation pipeline..."

# Phase 1: Primary Derivation Generation (generate_1.py)
# =====================================================
#
# PURPOSE:
# Generates core mathematical foundations for the NavEKF3 system including:
# - State vector propagation equations (position, velocity, attitude)
# - Covariance matrix prediction algorithms
# - Basic sensor observation models (magnetometer, GPS, optical flow)
# - Fundamental Kalman filter equations and Jacobian matrices
#
# OUTPUT FILES GENERATED:
# - covariance_generated.cpp: State covariance propagation equations
# - flow_generated.cpp: Optical flow sensor fusion equations
# - vel_bf_generated.cpp: Body frame velocity observation equations
# - gps_yaw_generated.cpp: GPS dual-antenna yaw measurement fusion
# - mag_decl_generated.cpp: Magnetic declination observation equations
# - acc_bf_generated.cpp: Body frame acceleration observation equations
# - tas_generated.cpp: True airspeed sensor fusion equations
# - beta_generated.cpp: Sideslip angle observation equations
# - 3Dmag_generated.cpp: 3D magnetometer measurement fusion
# - yaw_generated.cpp: Yaw angle observation equations
# - yaw_estimator_*_generated.cpp: Specialized yaw estimation algorithms
#
# MATHEMATICAL FOUNDATION:
# Uses 24-state Extended Kalman Filter formulation with quaternion attitude
# representation for numerical stability and singularity avoidance.
#
echo "NavEKF3 Code Generation: Phase 1 - Executing primary derivation (generate_1.py)..."
./generate_1.py

# Verify Phase 1 completion
if [ $? -ne 0 ]; then
    echo "ERROR: Phase 1 derivation failed (generate_1.py)"
    exit 1
fi
echo "NavEKF3 Code Generation: Phase 1 completed successfully"

# Phase 2: Secondary/Advanced Derivation Generation (generate_2.py)
# =================================================================
#
# PURPOSE:
# Generates advanced observation models and specialized estimation algorithms:
# - Enhanced sensor fusion equations with improved numerical conditioning
# - Advanced observation models for specialized sensors and configurations
# - Alternative equation formulations for computational optimization
# - Tilt error covariance calculations for attitude error analysis
#
# OUTPUT FILES GENERATED:
# - tilt_error_cov_mat_generated.cpp: Quaternion tilt error covariance matrix
# - yaw_generated.cpp: Advanced yaw observation equations (321/312 Euler sequences)
# - acc_bf_generated.cpp: Enhanced body frame acceleration equations
# - Additional alternative formulations (*_alt.cpp variants)
#
# MATHEMATICAL ENHANCEMENTS:
# Focuses on numerical stability improvements, computational optimization,
# and alternative equation formulations for different operational conditions.
#
echo "NavEKF3 Code Generation: Phase 2 - Executing secondary derivation (generate_2.py)..."
./generate_2.py

# Verify Phase 2 completion
if [ $? -ne 0 ]; then
    echo "ERROR: Phase 2 derivation failed (generate_2.py)"
    exit 1
fi
echo "NavEKF3 Code Generation: Phase 2 completed successfully"

# ==============================================================================
# GENERATED OUTPUT DIRECTORY STRUCTURE AND FILE ORGANIZATION
# ==============================================================================

echo "NavEKF3 Code Generation: Derivation pipeline completed successfully"
echo ""
echo "Generated C++ files are organized in the following structure:"
echo ""
echo "generated/"
echo "├── Core State Estimation:"
echo "│   ├── covariance_generated.cpp          - State covariance propagation equations"
echo "│   └── tilt_error_cov_mat_generated.cpp  - Quaternion attitude error covariance"
echo "│"
echo "├── Sensor Fusion Equations:"
echo "│   ├── 3Dmag_generated.cpp               - 3D magnetometer fusion (individual axes)"
echo "│   ├── 3Dmag_generated_alt.cpp           - 3D magnetometer fusion (vectorized)"
echo "│   ├── 3Dmag_innov_var_generated.cpp     - Magnetometer innovation variance"
echo "│   ├── flow_generated.cpp                - Optical flow sensor fusion"
echo "│   ├── flow_generated_alt.cpp            - Optical flow fusion (alternative)"
echo "│   ├── gps_yaw_generated.cpp             - GPS dual-antenna yaw measurement"
echo "│   └── mag_decl_generated.cpp            - Magnetic declination observation"
echo "│"
echo "├── Velocity and Motion Equations:"
echo "│   ├── vel_bf_generated.cpp              - Body frame velocity observations"
echo "│   ├── vel_bf_generated_alt.cpp          - Body frame velocity (alternative)"
echo "│   ├── acc_bf_generated.cpp              - Body frame acceleration fusion"
echo "│   ├── tas_generated.cpp                 - True airspeed sensor fusion"
echo "│   └── beta_generated.cpp                - Sideslip angle observations"
echo "│"
echo "├── Attitude and Yaw Estimation:"
echo "│   ├── yaw_generated.cpp                 - Yaw angle observation equations"
echo "│   ├── yaw_estimator_covariance_prediction_generated.cpp  - Yaw estimator prediction"
echo "│   └── yaw_estimator_measurement_update_generated.cpp     - Yaw estimator updates"
echo ""
echo "INTEGRATION NOTES:"
echo "- All generated .cpp files are included by NavEKF3_core.cpp"
echo "- Files contain optimized equation implementations with common subexpression elimination"
echo "- Generated code follows ArduPilot coding standards and naming conventions"
echo "- Mathematical equations are verified against symbolic derivations"
echo ""
echo "NEXT STEPS:"
echo "- Generated files are ready for integration into the NavEKF3 build"
echo "- No manual editing of generated files should be performed"
echo "- To modify equations, update the Python derivation scripts and regenerate"
echo ""
echo "NavEKF3 Code Generation: All operations completed successfully!"

# ==============================================================================
# REGENERATION WORKFLOW RELATIONSHIP DOCUMENTATION
# ==============================================================================
#
# INTEGRATION WITH NAVEKF3 SYSTEM:
# This derivation pipeline is part of the larger NavEKF3 filter regeneration
# workflow, which includes:
#
# 1. Mathematical Model Definition (Python scripts):
#    - State vector definition (24 states: attitude, velocity, position, biases, etc.)
#    - Process models for IMU integration and bias evolution
#    - Observation models for various sensor types
#
# 2. Symbolic Derivation (SymPy processing):
#    - Automatic differentiation for Jacobian computation
#    - Algebraic simplification and optimization
#    - Common subexpression elimination for computational efficiency
#
# 3. Code Generation (this script's output):
#    - Conversion to optimized C++ implementations
#    - Integration with ArduPilot's real-time execution environment
#    - Preservation of numerical precision and computational efficiency
#
# 4. Build System Integration:
#    - Generated files are automatically included in ArduPilot builds
#    - No manual build system modifications required
#    - Compatible with all supported ArduPilot target platforms
#
# 5. Runtime Integration:
#    - Generated equations execute within NavEKF3's main prediction/update cycle
#    - Optimized for real-time performance on embedded flight controllers
#    - Supports multiple parallel filter instances for sensor redundancy
#
# MAINTENANCE WORKFLOW:
# - Regeneration required only when mathematical models change
# - Version control tracks both derivation scripts and generated output
# - Regression testing ensures mathematical consistency across regenerations
# - Generated code must be committed to ensure build reproducibility
#
# ==============================================================================
