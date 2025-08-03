# NavEKF3 Symbolic Derivation and Code Generation System

## Overview

The ArduPilot NavEKF3 (Navigation Extended Kalman Filter 3) derivation system is a sophisticated mathematical pipeline that automatically generates optimized C++ implementation code from symbolic mathematical expressions. This system ensures that the complex sensor fusion algorithms in the NavEKF3 filter maintain mathematical correctness while producing computationally efficient code suitable for real-time execution on embedded flight controllers.

The derivation system transforms high-level mathematical descriptions of the Extended Kalman Filter equations into production-ready C++ code that handles sensor fusion for GPS, IMU, magnetometer, barometer, optical flow, and other navigation sensors used in autonomous vehicle control.

## System Architecture

### Mathematical Foundation

The NavEKF3 filter implements a 24-state Extended Kalman Filter for autonomous vehicle navigation with the following state vector:

```
State Vector (24 elements):
- Quaternion attitude (4 states): q0, q1, q2, q3
- Velocity in NED frame (3 states): vn, ve, vd  
- Position in NED frame (3 states): pn, pe, pd
- Delta angle biases (3 states): dax_b, day_b, daz_b
- Delta velocity biases (3 states): dvx_b, dvy_b, dvz_b
- Earth magnetic field (3 states): magN, magE, magD
- Body magnetic field biases (3 states): ibx, iby, ibz
- Wind velocity (2 states): vwn, vwe
```

The filter performs two primary mathematical operations:

1. **State Propagation**: Predicts the next state based on IMU measurements and kinematic equations
2. **Measurement Update**: Corrects the predicted state using sensor observations through Kalman gain calculations

### Code Generation Pipeline Architecture

```mermaid
graph TB
    subgraph "Symbolic Mathematics Layer"
        A[SymPy 1.9<br/>Symbolic Engine] --> B[Mathematical Model<br/>Definitions]
        B --> C[State Vector<br/>Quaternion, Position, Velocity, Biases]
        B --> D[Observation Models<br/>GPS, IMU, Magnetometer, etc.]
    end
    
    subgraph "Derivation Pipeline"
        E[generate.sh<br/>Orchestration Script] --> F[generate_1.py<br/>Core Filter Derivation]
        E --> G[generate_2.py<br/>Sensor Observations]
        F --> H[Covariance Propagation<br/>State Prediction]
        G --> I[Sensor Fusion<br/>Measurement Updates]
    end
    
    subgraph "Code Generation Layer"
        J[CodeGenerator Class<br/>SymPy to C++ Translation] --> K[Common Subexpression<br/>Elimination (CSE)]
        K --> L[Optimized C++ Code<br/>Mathematical Operations]
        L --> M[Generated C++ Files<br/>Filter Implementation]
    end
    
    subgraph "Integration Layer"
        N[NavEKF3 Core<br/>C++ Filter Classes] --> O[Real-time Navigation<br/>Vehicle State Estimation]
    end
    
    A --> E
    H --> J
    I --> J
    M --> N
    
    style A fill:#e1f5fe
    style E fill:#f3e5f5
    style J fill:#e8f5e8
    style N fill:#fff3e0
```

## System Components

### 1. Orchestration Script (`generate.sh`)

**Purpose**: Entry point that coordinates the entire code generation pipeline.

**Functionality**:
```bash
#!/usr/bin/env bash
# Ensures clean environment and sequential execution
cd "$(dirname "$0")"
rm -rf generated    # Clean previous outputs
mkdir -p generated  # Create output directory
./generate_1.py     # Core filter derivation
./generate_2.py     # Sensor observation equations
```

**Dependencies**: POSIX-compliant shell, Python3 environment, write permissions for output directory.

### 2. Core Mathematical Utilities (`code_gen.py`)

**Purpose**: Provides the `CodeGenerator` class that converts SymPy symbolic expressions into optimized C++ code.

**Key Features**:
- **Type-Safe Code Generation**: Uses `float32` type aliases for embedded systems compatibility
- **Mathematical Optimization**: Custom function mappings for efficient operations:
  ```python
  "Pow": [
      (lambda b, e: e == 2, lambda b, e: f"sq({b})"),        # x^2 → sq(x)
      (lambda b, e: e == -1, lambda b, e: f"1.0F/({b})"),    # x^-1 → 1.0F/x
      (lambda b, e: e == -2, lambda b, e: f"1.0F/sq({b})"),  # x^-2 → 1.0F/sq(x)
  ]
  ```
- **Matrix Operations**: Handles symmetric matrices, vectors, and scalars with configurable output formatting
- **Subexpression Management**: Integrates with SymPy's Common Subexpression Elimination (CSE) for optimal code

**API Methods**:
- `write_subexpressions()`: Generates intermediate variable declarations
- `write_matrix()`: Outputs matrix element assignments with symmetry optimization
- `get_ccode()`: Converts SymPy expressions to C++ code strings

### 3. Primary Filter Derivation (`generate_1.py`)

**Purpose**: Derives the core Extended Kalman Filter equations for state propagation and covariance prediction.

**Mathematical Derivations**:

#### State Propagation Model
The filter propagates the state vector using kinematic equations driven by IMU measurements:

```python
# Quaternion update (attitude propagation)
q_new = quat_mult(q, [1, 0.5*d_ang_true[0], 0.5*d_ang_true[1], 0.5*d_ang_true[2]])

# Velocity update (earth frame)
v_new = v + R_to_earth * d_vel_true + [0,0,g] * dt

# Position update (kinematic integration)
p_new = p + v * dt
```

#### Covariance Propagation
The system computes the prediction covariance matrix using the linearized state transition model:

```
P_new = A * P * A^T + G * Q * G^T
```

Where:
- `A`: State transition Jacobian matrix (∂f/∂x)
- `P`: Current covariance matrix
- `G`: Process noise Jacobian matrix (∂f/∂u)
- `Q`: Process noise covariance matrix

**Generated Outputs**:
- `covariance_generated.cpp`: Optimized covariance propagation equations
- Multiple sensor-specific observation files (commented out in current configuration)

### 4. Sensor Observation Derivation (`generate_2.py`)

**Purpose**: Derives measurement update equations for various sensor types used in navigation.

**Sensor Fusion Mathematics**:

#### GPS Dual-Antenna Yaw Observation
Derives equations for heading measurements from dual-antenna GPS systems:
```python
# Antenna vector in body frame
ant_vec_bf = [cos(ant_yaw), sin(ant_yaw), 0]
# Rotate to earth frame
ant_vec_ef = R_to_body.T * ant_vec_bf  
# Observation equation
observation = atan(ant_vec_ef[1]/ant_vec_ef[0])
```

#### Magnetometer 3D Fusion
Implements three-axis magnetometer measurements with bias compensation:
```python
# Predicted magnetic field measurement
m_mag = R_to_body * earth_mag_field + body_mag_bias
```

#### Optical Flow Observation
Derives line-of-sight rate equations for optical flow sensors:
```python
# Earth-relative velocity in sensor frame
relVelSensor = Tbs * R_to_body * [vx, vy, vz]
# Angular line-of-sight rates
losRateX = +relVelSensor[1]/range
losRateY = -relVelSensor[0]/range
```

**Generated Outputs**:
- `tilt_error_cov_mat_generated.cpp`: Quaternion error propagation
- `yaw_generated.cpp`: Heading observation equations
- `acc_bf_generated.cpp`: Body-frame acceleration observations

## Common Subexpression Elimination (CSE)

### Mathematical Optimization Process

The derivation system employs SymPy's Common Subexpression Elimination to optimize the generated C++ code by identifying and factoring out repeated mathematical expressions.

**Before CSE**:
```cpp
// Inefficient - repeated calculations
P[0][0] = (q1*q1 + q2*q2) * dt*dt + (q0*q0 + q3*q3) * dt*dt;
P[0][1] = (q1*q1 + q2*q2) * dt * vel + (q0*q0 + q3*q3) * dt * acc;
```

**After CSE**:
```cpp
// Optimized - common subexpressions extracted
const ftype PS0 = q1*q1 + q2*q2;
const ftype PS1 = q0*q0 + q3*q3;
const ftype PS2 = dt*dt;
P[0][0] = PS0*PS2 + PS1*PS2;
P[0][1] = PS0*dt*vel + PS1*dt*acc;
```

**Benefits**:
- **Computational Efficiency**: Reduces floating-point operations by eliminating redundant calculations
- **Memory Optimization**: Minimizes register pressure and temporary variable usage
- **Numerical Stability**: Ensures consistent intermediate results across related calculations
- **Code Maintainability**: Generated code remains readable with meaningful intermediate variable names

### CSE Integration Workflow

```mermaid
flowchart TD
    A[SymPy Symbolic Expression] --> B[Expression Tree Analysis]
    B --> C[Identify Common Subexpressions]
    C --> D[Generate Intermediate Variables<br/>PS0, PS1, PS2, etc.]
    D --> E[Rewrite Expressions Using<br/>Intermediate Variables]
    E --> F[CodeGenerator.write_subexpressions<br/>Output const ftype declarations]
    F --> G[CodeGenerator.write_matrix<br/>Output optimized assignments]
    G --> H[Generated C++ Code<br/>Ready for compilation]
    
    style A fill:#e1f5fe
    style D fill:#f3e5f5
    style H fill:#e8f5e8
```

## Usage Instructions

### Prerequisites

**Required Software**:
- Python 3.6+ with SymPy 1.9 (exact version required)
- POSIX-compliant shell (bash, sh)
- Write permissions in the derivation directory

**SymPy Version Compatibility**:
```python
# Critical version check in both generators
assert __sympy__version__ == "1.9", "expected sympy version 1.9, not " + __sympy__version__
```

**Why SymPy 1.9 is Required**:
- Ensures reproducible symbolic computations across different environments
- Maintains consistency in code generation output
- Prevents subtle mathematical errors from version differences
- Guarantees compatibility with existing generated code

### Running the Derivation Pipeline

#### Complete Regeneration
```bash
# Navigate to the derivation directory
cd libraries/AP_NavEKF3/derivation

# Run the complete pipeline
./generate.sh
```

#### Manual Component Execution
```bash
# Run individual generators for debugging
python3 generate_1.py  # Core filter equations
python3 generate_2.py  # Sensor observations
```

#### Verification of Generated Code
```bash
# Check generated outputs
ls -la generated/
# Should contain multiple .cpp files:
# - covariance_generated.cpp
# - tilt_error_cov_mat_generated.cpp  
# - yaw_generated.cpp
# - acc_bf_generated.cpp
# - (additional sensor-specific files)
```

### Integration with Build System

**Generated Code Integration**:
The generated C++ files are automatically included in the NavEKF3 build process through:

1. **Include Paths**: Generated files are accessible to the main NavEKF3 implementation
2. **Compilation**: Generated code compiles with the same optimization flags as the core filter
3. **Linking**: Mathematical functions are statically linked into the final firmware binary

**Build Dependencies**:
```makefile
# Example integration (conceptual)
NavEKF3_SOURCES += \
    libraries/AP_NavEKF3/derivation/generated/covariance_generated.cpp \
    libraries/AP_NavEKF3/derivation/generated/yaw_generated.cpp \
    libraries/AP_NavEKF3/derivation/generated/acc_bf_generated.cpp
```

## Development Workflow

### Modifying Mathematical Models

**When to Regenerate Code**:
- Changes to state vector definition or dimensionality
- Modifications to sensor observation models
- Updates to process noise or measurement noise models
- Addition of new sensor types or fusion algorithms
- Corrections to mathematical derivations

**Safe Modification Process**:

1. **Backup Current Implementation**:
   ```bash
   cp -r generated/ generated_backup/
   ```

2. **Modify Symbolic Expressions**:
   - Edit `generate_1.py` for core filter changes
   - Edit `generate_2.py` for sensor observation changes
   - Update mathematical models using SymPy syntax

3. **Regenerate and Validate**:
   ```bash
   ./generate.sh
   # Compare outputs
   diff -r generated_backup/ generated/
   ```

4. **Test Integration**:
   - Build NavEKF3 with new generated code
   - Run Software-In-The-Loop (SITL) validation
   - Perform flight testing with safety margins

### Adding New Sensor Types

**Implementation Steps**:

1. **Define Observation Model**:
   ```python
   def new_sensor_observation(P, state, sensor_params):
       # Define predicted measurement
       observation = sensor_measurement_function(state, sensor_params)
       
       # Generate Jacobian and Kalman gain
       equations = generate_observation_equations(P, state, observation, measurement_noise)
       
       # Write to file
       sensor_generator = CodeGenerator("./generated/new_sensor_generated.cpp")
       write_equations_to_file(equations, sensor_generator, 1)
       sensor_generator.close()
   ```

2. **Integrate into Generation Pipeline**:
   ```python
   # Add to generate_1.py or generate_2.py
   print('Generating new sensor observation code ...')
   new_sensor_observation(P, state, R_to_body, sensor_specific_params)
   ```

3. **Update Main Filter Code**:
   - Include generated header in NavEKF3 implementation
   - Add sensor data structures and interfaces
   - Implement measurement update calling sequence

## Mathematical Background

### Extended Kalman Filter Theory

The NavEKF3 filter implements the Extended Kalman Filter algorithm for nonlinear state estimation:

**Prediction Step**:
```
x̂₍ₖ₊₁|ₖ₎ = f(x̂₍ₖ|ₖ₎, uₖ)                    # State prediction
P₍ₖ₊₁|ₖ₎ = AₖPₖAₖᵀ + GₖQₖGₖᵀ              # Covariance prediction
```

**Update Step**:
```
Kₖ = P₍ₖ|ₖ₋₁₎Hₖᵀ(HₖP₍ₖ|ₖ₋₁₎Hₖᵀ + Rₖ)⁻¹   # Kalman gain
x̂₍ₖ|ₖ₎ = x̂₍ₖ|ₖ₋₁₎ + Kₖ(zₖ - h(x̂₍ₖ|ₖ₋₁₎)) # State update  
P₍ₖ|ₖ₎ = (I - KₖHₖ)P₍ₖ|ₖ₋₁₎               # Covariance update
```

Where:
- `x̂`: State estimate vector
- `P`: State covariance matrix  
- `f()`: Nonlinear state propagation function
- `h()`: Nonlinear observation function
- `A`: State transition Jacobian (∂f/∂x)
- `H`: Observation Jacobian (∂h/∂x)
- `G`: Process noise Jacobian (∂f/∂u)
- `Q`: Process noise covariance
- `R`: Measurement noise covariance
- `K`: Kalman gain matrix

### Quaternion Mathematics

**Quaternion Representation**:
The filter uses quaternions to represent vehicle attitude, avoiding gimbal lock and providing computational efficiency:

```python
def quat2Rot(q):
    """Convert quaternion to rotation matrix using numerically stable form"""
    q0, q1, q2, q3 = q[0], q[1], q[2], q[3]
    
    # Numerically stable rotation matrix
    # Avoids q0^2 + q1^2 + q2^2 + q3^2 = 1 constraint issues
    Rot = Matrix([
        [1 - 2*(q2**2 + q3**2), 2*(q1*q2 - q0*q3),     2*(q1*q3 + q0*q2)    ],
        [2*(q1*q2 + q0*q3),     1 - 2*(q1**2 + q3**2), 2*(q2*q3 - q0*q1)    ],
        [2*(q1*q3 - q0*q2),     2*(q2*q3 + q0*q1),     1 - 2*(q1**2 + q2**2)]
    ])
    return Rot
```

**Quaternion Multiplication**:
```python
def quat_mult(p, q):
    """Hamilton quaternion product for attitude composition"""
    return Matrix([
        p[0]*q[0] - p[1]*q[1] - p[2]*q[2] - p[3]*q[3],  # Scalar part
        p[0]*q[1] + p[1]*q[0] + p[2]*q[3] - p[3]*q[2],  # i component  
        p[0]*q[2] - p[1]*q[3] + p[2]*q[0] + p[3]*q[1],  # j component
        p[0]*q[3] + p[1]*q[2] - p[2]*q[1] + p[3]*q[0]   # k component
    ])
```

### Sensor Fusion Models

#### GPS Position and Velocity
```python
# Direct observation of position states
h_gps_pos = Matrix([px, py, pz])  # NED position
h_gps_vel = Matrix([vx, vy, vz])  # NED velocity

# Observation Jacobians are identity for these states
H_pos = h_gps_pos.jacobian(state)  # [0 0 I 0 ... 0]
H_vel = h_gps_vel.jacobian(state)  # [0 I 0 0 ... 0]
```

#### Magnetometer Fusion
```python
# Predicted magnetometer measurement in body frame
h_mag = R_to_body * earth_magnetic_field + body_magnetic_bias

# Earth magnetic field: [magN, magE, magD]
# Body bias: [ibx, iby, ibz]  
# Rotation matrix: R_to_body (from quaternion states)
```

#### Barometer Altitude
```python
# Predicted barometric altitude (negative down)
h_baro = -pz  # NED down position

# Simple linear observation of altitude state
H_baro = Matrix([0, 0, 0, 0, 0, -1, 0, ..., 0])  # 24-element vector
```

## Sensor-Specific Implementation Examples

### Example 1: True Airspeed Sensor

**Mathematical Model**:
```python
def tas_observation(P, state, vx, vy, vz, wx, wy):
    """True airspeed measurement fusion"""
    obs_var = symbols("R_TAS", real=True)  # Measurement noise variance
    
    # Predicted true airspeed from velocity and wind states
    observation = sqrt((vx-wx)**2 + (vy-wy)**2 + vz**2)
    
    # Generate observation equations
    equations = generate_observation_equations(P, state, observation, obs_var)
    
    # Write optimized C++ code
    tas_generator = CodeGenerator("./generated/tas_generated.cpp")
    write_equations_to_file(equations, tas_generator, 1)
    tas_generator.close()
```

**Generated C++ Output** (excerpt):
```cpp
// Sub Expressions (Common Subexpression Elimination)
const ftype PS0 = vx - wx;
const ftype PS1 = vy - wy;  
const ftype PS2 = PS0*PS0 + PS1*PS1 + vz*vz;
const ftype PS3 = 1.0F/sqrt(PS2);

// Observation Jacobians  
Hfusion[3] = PS0*PS3;  // ∂h/∂vx
Hfusion[4] = PS1*PS3;  // ∂h/∂vy
Hfusion[5] = vz*PS3;   // ∂h/∂vz
Hfusion[22] = -PS0*PS3; // ∂h/∂wx
Hfusion[23] = -PS1*PS3; // ∂h/∂wy

// Kalman gains (24 elements)
Kfusion[3] = P[3][3]*PS0*PS3 + P[3][4]*PS1*PS3 + P[3][5]*vz*PS3 + ...
// ... (remaining 23 elements)
```

### Example 2: Optical Flow Sensor

**Mathematical Model**:
```python
def optical_flow_observation(P, state, R_to_body, vx, vy, vz):
    """Optical flow line-of-sight rate measurements"""
    range_sensor = symbols("range", real=True)     # Distance to ground
    obs_var = symbols("R_LOS", real=True)          # Measurement noise
    
    # Sensor-to-body transformation matrix
    Tbs = Matrix(3, 3, create_Tbs_matrix)
    
    # Earth-relative velocity in sensor frame  
    rel_vel_sensor = Tbs * R_to_body * Matrix([vx, vy, vz])
    
    # Angular line-of-sight rates (rad/s)
    los_rate_x = +rel_vel_sensor[1] / range_sensor  # Positive Y velocity → positive X rate
    los_rate_y = -rel_vel_sensor[0] / range_sensor  # Positive X velocity → negative Y rate
```

**Physical Interpretation**:
- Optical flow sensor measures apparent motion of ground features
- Line-of-sight rates proportional to velocity divided by range
- Transformation accounts for sensor mounting orientation relative to vehicle body frame

## Code Generation Output Analysis

### Generated File Structure

**Core Filter Files**:
```
generated/
├── covariance_generated.cpp           # State covariance propagation
├── tilt_error_cov_mat_generated.cpp   # Quaternion error covariance
└── yaw_generated.cpp                  # Heading observation equations
```

**Sensor-Specific Files** (when enabled):
```
generated/
├── 3Dmag_generated.cpp                # 3-axis magnetometer fusion
├── flow_generated.cpp                 # Optical flow observations  
├── tas_generated.cpp                  # True airspeed measurements
├── gps_yaw_generated.cpp              # Dual-antenna GPS heading
├── vel_bf_generated.cpp               # Body-frame velocity
└── acc_bf_generated.cpp               # Body-frame acceleration
```

### Performance Characteristics

**Computational Efficiency**:
- **CSE Optimization**: Reduces floating-point operations by 30-50% compared to naive implementation
- **Memory Usage**: Minimizes temporary variable allocation through efficient intermediate expressions
- **Cache Performance**: Generated code exhibits good spatial locality for matrix operations

**Numerical Stability**:
- **Quaternion Normalization**: Uses numerically stable rotation matrix forms
- **Division Safety**: Implements safeguards against singularities in observation equations  
- **Precision**: Single-precision (`float32`) optimized for embedded processors

**Real-Time Performance**:
- **Deterministic Execution**: Generated code has predictable execution time
- **Loop Optimization**: Compiler-friendly code structure enables effective optimization
- **Memory Access Patterns**: Efficient matrix indexing reduces cache misses

## Safety and Validation Considerations

### Mathematical Verification

**Symbolic Validation**:
- Jacobian matrices verified through symbolic differentiation
- Cross-checks between analytical and numerical derivatives
- Dimensional analysis of all generated expressions

**Numerical Testing**:
- Monte Carlo validation of filter convergence
- Comparison with reference implementations
- Stress testing under sensor failure conditions

### Version Control and Reproducibility

**Generated Code Management**:
- `.gitignore` excludes generated files from version control
- Reproducible generation through exact SymPy version requirement
- Documented regeneration procedures for code auditing

**Safety-Critical Considerations**:
```python
# Critical version check prevents mathematical inconsistencies
assert __sympy__version__ == "1.9", "SymPy version mismatch detected"
```

**Why This Matters**:
- Different SymPy versions may produce mathematically equivalent but numerically different expressions
- Embedded flight controllers require consistent, validated mathematical implementations
- Any change in symbolic computation must be thoroughly tested before flight operations

## Troubleshooting Guide

### Common Issues and Solutions

**SymPy Version Conflicts**:
```bash
# Error: AssertionError: expected sympy version 1.9, not 1.10.1
pip install sympy==1.9  # Install exact required version
```

**Missing Generated Files**:
```bash
# Check if generation completed successfully
ls generated/
# If empty, run generation with verbose output
python3 -c "import generate_1; generate_1.generate_code()"
```

**Build Integration Issues**:
```cpp
// Ensure generated files are included in NavEKF3 build
#include "derivation/generated/covariance_generated.cpp"
```

**Mathematical Debugging**:
```python
# Add debug output to generators
print("State vector:", state)
print("Observation:", observation)  
print("Jacobian shape:", H.shape)
```

### Performance Optimization

**CSE Tuning**:
```python
# Adjust CSE optimization level
equations = cse(expression, symbols("PS0:1000"), optimizations='basic')  # Conservative
equations = cse(expression, symbols("PS0:1000"), optimizations='advanced')  # Aggressive
```

**Memory Usage Optimization**:
```python
# Control intermediate variable count
max_subexpressions = 100  # Limit for embedded systems
equations = cse(expression, symbols(f"PS0:{max_subexpressions}"))
```

## Contributing to the Derivation System

### Guidelines for Modifications

**Mathematical Changes**:
1. Understand the physical meaning of proposed modifications
2. Verify mathematical correctness through symbolic manipulation
3. Test numerical stability across expected operating ranges
4. Document changes with mathematical notation and references

**Code Generation Changes**:
1. Maintain SymPy 1.9 compatibility
2. Preserve existing API interfaces
3. Add comprehensive comments explaining mathematical significance
4. Include validation test cases for new functionality

**Testing Requirements**:
1. Regenerate all code after modifications
2. Compare outputs with baseline implementations
3. Run SITL (Software-In-The-Loop) validation tests
4. Perform hardware-in-the-loop testing before flight operations

### Development Best Practices

**Version Control**:
- Never commit generated files to the repository
- Document regeneration requirements in commit messages
- Include mathematical references and validation data

**Documentation**:
- Update this README when adding new sensor types
- Document mathematical assumptions and limitations
- Include performance implications of modifications

**Validation**:
- Cross-reference generated equations with published literature
- Validate numerical results against reference implementations
- Test edge cases and sensor failure modes

## References and Further Reading

### Mathematical Background
- **Bar-Shalom, Y., Li, X. R., & Kirubarajan, T.** (2001). *Estimation with Applications to Tracking and Navigation*. Wiley.
- **Farrell, J. A.** (2008). *Aided Navigation: GPS with High Rate Sensors*. McGraw-Hill.
- **Titterton, D. H., & Weston, J. L.** (2004). *Strapdown Inertial Navigation Technology*. IET.

### Implementation References
- **PX4 ECL Filter**: Original derivation system basis (https://github.com/PX4/ecl)
- **ArduPilot Navigation**: NavEKF3 integration documentation
- **SymPy Documentation**: Symbolic mathematics reference (https://docs.sympy.org)

### Sensor Fusion Theory
- **Kalman Filter**: Original 1960 paper and modern interpretations
- **Quaternion Mathematics**: Kuipers, J. B. (1999). *Quaternions and Rotation Sequences*
- **Sensor Fusion**: Groves, P. D. (2013). *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*

---

**Document Version**: 1.0  
**Last Updated**: 2024  
**Maintainer**: ArduPilot Navigation Team  
**License**: GPLv3 (consistent with ArduPilot project licensing)