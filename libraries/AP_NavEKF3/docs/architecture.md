# NavEKF3 Extended Kalman Filter Architecture

## Overview

The NavEKF3 system implements a comprehensive 24-state Extended Kalman Filter (EKF) for autonomous vehicle navigation and state estimation. This advanced sensor fusion algorithm provides robust navigation capabilities by combining data from multiple sensors including GPS, IMU (Inertial Measurement Unit), magnetometer, barometer, and auxiliary sensors through mathematically rigorous estimation techniques.

The system serves as the primary navigation solution for ArduPilot's autonomous vehicle control, providing critical state estimates including position, velocity, attitude, and sensor bias corrections with quantified uncertainty bounds essential for safe autonomous operation.

## Mathematical Foundation

### 24-State Vector Architecture

The NavEKF3 implements a comprehensive state vector containing 24 elements organized into logical groups representing different aspects of vehicle dynamics and sensor characteristics:

```mermaid
graph TB
    subgraph "24-State Vector Structure"
        subgraph "Attitude States (0-3)"
            A1[q0 - Quaternion Scalar]
            A2[q1 - Quaternion Vector X]
            A3[q2 - Quaternion Vector Y]
            A4[q3 - Quaternion Vector Z]
        end
        
        subgraph "Velocity States (4-6)"
            B1[Vn - North Velocity]
            B2[Ve - East Velocity]
            B3[Vd - Down Velocity]
        end
        
        subgraph "Position States (7-9)"
            C1[Pn - North Position]
            C2[Pe - East Position]
            C3[Pd - Down Position]
        end
        
        subgraph "IMU Bias States (10-15)"
            D1[δθx - Gyro Bias X]
            D2[δθy - Gyro Bias Y]
            D3[δθz - Gyro Bias Z]
            D4[δVx - Accel Bias X]
            D5[δVy - Accel Bias Y]
            D6[δVz - Accel Bias Z]
        end
        
        subgraph "Magnetic Field States (16-21)"
            E1[Mn - Earth Mag North]
            E2[Me - Earth Mag East]
            E3[Md - Earth Mag Down]
            E4[Mx - Body Mag X]
            E5[My - Body Mag Y]
            E6[Mz - Body Mag Z]
        end
        
        subgraph "Wind States (22-23)"
            F1[Wn - Wind North]
            F2[We - Wind East]
        end
    end
```

**State Vector Mathematical Representation:**
```
x = [q0, q1, q2, q3, Vn, Ve, Vd, Pn, Pe, Pd, δθx, δθy, δθz, δVx, δVy, δVz, Mn, Me, Md, Mx, My, Mz, Wn, We]ᵀ
```

Where:
- **Quaternion States (0-3)**: Unit quaternions defining rotation from NED (North-East-Down) earth frame to vehicle body frame
- **Velocity States (4-6)**: Vehicle velocity in NED earth frame coordinates (m/s)
- **Position States (7-9)**: Vehicle position in NED earth frame relative to navigation origin (m)
- **IMU Bias States (10-15)**: Systematic errors in gyroscope and accelerometer measurements (rad, m/s)
- **Magnetic Field States (16-21)**: Earth and body frame magnetic field vectors (Gauss)
- **Wind States (22-23)**: Horizontal wind velocity in NED frame (m/s)

### Extended Kalman Filter Mathematical Framework

#### Prediction Phase (Time Update)

The prediction phase propagates state estimates and covariance forward in time using IMU measurements and dynamic models:

**State Prediction:**
```
x̂k|k-1 = f(x̂k-1|k-1, uk, wk)
```

**Covariance Prediction:**
```
Pk|k-1 = FkPk-1|k-1Fkᵀ + GkQkGkᵀ
```

Where:
- `f(·)` is the nonlinear state transition function
- `Fk` is the Jacobian of the state transition function
- `Gk` is the process noise distribution matrix
- `Qk` is the process noise covariance matrix

#### Correction Phase (Measurement Update)

The correction phase incorporates sensor measurements to refine state estimates:

**Kalman Gain:**
```
Kk = Pk|k-1Hkᵀ(HkPk|k-1Hkᵀ + Rk)⁻¹
```

**State Update:**
```
x̂k|k = x̂k|k-1 + Kk(zk - h(x̂k|k-1))
```

**Covariance Update:**
```
Pk|k = (I - KkHk)Pk|k-1
```

Where:
- `h(·)` is the nonlinear measurement function
- `Hk` is the measurement Jacobian matrix
- `Rk` is the measurement noise covariance matrix
- `zk` is the measurement vector

## System Architecture

### Dual-Core Frontend-Backend Architecture

The NavEKF3 system implements a sophisticated dual-architecture design providing redundancy and fault tolerance through multiple independent EKF instances:

```mermaid
graph TB
    subgraph "NavEKF3 Frontend Layer"
        A[NavEKF3 Frontend Manager]
        B[Primary EKF Selection Logic]
        C[Common Origin Management]
        D[Parameter Management]
    end
    
    subgraph "Multi-Core Backend Architecture"
        subgraph "Core 0 - Primary IMU"
            E1[NavEKF3_core Instance 0]
            E2[State Vector 24x1]
            E3[Covariance Matrix 24x24]
            E4[Sensor Processing Pipeline]
        end
        
        subgraph "Core 1 - Secondary IMU"
            F1[NavEKF3_core Instance 1]
            F2[State Vector 24x1]
            F3[Covariance Matrix 24x24]
            F4[Sensor Processing Pipeline]
        end
        
        subgraph "Core 2 - Tertiary IMU"
            G1[NavEKF3_core Instance 2]
            G2[State Vector 24x1]
            G3[Covariance Matrix 24x24]
            G4[Sensor Processing Pipeline]
        end
    end
    
    subgraph "Sensor Input Layer"
        H1[IMU Data Streams]
        H2[GPS Receivers]
        H3[Magnetometers]
        H4[Barometric Pressure]
        H5[Auxiliary Sensors]
    end
    
    subgraph "Health Monitoring System"
        I1[Core Health Assessment]
        I2[Innovation Monitoring]
        I3[Lane Switching Logic]
        I4[Error Score Calculation]
    end
    
    A --> B
    B --> C
    C --> D
    
    A --> E1
    A --> F1
    A --> G1
    
    E1 --> E2
    E2 --> E3
    E3 --> E4
    
    F1 --> F2
    F2 --> F3
    F3 --> F4
    
    G1 --> G2
    G2 --> G3
    G3 --> G4
    
    H1 --> E4
    H1 --> F4
    H1 --> G4
    
    H2 --> E4
    H2 --> F4
    H2 --> G4
    
    H3 --> E4
    H3 --> F4
    H3 --> G4
    
    H4 --> E4
    H4 --> F4
    H4 --> G4
    
    H5 --> E4
    H5 --> F4
    H5 --> G4
    
    E1 --> I1
    F1 --> I1
    G1 --> I1
    
    I1 --> I2
    I2 --> I3
    I3 --> I4
    
    I4 --> B
```

**Frontend Responsibilities:**
- **EKF Instance Management**: Coordinates multiple NavEKF3_core instances across different IMU sensors
- **Primary Core Selection**: Implements intelligent lane switching based on health metrics and error scores
- **Common Origin Management**: Maintains consistent navigation reference frame across all cores
- **Parameter Distribution**: Ensures consistent configuration across all active EKF instances

**Backend Core Responsibilities:**
- **Independent State Estimation**: Each core maintains its own 24-state filter implementation
- **Sensor Fusion Processing**: Processes sensor measurements through prediction-correction cycles
- **Health Monitoring**: Continuously evaluates filter performance and innovation consistency
- **Bias Estimation**: Tracks and compensates for IMU sensor systematic errors

### Multi-Core Lane Switching Algorithm

The lane switching mechanism ensures robust navigation by automatically selecting the healthiest EKF core based on comprehensive performance metrics:

```mermaid
stateDiagram-v2
    [*] --> InitializeAllCores: System Startup
    
    InitializeAllCores --> EvaluateCorePrimary: Bootstrap Complete
    
    EvaluateCorePrimary --> Core0Primary: Core 0 Healthiest
    EvaluateCorePrimary --> Core1Primary: Core 1 Healthiest
    EvaluateCorePrimary --> Core2Primary: Core 2 Healthiest
    
    Core0Primary --> MonitorCore0: Normal Operation
    Core1Primary --> MonitorCore1: Normal Operation  
    Core2Primary --> MonitorCore2: Normal Operation
    
    MonitorCore0 --> EvaluateSwitch0: Health Degradation
    MonitorCore1 --> EvaluateSwitch1: Health Degradation
    MonitorCore2 --> EvaluateSwitch2: Health Degradation
    
    EvaluateSwitch0 --> Core1Primary: Switch to Core 1
    EvaluateSwitch0 --> Core2Primary: Switch to Core 2
    EvaluateSwitch0 --> MonitorCore0: Maintain Core 0
    
    EvaluateSwitch1 --> Core0Primary: Switch to Core 0
    EvaluateSwitch1 --> Core2Primary: Switch to Core 2
    EvaluateSwitch1 --> MonitorCore1: Maintain Core 1
    
    EvaluateSwitch2 --> Core0Primary: Switch to Core 0
    EvaluateSwitch2 --> Core1Primary: Switch to Core 1
    EvaluateSwitch2 --> MonitorCore2: Maintain Core 2
    
    note right of EvaluateSwitch0
        Health Metrics:
        - Innovation consistency
        - Covariance conditioning
        - Sensor availability
        - Alignment quality
        - Error score trends
    end note
```

**Lane Switching Health Metrics:**

| Metric Category | Evaluation Criteria | Weight Factor | Switching Threshold |
|----------------|-------------------|---------------|-------------------|
| **Innovation Consistency** | Measurement residual magnitudes | High | >3σ persistent |
| **Covariance Health** | Matrix conditioning and bounds | High | Numerical instability |
| **Sensor Availability** | Active sensor count and quality | Medium | Critical sensor loss |
| **Attitude Alignment** | Quaternion stability and convergence | High | Alignment failure |
| **Position Accuracy** | GPS/GNSS consistency checks | High | >10m position error |

## EKF3 Prediction-Correction Cycle

### Real-Time Processing Pipeline

The NavEKF3 operates on a deterministic prediction-correction cycle synchronized with IMU data availability at rates up to 400Hz:

```mermaid
sequenceDiagram
    participant IMU as IMU Sensor
    participant EKF as NavEKF3_core
    participant SENSORS as Auxiliary Sensors
    participant OUTPUT as Navigation Output
    
    Note over IMU,OUTPUT: Prediction-Correction Cycle (400Hz)
    
    loop Every IMU Sample (2.5ms @ 400Hz)
        IMU->>EKF: Delta Angles & Velocities
        
        Note over EKF: State Prediction Phase
        EKF->>EKF: Propagate State Vector
        EKF->>EKF: Propagate Covariance Matrix
        EKF->>EKF: Update Process Noise
        
        Note over EKF: Measurement Processing
        alt GPS Data Available
            SENSORS->>EKF: GPS Position/Velocity
            EKF->>EKF: GPS Measurement Update
        end
        
        alt Magnetometer Data
            SENSORS->>EKF: Magnetic Field Vector
            EKF->>EKF: Compass Measurement Update
        end
        
        alt Barometer Data
            SENSORS->>EKF: Altitude Measurement
            EKF->>EKF: Height Measurement Update
        end
        
        alt Auxiliary Sensors
            SENSORS->>EKF: Rangefinder/Optical Flow
            EKF->>EKF: Auxiliary Measurement Update
        end
        
        Note over EKF: State Estimation Output
        EKF->>EKF: Health Assessment
        EKF->>EKF: Innovation Analysis
        EKF->>OUTPUT: Position/Velocity/Attitude
        EKF->>OUTPUT: Uncertainty Bounds
    end
    
    Note over IMU,OUTPUT: Asynchronous Sensor Processing
    
    SENSORS-->>EKF: GPS @ 5-20Hz
    SENSORS-->>EKF: Magnetometer @ 75Hz
    SENSORS-->>EKF: Barometer @ 25Hz
    SENSORS-->>EKF: Rangefinder @ 20Hz
```

### Sensor Fusion Data Flow

The sensor fusion pipeline processes multiple asynchronous data streams through a time-delayed buffering system ensuring proper temporal alignment:

```mermaid
graph LR
    subgraph "Sensor Input Stage"
        A1[IMU @ 400Hz]
        A2[GPS @ 5-20Hz]
        A3[Magnetometer @ 75Hz]
        A4[Barometer @ 25Hz]
        A5[Rangefinder @ 20Hz]
        A6[Optical Flow @ 30Hz]
    end
    
    subgraph "Temporal Buffering System"
        B1[IMU Buffer<br/>100+ samples]
        B2[GPS Buffer<br/>10 samples]
        B3[Mag Buffer<br/>20 samples]
        B4[Baro Buffer<br/>15 samples]
        B5[Range Buffer<br/>10 samples]
        B6[Flow Buffer<br/>15 samples]
    end
    
    subgraph "EKF Processing Core"
        C1[State Prediction<br/>IMU Integration]
        C2[Measurement Updates<br/>Kalman Corrections]
        C3[Innovation Analysis<br/>Consistency Checks]
        C4[Covariance Update<br/>Uncertainty Propagation]
    end
    
    subgraph "Output Generation"
        D1[Navigation States<br/>Position/Velocity/Attitude]
        D2[Uncertainty Bounds<br/>Covariance Matrix]
        D3[Health Metrics<br/>Innovation Statistics]
        D4[Bias Estimates<br/>IMU Corrections]
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    A4 --> B4
    A5 --> B5
    A6 --> B6
    
    B1 --> C1
    B2 --> C2
    B3 --> C2
    B4 --> C2
    B5 --> C2
    B6 --> C2
    
    C1 --> C2
    C2 --> C3
    C3 --> C4
    
    C2 --> D1
    C4 --> D2
    C3 --> D3
    C4 --> D4
```

## Symbolic Computation Pipeline

### SymPy-Based Code Generation Framework

The NavEKF3 leverages symbolic mathematics through SymPy to generate optimized C++ implementation code from mathematical expressions, ensuring mathematical correctness while achieving computational efficiency:

```mermaid
graph TB
    subgraph "Symbolic Definition Layer"
        A1[Mathematical Model<br/>State Dynamics]
        A2[Measurement Models<br/>Sensor Equations]
        A3[Jacobian Definitions<br/>Linearization Points]
        A4[Covariance Propagation<br/>Uncertainty Models]
    end
    
    subgraph "SymPy Processing Engine"
        B1[generate_1.py<br/>State Prediction]
        B2[generate_2.py<br/>Measurement Updates]
        B3[Symbolic Differentiation<br/>Automatic Jacobians]
        B4[Common Subexpression<br/>Elimination (CSE)]
        B5[Code Optimization<br/>Algebraic Simplification]
    end
    
    subgraph "C++ Code Generation"
        C1[Optimized Functions<br/>Minimal Operations]
        C2[Template Specialization<br/>Float/Double Precision]
        C3[SIMD-Ready Code<br/>Vectorization Support]
        C4[Numerical Stability<br/>Conditioning Checks]
    end
    
    subgraph "Runtime Integration"
        D1[NavEKF3_core.cpp<br/>Generated Functions]
        D2[Real-time Execution<br/>Deterministic Timing]
        D3[Performance Validation<br/>Benchmark Testing]
        D4[Numerical Verification<br/>Reference Comparison]
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    A4 --> B4
    B1 --> B5
    B2 --> B5
    B3 --> B5
    B4 --> B5
    
    B5 --> C1
    C1 --> C2
    C2 --> C3
    C3 --> C4
    
    C4 --> D1
    D1 --> D2
    D2 --> D3
    D3 --> D4
```

**Derivation Process Architecture:**

1. **Mathematical Model Definition**: Symbolic expressions define the complete EKF dynamics using SymPy symbolic variables
2. **Automatic Differentiation**: Jacobian matrices computed symbolically ensuring mathematical accuracy
3. **Common Subexpression Elimination**: SymPy CSE optimization reduces computational complexity
4. **C++ Code Generation**: Optimized C++ functions generated with minimal floating-point operations
5. **Template Specialization**: Support for both single and double precision arithmetic based on compilation flags

**Generated Code Integration Points:**

| Generated Function | Mathematical Purpose | Performance Impact |
|-------------------|-------------------|-------------------|
| **State Prediction** | `f(x,u,w)` nonlinear dynamics | Critical path - 400Hz execution |
| **Prediction Jacobian** | `∂f/∂x` linearization matrix | Covariance propagation efficiency |
| **Measurement Functions** | `h(x)` sensor models | Measurement update accuracy |
| **Measurement Jacobians** | `∂h/∂x` observation matrices | Kalman gain computation |

## Covariance Propagation and Process Noise Modeling

### Covariance Matrix Architecture

The NavEKF3 maintains a comprehensive 24×24 covariance matrix representing uncertainty relationships between all state variables:

```mermaid
graph TB
    subgraph "24x24 Covariance Matrix Structure"
        subgraph "Block Matrix Organization"
            A1[Quaternion Block<br/>4×4 Attitude Uncertainty]
            A2[Velocity Block<br/>3×3 Velocity Uncertainty]
            A3[Position Block<br/>3×3 Position Uncertainty]
            A4[Gyro Bias Block<br/>3×3 Bias Uncertainty]
            A5[Accel Bias Block<br/>3×3 Bias Uncertainty]
            A6[Earth Mag Block<br/>3×3 Field Uncertainty]
            A7[Body Mag Block<br/>3×3 Field Uncertainty]
            A8[Wind Block<br/>2×2 Wind Uncertainty]
        end
        
        subgraph "Cross-Correlation Blocks"
            B1[Attitude-Velocity<br/>4×3 Cross Terms]
            B2[Position-Velocity<br/>3×3 Cross Terms]
            B3[Bias Correlations<br/>Various Cross Terms]
            B4[Magnetic Coupling<br/>Earth-Body Cross Terms]
        end
    end
    
    subgraph "Covariance Propagation Process"
        C1[Prediction Step<br/>P⁻ = FPF^T + GQG^T]
        C2[Innovation Covariance<br/>S = HPH^T + R]
        C3[Kalman Gain<br/>K = PH^T S⁻¹]
        C4[Update Step<br/>P⁺ = (I-KH)P⁻]
    end
    
    A1 --> C1
    A2 --> C1
    A3 --> C1
    A4 --> C1
    A5 --> C1
    A6 --> C1
    A7 --> C1
    A8 --> C1
    
    B1 --> C1
    B2 --> C1
    B3 --> C1
    B4 --> C1
    
    C1 --> C2
    C2 --> C3
    C3 --> C4
```

### Process Noise Modeling

Process noise characterizes uncertainty in the dynamic model due to unmodeled effects and system disturbances:

**Process Noise Sources:**

| Noise Source | Model Type | Variance Magnitude | Physical Interpretation |
|-------------|------------|-------------------|----------------------|
| **Gyro Random Walk** | White noise integration | 1×10⁻⁷ rad²/s | Angular random walk |
| **Accel Random Walk** | White noise integration | 1×10⁻⁶ (m/s)²/s | Velocity random walk |
| **Gyro Bias Stability** | First-order Markov | 1×10⁻⁸ rad²/s³ | Bias drift processes |
| **Accel Bias Stability** | First-order Markov | 1×10⁻⁷ (m/s)²/s³ | Bias drift processes |
| **Wind Process Noise** | Ornstein-Uhlenbeck | 4.0 (m/s)²/s | Atmospheric turbulence |
| **Earth Mag Variation** | Slow drift model | 1×10⁻⁶ Gauss²/s | Geomagnetic variation |

**Adaptive Process Noise:**
The system implements adaptive process noise tuning based on operational conditions:
- **High-vibration environments**: Increased IMU process noise by factor of 25×
- **Rapid maneuvering**: Enhanced attitude process noise during aggressive flight
- **GPS degradation**: Increased position process noise to account for model uncertainty
- **Magnetic interference**: Elevated magnetic field process noise in disturbed environments

## Timing and Performance Architecture

### Real-Time Execution Constraints

The NavEKF3 operates under strict real-time constraints ensuring deterministic navigation performance for safety-critical autonomous systems:

```mermaid
gantt
    title NavEKF3 Real-Time Execution Timeline (2.5ms @ 400Hz)
    dateFormat X
    axisFormat %L
    
    section IMU Processing
    IMU Data Acquisition    :0, 200
    Delta Angle Integration :200, 300
    Delta Velocity Integration :300, 400
    
    section EKF Prediction
    State Propagation       :400, 800
    Covariance Propagation  :800, 1200
    Process Noise Update    :1200, 1400
    
    section Measurement Updates
    GPS Fusion             :1400, 1600
    Magnetometer Fusion    :1600, 1800
    Barometer Fusion       :1800, 1900
    Auxiliary Sensors      :1900, 2000
    
    section Output Generation
    Health Assessment      :2000, 2100
    State Output          :2100, 2200
    Buffer Management     :2200, 2300
    Performance Monitoring :2300, 2400
```

**Performance Requirements:**

| Processing Stage | Time Budget (μs) | CPU Load (%) | Critical Path |
|-----------------|------------------|--------------|---------------|
| **IMU Integration** | 400 | 16% | Attitude propagation |
| **State Prediction** | 800 | 32% | Matrix operations |
| **Measurement Updates** | 600 | 24% | Kalman gain computation |
| **Output Generation** | 400 | 16% | Health monitoring |
| **Buffer Management** | 200 | 8% | Memory operations |
| **Performance Monitoring** | 100 | 4% | Statistics update |

### Memory Architecture and Optimization

The NavEKF3 implements sophisticated memory management optimized for embedded systems with limited RAM:

```mermaid
graph TB
    subgraph "Memory Layout Optimization"
        subgraph "State Storage (Float/Double)"
            A1[State Vector - 24 elements<br/>96/192 bytes]
            A2[Output Buffer - 10 elements<br/>40/80 bytes]
            A3[IMU Buffer - 100+ samples<br/>2.8/5.6 KB]
        end
        
        subgraph "Covariance Matrix"
            B1[Upper Triangle Storage<br/>300 elements = 1.2/2.4 KB]
            B2[Temporary Matrices<br/>Work space = 2.3/4.6 KB]
        end
        
        subgraph "Sensor Buffers"
            C1[GPS Buffer - 10 samples<br/>400/800 bytes]
            C2[Magnetometer Buffer - 20 samples<br/>240/480 bytes]
            C3[Barometer Buffer - 15 samples<br/>60/120 bytes]
            C4[Auxiliary Buffers<br/>1.0/2.0 KB]
        end
        
        subgraph "Performance Optimization"
            D1[Stack Allocation<br/>Avoid heap fragmentation]
            D2[Cache-Aligned Data<br/>32-byte boundaries]
            D3[SIMD-Ready Layout<br/>Vectorization support]
            D4[Memory Pool Reuse<br/>Buffer recycling]
        end
    end
    
    A1 --> D1
    A2 --> D2  
    A3 --> D3
    B1 --> D4
    B2 --> D1
    C1 --> D2
    C2 --> D3
    C3 --> D4
    C4 --> D1
```

**Memory Efficiency Techniques:**

1. **Symmetric Matrix Storage**: Only upper triangle of covariance matrix stored, reducing memory by 50%
2. **Circular Buffer Management**: Sensor buffers implemented as circular arrays preventing memory allocation
3. **Stack-Based Temporaries**: All temporary variables allocated on stack avoiding heap fragmentation
4. **Union Overlay**: State vector accessible both as array and structured elements without memory duplication
5. **Compile-Time Sizing**: Buffer sizes determined at compile time based on maximum sensor delays

## Class Relationship Architecture

### Object-Oriented Design Patterns

The NavEKF3 implements sophisticated object-oriented patterns optimized for embedded real-time systems:

```mermaid
classDiagram
    class NavEKF3 {
        +frontend_index : uint8_t
        +num_cores : uint8_t
        +primary_core : uint8_t
        +common_EKF_origin : Location
        
        +setup_core() : bool
        +update() : void
        +getPosNED() : bool
        +getVelNED() : Vector3f
        +getOriginLLH() : Location
        +healthy() : bool
        +getPrimaryCoreIndex() : uint8_t
        +getPrimaryCoreIMUIndex() : uint8_t
    }
    
    class NavEKF3_core {
        +core_index : uint8_t
        +imu_index : uint8_t
        +statesArray : Vector24
        +stateStruct : state_elements
        +P : Matrix24
        
        +setup_core() : bool
        +InitialiseFilterBootstrap() : bool
        +UpdateFilter() : void
        +getPosNE() : bool
        +getVelNED() : void
        +healthy() : bool
        +errorScore() : float
        +controlFilterModes() : void
        +selectHeightForFusion() : void
        +fuseVelPosNED() : void
        +FuseMagnetometer() : void
        +FuseAirspeed() : void
    }
    
    class NavEKF_core_common {
        <<abstract>>
        +dal : AP_DAL
        +frontend : Frontend*
        +public_origin : Location
        
        +setup_core() : bool
        +InitialiseFilterBootstrap() : bool
        +UpdateFilter() : void
        +healthy() : bool
        +getPosNED() : bool
        +getVelNED() : void
    }
    
    class state_elements {
        +quat : QuaternionF
        +velocity : Vector3F
        +position : Vector3F
        +gyro_bias : Vector3F
        +accel_bias : Vector3F
        +earth_magfield : Vector3F
        +body_magfield : Vector3F
        +wind_vel : Vector2F
    }
    
    class EKF_Buffer~T~ {
        +elements : T[]
        +youngest : uint8_t
        +oldest : uint8_t
        +recall() : T*
        +push() : T*
        +get_youngest() : T*
        +get_oldest() : T*
    }
    
    class EKFGSF_yaw {
        +update() : void
        +getYawData() : bool
        +reset() : void
        +healthy() : bool
        +aligned() : bool
    }
    
    NavEKF3 ||--o{ NavEKF3_core : "manages multiple"
    NavEKF3_core --|> NavEKF_core_common : "inherits"
    NavEKF3_core ||--|| state_elements : "contains"
    NavEKF3_core ||--o{ EKF_Buffer : "uses multiple"
    NavEKF3_core ||--|| EKFGSF_yaw : "contains"
    
    note for NavEKF3 "Frontend manages up to 3 cores\nfor multi-IMU redundancy"
    note for NavEKF3_core "Each core maintains independent\n24-state EKF implementation"
    note for state_elements "Union overlay provides both\narray and struct access"
```

### Inheritance and Composition Patterns

**Frontend-Backend Separation:**
- **NavEKF3 Frontend**: Manages multiple core instances, parameter distribution, and primary core selection
- **NavEKF3_core Backend**: Implements independent EKF processing with full sensor fusion capabilities
- **Common Base Class**: NavEKF_core_common provides shared interface and basic functionality

**Buffer Management Composition:**
- **Template-Based Buffers**: EKF_Buffer<T> provides type-safe circular buffer management
- **Multiple Buffer Instances**: Separate buffers for IMU, GPS, magnetometer, barometer, and auxiliary sensors
- **Automatic Memory Management**: Stack-allocated buffers with compile-time sizing

**Sensor Integration Composition:**
- **Polymorphic Sensor Handling**: Common interface for diverse sensor types with specialized processing
- **Asynchronous Data Flow**: Event-driven sensor processing with temporal buffering
- **Health Monitoring Integration**: Continuous sensor health assessment with automatic failover

## Safety and Fault Tolerance

### Multi-Layer Fault Detection

The NavEKF3 implements comprehensive fault detection mechanisms ensuring robust operation in challenging environments:

```mermaid
graph TB
    subgraph "Fault Detection Layers"
        subgraph "Sensor Level"
            A1[IMU Health Monitoring]
            A2[GPS Signal Quality]
            A3[Magnetometer Consistency]
            A4[Barometer Validation]
        end
        
        subgraph "Filter Level"
            B1[Innovation Monitoring]
            B2[Covariance Bounds Checking]
            B3[State Vector Validation]
            B4[Numerical Stability Checks]
        end
        
        subgraph "System Level"
            C1[Multi-Core Comparison]
            C2[Lane Health Assessment]
            C3[Navigation Accuracy Monitoring]
            C4[Timing Performance Validation]
        end
    end
    
    subgraph "Fault Response Actions"
        subgraph "Sensor Faults"
            D1[Sensor Failover]
            D2[Measurement Rejection]
            D3[Reduced Precision Mode]
            D4[Alternative Sensor Activation]
        end
        
        subgraph "Filter Faults"
            E1[State Reset Procedures]
            E2[Covariance Reinitialization]
            E3[Filter Restart Sequence]
            E4[Degraded Operation Mode]
        end
        
        subgraph "System Faults"
            F1[Core Lane Switching]
            F2[Emergency Navigation Mode]
            F3[Safe Landing Procedures]
            F4[System Failure Notification]
        end
    end
    
    A1 --> D1
    A2 --> D2
    A3 --> D3
    A4 --> D4
    
    B1 --> E1
    B2 --> E2
    B3 --> E3
    B4 --> E4
    
    C1 --> F1
    C2 --> F2
    C3 --> F3
    C4 --> F4
```

**Innovation-Based Fault Detection:**
- **Chi-Square Tests**: Statistical validation of measurement innovations against expected distributions
- **Persistent Innovation Monitoring**: Detection of systematic biases indicating sensor degradation
- **Multi-Sensor Consistency**: Cross-validation between independent sensor measurements
- **Temporal Consistency Checks**: Validation of measurement sequences for anomaly detection

**Automatic Recovery Mechanisms:**
- **Graceful Degradation**: Systematic reduction of functionality to maintain core navigation capability
- **State Reinitialization**: Intelligent reset of problematic state components while preserving valid estimates
- **Sensor Reconfiguration**: Dynamic reconfiguration of sensor processing based on availability and quality
- **Performance Adaptation**: Automatic adjustment of process noise and measurement uncertainty based on conditions

## Integration Interfaces

### External System Integration

The NavEKF3 provides comprehensive interfaces for integration with ArduPilot subsystems and external sensors:

```mermaid
graph LR
    subgraph "ArduPilot Integration"
        A1[AP_AHRS Interface]
        A2[AP_InertialSensor]
        A3[AP_GPS]
        A4[AP_Compass]
        A5[AP_Baro]
        A6[AP_RangeFinder]
    end
    
    subgraph "NavEKF3 System"
        B1[NavEKF3 Frontend]
        B2[Multi-Core Backend]
        B3[Sensor Fusion Engine]
        B4[Health Monitoring]
    end
    
    subgraph "Navigation Output"
        C1[Position Estimates]
        C2[Velocity Estimates]
        C3[Attitude Estimates]
        C4[Uncertainty Bounds]
        C5[Health Status]
    end
    
    subgraph "Control System Interface"
        D1[Flight Control]
        D2[Mission Planning]
        D3[Failsafe Systems]
        D4[Ground Control Station]
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    A4 --> B3
    A5 --> B3
    A6 --> B3
    
    B1 --> B2
    B2 --> B3
    B3 --> B4
    
    B4 --> C1
    B4 --> C2
    B4 --> C3
    B4 --> C4
    B4 --> C5
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
    C5 --> D1
```

**Key Integration Points:**

| Interface | Data Flow | Update Rate | Critical Function |
|-----------|-----------|-------------|------------------|
| **AP_AHRS** | Bidirectional | 400Hz | Primary navigation interface |
| **AP_InertialSensor** | Input | 400Hz | IMU data acquisition |
| **AP_GPS** | Input | 5-20Hz | Position/velocity measurements |
| **AP_Compass** | Input | 75Hz | Magnetic heading reference |
| **Flight Control** | Output | 400Hz | Vehicle state estimation |
| **Failsafe Systems** | Output | 50Hz | Navigation health status |

## Conclusion

The NavEKF3 Extended Kalman Filter represents a sophisticated implementation of advanced navigation algorithms optimized for autonomous vehicle applications. Through its comprehensive 24-state mathematical foundation, dual-architecture design, and robust fault tolerance mechanisms, the system provides the reliable navigation solution essential for safe autonomous operations.

The integration of symbolic mathematics for code generation ensures mathematical correctness while achieving the computational efficiency required for real-time embedded systems. The multi-core redundancy architecture provides fail-safe operation through intelligent lane switching and continuous health monitoring.

This architectural documentation serves as the foundation for understanding, maintaining, and extending the NavEKF3 system to meet evolving requirements in autonomous vehicle navigation and control.

---

**References:**
- Source: `libraries/AP_NavEKF3/AP_NavEKF3_core.h` - Core class definitions and state vector structure
- Source: `libraries/AP_NavEKF3/AP_NavEKF3_core.cpp` - Implementation of core EKF algorithms
- Source: `libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp` - Control logic and mode management
- Source: `libraries/AP_NavEKF3/derivation/generate_1.py` - SymPy symbolic computation framework
- Source: `libraries/AP_NavEKF3/derivation/generate_2.py` - Mathematical derivation automation
- External Reference: [PX4 ECL EKF Derivation](https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m) - Original mathematical foundation