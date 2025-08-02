# AP_Motors Testing Procedures

This document provides comprehensive testing procedures for the AP_Motors library, covering motor test procedures, validation frameworks, regression testing for helicopter configurations, performance benchmarking, and integration with the existing test suites.

## Overview

The AP_Motors library implements a multi-layered testing architecture designed to validate motor mixing algorithms, control authority calculations, and failsafe behavior across all supported vehicle configurations. The testing framework combines C++ unit tests, Python regression testing, shell automation scripts, and ground control station integration.

## Table of Contents

1. [Testing Architecture](#testing-architecture)
2. [Unit Testing Framework](#unit-testing-framework)
3. [Motor Order Testing](#motor-order-testing)
4. [Stability and Mixing Algorithm Validation](#stability-and-mixing-algorithm-validation)
5. [Helicopter Configuration Testing](#helicopter-configuration-testing)
6. [Performance Benchmarking](#performance-benchmarking)
7. [Regression Testing](#regression-testing)
8. [Ground Station Integration Testing](#ground-station-integration-testing)
9. [Automated Test Suites](#automated-test-suites)
10. [Test Data Analysis](#test-data-analysis)
11. [Troubleshooting](#troubleshooting)

## Testing Architecture

The AP_Motors testing framework consists of four primary components:

```mermaid
graph TB
    subgraph "Testing Framework Architecture"
        A[C++ Test Harness<br/>AP_Motors_test.cpp]
        B[Python Regression<br/>run_heli_comparison.py]
        C[Shell Automation<br/>MotorTestSweep.sh]
        D[Unit Tests<br/>expo_inverse_test.cpp]
    end
    
    subgraph "Test Targets"
        E[Motor Mixing Algorithms]
        F[Control Authority Limits]
        G[Helicopter Configurations]
        H[Throttle Linearization]
    end
    
    A --> E
    A --> F
    B --> G
    C --> E
    D --> H
```

### Core Testing Components

| Component | Purpose | Vehicle Types | Output Format |
|-----------|---------|---------------|---------------|
| **AP_Motors_test** | Primary test harness for motor order and stability testing | All (Multicopter, Helicopter, Tri) | CSV, JSON, Console |
| **expo_inverse_test** | Validates throttle linearization mathematical functions | All | Console output |
| **run_heli_comparison** | Regression testing for helicopter configurations | Helicopter variants | CSV comparison |
| **MotorTestSweep** | Automated parameter sweep testing | Configurable | Multiple CSV files |

## Unit Testing Framework

### Prerequisites

Before running any tests, ensure your development environment is properly configured:

```bash
# Build system configuration
./waf configure --board linux

# Build all motor test examples
./waf build --targets examples/AP_Motors_test,examples/expo_inverse_test
```

### Test Environment Setup

The testing framework requires the following dependencies:
- **AP_HAL**: Hardware abstraction layer for cross-platform compatibility
- **AP_BattMonitor**: Battery monitoring simulation for realistic testing
- **SRV_Channels**: Servo/motor output simulation
- **AP_ESC_Telem**: Electronic speed controller telemetry (optional)

## Motor Order Testing

### Overview

Motor order testing validates the correct assignment and sequencing of motor outputs for each vehicle configuration. This test physically spins motors in sequence to verify wiring and configuration.

### Safety Warning

⚠️ **CRITICAL SAFETY NOTICE** ⚠️
Motor order testing will physically spin motors. Ensure:
- All propellers are removed before testing
- Motors are securely mounted
- No personnel or objects are near rotating components
- Emergency stop procedures are in place

### Running Motor Order Tests

#### Interactive Mode

```bash
# Navigate to build output directory
cd build/linux/examples/

# Run interactive motor order test
./AP_Motors_test
# When prompted, press 't' to run motor order test
```

#### Command Line Mode

```bash
# Basic motor order test for default quad configuration
./AP_Motors_test t

# Test specific frame configurations
./AP_Motors_test t frame_class=1  # Quad
./AP_Motors_test t frame_class=2  # Hexa
./AP_Motors_test t frame_class=3  # Octa
./AP_Motors_test t frame_class=13 # Single Helicopter
./AP_Motors_test t frame_class=14 # Dual Helicopter
```

#### Helicopter-Specific Parameters

For helicopter testing, additional parameters control swash plate and tail rotor configuration:

```bash
# Single helicopter with different swash types
./AP_Motors_test t frame_class=13 swash=0    # H1 swash
./AP_Motors_test t frame_class=13 swash=1    # H2 swash
./AP_Motors_test t frame_class=13 swash=3    # H3 swash
./AP_Motors_test t frame_class=13 swash=4    # H4 swash

# Helicopter with specific tail configuration
./AP_Motors_test t frame_class=13 tail_type=0  # Servo only
./AP_Motors_test t frame_class=13 tail_type=1  # Servo + RSC
./AP_Motors_test t frame_class=13 tail_type=2  # Direct Drive VarPitch
./AP_Motors_test t frame_class=13 tail_type=3  # Direct Drive FixedPitch
./AP_Motors_test t frame_class=13 tail_type=4  # DDFP + Torque RSC

# Dual helicopter configuration
./AP_Motors_test t frame_class=14 dual_mode=0  # Longitudinal
./AP_Motors_test t frame_class=14 dual_mode=1  # Transverse
```

### Expected Motor Order Test Output

```
testing motor order
Motor 1
Motor 2
Motor 3
Motor 4
finished test.
```

Each motor will spin briefly (300ms at 1150 PWM) followed by a 2-second pause. This sequence validates:
- Correct motor assignment to output channels
- Proper PWM signal generation
- Motor response to control commands

## Stability and Mixing Algorithm Validation

### Overview

Stability testing validates motor mixing algorithms across the complete flight envelope by testing all combinations of roll, pitch, yaw, and throttle inputs. This comprehensive test generates detailed performance data for analysis.

### Running Stability Tests

#### Basic Stability Test

```bash
# Run stability test with default parameters
./AP_Motors_test s

# Test with custom parameters
./AP_Motors_test s frame_class=1 yaw_headroom=200 throttle_avg_max=0.5
```

#### Advanced Configuration Testing

```bash
# Test with thrust boost enabled
./AP_Motors_test s frame_class=1 thrust_boost=1

# Test helicopter autorotation mode
./AP_Motors_test s frame_class=13 autorotation=1

# Test with collective-to-yaw coupling
./AP_Motors_test s frame_class=13 COL2YAW=1.5
```

### Stability Test Output Format

The stability test generates CSV output with the following columns:

| Column | Description | Range | Units |
|--------|-------------|-------|--------|
| Roll | Roll input | -1.0 to 1.0 | Normalized |
| Pitch | Pitch input | -1.0 to 1.0 | Normalized |
| Yaw | Yaw input | -1.0 to 1.0 | Normalized |
| Thr | Throttle input | 0.0 to 1.0 | Normalized |
| Mot1-N | Motor PWM output | 1000-2000 | Microseconds |
| Mot1-N_norm | Normalized thrust | 0.0-1.0 | Normalized |
| LimR | Roll limiting active | 0/1 | Boolean |
| LimP | Pitch limiting active | 0/1 | Boolean |
| LimY | Yaw limiting active | 0/1 | Boolean |
| LimThD | Throttle lower limit | 0/1 | Boolean |
| LimThU | Throttle upper limit | 0/1 | Boolean |

### Interpreting Stability Test Results

#### Successful Test Indicators
- **No NaN values**: All motor outputs should be finite numbers
- **Proper PWM range**: Motor outputs between 1000-2000 μs
- **Consistent limiting**: Limit flags should activate predictably at input extremes
- **Symmetric response**: Roll/pitch responses should be symmetric for symmetric frames

#### Warning Signs
- **Extreme PWM values**: Outputs consistently at 1000 or 2000 μs limits
- **Unexpected limiting**: Limit flags active with moderate inputs
- **Asymmetric response**: Unequal motor outputs for symmetric inputs
- **Discontinuous behavior**: Sudden jumps in motor outputs

## Helicopter Configuration Testing

### Helicopter Test Procedures

Helicopter configurations require specialized testing due to complex swash plate mechanics, collective pitch control, and tail rotor interactions.

#### Single Helicopter Testing

```bash
# Test all swash plate configurations
for swash in 0 1 2 3 4; do
    echo "Testing H${swash} swash configuration"
    ./AP_Motors_test s frame_class=13 swash=${swash} > heli_single_h${swash}.csv
done

# Test tail rotor configurations
for tail in 0 1 2 3 4; do
    echo "Testing tail type ${tail}"
    ./AP_Motors_test s frame_class=13 tail_type=${tail} > heli_tail_${tail}.csv
done
```

#### Dual Helicopter Testing

```bash
# Test longitudinal dual helicopter
./AP_Motors_test s frame_class=14 dual_mode=0 > heli_dual_longitudinal.csv

# Test transverse dual helicopter
./AP_Motors_test s frame_class=14 dual_mode=1 > heli_dual_transverse.csv
```

#### Helicopter-Specific Validation

1. **Swash Plate Response**: Verify collective, cyclic pitch, and cyclic roll outputs
2. **Tail Rotor Authority**: Confirm yaw control across throttle range
3. **Autorotation Mode**: Test motor outputs with collective in autorotation
4. **RSC (Rotor Speed Control)**: Validate main rotor speed control outputs

### Critical Helicopter Test Points

| Test Condition | Expected Behavior | Validation Criteria |
|----------------|------------------|-------------------|
| **Zero Collective** | Minimal main rotor thrust | Collective servo at minimum |
| **Full Collective** | Maximum main rotor thrust | Collective servo at maximum |
| **Forward Cyclic** | Pitch-forward swash tilt | Aft servo decreased, forward increased |
| **Right Cyclic** | Roll-right swash tilt | Left servo decreased, right increased |
| **Anti-Torque Yaw** | Tail rotor compensates main rotor torque | Tail servo deflection proportional to collective |

## Performance Benchmarking

### Benchmark Test Procedures

Performance benchmarking validates computational efficiency and response times of motor mixing algorithms under various load conditions.

#### Timing Benchmarks

```bash
# Create timing benchmark script
cat > benchmark_timing.sh << 'EOF'
#!/bin/bash
echo "Starting AP_Motors Performance Benchmark"
echo "Testing computational performance across frame types"

FRAME_TYPES=(1 2 3 13 14 15)  # Quad, Hexa, Octa, Single Heli, Dual Heli, Quad Heli

for frame in "${FRAME_TYPES[@]}"; do
    echo "Benchmarking frame_class=${frame}"
    time ./AP_Motors_test s frame_class=${frame} > /dev/null
done
EOF

chmod +x benchmark_timing.sh
./benchmark_timing.sh
```

#### Memory Usage Analysis

```bash
# Run with memory profiling (Linux only)
valgrind --tool=massif ./AP_Motors_test s frame_class=1 > /dev/null

# Analyze memory usage
ms_print massif.out.* | head -50
```

#### Load Testing

```bash
# Test with maximum configuration complexity
./AP_Motors_test s frame_class=3 throttle_avg_max=1.0 yaw_headroom=500 thrust_boost=1
```

### Performance Metrics

| Metric | Target Value | Test Method | Acceptance Criteria |
|--------|-------------|-------------|-------------------|
| **Update Rate** | 400Hz minimum | Timing analysis | <2.5ms execution time |
| **Memory Usage** | <10KB heap | Valgrind analysis | No memory leaks |
| **CPU Load** | <80% utilization | System monitoring | Consistent timing |
| **Response Time** | <1ms latency | Real-time profiling | Deterministic behavior |

## Regression Testing

### Automated Regression Testing

The `run_heli_comparison.py` script provides automated regression testing for helicopter configurations, ensuring code changes don't break existing functionality.

#### Running Regression Tests

```bash
# Navigate to test directory
cd libraries/AP_Motors/examples/AP_Motors_test/

# Run regression test for all helicopter configurations
python3 run_heli_comparison.py

# Run with plotting enabled (requires matplotlib)
python3 run_heli_comparison.py --plot

# Test specific configurations
python3 run_heli_comparison.py --frames Single_Heli
python3 run_heli_comparison.py --frames Dual_Heli
python3 run_heli_comparison.py --frames Heli_Quad
```

#### Regression Test Workflow

1. **Baseline Generation**: Creates reference data from current code
2. **Git Checkout**: Temporarily reverts to specified commit
3. **Comparison Run**: Generates comparison data from previous version
4. **Delta Analysis**: Computes differences between versions
5. **Report Generation**: Outputs maximum deviations and creates plots

#### Interpreting Regression Results

```
Testing Single_Heli
Max Input Delta: 0.000000
Max Output Delta: 0.000000
Max Limit Flag Delta: 0.000000
Testing Dual_Heli
Max Input Delta: 0.000000
Max Output Delta: 0.000000
Max Limit Flag Delta: 0.000000
```

**Successful Regression Test**: All delta values should be 0.000000
**Failed Regression Test**: Non-zero deltas indicate behavior changes

#### Regression Test Configuration

```python
# Customize test parameters in run_heli_comparison.py
FRAME_CONFIGS = {
    'Single_Heli': 'frame_class=13',
    'Dual_Heli': 'frame_class=14',
    'Heli_Quad': 'frame_class=15'
}

# Add custom test configurations
CUSTOM_CONFIGS = {
    'Single_H1': 'frame_class=13 swash=0',
    'Single_H3': 'frame_class=13 swash=3',
    'Dual_Longitudinal': 'frame_class=14 dual_mode=0'
}
```

## Ground Station Integration Testing

### Motor Test Feature Usage

The AP_Motors library integrates with ground control stations to provide safe motor testing capabilities during vehicle setup and maintenance.

#### Mission Planner Motor Test

1. **Connect Vehicle**: Establish MAVLink connection to flight controller
2. **Navigate to Motor Test**: Initial Setup → Mandatory Hardware → Motor Test
3. **Safety Checks**: Ensure propellers removed and motors secured
4. **Individual Motor Test**: Select motor number and test duration
5. **Sequence Test**: Run automatic motor order test
6. **Throttle Test**: Test motors at various throttle levels

#### QGroundControl Motor Test

1. **Vehicle Setup**: Navigate to Vehicle Setup → Motors
2. **Safety Confirmation**: Acknowledge safety warnings
3. **Motor Identification**: Test individual motors to verify order
4. **Direction Verification**: Confirm motor rotation directions

#### Motor Test Safety Protocols

**Pre-Test Checklist**:
- [ ] All propellers removed
- [ ] Motors securely mounted
- [ ] Battery voltage adequate (>11.0V)
- [ ] No personnel near vehicle
- [ ] Emergency stop accessible

**During Test**:
- [ ] Monitor motor temperature
- [ ] Listen for unusual sounds
- [ ] Verify correct motor spinning
- [ ] Stop immediately if problems detected

**Post-Test**:
- [ ] Record motor order if different from expected
- [ ] Update parameter configuration if needed
- [ ] Document any anomalies

### Parameter Validation Testing

#### Critical Motor Parameters

| Parameter | Valid Range | Test Method | Validation Criteria |
|-----------|-------------|-------------|-------------------|
| **MOT_SPIN_MIN** | 0.0-0.3 | Ground test | Minimum reliable motor spin |
| **MOT_SPIN_MAX** | 0.7-1.0 | Bench test | Maximum motor output |
| **MOT_BAT_VOLT_MAX** | 18.0-60.0 | Battery test | Voltage compensation accuracy |
| **MOT_THST_EXPO** | -0.8 to 0.8 | Flight test | Throttle linearity |

#### Parameter Testing Procedures

```bash
# Test motor parameter ranges
./AP_Motors_test s frame_class=1 > baseline.csv

# Test with minimum spin
./AP_Motors_test s frame_class=1 MOT_SPIN_MIN=0.1 > spin_min_test.csv

# Test with maximum spin
./AP_Motors_test s frame_class=1 MOT_SPIN_MAX=0.9 > spin_max_test.csv

# Compare results
diff baseline.csv spin_min_test.csv | head -20
```

## Automated Test Suites

### MotorTestSweep.sh

The `MotorTestSweep.sh` script provides automated parameter sweep testing across multiple vehicle configurations and parameter combinations.

#### Running Parameter Sweeps

```bash
# Navigate to test directory
cd libraries/AP_Motors/examples/AP_Motors_test/

# Make script executable
chmod +x MotorTestSweep.sh

# Run parameter sweep
./MotorTestSweep.sh
```

#### Customizing Parameter Sweeps

Edit `MotorTestSweep.sh` to modify test parameters:

```bash
# Frame classes to test
FRAME_CLASS=(1 2 3)  # Quad, Hexa, Octa

# Yaw headroom values (centidegrees)
YAW_HEADROOM=(0 100 200 300 400 500)

# Throttle average maximum values
THR_AVERAGE_MAX=(0.5 0.6 0.7 0.8 0.9)

# Thrust boost modes
THRUST_BOOST=(0 1)
```

#### Sweep Test Output Analysis

Parameter sweep tests generate multiple CSV files in the `MotorTestSweep/` directory:

```
MotorTestSweep/
├── motors_FC_1_YAW_0_THR_0.5_BOOST_0.csv
├── motors_FC_1_YAW_0_THR_0.5_BOOST_1.csv
├── motors_FC_1_YAW_100_THR_0.5_BOOST_0.csv
└── ...
```

#### Batch Analysis Script

```python
#!/usr/bin/env python3
"""
Analyze parameter sweep results
"""

import os
import pandas as pd
import matplotlib.pyplot as plt

def analyze_sweep_results():
    results_dir = "MotorTestSweep"
    
    for filename in os.listdir(results_dir):
        if filename.endswith('.csv'):
            filepath = os.path.join(results_dir, filename)
            df = pd.read_csv(filepath)
            
            # Extract parameters from filename
            parts = filename.replace('.csv', '').split('_')
            frame_class = parts[2]
            yaw_headroom = parts[4]
            thr_avg_max = parts[6]
            thrust_boost = parts[8]
            
            # Analyze limiting behavior
            limit_percentage = df[['LimR', 'LimP', 'LimY', 'LimThD', 'LimThU']].mean()
            
            print(f"Frame: {frame_class}, Yaw: {yaw_headroom}, Thr: {thr_avg_max}, Boost: {thrust_boost}")
            print(f"Limiting percentages: {limit_percentage.to_dict()}")
            print()

if __name__ == "__main__":
    analyze_sweep_results()
```

### Continuous Integration Testing

#### GitHub Actions Integration

Create `.github/workflows/motor_tests.yml`:

```yaml
name: Motor Tests

on:
  push:
    paths:
      - 'libraries/AP_Motors/**'
  pull_request:
    paths:
      - 'libraries/AP_Motors/**'

jobs:
  motor-tests:
    runs-on: ubuntu-latest
    
    steps:
    - uses: actions/checkout@v3
    
    - name: Install dependencies
      run: |
        sudo apt-get update
        sudo apt-get install build-essential python3-matplotlib
    
    - name: Configure build
      run: ./waf configure --board linux
    
    - name: Build motor tests
      run: ./waf build --targets examples/AP_Motors_test,examples/expo_inverse_test
    
    - name: Run expo inverse test
      run: ./build/linux/examples/expo_inverse_test
    
    - name: Run stability test
      run: timeout 300 ./build/linux/examples/AP_Motors_test s frame_class=1
    
    - name: Run regression tests
      run: |
        cd libraries/AP_Motors/examples/AP_Motors_test/
        python3 run_heli_comparison.py
```

## Test Data Analysis

### Output Data Formats

#### CSV Format Specification

The stability test generates CSV data with the following structure:

```csv
Roll,Pitch,Yaw,Thr,Mot1,Mot2,Mot3,Mot4,Mot1_norm,Mot2_norm,Mot3_norm,Mot4_norm,LimR,LimP,LimY,LimThD,LimThU
-1.00,-1.00,-1.00,0.00,1000,1000,1000,1000,0.0000,0.0000,0.0000,0.0000,0,0,0,1,0
-1.00,-1.00,-1.00,0.10,1049,1049,1049,1049,0.0490,0.0490,0.0490,0.0490,0,0,0,0,0
```

#### JSON Format Specification

The print layout mode generates JSON data describing motor configurations:

```json
{
  "Version": "AP_Motors library test ver 1.2",
  "layouts": [
    {
      "Class": 1,
      "ClassName": "QUAD",
      "Type": 0,
      "TypeName": "PLUS",
      "motors": [
        {
          "Number": 1,
          "TestOrder": 1,
          "Rotation": "CCW",
          "Roll": 0.0000,
          "Pitch": 1.0000
        }
      ]
    }
  ]
}
```

### Data Analysis Tools

#### Python Analysis Framework

```python
#!/usr/bin/env python3
"""
AP_Motors test data analysis framework
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

class MotorTestAnalyzer:
    def __init__(self, csv_file):
        self.data = pd.read_csv(csv_file)
        self.motor_columns = [col for col in self.data.columns if col.startswith('Mot') and not col.endswith('_norm')]
        self.limit_columns = ['LimR', 'LimP', 'LimY', 'LimThD', 'LimThU']
    
    def analyze_motor_mixing(self):
        """Analyze motor mixing effectiveness"""
        results = {}
        
        # Calculate motor output ranges
        for motor in self.motor_columns:
            results[f'{motor}_range'] = self.data[motor].max() - self.data[motor].min()
        
        # Calculate limiting frequency
        for limit in self.limit_columns:
            results[f'{limit}_frequency'] = self.data[limit].mean()
        
        return results
    
    def plot_control_authority(self):
        """Plot control authority analysis"""
        fig, axes = plt.subplots(2, 2, figsize=(12, 10))
        
        # Roll authority
        roll_data = self.data.groupby('Roll')[self.motor_columns].mean()
        axes[0,0].plot(roll_data.index, roll_data.values)
        axes[0,0].set_title('Roll Control Authority')
        axes[0,0].set_xlabel('Roll Input')
        axes[0,0].set_ylabel('Motor PWM')
        
        # Pitch authority
        pitch_data = self.data.groupby('Pitch')[self.motor_columns].mean()
        axes[0,1].plot(pitch_data.index, pitch_data.values)
        axes[0,1].set_title('Pitch Control Authority')
        axes[0,1].set_xlabel('Pitch Input')
        axes[0,1].set_ylabel('Motor PWM')
        
        # Yaw authority
        yaw_data = self.data.groupby('Yaw')[self.motor_columns].mean()
        axes[1,0].plot(yaw_data.index, yaw_data.values)
        axes[1,0].set_title('Yaw Control Authority')
        axes[1,0].set_xlabel('Yaw Input')
        axes[1,0].set_ylabel('Motor PWM')
        
        # Throttle response
        throttle_data = self.data.groupby('Thr')[self.motor_columns].mean()
        axes[1,1].plot(throttle_data.index, throttle_data.values)
        axes[1,1].set_title('Throttle Response')
        axes[1,1].set_xlabel('Throttle Input')
        axes[1,1].set_ylabel('Motor PWM')
        
        plt.tight_layout()
        plt.show()
    
    def detect_anomalies(self):
        """Detect potential issues in motor mixing"""
        anomalies = []
        
        # Check for extreme PWM values
        for motor in self.motor_columns:
            if self.data[motor].min() <= 1000:
                anomalies.append(f"{motor}: PWM at minimum limit")
            if self.data[motor].max() >= 2000:
                anomalies.append(f"{motor}: PWM at maximum limit")
        
        # Check for excessive limiting
        for limit in self.limit_columns:
            limit_freq = self.data[limit].mean()
            if limit_freq > 0.1:  # More than 10% limiting
                anomalies.append(f"{limit}: Excessive limiting ({limit_freq:.1%})")
        
        return anomalies

# Usage example
if __name__ == "__main__":
    analyzer = MotorTestAnalyzer("stability_test_results.csv")
    
    # Analyze mixing effectiveness
    mixing_results = analyzer.analyze_motor_mixing()
    print("Motor Mixing Analysis:")
    for key, value in mixing_results.items():
        print(f"  {key}: {value:.4f}")
    
    # Detect anomalies
    anomalies = analyzer.detect_anomalies()
    if anomalies:
        print("\nPotential Issues Detected:")
        for anomaly in anomalies:
            print(f"  - {anomaly}")
    else:
        print("\nNo anomalies detected.")
    
    # Generate plots
    analyzer.plot_control_authority()
```

### Statistical Analysis

#### Control Authority Metrics

```python
def calculate_control_authority(data):
    """Calculate control authority metrics"""
    metrics = {}
    
    # Roll authority (motor differential for roll input)
    roll_authority = data.groupby('Roll')['Mot1'].mean() - data.groupby('Roll')['Mot3'].mean()
    metrics['roll_authority_range'] = roll_authority.max() - roll_authority.min()
    
    # Pitch authority (motor differential for pitch input)
    pitch_authority = data.groupby('Pitch')['Mot2'].mean() - data.groupby('Pitch')['Mot4'].mean()
    metrics['pitch_authority_range'] = pitch_authority.max() - pitch_authority.min()
    
    # Yaw authority (CW vs CCW motor groups)
    cw_motors = data[['Mot1', 'Mot3']].mean(axis=1)
    ccw_motors = data[['Mot2', 'Mot4']].mean(axis=1)
    yaw_data = data.groupby('Yaw').apply(lambda x: (x['Mot2'].mean() + x['Mot4'].mean()) - (x['Mot1'].mean() + x['Mot3'].mean()))
    metrics['yaw_authority_range'] = yaw_data.max() - yaw_data.min()
    
    return metrics
```

## Troubleshooting

### Common Test Failures

#### Build Failures

**Symptoms**: waf build fails with compilation errors
**Solutions**:
1. Verify all dependencies installed: `sudo apt-get install build-essential`
2. Clean build directory: `./waf clean`
3. Reconfigure: `./waf configure --board linux`
4. Check compiler version compatibility

#### Test Execution Failures

**Symptoms**: Test programs crash or produce invalid output
**Solutions**:
1. Verify board configuration matches execution environment
2. Check for missing hardware abstraction layer components
3. Ensure adequate system resources (memory, disk space)
4. Run with debugging enabled: `gdb ./AP_Motors_test`

#### Regression Test Failures

**Symptoms**: `run_heli_comparison.py` reports non-zero deltas
**Solutions**:
1. Verify git repository is clean: `git status`
2. Check for uncommitted parameter changes
3. Confirm baseline commit is accessible
4. Review code changes for intentional behavior modifications

### Test Data Issues

#### Invalid Output Data

**Symptoms**: NaN values, extreme PWM values, or inconsistent results
**Causes and Solutions**:

| Issue | Cause | Solution |
|-------|-------|----------|
| NaN motor outputs | Division by zero in mixing | Check motor matrix configuration |
| PWM values = 1000 | Motor disabled or failed init | Verify motor configuration parameters |
| PWM values = 2000 | Saturation or limiting active | Reduce input demands or increase headroom |
| Asymmetric response | Incorrect motor factors | Validate frame configuration |

#### Performance Issues

**Symptoms**: Tests run slowly or timeout
**Solutions**:
1. Reduce test complexity: Limit input ranges in stability test
2. Optimize build: Use release configuration with optimizations
3. Check system load: Close unnecessary applications
4. Increase timeout values in scripts

### Debug Procedures

#### Detailed Logging

```bash
# Enable verbose output
export AP_HAL_DEBUG=1

# Run test with detailed logging
./AP_Motors_test s frame_class=1 2>&1 | tee debug_log.txt

# Analyze log for errors
grep -i error debug_log.txt
grep -i warning debug_log.txt
```

#### Memory Debugging

```bash
# Run with memory leak detection
valgrind --leak-check=full ./AP_Motors_test s frame_class=1

# Run with heap profiling
valgrind --tool=massif ./AP_Motors_test s frame_class=1
```

#### Parameter Debugging

```bash
# Test with minimal parameters
./AP_Motors_test s frame_class=1 yaw_headroom=0 throttle_avg_max=0.5

# Test individual parameters
./AP_Motors_test s frame_class=1 yaw_headroom=100
./AP_Motors_test s frame_class=1 throttle_avg_max=0.7
```

### Contact and Support

For additional support with motor testing procedures:

1. **ArduPilot Discord**: Discuss testing issues in the #development channel
2. **ArduPilot Forum**: Post detailed questions with test logs and configuration
3. **GitHub Issues**: Report bugs in the ArduPilot repository with reproduction steps
4. **Developer Documentation**: Consult the ArduPilot developer documentation for advanced topics

---

## Appendix A: Test Configuration Reference

### Frame Class Constants

| Value | Frame Class | Description |
|-------|-------------|-------------|
| 0 | MOTOR_FRAME_UNDEFINED | Undefined configuration |
| 1 | MOTOR_FRAME_QUAD | Quadcopter |
| 2 | MOTOR_FRAME_HEXA | Hexacopter |
| 3 | MOTOR_FRAME_OCTA | Octocopter |
| 4 | MOTOR_FRAME_OCTAQUAD | OctoQuad |
| 5 | MOTOR_FRAME_Y6 | Y6 configuration |
| 6 | MOTOR_FRAME_Y4 | Y4 configuration |
| 7 | MOTOR_FRAME_SINGLE | Single rotor |
| 8 | MOTOR_FRAME_TWIN | Twin rotor |
| 9 | MOTOR_FRAME_TRI | Tricopter |
| 10 | MOTOR_FRAME_TAILSITTER | Tailsitter VTOL |
| 11 | MOTOR_FRAME_BICOPTER | Bicopter |
| 12 | MOTOR_FRAME_COAX | Coaxial |
| 13 | MOTOR_FRAME_HELI | Single helicopter |
| 14 | MOTOR_FRAME_HELI_DUAL | Dual helicopter |
| 15 | MOTOR_FRAME_HELI_QUAD | Quadcopter helicopter |
| 16 | MOTOR_FRAME_DECA | Decacopter |
| 17 | MOTOR_FRAME_SCRIPTING_MATRIX | Scripting matrix |
| 18 | MOTOR_FRAME_6DOF_SCRIPTING | 6DOF scripting |

### Helicopter Swash Types

| Value | Swash Type | Description |
|-------|------------|-------------|
| 0 | SWASH_TYPE_H1 | H1 swash plate (1 servo) |
| 1 | SWASH_TYPE_H2_GENERIC | H2 generic swash plate |
| 2 | SWASH_TYPE_H2_FLYBAR | H2 flybar swash plate |
| 3 | SWASH_TYPE_H3_GENERIC | H3 generic swash plate (3 servo) |
| 4 | SWASH_TYPE_H4_GENERIC | H4 generic swash plate (4 servo) |

### Helicopter Tail Types

| Value | Tail Type | Description |
|-------|-----------|-------------|
| 0 | TAIL_TYPE_SERVO_ONLY | Servo only tail |
| 1 | TAIL_TYPE_SERVO_EXTGYRO | Servo with external gyro |
| 2 | TAIL_TYPE_DDFP_MAINCOL | Direct drive fixed pitch |
| 3 | TAIL_TYPE_DDFP_RPMSCALE | Direct drive fixed pitch with RPM scaling |
| 4 | TAIL_TYPE_DDFP_TORQUE_RSC | Direct drive with torque RSC |
| 5 | TAIL_TYPE_DDVP_COL_PWM | Direct drive variable pitch |

## Appendix B: Sample Test Scripts

### Complete Parameter Sweep Script

```bash
#!/bin/bash
# comprehensive_motor_test.sh - Complete parameter sweep testing

# Configuration
OUTPUT_DIR="comprehensive_test_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUTPUT_DIR"

# Frame configurations to test
declare -A FRAMES=(
    ["Quad"]="frame_class=1"
    ["Hexa"]="frame_class=2"
    ["Octa"]="frame_class=3"
    ["SingleHeli"]="frame_class=13"
    ["DualHeli"]="frame_class=14"
)

# Test parameters
YAW_HEADROOM=(0 100 200 300 400 500)
THR_AVG_MAX=(0.4 0.5 0.6 0.7 0.8 0.9)
THRUST_BOOST=(0 1)

echo "Starting comprehensive motor testing"
echo "Output directory: $OUTPUT_DIR"

# Build tests
echo "Building motor tests..."
./waf configure --board linux
./waf build --targets examples/AP_Motors_test

# Run tests for each configuration
for frame_name in "${!FRAMES[@]}"; do
    frame_config="${FRAMES[$frame_name]}"
    echo "Testing frame: $frame_name"
    
    for yaw in "${YAW_HEADROOM[@]}"; do
        for thr in "${THR_AVG_MAX[@]}"; do
            for boost in "${THRUST_BOOST[@]}"; do
                output_file="$OUTPUT_DIR/${frame_name}_yaw${yaw}_thr${thr}_boost${boost}.csv"
                echo "  Testing: yaw=$yaw, thr=$thr, boost=$boost"
                
                timeout 300 ./build/linux/examples/AP_Motors_test s \
                    $frame_config \
                    yaw_headroom=$yaw \
                    throttle_avg_max=$thr \
                    thrust_boost=$boost \
                    > "$output_file" 2>&1
                
                if [ $? -eq 124 ]; then
                    echo "    WARNING: Test timed out"
                fi
            done
        done
    done
done

echo "Testing complete. Results in: $OUTPUT_DIR"

# Generate summary report
python3 << EOF
import os
import pandas as pd

def analyze_results(results_dir):
    summary = []
    
    for filename in os.listdir(results_dir):
        if filename.endswith('.csv'):
            try:
                df = pd.read_csv(os.path.join(results_dir, filename))
                
                # Extract configuration from filename
                parts = filename.replace('.csv', '').split('_')
                config = {
                    'frame': parts[0],
                    'yaw_headroom': parts[1].replace('yaw', ''),
                    'throttle_avg_max': parts[2].replace('thr', ''),
                    'thrust_boost': parts[3].replace('boost', '')
                }
                
                # Calculate statistics
                stats = {
                    'total_tests': len(df),
                    'roll_limiting': df['LimR'].mean(),
                    'pitch_limiting': df['LimP'].mean(),
                    'yaw_limiting': df['LimY'].mean(),
                    'throttle_lower_limiting': df['LimThD'].mean(),
                    'throttle_upper_limiting': df['LimThU'].mean(),
                    'max_motor_pwm': max([df[col].max() for col in df.columns if col.startswith('Mot') and not col.endswith('_norm')]),
                    'min_motor_pwm': min([df[col].min() for col in df.columns if col.startswith('Mot') and not col.endswith('_norm')])
                }
                
                summary.append({**config, **stats})
                
            except Exception as e:
                print(f"Error processing {filename}: {e}")
    
    return pd.DataFrame(summary)

# Analyze results
summary_df = analyze_results('$OUTPUT_DIR')
summary_df.to_csv('$OUTPUT_DIR/test_summary.csv', index=False)

print("Test Summary:")
print(summary_df.to_string(index=False))

# Identify problematic configurations
problems = summary_df[
    (summary_df['max_motor_pwm'] >= 2000) |
    (summary_df['min_motor_pwm'] <= 1000) |
    (summary_df['roll_limiting'] > 0.1) |
    (summary_df['pitch_limiting'] > 0.1) |
    (summary_df['yaw_limiting'] > 0.1)
]

if not problems.empty:
    print("\nProblematic configurations found:")
    print(problems[['frame', 'yaw_headroom', 'throttle_avg_max', 'thrust_boost']].to_string(index=False))
else:
    print("\nNo problematic configurations detected.")
EOF
```

This comprehensive testing documentation provides complete procedures for validating the AP_Motors library across all supported vehicle configurations, ensuring reliable motor mixing algorithms and safe vehicle operation.