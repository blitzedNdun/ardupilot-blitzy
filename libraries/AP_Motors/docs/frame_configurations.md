# ArduPilot Frame Configurations Guide

This comprehensive guide documents all supported multirotor frame configurations in ArduPilot, including motor layouts, numbering schemes, mixing coefficients, and setup procedures.

## Table of Contents

1. [Overview](#overview)
2. [Frame Configuration System](#frame-configuration-system)
3. [Motor Numbering and Testing Order](#motor-numbering-and-testing-order)
4. [Quadcopter Configurations](#quadcopter-configurations)
5. [Hexacopter Configurations](#hexacopter-configurations)
6. [Octacopter Configurations](#octacopter-configurations)
7. [Y6 Configurations](#y6-configurations)
8. [OctaQuad Configurations](#octaquad-configurations)
9. [Decacopter Configurations](#decacopter-configurations)
10. [DodecaHexa Configurations](#dodecahexa-configurations)
11. [Configuration Parameters](#configuration-parameters)
12. [Setup Procedures](#setup-procedures)
13. [Troubleshooting](#troubleshooting)

## Overview

ArduPilot supports a wide variety of multirotor frame configurations through the AP_Motors matrix system. Each configuration defines:

- **Motor Positions**: Angular positions of motors around the vehicle center
- **Rotation Directions**: Clockwise (CW) or Counter-Clockwise (CCW) propeller rotation
- **Mixing Coefficients**: How each motor contributes to roll, pitch, yaw, and throttle control
- **Testing Order**: Sequence for motor testing and troubleshooting

### Key Concepts

- **Roll Factor**: Motor's contribution to roll control (-0.5 to +0.5)
- **Pitch Factor**: Motor's contribution to pitch control (-0.5 to +0.5)
- **Yaw Factor**: Motor's contribution to yaw control (-1 or +1)
- **Throttle Factor**: Motor's contribution to vertical thrust (0.0 to 1.0)

### Coordinate System

ArduPilot uses the following coordinate system:
- **Forward (Nose)**: 0 degrees
- **Right**: 90 degrees  
- **Backward**: 180 degrees
- **Left**: -90 degrees (or 270 degrees)

### Rotation Direction Convention

- **CW (Clockwise)**: Positive yaw contribution (+1)
- **CCW (Counter-Clockwise)**: Negative yaw contribution (-1)

## Frame Configuration System

### Supported Frame Classes

| Frame Class | Description | Maximum Motors | Typical Applications |
|-------------|-------------|----------------|---------------------|
| **QUAD** | Quadcopter configurations | 4 | Racing, aerial photography, general purpose |
| **HEXA** | Hexacopter configurations | 6 | Heavy lift, redundancy, commercial applications |
| **OCTA** | Octacopter configurations | 8 | Heavy lift, high redundancy, commercial |
| **Y6** | Y6 configurations (coaxial) | 6 | Compact design, high efficiency |
| **OCTAQUAD** | OctaQuad configurations | 8 | X8 coaxial, heavy lift racing |
| **DECA** | Decacopter configurations | 10 | Extreme heavy lift applications |
| **DODECAHEXA** | 12-motor configurations | 12 | Maximum redundancy, research |

### Parameter Configuration

Frame selection is controlled by two main parameters:

- **FRAME_CLASS**: Selects the basic frame geometry
- **FRAME_TYPE**: Selects the specific variant within the frame class

## Motor Numbering and Testing Order

### Motor Output Mapping

Motors are numbered starting from 0 in ArduPilot (displayed as 1-based in ground stations):

- **Motor 0** → **Servo Output 1**
- **Motor 1** → **Servo Output 2**
- **Motor 2** → **Servo Output 3**
- **Motor 3** → **Servo Output 4**
- And so on...

### Testing Order

Each motor has a designated testing order for systematic troubleshooting:

1. **Test Order 1**: First motor to test (typically front or front-right)
2. **Test Order 2**: Second motor to test  
3. **Test Order 3**: Third motor to test
4. **Test Order 4**: Fourth motor to test
5. And so on...

## Quadcopter Configurations

### QUAD PLUS Configuration

**Description**: Traditional plus configuration with motors aligned to vehicle axes.

**Motor Layout**:
```
        Motor 3 (CCW)
             ↑
             |
Motor 2 ←----+----→ Motor 4  
    (CCW)    |     (CCW)
             |
             ↓
        Motor 1 (CW)
```

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 0° | CW | 1 | 0.0 | 0.5 | 1.0 |
| 2 | Servo 2 | 90° | CCW | 2 | -0.5 | 0.0 | -1.0 |
| 3 | Servo 3 | 180° | CW | 3 | 0.0 | -0.5 | 1.0 |
| 4 | Servo 4 | -90° | CCW | 4 | 0.5 | 0.0 | -1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 1` (QUAD)
- `FRAME_TYPE = 1` (PLUS)

### QUAD X Configuration

**Description**: X configuration with motors at 45-degree angles for enhanced control authority.

**Motor Layout**:
```
Motor 2 (CW)    Motor 1 (CCW)
      ↖              ↗
        \            /
         \          /
          \        /
           \      /
            \    /
             \  /
              \/
              /\
             /  \
            /    \
           /      \
          /        \
         /          \
        /            \
      ↙              ↘
Motor 3 (CCW)    Motor 4 (CW)
```

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 45° | CCW | 1 | -0.354 | 0.354 | -1.0 |
| 2 | Servo 2 | 135° | CW | 2 | -0.354 | -0.354 | 1.0 |
| 3 | Servo 3 | -135° | CCW | 3 | 0.354 | -0.354 | -1.0 |
| 4 | Servo 4 | -45° | CW | 4 | 0.354 | 0.354 | 1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 1` (QUAD)
- `FRAME_TYPE = 0` (X)

**Advantages**:
- Enhanced roll and pitch control authority
- More balanced control response
- Better performance in windy conditions

### QUAD BetaFlight X Configuration

**Description**: BetaFlight motor ordering for X configuration, commonly used in racing drones.

**Motor Layout**:
```
Motor 3 (CW)     Motor 1 (CCW)
      ↖              ↗
        \            /
         \          /
          \        /
           \      /
            \    /
             \  /
              \/
              /\
             /  \
            /    \
           /      \
          /        \
         /          \
        /            \
      ↙              ↘
Motor 5 (CCW)    Motor 7 (CW)
```

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 45° | CCW | 1 | -0.354 | 0.354 | -1.0 |
| 2 | Servo 2 | 135° | CW | 2 | -0.354 | -0.354 | 1.0 |
| 3 | Servo 3 | -135° | CCW | 3 | 0.354 | -0.354 | -1.0 |
| 4 | Servo 4 | -45° | CW | 4 | 0.354 | 0.354 | 1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 1` (QUAD)
- `FRAME_TYPE = 12` (BF_X)

### QUAD V-Tail Configuration

**Description**: V-tail configuration where rear motors are angled for enhanced yaw control.

**Motor Layout**:
```
Motor 1      Motor 3
    \          /
     \        /
      \      /
       \    /
        \  /
         \/
        /  \
       /    \
      /      \
     /        \
Motor 4      Motor 2
   (CW)      (CCW)
```

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 60° | None | 1 | -0.433 | 0.25 | 0.0 |
| 2 | Servo 2 | -160° | CW | 3 | 0.0 | -0.5 | 1.0 |
| 3 | Servo 3 | -60° | None | 4 | 0.433 | -0.25 | 0.0 |
| 4 | Servo 4 | 160° | CCW | 2 | 0.0 | 0.5 | -1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 1` (QUAD)
- `FRAME_TYPE = 10` (VTAIL)

**Special Characteristics**:
- Front motors provide roll control only
- Rear motors provide yaw control only
- Pitch control distributed across all motors

### QUAD Y4 Configuration

**Description**: Y4 configuration with one motor in front and three in back.

**Configuration Table**:

| Motor | Output | Roll Factor | Pitch Factor | Yaw Factor | Test Order |
|-------|---------|-------------|--------------|------------|------------|
| 1 | Servo 1 | -0.5 | 0.5 | -1.0 | 1 |
| 2 | Servo 2 | 0.0 | -0.5 | 1.0 | 2 |
| 3 | Servo 3 | 0.0 | -0.5 | -1.0 | 3 |
| 4 | Servo 4 | 0.5 | 0.5 | 1.0 | 4 |

**Parameter Settings**:
- `FRAME_CLASS = 1` (QUAD)
- `FRAME_TYPE = 18` (Y4)

## Hexacopter Configurations

### HEXA PLUS Configuration

**Description**: Six motors arranged in plus configuration with 60-degree spacing.

**Motor Layout**:
```
         Motor 1 (CW)
              ↑
              |
Motor 6 ←─────┼─────→ Motor 2
  (CCW)       |      (CCW)
         ╱    |    ╲
        ╱     |     ╲
       ╱      |      ╲
Motor 5       |       Motor 3
  (CCW)       |        (CW)
              |
              ↓
         Motor 4 (CCW)
```

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 0° | CW | 1 | 0.0 | 0.5 | 1.0 |
| 2 | Servo 2 | 60° | CCW | 2 | -0.433 | 0.25 | -1.0 |
| 3 | Servo 3 | 120° | CW | 3 | -0.433 | -0.25 | 1.0 |
| 4 | Servo 4 | 180° | CCW | 4 | 0.0 | -0.5 | -1.0 |
| 5 | Servo 5 | -120° | CW | 5 | 0.433 | -0.25 | 1.0 |
| 6 | Servo 6 | -60° | CCW | 6 | 0.433 | 0.25 | -1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 2` (HEXA)
- `FRAME_TYPE = 1` (PLUS)

### HEXA X Configuration

**Description**: Six motors arranged in X configuration with enhanced control authority.

**Motor Layout**:
```
Motor 1     Motor 3
  (CCW)       (CCW)
    ↖           ↗
      \       /
       \     /
Motor 6  \ /  Motor 2
  (CW)    X    (CW)
       / \     
      /   \
    ↙       ↘
Motor 4     Motor 5
  (CW)       (CCW)
```

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 30° | CCW | 1 | -0.25 | 0.433 | -1.0 |
| 2 | Servo 2 | 90° | CW | 2 | -0.5 | 0.0 | 1.0 |
| 3 | Servo 3 | 150° | CCW | 3 | -0.25 | -0.433 | -1.0 |
| 4 | Servo 4 | -150° | CW | 4 | 0.25 | -0.433 | 1.0 |
| 5 | Servo 5 | -90° | CCW | 5 | 0.5 | 0.0 | -1.0 |
| 6 | Servo 6 | -30° | CW | 6 | 0.25 | 0.433 | 1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 2` (HEXA)
- `FRAME_TYPE = 0` (X)

**Advantages**:
- Superior stability compared to quadcopters
- Motor redundancy for safety
- Better payload capacity
- Enhanced wind resistance

## Octacopter Configurations

### OCTA PLUS Configuration

**Description**: Eight motors arranged in plus configuration with 45-degree spacing.

**Motor Layout**:
```
           Motor 1 (CW)
                ↑
        Motor 2 ╱ ╲ Motor 8
          (CCW)╱   ╲(CW)
              ╱     ╲
Motor 3 ←───╱       ╲───→ Motor 7
  (CW)   ╱           ╲     (CW)
        ╱             ╲
       ╱               ╲
Motor 4╱                 ╲Motor 6
  (CCW)                   (CCW)
       ╲                 ╱
        ╲               ╱
         ╲             ╱
          ╲___________╱
           Motor 5 (CW)
```

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 0° | CW | 1 | 0.0 | 0.5 | 1.0 |
| 2 | Servo 2 | 45° | CCW | 2 | -0.354 | 0.354 | -1.0 |
| 3 | Servo 3 | 90° | CW | 3 | -0.5 | 0.0 | 1.0 |
| 4 | Servo 4 | 135° | CCW | 4 | -0.354 | -0.354 | -1.0 |
| 5 | Servo 5 | 180° | CW | 5 | 0.0 | -0.5 | 1.0 |
| 6 | Servo 6 | -135° | CCW | 6 | 0.354 | -0.354 | -1.0 |
| 7 | Servo 7 | -90° | CW | 7 | 0.5 | 0.0 | 1.0 |
| 8 | Servo 8 | -45° | CCW | 8 | 0.354 | 0.354 | -1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 3` (OCTA)
- `FRAME_TYPE = 1` (PLUS)

### OCTA X Configuration

**Description**: Eight motors arranged in X configuration with 22.5-degree offset angles.

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 22.5° | CW | 1 | -0.191 | 0.462 | 1.0 |
| 2 | Servo 2 | 67.5° | CCW | 2 | -0.462 | 0.191 | -1.0 |
| 3 | Servo 3 | 112.5° | CW | 3 | -0.462 | -0.191 | 1.0 |
| 4 | Servo 4 | 157.5° | CCW | 4 | -0.191 | -0.462 | -1.0 |
| 5 | Servo 5 | -157.5° | CW | 5 | 0.191 | -0.462 | 1.0 |
| 6 | Servo 6 | -112.5° | CCW | 6 | 0.462 | -0.191 | -1.0 |
| 7 | Servo 7 | -67.5° | CW | 7 | 0.462 | 0.191 | 1.0 |
| 8 | Servo 8 | -22.5° | CCW | 8 | 0.191 | 0.462 | -1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 3` (OCTA)
- `FRAME_TYPE = 0` (X)

**Advantages**:
- Maximum redundancy for commercial applications
- Excellent stability and control authority
- High payload capacity
- Ability to continue flying with motor failures

## Y6 Configurations

### Y6 Standard Configuration

**Description**: Six motors arranged in Y configuration with coaxial motor pairs.

**Motor Layout**:
```
    Motor 2/1 (Bottom/Top)
         ╱ ╲
        ╱   ╲
       ╱     ╲
      ╱       ╲
     ╱         ╲
    ╱           ╲
   ╱             ╲
Motor 6/5      Motor 4/3
(Bottom/Top)   (Bottom/Top)
```

**Configuration Table**:

| Motor | Output | Roll Factor | Pitch Factor | Yaw Factor | Test Order | Position |
|-------|---------|-------------|--------------|------------|------------|----------|
| 1 | Servo 1 | -0.5 | 0.333 | 1.0 | 1 | Front Left Top |
| 2 | Servo 2 | -0.5 | 0.333 | -1.0 | 2 | Front Left Bottom |
| 3 | Servo 3 | 0.0 | -0.667 | -1.0 | 3 | Back Top |
| 4 | Servo 4 | 0.0 | -0.667 | 1.0 | 4 | Back Bottom |
| 5 | Servo 5 | 0.5 | 0.333 | 1.0 | 5 | Front Right Top |
| 6 | Servo 6 | 0.5 | 0.333 | -1.0 | 6 | Front Right Bottom |

**Parameter Settings**:
- `FRAME_CLASS = 10` (Y6)
- `FRAME_TYPE = 0` (Default)

### Y6B Configuration

**Description**: Y6 configuration with all top motors spinning clockwise and bottom motors counter-clockwise.

**Configuration Table**:

| Motor | Output | Roll Factor | Pitch Factor | Yaw Factor | Test Order | Position |
|-------|---------|-------------|--------------|------------|------------|----------|
| 1 | Servo 1 | -0.5 | 0.25 | 1.0 | 1 | Front Left Top (CW) |
| 2 | Servo 2 | -0.5 | 0.25 | -1.0 | 2 | Front Left Bottom (CCW) |
| 3 | Servo 3 | 0.0 | -0.5 | 1.0 | 3 | Back Top (CW) |
| 4 | Servo 4 | 0.0 | -0.5 | -1.0 | 4 | Back Bottom (CCW) |
| 5 | Servo 5 | 0.5 | 0.25 | 1.0 | 5 | Front Right Top (CW) |
| 6 | Servo 6 | 0.5 | 0.25 | -1.0 | 6 | Front Right Bottom (CCW) |

**Parameter Settings**:
- `FRAME_CLASS = 10` (Y6)
- `FRAME_TYPE = 14` (Y6B)

**Advantages**:
- Compact design compared to hexacopters
- Higher efficiency due to coaxial configuration
- Better yaw authority than quadcopters
- Redundancy with motor failure tolerance

## OctaQuad Configurations

### OctaQuad X Configuration

**Description**: Eight motors arranged in coaxial X configuration (X8).

**Motor Layout**:
```
Motor 2/1     Motor 4/3
(Bottom/Top)  (Bottom/Top)
      ↖           ↗
       \         /
        \       /
         \     /
          \   /
           \ /
            X
           / \
          /   \
         /     \
        /       \
       /         \
      ↙           ↘
Motor 8/7     Motor 6/5
(Bottom/Top)  (Bottom/Top)
```

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Position |
|-------|---------|-------|----------|------------|----------|
| 1 | Servo 1 | 45° | CCW | 1 | Front Right Top |
| 2 | Servo 2 | 45° | CW | 2 | Front Right Bottom |
| 3 | Servo 3 | 135° | CW | 3 | Back Right Top |
| 4 | Servo 4 | 135° | CCW | 4 | Back Right Bottom |
| 5 | Servo 5 | -135° | CCW | 5 | Back Left Top |
| 6 | Servo 6 | -135° | CW | 6 | Back Left Bottom |
| 7 | Servo 7 | -45° | CW | 7 | Front Left Top |
| 8 | Servo 8 | -45° | CCW | 8 | Front Left Bottom |

**Parameter Settings**:
- `FRAME_CLASS = 4` (OCTAQUAD)
- `FRAME_TYPE = 0` (X)

**Advantages**:
- Compact design for eight motors
- Enhanced payload capacity
- Motor redundancy
- Efficient use of space

## Decacopter Configurations

### DECA PLUS Configuration

**Description**: Ten motors arranged in plus configuration with 36-degree spacing.

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 0° | CCW | 1 | 0.0 | 0.5 | -1.0 |
| 2 | Servo 2 | 36° | CW | 2 | -0.294 | 0.404 | 1.0 |
| 3 | Servo 3 | 72° | CCW | 3 | -0.475 | 0.154 | -1.0 |
| 4 | Servo 4 | 108° | CW | 4 | -0.475 | -0.154 | 1.0 |
| 5 | Servo 5 | 144° | CCW | 5 | -0.294 | -0.404 | -1.0 |
| 6 | Servo 6 | 180° | CW | 6 | 0.0 | -0.5 | 1.0 |
| 7 | Servo 7 | -144° | CCW | 7 | 0.294 | -0.404 | -1.0 |
| 8 | Servo 8 | -108° | CW | 8 | 0.475 | -0.154 | 1.0 |
| 9 | Servo 9 | -72° | CCW | 9 | 0.475 | 0.154 | -1.0 |
| 10 | Servo 10 | -36° | CW | 10 | 0.294 | 0.404 | 1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 7` (DECA)
- `FRAME_TYPE = 1` (PLUS)

### DECA X Configuration

**Description**: Ten motors arranged in X configuration with 18-degree offset.

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Roll Factor | Pitch Factor | Yaw Factor |
|-------|---------|-------|----------|------------|-------------|--------------|------------|
| 1 | Servo 1 | 18° | CCW | 1 | -0.154 | 0.475 | -1.0 |
| 2 | Servo 2 | 54° | CW | 2 | -0.404 | 0.294 | 1.0 |
| 3 | Servo 3 | 90° | CCW | 3 | -0.5 | 0.0 | -1.0 |
| 4 | Servo 4 | 126° | CW | 4 | -0.404 | -0.294 | 1.0 |
| 5 | Servo 5 | 162° | CCW | 5 | -0.154 | -0.475 | -1.0 |
| 6 | Servo 6 | -162° | CW | 6 | 0.154 | -0.475 | 1.0 |
| 7 | Servo 7 | -126° | CCW | 7 | 0.404 | -0.294 | -1.0 |
| 8 | Servo 8 | -90° | CW | 8 | 0.5 | 0.0 | 1.0 |
| 9 | Servo 9 | -54° | CCW | 9 | 0.404 | 0.294 | -1.0 |
| 10 | Servo 10 | -18° | CW | 10 | 0.154 | 0.475 | 1.0 |

**Parameter Settings**:
- `FRAME_CLASS = 7` (DECA)
- `FRAME_TYPE = 0` (X)

**Advantages**:
- Extreme payload capacity
- Maximum redundancy
- Exceptional stability
- Professional cinematography applications

## DodecaHexa Configurations

### DodecaHexa PLUS Configuration

**Description**: Twelve motors arranged in coaxial plus configuration with six motor pairs.

**Motor Layout**:
```
         Motor 2/1
         (Bottom/Top)
              ↑
              |
Motor 12/11 ←─┼─→ Motor 4/3
(Bottom/Top)  |   (Bottom/Top)
         ╱    |    ╲
        ╱     |     ╲
       ╱      |      ╲
Motor 10/9    |      Motor 6/5
(Bottom/Top)  |      (Bottom/Top)
              |
              ↓
         Motor 8/7
         (Bottom/Top)
```

**Configuration Table**:

| Motor | Output | Angle | Rotation | Test Order | Position |
|-------|---------|-------|----------|------------|----------|
| 1 | Servo 1 | 0° | CCW | 1 | Forward Top |
| 2 | Servo 2 | 0° | CW | 2 | Forward Bottom |
| 3 | Servo 3 | 60° | CW | 3 | Forward Right Top |
| 4 | Servo 4 | 60° | CCW | 4 | Forward Right Bottom |
| 5 | Servo 5 | 120° | CCW | 5 | Back Right Top |
| 6 | Servo 6 | 120° | CW | 6 | Back Right Bottom |
| 7 | Servo 7 | 180° | CW | 7 | Back Top |
| 8 | Servo 8 | 180° | CCW | 8 | Back Bottom |
| 9 | Servo 9 | -120° | CCW | 9 | Back Left Top |
| 10 | Servo 10 | -120° | CW | 10 | Back Left Bottom |
| 11 | Servo 11 | -60° | CW | 11 | Forward Left Top |
| 12 | Servo 12 | -60° | CCW | 12 | Forward Left Bottom |

**Parameter Settings**:
- `FRAME_CLASS = 13` (DODECAHEXA)
- `FRAME_TYPE = 1` (PLUS)

**Advantages**:
- Maximum redundancy available
- Ultimate payload capacity
- Research and development applications
- Extreme weather operations

## Configuration Parameters

### Primary Frame Parameters

| Parameter | Description | Range | Default |
|-----------|-------------|-------|---------|
| `FRAME_CLASS` | Frame geometry class | 0-13 | 1 (QUAD) |
| `FRAME_TYPE` | Frame type variant | 0-18+ | 0 (X for most) |

### Motor Configuration Parameters

| Parameter | Description | Range | Default |
|-----------|-------------|-------|---------|
| `MOT_SPIN_MIN` | Minimum motor speed when armed | 0.0-0.3 | 0.15 |
| `MOT_SPIN_MAX` | Maximum motor speed | 0.9-1.0 | 0.95 |
| `MOT_SPIN_ARM` | Motor speed when armed but landed | 0.0-0.3 | 0.10 |
| `MOT_BAT_VOLT_MAX` | Maximum battery voltage for motor scaling | 6.0-35.0 | 0 (auto) |
| `MOT_BAT_VOLT_MIN` | Minimum battery voltage for motor scaling | 6.0-35.0 | 0 (auto) |
| `MOT_BAT_CURR_MAX` | Maximum battery current | 0-200 | 0 (disabled) |
| `MOT_PWM_MIN` | Minimum PWM output | 1000-2000 | 1000 |
| `MOT_PWM_MAX` | Maximum PWM output | 1000-2000 | 2000 |

### Motor Testing Parameters

| Parameter | Description | Range | Default |
|-----------|-------------|-------|---------|
| `MOT_TEST_ORDER` | Motor testing sequence | 0-1 | 1 (use test order) |
| `MOT_TEST_TIMEOUT` | Motor test timeout | 0-30 | 5 seconds |

## Setup Procedures

### Initial Configuration

1. **Connect Vehicle to Ground Station**
   - Use Mission Planner, QGroundControl, or similar
   - Establish stable communication link

2. **Set Frame Class and Type**
   ```
   FRAME_CLASS = [appropriate class number]
   FRAME_TYPE = [appropriate type number]
   ```

3. **Verify Motor Outputs**
   - Check servo output assignments
   - Ensure ESCs are connected to correct outputs

### Motor Direction Testing

1. **Safety Preparations**
   - Remove propellers
   - Secure vehicle
   - Clear work area

2. **Motor Test Sequence**
   - Navigate to Motor Test screen in ground station
   - Test each motor in sequence
   - Verify rotation direction matches configuration

3. **Direction Correction**
   - Swap any two ESC wires to reverse rotation
   - Re-test to confirm correct direction

### ESC Calibration

1. **All-at-Once Calibration**
   ```
   1. Set radio transmitter to highest throttle
   2. Power on vehicle
   3. Connect battery
   4. Wait for confirmation tone
   5. Lower throttle to minimum
   6. Wait for confirmation tone
   7. Disconnect battery
   ```

2. **Individual ESC Calibration**
   - Use ESC programming tools if available
   - Set appropriate PWM ranges and timing

### Parameter Tuning

1. **Initial Flight Testing**
   - Start with conservative settings
   - Gradually increase aggressiveness
   - Monitor for oscillations or instability

2. **Key Tuning Parameters**
   ```
   ATC_RAT_RLL_P = 0.135 (default, adjust as needed)
   ATC_RAT_PIT_P = 0.135 (default, adjust as needed) 
   ATC_RAT_YAW_P = 0.18 (default, adjust as needed)
   ```

### Failsafe Configuration

1. **Battery Failsafe**
   ```
   BATT_LOW_VOLT = [appropriate voltage for your battery]
   BATT_CRT_VOLT = [critical voltage for emergency landing]
   BATT_FS_LOW_ACT = 2 (RTL)
   BATT_FS_CRT_ACT = 1 (Land)
   ```

2. **Radio Failsafe**
   ```
   FS_THR_ENABLE = 1 (enabled)
   FS_THR_VALUE = [value below normal throttle range]
   ```

## Troubleshooting

### Common Issues

#### Motor Direction Problems

**Symptoms**:
- Vehicle rotates instead of climbing
- Unstable hover
- Excessive vibration

**Solutions**:
1. Verify motor rotation directions match configuration
2. Check propeller orientation (pusher vs puller)
3. Swap ESC wires to reverse motor direction if needed

#### Motor Order Problems

**Symptoms**:
- Vehicle tilts unexpectedly during throttle changes
- Control inputs produce wrong responses
- Oscillations on one axis

**Solutions**:
1. Use motor test function to verify correct motor assignment
2. Check ESC connections to flight controller outputs
3. Verify FRAME_CLASS and FRAME_TYPE parameters

#### ESC Synchronization Issues

**Symptoms**:
- Some motors spin when others don't
- Erratic motor response
- Motor startup delays

**Solutions**:
1. Recalibrate all ESCs simultaneously
2. Check PWM output ranges
3. Verify ESC firmware compatibility
4. Ensure adequate power supply

#### Performance Issues

**Symptoms**:
- Poor efficiency
- Reduced flight time
- Overheating motors or ESCs

**Solutions**:
1. Check propeller balance and condition
2. Verify proper motor KV rating for application
3. Ensure adequate battery capacity and C-rating
4. Review frame rigidity and vibration damping

### Diagnostic Tools

#### Motor Test Function

Use the motor test function in your ground station to:
- Verify each motor spins in correct direction
- Check motor order matches frame configuration
- Test motor response and smoothness
- Identify failed or problematic motors

#### Log Analysis

Monitor these log fields for motor performance:
- `RCOU` - Motor output commands
- `VIBE` - Vibration levels
- `BARO` - Barometer readings (affected by prop wash)
- `IMU` - Accelerometer and gyroscope data

#### Parameter Verification

Essential parameters to verify:
```
FRAME_CLASS - Must match your frame type
FRAME_TYPE - Must match your specific configuration
MOT_PWM_MIN/MAX - Must match ESC ranges
RC3_MIN/MAX - Throttle channel calibration
```

### Safety Recommendations

1. **Always remove propellers during setup and testing**
2. **Secure vehicle during motor tests**
3. **Use appropriate safety equipment (safety glasses, etc.)**
4. **Start with low throttle values during initial testing**
5. **Have a safety pilot ready during first flights**
6. **Test in open areas away from people and property**
7. **Ensure reliable radio link before flight**
8. **Verify failsafe operation before first flight**

### Performance Optimization

#### Efficiency Maximization

1. **Propeller Selection**
   - Match propeller diameter and pitch to motor specifications
   - Balance propellers for smooth operation
   - Consider carbon fiber props for high-performance applications

2. **Battery Configuration**
   - Use appropriate cell count for motor voltage requirements
   - Ensure adequate C-rating for peak current draw
   - Monitor battery health and replace when degraded

3. **Weight Distribution**
   - Center of gravity should align with vehicle geometric center
   - Minimize payload weight when possible
   - Distribute weight evenly across frame

#### Flight Time Optimization

1. **Motor Efficiency**
   - Choose high-efficiency motors for your application
   - Operate motors in their efficiency sweet spot
   - Avoid oversized motors for light applications

2. **Flight Profile**
   - Gentle control inputs reduce power consumption
   - Maintain stable hover rather than aggressive maneuvers
   - Optimize cruise speed for your specific configuration

---

This comprehensive guide provides detailed information for configuring and optimizing ArduPilot multirotor frame configurations. For additional support, consult the ArduPilot documentation, community forums, and professional integrators.

**Source File References:**
- `libraries/AP_Motors/AP_Motors_config.h` - Frame class enable/disable configuration
- `libraries/AP_Motors/AP_MotorsMatrix.cpp` - Complete motor configuration implementation
- `libraries/AP_Motors/AP_MotorsMatrix.h` - Motor matrix interface definitions

**Last Updated:** Based on ArduPilot source code analysis - comprehensive documentation covering all supported frame configurations and setup procedures.