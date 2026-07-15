# TVC - Thrust Vector Control

A C++ implementation of dual-axis gimbal PID control for thrust vector control systems.

## Overview

This project provides:
- **PIDController**: A robust single-axis PID controller with anti-windup and saturation
- **GimbalController**: A dual-axis wrapper managing pitch and yaw gimbal control
- Example usage demonstrating closed-loop gimbal control

## Architecture

```
include/
  PIDController.h      - Single-axis PID controller
  GimbalController.h   - Dual-axis gimbal controller

src/
  PIDController.cpp    - PID implementation
  GimbalController.cpp - Gimbal controller implementation

examples/
  gimbal_example.cpp   - Example control loop
```

## Building

```bash
mkdir build
cd build
cmake ..
make
```

## Running the Example

```bash
./gimbal_example
```

This runs a simulation demonstrating the controllers converging to target pitch and yaw angles.

## Usage

### Basic Example

```cpp
#include "GimbalController.h"

// Create controller with pitch and yaw gains
GimbalController gimbal(
    1.0f, 0.1f, 0.05f,  // Pitch: Kp, Ki, Kd
    1.0f, 0.1f, 0.05f,  // Yaw: Kp, Ki, Kd
    0.01f,               // Time step (10 ms)
    15.0f                // Max gimbal angle (degrees)
);

// In your control loop:
while (running) {
    float pitch_cmd, yaw_cmd;
    gimbal.update(
        current_pitch, target_pitch,
        current_yaw, target_yaw,
        pitch_cmd, yaw_cmd
    );
    
    // Send commands to actuators
    sendToActuator(pitch_cmd, yaw_cmd);
}
```

## Key Features

### Anti-Windup
The PID controller prevents integral term windup when output is saturated, improving stability.

### Output Saturation
Control outputs are bounded to realistic gimbal angles (default ±15°).

### Rate Limiting
First-update guard prevents derivative spikes on startup.

### Independent Axes
Each gimbal axis has independent PID tuning for different dynamics.

## Tuning Guide

Start with conservative gains and gradually increase for your system:

1. **Proportional (Kp)**: Start with 0.5, increase until you see oscillation
2. **Derivative (Kd)**: Add to dampen oscillations (typically 0.05-0.2 × Kp)
3. **Integral (Ki)**: Add to eliminate steady-state error (typically 0.1-0.2 × Kp)

```cpp
gimbal.setPitchGains(1.2f, 0.15f, 0.08f);
gimbal.setYawGains(1.2f, 0.15f, 0.08f);
```

## Integration Notes

- Control loop time step (dt) should be consistent and deterministic
- Ensure sensor angles are in degrees
- Commands output normalized -1 to +1 for actuators
- Call `gimbal.reset()` on system arming/disarming
