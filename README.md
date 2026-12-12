# Differential Drive Robot Platform

Japanese: [docs/README.ja.md](docs/README.ja.md)

## Overview

This project develops a differential-drive mobile robot using Raspberry Pi Pico and ROS 2, based on the AliExpress “Avoidance Tracking Motor Smart Car Set.”

## Current hardware

- Raspberry Pi Pico (USB powered)
- L9110S dual DC motor driver
- Two DC gear motors, one on each side
- Motor power supply: four AA NiMH batteries (4.8 V nominal)

## End goals

1. Left and right DC motor control
2. Manual driving (teleop)
3. Encoder-based wheel speed control
4. Wheel odometry
5. IMU fusion
6. 2D SLAM with YDLIDAR X4
7. Autonomous navigation with ROS 2 / Nav2

## Repository structure

```
diff-drive-robot/
├── hardware/       # BOM, pinmap, wiring, power-budget
├── config/         # Robot configuration (robot.yaml)
├── docs/           # Design documents, ADRs, safety
├── firmware/pico/  # Pico firmware
├── ros2_ws/        # ROS 2 workspace
└── .github/        # PR and issue templates
```

## Docker

- Set `PICO_TCP` to the Pico TCP endpoint (`host:port`).

## Safety precautions

- Keep the wheels off the floor during initial tests.
- Limit PWM to 75% or less (verified on hardware).
- Do not connect the positive terminal of the motor supply to the Pico's positive supply.
- See [docs/safety.md](docs/safety.md) for details.

## Development phases

| Phase | Scope | Status |
|-------|-------|--------|
| M0 | Hardware documentation and smoke tests | Complete |
| M1 | Motor control with the Pico SDK | In progress |
| M2 | ROS 2 workspace | Not started |
| M3 | Encoders and IMU | Not started |
| M4 | LiDAR, SLAM, and Nav2 | Not started |

## Verified hardware specifications

- Motor A (left): GP3 = forward, GP2 = reverse (L9110S A-1B/A-1A)
- Motor B (right): GP5 = forward, GP4 = reverse (L9110S B-1B/B-1A)
- PWM: 75% (49151/65535), 1 kHz
- Forward, reverse, left turns, and right turns verified
