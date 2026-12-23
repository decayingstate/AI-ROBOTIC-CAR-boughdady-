# AI Robotic Car — ARC

**ARC (AI Robotic Car)** is a university robotics project exploring an AI-assisted four-wheel robot that combines Arduino motor and encoder control, ROS 2, a 2D LiDAR, and an office-navigation dashboard.

The project aims to use an AI command layer to interpret requests such as “go to Office 101” and connect those requests to indoor mapping and robot navigation. This repository contains firmware and ROS 2 prototypes. The AI command layer and complete office-navigation workflow are not yet integrated or verified end to end.

> **Status:** Experimental and under active development. Components have been exercised separately, but a complete office-to-office run is not yet documented as verified.

## Project overview

| Component | Role | Current state |
| --- | --- | --- |
| Arduino firmware | Controls motors, reads four wheel encoders and an MPU6050 gyro, estimates motion, and prints USB serial telemetry | Sketch included; confirm board compatibility and pin mapping before upload |
| ROS 2 package | C++ safety commander prototype using velocity, LiDAR, text commands, and Nav2 goals | Prototype source; this is not an AI model, and launch, map, and configuration setup is still being integrated |
| LiDAR | Provides ROS 2 LaserScan data on `/scan` | SLLidar/RPLIDAR A1 hardware has previously published scans in development |
| Web dashboard | Office destination and manual-controller concept | GitHub Pages prototype; live robot control is experimental |
| Raspberry Pi | Intended onboard ROS 2 computer | Deployment and startup process still needs to be finalized |

## Repository layout

```
.
├── arduino/
│   └── robot_firmware/
│       └── robot_firmware.ino   # Motors, encoders, MPU6050, serial telemetry
├── docs/
│   └── index.html               # GitHub Pages dashboard prototype
├── src/
│   └── safety_commander_node.cpp
├── CMakeLists.txt
└── package.xml
```

## Hardware

The project has been developed around:

- A four-wheel differential-drive chassis
- An Arduino-compatible controller and motor driver
- Four wheel encoders
- An MPU6050 IMU/gyroscope connected to the Arduino over I²C
- An RPLIDAR A1 or compatible SLLidar connected by USB serial
- A Raspberry Pi 5 for onboard ROS 2
- A separate laptop for development and visualization

The exact motor driver, Arduino model, power wiring, and board pinout should be recorded for the final build. Do not infer safe wiring or voltage levels from the software alone.

## Arduino firmware

Open [`arduino/robot_firmware/robot_firmware.ino`](arduino/robot_firmware/robot_firmware.ino) in the Arduino IDE, select the board and port that match the hardware, and upload the sketch.

The sketch:

- Accepts single-character movement commands: `F` forward, `B` backward, `L` left, `R` right, and `S` stop. Lowercase commands also work.
- Reads four wheel encoder counts using AVR pin-change interrupts.
- Reads the MPU6050 gyro Z axis and calibrates its bias at startup. If the IMU is unavailable, heading falls back to encoder-only estimation.
- Estimates `x`, `y`, yaw, linear velocity, and angular velocity.
- Prints comma-separated serial telemetry at about 20 Hz at **115200 baud**.

CSV header:

```
time_ms,posX,posY,yaw_deg,gyroZ_deg_s,count1,count2,count3,count4,linear_velocity_m_s,angular_velocity_rad_s
```

The firmware uses AVR-specific registers and interrupt vectors (`PINB`, `PIND`, `PCINT0_vect`, and `PCINT2_vect`). Confirm board compatibility and encoder pin assignments before uploading. Keep the wheels raised during initial motor-direction tests, and confirm the stop command works before testing on the floor.

## ROS 2 software

The repository identifies a ROS 2 package named `arc_robot`. Its current C++ source, [`src/safety_commander_node.cpp`](src/safety_commander_node.cpp), is a rule-based safety/navigation prototype, not an AI model. It:

- Publishes velocity commands on `/cmd_vel`.
- Reads LiDAR scans from `/scan` and stops manual forward or reverse motion when an obstacle is within its configured threshold.
- Listens for text commands on `/voice_command`.
- Contains example Nav2 goals for “office 101” and “office 103”.

These office destinations are hard-coded examples, not calibrated poses for a particular university. Nav2 requires a valid map, localization, transforms, and calibrated destination coordinates before autonomous navigation can be relied on. The ROS node and Arduino serial odometry interface also need a documented launch setup that connects them.

### Build status

The current source tree is still being assembled. CMake refers to launch, config, and map directories that are absent from the current repository snapshot. The package manifest also needs to be checked against the build dependencies. This README therefore does not claim that a clean ROS 2 build or complete navigation launch is ready.

The intended build environment is ROS 2 Jazzy with `colcon`. Add verified build and launch commands after the workspace is complete and validated on the target setup.

## Dashboard

The site is in [`docs/index.html`](docs/index.html) and is published through GitHub Pages. It includes a destination-entry concept, sample saved offices, and a manual controller interface.

The page is a prototype. It does not include an AI model or provide a complete navigation stack, user authentication, or a secure internet-facing robot connection. Its browser bridge settings must match the Pi and bridge on the local network. Do not expose an unauthenticated robot-control bridge to the public internet.

## Intended system flow

```
Browser dashboard (prototype)
          │ local network / WebSocket bridge
          ▼
Raspberry Pi — ROS 2, LiDAR driver, navigation and safety nodes
          ├── USB serial ── LiDAR
          └── USB serial ── Arduino firmware ── motor driver and encoders
                                  └── I²C ── MPU6050
```

This is the target architecture, not a claim that every connection is integrated and verified.

## Safety and limitations

- Test motor commands with the wheels raised first and keep a person beside the robot.
- Use a physical power cutoff or emergency stop during testing.
- The software obstacle check is a prototype, not a safety-rated collision-prevention system.
- The Arduino sketch accepts serial characters and emits CSV telemetry, while the ROS prototype publishes `/cmd_vel`. A verified serial bridge is required for end-to-end ROS driving.
- Do not use the example office coordinates for real navigation without mapping and calibration.
- A Pi's local IP address can change between networks.

## AI direction and development roadmap

1. Confirm the Arduino board, motor-driver wiring, encoder pinout, and firmware behavior.
2. Add and verify a ROS 2 serial bridge for Arduino commands and odometry.
3. Add LiDAR, TF, mapping, localization, and Nav2 launch/configuration files.
4. Record the real office map and calibrated destination poses.
5. Connect the dashboard through a controlled local-network bridge and verify stop behavior.
6. Build and integrate an AI command layer that maps natural-language requests to approved, named destinations; keep motion execution constrained by verified navigation and safety checks.\n7. Document reproducible Raspberry Pi startup and deployment steps.

## Contributing

Keep hardware-specific values—pins, serial devices, wheel dimensions, and destination poses—documented and consistent across firmware and ROS configuration. For hardware-facing changes, include the tested board, ROS distribution, and reproduction steps.

## License

The repository does not yet declare a license. The project owner should choose and add one before others redistribute or reuse the code.
