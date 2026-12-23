# ARC — Autonomous Robot Car

**ARC (Autonomous Robot Car)** is a university robotics project exploring a small four-wheel robot that combines Arduino-based motor and encoder control, ROS 2, a 2D LiDAR, and an office-navigation dashboard.

The goal is to build toward a robot that can map an indoor space and travel to saved destinations such as offices. This repository contains firmware and ROS 2 prototypes for that system. The dashboard is currently a web prototype; it is not yet a complete, verified autonomous navigation system.

> **Project status:** Experimental and under active development. Hardware and ROS components have been exercised separately, but the full office-to-office workflow is not yet documented as a verified end-to-end setup.

## Project overview

| Component | Role | Current state |
| --- | --- | --- |
| Arduino firmware | Drives the motors, reads four wheel encoders and an MPU6050 gyro, estimates planar motion, and prints telemetry over USB serial | Sketch is in the repository; check the board and pin mapping before uploading |
| ROS 2 package source | Contains a C++ safety commander prototype for `/cmd_vel`, `/scan`, voice-command strings, and Nav2 goals | Prototype source; full launch, map, and configuration setup is still being integrated |
| LiDAR | Supplies ROS 2 ~sensor_msgs/msg/LaserScan~ data on `/scan` | SLLidar/RPLIDAR A1 hardware has previously published scan data in the development setup |
| Web dashboard | Presents saved-office and manual-control concepts | GitHub Pages prototype; live browser-to-robot control is experimental and requires a reachable bridge |
| Raspberry Pi | Intended onboard computer for ROS 2 and hardware interfaces | Deployment and startup procedure still need to be finalized |

## Repository layout

`~text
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
`~

## Hardware

The project has been developed around:

- A four-wheel differential-drive robot chassis
- An Arduino-compatible controller and motor driver
- Four wheel encoders
- An MPU6050 IMU/gyroscope connected to the Arduino over I²C
- An RPLIDAR A1 / compatible SLLidar connected by USB serial
- A Raspberry Pi 5 for onboard ROS 2 work
- A separate laptop for development and visualization

The exact motor driver, Arduino model, power wiring, and board pinout should be recorded for the final build. Do not infer safe wiring or voltage levels from the software alone.

## Arduino firmware

Open [`arduino/robot_firmware/robot_firmware.ino`](arduino/robot_firmware/robot_firmware.ino) with the Arduino IDE, select the correct board and port for the actual hardware, and upload the sketch.

The sketch currently:

- Accepts single-character movement commands: ~F~ forward, ~B~ backward, ~L~ left, ~R~ right, and ~S~ stop (lowercase also works).
- Reads four wheel encoder counts using AVR pin-change interrupts.
- Reads the MPU6050 gyro Z axis, calibrates its bias at startup, and falls back to encoder-only heading when the IMU is unavailable.
- Estimates ~x~, ~y~, yaw, linear velocity, and angular velocity.
- Prints comma-separated serial data at approximately 20 Hz at **115200 baud**.

The CSV header emitted by the sketch is:

`~text
time_ms,posX,posY,yaw_deg,gyroZ_deg_s,count1,count2,count3,count4,linear_velocity_m_s,angular_velocity_rad_s
`~

The firmware uses AVR-specific registers and interrupt vectors (~PINB~, ~PIND~, ~PCINT0_vect~, and ~PCINT2_vect~). Confirm that the selected board is compatible and that the encoder pins match the sketch before uploading. Keep the robot's wheels raised during initial motor-direction tests, and make sure the stop command works before testing on the floor.

## ROS 2 software

The repository identifies a ROS 2 package named ~arc_robot~. Its current C++ source, [`src/safety_commander_node.cpp`](src/safety_commander_node.cpp), is a prototype that:

- Publishes velocity commands on `/cmd_vel`.
- Reads LiDAR scans from `/scan` and stops manual forward or reverse motion when an obstacle is detected within its configured threshold.
- Listens for text commands on `/voice_command`.
- Contains example Nav2 destination goals for “office 101” and “office 103”.

Those example destinations are code constants, not a calibrated map of a particular university. Nav2 needs a valid map, localization, transforms, and matching destination coordinates before autonomous navigation can be relied on. The ROS node and the Arduino serial odometry interface also need to be brought together in a documented launch setup.

### Build status

The current source tree is still being assembled. The CMake file refers to launch, config, and map directories that are not present in the repository snapshot, and the package manifest should be checked against the current build dependencies. As a result, this README does **not** claim that a clean ROS 2 workspace build or a complete navigation launch is ready yet.

When those files and dependencies are in place, the intended workflow is a ROS 2 Jazzy workspace build with ~colcon~. Add the verified build and launch commands here after validating them on the target setup.

## Dashboard

The site is in [`docs/index.html`](docs/index.html) and is published through GitHub Pages. It currently includes a destination-entry concept, example saved offices, and a manual controller interface.

The page is a prototype. It does not provide a complete navigation stack, user authentication, or a secure internet-facing robot connection. Its browser connection settings are intended for local-network development and must be configured to match the actual Pi and bridge. Do not expose an unauthenticated robot-control bridge to the public internet.

## Intended system flow

`~text
Browser dashboard (prototype)
          │ local network / WebSocket bridge
          ▼
Raspberry Pi — ROS 2, LiDAR driver, navigation and safety nodes
          ├── USB serial ── LiDAR
          └── USB serial ── Arduino firmware ── motor driver, encoders
                                  └── I²C ── MPU6050
`~

This is the target architecture, not a statement that every connection is currently integrated and verified.

## Safety and limitations

- Test motor commands with the wheels lifted first and keep a person beside the robot.
- Use a physical power cutoff or emergency stop during testing.
- The software obstacle check is a prototype, not a safety-rated collision-prevention system.
- The Arduino sketch and ROS node currently use different interfaces: the Arduino speaks serial characters and CSV telemetry, while the ROS prototype publishes `/cmd_vel`. A verified bridge between them is needed for end-to-end driving from ROS.
- Do not use the example office coordinates for real navigation without mapping and calibration.
- Do not publish the Pi's local IP as if it were a permanent address; it can change between networks.

## Development roadmap

1. Confirm the exact Arduino board, motor-driver wiring, encoder pinout, and firmware behavior.
2. Add and verify the ROS 2 serial bridge for Arduino commands and odometry.
3. Add the LiDAR, TF, mapping, localization, and Nav2 launch/configuration files.
4. Record the real office map and calibrated destination poses.
5. Connect the dashboard through a controlled local-network bridge and verify stop behavior.
6. Document a reproducible Raspberry Pi startup and deployment procedure.

## Contributing

Keep hardware-specific values (pins, serial devices, wheel dimensions, and destination poses) documented and consistent across firmware and ROS configuration. Include the tested board, ROS distribution, and steps to reproduce when changing hardware-facing code.

## License

No license has been declared in the repository yet. Ask the project owner to choose and add a license before redistributing or reusing this code.
