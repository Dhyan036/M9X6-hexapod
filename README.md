<div align="center">

# M9X6 — Mine Detection Autonomous Hexapod

**A 6-legged field robot for autonomous terrain surveying and mine detection.**
Custom RP2040 firmware · ROS 2 Jazzy control stack · Gazebo digital twin · LiDAR SLAM + Nav2 autonomy.

[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo_Sim-8-FF6600)](https://gazebosim.org/)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![Firmware](https://img.shields.io/badge/Firmware-RP2040_C/C++-092E20?logo=raspberrypi&logoColor=white)](https://www.raspberrypi.com/documentation/microcontrollers/)
[![License](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

</div>

---

## Overview

M9X6 is a hexapod walking robot built as a platform for **autonomous mine detection**. Legs
were chosen over wheels because the terrain a minefield presents — rubble, loose soil, trenches,
steep and uneven ground — is exactly what a wheeled chassis cannot cross.

The robot is a complete stack, from the metal up:

| Layer | What it is |
|---|---|
| **Body** | 6 legs × 3 DOF (coxa / femur / tibia), 18 hobby servos, LiDAR mast |
| **Firmware** | C/C++ on a Raspberry Pi Pico (RP2040) driving 2× PCA9685 PWM boards over I²C |
| **Hardware bridge** | ROS 2 node on a Raspberry Pi 4: UART ⇄ Pico, calibration, web servo GUI |
| **Control** | Inverse-kinematics solver + tripod gait finite-state machine |
| **Perception & autonomy** | 2D LiDAR → SLAM (slam_toolbox) → Nav2 global planning and path following |
| **Digital twin** | The same URDF in Gazebo Sim, so gait changes are tested before touching hardware |

<p align="center">
  <i>M9X6 stands, walks, maps an unknown room and drives itself to a goal clicked in RViz.</i>
</p>

---

## Project status

| Capability | State |
|---|---|
| Hexapod simulation (Gazebo Sim 8) — stand + tripod walk | ✅ Working |
| Inverse kinematics (3-DOF per leg, analytic) | ✅ Working |
| Tripod gait FSM with velocity ramp and command watchdog | ✅ Working |
| Online SLAM (slam_toolbox) with simulated LiDAR | ✅ Working |
| Nav2 autonomous navigation to a goal pose | ✅ Working |
| Pico firmware: 18 servos, I²C auto-detect, bus recovery, calibration | ✅ Working |
| Web servo GUI (calibration, per-joint sweep, dead-channel triage) | ✅ Working |
| Real-robot walking (Pi 4 + Pico) | ⚠️ Legs 1–3 confirmed; PCA1 servo rail power pending |
| **Mine detection payload** | 🚧 **Next milestone** — the navigation stack reserves the mount and the mission layer |

> The autonomy, mapping and gait stack is finished and reproducible today. The detection
> sensor payload (metal detector / ground-penetrating array) is the milestone in progress —
> this repository does not yet ship a detection algorithm, and the README will say so until it does.

---

## System architecture

```
                        ┌──────────────────────────────────────────┐
                        │            AUTONOMY LAYER                │
                        │  /map + /scan → slam_toolbox → Nav2      │
                        │  NavFn global planner + RPP follower     │
                        └───────────────────┬──────────────────────┘
                                            │ /cmd_vel (Twist)
                        ┌───────────────────▼──────────────────────┐
   SIMULATION           │ gz sim 8  ⇄  ros_gz_bridge / clock       │
   (laptop)             │                                          │
                        │   gait_controller_node   ← FSM: STAND/TRIPOD
                        │            │ /hexapod/leg_targets        │
                        │            ▼                             │
                        │   hexapod_ik_node       18 joint angles  │
                        │            │ /joint_commands             │
                        │            ▼                             │
                        │   joint_cmd_relay  →  /M9X6/<j>/cmd_pos  │
                        │            (Gazebo JointPositionController)
                        └───────────────────┬──────────────────────┘
                                            │  same topics on real hardware
                        ┌───────────────────▼──────────────────────┐
   HARDWARE             │   pico_serial_bridge  (Pi 4, 115200 baud)│
   (Pi 4 + Pico)        │            │ "C<ch> <deg>" UART          │
                        │            ▼                             │
                        │   hexapodfirmware.cpp (RP2040)           │
                        │   calibration · mirror · PWM · 18 servos │
                        └──────────────────────────────────────────┘
```

The simulation and the real robot speak **the same topics**, so a gait tuned in Gazebo is
deployed by launching `real.launch.py` instead of `gazebo.launch.py` — no code forks.

---

## Repository layout

```
.
├── src/
│   ├── M9X6_description/     URDF/xacro model, meshes, worlds, RViz configs, sim + mapping + Nav2 launches
│   ├── M9X6_control/         IK solver, tripod gait FSM, joint relay
│   ├── M9X6_hardware/        Pico serial bridge, web servo GUI, calibration YAML, Pi setup
│   └── M9X6_firmware/        RP2040 firmware (colcon-ignored, built with the Pico SDK)
├── docs/
│   ├── M9X6_Simulation_Development_Log.md   Week-by-week Gazebo debugging campaign
│   └── open_code_handoff.md                 Full engineering handoff: files, wiring, verified state
├── LICENSE
└── README.md
```

### Packages

| Package | Type | Highlights |
|---|---|---|
| `M9X6_description` | `ament_python` | `M9X6.xacro` (18 revolute joints, tuned collision geometry, mass/inertia), `mapping_room.sdf` world, `gazebo.launch.py`, `mapping.launch.py`, `navigation.launch.py`, `twin.launch.py` |
| `M9X6_control` | `ament_python` | `hexapod_ik_node` (analytic 3-DOF IK at 50 Hz), `gait_controller_node` (653-line FSM: stand ramp, tripod phase engine, velocity clamps, 5 s watchdog), `joint_cmd_relay` |
| `M9X6_hardware` | `ament_python` | `pico_serial_bridge` (reconnects, pushes limits + offsets to firmware, echoes `/joint_states`), `servo_gui` (dependency-free HTTP GUI on `:8080`), `pi4_setup.sh` |
| `M9X6_firmware` | Pico SDK / CMake | Timeout-guarded I²C, boot-time bus recovery, dual-bus auto-detect (GP0/GP1 or GP2/GP3), board-mirror remap, per-channel calibration, 20 ms servo stepping loop, serial `P/C/H/A/R/D/F` command set |

---

## Getting started

### Prerequisites

- **Ubuntu 24.04** with **ROS 2 Jazzy** (`ros-jazzy-desktop`)
- `ros-jazzy-ros-gz`, `ros-jazzy-slam-toolbox`, `ros-jazzy-nav2-bringup`
- For hardware: Raspberry Pi 4, Raspberry Pi Pico, 2× PCA9685, 18 servos
- For firmware: Pico SDK 2.x + `arm-none-eabi-gcc`

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-nav2-bringup
```

### Build

```bash
git clone https://github.com/Dhyan036/M9X6-hexapod.git ~/dev_ws
cd ~/dev_ws
colcon build --symlink-install
source install/setup.bash
```

### 1 — Walk in simulation

```bash
ros2 launch M9X6_description gazebo.launch.py
# second terminal: the robot starts in STAND and waits for a velocity command
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

### 2 — Map a room (SLAM)

```bash
ros2 launch M9X6_description mapping.launch.py
# drive it around; /map grows in RViz
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '/tmp/m9x6_map'}"
```

### 3 — Autonomous navigation (Nav2)

```bash
ros2 launch M9X6_description navigation.launch.py
# click "2D Goal Pose" in RViz — the hexapod walks there
```

Headless / scripted goal:

```bash
ros2 launch M9X6_description navigation.launch.py rviz:=false
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 1.2, y: 0.0}, orientation: {w: 1.0}}}}"
```

### 4 — Drive the real robot

```bash
# on the Pi 4
ros2 launch M9X6_hardware real.launch.py

# on the laptop, same ROS_DOMAIN_ID: live digital twin of the real robot
ros2 launch M9X6_description twin.launch.py
```

### 5 — Servo bench testing / calibration

```bash
./src/M9X6_hardware/scripts/motor_test.sh   # opens http://localhost:8080
```

The GUI sweeps individual channels, identifies wiring, sets per-joint min/max and offsets,
then pushes calibration to the Pico and saves it to `config/servo_limits.yaml`.

### 6 — Flash the firmware

```bash
cd src/M9X6_firmware/hexapodfirmware
export PICO_SDK_PATH=$HOME/pico-sdk
cmake -B build . && make -C build -j4
# hold BOOTSEL, plug USB, release, then:
cp build/hexapodfirmware.uf2 /media/$USER/RPI-RP2/ && sync
```

---

## How the walking works

1. **`gait_controller_node`** keeps a finite-state machine: `STAND` holds a neutral stance, and a
   non-zero `/cmd_vel` transitions to `TRIPOD`, ramping velocity from 0 over 1 s so the feet never
   snap to a new phase. Two anti-phase groups of three legs alternate swing/stance. A 5 s command
   watchdog stops the robot if the autonomy stack dies.
2. **`hexapod_ik_node`** converts each foot target (x, y, z in the hip frame) into coxa, femur and
   tibia angles analytically — no iterative solver, so it holds 50 Hz easily on a Pi 4.
3. The joint vector goes either to Gazebo (`/M9X6/<joint>/cmd_pos`) or over UART to the Pico,
   which applies calibration, mirrors the pins for the underside-mounted PWM boards, and steps the
   servos at a realistic 100 °/s.

Key tuning values live in `gazebo.launch.py` / `real.launch.py`: `gait_freq`, `stride_length`,
`step_height`, `body_clearance`, `stance_width`, and the `max_vx / max_vy / max_wz` clamps.

---

## Engineering notes

The `docs/` folder is the project's memory, and it is worth reading before changing the gait or
the collision geometry:

- **[Simulation Development Log](docs/M9X6_Simulation_Development_Log.md)** — an eight-day
  debugging campaign: joints limited to 3 rad/s after a 100 rad/s limit made the body climb itself,
  coxa collision boxes trimmed from 4 cm to 1 cm to stop phantom ground contact, startup delays cut
  from 4 s to 0.5 s so the legs never boot pointing upward, and a `STAND` state added to kill the
  gait-transition jump.
- **[Engineering handoff](docs/open_code_handoff.md)** — every file's purpose, verified wiring,
  the GUI-channel → physical-pin map, serial command reference, and known hardware issues.

---

## Roadmap

- [x] Analytic IK + tripod gait, simulated and tuned
- [x] LiDAR SLAM and Nav2 autonomous navigation
- [x] RP2040 firmware + Pi serial bridge + calibration GUI
- [ ] Mine-detection payload: sensor selection, mount, driver node and detection map layer
- [ ] Autonomous survey pattern (lawnmower coverage over the SLAM map, operator waypoints)
- [ ] Hazard marking: persist detected contacts as waypoints/markers in the map frame
- [ ] Closed-loop leg feedback (ADS1115 potentiometer chain) for terrain adaptation

---

## Contributing

Issues and pull requests are welcome. If you change the gait, collision geometry or URDF, please
note the reasoning in `docs/` — the notes there exist because those parameters are not obvious.

## License

Released under the [MIT License](LICENSE).

<div align="center">
<sub>M9X6 — Mine Detection Autonomous Hexapod · built by <a href="https://github.com/Dhyan036">Dhyan036</a></sub>
</div>
