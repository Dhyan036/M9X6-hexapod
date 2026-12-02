# M9X6 Hexapod — Full Handoff Document

Date: 2026-09-27 · Written for continuing development (any AI or human)
Workspace: `~/dev_ws` (this repo root) · Target machines: laptop (dev) + Pi 4 (deploy) + Pico (firmware)

---

## 1. What this project is

A 6-legged hexapod robot (M9X6) with three layers:

1. **Firmware** — Raspberry Pi Pico (RP2040) C program driving 18 hobby servos over I²C through 2× PCA9685 PWM boards (32 channels, 18 used). Optional feedback chain: TCA9548A I²C mux + 5× ADS1115 ADCs reading servo potentiometers.
2. **ROS 2 (Jazzy) hardware stack** — Python nodes on a Pi 4 (or the laptop): serial bridge to the Pico, IK calculator, tripod gait controller, web GUI for calibration/testing.
3. **Digital twin** — Gazebo simulation of the same URDF (long debugging campaign got it standing/walking in sim) + RViz visualization of the real robot's motion.

Data flow (hardware walking):

```
/cmd_vel (Twist)
   → gait_controller_node (FSM: STAND→TRIPOD, foot targets)
   → hexapod_ik_node (foot XYZ → 18 joint angles, 50 Hz)
   → /joint_commands (JointState)
   → pico_serial_bridge (serial 115200 → Pico, "C<ch> <deg>" per joint)
   → Pico firmware (cal limits + mirror + PCA9685 PWM → 18 servos)

Feedback path (currently disabled — TCA/ADS removed):
   Pico "F" command → FB raw20 → adc_feedback.yaml cal → /joint_feedback
```

---

## 2. Repository map — every file and what it does

### `src/M9X6_firmware/hexapodfirmware/` — Pico firmware (C/C++)

| File | Purpose |
|---|---|
| **`hexapodfirmware.cpp`** (842 lines) | THE firmware. Key facts below ⬇ |
| **`i2c_scanner.cpp`** | Standalone diagnostic: scans **both** buses (i2c0 GP0/GP1 + i2c1 GP2/GP3), prints line state (idle high/low) and any ACKing addresses. Repeats every 3 s forever. Used to debug the "dead bus" days. |
| **`flash_and_check.sh`** | One-shot helper: waits for RPI-RP2 boot drive, copies UF2, then runs serial P/scan/D verification automatically. |
| **`CMakeLists.txt`** | Builds TWO uf2 targets: `hexapodfirmware` (main) and `i2c_scanner` (diagnostic). |
| `pico_sdk_import.cmake` | Standard SDK finder. Needs `PICO_SDK_PATH` or fetch-from-git. |

**hexapodfirmware.cpp internals:**

- **I²C bus auto-detect** (lines ~7–105): probes I2C0 (GP0/GP1) and I2C1 (GP2/GP3) at boot, uses whichever bus has devices. So the physical wiring on GP0/GP1 *or* GP2/GP3 both work without recompiling.
- **Timeout-I²C everywhere** (`i2c_write_tm`/`i2c_read_tm`, 5 ms): the SDK's `*_blocking()` calls hang forever on a wedged bus — that was the boot-freeze bug. Now impossible to hang.
- **Boot bus recovery** (`i2c_bus_recover`): bit-bangs up to 9 SCL pulses + manual STOP before touching hardware I²C. Heals a slave stuck mid-byte.
- **Device map**: PCA1 = 0x40, PCA2 = 0x41, TCA = 0x70 (mux, optional), ADS = 0x48 ×5 behind mux (optional). All probes tolerate absence (`FOUND_PCA n`, `TCA_PRESENT`, `ADS_FOUND`).
- **Mirror system**: both PCA boards are soldered upside-down ⇒ with `mirror all` ON the firmware remaps `physical_pin = 15 - (ch % 16)` per board.
- **Leg map + poses**: `leg_map[6][3]` (coxa,femur,tibia GUI channels), `pose_home {90,70,110}` = standing stance, also stand/sit/lift/crouch.
- **Movement engine**: 20 ms tick, `servo_pos[]` steps toward `servo_target[]` (move_step=2 ≈ 100°/s), idle channels get no I²C traffic.
- **Calibration**: `cal_offset[32]`, `cal_min/max[32]` per channel, RAM-only (lost on reset — the host pushes limits at connect: `cal <ch> min/max`).
- **Serial commands**: `P` handshake/status, `C<ch> <ang>` GUI servo cmd (applies cal+mirror), `H` home, `A <ang>` all, `R` report, `D` 32-channel diagnostic, `scan`, `adc`, `regs`, `s1/s2 <ch> <ang>` raw per-board (NO mirror/cal), `sweep`, `cal ...`, `mirror 1|2|all|off`, `map`, `pose ...`, `leg <n> <pose>`, `F` fast ADC scan (prints `FB raw0..raw19`), `X` full ADC read, `center`, `help`.

### `src/M9X6_hardware/` — ROS 2 hardware bridge package (Python)

| File | Purpose |
|---|---|
| **`M9X6_hardware/pico_serial_bridge.py`** (1020 lines) | Core node. Connects `/dev/ttyACM0` @115200. On start: `mirror all`, `H` home, pushes `servo_limits.yaml` limits + offsets as firmware `cal` commands. Subscribes `/joint_commands` (JointState, 18 joints) → sends `C<ch> <deg>`. Publishes `/joint_states` (commanded echo = digital twin source). Optional ADC pot feedback → `/joint_feedback` (dead right now, TCA removed). Key constants inside: `JOINT_NAMES` (18 URDF joint names), `PICO_CHANNEL_MAP` (leg→GUI channels, ⚠ see §4), `DEAD_CHANNELS` (currently empty set), `DEFAULT_LIMITS`, limits_to_cal conversion. |
| **`M9X6_hardware/servo_gui.py`** (1270 lines) | Web GUI on **http://localhost:8080** (BaseHTTPRequestHandler, no deps). Per-joint sliders, per-leg cards, dead-motor handling, calibration (offsets/min/max) editing, Push-to-Pico + Save (writes `servo_limits.yaml`), ADC feedback panel (📡, needs ADS chain). Used for all channel identification. |
| **`launch/real.launch.py`** | THE walking launch: robot_state_publisher + hexapod_ik_node + pico_serial_bridge + gait_controller_node (TimerAction-delayed). Gait params: gait freq 0.5 Hz, stride 0.03, step height 0.02, body_clearance 0.10, stance width 0.7, initial state STAND, gait TRIPOD. |
| **`launch/servo_gui.launch.py`** | Motor-test mode: robot_state_publisher + pico_serial_bridge + servo_gui (no IK/gait). This is what `motor_test.sh` runs. |
| **`launch/lidar.launch.py`** | Launches `sllidar_ros2` node for the RPLidar (requires that driver installed on the machine — NOT installed on laptop; installed/needed on Pi). |
| **`scripts/motor_test.sh`** | Detects Pico tty, launches servo_gui.launch.py. Laptop entry point for GUI testing. |
| **`config/servo_limits.yaml`** | Per-joint min/max limits + offsets (all 18 joints). Pushed into firmware `cal` on bridge start. GUI Save writes this file. |
| **`config/adc_feedback.yaml`** | 18 joints → (tca, ain, cal points) mapping for pot feedback. **All unmapped right now** (TCA removed). GUI panel writes it when the ADC chain is back. |
| **`config/pi4_setup.sh`** | Pi bootstrap: system deps, dialout group, colcon build, .bashrc source. ⚠ known issue: `python3-rosdep2` package name fails on Ubuntu Noble (harmless — skip rosdep). |
| `setup.py`, `package.xml`, `test/*` | Standard ament_python packaging. |

### `src/M9X6_control/` — IK + gait (Python)

| File | Purpose |
|---|---|
| **`hexapod_ik_node.py`** | Pure IK calculator, 50 Hz. Subscribes foot targets from gait node, solves 3-DOF per leg (COXA=0.04823, FEMUR=0.079924, TIBIA=0.1465 m), publishes `/joint_commands` (18 JointState). Neutral reach = COXA + FEMUR×0.9 = 0.1202 m. |
| **`gait_controller_node.py`** | FSM: STAND (holds neutral) → TRIPOD on /cmd_vel (vx, vy, wz). Alternating tripod groups, per-leg phase offsets, sinusoid/step trajectory per leg. Publishes foot targets to IK node. |
| **`joint_cmd_relay.py`** | Simple relay/republisher between gait-era topic names (kept for compatibility). |
| **`hexapod_ik_sinwave_node.py`** | Debug node: sinusoidal wave on all joints (bench test, no gait needed). |

### `src/M9X6_description/` — URDF/meshes/Gazebo twin

| File/Dir | Purpose |
|---|---|
| `urdf/M9X6.xacro` (+ gazebo file) | Robot model: base_link (box collision), 6× (coxa/femur/tibia), lidar. Joint origins: hips at radius ≈0.1174 m, hip z = +0.0306 above base_link origin. 18 revolute joints with damping 0.4/friction 0.05. Tibias carry `<min_depth>0.001` + friction in the `.gazebo` file. |
| `launch/gazebo.launch.py` | Gazebo Sim (gz sim 8, Jazzy) spawn + bridge + IK + gait + joint relay. Spawn z ≈ 0.18–0.25 tuned during the anti-flip campaign. |
| `meshes/*.stl` | Visual meshes for base, lidar, 6× coxa/femur/tibia. |
| `config/*.rviz` | RViz configs for the digital twin (display.rviz, gazebo.rviz). |

### Root/misc

| Path | Purpose |
|---|---|
| `install/`, `build/` | colcon outputs (both laptop and Pi have their own). |
| `docs/` | Project notes (including the week-by-week `.odt` log). |
| `~/dev_ws/src/M9X6_hardware/scripts/motor_test.sh` | see above. |

---

## 3. Verified hardware state (as of 2026-09-27, laptop bench)

| Item | State |
|---|---|
| Pico firmware (hardened: timeout-I²C, bus recovery, auto bus GP0/GP1-or-GP2/GP3) | ✅ built on laptop, flashed, boots clean every time, `PONG` works |
| Firmware build on **laptop** | ✅ works: SDK at `~/.pico-sdk/sdk/2.3.0` + ARM gcc in `~/.pico-sdk/toolchain` (VS Code Pico ext cache). `export PICO_SDK_PATH=$HOME/.pico-sdk/sdk/2.3.0` then `cmake -B build . && make -C build -j4` |
| PCA1 (0x40) chip | ✅ answers, 16/16 channel writes OK |
| PCA2 (0x41) chip | ✅ answers, 16/16 channel writes OK |
| **Legs 1–3 servos** (plugged into **PCA2**) | ✅ **move perfectly** — verified by GUI-channel sweeps |
| **Legs 4–6 servos** (plugged into **PCA1**) | ❌ **no motion — PCA1 servo V+ rail not fed.** Chip ACKs (D=OK) but servos need battery V+ on PCA1's green terminal block (or thick jumper from PCA2 V+→PCA1 V+). Logic VCC (3V3) alone is not enough. |
| I²C bus right now | ❌ last check `FOUND_PCA 0` — bus went dead during the PCA1↔PCA2 board swap. Reseat: Pico GP0/GP1 *or* GP2/GP3 (auto-detected) → SDA/SCL, GND common, 3V3→VCC on first board, daisy-chain SDA/SCL/GND/VCC to second. A0 jumper: 0x40 = none, 0x41 = bridged. |
| GUI channel identification (mirror all ON) | ✅ verified mapping used in sweeps: **Leg1 = C31/30/29, Leg2 = C28/27/26, Leg3 = C25/24/23 (all PCA2/0x41)** · **Leg4 = C15/14/13, Leg5 = C12/11/10, Leg6 = C9/8/7 (all PCA1/0x40)** |
| Single-leg walk | ✅ leg 1 walked at 0.25 s/step and **0.12 s/step (2×)** — clean tracking |
| Walk angles (verified good) | stance: femur 70 / tibia 110 · lift: femur 88 / tibia 92 · coxa sweep 75↔105 · home/stand: coxa 90 / femur 70 / tibia 110 |
| TCA9548A + ADS1115 feedback | ❌ physically removed (bench testing). GUI 📡 panel + `F` command dead until re-wired. Everything works open-loop without it. |
| RViz digital twin | ✅ worked on the Pi earlier (real motion ↔ model), driven by commanded `/joint_states` |
| Gazebo sim walking | ✅ stood + walked after the collision/flip campaign (cylinder base collision, foot friction 1.2, kp/kd, PID p=5 d=2, soft-start) |
| Lidar on Pi | ⚠ needs `sllidar_ros2` package installed (not present on laptop) |

---

## 4. Verified channel map

The verified physical map, with mirror ON, is:

| Leg | Board | GUI channels (coxa/femur/tibia) | physical pins after mirror |
|---|---|---|---|
| 1 | PCA1 0x40 | 0 / 1 / 2 | 15 / 14 / 13 |
| 2 | PCA1 0x40 | 3 / 4 / 5 | 12 / 11 / 10 |
| 3 | PCA1 0x40 | 6 / 7 / 8 | 9 / 8 / 7 |
| 4 | PCA2 0x41 | 31 / 30 / 29 | 15 / 14 / 13 |
| 5 | PCA2 0x41 | 28 / 27 / 26 | 3 / 4 / 5 |
| 6 | PCA2 0x41 | 25 / 24 / 23 | 9 / 8 / 7 |

`pico_serial_bridge.py` and the firmware `leg_map` now use this same map. The bridge must be rebuilt after source changes before running `real.launch.py`.

---

## 5. How to run everything

### Firmware (laptop, no Pi needed)

```bash
cd ~/dev_ws/src/M9X6_firmware/hexapodfirmware
export PICO_SDK_PATH=$HOME/.pico-sdk/sdk/2.3.0     # laptop (Pi: export PICO_SDK_PATH=$HOME/pico-sdk)
cmake -B build . && make -C build -j4              # → build/hexapodfirmware.uf2 (+ i2c_scanner.uf2)
# Flash: hold BOOTSEL, plug USB, release → then:
cp build/hexapodfirmware.uf2 /media/$USER/RPI-RP2/ && sync
```

### Motor GUI (bench testing)

```bash
cd ~/dev_ws && ./src/M9X6_hardware/scripts/motor_test.sh
# → open http://localhost:8080
```

### Quick serial sanity (no ROS)

```bash
python3 - <<'EOF'
import serial, time
s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.5, write_timeout=2)
time.sleep(2.5); s.reset_input_buffer()
for c, w in (('P',1.5),('scan',4),('D',6)):
    s.write((c+'\n').encode()); s.flush(); time.sleep(w)
    print(s.read(8000).decode(errors='replace'))
s.close()
EOF
# expect: FOUND_PCA 2, scan shows 0x40+0x41, D shows 32/32 OK
```

### Full walking (hardware)

```bash
ros2 launch M9X6_hardware real.launch.py
# another terminal:
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.03}}" --rate 10
```

### Digital twin + sim

```bash
ros2 launch M9X6_description gazebo.launch.py          # Gazebo sim with gait
rviz2 -d ~/dev_ws/src/M9X6_description/config/display.rviz   # real-robot twin (with real.launch.py running)
```

### Copy laptop changes → Pi

```bash
scp -r ~/dev_ws/src pi4@<pi-ip>:~/dev_ws/       # then on the Pi:
cd ~/dev_ws && colcon build --symlink-install && source install/setup.bash
```
(Note: exclude big junk first — `.vscode/browse.vc.db` copied 1 GB+ last time. `rsync --exclude` is better than scp.)

---

## 6. Known issues / next steps

1. **PCA1 servo power** — feed battery V+ to PCA1's terminal block (legs 4–6 dead until then). Use thick wire.
2. **Re-seat I²C bus** — currently `FOUND_PCA 0` after the board swap; firmware auto-detects GP0/GP1 or GP2/GP3 so just get the wires back and re-check.
3. **Reconcile PICO_CHANNEL_MAP** (§4) before `real.launch.py` runs on hardware.
4. **Calibration is RAM-only** on the Pico — the bridge re-pushes limits every connect (that's the design; keep it).
5. **ADC feedback chain** — re-wire TCA/ADS to GP0/GP1 or GP2/GP3 (I²C is a bus — they can share), re-fill `adc_feedback.yaml` via GUI panel, then true position feedback + closed-loop PID come back.
6. **Walk quality on 6 legs** — tripod timing (groups {1,3,5} vs {2,4,6}), stride/step-height tuning, then body raise (femur/tibia stance offsets per leg).
7. **Autonomy** (planned): cmd_vel from keyboard teleop (done on Pi earlier) → next: RViz goal navigation with the lidar (needs `sllidar_ros2` installed on Pi), then SLAM.

---

## 7. Glossary (channel-space decoder)

- **GUI channel (0–31)**: what the GUI/bridge/`C` command use. PCA1 = 0–15, PCA2 = 16–31.
- **Mirror** (ON): `physical = 15 - (ch % 16)` per board — because both PCA boards are soldered upside-down.
- **`s1`/`s2` raw commands bypass mirror+cal** — for identification only.
- **`D` diagnostic** writes 90° through the mirror path, per-channel OK/FAIL — the go-to health check.
- **Home/stand pose** = coxa 90 / femur 70 / tibia 110 (mechanically locked standing pose after reassembly).
