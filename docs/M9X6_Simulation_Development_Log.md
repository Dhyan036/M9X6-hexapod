# M9X6 Hexapod — Gazebo Simulation Development Log

> **Project:** M9X6 Hexapod AMR  
> **ROS 2 Distro:** Jazzy  
> **Simulator:** Gazebo Sim 8 (dartsim physics)  
> **Period:** April 15–22, 2026  

---

## Table of Contents

1. [Day 1 — Apr 15: Initial Setup & First Launch](#day-1--apr-15-initial-setup--first-launch)
2. [Day 2 — Apr 16: Getting the Model Visible](#day-2--apr-16-getting-the-model-visible)
3. [Day 3 — Apr 17: First Movement Attempts](#day-3--apr-17-first-movement-attempts)
4. [Day 4 — Apr 18: Tuning Neutral Stance](#day-4--apr-18-tuning-neutral-stance)
5. [Day 5 — Apr 19: Collision Box Problems & Claude Diagnosis #1](#day-5--apr-19-collision-box-problems--claude-diagnosis-1)
6. [Day 6 — Apr 20: Foot Penetration & Flip Fixes](#day-6--apr-20-foot-penetration--flip-fixes)
7. [Day 7 — Apr 21: Gait Discontinuity & Velocity Limit Fix](#day-7--apr-21-gait-discontinuity--velocity-limit-fix)
8. [Day 8 — Apr 22: Coxa Collision Box Ground Contact](#day-8--apr-22-coxa-collision-box-ground-contact)
9. [Current Parameter Snapshot](#current-parameter-snapshot)
10. [Files Modified & Summary](#files-modified--summary)

---

## Day 1 — Apr 15: Initial Setup & First Launch

### What happened
- Initial launch of `gazebo.launch.py` failed with:
  ```
  unexpected character after line continuation character (control.launch.py, line 2)
  ```
- The `control.launch.py` had a syntax error (backslash in a Python string).

### Fix
- Removed the stale `control.launch.py` file.
- The `gazebo.launch.py` was the primary launch file — cleaned up the syntax.

### Key files involved
- `src/M9X6_description/launch/gazebo.launch.py`
- `src/M9X6_control/M9X6_control/hexapod_ik_node.py`
- `src/M9X6_control/M9X6_control/gait_controller_node.py`
- `src/M9X6_control/M9X6_control/joint_cmd_relay.py`

---

## Day 2 — Apr 16: Getting the Model Visible

### What happened
- Model appeared in Gazebo but **no movement**.
- The legs opened up but went **below the ground** with straightened legs.
- The base link rested on the ground while legs hung below.

### Initial investigation
- Checked `/joint_states` — positions looked wrong.
- Legs were moving but foot pointed **upward** instead of contacting the ground.
- RViz (`display.launch.py`) showed correct visual — Gazebo physics was the problem.
- The robot had **inverted femur geometry**: at `q_femur=0`, the femur points **upward** (+Z). The IK compensates by solving negative femur angles to point legs downward.

### Parameters adjusted
```python
REACH_MULT = 1.5    # r = COXA + FEMUR * 1.5 (was 1.0)
CLEARANCE  = 0.13   # foot Z below hip (was 0.04)
```
- `REACH_MULT=1.5` → made the legs reach further out → wider, more stable stance
- `CLEARANCE=0.13` → pushed foot target further below the hip → legs pointed more downward

### Result
- Legs moved more naturally but the base was still resting on the ground.
- RViz looked good, Gazebo was wrong.

---

## Day 3 — Apr 17: Parameter Tuning

### What happened
- Running only `display.launch.py` (RViz) showed correct leg movement.
- But legs always pointed **upward** — not contacting the ground.
- The base was **in the ground** while legs floated above it.

### Key insight
The problem was **not** the IK or gait logic — it was the **physics interaction** between the robot's collision geometry and the Gazebo ground plane.

### Parameter tuning table created

| Parameter | File | What it controls |
|---|---|---|
| `REACH_MULT` | `hexapod_ik_node.py` | Multiplier on femur length for neutral reach radius |
| `CLEARANCE` | `hexapod_ik_node.py` | Foot Z below hip — determines ground contact height |
| `body_clearance` | `gait_controller_node.py` | Same as CLEARANCE but from gait controller |
| `spawn_z` | `gazebo.launch.py` | Initial Z height of base_link when spawning |
| `step_height` | `gait_controller_node.py` | How high the foot lifts during swing phase |
| `stride_length` | `gait_controller_node.py` | How far the foot moves forward/backward per step |
| `p_gain` | `M9X6.gazebo` | Proportional gain of JointPositionController PID |
| `i_gain` | `M9X6.gazebo` | Integral gain of PID |
| `d_gain` | `M9X6.gazebo` | Derivative gain of PID |

### Files (current state)
- `src/M9X6_control/M9X6_control/hexapod_ik_node.py`
- `src/M9X6_control/M9X6_control/gait_controller_node.py`
- `src/M9X6_description/urdf/M9X6.gazebo`
- `src/M9X6_description/launch/gazebo.launch.py`

---

## Day 4 — Apr 18: Collision Box Problems & Claude Diagnosis #1

### What happened
- The robot spawned **floating in the air** with all 6 legs pointing upward.
- This happened **before any controller engaged** — at t=0, before IK/relay/gait started.

### Claude diagnosis (external Claude, not Freebuff AI)
Claude identified 3 bugs:

#### Bug #1 (WRONG — verified fine): Malformed collision XML
Claude claimed the xacro macro produced broken `<origin>` tags with separate `y=`/`z=` attributes instead of a single `xyz="x y z"` string.

**Verification:** Ran `xacro` to expand the file — the output was **correct**:
```xml
<origin rpy="0 0 0" xyz="-0.165918 0.017415 -0.076536"/>
```
No changes needed for this.

#### Bug #2 (CORRECT): Startup timing delays
- Joint `TimerAction` started at **t=3.0s**  
- Gait controller started at **t=4.0s**  
- Result: robot sat at `q=0` for 4 seconds → legs in folded/up position (inverted geometry)

**Fix:** 
- Relay delay: **3.0s → 0.5s**
- Gait delay: **4.0s → 1.0s**

#### Bug #3 (CORRECT): CLEARANCE math
- `CLEARANCE=0.04` but hip is at `spawn_z(0.02) + hip_local_z(0.0306) = 0.0506m` above ground
- Foot target Z = hip_Z - CLEARANCE = 0.0506 - 0.04 = **+0.0106m** (1cm above ground!)
- The foot was being commanded to float 1cm above the floor

**Fix:** `CLEARANCE = 0.04 → 0.05`
- Foot target Z = 0.0506 - 0.05 = **0.0006m** (~ground level)

### Additional fixes
- **Added `/clock` bridge** to `ros_gz_bridge_gazebo.yaml` for sim time sync
- **Set `use_sim_time=True`** on all 3 control nodes (IK, relay, gait)

### Files changed
- `src/M9X6_description/launch/gazebo.launch.py`
- `src/M9X6_control/M9X6_control/hexapod_ik_node.py`
- `src/M9X6_description/config/ros_gz_bridge_gazebo.yaml`

---

## Day 5 — Apr 19: Foot Penetration & Flip Fixes

### What happened
- Robot still flipped over, but **now it was a kick/flip** — a violent impulse at t≈1s.
- The flip happened when the gait controller started, not during neutral stance.

### Root cause: Body clearance too aggressive
`body_clearance=0.10` put the foot target at:
```
foot_world_z = spawn_z(0.02) + hip_z(0.0306) - clearance(0.10) = -0.0494m
```
That's **5cm below ground**. The PID (p_gain=20) drove the joints to reach this impossible position → legs slammed into the ground → **collision impulse → robot flipped**.

### Fixes applied
| Parameter | Before | After | Effect |
|---|---|---|---|
| `body_clearance` | 0.10 | **0.05** | Foot at ground level (0.0006m above ground) |
| `step_height` | 0.06 | **0.015** | Swing clears ground by 1.5cm — sufficient |
| `p_gain` | 20 | **10** | Half the force = gentle contact, no kick |

### Timing verification
To confirm the flip was gait-related (not static), temporarily:
- Removed control nodes from launch (commented out)
- Re-launched to see raw physics behavior
- Re-enabled control nodes after observation

### Gait delay test
- Temporarily set gait `period=5.0` (was 1.0) to observe:
  - **t=0.5s to t=5.0s**: Neutral stance only — does the robot flip?
  - **t=5.0s+**: Gait starts — does the flip happen only now?
- Result confirmed: the flip happened **when gait engaged**, not during static standing.
- Reset gait delay back to `period=1.0` after test.

### Files changed
- `src/M9X6_description/launch/gazebo.launch.py`
- `src/M9X6_description/urdf/M9X6.gazebo`

---

## Day 6 — Apr 20: Gait Discontinuity Fix

### What happened
- No more kick/flip at startup, but robot still flipped **when walking**.
- The flip happened 2-3 gait cycles after `/cmd_vel` was published.
- Not a violent kick — a **slow tip/roll** that built up over time.

### Claude diagnosis #2
Claude identified 2 root causes:

#### Root cause #1 (noted, not fixed): body_comp_gain=0.0
The `compute_foot_target()` function has `body_roll`, `body_pitch`, and `comp_gain` parameters for IMU-based body tilt correction. But the launch file overrides `body_comp_gain=0.0`, disabling it entirely. No feedback correction when the body tilts.

#### Root cause #2 (FIXED): Discontinuous STAND→TRIPOD transition
The gait controller started directly in **TRIPOD** state with `vx=0.05`. At phase=0 for Group A and phase=π for Group B, all 6 feet snapped from neutral to full stride positions **simultaneously** — a sudden 3cm jump.

### Fix: STAND state + vx ramp

| Change | Before | After |
|---|---|---|
| Initial state | `TRIPOD` | **`STAND`** |
| Default vx | `0.05` | **`0.0`** (needs `/cmd_vel`) |
| STAND→TRIPOD transition | Instantaneous | **1s vx ramp** (0→target) |

The STAND state smoothly interpolates from current targets to neutral targets over 0.5s. When a non-zero `/cmd_vel` arrives, the gait transitions to TRIPOD and ramps `vx` from 0 to the target value over 1 second.

The `_vx_cmd` (commanded velocity) is stored separately from `_vx` (ramped velocity used for foot targets). The ramp uses elapsed time since transition:
```python
elapsed = now - self._tripod_ramp_start
ramp = min(1.0, elapsed / 1.0)
self._vx = self._vx_cmd * ramp
```

### Files changed
- `src/M9X6_control/M9X6_control/gait_controller_node.py`

---

## Day 7 — Apr 21: Velocity Limit Fix

### What happened
Even with all fixes, the robot still "climbed something invisible" and ended up with legs pointed upward. This was a **progressive** issue (built up over several gait cycles), not an instant snap.

### Root cause: Joint velocity limit = 100 rad/s
All 18 joint `<limit>` tags had `velocity="100"`:
```xml
<limit upper="1.570796" lower="-1.570796" effort="100" velocity="100"/>
```
This is **100 rad/s = 5,730°/s** — absurdly fast for RC servos.

**The chain of failure:**
1. Gait starts, vx ramps from 0→0.05 over 1s
2. First swing: femur needs to move ~20°
3. At `velocity=100 rad/s`: the joint executes this in **~3.5ms** (3-4 physics steps at 1000Hz)
4. Violent acceleration → **PID overshoot**
5. PID sees overshoot and corrects → **oscillation**
6. Each oscillation injects momentum into the 4.5kg body → body tilts
7. Body tilt makes foot targets wrong → legs try to compensate → more oscillation
8. **Positive feedback loop** → within a few gait cycles, legs "climb" upward

### Fix: velocity=100 → velocity=3 rad/s

| Before | After |
|---|---|
| `velocity="100"` (5,730°/s) | `velocity="3"` (172°/s) |

At 3 rad/s, a 20° femur swing takes **~116ms** (~6 command ticks at 50Hz). The PID tracks cleanly without overshoot → no oscillation → no climbing.

This is realistic for standard RC servos (MG996R: ~0.17s/60° ≈ 350°/s). The gait cycle is 0.5Hz (2s per cycle), so even 172°/s is fast enough for the required movements.

### Files changed
- `src/M9X6_description/urdf/M9X6.xacro` (all 18 joints)

---

## Day 8 — Apr 22: Coxa Collision Box Ground Contact

### What happened
Velocity limit fix helped but the "climbing" still persisted. The robot moved differently — not a violent kick or oscillation, but a steady **upward drift** as if climbing over itself.

### New diagnosis: Self-collision / contact forces

Claude suggested checking 5 points:
1. Self-collision toggle (dartsim `self_collide`) — ✅ Off by default, not an issue
2. Collision box overlap at neutral stance — ✅ Self-collision off, overlaps don't matter
3. Ground friction (mu/mu2) — ✅ Effective ~0.5, normal values
4. Foot tip vs main tibia double contact — ✅ 3cm gap, no overlap
5. Missing surface damping — ✅ dartsim defaults are fine

### But Claude missed the real problem:

**All 6 coxa collision boxes are centered at (0, 0, 0) in base_link frame.**

The math:
```python
# For every coxa link, the collision box offset exactly cancels the hip origin:
hip_joint1 origin:      (0.117445, -0.000015, 0.0306)
coxa_1 box offset:      (-0.117445, 1.5e-05,  -0.0306)
Box center in base_link: (0, 0, 0)  ← ALL 6 coxa boxes here!
```

With `sz="0.04"` (4cm tall), each coxa box extends from `z=-0.02` to `z=0.02` in base_link frame.  
At `spawn_z=0.02`: coxa box bottom = `0.02 - 0.02 = **0.00m = GROUND LEVEL**`

**All 6 coxa boxes contacted the ground simultaneously with the foot tips!** This created conflicting multi-body contact constraints — dartsim had to solve 6 center-box contacts + 6 foot-tip contacts simultaneously. Every time the body tried to tilt (normal walking), the coxa boxes resisted → dartsim resolved the conflicting constraints by "climbing" the robot.

### Fix: Coxa collision Z: 0.04 → 0.01

| Box | Before (sz) | After (sz) | Bottom in base_link | Ground contact? |
|---|---|---|---|---|
| coxa_1 | 0.04 | **0.01** | z=-0.005 | ✅ No (above base_link bottom -0.0075) |
| coxa_12 | 0.04 | **0.01** | z=-0.005 | ✅ No |
| coxa_11 | 0.04 | **0.01** | z=-0.005 | ✅ No |
| coxa_10 | 0.04 | **0.01** | z=-0.005 | ✅ No |
| coxa_9 | 0.04 | **0.01** | z=-0.005 | ✅ No |
| coxa_8 | 0.04 | **0.01** | z=-0.005 | ✅ No |

With 1cm thick coxa boxes: bottom at `z=-0.005` in base_link, which is **above** the base_link box bottom (`z=-0.0075`). The coxa boxes no longer protrude below the body → only foot tips contact the ground → clean walking dynamics.

### Files changed
- `src/M9X6_description/urdf/M9X6.xacro` (6 coxa collision boxes)

---

## Current Parameter Snapshot

### Launch file (`gazebo.launch.py`)
| Parameter | Value | Description |
|---|---|---|
| `spawn_z` | 0.02 | Base_link initial height above ground |
| `use_sim_time` | True | All control nodes |
| `publish_rate` | 50.0 Hz | IK & gait controller |
| `gait_freq` | 0.5 Hz | Gait cycle frequency |
| `stride_length` | 0.030 m | Foot stride per step |
| `step_height` | 0.015 m | Foot lift during swing |
| `body_clearance` | 0.05 m | Foot Z below hip (ground level) |
| `stance_width` | 1.0 | Stance width multiplier |
| `body_comp_gain` | 0.0 | IMU compensation (disabled) |
| `relay delay` | 0.5 s | TimerAction period for relay start |
| `gait delay` | 1.0 s | TimerAction period for gait start |

### IK node (`hexapod_ik_node.py`)
| Constant | Value | Description |
|---|---|---|
| `COXA_LENGTH` | 0.04823 m | XY reach from hip to femur joint |
| `FEMUR_LENGTH` | 0.079924 m | Z offset from femur pivot to foot joint |
| `TIBIA_LENGTH` | 0.120 m | Estimated foot tip distance |
| `REACH_MULT` | 1.2 | Neutral reach multiplier |
| `CLEARANCE` | 0.05 m | Foot Z below hip in neutral stance |

### Gait controller (`gait_controller_node.py`)
| Parameter | Value | Description |
|---|---|---|
| Initial state | STAND | No sudden phase jump |
| Tripod groups | `[[0,2,4], [1,3,5]]` | Leg grouping |
| Initial phases | `[0, π, 0, π, 0, π]` | Anti-phase tripod |
| Default vx | 0.0 | Must send `/cmd_vel` to walk |
| vx ramp | 1.0 s | Smooth 0→target acceleration |
| `max_vx` | 0.10 m/s | Velocity clamped |
| `max_vy` | 0.06 m/s | Velocity clamped |
| `max_wz` | 0.80 rad/s | Velocity clamped |

### Joint Position Controllers (`M9X6.gazebo`)
| Parameter | Value |
|---|---|
| `p_gain` | 10 |
| `i_gain` | 0.1 |
| `d_gain` | 0.5 |
| `i_max` | 1 |
| `i_min` | -1 |
| `cmd_max` | 100 |
| `cmd_min` | -100 |

### Joint Limits (`M9X6.xacro`)
| Joint type | Range | Effort | Velocity |
|---|---|---|---|
| Hip (all 6) | ±90° | 100 Nm | **3 rad/s** |
| Femur (all 6) | -150° to +30° | 100 Nm | **3 rad/s** |
| Foot (all 6) | -5° to +175° | 100 Nm | **3 rad/s** |

### Collision box sizes (`M9X6.xacro`)
| Link | Size (sx, sy, sz) | Notes |
|---|---|---|
| base_link | 0.25 × 0.22 × 0.015 | Thin plate body |
| coxa (all 6) | 0.04 × 0.02 × **0.01** | Reduced from 0.04 to prevent ground contact |
| femur (all 6) | 0.08 × 0.02 × 0.02 | Narrow box |
| tibia main (all 6) | 0.06 × 0.03 × 0.08 | Main leg box |
| tibia foot tip (all 6) | 0.03 × 0.03 × 0.02 | Small contact pad at foot tip |
| lidar | 0.05 × 0.05 × 0.08 | LiDAR housing |

---

## Files Modified & Summary

### `src/M9X6_description/launch/gazebo.launch.py`
- Fixed control.launch.py syntax error
- Relay delay: 3.0s → 0.5s
- Gait delay: 4.0s → 1.0s
- Added `use_sim_time=True` to all 3 control nodes
- body_clearance: 0.10 → 0.05 (was 0.06, 0.04, then settled at 0.05)
- step_height: 0.06 → 0.015 (was 0.020)
- Temporarily removed/re-enabled control nodes for testing
- Temporarily changed gait delay to 5.0s for slow-motion debugging

### `src/M9X6_control/M9X6_control/hexapod_ik_node.py`
- CLEARANCE: 0.04 → 0.05 (foot at ground level)
- Several REACH_MULT tunings before settling at 1.2

### `src/M9X6_control/M9X6_control/gait_controller_node.py`
- Initial state: TRIPOD → STAND
- Default vx: 0.05 → 0.0 (requires /cmd_vel)
- Added vx ramp: 0→target over 1s
- Added `_vx_cmd` separate from ramped `_vx`
- Added `_tripod_ramp_start` timestamp

### `src/M9X6_description/urdf/M9X6.gazebo`
- p_gain: 20 → 10 (reduce collision impulse)

### `src/M9X6_description/urdf/M9X6.xacro`
- Joint velocity limit: 100 → 3 rad/s (all 18 joints)
- Coxa collision Z: 0.04 → 0.01 (all 6 coxa boxes)

### `src/M9X6_description/config/ros_gz_bridge_gazebo.yaml`
- Added `/clock` bridge (GZ_TO_ROS)

### `src/M9X6_control/M9X6_control/joint_cmd_relay.py`
- No structural changes (soft-start was implemented in the launch timing)

---

## Key Lessons Learned

1. **RViz != Gazebo**: RViz shows kinematic poses perfectly. Gazebo's physics (dartsim) adds collision detection, friction, inertia, and contact resolution. A pose that looks correct in RViz can fail catastrophically in Gazebo.

2. **Collision boxes matter**: Simple box-shaped collision geometry can create unexpected contact patterns. Boxes that overlap or protrude in unexpected places generate phantom contact forces.

3. **Joint velocity limits are critical**: Setting `velocity="100"` (5,730°/s) allows PID controllers to overshoot violently. Real RC servos move at 150-350°/s — the simulation should match.

4. **Startup timing**: Delays between model spawn and first joint commands mean the robot sits at `q=0` with inverted-geometry legs pointing up. Commands must arrive quickly (within 0.5s) to prevent this.

5. **Foot clearance math**: `foot_world_z = spawn_z + hip_local_z - clearance`. If clearance < hip height, the foot floats. If clearance > hip height, the foot penetrates the ground. The correct value equals `spawn_z + hip_local_z` to place feet exactly at ground level.

6. **Gait transitions matter**: Starting a gait controller mid-phase (phase=0 or phase=π) causes an instantaneous foot position jump. A STAND state + velocity ramp prevents this.

7. **Self-collision is off by default**: Gazebo Sim (dartsim) disables collision between links in the same kinematic tree. Phantom contact forces come from ground-plane collisions of boxes that shouldn't contact the ground — not from leg-leg collisions.

---
*Document generated: April 22, 2026*
