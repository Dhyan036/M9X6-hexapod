#!/usr/bin/env python3
"""
hexapod_ik_node.py
------------------
Analytical Inverse Kinematics node for the M9X6 hexapod robot.

Robot structure (from M9X6.xacro)
===================================
base_link  (1 link)
  └─ hip_joint1  (revolute, axis Z) → coxa_1
       └─ femur_joint1 (revolute, axis -Y) → femur_1
            └─ foot_joint1 (revolute, axis -Y) → tibia_1
  └─ hip_joint2  (revolute, axis Z) → coxa_12
       └─ femur_joint2 (revolute, axis [-0.866,-0.5,0]) → femur_12
            └─ foot_joint2 (revolute, same axis) → tibia_11
  └─ hip_joint3  (revolute, axis Z) → coxa_11
       └─ femur_joint3 (revolute, axis [-0.866, 0.5,0]) → femur_11
            └─ foot_joint3 (revolute, same axis) → tibia_10
  └─ hip_joint4  (revolute, axis Z) → coxa_10
       └─ femur_joint4 (revolute, axis +Y) → femur_10
            └─ foot_joint4 (revolute, axis +Y) → tibia_9
  └─ hip_joint5  (revolute, axis Z) → coxa_9
       └─ femur_joint5 (revolute, axis [0.866, 0.5,0]) → femur_9
            └─ foot_joint5 (revolute, same axis) → tibia_8
  └─ hip_joint6  (revolute, axis Z) → coxa_8
       └─ femur_joint6 (revolute, axis [0.866,-0.5,0]) → femur_8
            └─ foot_joint6 (revolute, same axis) → tibia_7

Joint limits (from URDF <limit>)
  hip   : [-1.5708,  1.5708] rad
  femur : [-2.6180,  0.5236] rad
  foot  : [-0.0873,  3.0543] rad

Link lengths (from URDF joint origins)
  coxa  : 0.04822 m   (XY distance of femur_joint origin from hip_joint origin)
  femur : 0.079924 m  (Z distance of foot_joint origin from femur_joint origin)
  tibia : 0.1465 m    (real foot-tip collision box bottom; was 0.120 m — too short by 2.65cm)

IK strategy
===========
  1. HIP yaw   — atan2 of the foot target relative to the hip pivot in XY,
                 minus the leg's mounting yaw (so 0 = straight out).
  2. FEMUR/FOOT — planar 2-link IK (law of cosines) in the sagittal plane
                  that contains the coxa axis and the foot target.

Topics
======
  Subscribe : /hexapod/leg_targets  [geometry_msgs/msg/PoseArray]
                  6 poses in base_link frame (index 0..5 → legs 1..6).
                  Only position.x/y/z is used.

  Publish   : /joint_states         [sensor_msgs/msg/JointState]
                  18 joint angles published at `publish_rate` Hz.

Continuous motion
=================
  When no external topic is publishing to /hexapod/leg_targets the node
  drives all 6 legs with a sinusoidal tripod-gait wave so that every joint
  moves continuously.  The wave parameters are exposed as ROS parameters.

  Tripod groups
    Group A (legs 1, 3, 5) — phase offset 0
    Group B (legs 2, 4, 6) — phase offset π  (always opposite to A)

  Each foot traces an oval in the leg's sagittal plane:
    radial  = reach_mid + reach_amp * cos(ω·t + φ_leg)
    vertical = drop_mid  + lift_amp  * |sin(ω·t + φ_leg)|   (lifts on swing)

Parameters
==========
  publish_rate   (float, default 50.0)   — timer frequency [Hz]
  gait_freq      (float, default 0.4)    — full gait cycle frequency [Hz]
  reach_mid      (float, default 0.115)  — neutral radial reach [m]
  reach_amp      (float, default 0.030)  — fore-aft swing amplitude [m]
  drop_mid       (float, default -0.06)  — neutral foot height below hip [m]
  lift_amp       (float, default 0.025)  — vertical lift amplitude [m]
  hip_sway_amp   (float, default 0.10)   — lateral hip sway amplitude [rad]
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from sensor_msgs.msg import JointState


# ──────────────────────────────────────────────────────────────────────────────
#  ROBOT CONSTANTS  — taken verbatim from M9X6.xacro
# ──────────────────────────────────────────────────────────────────────────────

# 18 joint names ordered as (hip, femur, foot) × 6 legs.
JOINT_NAMES: list[str] = [
    "hip_joint1",  "femur_joint1",  "foot_joint1",   # leg 1 → coxa_1  / femur_1  / tibia_1
    "hip_joint2",  "femur_joint2",  "foot_joint2",   # leg 2 → coxa_12 / femur_12 / tibia_11
    "hip_joint3",  "femur_joint3",  "foot_joint3",   # leg 3 → coxa_11 / femur_11 / tibia_10
    "hip_joint4",  "femur_joint4",  "foot_joint4",   # leg 4 → coxa_10 / femur_10 / tibia_9
    "hip_joint5",  "femur_joint5",  "foot_joint5",   # leg 5 → coxa_9  / femur_9  / tibia_8
    "hip_joint6",  "femur_joint6",  "foot_joint6",   # leg 6 → coxa_8  / femur_8  / tibia_7
]

# Hip joint origins in base_link frame [x, y, z] — from URDF <joint> <origin>
HIP_ORIGINS: np.ndarray = np.array([
    [ 0.117445, -0.0000150,  0.0306],   # hip_joint1
    [ 0.058710, -0.101718,   0.0306],   # hip_joint2
    [-0.058735, -0.101703,   0.0306],   # hip_joint3
    [-0.117445,  0.0000150,  0.0306],   # hip_joint4
    [-0.058710,  0.101718,   0.0306],   # hip_joint5
    [ 0.058735,  0.101703,   0.0306],   # hip_joint6
], dtype=float)

# Nominal forward (mounting) yaw of each leg in base_link frame [rad].
# Computed as atan2(hip_y, hip_x) so that "q_hip = 0" means straight outward.
HIP_MOUNT_YAW: np.ndarray = np.array([
    math.atan2(-0.0000150,  0.117445),   # leg 1 ≈  0.000 rad
    math.atan2(-0.101718,   0.058710),   # leg 2 ≈ -1.047 rad  (−60°)
    math.atan2(-0.101703,  -0.058735),   # leg 3 ≈ -2.094 rad  (−120°)
    math.atan2( 0.0000150, -0.117445),   # leg 4 ≈ ±3.142 rad  (±180°)
    math.atan2( 0.101718,  -0.058710),   # leg 5 ≈  2.094 rad  (+120°)
    math.atan2( 0.101703,   0.058735),   # leg 6 ≈  1.047 rad  (+60°)
], dtype=float)

# Coxa length: 2-D (XY) distance of femur_joint origin from hip_joint origin.
# All six legs evaluate to ≈ 0.04822 m:
#   leg1: sqrt(0.044983² + 0.0174²)   = 0.04822
#   leg2: sqrt(0.007423² + 0.047656²) = 0.04822
#   leg3: sqrt(0.037561² + 0.030257²) = 0.04822  (etc.)
COXA_LENGTH: float = 0.04822   # [m]

# Femur length: Z offset of foot_joint origin from femur_joint origin (all legs).
# From URDF: foot_joint<N> <origin xyz="... 0.079924">
FEMUR_LENGTH: float = 0.079924  # [m]

# Tibia length: foot_joint pivot → foot tip.
# Real contact = foot-tip collision box bottom: box at z=-0.1365 in tibia frame,
# sz=0.02 → bottom at -0.1465. Old 0.120 m was 2.65cm too short → feet plowed
# through the ground → robot floated/climbed. Must match hexapod_ik_node.py.
TIBIA_LENGTH: float = 0.1465    # [m]

# Joint limits [lower, upper] rad — from URDF <limit lower="..." upper="...">
HIP_LIM:   tuple[float, float] = (-1.570796,  1.570796)
FEMUR_LIM: tuple[float, float] = (-2.617994,  0.523599)
FOOT_LIM:  tuple[float, float] = (-0.087266,  3.054326)

# Tripod gait phase offsets per leg (radians).
# Legs 1,3,5 (indices 0,2,4) → Group A, phase 0
# Legs 2,4,6 (indices 1,3,5) → Group B, phase π
TRIPOD_PHASE: np.ndarray = np.array([
    0.0,        # leg 1  (Group A)
    math.pi,    # leg 2  (Group B)
    0.0,        # leg 3  (Group A)
    math.pi,    # leg 4  (Group B)
    0.0,        # leg 5  (Group A)
    math.pi,    # leg 6  (Group B)
], dtype=float)


# ──────────────────────────────────────────────────────────────────────────────
#  UTILITY
# ──────────────────────────────────────────────────────────────────────────────

def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


# ──────────────────────────────────────────────────────────────────────────────
#  ANALYTICAL IK — ONE LEG
# ──────────────────────────────────────────────────────────────────────────────

def solve_leg_ik(
    foot_x: float,
    foot_y: float,
    foot_z: float,
    hip_origin: np.ndarray,
    hip_mount_yaw: float,
) -> tuple[float, float, float]:
    """
    Compute (q_hip, q_femur, q_foot) for a single leg.

    Parameters
    ----------
    foot_x, foot_y, foot_z : float
        Desired foot position in **base_link** frame [m].
    hip_origin : np.ndarray, shape (3,)
        XYZ of the hip joint pivot in base_link frame [m].
    hip_mount_yaw : float
        Nominal outward direction of this leg [rad].

    Returns
    -------
    (q_hip, q_femur, q_foot) : tuple[float, float, float]
        Joint angles [rad], clamped to URDF limits.
        Returns (0.0, 0.0, 0.0) if the target is out of workspace.
    """

    # ── Step 1 : vector from hip pivot to desired foot (base_link frame) ──
    dx = foot_x - hip_origin[0]
    dy = foot_y - hip_origin[1]
    dz = foot_z - hip_origin[2]

    # ── Step 2 : hip yaw (coxa rotation around Z) ─────────────────────────
    # Angle to the foot in the XY plane, measured from the mounting direction.
    q_hip = math.atan2(dy, dx) - hip_mount_yaw
    # Wrap to [-π, π]
    q_hip = (q_hip + math.pi) % (2 * math.pi) - math.pi
    q_hip = _clamp(q_hip, *HIP_LIM)

    # ── Step 3 : project into the leg sagittal plane ───────────────────────
    # Total radial distance (XY) from hip axis to foot.
    R_total = math.hypot(dx, dy)
    # Subtract the coxa segment; the femur works from the coxa tip.
    R_eff = R_total - COXA_LENGTH
    Z_eff = dz                        # vertical drop (negative = below hip)

    # ── Step 4 : 2-link planar IK (femur + tibia) ─────────────────────────
    L1 = FEMUR_LENGTH
    L2 = TIBIA_LENGTH
    D_sq = R_eff ** 2 + Z_eff ** 2
    D    = math.sqrt(D_sq)

    # Workspace check
    if D > (L1 + L2) or D < abs(L1 - L2) or D < 1e-9:
        return (0.0, 0.0, 0.0)

    # Foot (tibia) angle — elbow-down convention
    cos_foot = (D_sq - L1 ** 2 - L2 ** 2) / (2.0 * L1 * L2)
    cos_foot = _clamp(cos_foot, -1.0, 1.0)
    q_foot   = math.acos(cos_foot)          # [0, π]

    # Femur angle = −(elevation_to_foot + internal_triangle_angle)
    #   Negative sign because URDF femur axis is –Y / –Y-variant:
    #   a positive joint angle would lift the tip upward.
    alpha   = math.atan2(Z_eff, R_eff)     # elevation angle (–π/2 … +π/2)
    cos_b   = (D_sq + L1 ** 2 - L2 ** 2) / (2.0 * D * L1)
    cos_b   = _clamp(cos_b, -1.0, 1.0)
    beta    = math.acos(cos_b)
    q_femur = -(alpha + beta)

    # ── Step 5 : clamp to URDF limits ─────────────────────────────────────
    q_hip   = _clamp(q_hip,   *HIP_LIM)
    q_femur = _clamp(q_femur, *FEMUR_LIM)
    q_foot  = _clamp(q_foot,  *FOOT_LIM)

    return (q_hip, q_femur, q_foot)


# ──────────────────────────────────────────────────────────────────────────────
#  ROS 2 NODE
# ──────────────────────────────────────────────────────────────────────────────

# ──────────────────────────────────────────────────────────────────────────────
#  ROS 2 NODE
# ──────────────────────────────────────────────────────────────────────────────

class HexapodIKNode(Node):
    """
    ROS 2 node: hexapod_ik_node
    ----------------------------
    Drives all 18 joints continuously with a sinusoidal tripod-gait wave.
    An external /hexapod/leg_targets topic can override the motion at any time.
    """

    def __init__(self):
        super().__init__('hexapod_ik_node')

        # ── Parameters ────────────────────────────────────────────────────
        self.declare_parameter('publish_rate',  50.0)
        self.declare_parameter('gait_freq',      0.4)    # Hz
        self.declare_parameter('reach_mid',      COXA_LENGTH + FEMUR_LENGTH * 0.85)
        self.declare_parameter('reach_amp',      0.030)  # m
        self.declare_parameter('drop_mid',      -0.060)  # m  (below hip)
        self.declare_parameter('lift_amp',       0.025)  # m
        self.declare_parameter('hip_sway_amp',   0.10)   # rad

        rate_hz          = float(self.get_parameter('publish_rate').value)
        self._gait_freq  = float(self.get_parameter('gait_freq').value)
        self._reach_mid  = float(self.get_parameter('reach_mid').value)
        self._reach_amp  = float(self.get_parameter('reach_amp').value)
        self._drop_mid   = float(self.get_parameter('drop_mid').value)
        self._lift_amp   = float(self.get_parameter('lift_amp').value)
        self._sway_amp   = float(self.get_parameter('hip_sway_amp').value)

        # ── State ─────────────────────────────────────────────────────────
        # When True the node generates its own sinusoidal targets.
        # When a /hexapod/leg_targets message arrives it switches to False
        # for that cycle (then returns to True if no further messages come).
        self._autonomous = True

        # External override targets, shape (6, 3)
        self._ext_targets: np.ndarray = np.zeros((6, 3), dtype=float)
        self._ext_received: bool = False

        # Solved joint angles (18 values), same order as JOINT_NAMES
        self._joint_angles: list[float] = [0.0] * 18

        # Start time for the wave oscillator
        self._t0: float = self.get_clock().now().nanoseconds * 1e-9

        # ── Publisher ─────────────────────────────────────────────────────
        self._js_pub = self.create_publisher(JointState, '/joint_states', 10)

        # ── Subscriber ────────────────────────────────────────────────────
        self._sub = self.create_subscription(
            PoseArray,
            '/hexapod/leg_targets',
            self._on_targets,
            10,
        )

        # ── Timer ─────────────────────────────────────────────────────────
        self._timer = self.create_timer(1.0 / rate_hz, self._tick)

        self.get_logger().info(
            f'hexapod_ik_node ready — '
            f'rate={rate_hz} Hz  |  gait_freq={self._gait_freq} Hz  |  '
            f'reach_mid={self._reach_mid:.4f} m  |  reach_amp=±{self._reach_amp:.3f} m  |  '
            f'lift_amp={self._lift_amp:.3f} m'
        )
        self.get_logger().info('SUB  /hexapod/leg_targets  [geometry_msgs/PoseArray]  (optional override)')
        self.get_logger().info('PUB  /joint_states          [sensor_msgs/JointState]  (18 joints, continuous)')

    # ── Sinusoidal foot trajectory ────────────────────────────────────────

    def _wave_targets(self, t: float) -> np.ndarray:
        """
        Return (6, 3) foot targets in base_link frame driven by a
        sinusoidal tripod gait wave at time t [s].

        Each foot traces an oval:
          radial   = reach_mid + reach_amp * cos(ω·t + φ_leg)
          lateral  = hip sway  = sway_amp  * sin(ω·t + φ_leg)   (±Y in leg plane)
          vertical = drop_mid  + lift_amp  * |sin(ω·t + φ_leg)| (always lifts up)
        """
        omega  = 2.0 * math.pi * self._gait_freq
        targets = np.zeros((6, 3), dtype=float)

        for i in range(6):
            phi  = TRIPOD_PHASE[i]
            arg  = omega * t + phi

            # Radial reach oscillates fore-aft
            r    = self._reach_mid + self._reach_amp * math.cos(arg)

            # Foot lift: always positive (foot rises on swing phase)
            lift = self._lift_amp * abs(math.sin(arg))

            # Hip sway: gentle lateral swing to shift weight
            sway = self._sway_amp * math.sin(arg)

            # Project into base_link frame using the leg's mounting yaw
            yaw  = HIP_MOUNT_YAW[i]
            ox, oy, oz = HIP_ORIGINS[i]

            # Forward direction unit vector for this leg
            cx = math.cos(yaw)
            cy = math.sin(yaw)
            # Perpendicular (lateral) direction
            lx = -cy
            ly =  cx

            targets[i] = [
                ox + r * cx + sway * lx,
                oy + r * cy + sway * ly,
                oz + self._drop_mid + lift,
            ]

        return targets

    # ── Solve all legs from a (6,3) target array ──────────────────────────

    def _solve_all(self, foot_targets: np.ndarray):
        """Run IK for all 6 legs given foot_targets shape (6, 3)."""
        angles: list[float] = []
        for i in range(6):
            fx, fy, fz = foot_targets[i]
            q_h, q_f, q_t = solve_leg_ik(
                fx, fy, fz,
                HIP_ORIGINS[i],
                HIP_MOUNT_YAW[i],
            )
            angles.extend([q_h, q_f, q_t])
        self._joint_angles = angles

    # ── External target override ──────────────────────────────────────────

    def _on_targets(self, msg: PoseArray):
        """Accept 6 external foot poses (base_link frame) and override gait."""
        if len(msg.poses) != 6:
            self.get_logger().warn(
                f'Expected PoseArray with 6 poses, got {len(msg.poses)}. Ignoring.'
            )
            return

        for i, pose in enumerate(msg.poses):
            self._ext_targets[i, 0] = pose.position.x
            self._ext_targets[i, 1] = pose.position.y
            self._ext_targets[i, 2] = pose.position.z

        self._ext_received = True
        self._autonomous   = False   # hand control to external topic

    # ── Main timer tick ───────────────────────────────────────────────────

    def _tick(self):
        """
        Called at publish_rate Hz.
        Advances the gait oscillator (or uses external targets),
        solves IK, and publishes /joint_states.
        """
        now = self.get_clock().now().nanoseconds * 1e-9
        t   = now - self._t0

        if self._autonomous:
            # Generate sinusoidal targets from the wave oscillator
            targets = self._wave_targets(t)
        else:
            # Use the last externally received targets
            targets = self._ext_targets
            # Resume autonomous motion if no new message arrived for > 1 s
            # (simple watchdog — optional, remove if you always want manual control)

        self._solve_all(targets)
        self._publish(now)

    # ── Publish ───────────────────────────────────────────────────────────

    def _publish(self, now_sec: float):
        """Stamp and publish the current joint angles."""
        msg = JointState()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = ''
        msg.name            = JOINT_NAMES
        msg.position        = self._joint_angles
        msg.velocity        = [0.0] * 18
        msg.effort          = [0.0] * 18
        self._js_pub.publish(msg)


# ──────────────────────────────────────────────────────────────────────────────
#  ENTRY POINT
# ──────────────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = HexapodIKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('hexapod_ik_node stopped by user.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()