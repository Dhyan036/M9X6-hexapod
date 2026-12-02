#!/usr/bin/env python3
"""
pico_serial_bridge.py
---------------------
Serial bridge between ROS 2 and the M9X6 Pico RP2040 firmware.

Subscribes to /joint_commands (sensor_msgs/JointState) and sends servo
angle commands to the Pico over USB serial UART. Also reads servo feedback
from the Pico and publishes real /joint_states.

Firmware protocol (from reference firmware hexapodfirmware.cpp):
  - C<ch> <angle>    Set servo channel (0-31) to angle (0-180) → "OK C%d %d\\n"
  - H                 Home all to 90° → "OK HOME\\n"
  - R                 Report all positions → "POS <32 space-separated ints>\\n"
  - P                 Ping → "<status lines>\\nOK PONG\\n"
  - mirror all        Enable channel mirroring for upside-down boards
  - home              All legs to HOME pose (coxa 90, femur 70, tibia 110)

  Firmware echoes each command: "\\n> <cmd>\\n" before processing.

Pipeline:
  IK node → /joint_commands [JointState] → pico_serial_bridge → USB UART → Pico
  Pico → USB UART → pico_serial_bridge → /joint_states [JointState] (real feedback)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
import serial
import threading
import time
import os
import glob
import yaml

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None

# ── Joint names (must match URDF and hexapod_ik_node exactly) ────────────────
JOINT_NAMES = [
    "hip_joint1",  "femur_joint1",  "foot_joint1",
    "hip_joint2",  "femur_joint2",  "foot_joint2",
    "hip_joint3",  "femur_joint3",  "foot_joint3",
    "hip_joint4",  "femur_joint4",  "foot_joint4",
    "hip_joint5",  "femur_joint5",  "foot_joint5",
    "hip_joint6",  "femur_joint6",  "foot_joint6",
]

# ── Pico channel map ───────────────────────────────────────────────────────
# Channel order: [coxa, femur, tibia] per leg.
#
# IMPORTANT — these are GUI channels (0-31), and the firmware runs with
# PCA1 is mirrored; PCA2 is not mirrored.
#
# The observed wiring, in GUI channel space, is:
#   Legs 1-3: C0..C8 on PCA1
#   Leg 4: C31,C30,C29 on PCA2 (physical channels 15,14,13)
#   Leg 5: C28,C27,C26 on PCA2
#   Leg 6: C25,C24,C23 on PCA2 (hip CH9, foot/femur CH8, tibia CH7)
PICO_CHANNEL_MAP = [
    [ 0,  1,  2],  # leg 1
    [ 3,  4,  5],  # leg 2
    [ 6,  7,  8],  # leg 3
    [31, 30, 29],  # leg 4
    [28, 27, 26],  # leg 5
    [25, 24, 23],  # leg 6
]

# ── ADC pot feedback (ADS1115 behind TCA9548A) ─────────────────────────────
# 5× ADS1115 at 0x48 behind TCA channels 0-4 → 20 analog channels (18 pots + 2
# spare). The firmware `F` command reads all 20 in one scan and prints:
#     FB <raw0> <raw1> ... <raw19>     (TCA-major order: tca0.ain0..ain3, ...)
# The joint → (tca, ain) mapping + raw→degree calibration live in
# config/adc_feedback.yaml (see AdcFeedbackConfig below).
ADC_N_TCA = 5
ADC_N_AIN = 4
ADC_N_CH = ADC_N_TCA * ADC_N_AIN   # 20

# Dead motors, in GUI channel space (0-31), again AFTER mirroring:
#   PCA1 pin 11 (leg 2 femur) → GUI 15 - 11       = 4
#   PCA2 pin 10 (leg 5 tibia) → GUI 16 + 15 - 10   = 21
# (leg 3 tibia was on pin 7 → GUI 8, but was MOVED to pin 6 → GUI 9 —
#  see PICO_CHANNEL_MAP above; pin 7's driver is damaged.)
#
# Currently EMPTY — all 18 channels are active (port testing).
# To disable a motor again, add its GUI channel here, e.g.:
#   DEAD_CHANNELS = {4, 8, 21}
# The GUI slider + bridge both derive from this set, so a motor added
# here is skipped everywhere automatically (no other file to touch).
DEAD_CHANNELS = set()


# ── Servo limits (servo degrees, 0-180, 90 = straight) ──────────────────────
# Loaded from config/servo_limits.yaml and pushed into the Pico firmware as
# `cal <ch> min/max` so over-travel is impossible at the firmware level.

DEFAULT_LIMITS = {
    'coxa':  [60, 120],
    'femur': [50, 160],
    'tibia': [60, 160],
}


def _find_limits_file():
    """Locate servo_limits.yaml (env var → install share → source tree)."""
    candidates = []
    env = os.environ.get('M9X6_LIMITS_FILE')
    if env:
        candidates.append(env)
    if get_package_share_directory is not None:
        try:
            share = get_package_share_directory('M9X6_hardware')
            candidates.append(os.path.join(share, 'config', 'servo_limits.yaml'))
        except Exception:
            pass
    candidates.append('src/M9X6_hardware/config/servo_limits.yaml')
    candidates.append('M9X6_hardware/config/servo_limits.yaml')
    for c in candidates:
        if os.path.isfile(c):
            return c
    return None


class LimitsConfig:
    """Per-(leg, joint) servo limits + calibration offsets, backed by YAML.

    Two separate things live here:
      limits   — {(leg, joint): [min, max]}  hard travel stops (servo °)
      offsets  — {(leg, joint): offset}      zero/center calibration: the
                 firmware adds offset to every commanded angle so that
                 90° commanded == mechanically straight for that joint.
    """

    JOINT_TYPES = ['coxa', 'femur', 'tibia']

    def __init__(self, limits: dict, offsets: dict = None):
        # limits: {(leg, joint_idx): [min, max]} in servo degrees
        self._limits = limits
        # offsets: {(leg, joint_idx): int} degrees, -90..+90, default 0
        self._offsets = offsets if offsets is not None else {}

    @classmethod
    def defaults(cls):
        """Fresh config from built-in defaults only (ignores the YAML file)."""
        limits = {}
        offsets = {}
        for leg in range(1, 7):
            for j in range(3):
                lo, hi = DEFAULT_LIMITS[cls.JOINT_TYPES[j]]
                limits[(leg, j)] = [int(lo), int(hi)]
                offsets[(leg, j)] = 0
        return cls(limits, offsets)

    @classmethod
    def load(cls, path=None):
        """Load limits + offsets from YAML (defaults + per-joint overrides).

        Accepts both list style (`femur: [50, 160]`) and dict style
        (`femur: {min: 50, max: 160}`) in the file.
        """
        path = path or _find_limits_file()
        defaults = dict(DEFAULT_LIMITS)
        overrides = []
        offset_list = []
        if path and os.path.isfile(path):
            try:
                with open(path) as f:
                    cfg = yaml.safe_load(f) or {}
                for k, v in (cfg.get('defaults', {}) or {}).items():
                    if isinstance(v, dict):
                        defaults[k] = [int(v['min']), int(v['max'])]
                    else:
                        defaults[k] = [int(v[0]), int(v[1])]
                overrides = cfg.get('joints', []) or []
                offset_list = cfg.get('offsets', []) or []
            except Exception:
                pass  # fall back to built-in defaults

        limits = {}
        offsets = {}
        for leg in range(1, 7):
            for j in range(3):
                lo, hi = defaults[cls.JOINT_TYPES[j]]
                limits[(leg, j)] = [int(lo), int(hi)]
                offsets[(leg, j)] = 0
        for ov in overrides:
            try:
                limits[(int(ov['leg']), cls.JOINT_TYPES.index(ov['joint']))] = \
                    [int(ov['min']), int(ov['max'])]
            except (KeyError, ValueError):
                continue
        for ov in offset_list:
            try:
                offsets[(int(ov['leg']), cls.JOINT_TYPES.index(ov['joint']))] = \
                    int(ov.get('offset', 0))
            except (KeyError, ValueError):
                continue
        return cls(limits, offsets)

    def save(self, path=None):
        """Persist current limits + offsets back to the YAML file."""
        path = path or _find_limits_file()
        if not path:
            return
        # Resolve symlinks (colcon --symlink-install): writing through the
        # real path keeps the install symlink intact, so the source tree and
        # the install copy never diverge and a later rebuild won't fail with
        # "File exists" on the stale symlink target.
        path = os.path.realpath(path)
        joints = []
        for (leg, j), (lo, hi) in sorted(self._limits.items()):
            joints.append({
                'leg': leg, 'joint': self.JOINT_TYPES[j],
                'min': int(lo), 'max': int(hi),
            })
        offsets = []
        for (leg, j), off in sorted(self._offsets.items()):
            offsets.append({
                'leg': leg, 'joint': self.JOINT_TYPES[j], 'offset': int(off),
            })
        doc = {
            'defaults': {
                t: {'min': DEFAULT_LIMITS[t][0], 'max': DEFAULT_LIMITS[t][1]}
                for t in self.JOINT_TYPES
            },
            'joints': joints,
            'offsets': offsets,
        }
        with open(path, 'w') as f:
            yaml.dump(doc, f, default_flow_style=False, sort_keys=False)

    def __getitem__(self, key):
        return self._limits[key]

    def __setitem__(self, key, value):
        self._limits[key] = value

    def __len__(self):
        return len(self._limits)

    def items(self):
        return self._limits.items()

    def offset(self, key):
        return self._offsets.get(key, 0)

    def set_offset(self, key, value):
        self._offsets[key] = max(-90, min(90, int(value)))

    def offsets_items(self):
        return self._offsets.items()


# Effective-angle ceiling in the firmware. Limits span 0..200 (not 0..180)
# so a joint with a positive zero-offset can still be commanded through its
# full range: commanded 180 + offset 20 = eff 200, instead of being capped at
# commanded 160 (eff 180). Keep in sync with MAX_EFF in hexapodfirmware.cpp.
FIRMWARE_MAX_EFF = 200


def limits_to_cal_cmds(ch: int, lo: int, hi: int, off: int):
    """Build the `cal` commands that push one channel's limits to the Pico.

    Limits in the YAML/GUI are in COMMANDED space (what the user types on a
    slider, 90 = straight). The firmware clamps the EFFECTIVE angle
    (eff = commanded + offset) in set_servo_gui(), so the pushed min/max must
    be shifted by the offset — otherwise a non-zero offset lands the software
    stop exactly `offset` degrees past the mechanical stop (the joint grinds
    into the bind while the GUI keeps commanding past it).

    Returns the full command sequence (widen first, then apply).
    """
    me = FIRMWARE_MAX_EFF
    lo_eff = int(max(0, min(me, lo + off)))
    hi_eff = int(max(0, min(me, hi + off)))
    cmds = [f'cal {ch} min 0', f'cal {ch} max {me}',
            f'cal {ch} min {lo_eff}', f'cal {ch} max {hi_eff}']
    if off:
        cmds.append(f'cal {ch} {int(off)}')
    return cmds


def _find_adc_file():
    """Locate adc_feedback.yaml (env var → install share → source tree)."""
    candidates = []
    env = os.environ.get('M9X6_ADC_FILE')
    if env:
        candidates.append(env)
    if get_package_share_directory is not None:
        try:
            share = get_package_share_directory('M9X6_hardware')
            candidates.append(os.path.join(share, 'config', 'adc_feedback.yaml'))
        except Exception:
            pass
    candidates.append('src/M9X6_hardware/config/adc_feedback.yaml')
    candidates.append('M9X6_hardware/config/adc_feedback.yaml')
    for c in candidates:
        if os.path.isfile(c):
            return c
    return None


def adc_raw_to_deg(cal, raw):
    """2-point linear interpolation raw → servo degrees.

    cal: list of (deg, raw) points. Needs >= 2 points; the result is
    clamped to the calibrated span. Returns None if not calibrated.
    Handles inverted pots (higher voltage = lower angle) automatically.
    """
    if len(cal) < 2 or raw is None:
        return None
    (d1, r1), (d2, r2) = cal[0], cal[1]
    if r2 == r1:
        return None
    deg = d1 + (raw - r1) * (d2 - d1) / (r2 - r1)
    lo, hi = min(d1, d2), max(d1, d2)
    return max(lo, min(hi, deg))


class AdcFeedbackConfig:
    """Per-joint ADC pot map + raw→degree calibration, backed by YAML.

    joints: {(leg, joint_idx): {'tca': int|None, 'ain': int|None,
                                 'cal': [(deg, raw), ...]}}
    Unmapped/uncalibrated joints yield no measurement (None) until the
    user assigns a (tca, ain) and captures >= 2 calibration points in the
    servo GUI's 📡 panel.
    """

    JOINT_TYPES = ['coxa', 'femur', 'tibia']

    def __init__(self, joints: dict):
        self._joints = joints

    @classmethod
    def _blank(cls):
        joints = {}
        for leg in range(1, 7):
            for j in range(3):
                joints[(leg, j)] = {'tca': None, 'ain': None, 'cal': []}
        return joints

    @classmethod
    def load(cls, path=None):
        path = path or _find_adc_file()
        joints = cls._blank()
        if path and os.path.isfile(path):
            try:
                with open(path) as f:
                    cfg = yaml.safe_load(f) or {}
                for item in cfg.get('joints', []) or []:
                    try:
                        leg, jt = int(item['leg']), item['joint']
                        if jt not in cls.JOINT_TYPES:
                            continue
                        j = cls.JOINT_TYPES.index(jt)
                        cal = []
                        for p in (item.get('cal') or []):
                            try:
                                cal.append((float(p['deg']), int(p['raw'])))
                            except (KeyError, TypeError, ValueError):
                                continue
                        joints[(leg, j)] = {
                            'tca': item.get('tca'),
                            'ain': item.get('ain'),
                            'cal': cal,
                        }
                    except (KeyError, ValueError):
                        continue
            except Exception:
                pass
        return cls(joints)

    def save(self, path=None):
        path = path or _find_adc_file()
        if not path:
            return
        # Resolve symlinks BEFORE the atomic os.replace: mkstemp+os.replace
        # would otherwise swap the install symlink for a regular file (breaking
        # colcon --symlink-install and causing 'File exists' on the next build).
        # realpath() makes the replace land on the source file instead.
        path = os.path.realpath(path)
        items = []
        for leg in range(1, 7):
            for j in range(3):
                e = self._joints[(leg, j)]
                items.append({
                    'leg': leg,
                    'joint': self.JOINT_TYPES[j],
                    'tca': e['tca'],
                    'ain': e['ain'],
                    'cal': [{'deg': d, 'raw': r} for d, r in e['cal']],
                })
        doc = {'joints': items}
        # Atomic write (temp + rename): the bridge reloads this file on mtime
        # change and must never read a half-written one.
        import tempfile
        d = os.path.dirname(path) or '.'
        fd, tmppath = tempfile.mkstemp(dir=d, suffix='.yaml')
        try:
            with os.fdopen(fd, 'w') as f:
                yaml.dump(doc, f, default_flow_style=False, sort_keys=False)
            os.replace(tmppath, path)
        except BaseException:
            try:
                os.unlink(tmppath)
            except OSError:
                pass
            raise

    def get(self, key):
        return self._joints[key]

    def set_map(self, key, tca, ain):
        self._joints[key]['tca'] = tca
        self._joints[key]['ain'] = ain

    def add_cal_point(self, key, deg, raw):
        """Append a (deg, raw) point, keeping the most recent two."""
        pts = self._joints[key]['cal'] + [(float(deg), int(raw))]
        self._joints[key]['cal'] = pts[-2:]

    def clear(self, key):
        self._joints[key] = {'tca': None, 'ain': None, 'cal': []}

    def to_list(self):
        """Flat 18-entry view for the GUI: {tca, ain, cal: [[deg, raw]...]}."""
        out = []
        for i in range(18):
            e = self._joints[(i // 3 + 1, i % 3)]
            out.append({'tca': e['tca'], 'ain': e['ain'],
                        'cal': [[d, r] for d, r in e['cal']]})
        return out


# ── Serial port resolution ──────────────────────────────────────────────────

def resolve_serial_port(configured: str) -> str:
    """Return a usable Pico serial device.

    Prefers `configured`, but if that device is absent (the Pico enumerated
    as ttyACM1, or it is plugged into a different USB port / a different
    machine such as a laptop) fall back to the first ttyACM*/ttyUSB* that
    exists — so the same launch parameters work on the Pi4 and on a laptop
    with only the Pico connected.

    Returns `configured` unchanged when nothing is present, so the open()
    error still names the port the user asked for.
    """
    if configured and os.path.exists(configured):
        return configured
    for pattern in ('/dev/ttyACM*', '/dev/ttyUSB*'):
        devices = sorted(glob.glob(pattern))
        if devices:
            return devices[0]
    return configured


class PicoSerialBridge(Node):
    """ROS 2 node that bridges ROS ↔ Pico over USB serial."""

    DEFAULT_PORT = '/dev/ttyACM0'
    BAUDRATE = 115200
    READ_TIMEOUT = 0.05  # seconds

    def __init__(self):
        super().__init__('pico_serial_bridge')

        self.declare_parameter('port', self.DEFAULT_PORT)
        self.declare_parameter('baudrate', self.BAUDRATE)
        self.declare_parameter('auto_reconnect', True)
        self.declare_parameter('adc_feedback_hz', 2.0)
        self.declare_parameter('servo_deadband', 2.0)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value
        self._auto_reconnect = self.get_parameter('auto_reconnect').value
        # The firmware `F` scan blocks the Pico ~45 ms per scan, so cap the
        # effective rate at 4 Hz — above that the movement engine would judder.
        self._adc_hz = min(4.0, max(0.5,
                                    float(self.get_parameter('adc_feedback_hz').value)))
        # Minimum commanded step in degrees: changes smaller than this are
        # not re-sent, so the servo settles instead of micro-correcting
        # CW/CCW every 20ms (hunting under load).
        self._servo_deadband = max(0.0, min(10.0,
                                             float(self.get_parameter('servo_deadband').value)))

        # ── Serial connection ──────────────────────────────────────────────
        # `port` is only a preference: _connect() re-resolves it on every
        # attempt (including auto-reconnect), so the Pico is found wherever
        # it enumerated.
        self._configured_port = port
        self._ser = None
        self._port = port
        self._baud = baud
        self._connected = False
        self._lock = threading.Lock()

        # ── Background reader thread ───────────────────────────────────────
        # The Pico firmware echoes every character and prints a status line
        # per command. If nothing reads that output, the Pico's USB stdio TX
        # fills up, putchar() blocks and the whole firmware freezes. A
        # dedicated reader thread drains it continuously.
        self._reader_thread = None
        self._reader_quit = False
        self._handshaking = False   # pause reader during startup handshakes
        self._last_reconnect_attempt = 0.0

        # ── Servo state ────────────────────────────────────────────────────
        # Current servo positions (degrees) — 32 channels, initialized to 90
        self._servo_positions = [90.0] * 32
        # Last angle actually SENT per channel (None = never) — used by the
        # commanded-step deadband so servos settle instead of hunting.
        self._last_servo_cmd = [None] * 32
        self._servo_lock = threading.Lock()  # protects _servo_positions

        # ── True pot feedback (ADS1115 behind TCA9548A) ────────────────────
        # _adc_raw[20] in TCA-major order, parsed from firmware `F` scans.
        # Per-joint (tca, ain) map + raw→deg calibration from the YAML;
        # reloaded automatically when the file changes (GUI saves updates).
        self._adc_raw = [None] * ADC_N_CH
        self._adc_stamp = 0.0
        self._adc_cfg = AdcFeedbackConfig.load()
        self._adc_cfg_path = _find_adc_file()
        self._adc_cfg_mtime = 0.0
        self._adc_tick = 0

        # ── Response buffer (for reading multi-line responses) ─────────────
        self._read_buf = b''

        # ── Publishers ─────────────────────────────────────────────────────
        self._js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self._meas_pub = self.create_publisher(JointState, '/joint_feedback', 10)
        self._adc_pub = self.create_publisher(Float64MultiArray, '/adc_raw', 10)
        self._diag_pub = self.create_publisher(String, '/pico/diagnostics', 10)

        # ── Subscribers ────────────────────────────────────────────────────
        self.create_subscription(
            JointState, '/joint_commands', self._on_joint_commands, 10)
        # Servo-space stand pose from the gait node (calibrated home). When
        # non-empty, it wins over /joint_commands: the sim-tuned IK cannot
        # reproduce the real robot's homed stance, so STAND/SIT hold the
        # known-good servo pose directly.
        self.create_subscription(
            JointState, '/gait/servo_stand', self._on_servo_stand, 10)
        # Raw firmware commands (from the servo GUI: cal, H, mirror, ...)
        self.create_subscription(
            String, '/pico/raw_cmd', self._on_raw_cmd, 10)

        # Last servo-space stand pose (18 values, or [] when inactive)
        self._stand_servo = []

        # ── Connect ────────────────────────────────────────────────────────
        self._connect()
        if self._connected:
            self._setup_pico()

        # ── Timer: query servo feedback at 10 Hz ───────────────────────────
        self.create_timer(0.1, self._query_feedback)

        self.get_logger().info('pico_serial_bridge ready')
        self.get_logger().info(f'  Port : {port} @ {baud} baud')
        self.get_logger().info(f'  SUB  : /joint_commands [JointState]')
        self.get_logger().info(f'  PUB  : /joint_states [JointState] (real feedback)')

    # ── Serial connection ──────────────────────────────────────────────────

    def _connect(self):
        """Open serial port to Pico."""
        resolved = resolve_serial_port(self._configured_port)
        if resolved != self._port:
            self.get_logger().info(
                f'Port {self._configured_port} not present — using {resolved}')
        self._port = resolved
        try:
            self._ser = serial.Serial(
                port=self._port,
                baudrate=self._baud,
                timeout=self.READ_TIMEOUT,
                write_timeout=0.1,
            )
            # Wait for Pico to reset (it resets on serial connect)
            time.sleep(2.5)
            # Flush startup banners
            self._ser.reset_input_buffer()
            self._read_buf = b''
            self._connected = True
            self._start_reader()
            self.get_logger().info(f'Connected to Pico on {self._port}')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open {self._port}: {e}')
            if not os.path.exists(self._port):
                self.get_logger().error(
                    'No Pico device found — check the USB cable, then run '
                    '`ls /dev/ttyACM* /dev/ttyUSB*`. If the device exists but '
                    'is permission denied, add your user to the dialout group.')
            self._connected = False

    def _disconnect(self):
        """Close serial port and stop the reader thread."""
        self._stop_reader()
        with self._lock:
            if self._ser and self._ser.is_open:
                self._ser.close()
            self._connected = False
            self._ser = None
            self._read_buf = b''
        self.get_logger().warn('Disconnected from Pico')

    # ── Background reader thread ──────────────────────────────────────────
    # The Pico echoes EVERY byte and prints a "\n> <cmd>\n" line per command.
    # If the host never reads this output, the Pico's USB CDC TX fills up and
    # its printf/putchar blocks — freezing the entire firmware (no servos
    # move, writes time out). This thread drains the stream continuously so
    # the Pico never stalls, and captures POS feedback lines as they arrive.

    def _start_reader(self):
        self._reader_quit = False
        self._reader_thread = threading.Thread(
            target=self._read_loop, daemon=True, name='pico-reader')
        self._reader_thread.start()

    def _stop_reader(self):
        self._reader_quit = True
        t = self._reader_thread
        if t and t.is_alive():
            t.join(timeout=2.0)
        self._reader_thread = None

    def _read_loop(self):
        """Drain all serial input; parse POS lines into servo positions.

        All reads happen under `_lock` so this thread and
        `_send_and_wait_for` can never read the port concurrently (which
        could split/steal handshake response bytes).
        """
        while not self._reader_quit:
            if self._handshaking:
                time.sleep(0.002)
                continue
            ser = self._ser
            if ser is None or not ser.is_open:
                time.sleep(0.05)
                continue
            parsed = None   # None = nothing to read; [] = read, no full lines
            try:
                with self._lock:
                    if self._handshaking:
                        continue
                    n = ser.in_waiting
                    if n:
                        chunk = ser.read(n)
                        if chunk:
                            self._read_buf += chunk
                            lines = self._read_buf.split(b'\n')
                            self._read_buf = lines.pop()  # partial line
                            parsed = lines
                        else:
                            parsed = []
            except serial.SerialException as e:
                self.get_logger().error(f'Serial read error: {e}')
                self._connected = False
                break
            if parsed is None:
                time.sleep(0.002)
                continue
            for raw in parsed:
                line = raw.decode(errors='replace').strip()
                if line.startswith('POS'):
                    self._parse_pos_line(line)
                elif line.startswith('FB '):
                    self._parse_fb_line(line)

    def _reconnect(self):
        """Attempt to reconnect to Pico."""
        self._disconnect()
        time.sleep(1.0)
        self._connect()
        if self._connected:
            self._setup_pico()

    def _send(self, cmd: str):
        """Send a command string to the Pico (thread-safe, no waiting)."""
        with self._lock:
            if not self._ser or not self._ser.is_open:
                return False
            try:
                cmd_bytes = (cmd + '\n').encode()
                self._ser.write(cmd_bytes)
                self._ser.flush()
                return True
            except serial.SerialException as e:
                self.get_logger().error(f'Serial write error: {e}')
                self._connected = False
                return False

    def _send_and_wait_for(self, cmd: str, expected: str, timeout: float = 2.0) -> str:
        """
        Send a command and wait for a line containing 'expected' substring.
        Returns the matching line (or empty string on timeout).
        The firmware echoes each command as "\\n> <cmd>\\n" before processing.
        """
        with self._lock:
            if not self._ser or not self._ser.is_open:
                return ''
            # Pause the reader thread so it cannot steal response bytes
            self._handshaking = True
            try:
                # Flush any stale input
                self._ser.reset_input_buffer()
                self._read_buf = b''

                cmd_bytes = (cmd + '\n').encode()
                self._ser.write(cmd_bytes)
                self._ser.flush()

                deadline = time.time() + timeout
                while time.time() < deadline:
                    if self._ser.in_waiting:
                        line = self._ser.readline().decode(errors='replace').strip()
                        if expected in line:
                            return line
                    else:
                        time.sleep(0.005)
                return ''
            except serial.SerialException as e:
                self.get_logger().error(f'Serial error: {e}')
                self._connected = False
                return ''
            finally:
                self._handshaking = False

    # ── Pico setup ─────────────────────────────────────────────────────────

    def _setup_pico(self):
        """Initialize the Pico: mirror PCA1 only, home, apply limits."""
        r = self._send_and_wait_for('mirror 1', 'mirrored', timeout=2.0)
        self.get_logger().info(f'Pico mirror PCA1 only: {r}')

        # Home all to 90°
        r = self._send_and_wait_for('H', 'OK HOME', timeout=2.0)
        self.get_logger().info(f'Pico home: {r}')

        # Push firmware-enforced servo limits (cal min/max per channel)
        self._apply_limits_to_pico()

    def _apply_limits_to_pico(self):
        """Send `cal` commands (min/max + zero offset) from the limits YAML.

        This makes the limits enforceable inside the Pico firmware, so no
        publisher (GUI, IK, gait) can ever over-travel a joint, and the
        per-joint zero offsets are applied so 90° commanded == mechanically
        straight for each calibrated joint.
        """
        limits = LimitsConfig.load()
        cmds = []
        for leg in range(1, 7):
            for joint_type in range(3):
                ch = PICO_CHANNEL_MAP[leg - 1][joint_type]
                if ch in DEAD_CHANNELS:
                    continue
                lo, hi = limits[(leg, joint_type)]
                off = limits.offset((leg, joint_type))
                # Push in EFFECTIVE space (commanded + offset) — the
                # firmware clamps eff in set_servo_gui(), so the raw
                # commanded-space limits would be `offset` degrees wrong.
                cmds.extend(limits_to_cal_cmds(ch, lo, hi, off))
        ok = 0
        for c in cmds:
            if self._send(c):
                ok += 1
        self.get_logger().info(
            f'Pico limits: {ok}/{len(cmds)} cal commands sent')

    def _on_raw_cmd(self, msg: String):
        """Forward an arbitrary command to the Pico (GUI E-stop, cal, ...)."""
        self._send(msg.data)

    def _set_servo(self, channel: int, angle: float):
        """Set a single servo channel to angle (0-180).

        Applies a commanded-step deadband: if the new angle is within
        `servo_deadband` degrees of the last angle actually sent, the write
        is skipped. The servo then holds its position instead of endlessly
        correcting tiny 1° changes (the CW/CCW hunting seen under load).
        """
        if channel in DEAD_CHANNELS:
            return  # skip dead motors
        angle = max(0.0, min(180.0, angle))
        with self._servo_lock:
            last = self._last_servo_cmd[channel]
            if last is not None and abs(angle - last) < self._servo_deadband:
                return  # within deadband — hold, don't re-command
            self._last_servo_cmd[channel] = angle
            self._servo_positions[channel] = angle
        self._send(f'C{channel} {int(round(angle))}')

    # ── Parse POS response ─────────────────────────────────────────────────

    def _parse_pos_line(self, line: str) -> bool:
        """Parse 'POS <32 space-separated ints>'. Returns True if parsed."""
        if not line.startswith('POS'):
            return False
        parts = line.split()
        if len(parts) != 33:  # 'POS' + 32 values
            return False
        with self._servo_lock:
            for i in range(32):
                try:
                    self._servo_positions[i] = float(parts[i + 1])
                except (ValueError, IndexError):
                    pass
        return True

    def _parse_fb_line(self, line: str) -> bool:
        """Parse 'FB <20 space-separated raw ADC ints>'. Returns True if ok."""
        parts = line.split()
        if len(parts) != ADC_N_CH + 1:  # 'FB' + 20 values
            return False
        with self._servo_lock:
            for i in range(ADC_N_CH):
                try:
                    self._adc_raw[i] = float(parts[i + 1])
                except (ValueError, IndexError):
                    pass
        self._adc_stamp = time.time()
        return True

    # ── ROS subscribers ────────────────────────────────────────────────────

    def _on_servo_stand(self, msg: JointState):
        """Cache the gait node's servo-space stand pose (18 values or [])."""
        if msg.position:
            self._stand_servo = [float(v) for v in msg.position[:18]]
        else:
            self._stand_servo = []

    def _on_joint_commands(self, msg: JointState):
        """Receive joint angles from IK node and forward to Pico."""
        if not self._connected:
            return

        # Servo-space stand pose wins over the IK path: the IK's neutral
        # foot targets fold the knee past the real tibia range (tucked
        # legs), so while the gait node holds STAND/SIT we command the
        # calibrated home pose directly. Values are already in servo
        # degrees (0-180, 90 = straight) — no +90 conversion.
        if len(self._stand_servo) == 18:
            for joint_idx, servo_deg in enumerate(self._stand_servo):
                leg_idx = joint_idx // 3
                joint_type = joint_idx % 3
                channel = PICO_CHANNEL_MAP[leg_idx][joint_type]
                self._set_servo(channel, servo_deg)
            return

        pos_map = dict(zip(msg.name, msg.position))

        for joint_idx, name in enumerate(JOINT_NAMES):
            if name not in pos_map:
                continue

            leg_idx = joint_idx // 3
            joint_type = joint_idx % 3  # 0=coxa, 1=femur, 2=tibia

            # Map to Pico channel
            channel = PICO_CHANNEL_MAP[leg_idx][joint_type]

            # Convert radians to degrees (servo space)
            angle_deg = pos_map[name] * 180.0 / 3.14159

            # The IK outputs joint angles relative to mechanical zero.
            # The Pico firmware uses 90° = straight as reference point.
            # Offset: pico_angle = 90 + ik_angle_deg
            pico_angle = 90.0 + angle_deg

            self._set_servo(channel, pico_angle)

    # ── Feedback query ─────────────────────────────────────────────────────

    def _query_feedback(self):
        """Periodically request servo positions and publish real feedback.

        `R` (commanded echo, 10 Hz) and `F` (true pot scan) are both
        fire-and-forget: the background reader thread parses the POS/FB
        lines whenever they arrive, so this never blocks and the serial
        write direction always stays clear. `F` blocks the firmware for
        ~45 ms per scan, so it runs at adc_feedback_hz (default 2 Hz) to
        keep servo smoothness untouched.
        """
        if not self._connected:
            if (self._auto_reconnect
                    and time.time() - self._last_reconnect_attempt > 3.0):
                self._last_reconnect_attempt = time.time()
                self._reconnect()
            return

        self._send('R')
        self._adc_tick += 1
        interval = max(1, int(round(10.0 / max(0.5, self._adc_hz))))
        if self._adc_tick % interval == 0:
            self._send('F')

        # Convert Pico servo angles back to radians and publish
        rad_angles = []
        with self._servo_lock:
            for joint_idx in range(18):
                leg_idx = joint_idx // 3
                joint_type = joint_idx % 3
                channel = PICO_CHANNEL_MAP[leg_idx][joint_type]

                if channel in DEAD_CHANNELS:
                    rad_angles.append(0.0)
                    continue

                servo_deg = self._servo_positions[channel]
                # Reverse the offset: ik_angle = servo_angle - 90
                ik_deg = servo_deg - 90.0
                rad_angles.append(ik_deg * 3.14159 / 180.0)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = rad_angles
        msg.velocity = [0.0] * 18
        msg.effort = [0.0] * 18
        self._js_pub.publish(msg)

        self._publish_measured_feedback()

    def _maybe_reload_adc_cfg(self):
        """Reload adc_feedback.yaml when it changes on disk (GUI saves)."""
        p = self._adc_cfg_path
        if not p:
            return
        try:
            m = os.path.getmtime(p)
        except OSError:
            return
        if m != self._adc_cfg_mtime:
            self._adc_cfg = AdcFeedbackConfig.load()
            self._adc_cfg_mtime = m

    def _publish_measured_feedback(self):
        """Publish true pot-measured joint angles + raw ADC snapshot.

        /joint_feedback [JointState] — measured angles in radians (same
            names/convention as /joint_states), NaN where a joint is not
            yet mapped/calibrated.
        /adc_raw [Float64MultiArray] — all 20 raw ADC values (NaN if never
            read) for the GUI's discovery panel.
        """
        self._maybe_reload_adc_cfg()

        arr = Float64MultiArray()
        with self._servo_lock:
            arr.data = [float(v) if v is not None else float('nan')
                        for v in self._adc_raw]
        self._adc_pub.publish(arr)

        if self._adc_stamp == 0.0:
            return
        with self._servo_lock:
            snapshot = list(self._adc_raw)

        rad = []
        for joint_idx in range(18):
            leg, jt = joint_idx // 3 + 1, joint_idx % 3
            e = self._adc_cfg.get((leg, jt))
            deg = None
            if e['tca'] is not None and e['ain'] is not None and len(e['cal']) >= 2:
                ch = e['tca'] * ADC_N_AIN + e['ain']
                if ch < len(snapshot) and snapshot[ch] is not None:
                    deg = adc_raw_to_deg(e['cal'], snapshot[ch])
            rad.append((deg - 90.0) * 3.14159 / 180.0 if deg is not None
                       else float('nan'))

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = rad
        msg.velocity = [0.0] * 18
        msg.effort = [0.0] * 18
        self._meas_pub.publish(msg)

    # ── Cleanup ────────────────────────────────────────────────────────────

    def destroy_node(self):
        # Home servos before disconnecting (relax to 90°)
        if self._connected:
            self._send('H')
            time.sleep(0.3)
        self._disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PicoSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('pico_serial_bridge stopped.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
