#!/usr/bin/env python3
"""
servo_gui.py
------------
Web-based servo control GUI for the M9X6 hexapod.

Runs a tiny HTTP server (stdlib only — no Flask) + a ROS 2 node. The robot
pipeline (pico_serial_bridge) must be running; this node publishes joint
angles to /joint_commands exactly like the IK node, so the bridge forwards
them to the Pico.

Open the GUI from any browser on the network:
    http://m9x6-pi.local:8080

Features
--------
- Slider + numeric angle input for all 18 servos (servo degrees, 90 = straight)
- Live feedback readout from /joint_states (bridge publishes real servo angles)
- Per-joint min/max limits — enforced in the Pico firmware via `cal` commands
- Pose presets: HOME / STAND / SIT / LIFT / CROUCH / ALL 90°
- E-STOP (sends `H` to the Pico → all servos home to 90°)
- Dead-motor channels shown and disabled

Launch (on the Pi4, instead of real.launch.py when you want manual control):
    ros2 launch M9X6_hardware servo_gui.launch.py
"""

import json
import math
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from .pico_serial_bridge import (ADC_N_AIN, ADC_N_TCA, DEAD_CHANNELS,
                                 JOINT_NAMES, PICO_CHANNEL_MAP,
                                 AdcFeedbackConfig, LimitsConfig,
                                 limits_to_cal_cmds)

# ── Constants ────────────────────────────────────────────────────────────────
HOST = '0.0.0.0'          # reachable from any machine on the network
PORT = 8080
PUB_RATE = 10.0           # Hz — how often commanded angles are published
DEG2RAD = math.pi / 180.0

# Pose presets in servo degrees (same values as the Pico firmware pose tables)
PRESETS = {
    'home':    [90, 70, 110],
    'stand':   [90, 135, 100],
    'sit':     [90, 70, 160],
    'lift':    [90, 160, 60],
    'crouch':  [90, 100, 130],
}


def servo_to_rad(deg: float) -> float:
    """Servo degrees (0-180, 90=straight) → joint radians (IK convention)."""
    return (deg - 90.0) * DEG2RAD


def rad_to_servo(rad: float) -> float:
    """Joint radians → servo degrees."""
    return 90.0 + rad / DEG2RAD


def lan_ip() -> str:
    """Best-effort local network address for the browse hint.

    A UDP `connect` picks a route without sending any packet, so this is
    instant and works with no internet. Falls back to loopback.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(('8.8.8.8', 80))
        return sock.getsockname()[0]
    except OSError:
        return '127.0.0.1'
    finally:
        sock.close()


class ServoGuiNode(Node):
    """ROS 2 side of the GUI: publishes /joint_commands, reads /joint_states."""

    def __init__(self):
        super().__init__('servo_gui')

        # ── Joint / channel bookkeeping ───────────────────────────────────
        self.joint_names = list(JOINT_NAMES)
        self.channels = [PICO_CHANNEL_MAP[i // 3][i % 3] for i in range(18)]
        self.dead = [c in DEAD_CHANNELS for c in self.channels]

        # ── State (guarded by self._lock) ─────────────────────────────────
        self._lock = threading.Lock()
        self._cmd = [90.0] * 18                  # commanded servo degrees
        self._act = [None] * 18                  # commanded-echo degrees
        self._act_stamp = 0.0                    # last /joint_states time
        self._meas = [None] * 18                 # true pot-measured degrees
        self._meas_stamp = 0.0                   # last /joint_feedback time
        self._adc_raw = [None] * 20              # 20 raw pot values
        self._adc_stamp = 0.0                    # last /adc_raw time
        self._adc_cfg = AdcFeedbackConfig.load()

        # ── Limits (servo degrees, keyed (leg, joint)) ────────────────────
        self.limits = {}                         # {(leg, joint): [min, max]}
        self._load_limits()

        # ── Publishers / subscribers ──────────────────────────────────────
        self._js_pub = self.create_publisher(JointState, '/joint_commands', 10)
        self._raw_pub = self.create_publisher(String, '/pico/raw_cmd', 10)
        self.create_subscription(
            JointState, '/joint_states', self._on_joint_states, 10)
        self.create_subscription(
            JointState, '/joint_feedback', self._on_joint_feedback, 10)
        self.create_subscription(
            Float64MultiArray, '/adc_raw', self._on_adc_raw, 10)

        # ── Continuous publish loop (keeps servos at commanded angles) ────
        self.create_timer(1.0 / PUB_RATE, self._publish)

        # ── Calibration sweep state ───────────────────────────────────────
        self._sweep = None   # {idx, dir, lo, hi, speed, last}
        self.create_timer(0.05, self._sweep_tick)

        self.get_logger().info(
            f'servo_gui ready — open http://localhost:{PORT} '
            f'(or http://{lan_ip()}:{PORT} from the network)')

    # ── Limits ───────────────────────────────────────────────────────────

    def _load_limits(self):
        """Load per-joint limits from servo_limits.yaml."""
        cfg = LimitsConfig.load()
        with self._lock:
            self.limits = cfg
        self.get_logger().info(
            f'servo limits loaded ({len(cfg)} joints)')

    def save_limits(self):
        """Persist current limits back to servo_limits.yaml."""
        self.limits.save()

    # ── ROS callbacks ────────────────────────────────────────────────────

    def _on_joint_states(self, msg: JointState):
        """Track the commanded-echo angles reported by the bridge."""
        pos_map = dict(zip(msg.name, msg.position))
        with self._lock:
            for i, name in enumerate(self.joint_names):
                if name in pos_map:
                    self._act[i] = round(rad_to_servo(pos_map[name]), 1)
            self._act_stamp = time.time()

    def _on_joint_feedback(self, msg: JointState):
        """Track TRUE pot-measured angles from /joint_feedback.

        NaN means that joint isn't mapped/calibrated yet — keep None so the
        UI falls back to the commanded echo for that joint.
        """
        pos_map = dict(zip(msg.name, msg.position))
        with self._lock:
            for i, name in enumerate(self.joint_names):
                if name in pos_map:
                    v = pos_map[name]
                    self._meas[i] = (round(rad_to_servo(v), 1)
                                     if not math.isnan(v) else None)
            self._meas_stamp = time.time()

    def _on_adc_raw(self, msg: Float64MultiArray):
        """Track the 20 raw pot values for the discovery panel."""
        with self._lock:
            for i, v in enumerate(msg.data[:20]):
                self._adc_raw[i] = None if math.isnan(v) else round(v, 1)
            self._adc_stamp = time.time()

    def _publish(self):
        """Publish commanded angles to /joint_commands (IK format: radians)."""
        with self._lock:
            cmd = list(self._cmd)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = [servo_to_rad(v) for v in cmd]
        msg.velocity = [0.0] * 18
        msg.effort = [0.0] * 18
        self._js_pub.publish(msg)

    # ── Actions from the web UI ──────────────────────────────────────────

    def set_servo(self, leg: int, joint: int, deg: float):
        """Clamp and store one commanded angle (leg 1-6, joint 0-2)."""
        idx = (leg - 1) * 3 + joint
        lo, hi = self.limits[(leg, joint)]
        deg = round(max(lo, min(hi, float(deg))), 1)
        with self._lock:
            self._cmd[idx] = deg
        self._publish()
        return deg

    def jog_servo(self, leg: int, joint: int, delta: float):
        """Move a joint by a small delta (slow fine positioning for cal)."""
        idx = (leg - 1) * 3 + joint
        with self._lock:
            cur = self._cmd[idx]
        return self.set_servo(leg, joint, cur + delta)

    # ── Calibration ─────────────────────────────────────────────────────

    def set_offset(self, leg: int, joint: int, offset: float):
        """Set zero/center calibration offset for one joint.

        offset = (commanded angle at which the link is mechanically straight)
        − 90. E.g. straight at commanded 110° → offset = +20. The firmware
        applies eff = commanded + offset, so 90° commanded == mechanically
        straight. Pushed to the Pico immediately and saved to the YAML.
        """
        off = int(max(-90, min(90, round(offset))))
        with self._lock:
            self.limits.set_offset((leg, joint), off)
        ch = self.channels[(leg - 1) * 3 + joint]
        if ch not in DEAD_CHANNELS:
            self._raw_pub.publish(String(data=f'cal {ch} {off}'))
        try:
            self.save_limits()
        except Exception as e:
            self.get_logger().error(f'Failed to save offsets: {e}')
        return off

    def _current_pos(self, idx: int):
        """Position to record limits from: the true pot-measured angle when
        it's fresh (< 3 s old), otherwise the commanded angle.

        Returns (angle, source) — source is 'measured' or 'commanded'.
        Measured wins because at the mechanical stop the commanded angle
        keeps climbing past where the joint actually is — recording a limit
        from the over-run command would push the software stop past the bind.
        """
        with self._lock:
            if self._meas[idx] is not None and \
                    time.time() - self._meas_stamp < 3.0:
                return self._meas[idx], 'measured'
            return self._cmd[idx], 'commanded'

    def set_min_here(self, leg: int, joint: int, margin: float = 5.0):
        """Record a minimum stop `margin` degrees INSIDE the current position.

        The physical bind point is where the joint just starts to grind;
        the software limit is placed `margin` degrees away from it (inward),
        so the servo is never commanded into the mechanical stop:
            new_min = current_position + margin
        Uses the true pot-measured angle when available (the commanded angle
        over-runs the stop while the joint is binding). Margin is clamped to
        0..15°. Returns the effective new min.
        """
        cur, src = self._current_pos((leg - 1) * 3 + joint)
        lo, hi = self.limits[(leg, joint)]
        new_min = min(hi, cur + max(0.0, min(15.0, margin)))
        self.set_limits([{'leg': leg, 'joint': joint,
                          'min': new_min, 'max': hi}])
        return int(round(new_min)), src

    def set_max_here(self, leg: int, joint: int, margin: float = 5.0):
        """Record a maximum stop `margin` degrees INSIDE the current position.

        new_max = current_position - margin (clamped 0..15°, never below lo).
        Uses the true pot-measured angle when available (the commanded angle
        over-runs the stop while the joint is binding). Returns the effective
        new max.
        """
        cur, src = self._current_pos((leg - 1) * 3 + joint)
        lo, hi = self.limits[(leg, joint)]
        new_max = max(lo, cur - max(0.0, min(15.0, margin)))
        self.set_limits([{'leg': leg, 'joint': joint,
                          'min': lo, 'max': new_max}])
        return int(round(new_max)), src

    def release_limits(self, leg: int, joint: int):
        """Temporarily widen one joint to 0-180° so stops can be found.

        Pushed to the Pico but NOT saved to YAML — the saved limits stay
        intact, so a reboot restores the protective stops even if the user
        forgets to re-apply them.
        """
        return self.set_limits([{'leg': leg, 'joint': joint,
                                 'min': 0, 'max': 180}], persist=False)

    def start_sweep(self, leg: int, joint: int, speed: float = 12.0):
        """Begin slowly oscillating one joint between its limits."""
        idx = (leg - 1) * 3 + joint
        with self._lock:
            lo, hi = self.limits[(leg, joint)]
            cur = self._cmd[idx]
        direction = 1 if (hi - cur) >= (cur - lo) else -1
        self._sweep = {'idx': idx, 'dir': direction, 'lo': lo, 'hi': hi,
                       'speed': max(1.0, float(speed)), 'last': time.time()}
        return True

    def stop_sweep(self):
        """Stop the calibration sweep."""
        self._sweep = None

    def _sweep_tick(self):
        """Advance the sweeping joint a little every 50 ms."""
        s = self._sweep
        if not s:
            return
        now = time.time()
        dt = min(0.5, now - s['last'])
        s['last'] = now
        with self._lock:
            cur = self._cmd[s['idx']]
            nxt = cur + s['dir'] * s['speed'] * dt
            if nxt >= s['hi']:
                nxt, s['dir'] = float(s['hi']), -1
            elif nxt <= s['lo']:
                nxt, s['dir'] = float(s['lo']), 1
            self._cmd[s['idx']] = round(nxt, 1)
        self._publish()

    def apply_preset(self, name: str):
        """Set all 18 joints to a preset pose (or 'all90')."""
        if name == 'all90':
            vals = [90.0] * 18
        elif name in PRESETS:
            p = PRESETS[name]
            vals = [p[j % 3] for j in range(18)]
        else:
            return False
        with self._lock:
            for i in range(18):
                leg, joint = i // 3 + 1, i % 3
                lo, hi = self.limits[(leg, joint)]
                self._cmd[i] = round(max(lo, min(hi, vals[i])), 1)
        self._publish()
        return True

    def set_limits(self, new_limits: list, persist: bool = True):
        """
        Update limits, push them to the Pico firmware (cal min/max per
        channel) and persist to the YAML file.
        new_limits: [{leg, joint, min, max}, ...]
        persist=False → push to Pico only (used by the temporary 0-180°
        unlock so the saved YAML keeps the real limits for next boot).
        """
        with self._lock:
            for item in new_limits:
                leg, joint = int(item['leg']), int(item['joint'])
                lo, hi = float(item['min']), float(item['max'])
                lo, hi = min(lo, hi), max(lo, hi)
                lo = max(0.0, min(180.0, lo))
                hi = max(0.0, min(180.0, hi))
                self.limits[(leg, joint)] = [round(lo), round(hi)]
                # Clamp current commanded value into the new range
                idx = (leg - 1) * 3 + joint
                self._cmd[idx] = round(max(lo, min(hi, self._cmd[idx])), 1)

        self._push_limits_to_pico()
        if persist:
            try:
                self.save_limits()
            except Exception as e:
                self.get_logger().error(f'Failed to save limits: {e}')
        return True

    def _push_limits_to_pico(self):
        """Send `cal` commands to the Pico for every channel.

        Order matters: the firmware rejects `cal <ch> min <n>` when n is
        greater than the currently stored max ("set max first"). So each
        channel is first widened to the full 0-180 range, then the real
        min/max are applied — this always succeeds, whichever direction
        the limits moved.
        """
        with self._lock:
            snap = {(leg, j): list(lo_hi)
                    for (leg, j), lo_hi in self.limits.items()}
            off_snap = {k: self.limits.offset(k) for k in snap}
        cmds = []
        for leg in range(1, 7):
            for joint in range(3):
                ch = PICO_CHANNEL_MAP[leg - 1][joint]
                if ch in DEAD_CHANNELS:
                    continue
                lo, hi = snap[(leg, joint)]
                off = off_snap[(leg, joint)]
                # Effective-space conversion (see limits_to_cal_cmds): the
                # firmware clamps eff = commanded + offset, so the pushed
                # min/max must be shifted by the offset to match what the
                # user sees on the sliders.
                cmds += limits_to_cal_cmds(ch, lo, hi, off)
        for c in cmds:
            self._raw_pub.publish(String(data=c))

    def emergency_stop(self):
        """Home all servos to 90° immediately (firmware `H`)."""
        self._raw_pub.publish(String(data='H'))
        with self._lock:
            self._cmd = [90.0] * 18
        self._publish()

    def reset_limits(self):
        """Restore built-in defaults, push to Pico, and save."""
        with self._lock:
            self.limits = LimitsConfig.defaults()
            self._cmd = [90.0] * 18
        self._push_limits_to_pico()
        try:
            self.save_limits()
        except Exception as e:
            self.get_logger().error(f'Failed to save limits: {e}')
        self._publish()
        return True

    def raw_cmd(self, cmd: str):
        """Forward an arbitrary firmware command to the Pico."""
        self._raw_pub.publish(String(data=cmd))

    # ── ADC pot feedback (map + calibrate) ──────────────────────────────

    def adc_map_set(self, leg: int, joint: int, tca: int, ain: int):
        """Assign a joint to one of the 20 ADC channels and save."""
        tca, ain = int(tca), int(ain)
        if not (0 <= tca < ADC_N_TCA and 0 <= ain < ADC_N_AIN):
            raise ValueError(f'tca 0-{ADC_N_TCA - 1}, ain 0-{ADC_N_AIN - 1}')
        with self._lock:
            self._adc_cfg.set_map((leg, joint), tca, ain)
            self._adc_cfg.save()
        return True

    def adc_capture_point(self, leg: int, joint: int):
        """Capture the raw value of this joint's pot at its current angle.

        Uses the joint's current commanded angle + the latest raw from its
        assigned ADC channel. Two points → the bridge interpolates raw→deg.
        """
        with self._lock:
            e = self._adc_cfg.get((leg, joint))
            if e['tca'] is None or e['ain'] is None:
                raise ValueError('map this joint to a TCA/AIN first')
            ch = e['tca'] * ADC_N_AIN + e['ain']
            raw = self._adc_raw[ch] if ch < len(self._adc_raw) else None
            cmd_deg = self._cmd[(leg - 1) * 3 + joint]
            if raw is None:
                raise ValueError('no ADC data yet — is the bridge running?')
            self._adc_cfg.add_cal_point((leg, joint), cmd_deg, raw)
            pts = len(self._adc_cfg.get((leg, joint))['cal'])
            self._adc_cfg.save()
        return {'deg': cmd_deg, 'raw': raw, 'points': pts}

    def adc_clear(self, leg: int, joint: int):
        """Remove the joint's ADC map + calibration and save."""
        with self._lock:
            self._adc_cfg.clear((leg, joint))
            self._adc_cfg.save()
        return True

    # ── State snapshot for the web UI ────────────────────────────────────

    def get_state(self) -> dict:
        with self._lock:
            return {
                'cmd': list(self._cmd),
                'act': list(self._act),
                'meas': list(self._meas),
                'adc': list(self._adc_raw),
                'adc_map': self._adc_cfg.to_list(),
                'lim': [list(self.limits[(i // 3 + 1, i % 3)])
                        for i in range(18)],
                'off': [self.limits.offset((i // 3 + 1, i % 3))
                        for i in range(18)],
                'ch': list(self.channels),
                'dead': list(self.dead),
                'sweep': self._sweep is not None,
                'feedback_age': time.time() - self._act_stamp
                if self._act_stamp else None,
                'meas_age': time.time() - self._meas_stamp
                if self._meas_stamp else None,
            }


# ── HTTP server ──────────────────────────────────────────────────────────────

class GuiHandler(BaseHTTPRequestHandler):
    """Serves the GUI page and the JSON API."""

    node: ServoGuiNode = None          # set by main()
    server_version = 'M9X6-GUI/1.0'

    # ── helpers ──────────────────────────────────────────────────────────

    def _send_json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self) -> dict:
        length = int(self.headers.get('Content-Length', 0))
        if length <= 0:
            return {}
        return json.loads(self.rfile.read(length).decode())

    def log_message(self, fmt, *args):
        return  # keep console quiet — errors still surface in the GUI

    # ── routing ──────────────────────────────────────────────────────────

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            body = PAGE_HTML.encode()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == '/api/state':
            self._send_json(self.node.get_state())
        else:
            self._send_json({'error': 'not found'}, 404)

    def do_POST(self):
        n = self.node
        data = self._read_json()
        try:
            if self.path == '/api/servo':
                deg = n.set_servo(int(data['leg']), int(data['joint']),
                                  float(data['deg']))
                self._send_json({'ok': True, 'deg': deg})
            elif self.path == '/api/preset':
                ok = n.apply_preset(str(data['name']))
                self._send_json({'ok': ok})
            elif self.path == '/api/limits':
                n.set_limits(data['limits'])
                self._send_json({'ok': True})
            elif self.path == '/api/reset_limits':
                n.reset_limits()
                self._send_json({'ok': True})
            elif self.path == '/api/estop':
                n.emergency_stop()
                self._send_json({'ok': True})
            elif self.path == '/api/raw':
                n.raw_cmd(str(data['cmd']))
                self._send_json({'ok': True})
            elif self.path == '/api/jog':
                deg = n.jog_servo(int(data['leg']), int(data['joint']),
                                  float(data['delta']))
                self._send_json({'ok': True, 'deg': deg})
            elif self.path == '/api/offset':
                off = n.set_offset(int(data['leg']), int(data['joint']),
                                   float(data['offset']))
                self._send_json({'ok': True, 'offset': off})
            elif self.path == '/api/set_min':
                m, src = n.set_min_here(int(data['leg']), int(data['joint']),
                                        float(data.get('margin', 5.0)))
                self._send_json({'ok': True, 'min': m, 'src': src})
            elif self.path == '/api/set_max':
                m, src = n.set_max_here(int(data['leg']), int(data['joint']),
                                        float(data.get('margin', 5.0)))
                self._send_json({'ok': True, 'max': m, 'src': src})
            elif self.path == '/api/release':
                n.release_limits(int(data['leg']), int(data['joint']))
                self._send_json({'ok': True})
            elif self.path == '/api/sweep':
                if data.get('on'):
                    n.start_sweep(int(data['leg']), int(data['joint']),
                                  float(data.get('speed', 12.0)))
                else:
                    n.stop_sweep()
                self._send_json({'ok': True})
            elif self.path == '/api/adc/map':
                n.adc_map_set(int(data['leg']), int(data['joint']),
                              int(data['tca']), int(data['ain']))
                self._send_json({'ok': True})
            elif self.path == '/api/adc/cal':
                r = n.adc_capture_point(int(data['leg']), int(data['joint']))
                self._send_json({'ok': True, **r})
            elif self.path == '/api/adc/clear':
                n.adc_clear(int(data['leg']), int(data['joint']))
                self._send_json({'ok': True})
            else:
                self._send_json({'error': 'not found'}, 404)
        except (KeyError, ValueError, TypeError) as e:
            self._send_json({'error': f'bad request: {e}'}, 400)


# ── The web page ─────────────────────────────────────────────────────────────

PAGE_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>M9X6 Servo Control</title>
<style>
  :root {
    --bg: #0b0f14; --panel: #121a24; --panel2: #0e1520;
    --edge: #223044; --text: #d7e3f4; --dim: #6b7d95;
    --coxa: #22d3ee; --femur: #fb923c; --tibia: #4ade80;
    --danger: #ef4444; --ok: #22c55e; --warn: #eab308;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: radial-gradient(1200px 600px at 50% -10%, #16222f 0%, var(--bg) 60%);
    color: var(--text); font: 14px/1.45 "Segoe UI", system-ui, sans-serif;
    padding: 18px; min-height: 100vh;
  }
  header {
    display: flex; align-items: center; gap: 14px; flex-wrap: wrap;
    margin-bottom: 16px;
  }
  h1 { font-size: 20px; letter-spacing: 1px; }
  h1 b { color: var(--coxa); }
  .status { display: flex; align-items: center; gap: 8px; font-size: 12px;
    color: var(--dim); padding: 6px 12px; border: 1px solid var(--edge);
    border-radius: 999px; background: var(--panel); }
  .dot { width: 9px; height: 9px; border-radius: 50%; background: var(--dim); }
  .dot.ok { background: var(--ok); box-shadow: 0 0 8px var(--ok); }
  .dot.dead { background: var(--danger); box-shadow: 0 0 8px var(--danger); }
  .estop { margin-left: auto; background: linear-gradient(#ff5a4e, #d92d20);
    color: #fff; border: none; border-radius: 10px; padding: 10px 22px;
    font-size: 15px; font-weight: 700; letter-spacing: 1px; cursor: pointer;
    box-shadow: 0 4px 18px rgba(239,68,68,.35); transition: transform .1s; }
  .estop:hover { transform: scale(1.04); }
  .estop:active { transform: scale(.96); }
  .presets { display: flex; gap: 8px; flex-wrap: wrap; margin-bottom: 16px; }
  .presets button {
    background: var(--panel); color: var(--text); border: 1px solid var(--edge);
    border-radius: 8px; padding: 8px 16px; cursor: pointer; font-size: 13px;
    transition: all .15s; text-transform: uppercase; letter-spacing: .5px; }
  .presets button:hover { border-color: var(--coxa); color: var(--coxa);
    box-shadow: 0 0 12px rgba(34,211,238,.15); }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(330px, 1fr));
    gap: 14px; }
  .card { background: var(--panel); border: 1px solid var(--edge);
    border-radius: 12px; padding: 14px; }
  .card h2 { font-size: 14px; margin-bottom: 10px; display: flex;
    align-items: center; gap: 8px; }
  .card h2 .ch { color: var(--dim); font-weight: 400; font-size: 12px; }
  .badge { font-size: 10px; padding: 2px 8px; border-radius: 999px;
    background: #3b0d0d; color: var(--danger); border: 1px solid var(--danger); }
  .row { margin-bottom: 12px; }
  .row.dead { opacity: .45; }
  .row .lbl { display: flex; justify-content: space-between; font-size: 12px;
    margin-bottom: 4px; }
  .row .lbl .name { font-weight: 600; text-transform: uppercase;
    letter-spacing: .5px; }
  .row .lbl .val { font-variant-numeric: tabular-nums; }
  .row .lbl .val input {
    width: 58px; background: var(--panel2); color: var(--text);
    border: 1px solid var(--edge); border-radius: 6px; padding: 3px 6px;
    font-size: 12px; text-align: center; }
  .row .lbl .val input:focus { outline: 1px solid var(--coxa); }
  input[type=range] { width: 100%; -webkit-appearance: none; height: 6px;
    border-radius: 3px; background: #1c2a3d; outline: none; }
  input[type=range]::-webkit-slider-thumb { -webkit-appearance: none;
    width: 16px; height: 16px; border-radius: 50%; cursor: pointer;
    border: 2px solid #0b0f14; }
  input[type=range]:disabled::-webkit-slider-thumb { background: #3a4a5e; }
  input[type=range]:disabled { cursor: not-allowed; }
  select { background: var(--panel2); color: var(--text);
    border: 1px solid var(--edge); border-radius: 6px;
    padding: 4px 8px; font-size: 12px; }
  select:focus { outline: 1px solid var(--coxa); }
  .row .fb { font-size: 11px; color: var(--dim); margin-top: 3px;
    font-variant-numeric: tabular-nums; }
  .row .fb b { color: var(--ok); font-weight: 600; }
  details { margin-top: 18px; background: var(--panel); border: 1px solid var(--edge);
    border-radius: 12px; padding: 12px 14px; }
  details summary { cursor: pointer; font-weight: 600; font-size: 13px;
    color: var(--dim); }
  details summary:hover { color: var(--text); }
  table { width: 100%; border-collapse: collapse; margin-top: 10px;
    font-size: 12px; }
  th, td { padding: 4px 8px; text-align: center; border-bottom: 1px solid var(--edge); }
  th { color: var(--dim); font-weight: 500; }
  td input { width: 56px; background: var(--panel2); color: var(--text);
    border: 1px solid var(--edge); border-radius: 5px; padding: 3px;
    text-align: center; }
  .nudge { display: flex; gap: 2px; align-items: center; justify-content: center;
    flex-wrap: wrap; }
  .nudge input { width: 46px; }
  .nud { background: var(--panel2); color: var(--dim); border: 1px solid var(--edge);
    border-radius: 4px; padding: 1px 4px; font-size: 10px; cursor: pointer;
    font-variant-numeric: tabular-nums; }
  .nud:hover { color: var(--coxa); border-color: var(--coxa); }
  .mgn { width: 48px; background: var(--panel2); color: var(--text);
    border: 1px solid var(--edge); border-radius: 6px; padding: 3px 6px;
    font-size: 12px; text-align: center; }
  .mgn:focus { outline: 1px solid var(--coxa); }
  .btnrow { display: flex; gap: 8px; margin-top: 10px; }
  .btnrow button { background: var(--panel2); color: var(--text);
    border: 1px solid var(--edge); border-radius: 8px; padding: 7px 14px;
    cursor: pointer; font-size: 12px; }
  .btnrow button.primary { border-color: var(--coxa); color: var(--coxa); }
  .btnrow button:hover { filter: brightness(1.25); }
  .cal { margin-top: 10px; }
  .calrow { display: flex; align-items: center; gap: 8px; margin-bottom: 8px;
    flex-wrap: wrap; }
  .calrow .calk { color: var(--dim); font-size: 12px; width: 46px; }
  .calrow .seg { padding: 5px 12px; border: 1px solid var(--edge);
    border-radius: 8px; cursor: pointer; font-size: 12px; background: var(--panel2); }
  .calrow .seg.on { border-color: var(--coxa); color: var(--coxa);
    box-shadow: 0 0 10px rgba(34,211,238,.2); }
  .calrow .seg.dead { opacity: .35; cursor: not-allowed; }
  .calread { display: flex; gap: 16px; flex-wrap: wrap; font-size: 13px;
    padding: 8px 12px; background: var(--panel2); border: 1px solid var(--edge);
    border-radius: 8px; margin-bottom: 10px; font-variant-numeric: tabular-nums; }
  .calread b { color: var(--coxa); }
  .calstep { font-size: 12px; color: var(--dim); margin: 10px 0 4px; }
  .calstep b { color: var(--text); }
  .toast { position: fixed; bottom: 18px; left: 50%; transform: translateX(-50%);
    background: #101a26; border: 1px solid var(--ok); color: var(--text);
    padding: 10px 18px; border-radius: 8px; font-size: 13px; opacity: 0;
    transition: opacity .25s; pointer-events: none; z-index: 9; }
  .toast.show { opacity: 1; }
</style>
</head>
<body>
<header>
  <h1>M9X6 <b>SERVO CONTROL</b></h1>
  <div class="status"><span class="dot" id="dot"></span>
    <span id="statusText">connecting…</span></div>
  <button class="estop" onclick="estop()">⏻ E-STOP</button>
</header>

<div class="presets">
  <button onclick="preset('home')">Home</button>
  <button onclick="preset('stand')">Stand</button>
  <button onclick="preset('sit')">Sit</button>
  <button onclick="preset('lift')">Lift</button>
  <button onclick="preset('crouch')">Crouch</button>
  <button onclick="preset('all90')">All 90°</button>
</div>

<div class="grid" id="grid"></div>

<details>
  <summary>⚙ Joint limits (firmware-enforced) — set ~5° inside the mechanical stop</summary>
  <table id="limTable">
    <thead><tr><th>Leg</th><th>Joint</th><th>Ch</th><th>Min °</th><th>Max °</th></tr></thead>
    <tbody></tbody>
  </table>
  <div class="btnrow">
    <button class="primary" onclick="applyLimits()">Apply to Pico + Save</button>
    <button onclick="resetLimits()">Reset to defaults</button>
  </div>
</details>

<details>
  <summary>📡 ADC pot feedback — map joints to TCA/AIN &amp; calibrate raw→degrees</summary>
  <div class="cal">
    <div class="calrow">
      <span class="calk">Joint</span>
      <select id="adcLeg"></select>
      <select id="adcJt"></select>
      <span class="calk">TCA</span>
      <select id="adcTca"></select>
      <span class="calk">AIN</span>
      <select id="adcAin"></select>
      <button class="primary" onclick="adcMap()">Map + save</button>
      <button onclick="adcClear()">Clear</button>
    </div>
    <div class="calread">
      <span>assigned <b id="adcAssigned">—</b></span>
      <span>raw <b id="adcRawLive">—</b></span>
      <span>pt1 <b id="adcPt1">—</b></span>
      <span>pt2 <b id="adcPt2">—</b></span>
      <span>slope <b id="adcSlope">—</b>°/raw</span>
    </div>
    <div class="btnrow">
      <button class="primary" onclick="adcCapture()">📷 Capture pt @ current cmd °</button>
    </div>
    <div class="calstep">① Assign the joint to its pot channel (jog the joint in the 🎯 panel — the row that lights up below is its pot).
      ② Move the joint to any angle, click <b>Capture</b>. ③ Move to a second angle, click <b>Capture</b> again —
      the bridge then publishes <b>measured</b> degrees and the sliders show it.</div>
    <table>
      <thead><tr><th>Ch</th><th>TCA</th><th>AIN</th><th>Raw</th><th>mV</th><th>Joint</th><th></th></tr></thead>
      <tbody id="adcTable"></tbody>
    </table>
  </div>
</details>

<details open>
  <summary>🎯 Calibrate — find each joint's true zero & mechanical stops</summary>
  <div class="cal">
    <div class="calrow">
      <span class="calk">Leg</span>
      <span id="calLegs"></span>
    </div>
    <div class="calrow">
      <span class="calk">Joint</span>
      <span id="calJoints"></span>
    </div>
    <div class="calread">
      <span>pos <b id="calPos">—</b>°</span>
      <span>act <b id="calAct">—</b>°</span>
      <span>offset <b id="calOff">0</b>°</span>
      <span>ch <b id="calCh">—</b></span>
      <span>min→ <b id="calMinNext" style="color:var(--warn)">—</b>°</span>
      <span>max→ <b id="calMaxNext" style="color:var(--warn)">—</b>°</span>
    </div>
    <div class="calrow">
      <span class="calk">Stop margin</span>
      <input type="number" id="calMargin" class="mgn" value="5" min="0" max="15" step="1">
      <span class="calk">° inside the mechanical stop</span>
    </div>
    <div class="btnrow" style="flex-wrap:wrap">
      <button onclick="calJog(-10)">−10°</button>
      <button onclick="calJog(-1)">−1°</button>
      <button class="primary" onclick="calJog(1)">+1°</button>
      <button onclick="calJog(10)">+10°</button>
      <button id="calSweepBtn" onclick="calSweep()">▶ Sweep</button>
      <button onclick="calRelease()">Unlock 0–180°</button>
    </div>
    <div class="calstep">① Move the joint until the link is <b>mechanically straight</b>,
      then click <b>Set as zero</b> (offset = pos − 90, saved + pushed to Pico).</div>
    <div class="btnrow">
      <button class="primary" onclick="calZero()">Set as zero (90° = straight)</button>
      <button onclick="calSetMin()">Set min here</button>
      <button onclick="calSetMax()">Set max here</button>
    </div>
    <div class="calstep">② Sweep slowly toward each mechanical stop; when it starts to
      bind, click <b>Set min/max here</b> — the limit lands <b>±5° inside</b> the bind
      point (set in the <b>Stop margin</b> box above; raise it if a joint still grinds).</div>
  </div>
</details>

<div class="toast" id="toast"></div>

<script>
const COXA=0, FEMUR=1, TIBIA=2;
const JOINT_COLORS = ['#22d3ee', '#fb923c', '#4ade80'];
const JOINT_NAMES = ['Coxa','Femur','Tibia'];
let state = null;
let dragging = new Set();   // slider elements currently being dragged

function toast(msg) {
  const t = document.getElementById('toast');
  t.textContent = msg; t.classList.add('show');
  clearTimeout(t._h); t._h = setTimeout(() => t.classList.remove('show'), 1800);
}

async function post(path, body) {
  try {
    const r = await fetch(path, {method:'POST',
      headers:{'Content-Type':'application/json'}, body: JSON.stringify(body)});
    return await r.json();
  } catch (e) { toast('⚠ server unreachable'); return {ok:false}; }
}

function estop() {
  post('/api/estop', {});
  toast('⏻ E-STOP — all servos homing to 90°');
}

function preset(name) { post('/api/preset', {name}); toast('pose: ' + name); }

function buildGrid() {
  const grid = document.getElementById('grid');
  let html = '';
  for (let leg = 1; leg <= 6; leg++) {
    html += `<div class="card"><h2>LEG ${leg} <span class="ch" id="ch-${leg}"></span></h2>`;
    for (let j = 0; j < 3; j++) {
      const nm = JOINT_NAMES[j];
      html += `
      <div class="row" id="row-${leg}-${j}">
        <div class="lbl">
          <span class="name" style="color:${JOINT_COLORS[j]}">${nm}</span>
          <span class="val"><input id="num-${leg}-${j}" type="number"
            onchange="numChanged(${leg},${j},this.value)"
            onkeydown="if(event.key==='Enter')this.blur()"></span>
        </div>
        <input type="range" id="sld-${leg}-${j}" min="0" max="180" step="1"
          oninput="sldChanged(${leg},${j},this.value)"
          onchange="sldDone(${leg},${j})">
        <div class="fb" id="fb-${leg}-${j}"></div>
      </div>`;
    }
    html += `</div>`;
  }
  grid.innerHTML = html;

  // limits table — each min/max cell gets ± nudge buttons (quick ± margin)
  // NOTE: the nudge() function itself lives at global scope (see bottom) so
  // the inline onclick="nudge(...)" handlers can see it.
  const tb = document.querySelector('#limTable tbody');
  let thtml = '';
  const nudgeBtns = (id, leg, j) => {
    const bid = `${id}-${leg}-${j}`;
    let h = `<input type="number" id="${bid}">`;
    for (const s of [-5, -1, 1, 5]) {
      h += `<button class="nud" onclick="nudge('${bid}', ${s})">${s > 0 ? '+' : ''}${s}</button>`;
    }
    return h;
  };
  for (let leg = 1; leg <= 6; leg++) {
    for (let j = 0; j < 3; j++) {
      thtml += `<tr><td>${leg}</td><td style="color:${JOINT_COLORS[j]}">${JOINT_NAMES[j]}</td>
        <td id="tch-${leg}-${j}"></td>
        <td><div class="nudge">${nudgeBtns('lmin', leg, j)}</div></td>
        <td><div class="nudge">${nudgeBtns('lmax', leg, j)}</div></td></tr>`;
    }
  }
  tb.innerHTML = thtml;
}

function applyLimits() {
  const limits = [];
  for (let leg = 1; leg <= 6; leg++)
    for (let j = 0; j < 3; j++) {
      limits.push({leg, joint:j,
        min: parseFloat(document.getElementById(`lmin-${leg}-${j}`).value),
        max: parseFloat(document.getElementById(`lmax-${leg}-${j}`).value)});
    }
  post('/api/limits', {limits}).then(r => {
    if (r.ok) toast('✔ limits pushed to Pico + saved');
  });
}

function resetLimits() {
  post('/api/reset_limits', {}).then(r => {
    if (r.ok) toast('✔ limits reset to defaults');
  });
}

// ── calibration panel ───────────────────────────────────────────────────────
let calLeg = 1, calJoint = 0, calSweeping = false;
const JOINT_NAMES_FULL = ['Coxa','Femur','Tibia'];

function buildCal() {
  const legBox = document.getElementById('calLegs');
  let h = '';
  for (let l = 1; l <= 6; l++) {
    h += `<span class="seg ${l===1?'on':''}" id="calL${l}" onclick="pickLeg(${l})">${l}</span>`;
  }
  legBox.innerHTML = h;
  const jBox = document.getElementById('calJoints');
  let jh = '';
  for (let j = 0; j < 3; j++) {
    jh += `<span class="seg ${j===0?'on':''}" id="calJ${j}"
      onclick="pickJoint(${j})" style="color:${JOINT_COLORS[j]}">${JOINT_NAMES_FULL[j]}</span>`;
  }
  jBox.innerHTML = jh;
}

function calIdx() { return (calLeg - 1) * 3 + calJoint; }

function pickLeg(l) {
  calLeg = l;
  document.querySelectorAll('#calLegs .seg').forEach((s, i) =>
    s.classList.toggle('on', i + 1 === l));
}
function pickJoint(j) {
  calJoint = j;
  document.querySelectorAll('#calJoints .seg').forEach((s, i) =>
    s.classList.toggle('on', i === j));
}

function calJog(delta) {
  if (calDead()) return;
  post('/api/jog', {leg: calLeg, joint: calJoint, delta});
}
function calSweep() {
  if (calDead()) return;
  calSweeping = !calSweeping;
  const b = document.getElementById('calSweepBtn');
  b.textContent = calSweeping ? '⏸ Stop sweep' : '▶ Sweep';
  post('/api/sweep', {leg: calLeg, joint: calJoint, on: calSweeping, speed: 12});
}
function calRelease() {
  if (calDead()) return;
  post('/api/release', {leg: calLeg, joint: calJoint});
  toast('joint unlocked to 0–180° — be careful!');
}
function calZero() {
  if (calDead()) return;
  if (!state) return;
  const off = state.cmd[calIdx()] - 90;   // offset = pos − 90
  post('/api/offset', {leg: calLeg, joint: calJoint, offset: off})
    .then(r => { if (r.ok) toast(`✔ zero set: offset ${r.offset}° (90° now = straight)`); });
}
function calMargin() {
  const m = parseFloat(document.getElementById('calMargin').value);
  return isNaN(m) ? 5 : Math.max(0, Math.min(15, m));
}
function calSetMin() {
  if (calDead()) return;
  const m = calMargin();
  post('/api/set_min', {leg: calLeg, joint: calJoint, margin: m})
    .then(r => {
      if (r.ok) toast(`✔ min = ${r.min}° (stop + ${m}° margin, from ${r.src})`);
    });
}
function calSetMax() {
  if (calDead()) return;
  const m = calMargin();
  post('/api/set_max', {leg: calLeg, joint: calJoint, margin: m})
    .then(r => {
      if (r.ok) toast(`✔ max = ${r.max}° (stop − ${m}° margin, from ${r.src})`);
    });
}
function calDead() {
  if (!state) return true;
  if (state.dead[calIdx()]) { toast('⚠ this motor is DEAD — disabled'); return true; }
  return false;
}

function renderCal() {
  if (!state) return;
  const i = calIdx();
  const dead = state.dead[i];
  document.querySelectorAll('#calLegs .seg').forEach((s, k) =>
    s.classList.toggle('dead', state.dead[k*3] && state.dead[k*3+1] && state.dead[k*3+2]));
  const jBtn = document.getElementById(`calJ${calJoint}`);
  if (jBtn) jBtn.classList.toggle('dead', dead);
  document.getElementById('calPos').textContent = state.cmd[i].toFixed(0);
  document.getElementById('calAct').textContent =
    state.meas[i] != null ? state.meas[i].toFixed(1)
    : state.act[i] != null ? state.act[i].toFixed(1) : '—';
  document.getElementById('calOff').textContent = state.off[i];
  document.getElementById('calCh').textContent = 'ch ' + state.ch[i];
  if (!dead) {
    const m = calMargin();
    const lim = state.lim[i];
    // pot-measured wins when fresh — the commanded angle over-runs past the
    // stop while binding, so it would record a limit beyond the real bind
    const cur = (state.meas[i] != null && state.meas_age != null && state.meas_age < 3)
      ? state.meas[i] : state.cmd[i];
    document.getElementById('calMinNext').textContent =
      Math.min(lim[1], Math.round(cur + m)).toFixed(0);
    document.getElementById('calMaxNext').textContent =
      Math.max(lim[0], Math.round(cur - m)).toFixed(0);
  }
}

// ── ADC pot feedback panel ──────────────────────────────────────────────────
let adcPrev = new Array(20).fill(null);
let adcHot  = new Array(20).fill(false);

function buildAdc() {
  const fill = (id, n, fn) => {
    const s = document.getElementById(id);
    let h = '';
    for (let i = 0; i < n; i++) h += `<option value="${i}">${fn(i)}</option>`;
    s.innerHTML = h;
  };
  fill('adcLeg', 6, l => 'Leg ' + l);
  fill('adcJt', 3, j => JOINT_NAMES[j]);
  fill('adcTca', 5, t => t);
  fill('adcAin', 4, a => a);
  const tb = document.getElementById('adcTable');
  let h = '';
  for (let ch = 0; ch < 20; ch++) {
    h += `<tr id="adcRow${ch}"><td>${ch}</td><td>${Math.floor(ch/4)}</td><td>${ch%4}</td>` +
      `<td id="adcRaw${ch}">—</td><td id="adcMv${ch}">—</td>` +
      `<td id="adcJoint${ch}">—</td><td><span class="dot" id="adcDot${ch}"></span></td></tr>`;
  }
  tb.innerHTML = h;
}

function adcSel() {
  const leg = parseInt(document.getElementById('adcLeg').value);
  const joint = parseInt(document.getElementById('adcJt').value);
  return {leg, joint, idx: (leg - 1) * 3 + joint};
}

function renderAdc() {
  if (!state) return;
  const s = adcSel();
  const cm = state.adc_map[s.idx];
  const ch = (cm.tca == null || cm.ain == null) ? null : cm.tca * 4 + cm.ain;
  document.getElementById('adcAssigned').textContent =
    ch == null ? 'unmapped' : `TCA ${cm.tca} / AIN ${cm.ain}`;
  document.getElementById('adcRawLive').textContent =
    ch != null && state.adc[ch] != null ? state.adc[ch].toFixed(0) : '—';
  const pts = cm.cal;
  document.getElementById('adcPt1').textContent =
    pts.length > 0 ? `${pts[0][0]}° @ ${pts[0][1]}` : '—';
  document.getElementById('adcPt2').textContent =
    pts.length > 1 ? `${pts[1][0]}° @ ${pts[1][1]}` : '—';
  document.getElementById('adcSlope').textContent =
    pts.length > 1 && pts[1][1] !== pts[0][1]
      ? ((pts[1][0] - pts[0][0]) / (pts[1][1] - pts[0][1])).toFixed(4) : '—';

  for (let c = 0; c < 20; c++) {
    const v = state.adc[c];
    const elR = document.getElementById(`adcRaw${c}`);
    if (v != null) {
      const prev = adcPrev[c];
      adcHot[c] = prev != null && Math.abs(v - prev) > 8;
      adcPrev[c] = v;
      elR.textContent = v.toFixed(0);
      elR.style.color = adcHot[c] ? '#22d3ee' : '';
      document.getElementById(`adcMv${c}`).textContent =
        (v * 2048.0 / 32768.0).toFixed(1);
      document.getElementById(`adcDot${c}`).className =
        'dot' + (adcHot[c] ? ' ok' : '');
    }
    let owner = '—';
    for (let i = 0; i < 18; i++) {
      const m = state.adc_map[i];
      if (m.tca != null && m.ain != null && m.tca * 4 + m.ain === c) {
        owner = `${Math.floor(i/3) + 1}·${JOINT_NAMES[i % 3][0]}`;
        break;
      }
    }
    const ej = document.getElementById(`adcJoint${c}`);
    if (ej.textContent !== owner) ej.textContent = owner;
  }
}

function adcMap() {
  const {leg, joint} = adcSel();
  const tca = parseInt(document.getElementById('adcTca').value);
  const ain = parseInt(document.getElementById('adcAin').value);
  post('/api/adc/map', {leg, joint, tca, ain})
    .then(r => { if (r.ok) toast(`✔ leg ${leg} ${JOINT_NAMES[joint]} → TCA${tca}/AIN${ain}`); });
}
function adcClear() {
  const {leg, joint} = adcSel();
  post('/api/adc/clear', {leg, joint})
    .then(r => { if (r.ok) toast('✔ adc map + cal cleared'); });
}
function adcCapture() {
  const {leg, joint} = adcSel();
  post('/api/adc/cal', {leg, joint})
    .then(r => {
      if (r.ok) toast(`✔ point ${r.points}/2 captured (${r.deg}° @ raw ${r.raw})`);
      else if (r.error) toast('⚠ ' + r.error);
    });
}

// ── state sync ──────────────────────────────────────────────────────────────

// ── state sync ──────────────────────────────────────────────────────────────
function render() {
  if (!state) return;
  const now = performance.now() / 1000;
  const age = state.feedback_age;
  const mage = state.meas_age;
  const dot = document.getElementById('dot');
  const st = document.getElementById('statusText');
  if (mage != null && mage < 3.0) {
    const mapped = state.adc_map.filter(m => m.tca != null && m.cal.length >= 2).length;
    if (mapped > 0) {
      dot.className = 'dot ok';
      st.textContent = `live pot feedback · ${mapped}/18 mapped · ${(mage*1000).toFixed(0)} ms`;
    } else {
      dot.className = 'dot';
      st.textContent = 'pot stream live — map joints in 📡';
    }
  } else if (age != null && age < 2.0) {
    dot.className = 'dot';
    st.textContent = 'command echo only — map pots in 📡';
  } else if (age == null) {
    dot.className = 'dot dead'; st.textContent = 'no feedback (/joint_states)';
  } else {
    dot.className = 'dot'; st.textContent = 'bridge offline?';
  }

  for (let i = 0; i < 18; i++) {
    const leg = Math.floor(i/3) + 1, j = i % 3;
    const dead = state.dead[i];
    const lo = state.lim[i][0], hi = state.lim[i][1];
    const cmd = state.cmd[i], act = state.act[i];
    const sld = document.getElementById(`sld-${leg}-${j}`);
    const num = document.getElementById(`num-${leg}-${j}`);

    // Leg header badge: show this leg's three channels once (from coxa row)
    if (j === 0) {
      const trio = [0, 1, 2].map(k => state.ch[i - j + k]).join('/');
      document.getElementById(`ch-${leg}`).textContent = `[ch ${trio}]`;
    }

    if (dead) {
      document.getElementById(`row-${leg}-${j}`).classList.add('dead');
      sld.disabled = true; num.disabled = true;
      document.getElementById(`fb-${leg}-${j}`).innerHTML =
        '<b style="color:#ef4444">DEAD MOTOR</b>';
      continue;
    }

    sld.min = lo; sld.max = hi;
    if (!dragging.has(sld) && document.activeElement !== sld &&
        document.activeElement !== num) {
      sld.value = cmd; num.value = cmd;
    }
    document.getElementById(`tch-${leg}-${j}`).textContent = 'ch ' + state.ch[i];
    document.getElementById(`lmin-${leg}-${j}`).value = lo;
    document.getElementById(`lmax-${leg}-${j}`).value = hi;

    const fb = document.getElementById(`fb-${leg}-${j}`);
    const meas = state.meas[i];
    if (meas != null) {
      const diff = Math.abs(meas - cmd);
      const col = diff < 5 ? '#22c55e' : diff < 15 ? '#eab308' : '#ef4444';
      fb.innerHTML = `measured <b style="color:${col}">${meas.toFixed(1)}°</b>` +
        (diff > 0.5 ? ` <span style="color:#6b7d95">(cmd ${cmd.toFixed(0)}°)</span>` : '');
    } else if (act != null) {
      const diff = Math.abs(act - cmd);
      const col = diff < 5 ? '#22c55e' : diff < 15 ? '#eab308' : '#ef4444';
      fb.innerHTML = `actual <b style="color:${col}">${act.toFixed(1)}°</b>` +
        ` <span style="color:#6b7d95">(echo)</span>` +
        (diff > 0.5 ? ` <span style="color:#6b7d95">(cmd ${cmd.toFixed(0)}°)</span>` : '');
    }
  }

  // calibration panel + sweep button state (server may stop/start the sweep
  // from another client or after a reconnect — keep the button in sync)
  renderCal();
  if (state.sweep !== calSweeping) {
    calSweeping = state.sweep;
    document.getElementById('calSweepBtn').textContent =
      calSweeping ? '⏸ Stop sweep' : '▶ Sweep';
  }
  renderAdc();
}

async function poll() {
  try {
    const r = await fetch('/api/state');
    state = await r.json();
  } catch (e) { state = null; }
  render();
}

// nudge a min/max input by a ± step (draft-only — Apply to Pico + Save commits)
function nudge(id, step) {
  const el = document.getElementById(id);
  const v = parseFloat(el.value);
  if (isNaN(v)) return;
  el.value = Math.max(0, Math.min(180, Math.round((v + step) * 10) / 10));
}

// slider events
function sldChanged(leg, j, v) {
  const sld = document.getElementById(`sld-${leg}-${j}`);
  dragging.add(sld);
  document.getElementById(`num-${leg}-${j}`).value = v;
  post('/api/servo', {leg, joint:j, deg: parseFloat(v)});
}
function sldDone(leg, j) {
  dragging.delete(document.getElementById(`sld-${leg}-${j}`));
}
function numChanged(leg, j, v) {
  if (v === '') return;
  post('/api/servo', {leg, joint:j, deg: parseFloat(v)});
}

buildGrid();
buildCal();
buildAdc();
setInterval(poll, 150);
poll();
</script>
</body>
</html>
"""


# ── entry point ──────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = ServoGuiNode()
    GuiHandler.node = node

    server = ThreadingHTTPServer((HOST, PORT), GuiHandler)
    print('\n  M9X6 servo GUI — motor test mode', flush=True)
    print(f'    on this machine : http://localhost:{PORT}', flush=True)
    print(f'    on the network  : http://{lan_ip()}:{PORT}\n', flush=True)

    # Spin ROS in a background thread, serve HTTP on the main thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        print('\nservo_gui stopped.', flush=True)


if __name__ == '__main__':
    main()
