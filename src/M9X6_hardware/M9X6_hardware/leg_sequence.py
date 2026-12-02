#!/usr/bin/env python3
"""Direct serial leg lift test used by leg_lidar.launch.py."""

import time

import rclpy
from rclpy.node import Node
import serial


class LegSequence(Node):
    def __init__(self):
        super().__init__('leg_sequence')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('hold_seconds', 2.0)
        self.declare_parameter('gap_seconds', 2.0)
        self.declare_parameter('start_delay', 3.0)
        self.declare_parameter('cycles', 0)  # 0 = repeat until Ctrl+C
        self._port = self.get_parameter('port').value
        self._hold = float(self.get_parameter('hold_seconds').value)
        self._gap = float(self.get_parameter('gap_seconds').value)
        self._start_delay = float(self.get_parameter('start_delay').value)
        self._cycles = int(self.get_parameter('cycles').value)
        self._timer = self.create_timer(0.1, self._run_once)
        self._started = False

    def _run_once(self):
        if self._started:
            return
        self._started = True
        self._timer.cancel()
        try:
            self._run_sequence()
        finally:
            rclpy.shutdown()

    def _run_sequence(self):
        # [femur channel, tibia channel, tibia stand command]. No hip channels.
        legs = [
            ('Leg 1', 1, 2, 110),
            ('Leg 2', 4, 5, 110),
            ('Leg 3', 7, 8, 110),
            ('Leg 4', 30, 29, 100),
            ('Leg 5', 27, 26, 110),
            ('Leg 6', 24, 23, 110),
        ]
        time.sleep(self._start_delay)
        self.get_logger().info(f'Opening Pico serial port {self._port}')
        with serial.Serial(self._port, 115200, timeout=1, write_timeout=2) as pico:
            pico.write(b'mirror 1\n')
            pico.flush()
            time.sleep(1.0)
            cycle = 0
            while self._cycles == 0 or cycle < self._cycles:
                for name, femur, tibia, tibia_home in legs:
                    self._send(pico, f'C{femur} 84')
                    self._send(pico, f'C{tibia} {tibia_home - 14}')
                    time.sleep(self._hold)
                    self._send(pico, f'C{tibia} {tibia_home}')
                    self._send(pico, f'C{femur} 70')
                    self.get_logger().info(f'{name} lift/down complete')
                    time.sleep(self._gap)
                cycle += 1
                self.get_logger().info(f'Completed leg sequence cycle {cycle}')

    @staticmethod
    def _send(pico, command):
        pico.write((command + '\n').encode('ascii'))
        pico.flush()
        time.sleep(0.35)


def main(args=None):
    rclpy.init(args=args)
    node = LegSequence()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
