#!/usr/bin/env bash
#
# motor_test.sh — start the web servo GUI for direct motor testing.
#
# Needs only the Pico on USB: no Pi, no IK, no gait. The GUI is served on
# http://localhost:8080 so you can jog every joint, set limits/offsets and
# watch the ADC pot feedback.
#
#   ./src/M9X6_hardware/scripts/motor_test.sh
#
# After editing the Python code, rebuild first:
#   colcon build --packages-select M9X6_hardware
#
# Ctrl+C real.launch.py first if it is running — two bridges cannot share
# the same serial port.

set -e

ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"

# Workspace root is two levels above this package directory (src/M9X6_hardware)
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"

if [ ! -f "$ROS_SETUP" ]; then
    echo "ROS 2 not found at $ROS_SETUP (override with ROS_SETUP=/path/to/setup.bash)" >&2
    exit 1
fi
# shellcheck disable=SC1090
source "$ROS_SETUP"

if [ ! -f "$WS_DIR/install/setup.bash" ]; then
    echo "Workspace not built. Run:" >&2
    echo "  cd $WS_DIR && colcon build --packages-select M9X6_hardware" >&2
    exit 1
fi
# shellcheck disable=SC1090
source "$WS_DIR/install/setup.bash"

PORT="$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -n 1 || true)"
if [ -z "$PORT" ]; then
    echo "No Pico found on /dev/ttyACM* or /dev/ttyUSB*." >&2
    echo "Plug the Pico in and retry. If it exists but is permission denied," >&2
    echo "add your user to the dialout group (then log out and back in)." >&2
    exit 1
fi
echo "Pico detected on $PORT"

exec ros2 launch M9X6_hardware servo_gui.launch.py
