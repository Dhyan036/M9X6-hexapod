#!/usr/bin/env bash
# =============================================================================
# Pi4 Setup Script — M9X6 Hexapod Digital Twin
# =============================================================================
# Run this ON the Pi4 (via SSH) after cloning the workspace.
#
# Usage:
#   ssh pi4@192.168.x.x
#   cd ~/dev_ws
#   bash src/M9X6_hardware/config/pi4_setup.sh
# =============================================================================

set -e

echo "=== M9X6 Pi4 Setup ==="

# ── 1. System dependencies ──────────────────────────────────────────────────
echo "[1/6] Installing system deps..."
sudo apt-get update
# NOTE: python3-rosdep2 was removed — it has no install candidate on Ubuntu 24.04
# (noble) and is NOT needed: all deps below are listed explicitly, and the M9X6
# packages are pure Python (no rosdep-managed dependencies).
sudo apt-get install -y \
    python3-serial \
    python3-colcon-common-extensions \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-xacro \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers

# ── 2. Serial permissions — let ROS user access /dev/ttyACM0 ────────────────
echo "[2/6] Setting up serial permissions..."
# Add user to dialout group for serial access
sudo usermod -a -G dialout $USER
# Create udev rule for Pico (persistent, survives reboot)
sudo bash -c 'cat > /etc/udev/rules.d/99-pico.rules << EOF
# M9X6 Pico RP2040 — serial access
SUBSYSTEM=="tty", ENV{ID_VENDOR_ID}=="2e8a", ENV{ID_MODEL_ID}=="000a", MODE="0666"
SUBSYSTEM=="tty", ATTRS{product}=="Board in FS mode", MODE="0666"
SUBSYSTEM=="tty", KERNEL=="ttyACM*", MODE="0666"
EOF'
sudo udevadm control --reload-rules
sudo udevadm trigger

# ── 3. Build the workspace ──────────────────────────────────────────────────
echo "[3/6] Building workspace..."
source /opt/ros/jazzy/setup.bash
cd ~/dev_ws
# Only the 3 ROS packages. hexapodfirmware is a Pico SDK project (not a ROS
# package) — it's flashed to the Pico separately and must NOT be colcon-built.
# COLCON_IGNORE in src/M9X6_firmware/ makes colcon skip it automatically;
# --packages-select is a second safety net.
colcon build --symlink-install \
    --packages-select M9X6_description M9X6_control M9X6_hardware 2>&1 | tail -20

# ── 4. Source in .bashrc ────────────────────────────────────────────────────
echo "[4/6] Adding source to .bashrc..."
if ! grep -q "source ~/dev_ws/install/setup.bash" ~/.bashrc; then
    echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
    echo "source ~/dev_ws/install/setup.bash" >> ~/.bashrc
    echo "export ROS_DOMAIN_ID=0" >> ~/.bashrc
fi

# ── 5. Test serial connection ──────────────────────────────────────────────
echo "[5/6] Testing serial..."
if [ -e /dev/ttyACM0 ]; then
    echo "Pico detected at /dev/ttyACM0"
    # Send ping
    echo "P" > /dev/ttyACM0 2>/dev/null || true
    sleep 0.5
    # Check if Pico responds
    timeout 2 cat /dev/ttyACM0 | head -3 2>/dev/null || echo "(no response — Pico may need reset)"
else
    echo "WARNING: /dev/ttyACM0 not found. Connect the Pico and reboot."
fi

# ── 6. Done ────────────────────────────────────────────────────────────────
echo ""
echo "=== Setup complete ==="
echo ""
echo "To run the robot:"
echo "  ssh pi4@<ip>"
echo "  cd ~/dev_ws && source install/setup.bash"
echo "  ros2 launch M9X6_hardware real.launch.py"
echo ""
echo "Then in another terminal (send velocity commands):"
echo "  ssh pi4@<ip>"
echo "  ros2 topic pub /cmd_vel geometry_msgs/msg/Twist"
echo '    "{linear: {x: 0.03}}" --rate 10'
echo ""
echo "NOTE: You may need to log out and back in for group changes to take effect."