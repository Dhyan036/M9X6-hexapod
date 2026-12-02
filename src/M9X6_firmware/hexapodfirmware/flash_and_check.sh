#!/bin/bash
# M9X6 — flash main firmware + verify, all in one
# Usage:
#   1) Hold BOOTSEL, unplug+replug USB, keep holding
#   2) Run this script
#   3) Release BOOTSEL when it says COPIED
set -e

UF2="$HOME/dev_ws/src/M9X6_firmware/hexapodfirmware/build/hexapodfirmware.uf2"
echo "=== M9X6 flash & check ==="
echo "firmware to flash:"
ls -la "$UF2"

# find the mounted RPI-RP2 drive
MP=""
for d in /media/$USER/RPI-RP2 /media/RPI-RP2 /run/media/$USER/RPI-RP2; do
    [ -d "$d" ] && MP="$d" && break
done
if [ -z "$MP" ]; then
    echo ""
    echo "ERROR: RPI-RP2 drive not found."
    echo "→ Hold BOOTSEL, unplug+replug USB, then run this script again."
    lsblk -o NAME,SIZE,LABEL,MOUNTPOINT 2>/dev/null | head -15
    exit 1
fi
echo "boot drive: $MP"

cp "$UF2" "$MP/"
sync
echo "COPIED — release BOOTSEL now; Pico reboots in ~2s"

# wait for the serial port to come back
echo "waiting for /dev/ttyACM0..."
for i in $(seq 1 60); do
    [ -e /dev/ttyACM0 ] && break
    sleep 0.5
done
if [ ! -e /dev/ttyACM0 ]; then
    echo "ERROR: serial port never came back"; exit 1
fi
sleep 3.5   # let the firmware boot fully

python3 - <<'PYEOF'
import serial, time
s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.5, write_timeout=2)
time.sleep(2.5); s.reset_input_buffer()

def cmd(c, wait=2.0):
    try:
        s.write((c+'\n').encode()); s.flush()
        print(f'--- {c}: write OK')
    except Exception as e:
        print(f'--- {c}: WRITE FAIL {e}'); return
    time.sleep(wait)
    out = s.read(8000).decode(errors='replace').strip()
    print(out if out else '(no output)')

cmd('P')        # handshake + device report
cmd('scan', 4)  # enumerate main I2C bus
cmd('D', 6)     # write 90 deg to all 32 channels, per-channel OK/FAIL
s.close()
PYEOF

echo ""
echo "=== how to read it ==="
echo "FOUND_PCA 2  + OK PONG  → both boards alive, done!"
echo "FOUND_PCA 1             → PCA1 alive, PCA2 wiring/daisy-chain issue"
echo "FOUND_PCA 0             → flash didn't land or bus went dead again"
