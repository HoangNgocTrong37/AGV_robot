#!/bin/bash
# Remote flash precompiled Arduino Nano 50Hz PID firmware via Raspberry Pi
# Usage: ./flash_nano_via_pi.sh [PI_IP] [PI_USER]
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PI_IP="${1:-192.168.60.10}"
PI_USER="${2:-agv_robot}"

echo "1. Copy prebuilt/agv_pid_firmware.ino.hex -> ${PI_USER}@${PI_IP}"
scp "$SCRIPT_DIR/prebuilt/agv_pid_firmware.ino.hex" "${PI_USER}@${PI_IP}:~/nano_fw/agv_pid_firmware.ino.hex"

echo "2. Stop agv-robot.service, flash ATmega328P (Old Bootloader 57600), and restart service"
ssh "${PI_USER}@${PI_IP}" '
  sudo systemctl stop agv-robot.service || true
  sleep 1
  avrdude -v -patmega328p -carduino -P/dev/ttyUSB0 -b57600 -D -Uflash:w:$HOME/nano_fw/agv_pid_firmware.ino.hex:i
  sudo systemctl start agv-robot.service
  echo "FLASH & RESTART DONE!"
'
