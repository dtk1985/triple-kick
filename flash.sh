#!/bin/bash
# Build and upload TRIPLE KICK with arduino-cli.
#   ./flash.sh              -- autodetect the port
#   ./flash.sh /dev/ttyUSB0 -- use this port
# The cheap Nano clones on these boards ship with either bootloader, so this
# tries the modern (115200) one first and falls back to the old (57600) one.
set -u
SKETCH="hagiwo_triple_kick"
PORT="${1:-}"
if [ -z "$PORT" ]; then
  for p in /dev/ttyUSB0 /dev/ttyUSB1 /dev/ttyACM0 /dev/ttyACM1; do
    [ -e "$p" ] && PORT="$p" && break
  done
fi
if [ -z "$PORT" ]; then echo "No serial port found. Is the module plugged in?" >&2; exit 1; fi
echo "port: $PORT"

for cpu in "" ":cpu=atmega328old"; do
  fqbn="arduino:avr:nano${cpu}"
  echo "== $fqbn =="
  if arduino-cli compile --fqbn "$fqbn" "$SKETCH" 2>&1 | tail -3 &&
     arduino-cli upload -p "$PORT" --fqbn "$fqbn" "$SKETCH" > /tmp/triple_kick_upload.log 2>&1; then
    grep -qiE "not in sync|not responding|error" /tmp/triple_kick_upload.log && { echo "upload failed with $fqbn"; continue; }
    echo "uploaded with $fqbn"
    exit 0
  fi
done
echo "Both bootloaders failed. Check the port and the USB cable." >&2
exit 1
