#!/bin/bash
# Build, flash and check a real board.
#   bash test/tools/test_rotorhazard_integration.sh <serial port> [environment]
set -euo pipefail
cd "$(dirname "$0")/../.."
PORT="${1:?usage: $0 <serial port> [environment]}"
BOARD="${2:-esp32-c3-supermini}"
BAUD=921600
case "$BOARD" in esp32dev*) BAUD=115200 ;; esac   # UART_BAUD_RATE in config.h

python3 -c 'import serial' || { echo "needs pyserial: pip install pyserial"; exit 1; }
pio run -e "$BOARD" -t upload --upload-port "$PORT"
sleep 3   # boot
python3 test/tools/mock_rotorhazard.py "$PORT" --baud "$BAUD"
