#!/bin/bash
# Host tests (no hardware, a few seconds). Needs g++.
#
#   test/unit      the portable parts one by one
#   test/firmware  the whole firmware, main.cpp included, on a simulated board
set -e
cd "$(dirname "$0")"
SRC="$(cd ../../src && pwd)"
FW="$(cd ../firmware && pwd)"
mkdir -p build
CXX="g++ -std=c++17 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined -fno-sanitize-recover=undefined -I$SRC"
NODE="$SRC/multipilot/seat_engine.cpp $SRC/multipilot/rh_node.cpp"
BOARD="-DARDUINO=1 -I$FW/stub $SRC/main.cpp $SRC/hardware/status_led.cpp $NODE"

pids=()
check() {   # name, then the compiler's arguments
    local name=$1; shift
    { $CXX "$@" -o "build/$name" && "./build/$name"; } &
    pids+=($!)
}
check test_burst_filter test_burst_filter.cpp
check test_seat_engine test_seat_engine.cpp $NODE
check test_fpvgate_proto test_fpvgate_proto.cpp
check test_rx5808_board "$FW/test_rx5808_board.cpp" -DCONFIG_IDF_TARGET_ESP32C3=1 $BOARD \
    "$SRC/receiver/rx5808_sampler.cpp" "$SRC/config/config_loader.cpp"
check test_c5_board "$FW/test_c5_board.cpp" -DCONFIG_IDF_TARGET_ESP32C5=1 $BOARD \
    "$SRC/multipilot/c5_seat_sampler.cpp" "$SRC/multipilot/sf_link.cpp"

failed=0
for p in "${pids[@]}"; do wait "$p" || failed=1; done
exit $failed
