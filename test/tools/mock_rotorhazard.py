#!/usr/bin/env python3
"""RotorHazard's side of the node protocol, for checking a board (or
test/host/pty_node) without a server.

    python3 mock_rotorhazard.py /dev/ttyACM0 [--baud 921600]

Needs pyserial. Exits 0 when every check passes. Reads are one command byte
answered by a payload and its checksum; writes carry a checksum and get no
answer (docs/ROTORHAZARD_8PILOT.md, section 3).
"""

import argparse
import sys
import time

import serial

READ_FREQUENCY = 0x03
READ_LAP_PASS_STATS = 0x0D
READ_LAP_EXTREMUMS = 0x0E
READ_REVISION_CODE = 0x22
READ_ENTER_AT_LEVEL = 0x31
READ_EXIT_AT_LEVEL = 0x32
READ_MULTINODE_COUNT = 0x39
READ_CURNODE_INDEX = 0x3A
READ_FW_VERSION = 0x3D
READ_FW_PROCTYPE = 0x40
WRITE_FREQUENCY = 0x51
WRITE_ENTER_AT_LEVEL = 0x71
WRITE_EXIT_AT_LEVEL = 0x72
WRITE_CURNODE_INDEX = 0x7A


class Node:
    def __init__(self, port, baud):
        self.port = serial.Serial(port, baud, timeout=0.5)
        time.sleep(0.5)  # opening the port may reset the board
        self.port.reset_input_buffer()

    def read(self, command, size):
        self.port.write(bytes([command]))
        reply = self.port.read(size + 1)
        if len(reply) != size + 1:
            raise IOError(f"0x{command:02X}: {len(reply)} of {size + 1} bytes")
        if sum(reply[:-1]) & 0xFF != reply[-1]:
            raise IOError(f"0x{command:02X}: bad checksum in {reply.hex()}")
        return reply[:-1]

    def write(self, command, payload):
        self.port.write(bytes([command]) + payload + bytes([sum(payload) & 0xFF]))
        time.sleep(0.15)  # an RX5808 takes this long to retune

    def text(self, command):
        return self.read(command, 16).rstrip(b"\0").decode("ascii")

    def frequency(self):
        return int.from_bytes(self.read(READ_FREQUENCY, 2), "big")


def main():
    args = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    args.add_argument("port")
    args.add_argument("--baud", type=int, default=921600)
    args = args.parse_args()
    failed = 0

    def check(name, ok, seen):
        nonlocal failed
        failed += not ok
        print(f"{'ok  ' if ok else 'FAIL'} {name}: {seen}")

    node = Node(args.port, args.baud)
    verify, api = node.read(READ_REVISION_CODE, 2)
    seats = node.read(READ_MULTINODE_COUNT, 1)[0]
    check("identified", verify == 0x25 and api == (35 if seats == 1 else 36), f"API {api}, {seats} seat(s)")
    print(f"     firmware {node.text(READ_FW_VERSION)}, processor {node.text(READ_FW_PROCTYPE)}")

    for seat in range(seats):
        if seats > 1:
            node.write(WRITE_CURNODE_INDEX, bytes([seat]))
            check(f"seat {seat} selected", node.read(READ_CURNODE_INDEX, 1)[0] == seat, seat)
        before = node.frequency()
        for mhz in (5658, 5917):
            node.write(WRITE_FREQUENCY, mhz.to_bytes(2, "big"))
            check(f"seat {seat} frequency", node.frequency() == mhz, mhz)
        if before:
            node.write(WRITE_FREQUENCY, before.to_bytes(2, "big"))

        levels = [node.read(c, 1)[0] for c in (READ_ENTER_AT_LEVEL, READ_EXIT_AT_LEVEL)]
        node.write(WRITE_ENTER_AT_LEVEL, bytes([150]))
        node.write(WRITE_EXIT_AT_LEVEL, bytes([90]))
        now = [node.read(c, 1)[0] for c in (READ_ENTER_AT_LEVEL, READ_EXIT_AT_LEVEL)]
        check(f"seat {seat} enter/exit", now == [150, 90], now)
        node.write(WRITE_ENTER_AT_LEVEL, bytes([levels[0]]))
        node.write(WRITE_EXIT_AT_LEVEL, bytes([levels[1]]))

        time.sleep(0.2)
        stats = node.read(READ_LAP_PASS_STATS, 8)
        node.read(READ_LAP_EXTREMUMS, 8)
        check(f"seat {seat} RSSI", stats[3] > 0, stats[3])

    print("FAILED" if failed else "all checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
