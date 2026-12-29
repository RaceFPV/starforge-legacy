# StarForge Legacy

RotorHazard node firmware. On boot the device speaks the RotorHazard node serial protocol over USB.

## How it works

```
RX5808 (src/receiver/)          one seat  \
                                           > SeatEngine -> RhNode -> RotorHazard, USB
C5's own radio (src/multipilot/) 8 seats  /            -> SfLinkNode -> StarForgeOS or FPVGate, UART (C5 only)
```

- `src/main.cpp`: start-up and the one loop everything runs in
- `src/config/config.h`: every pin and setting, for every board
- `src/multipilot/seat_engine.*`: levels and lap detection, the same for all boards
- `src/multipilot/rh_node.*`: the RotorHazard node protocol (API 35 with an RX5808, API 36 on a C5)
- `src/multipilot/sf_link.*`: the UART link, see [docs/STARFORGE_LINK.md](docs/STARFORGE_LINK.md)
- ESP32-C5: the chip's own 5 GHz radio is the receiver, eight pilots on one board, see [docs/ESP32_C5.md](docs/ESP32_C5.md)
- RX5808 pins can be replaced by a set stored in NVS (`src/config/config_loader.cpp`)

## Flash

Flash from the browser at **<https://starforge.racefpv.io/>** — **Device → starforge-legacy — C5 daughterboard** for the ESP32-C5 XIAO, then *Connect & flash* (desktop Chrome or Edge, WebSerial, nothing to install). The C5 is flashed over its own USB-C. Every release ships one firmware zip per board (`StarForge-<board>.zip`); that is what the flasher serves.

## Build

```bash
pio run -e esp32-c3-supermini
```

GitHub Actions builds every board when a release is published; on pull requests it runs the tests and compiles every board.

Other environments: `esp32-c3`, `esp32-c3-zero`, `esp32-c6`, `esp32dev`, `esp32dev-2mb`, `esp32-s3`, `esp32-s3-t-energy`, `esp32-s2`, `nuclearcounter`, `esp32-c5`, `esp32-c5-zero`, `esp32-c5-xiao`.

The `esp32-c5`, `esp32-c5-zero` and `esp32-c5-xiao` builds have no RX5808 pins: the C5 receives the VTX itself. See [docs/ESP32_C5.md](docs/ESP32_C5.md).

Tests, no hardware needed: `bash test/unit/run.sh` (needs g++). The others are in [test/tools](test/tools/README_ROTORHAZARD.md).

`esp32-s2` has no working default pins (an S2 has no GPIO23 and no ADC on GPIO34): it needs pins stored in NVS, or its own block in `config.h`.

Pin maps live in `src/config/config.h`. ESP32-C3 SuperMini defaults:

| ESP32-C3 | RX5808 |
| --- | --- |
| GPIO3 | RSSI |
| GPIO6 | DATA |
| GPIO4 | CLK |
| GPIO7 | SEL (LE) |

## RotorHazard

1. Flash this firmware.
2. Plug the board into the RotorHazard server over USB.
3. Add it as a timing node.

Do not open a serial monitor while RotorHazard is connected. Text on that port breaks the binary protocol.

The RotorHazard-side flasher plugin now lives in
[RaceFPV/starforge-plugin](https://github.com/RaceFPV/starforge-plugin) so it can be listed in the
community plugin database (one plugin per repository). It flashes a bare C5 from the
timer's own UI.
