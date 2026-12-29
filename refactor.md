# Refactor handoff (temporary - delete before merging to main)

For an AI or person reviewing branch `refactor`. Base: `main` at `f578ad9` (2.3.3).

**Status: every board builds, every host check passes. Never run on real hardware.**

## The request

Refactor as much as possible, consolidate code, keep config in one place, stay
fully working and compatible with StarForgeOS (now on its own refactored `main`),
RotorHazard and FPVGate, make the radio, serial and link code fast, clean and
stable, and raise anything very concerning.

## Where things went

| Was | Now |
|---|---|
| Two firmwares in one tree: `node_mode` + `timing_core` (one seat), `rh_node` + `seat_engine` (eight) | One: every board runs `rh_node` + `seat_engine` |
| RX5808 and ADC code inside `timing_core` | `src/receiver/rx5808_sampler.*` |
| `receiver/c5_radio.*`, a second C5 receiver no environment built | gone |
| Timing task + mutex + loop | the loop only; nothing is shared, so nothing is locked |
| Pin globals, `config_globals.h`, dead macros | `src/config/config.h`; NVS pins in `config_loader.cpp`, same keys |
| Bench switches (`C5_FAST_HOP`, `SF_BENCH_SKIP`, ...) | removed; counters kept behind `-DSF_BENCH=1` |
| 13 repeated environments | shared `[c3]`, `[c5]`, `[wroom]`, `[usb_jtag]` sections |

## Bugs fixed

One-seat boards (RX5808):

- **RSSI updated about four times a second** where the ADC ran by DMA (C3, C6,
  S3): 256-sample frames at 1 kHz, and ESP-IDF hands over only full frames. In a
  simulation of the old code, 0 of 10 passes of 400 ms were counted. Now 1 kHz.
- **Phantom laps**: a pass within 3 s of the last one was not dropped but kept and
  recorded later.
- A pass ended on the first dip under ENTER; EXIT was not used as hysteresis.
- Lap and peak buffers were shared between two tasks without a lock, and a read
  that could not get the lock reported frequency 0 and RSSI 0.
- 50-100 KB were allocated for an RSSI history nothing read.
- `esp32dev-2mb` images declared 4 MB of flash; ESP-IDF refuses to start when the
  chip is smaller than the image says.

C5:

- **The UART link printed text on the USB port**, into RotorHazard's binary protocol,
  every time a host connected or went quiet.
- "ms since last pass" and the node's clock started over every 71.6 minutes.
- `PASS.peak` was the highest level since the last retune, not the pass's.
- A repeated `SET_FREQ`/`SET_SEATS` with the same frequency dropped a pass in progress.
- A half-valid `SET_SEATS` was half applied; bad thresholds were accepted.
- With no UART host the UART driver was reinstalled every 1.15 s, stalling the sampler.
- The C5-Zero's antenna switch was never set in the eight-seat build.

All: a stray write byte swallowed the commands after it (100 ms timeout now); 0x7E,
RotorHazard's `JUMP_TO_BOOTLOADER`, was answered with bench counters.

## Behaviour changes to agree with

- One-seat boards time a pass at the middle of its peak and report it 300 ms after
  the level fell under EXIT; dips shorter than that are the same pass. The node no
  longer enforces a 3 s minimum lap: RotorHazard has its own setting.
- A VTX switching on is not counted as a pass on one-seat boards either.
- One-seat boards accept 0 and 1111 MHz as "seat off" and obey `FORCE_END_CROSSING`.
- They still report API 35, `ESP32_<version>`, `ESP32`, and refuse anything outside
  5645-5945 MHz, as before.
- S3 builds no longer set `CORE_DEBUG_LEVEL=3`.
- `esp32-s2` is no longer supported, at the owner's request: its default pins do not
  exist on that chip, so it never worked as shipped. A board without a pin block in
  `config.h` is now a build error instead of getting the WROOM pins.

## Deliberately not changed

- The order of PHY calls in a hop, the settle time, the gain, the filters and their
  constants (the Kalman filter was compared with the old one over 2 million readings).
- `src/multipilot/{sf_link,rh_node,seat_engine}` keep their paths and interfaces:
  StarForgeOS's tests compile them by path. `sf_link.cpp` has three `#if
  defined(ARDUINO)` for its stubs.

## Verified

`test/unit/run.sh` (with address and undefined-behaviour sanitizers; two of the tests
run the whole firmware on a simulated board), StarForgeOS `test/compat` and `test/web`
against this tree, the real `rh-server` with an eight-seat and a one-seat node on a
PTY, the mock server, and all 12 environments plus `SF_BENCH=1` and a C5 with an RX5808.

## Not verified

- **Anything on hardware.** First: a one-seat C3 (`0x0D` loop time near 1000 us, levels
  as before, laps), then a C5 (rate near 1 kHz per seat, levels unchanged).
- All boards but the C5 build against the framework's moving `stable` release.
