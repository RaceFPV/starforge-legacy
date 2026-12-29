# StarForge Link (C5 side)

Implementation notes for the UART link that turns this firmware into a
daughterboard for StarForgeOS. The wire format is defined once, in the host
repo: `StarForgeOS/docs/DAUGHTERBOARD_PROTOCOL.md`. This file covers only what
changes here.

The code is `src/multipilot/sf_link.*`. Both transports are always live: one board
can serve a RotorHazard server over USB and a StarForgeOS host over the UART, and
both report the same passes from the same engine. Nothing in the link may print
to USB.

## UART

UART1, 921600 8N1. The firmware tries two pin pairs in turn, about a second each, and
stays on the one that delivers a valid frame; after 15 s of silence it goes back to
trying. The table is `kPairs`:

| Board | first (RX/TX) | second |
|---|---|---|
| `esp32-c5-xiao` | GPIO12/11 (D7/D6): FPVGate standard | GPIO23/24 (D4/D5): FPVGate's older layout, early C5MK AIO |
| `esp32-c5-zero`, `esp32-c5` | GPIO4/5: FPVGate `c5zero` | GPIO12/11 |

`HELLO_ACK.link` reports the pair in use, so a wrong harness shows up on the host.

Power comes from the host's **5 V**, not 3V3: the radio's start-up burst exceeds
the S3 regulator.

## Rules

- `TIME_SYNC` is answered at once: its accuracy is the point of the exchange.
- `PASS.enter_us` is the middle of the pass's peak, the instant RotorHazard gets
  over USB, on the node's microsecond clock. It is sent when the pass ends, 300 ms
  after the level fell under EXIT. `peak` is that pass's peak.
- A pass from while no host was listening is sent when one returns, unless it is
  more than 65 s old.
- `LEVELS` is a reporting rate (10 Hz unless the host changes it), not a sampling
  rate.
- A `NAK` changes nothing: a frequency outside 5000-6000 MHz (one bad entry
  refuses the whole `SET_SEATS` table), thresholds with ENTER 0 or EXIT above
  ENTER.
- Naming the frequency a seat already has does not restart that seat.
- Fewer active seats means more readings for each.

Tested from the host's side by `StarForgeOS/test/compat/run.sh`, and in
`test/firmware/test_c5_board.cpp`.

## FPVGate C5Link cross-compatibility

UART1 also auto-detects Louis Hitchcock's FPVGate C5Link wire protocol
(implemented for cross-compatibility with written permission) on the same
runtime pin-pair prober, with no mode switch or separate firmware build:

- **Auto-detection**: `SfLinkNode` runs both the StarForge binary decoder
  (`0xA5 0x5A` + CRC-16) and the FPVGate text command decoder (`Q`, `F`, `G`,
  `P` with `*HH` XOR checksum) on UART1. Whichever protocol delivers a valid
  command adopts the pin pair and peer mode; silence resets to probing so a
  board can be hot-swapped between StarForgeOS and FPVGate hosts.
- **Protocol v2 advertised**: `S` status replies advertise wire protocol `2`
  with board id `sf-xiaoc5` / `sf-c5zero` / `sf-c5`. This enables FPVGate's
  multi-pilot `P` scan mode and binary `0xA5 'M'` scan records (CRC-8 poly
  `0x07`) while blocking C5MK-only over-UART firmware updates (`firmware < 3`).
- **StarForge signal pipeline retained**: FPVGate scan records stream from
  `C5SeatSampler` (StarForge's own median/Burst/Kalman pipeline) mapped to
  10-bit `0..1023` via `C5HopRadio::toRssi10()`; USB RotorHazard API 36 stays
  live concurrently.
