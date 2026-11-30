# StarForge Link (C5 side)

Implementation notes for the UART link that turns this firmware into a
daughterboard for StarForgeOS. The wire format is defined once, in the host
repo: `StarForgeOS/docs/DAUGHTERBOARD_PROTOCOL.md`. This file covers only what
changes here.

## What this does not change

- The USB CDC RotorHazard node protocol stays exactly as it is: API 36,
  eight seats, silent writes, `READ_CURNODE_INDEX` confirmation.
- The sampler, the median filter (`C5_MP_MEDIAN_N 31`) and lap detection are
  untouched. This link is a second way to talk to the same engine.
- No mode switch. Both transports are live at once, so one board can serve a
  RotorHazard server over USB while a StarForgeOS host reads it over UART.

## UART

| | pin |
|---|---|
| RX (from host TX) | **GPIO23** (XIAO D4) |
| TX (to host RX) | **GPIO24** (XIAO D5) |

- `uart_set_pin()` explicitly — UART1's defaults are a different pair.
- 921600 8N1, RX ring buffer of at least 1024 bytes.
- These are the XIAO's I2C-labelled pins, not its TX/RX pads (GPIO11/12); the
  harness is wired this way to match the host's UART0 pins.
- GPIO23/24 are both strapping-free and safe at boot.

## Wiring compatibility (do not pin one pair)

This harness is wired like FPVGate's *legacy* XIAO layout, but FPVGate's current
standard is the other pair. The firmware must not care:

| pair | RX | TX | origin |
|---|---|---|---|
| standard | GPIO12 (D7) | GPIO11 (D6) | UART1 defaults, FPVGate `c5mkaio` |
| **legacy (this harness)** | **GPIO23 (D4)** | **GPIO24 (D5)** | FPVGate `xiaoc5`, early C5MK AIO |

Open both pairs at boot and adopt whichever delivers a valid frame. It costs one
spare UART instance and removes the entire class of "flashed the wrong image,
link dead" failures — including for users moving between StarForge and FPVGate.

Because the harness is expected to move to FPVGate's D6/D7 standard soon, make
the UART pin pair a single table entry and report the adopted pair in
`HELLO_ACK.link` — the host displays it, so a wrong or half-moved harness shows
up immediately instead of looking like a firmware fault. Nothing else about the
link is pin-specific.

Power comes from the host's **5 V**, not 3V3: the radio's start-up burst exceeds
the S3 regulator, which is why FPVGate calls this out explicitly.

## Runtime seat count

`active_seats` becomes a variable, 1..8, default 8 so existing behaviour is
unchanged. `SET_SEATS` sets it and supplies the frequencies.

Dwell scales with the count — the hop loop divides its budget by
`active_seats`, so four seats roughly doubles the per-seat rate. `SF_SEAT_COUNT`
(8) stays the compile-time maximum.

## Messages this side must implement

Host → node: `HELLO`, `SET_SEATS`, `SET_FREQ`, `SET_THRESHOLDS`, `ARM`,
`DISARM`, `TIME_SYNC`, `SET_REPORT`.
Node → host: `HELLO_ACK`, `PASS`, `LEVELS`, `STATUS`, `TIME_SYNC_ACK`, `NAK`.

Rules worth stating because they are easy to get wrong:

- `TIME_SYNC_ACK` is answered **immediately**, not queued to the sampler tick;
  its accuracy is the whole point of the exchange.
- `PASS.enter_us` is stamped at the ENTER crossing, in node microseconds since
  boot. That value is the lap time reference, so it must be captured in the
  sampler, not reconstructed when the frame is sent.
- `LEVELS` is a reporting rate (default 10 Hz), not a sampling rate. Never put
  sampled data in it beyond the current level per seat.
- A `NAK` must leave state untouched: rejected frequency, rejected threshold.

## Suggested layout

```
src/multipilot/sf_link.h        framing, CRC16-CCITT, message structs
src/multipilot/sf_link.cpp      UART reader task, dispatch, time sync
src/multipilot/sf_link_host.h   host-facing glue: seats, thresholds, pass hook
```

The pass hook already exists for the RH path — reuse it rather than adding a
second detection path, so both transports report identical passes.

## Acceptance

1. `HELLO`/`HELLO_ACK` round trip with version and seat count.
2. Four seats, four VTX restarts, exactly four `PASS` events, zero phantoms.
3. USB RotorHazard node behaviour unchanged with the UART link active — re-run
   the existing eight-seat test on the Pi.
4. `TIME_SYNC` offset stable within ±200 µs over ten minutes.
