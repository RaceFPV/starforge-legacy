# ESP32-C5: built-in receiver

On an ESP32-C5 the chip's own 5 GHz radio is the receiver. There is no RX5808
and no RSSI wiring: fit a 5.8 GHz antenna and plug the board into the
RotorHazard server over USB, where it appears as **eight** timing nodes, or into
a StarForgeOS or FPVGate timer over its UART ([STARFORGE_LINK.md](STARFORGE_LINK.md)).

The measurements behind the settings, and the node protocol, are in
[ROTORHAZARD_8PILOT.md](ROTORHAZARD_8PILOT.md).

## Boards

| Environment | Board | Notes |
|---|---|---|
| `esp32-c5` | Espressif ESP32-C5-DevKitC-1 | Use the native **USB** port, not the UART port. RGB LED on GPIO27. |
| `esp32-c5-zero` | Waveshare ESP32-C5-Zero | Onboard antenna by default; build with `-DC5_ANT_EXTERNAL=1` for the IPEX connector (GPIO26). RGB LED on GPIO27. |
| `esp32-c5-xiao` | Seeed Studio XIAO ESP32-C5 | Native USB-C, 8 MB flash. **Fit the u.FL antenna** (the board is deaf without it); a 5.8 GHz antenna beats the bundled dual-band one for our use. Plain LED on GPIO27 (no WS2812). |

Flash the XIAO (`esp32-c5-xiao`) from the browser at
<https://starforge.racefpv.io/> — **Device → starforge-legacy — C5 daughterboard**.
The DevKitC and Zero are not in the flasher; build and flash them with PlatformIO
(e.g. `pio run -e esp32-c5-zero --target upload`). The C5's bootloader goes at
**0x2000**, not 0x0; CLI flashing needs esptool 4.8.1 or later.

## How it works

One loop does everything. Each pass visits every enabled seat (about 1 ms for
eight):

1. **Hop** (`c5_hop_radio.cpp`): only the synthesizer is retuned, with the PHY
   library's own stages, about 107 us. Any frequency in MHz works, including R8
   and E6-E8, which are not Wi-Fi channels.
2. **Read**: wait `C5_HOP_SETTLE_US`, then read the PHY's signal-RSSI register.
3. **Filter** (`c5_seat_sampler.cpp`), per seat: median of `C5_MP_MEDIAN_N`, then
   `burst_filter.h` (opening drops Wi-Fi spikes, closing fills dropouts), then a
   light Kalman filter. dBm becomes 0..255, linear in dB.
4. **Detect** (`seat_engine.cpp`).

At start-up the Wi-Fi driver is put on one 5 GHz channel in a station mode that
never connects or scans, power saving off, promiscuous so the receiver stays on,
and the PHY's periodic tracking is stopped, because it would move the channel
under a hop. Nothing is transmitted. The RX gain is fixed once and not touched
again (`C5_RX_GAIN_INDEX`).

### Settings (build flags)

Defaults are in `src/config/config.h`.

| Flag | Default | Meaning |
|---|---|---|
| `C5_RSSI_DBM_FLOOR` / `C5_RSSI_DBM_CEIL` | -100 / -20 | dBm that reads as RSSI 0 and as 255 |
| `C5_RX_GAIN_INDEX` | 24 | fixed RX gain, 0 is the most |
| `C5_HOP_SETTLE_US` | 15 | wait between a hop and its reading |
| `C5_MP_MEDIAN_N` | 31 | readings of one seat the median covers |
| `C5_MP_FILTER_OPEN` / `C5_MP_FILTER_CLOSE` | 3 / 5 | burst filter windows, in readings of one seat |
| `C5_ANT_EXTERNAL` | 0 | C5-Zero only: 1 selects the IPEX antenna |
| `SF_RECEIVER_C5_NATIVE` | 1 on C5 | 0 makes a C5 drive an external RX5808 as one seat (RSSI GPIO1, DATA GPIO5, CLK GPIO4, SEL GPIO6) |
| `SF_BENCH` | 0 | 1 adds the sampler counters of ROTORHAZARD_8PILOT.md, 5.1 |

The 0-255 scale is linear in dB at about 3.2 counts per dB. RotorHazard's
enter/exit levels need setting fresh for C5 nodes; do not copy them from RX5808
nodes. The built-in 120/100 is near the idle level (about 117): until the host
sends its own, a seat can sit in a crossing with no VTX on.

## Serial output

The USB port carries RotorHazard's binary protocol, so stray text breaks it. On
the C3, C5, C6 and S3 the ESP-IDF console also writes to that port, so
`silenceSystemOutput()` (`src/system/serial_guard.*`) turns off ESP-IDF logging
and the ROM printf channels the Wi-Fi and PHY libraries use. Crash dumps are not
affected. `-DSF_SILENCE_SYSTEM_OUTPUT=0` keeps them on for debugging.

## Risks

- **Undocumented PHY functions.** The functions declared at the top of
  `c5_hop_radio.cpp`, and the `phy_param` offsets below them, are Espressif
  internals. The C5 environments are pinned to pioarduino 55.03.312 (arduino-esp32
  3.3.12, ESP-IDF 5.5.5), the version whose `libphy.a` they were checked against.
  Before moving the pin, check that they still exist, then compare the
  disassembly of `phy_set_rf_freq_offset` (the stages, and the offsets it uses)
  and test on hardware:
  ```bash
  L=~/.platformio/packages/framework-arduinoespressif32-libs/esp32c5/ld/libphy.a
  riscv32-esp-elf-nm -g --defined-only $L | grep -E "sigrssi|rfpll_set_freq|rfpll_sdm|freq_i2c_new|restart_cal|i2c_sdm_en|ckgen_5g|mem_change_5g|param_track_tot|phy_param$"
  ```
  `phy_get_sigrssi` should still be a plain read of bits 8-15 of register
  `0x600A706C`, sign-extended.
- **Driver retuning behind our back.** Nothing in this mode should make the
  Wi-Fi driver change channel, but if a reading collapses to the noise floor
  mid-race, that is the first suspect.

## Provenance

This code was written from scratch for StarForge. No code from FPVGateC5RX,
esp-sdr, C5VRX or double-ESP-resso was read or used.

| Fact | Source |
|---|---|
| Which libphy functions read signal RSSI and tune by MHz; that a 5 GHz "channel" inside the PHY is the frequency in MHz; that Wi-Fi packets show as 1-3 ms spikes and a VTX reading dips for 1-6 ms | The public documentation (not code) of FPVGateC5RX. Facts only. |
| Function signatures and register behaviour | Disassembly of Espressif's Apache-2.0 `libphy.a` for the C5 (arduino-esp32 3.3.12) |
| Wi-Fi start-up, country, band mode and promiscuous calls | ESP-IDF `esp_wifi.h` (Apache-2.0) |
| Waveshare C5-Zero antenna switch (GPIO26, LOW = onboard) and RGB LED (GPIO27) | arduino-esp32 `variants/waveshare_esp32_c5_zero/pins_arduino.h` |
| ESP-IDF console routing on the C5 (secondary USB Serial/JTAG output) | The arduino-esp32 C5 `sdkconfig` |

## Bench checklist

After a change to the radio, the filters or the framework version:

1. Connect RotorHazard. It should find eight nodes with no garbage on connect.
2. VTX at 1 m on R1, R4, R8 and E6 in turn: the seat on that channel rises, its
   neighbours do not.
3. VTX off, busy Wi-Fi nearby: the reading sits flat near the floor.
4. VTX on, steady, for 100 s: a flat line and no laps.
5. Change frequency several times: the seat follows and no lap registers.
6. 30 minutes with eight seats: no reset, no drop to the floor.
7. Fly passes alongside an RX5808 node on the same pilot and compare lap times.

## Preparing a node

Flash the board with the [browser flasher](https://starforge.racefpv.io/)
(Device → starforge-legacy — C5 daughterboard; covers the XIAO over the C5's own
USB) before it goes on the timer. It writes the C5 parts to the right addresses:
bootloader `0x2000`, partitions `0x8000`, app `0x10000`.

Once flashed, plugging the board into the RotorHazard host is the whole setup -
it appears as `/dev/ttyACM0` (`/dev/serial/by-id/usb-Espressif*` is more stable
when a second board is present) and is added to `GENERAL.SERIAL_PORTS`.

Flashing a board *while RotorHazard is running it* is not supported: the server
holds the port and the board reboots when it is opened.

A RotorHazard plugin that does this from the timer's own UI - for a spare board,
never the one being timed - lives in
[RaceFPV/starforge-plugin](https://github.com/RaceFPV/starforge-plugin). RotorHazard plugins
cannot do it either on this server - a plugin can register a panel but not ship
the page behind it, and it has no way to release the port the server owns.
