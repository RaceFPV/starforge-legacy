// The C5's own 5 GHz radio as an RSSI receiver that can hop between seats.
//
// Tuning goes through libphy functions that are not public API. The C5
// environments pin the framework whose library they were checked against;
// docs/ESP32_C5.md says how to re-check them before moving that pin.
//
// Facts taken from the reference implementation's published notes (settle
// window, that the PLL is settled when the call returns); no code from it is
// used, and none of it is copied here.
#ifndef MP_C5_HOP_RADIO_H
#define MP_C5_HOP_RADIO_H

#include <stdint.h>

#include "config/config.h"

#if SF_RECEIVER_C5_NATIVE

namespace mp {

class C5HopRadio {
public:
    // Wi-Fi bring-up once (receive only: station mode that never connects,
    // 5 GHz, promiscuous so the receive chain stays on). Returns false when
    // the radio cannot start; readings then stay at the noise floor.
    bool begin();

    // Synthesizer-only retune, ~100 us. Does nothing when the radio is not up.
    void hop(uint16_t mhz);

    // One raw reading in dBm at the current frequency.
    int16_t readDbm() const;

    // Forced RX gain index (0..89). Only writes the hardware register
    // when the value actually changes so the front end is not disturbed.
    uint8_t rxGain() const { return rxGain_; }
    bool setRxGain(uint8_t index);

    // RotorHazard's 0-255 scale, linear in dB.
    static uint8_t toRssi(int16_t dbm);

    // FPVGate's 10-bit 0-1023 scale (4..1019), linear in dB.
    static uint16_t toRssi10(int16_t dbm);

private:
    bool ready_ = false;
    uint8_t rxGain_ = C5_RX_GAIN_INDEX;
    uint8_t maxRxGain_ = 89;
};

}  // namespace mp

#endif  // SF_RECEIVER_C5_NATIVE
#endif  // MP_C5_HOP_RADIO_H
