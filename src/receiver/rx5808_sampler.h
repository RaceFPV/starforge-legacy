// Drives seat 0 of the engine from an external RX5808: tuned over its serial
// bus, RSSI on an ADC pin.
//
// Everything happens in loop(), one sample per pass and one pass per
// millisecond, so there is no second task and nothing to lock.
#ifndef RX5808_SAMPLER_H
#define RX5808_SAMPLER_H

#include <stdint.h>

#include "config/config.h"

#if !SF_RECEIVER_C5_NATIVE

#include "filters/kalman.h"
#include "multipilot/rh_node.h"
#include "receiver/rx5808_pins.h"

class Rx5808Sampler {
public:
    // Must be called after RhNode::begin().
    void begin(mp::RhNode* node, const Rx5808Pins& pins);

    // Follow the seat's frequency and take one sample, then sleep one tick.
    void tick();

private:
    void tune(uint16_t mhz);
    void writeRegister(uint8_t address, uint32_t value);
    void sendBit(bool bit);
    uint8_t readRssi() const;

    mp::RhNode* node_ = nullptr;
    Rx5808Pins pins_ = {};
    KalmanFilter filter_{RX5808_KALMAN_PROCESS, RX5808_KALMAN_MEASURE};
    uint16_t tuned_ = 0;
    uint32_t tunedAtMs_ = 0;
    bool settling_ = false;
};

#endif  // !SF_RECEIVER_C5_NATIVE
#endif  // RX5808_SAMPLER_H
