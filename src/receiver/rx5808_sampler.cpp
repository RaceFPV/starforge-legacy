#include "receiver/rx5808_sampler.h"

#if !SF_RECEIVER_C5_NATIVE

#include <Arduino.h>
#include <esp_timer.h>
#include <math.h>

namespace {
constexpr uint8_t REG_SYNTH_B = 0x01;
constexpr uint8_t REG_POWER = 0x0A;
constexpr uint8_t REG_STATE = 0x0F;
// Everything a timing node does not use (audio, video out) powered down.
constexpr uint32_t POWER_RSSI_ONLY = 0b11010000110111110011;
}  // namespace

void Rx5808Sampler::begin(mp::RhNode* node, const Rx5808Pins& pins) {
    node_ = node;
    pins_ = pins;

    pinMode(pins_.rssi, INPUT);
    analogSetAttenuation(ADC_11db);  // full 0-3.3 V range

    pinMode(pins_.data, OUTPUT);
    pinMode(pins_.clk, OUTPUT);
    pinMode(pins_.sel, OUTPUT);
    digitalWrite(pins_.sel, HIGH);
    digitalWrite(pins_.clk, LOW);
    digitalWrite(pins_.data, LOW);
    delay(100);  // module power-up

    writeRegister(REG_STATE, 0);  // reset: wakes the module into a known state
    delay(10);
    writeRegister(REG_POWER, POWER_RSSI_ONLY);
    delay(10);
}

void Rx5808Sampler::tick() {
    if (node_ == nullptr) return;
    // One pass per tick keeps the sample rate at 1 kHz and feeds the idle task.
    vTaskDelay(1);

    if (!node_->engine().enabled(0)) {
        filter_.reset();
        return;
    }
    const uint16_t mhz = node_->engine().frequency(0);
    if (mhz != tuned_) {
        tune(mhz);
        return;
    }
    if (settling_) {
        if (millis() - tunedAtMs_ < RX5808_TUNE_MS) return;
        settling_ = false;
        filter_.reset();  // nothing of the old channel in the new level
    }
    const float level = filter_.filter(readRssi());
    node_->sample(0, (uint8_t)lroundf(level), (uint32_t)esp_timer_get_time());
}

uint8_t Rx5808Sampler::readRssi() const {
    uint32_t sum = 0;
    for (int i = 0; i < RX5808_ADC_READS; ++i) {
        // The module's RSSI tops out around 2 V, half of the 12-bit range.
        const uint16_t raw = analogRead(pins_.rssi);
        sum += raw > 2047 ? 2047 : raw;
    }
    return (uint8_t)((sum / RX5808_ADC_READS) >> 3);
}

void Rx5808Sampler::tune(uint16_t mhz) {
    const uint32_t since = millis() - tunedAtMs_;
    if (tuned_ != 0 && since < RX5808_BUS_GAP_MS) delay(RX5808_BUS_GAP_MS - since);

    const uint16_t tf = (mhz - 479) / 2;
    writeRegister(REG_SYNTH_B, ((uint32_t)(tf / 32) << 7) | (tf % 32));

    tuned_ = mhz;
    tunedAtMs_ = millis();
    settling_ = true;
}

// 25 bits, LSB first: address (4), write flag, data (20).
void Rx5808Sampler::writeRegister(uint8_t address, uint32_t value) {
    const uint32_t frame = (address & 0x0Fu) | (1u << 4) | (value << 5);
    digitalWrite(pins_.sel, LOW);
    for (uint8_t i = 0; i < 25; ++i) sendBit((frame >> i) & 1u);
    digitalWrite(pins_.sel, HIGH);
    digitalWrite(pins_.data, LOW);
}

void Rx5808Sampler::sendBit(bool bit) {
    digitalWrite(pins_.data, bit ? HIGH : LOW);
    delayMicroseconds(300);
    digitalWrite(pins_.clk, HIGH);
    delayMicroseconds(300);
    digitalWrite(pins_.clk, LOW);
    delayMicroseconds(300);
}

#endif  // !SF_RECEIVER_C5_NATIVE
