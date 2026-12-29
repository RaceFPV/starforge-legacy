// A board for main.cpp to run on: a clock, two serial ports, and VTXs in the air.
#pragma once
#include <Arduino.h>
#include <Preferences.h>

#include "system/serial_guard.h"

void setup();
void loop();

// Starts near the 32-bit microsecond wrap when a test wants it to.
int64_t simUs = 0;
int64_t esp_timer_get_time() { return simUs; }
uint32_t millis() { return (uint32_t)(simUs / 1000); }
void delay(uint32_t ms) { simUs += (int64_t)ms * 1000; }
void delayMicroseconds(uint32_t us) { simUs += us; }
void vTaskDelay(uint32_t ticks) { simUs = (simUs / 1000 + ticks) * 1000; }
void taskYIELD() { simUs += 2; }
void pinMode(uint8_t, uint8_t) {}
void rgbLedWrite(uint8_t, uint8_t, uint8_t, uint8_t) {}
void silenceSystemOutput() {}
Port Serial, Serial1;
std::map<std::string, uint8_t> nvs;

int failures = 0;
#define CHECK(cond)                                                                       \
    do {                                                                                  \
        if (!(cond)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++failures; } \
    } while (0)

// A pilot passing the gate: strength 0..1, a 400 ms wide triangle around each
// time in `passes`.
struct Vtx {
    uint16_t mhz;
    std::vector<int64_t> passes;
    double strength() const {
        double best = 0;
        for (int64_t p : passes) {
            const double off = fabs((double)(simUs - p)) / 1000.0;
            if (off < 200) best = fmax(best, 1 - off / 200);
        }
        return best;
    }
};
std::vector<Vtx> air;
double onAir(uint16_t mhz) {
    double best = 0;
    for (const Vtx& v : air) if (v.mhz == mhz) best = fmax(best, v.strength());
    return best;
}

void runMs(uint32_t ms) {
    const int64_t end = simUs + (int64_t)ms * 1000;
    while (simUs < end) loop();
}

// One RotorHazard exchange over USB: what the server gets for a command.
std::vector<uint8_t> ask(uint8_t cmd) {
    Serial.out.clear();
    Serial.in.push_back(cmd);
    runMs(3);
    return Serial.out;
}
void tell(uint8_t cmd, std::vector<uint8_t> payload) {
    uint8_t sum = 0;
    Serial.in.push_back(cmd);
    for (uint8_t b : payload) { Serial.in.push_back(b); sum = (uint8_t)(sum + b); }
    Serial.in.push_back(sum);
    runMs(120);   // time to retune
}
void tellFreq(uint16_t mhz) { tell(0x51, {(uint8_t)(mhz >> 8), (uint8_t)mhz}); }
int be16(const std::vector<uint8_t>& r, size_t at) { return r.size() < at + 2 ? -1 : r[at] << 8 | r[at + 1]; }
bool sumOk(const std::vector<uint8_t>& r, size_t len) {
    uint8_t sum = 0;
    for (size_t i = 0; i < len && i < r.size(); ++i) sum = (uint8_t)(sum + r[i]);
    return r.size() == len + 1 && r[len] == sum;
}
std::string text(const std::vector<uint8_t>& r) {
    std::string s;
    for (uint8_t b : r) if (b >= 32 && b < 127) s += (char)b;
    return s;
}
