#include "hardware/status_led.h"

#include <Arduino.h>

#include "config/config.h"

#if defined(STATUS_LED_PIN)

namespace {
constexpr uint32_t kPeriodMs = 2000, kOnMs = 300;
bool lit = false;

void show(bool on) {
    lit = on;
#if STATUS_LED_WS2812
    rgbLedWrite(STATUS_LED_PIN, 0, on ? 20 : 0, 0);
#else
    digitalWrite(STATUS_LED_PIN, on ? HIGH : LOW);
#endif
}
}  // namespace

void statusLedBegin() {
#if !STATUS_LED_WS2812
    pinMode(STATUS_LED_PIN, OUTPUT);
#endif
    show(true);
}

void statusLedUpdate() {
    const bool on = millis() % kPeriodMs < kOnMs;
    if (on != lit) show(on);
}

#else

void statusLedBegin() {}
void statusLedUpdate() {}

#endif
