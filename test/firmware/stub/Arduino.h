// The part of Arduino the firmware uses, on a simulated clock (sim.h).
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <deque>
#include <vector>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define ADC_11db 3
#define SERIAL_8N1 0

uint32_t millis();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
void analogSetAttenuation(int);
uint16_t analogRead(uint8_t pin);
void rgbLedWrite(uint8_t pin, uint8_t r, uint8_t g, uint8_t b);
void vTaskDelay(uint32_t ticks);
void taskYIELD();

struct Port {
    std::deque<uint8_t> in;     // to the firmware
    std::vector<uint8_t> out;   // from the firmware
    int rx = -1, tx = -1, begins = 0;

    void begin(unsigned long) {}
    void begin(unsigned long, int, int r, int t) { rx = r; tx = t; ++begins; }
    void end() {}
    bool setPins(int r, int t) { rx = r; tx = t; return true; }
    void setRxBufferSize(size_t) {}
    void setTxBufferSize(size_t) {}
    int available() { return (int)in.size(); }
    int read() {
        if (in.empty()) return -1;
        const uint8_t b = in.front();
        in.pop_front();
        return b;
    }
    size_t write(const uint8_t* d, size_t n) { out.insert(out.end(), d, d + n); return n; }
};
extern Port Serial;    // USB
extern Port Serial1;   // UART1
