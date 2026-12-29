#ifndef RX5808_PINS_H
#define RX5808_PINS_H

#include <stdint.h>

struct Rx5808Pins {
    uint8_t rssi;
    uint8_t data;
    uint8_t clk;
    uint8_t sel;
};

#endif  // RX5808_PINS_H
