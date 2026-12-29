#ifndef CONFIG_LOADER_H
#define CONFIG_LOADER_H

#include "receiver/rx5808_pins.h"

// The RX5808 pins to use: config.h's, unless a custom set is stored and enabled
// in NVS (namespace "sfos_pins", written by StarForge firmware).
Rx5808Pins loadRx5808Pins();

#endif  // CONFIG_LOADER_H
