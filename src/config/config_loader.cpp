#include "config/config_loader.h"

#include <Preferences.h>

#include "config/config.h"

Rx5808Pins loadRx5808Pins() {
    Rx5808Pins pins = {RSSI_INPUT_PIN, RX5808_DATA_PIN, RX5808_CLK_PIN, RX5808_SEL_PIN};
    Preferences prefs;
    // Read-only: a namespace that does not exist is the normal case.
    if (!prefs.begin("sfos_pins", true)) return pins;
    if (prefs.getUChar("pin_enabled", 0) != 0) {
        pins.rssi = prefs.getUChar("pin_rssi_input", pins.rssi);
        pins.data = prefs.getUChar("pin_rx5808_data", pins.data);
        pins.clk = prefs.getUChar("pin_rx5808_clk", pins.clk);
        pins.sel = prefs.getUChar("pin_rx5808_sel", pins.sel);
    }
    prefs.end();
    return pins;
}
