// StarForge Legacy: a RotorHazard timing node on USB.
//
//   receiver  ->  SeatEngine (levels, passes)  ->  RhNode (RotorHazard, USB)
//                                              ->  SfLinkNode (StarForgeOS or
//                                                  FPVGate host, C5 UART)
//
// The receiver is the C5's own radio hopping over eight seats, or one RX5808.
// Everything runs in loop(); there are no other tasks.
#include <Arduino.h>
#include <esp_timer.h>

#include "config/config.h"
#include "hardware/status_led.h"
#include "multipilot/rh_node.h"
#include "system/serial_guard.h"

#if SF_RECEIVER_C5_NATIVE
#include "multipilot/c5_seat_sampler.h"
#include "multipilot/sf_link.h"
static mp::C5SeatSampler sampler;
static SfLinkNode sfLink;
#else
#include "config/config_loader.h"
#include "receiver/rx5808_sampler.h"
static Rx5808Sampler sampler;
#endif

static mp::RhNode node;

static uint32_t nowUs() { return (uint32_t)esp_timer_get_time(); }

// Protocol replies only; nothing else may write to this port. No flush(): write()
// already starts the transfer, and flush() would stop the sampler for a
// millisecond or more on every reply.
static void serialWrite(void*, const uint8_t* data, unsigned len) { Serial.write(data, len); }

void setup() {
    Serial.begin(UART_BAUD_RATE);
    silenceSystemOutput();
    delay(200);
    // Drop bootloader text so it is not parsed as a node command.
    while (Serial.available()) Serial.read();

    node.begin(SF_SEAT_COUNT, ENTER_RSSI, EXIT_RSSI, serialWrite, nullptr, nullptr, nullptr);

    // Every seat starts on a real frequency: RotorHazard refuses a node that
    // reads back 0. The host replaces these from its profile.
#if SF_RECEIVER_C5_NATIVE
    // "c5_generic" says only that every seat is an ESP32-C5 receiver reachable
    // through the standard node protocol.
    node.setIdentity(SF_FW_VERSION, "c5_generic", __DATE__, __TIME__);
    static const uint16_t kRaceband[8] = {5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917};
    for (unsigned i = 0; i < SF_SEAT_COUNT; ++i) {
        node.engine().setFrequency(i, kRaceband[i], nowUs());
    }
    sampler.begin(&node);
    sfLink.begin(&node, &sampler);
#else
    node.setIdentity("ESP32_" SF_FW_VERSION, "ESP32", __DATE__, __TIME__);
    node.setReceiver(35, RX5808_MIN_MHZ, RX5808_MAX_MHZ);
    node.engine().showLive();
    node.engine().setFrequency(0, RX5808_DEFAULT_MHZ, nowUs());
    sampler.begin(&node, loadRx5808Pins());
#endif

    statusLedBegin();
}

void loop() {
    // Bounded, so the sampler gets its turn even if the host streams commands.
    for (int i = 0; i < 64 && Serial.available() > 0; ++i) {
        node.feed((uint8_t)Serial.read(), nowUs());
    }
    sampler.tick();
#if SF_RECEIVER_C5_NATIVE
    sfLink.tick();
#endif
    statusLedUpdate();
    taskYIELD();
}
