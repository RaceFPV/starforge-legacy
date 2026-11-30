// StarForge link - node side.
//
// A second transport for the same engine. USB CDC still speaks the RotorHazard
// node protocol; this speaks the StarForge protocol over UART, so one board
// serves either host without a mode switch.
//
// Wiring is adopted at runtime: FPVGate standardised the XIAO on D6/D7
// (GPIO11/12) while earlier harnesses use D4/D5 (GPIO23/24). Both are tried, and
// the pair that receives a valid frame is kept. The host is told which one won so
// a half-moved harness is visible instead of looking like a firmware fault.

#ifndef MP_SF_LINK_H
#define MP_SF_LINK_H

#include <Arduino.h>

namespace mp { class RhNode; }

class SfLinkNode {
public:
    void begin(mp::RhNode* node);

    // Call from loop(), as often as possible.
    void tick();

private:
    static constexpr uint8_t PROTO_VER = 0x01;
    static constexpr uint32_t PROBE_MS = 1000;      // per pair, while unadopted
    // A connected host has nothing to say between commands; the host sends a
    // heartbeat every 2 s, so this only fires when the link is genuinely gone.
    static constexpr uint32_t RX_TIMEOUT_MS = 15000; // fall back to probing
    static constexpr uint8_t MAX_PAYLOAD = 48;

    void listen(uint8_t pair);
    void handle(uint8_t type, uint8_t seq, const uint8_t* p, uint8_t n);
    void send(uint8_t type, const uint8_t* p, uint8_t n);
    void nak(uint8_t code);
    void status(uint8_t state, uint8_t code);
    void serviceLevels(uint32_t nowMs);
    void servicePasses(uint32_t nowUs);

    mp::RhNode* node_ = nullptr;
    uint8_t pair_ = 0;
    bool adopted_ = false;
    uint32_t probeSinceMs_ = 0;
    uint32_t lastRxMs_ = 0;
    uint32_t lastLevelsMs_ = 0;
    uint8_t levelsHz_ = 10;
    uint8_t activeSeats_ = 8;
    uint8_t seq_ = 0;
    uint8_t lastLap_[8] = {0, 0, 0, 0, 0, 0, 0, 0};

    // Decoder state
    uint8_t buf_[6 + MAX_PAYLOAD + 2] = {};
    uint8_t len_ = 0;
    bool decode(uint8_t b, uint8_t& type, uint8_t& seq, uint8_t* payload, uint8_t& plen);
};

#endif // MP_SF_LINK_H
