// StarForge / FPVGate UART link - node side.
//
// A second transport for the same engine. USB still speaks the RotorHazard node
// protocol, and nothing here may ever write to it; UART1 auto-detects and speaks either:
//   - StarForge binary link (sflink, 0xA5 0x5A + CRC-16) for StarForgeOS hosts
//   - FPVGate C5 link (Q/F/G/P text commands + 0xA5 'M' binary scan records)
//     for FPVGate hosts (compatible with Louis Hitchcock's FPVGate C5Link
//     protocol, implemented with permission)
//
// Wiring is adopted at runtime: on XIAO C5, FPVGate standardised D6/D7
// (GPIO11/12) while earlier harnesses use D4/D5 (GPIO23/24); on Waveshare
// C5-Zero / DevKitC, GPIO4/5 is tried first. Both pairs are probed and the
// pair that delivers a valid frame in either protocol is kept.

#ifndef MP_SF_LINK_H
#define MP_SF_LINK_H

#include <stdint.h>

#include "multipilot/fpvgate_proto.h"

namespace mp {
class RhNode;
class C5SeatSampler;
}

class SfLinkNode {
public:
    void begin(mp::RhNode* node, mp::C5SeatSampler* sampler);

    // Call from loop(), as often as possible.
    void tick();

private:
    enum class PeerProto : uint8_t {
        None = 0,
        SfLink = 1,
        FpvGate = 2,
    };

    enum class FpvMode : uint8_t {
        NoFreq = 0,
        Single = 1,
        Scan = 2,
    };

    static constexpr uint8_t PROTO_VER = 0x01;
    // Slightly off 1000 ms so pair probing cannot phase-lock with a 1 Hz host
    // heartbeat (e.g. FPVGate's Q*51 query).
    static constexpr uint32_t PROBE_MS = 1150;
    // A connected host sends a heartbeat every 1-2 s (FPVGate Q or StarForgeOS
    // HELLO), so this only fires when the host is genuinely gone.
    static constexpr uint32_t RX_TIMEOUT_MS = 15000;
    static constexpr uint32_t FPV_MIN_PERIOD_US = 1000;  // 1 kHz scan record cap
    static constexpr uint8_t MAX_PAYLOAD = 48;

    void listen(uint8_t pair);
    void adopt(PeerProto proto);
    bool adopted() const { return proto_ != PeerProto::None; }
    void setSeat(uint8_t seat, uint16_t mhz, uint32_t now);
    void handle(uint8_t type, uint8_t seq, const uint8_t* p, uint8_t n);
    void send(uint8_t type, const uint8_t* p, uint8_t n);
    void nak(uint8_t code);
    void status(uint8_t state, uint8_t code);
    void serviceLevels(uint32_t nowMs);
    void servicePasses(uint32_t nowUs);

    // FPVGate protocol handlers.
    void handleFpvCommand(const fpvgate::ParsedCmd& cmd, uint32_t nowUs);
    void sendFpvStatus(const char* stateOverride = nullptr);
    void serviceFpvGate(uint32_t nowUs);

    mp::RhNode* node_ = nullptr;
    mp::C5SeatSampler* sampler_ = nullptr;
    uint8_t pair_ = 0;
    bool open_ = false;
    PeerProto proto_ = PeerProto::None;
    uint32_t probeSinceMs_ = 0;
    uint32_t lastRxMs_ = 0;
    uint32_t lastSfRxMs_ = 0;
    uint32_t lastLevelsMs_ = 0;
    uint8_t levelsHz_ = 10;
    uint8_t activeSeats_ = 8;
    uint8_t seq_ = 0;
    uint8_t lastLap_[8] = {0, 0, 0, 0, 0, 0, 0, 0};

    // sflink binary decoder state
    uint8_t buf_[6 + MAX_PAYLOAD + 2] = {};
    uint8_t len_ = 0;
    bool decode(uint8_t b, uint8_t& type, uint8_t& seq, uint8_t* payload, uint8_t& plen);

    // FPVGate protocol state
    fpvgate::LineDecoder fpvDecoder_;
    FpvMode fpvMode_ = FpvMode::NoFreq;
    uint8_t fpvMask_ = 0;
    uint16_t fpvSingleFreq_ = 0;
    uint8_t fpvSeq_ = 0;
    uint32_t lastFpvSweep_ = 0;
    uint32_t lastFpvEmitUs_ = 0;
};

#endif  // MP_SF_LINK_H
