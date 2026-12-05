#include "multipilot/sf_link.h"

#include <cstring>

#include "config/config.h"
#include "multipilot/c5_seat_sampler.h"
#include "multipilot/rh_node.h"
#include "multipilot/seat_engine.h"

namespace {

constexpr uint8_t MAGIC0 = 0xA5, MAGIC1 = 0x5A;
constexpr uint8_t T_HELLO = 0x01, T_SET_SEATS = 0x02, T_SET_FREQ = 0x03;
constexpr uint8_t T_SET_THRESHOLDS = 0x04, T_ARM = 0x05, T_DISARM = 0x06;
constexpr uint8_t T_TIME_SYNC = 0x07, T_SET_REPORT = 0x08;
constexpr uint8_t T_HELLO_ACK = 0x81, T_PASS = 0x82, T_LEVELS = 0x83;
constexpr uint8_t T_STATUS = 0x84, T_TIME_SYNC_ACK = 0x85, T_NAK = 0x86;

// Link pair IDs reported in HELLO_ACK byte 8 (match StarForgeOS frame.h).
constexpr uint8_t LINK_PAIR_STANDARD = 0;  // XIAO D6/D7 (GPIO11/12)
constexpr uint8_t LINK_PAIR_LEGACY = 1;    // XIAO D4/D5 (GPIO23/24)
constexpr uint8_t LINK_PAIR_OTHER = 2;     // C5-Zero / DevKitC (GPIO4/5)

struct Pair {
    uint8_t rx;
    uint8_t tx;
    uint8_t linkId;
};

#if defined(BOARD_ESP32_C5_XIAO)
constexpr Pair kPairs[2] = {
    {12, 11, LINK_PAIR_STANDARD},  // FPVGate standard: D7/D6
    {23, 24, LINK_PAIR_LEGACY},    // legacy harness:   D4/D5
};
constexpr const char* kBoardName = "sf-xiaoc5";
#elif defined(BOARD_ESP32_C5_ZERO)
constexpr Pair kPairs[2] = {
    {4, 5, LINK_PAIR_OTHER},       // FPVGate c5zero wiring: GPIO4/5
    {12, 11, LINK_PAIR_STANDARD},  // fallback
};
constexpr const char* kBoardName = "sf-c5zero";
#else
constexpr Pair kPairs[2] = {
    {4, 5, LINK_PAIR_OTHER},       // DevKitC-1 / FPVGate default: GPIO4/5
    {12, 11, LINK_PAIR_STANDARD},  // fallback
};
constexpr const char* kBoardName = "sf-c5";
#endif

uint16_t crc16(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

uint32_t nowUs() { return (uint32_t)esp_timer_get_time(); }

}  // namespace

void SfLinkNode::begin(mp::RhNode* node, mp::C5SeatSampler* sampler) {
    node_ = node;
    sampler_ = sampler;
    activeSeats_ = SF_SEAT_COUNT;
    probeSinceMs_ = millis();
    listen(0);
    Serial.printf("sf_link: probing GPIO%d/%d, then GPIO%d/%d\n", kPairs[0].rx,
                  kPairs[0].tx, kPairs[1].rx, kPairs[1].tx);
}

void SfLinkNode::listen(uint8_t pair) {
    pair_ = pair;
    adopted_ = false;
    proto_ = PeerProto::None;
    len_ = 0;
    fpvDecoder_.reset();
    fpvMode_ = FpvMode::NoFreq;
    fpvMask_ = 0;
    fpvSingleFreq_ = 0;
    fpvSeq_ = 0;
    probeSinceMs_ = millis();
    Serial1.end();
    Serial1.begin(921600, SERIAL_8N1, kPairs[pair].rx, kPairs[pair].tx);
}

void SfLinkNode::tick() {
    const uint32_t ms = millis();

    // Adopt the pair that speaks; re-probe if the host goes quiet; keep the
    // adopted pair otherwise.
    if (!adopted_ && ms - probeSinceMs_ >= PROBE_MS) {
        listen((uint8_t)(pair_ ^ 1));
    }

    uint8_t type = 0, seq = 0, plen = 0, payload[MAX_PAYLOAD];
    for (int i = 0; i < 256 && Serial1.available() > 0; ++i) {
        const uint8_t b = (uint8_t)Serial1.read();

        if (decode(b, type, seq, payload, plen)) {
            if (!adopted_) {
                adopted_ = true;
                Serial.printf("sf_link: sflink on GPIO%d/%d\n", kPairs[pair_].rx,
                              kPairs[pair_].tx);
            }
            if (proto_ != PeerProto::SfLink) {
                proto_ = PeerProto::SfLink;
                fpvMode_ = FpvMode::NoFreq;
                fpvMask_ = 0;
                fpvSingleFreq_ = 0;
            }
            lastRxMs_ = ms;
            lastSfRxMs_ = ms;
            fpvDecoder_.reset();  // discard any printable CRC bytes of the binary frame
            handle(type, seq, payload, plen);
            continue;
        }

        if (fpvDecoder_.feed(b)) {
            fpvgate::ParsedCmd cmd;
            fpvgate::parseCommand(fpvDecoder_.payload(), &cmd);
            if (cmd.type == fpvgate::CmdType::Invalid) continue;

            // Ignore a stray Q*51 probe right after StarForgeOS adopted sflink
            // (StarForgeOS alternates HELLO and Q during discovery). Explicit
            // FPVGate commands (P/F/G) or a Q after sflink went quiet still
            // switch cleanly for hot-swapping hosts.
            if (proto_ == PeerProto::SfLink &&
                cmd.type == fpvgate::CmdType::Query &&
                (ms - lastSfRxMs_) < 600) {
                continue;
            }

            if (!adopted_) {
                adopted_ = true;
                Serial.printf("sf_link: fpvgate on GPIO%d/%d\n", kPairs[pair_].rx,
                              kPairs[pair_].tx);
            }
            if (proto_ != PeerProto::FpvGate) {
                proto_ = PeerProto::FpvGate;
                fpvMode_ = FpvMode::NoFreq;
                fpvMask_ = 0;
                fpvSingleFreq_ = 0;
                fpvSeq_ = 0;
#if SF_SEAT_COUNT > 1 && SF_RECEIVER_C5_NATIVE
                if (sampler_) lastFpvSweep_ = sampler_->sweepCount();
#endif
                lastFpvEmitUs_ = nowUs();
            }
            lastRxMs_ = ms;
            handleFpvCommand(cmd, nowUs());
        }
    }

    if (adopted_ && ms - lastRxMs_ > RX_TIMEOUT_MS) {
        Serial.println("sf_link: host quiet, re-probing");
        listen((uint8_t)(pair_ ^ 1));
    }

    if (proto_ == PeerProto::SfLink) {
        serviceLevels(ms);
        servicePasses(nowUs());
    } else if (proto_ == PeerProto::FpvGate) {
        serviceFpvGate(nowUs());
    }
}

bool SfLinkNode::decode(uint8_t b, uint8_t& type, uint8_t& seq, uint8_t* payload,
                        uint8_t& plen) {
    if (len_ >= sizeof(buf_)) len_ = 0;
    buf_[len_++] = b;

    for (;;) {
        if (len_ < 2) return false;
        if (buf_[0] != MAGIC0) { memmove(buf_, buf_ + 1, --len_); continue; }
        if (buf_[1] != MAGIC1) {
            uint8_t drop = (buf_[1] == MAGIC0) ? 1 : 2;
            if (drop >= len_) { len_ = 0; return false; }
            memmove(buf_, buf_ + drop, len_ - drop);
            len_ -= drop;
            continue;
        }
        if (len_ < 6) return false;
        const uint8_t pl = buf_[5];
        if (pl > MAX_PAYLOAD) {
            memmove(buf_, buf_ + 2, len_ - 2);
            len_ -= 2;
            continue;
        }
        const uint8_t need = (uint8_t)(6 + pl + 2);
        if (len_ < need) return false;

        const uint16_t want = (uint16_t)buf_[6 + pl] | ((uint16_t)buf_[7 + pl] << 8);
        if (crc16(buf_ + 2, (size_t)(4 + pl)) != want) {
            memmove(buf_, buf_ + 1, --len_);
            continue;
        }

        type = buf_[3];
        seq = buf_[4];
        plen = pl;
        if (pl) memcpy(payload, buf_ + 6, pl);
        memmove(buf_, buf_ + need, len_ - need);
        len_ -= need;
        return true;
    }
}

void SfLinkNode::send(uint8_t type, const uint8_t* p, uint8_t n) {
    uint8_t f[6 + MAX_PAYLOAD + 2];
    f[0] = MAGIC0; f[1] = MAGIC1; f[2] = PROTO_VER; f[3] = type; f[4] = seq_++; f[5] = n;
    if (n) memcpy(f + 6, p, n);
    const uint16_t crc = crc16(f + 2, (size_t)(4 + n));
    f[6 + n] = (uint8_t)(crc & 0xFF);
    f[7 + n] = (uint8_t)(crc >> 8);
    Serial1.write(f, (size_t)(6 + n + 2));
}

void SfLinkNode::nak(uint8_t code) { send(T_NAK, &code, 1); }

void SfLinkNode::status(uint8_t state, uint8_t code) {
    uint8_t out[2] = {state, code};
    send(T_STATUS, out, 2);
}

void SfLinkNode::handle(uint8_t type, uint8_t seq, const uint8_t* p, uint8_t n) {
    const uint32_t now = nowUs();
    switch (type) {
        case T_HELLO: {
            uint8_t fw[3] = {0, 0, 0};
            const char* v = SF_FW_VERSION;
            sscanf(v, "%hhu.%hhu.%hhu", &fw[0], &fw[1], &fw[2]);
            uint8_t out[9] = {PROTO_VER, fw[0], fw[1], fw[2],
                              (uint8_t)SF_SEAT_COUNT, activeSeats_, 0x1C, 0x00,
                              kPairs[pair_].linkId};
            send(T_HELLO_ACK, out, sizeof(out));
            break;
        }
        case T_SET_SEATS: {
            if (n < 1) { nak(1); return; }
            uint8_t count = p[0];
            if (count < 1) count = 1;
            if (count > SF_SEAT_COUNT) count = SF_SEAT_COUNT;
            activeSeats_ = count;
            for (uint8_t i = 0; i < count && (uint8_t)(1 + i * 2 + 1) < n; ++i) {
                const uint16_t mhz = (uint16_t)((p[1 + i * 2] << 8) | p[2 + i * 2]);
                node_->engine().setFrequency(i, mhz, now);
            }
            status(1, 0);
            break;
        }
        case T_SET_FREQ: {
            if (n < 3 || p[0] >= SF_SEAT_COUNT) { nak(2); return; }
            const uint16_t mhz = (uint16_t)((p[1] << 8) | p[2]);
            if (mhz < 5000 || mhz > 6000) { nak(3); return; }
            node_->engine().setFrequency(p[0], mhz, now);
            status(1, 0);
            break;
        }
        case T_SET_THRESHOLDS: {
            if (n < 3 || p[0] >= SF_SEAT_COUNT) { nak(2); return; }
            node_->engine().setThresholds(p[0], p[1], p[2]);
            status(1, 0);
            break;
        }
        case T_TIME_SYNC: {
            if (n < 4) { nak(1); return; }
            uint8_t out[8];
            memcpy(out, p, 4);                       // echo host_us
            const uint32_t u = nowUs();
            out[4] = (uint8_t)u; out[5] = (uint8_t)(u >> 8);
            out[6] = (uint8_t)(u >> 16); out[7] = (uint8_t)(u >> 24);
            send(T_TIME_SYNC_ACK, out, 8);           // answered immediately
            break;
        }
        case T_SET_REPORT:
            if (n >= 1) levelsHz_ = p[0];
            break;
        case T_ARM:
        case T_DISARM:
            status(type == T_ARM ? 1 : 0, 0);
            break;
        default:
            nak(0x7F);
            break;
    }
    (void)seq;
}

uint8_t SfLinkNode::currentGain() const {
#if SF_SEAT_COUNT > 1 && SF_RECEIVER_C5_NATIVE
    if (sampler_ && sampler_->radio()) return sampler_->radio()->rxGain();
    return C5_RX_GAIN_INDEX;
#else
    // Boards without the C5 front end still compile the FPVGate peer protocol,
    // but there is no gain register to report.
    return 0;
#endif
}

void SfLinkNode::sendFpvStatus(const char* stateOverride) {
    uint16_t mhz = 0;
    const char* st = "ERR_FREQ";
    if (fpvMode_ == FpvMode::Scan && fpvMask_ != 0) {
        mhz = 0;
        st = "SCAN";
    } else if (fpvMode_ == FpvMode::Single && fpvSingleFreq_ != 0) {
        mhz = fpvSingleFreq_;
        st = "OK";
    }
    if (stateOverride) st = stateOverride;

    char line[112];
    const size_t n = fpvgate::encodeStatus(mhz, currentGain(), st, SF_FW_VERSION,
                                           kBoardName, line, sizeof(line));
    if (n > 0) Serial1.write((const uint8_t*)line, n);
}

void SfLinkNode::handleFpvCommand(const fpvgate::ParsedCmd& cmd, uint32_t now) {
    switch (cmd.type) {
        case fpvgate::CmdType::Query:
            sendFpvStatus();
            break;

        case fpvgate::CmdType::SetFreq:
            if (!cmd.valid) {
                sendFpvStatus("ERR_FREQ");
                break;
            }
            fpvMode_ = FpvMode::Single;
            fpvMask_ = 0;
            fpvSingleFreq_ = cmd.freq;
            if (node_ && node_->engine().frequency(0) != cmd.freq) {
                node_->engine().setFrequency(0, cmd.freq, now);
            }
            sendFpvStatus("OK");
            break;

        case fpvgate::CmdType::SetGain: {
            if (!cmd.valid) {
                sendFpvStatus("ERR_GAIN");
                break;
            }
#if SF_SEAT_COUNT > 1 && SF_RECEIVER_C5_NATIVE
            if (sampler_ && sampler_->radio()) {
                if (!sampler_->radio()->setRxGain(cmd.gain)) {
                    sendFpvStatus("ERR_GAIN");
                    break;
                }
            }
#endif
            sendFpvStatus();
            break;
        }

        case fpvgate::CmdType::SetScanList:
            if (!cmd.valid) {
                sendFpvStatus("ERR_FREQ");
                break;
            }
            fpvSingleFreq_ = 0;
            fpvMask_ = cmd.mask;
            fpvSeq_ = 0;
#if SF_SEAT_COUNT > 1 && SF_RECEIVER_C5_NATIVE
            if (sampler_) lastFpvSweep_ = sampler_->sweepCount();
#endif
            lastFpvEmitUs_ = now;
            if (cmd.mask == 0) {
                // FPVGate sends P,0,0,0,0,0,0,0,0 to silence the link during
                // flash writes (pauseForStorage) and waits for S,0,<g>,ERR_FREQ.
                // Keep SeatEngine frequencies intact so concurrent USB
                // RotorHazard is undisturbed.
                fpvMode_ = FpvMode::NoFreq;
                sendFpvStatus("ERR_FREQ");
            } else {
                fpvMode_ = FpvMode::Scan;
                if (node_) {
                    for (uint8_t i = 0; i < SF_SEAT_COUNT && i < fpvgate::kMaxSlots; ++i) {
                        if (node_->engine().frequency(i) != cmd.slots[i]) {
                            node_->engine().setFrequency(i, cmd.slots[i], now);
                        }
                    }
                }
                sendFpvStatus("SCAN");
            }
            break;

        case fpvgate::CmdType::Unknown:
        default:
            sendFpvStatus("ERR_CMD");
            break;
    }
}

void SfLinkNode::serviceFpvGate(uint32_t now) {
#if SF_SEAT_COUNT > 1 && SF_RECEIVER_C5_NATIVE
    if (!adopted_ || !sampler_) return;
    if (fpvMode_ == FpvMode::NoFreq) return;

    const uint32_t sweep = sampler_->sweepCount();
    if (sweep == lastFpvSweep_) return;
    if ((int32_t)(now - lastFpvEmitUs_) < (int32_t)FPV_MIN_PERIOD_US) return;

    const uint8_t validMask = sampler_->lastValidMask();
    const uint16_t* vals = sampler_->lastRssi10();
    const uint32_t* times = sampler_->lastSampleUs();

    if (fpvMode_ == FpvMode::Scan && fpvMask_ != 0) {
        const uint8_t activeValid = (uint8_t)(fpvMask_ & validMask);
        if (activeValid == 0) return;  // wait until at least one active slot has a reading
        uint32_t t0 = now;
        for (uint8_t i = 0; i < fpvgate::kMaxSlots; ++i) {
            if (activeValid & (1u << i)) {
                t0 = times[i];
                break;
            }
        }
        uint8_t rec[fpvgate::kWireMax];
        const size_t n = fpvgate::encodeScanRecord(fpvSeq_, t0, fpvMask_,
                                                   activeValid, vals, times,
                                                   rec, sizeof(rec));
        if (n > 0) {
            Serial1.write(rec, n);
            ++fpvSeq_;
            lastFpvSweep_ = sweep;
            lastFpvEmitUs_ = now;
        }
    } else if (fpvMode_ == FpvMode::Single && fpvSingleFreq_ != 0) {
        if (!(validMask & 0x01u)) return;
        char line[40];
        const size_t n = fpvgate::encodeSingleSample(fpvSeq_, vals[0],
                                                     line, sizeof(line));
        if (n > 0) {
            Serial1.write((const uint8_t*)line, n);
            ++fpvSeq_;
            lastFpvSweep_ = sweep;
            lastFpvEmitUs_ = now;
        }
    }
#else
    (void)now;
#endif
}

void SfLinkNode::serviceLevels(uint32_t nowMs) {
    if (!adopted_ || !levelsHz_ || activeSeats_ == 0) return;
    const uint32_t period = 1000u / levelsHz_;
    if (nowMs - lastLevelsMs_ < period) return;
    lastLevelsMs_ = nowMs;

    const uint32_t now = nowUs();
    uint8_t out[1 + 8 * 2];
    out[0] = activeSeats_;
    uint8_t len = 1;
    for (uint8_t i = 0; i < activeSeats_ && i < 8; ++i) {
        out[len++] = i;
        out[len++] = node_->engine().view(i, now).rssi;
    }
    send(T_LEVELS, out, len);
}

void SfLinkNode::servicePasses(uint32_t now) {
    if (!adopted_) return;
    for (uint8_t i = 0; i < activeSeats_ && i < 8; ++i) {
        const mp::SeatView v = node_->engine().view(i, now);
        if (v.lap == lastLap_[i]) continue;
        lastLap_[i] = v.lap;

        // enter_us is derived from the engine's msSincePass: the pass is timed
        // at the peak plateau, so this is the closing edge, close enough for P1.
        const uint32_t exitUs = now;
        const uint32_t enterUs = exitUs - (uint32_t)v.msSincePass * 1000u;
        uint8_t out[11];
        out[0] = i;
        out[1] = 0;
        out[2] = (uint8_t)enterUs; out[3] = (uint8_t)(enterUs >> 8);
        out[4] = (uint8_t)(enterUs >> 16); out[5] = (uint8_t)(enterUs >> 24);
        out[6] = (uint8_t)exitUs; out[7] = (uint8_t)(exitUs >> 8);
        out[8] = (uint8_t)(exitUs >> 16); out[9] = (uint8_t)(exitUs >> 24);
        out[10] = v.peak;
        send(T_PASS, out, sizeof(out));
    }
}
