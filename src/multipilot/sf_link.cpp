#include "multipilot/sf_link.h"

#include <cstring>

#include "config/config.h"
#include "multipilot/rh_node.h"
#include "multipilot/seat_engine.h"

namespace {

constexpr uint8_t MAGIC0 = 0xA5, MAGIC1 = 0x5A;
constexpr uint8_t T_HELLO = 0x01, T_SET_SEATS = 0x02, T_SET_FREQ = 0x03;
constexpr uint8_t T_SET_THRESHOLDS = 0x04, T_ARM = 0x05, T_DISARM = 0x06;
constexpr uint8_t T_TIME_SYNC = 0x07, T_SET_REPORT = 0x08;
constexpr uint8_t T_HELLO_ACK = 0x81, T_PASS = 0x82, T_LEVELS = 0x83;
constexpr uint8_t T_STATUS = 0x84, T_TIME_SYNC_ACK = 0x85, T_NAK = 0x86;

// The two XIAO pairs, in the order they are tried.
struct Pair { uint8_t rx; uint8_t tx; };
constexpr Pair kPairs[2] = {{12, 11},   // FPVGate standard: D7/D6
                            {23, 24}};  // legacy: D4/D5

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

void SfLinkNode::begin(mp::RhNode* node) {
    node_ = node;
    activeSeats_ = SF_SEAT_COUNT;
    probeSinceMs_ = millis();
    listen(0);
    Serial.printf("sf_link: probing GPIO%d/%d, then GPIO%d/%d\n", kPairs[0].rx,
                  kPairs[0].tx, kPairs[1].rx, kPairs[1].tx);
}

void SfLinkNode::listen(uint8_t pair) {
    pair_ = pair;
    adopted_ = false;
    len_ = 0;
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
    while (Serial1.available() > 0) {
        if (decode((uint8_t)Serial1.read(), type, seq, payload, plen)) {
            if (!adopted_) {
                adopted_ = true;
                Serial.printf("sf_link: link on GPIO%d/%d\n", kPairs[pair_].rx,
                              kPairs[pair_].tx);
            }
            lastRxMs_ = ms;
            handle(type, seq, payload, plen);
        }
    }

    if (adopted_ && ms - lastRxMs_ > RX_TIMEOUT_MS) {
        Serial.println("sf_link: host quiet, re-probing");
        listen((uint8_t)(pair_ ^ 1));
    }

    serviceLevels(ms);
    servicePasses(nowUs());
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
                              (uint8_t)SF_SEAT_COUNT, activeSeats_, 0x1C, 0x00, pair_};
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
