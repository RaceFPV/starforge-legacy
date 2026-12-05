// FPVGate C5 link protocol - node-side codec and command parser.
//
// Compatible with Louis Hitchcock's FPVGate host C5Link protocol (wire protocol
// v2 scan mode + v1 single-channel fallback), implemented with written
// permission from Louis Hitchcock for cross-compatibility between RaceFPV
// StarForge and FPVGate hardware/firmware.
//
// Plain C++ with no Arduino/ESP-IDF dependencies so it is unit-tested on host
// (test/unit/test_fpvgate_proto.cpp).

#ifndef MP_FPVGATE_PROTO_H
#define MP_FPVGATE_PROTO_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace fpvgate {

constexpr uint8_t kSync = 0xA5;
constexpr uint8_t kTypeMulti = 'M';
constexpr uint8_t kMaxSlots = 8;
constexpr uint8_t kRecordMax = 7 + 4 * kMaxSlots;  // 39
constexpr uint8_t kWireMax = kRecordMax + 3;       // 42
constexpr uint16_t kFreqMin = 5000;
constexpr uint16_t kFreqMax = 6000;
constexpr uint8_t kGainMax = 89;
// Advertise protocol 2: enables FPVGate's P scan mode and binary 'M' records
// while signalling that C5MK-specific UART OTA (protocol 3) is not supported.
constexpr uint8_t kFirmwareProto = 2;

inline uint8_t crc8(const uint8_t* data, size_t len) {
    uint8_t c = 0;
    for (size_t i = 0; i < len; ++i) {
        c ^= data[i];
        for (int b = 0; b < 8; ++b) {
            c = (c & 0x80u) ? (uint8_t)((c << 1) ^ 0x07u) : (uint8_t)(c << 1);
        }
    }
    return c;
}

inline uint8_t xorChecksum(const char* s, size_t len) {
    uint8_t x = 0;
    for (size_t i = 0; i < len; ++i) x ^= (uint8_t)s[i];
    return x;
}

inline int hexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// Wrap a text payload as "<payload>*<HH>\n". Returns byte count or 0 on overflow.
inline size_t encodeLine(const char* payload, char* out, size_t cap) {
    if (!payload || !out) return 0;
    const size_t n = strlen(payload);
    if (n + 5 > cap) return 0;  // payload + '*' + 2 hex + '\n' + NUL
    memcpy(out, payload, n);
    const uint8_t sum = xorChecksum(payload, n);
    static const char kHex[] = "0123456789ABCDEF";
    out[n] = '*';
    out[n + 1] = kHex[(sum >> 4) & 0x0F];
    out[n + 2] = kHex[sum & 0x0F];
    out[n + 3] = '\n';
    out[n + 4] = '\0';
    return n + 4;
}

// Encode S,<mhz>,<gain>,<state>,<fw>,<version>,<board>*<HH>\n
inline size_t encodeStatus(uint16_t mhz, uint8_t gain, const char* state,
                           const char* version, const char* board,
                           char* out, size_t cap) {
    char body[96];
    const int n = snprintf(body, sizeof(body), "S,%u,%u,%s,%u,%s,%s",
                           (unsigned)mhz, (unsigned)gain,
                           state ? state : "ERR_FREQ",
                           (unsigned)kFirmwareProto,
                           version ? version : "0.0.0",
                           board ? board : "sf-c5");
    if (n <= 0 || (size_t)n >= sizeof(body)) return 0;
    return encodeLine(body, out, cap);
}

// Encode single-channel sample R,<seq>,<rssi10>*<HH>\n (legacy fw-1 fallback).
inline size_t encodeSingleSample(uint8_t seq, uint16_t rssi10,
                                 char* out, size_t cap) {
    if (rssi10 > 1023) rssi10 = 1023;
    char body[32];
    const int n = snprintf(body, sizeof(body), "R,%u,%u",
                           (unsigned)seq, (unsigned)rssi10);
    if (n <= 0 || (size_t)n >= sizeof(body)) return 0;
    return encodeLine(body, out, cap);
}

// Encode binary multi-pilot scan record:
//   0xA5 | len | 'M' | seq | t0(u32 LE) | mask | [val(u16 LE), dt(u16 LE)]*slots | crc8
// validMask marks slots with a fresh reading; a slot in mask but not in validMask
// is encoded with bit 15 set (0x8000, dump failed) so the host skips it cleanly.
inline size_t encodeScanRecord(uint8_t seq, uint32_t t0Us, uint8_t mask,
                               uint8_t validMask,
                               const uint16_t values[kMaxSlots],
                               const uint32_t timesUs[kMaxSlots],
                               uint8_t* out, size_t cap) {
    if (!out || mask == 0) return 0;
    uint8_t slots = 0;
    for (uint8_t i = 0; i < kMaxSlots; ++i) {
        if (mask & (1u << i)) ++slots;
    }
    const uint8_t len = (uint8_t)(7u + 4u * slots);
    if ((size_t)len + 3u > cap) return 0;

    out[0] = kSync;
    out[1] = len;
    out[2] = kTypeMulti;
    out[3] = seq;
    out[4] = (uint8_t)(t0Us & 0xFFu);
    out[5] = (uint8_t)((t0Us >> 8) & 0xFFu);
    out[6] = (uint8_t)((t0Us >> 16) & 0xFFu);
    out[7] = (uint8_t)((t0Us >> 24) & 0xFFu);
    out[8] = mask;

    size_t pos = 9;
    for (uint8_t i = 0; i < kMaxSlots; ++i) {
        if (!(mask & (1u << i))) continue;
        uint16_t val = 0x8000u;
        uint16_t dt = 0;
        if (validMask & (1u << i)) {
            val = values[i] > 1023u ? 1023u : values[i];
            const int32_t diff = (int32_t)(timesUs[i] - t0Us);
            if (diff > 0) dt = diff > 65535 ? 65535u : (uint16_t)diff;
        }
        out[pos++] = (uint8_t)(val & 0xFFu);
        out[pos++] = (uint8_t)((val >> 8) & 0xFFu);
        out[pos++] = (uint8_t)(dt & 0xFFu);
        out[pos++] = (uint8_t)((dt >> 8) & 0xFFu);
    }
    out[pos] = crc8(out + 1, (size_t)len + 1u);
    return pos + 1u;
}

// Map dBm to FPVGate's 10-bit RSSI scale (4..1019, so value / 4 matches 0..255).
inline uint16_t dbmToRssi10(int16_t dbm, int16_t floorDbm, int16_t ceilDbm) {
    if (ceilDbm <= floorDbm) return 4;
    if (dbm <= floorDbm) return 4;
    if (dbm >= ceilDbm) return 1019;
    const int32_t span = ceilDbm - floorDbm;
    int32_t v = ((int32_t)(dbm - floorDbm) * 1020 + span / 2) / span;
    if (v < 4) v = 4;
    if (v > 1019) v = 1019;
    return (uint16_t)v;
}

// Accumulates incoming ASCII lines "<payload>*<HH>\n" while safely ignoring
// binary frames (such as StarForge's 0xA5 0x5A frames) on the same UART.
class LineDecoder {
public:
    static constexpr size_t kMaxLine = 96;

    void reset() {
        pos_ = 0;
        overflow_ = false;
    }

    // Returns true when a checksum-verified line is ready in payload().
    bool feed(uint8_t b) {
        if (b == '\r') return false;
        if (b == '\n') {
            const size_t n = pos_;
            const bool bad = overflow_;
            pos_ = 0;
            overflow_ = false;
            if (bad || n < 4) return false;
            // Expect "<payload>*<HH>" where payload is at least 1 char.
            if (buf_[n - 3] != '*') return false;
            const int hi = hexNibble(buf_[n - 2]);
            const int lo = hexNibble(buf_[n - 1]);
            if (hi < 0 || lo < 0) return false;
            const uint8_t want = (uint8_t)((hi << 4) | lo);
            const size_t plen = n - 3;
            if (xorChecksum(buf_, plen) != want) return false;
            memcpy(payload_, buf_, plen);
            payload_[plen] = '\0';
            return true;
        }
        // Binary bytes cannot appear in ASCII FPVGate commands; reset cleanly so
        // an interleaved binary frame never poisons the next text line.
        if (b < 0x20 || b > 0x7E) {
            pos_ = 0;
            overflow_ = false;
            return false;
        }
        if (pos_ >= kMaxLine) {
            overflow_ = true;
            return false;
        }
        buf_[pos_++] = (char)b;
        return false;
    }

    const char* payload() const { return payload_; }

private:
    char buf_[kMaxLine + 1] = {};
    char payload_[kMaxLine + 1] = {};
    size_t pos_ = 0;
    bool overflow_ = false;
};

enum class CmdType : uint8_t {
    Invalid = 0,
    Query,        // Q
    SetFreq,      // F,<mhz>
    SetGain,      // G,<gain>
    SetScanList,  // P,<f0>,...,<f7>
    Unknown,
};

struct ParsedCmd {
    CmdType type = CmdType::Invalid;
    bool valid = false;
    uint16_t freq = 0;
    uint8_t gain = 0;
    uint16_t slots[kMaxSlots] = {};
    uint8_t mask = 0;
};

inline bool parseNonNegInt(const char* s, size_t len, long* out) {
    if (!s || len == 0 || !out) return false;
    long v = 0;
    for (size_t i = 0; i < len; ++i) {
        if (s[i] < '0' || s[i] > '9') return false;
        v = v * 10 + (s[i] - '0');
        if (v > 1000000L) return false;
    }
    *out = v;
    return true;
}

inline void parseCommand(const char* payload, ParsedCmd* out) {
    if (!out) return;
    *out = ParsedCmd();
    if (!payload || payload[0] == '\0') return;

    if (strcmp(payload, "Q") == 0) {
        out->type = CmdType::Query;
        out->valid = true;
        return;
    }

    if (payload[1] != ',') {
        out->type = CmdType::Unknown;
        return;
    }

    const char* arg = payload + 2;
    if (payload[0] == 'F') {
        out->type = CmdType::SetFreq;
        long v = 0;
        if (parseNonNegInt(arg, strlen(arg), &v) &&
            v >= (long)kFreqMin && v <= (long)kFreqMax) {
            out->freq = (uint16_t)v;
            out->valid = true;
        }
        return;
    }

    if (payload[0] == 'G') {
        out->type = CmdType::SetGain;
        long v = 0;
        if (parseNonNegInt(arg, strlen(arg), &v) &&
            v >= 0 && v <= (long)kGainMax) {
            out->gain = (uint8_t)v;
            out->valid = true;
        }
        return;
    }

    if (payload[0] == 'P') {
        out->type = CmdType::SetScanList;
        uint16_t parsed[kMaxSlots] = {};
        uint8_t mask = 0;
        uint8_t count = 0;
        const char* p = arg;
        while (true) {
            if (count >= kMaxSlots) return;  // too many slots -> invalid
            const char* comma = strchr(p, ',');
            const size_t flen = comma ? (size_t)(comma - p) : strlen(p);
            long v = 0;
            if (!parseNonNegInt(p, flen, &v)) return;
            if (v != 0) {
                if (v < (long)kFreqMin || v > (long)kFreqMax) return;
                parsed[count] = (uint16_t)v;
                mask |= (uint8_t)(1u << count);
            }
            ++count;
            if (!comma) break;
            p = comma + 1;
        }
        memcpy(out->slots, parsed, sizeof(parsed));
        out->mask = mask;
        out->valid = true;
        return;
    }

    out->type = CmdType::Unknown;
}

}  // namespace fpvgate

#endif  // MP_FPVGATE_PROTO_H
