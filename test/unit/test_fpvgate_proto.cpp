#include <cassert>
#include <cstdio>
#include <cstring>

#include "filters/burst_filter.h"
#include "multipilot/fpvgate_proto.h"

namespace {

void feedStr(fpvgate::LineDecoder& dec, const char* s, bool expectHit,
             const char* expectPayload = nullptr) {
    bool hit = false;
    for (size_t i = 0; s[i] != '\0'; ++i) {
        if (dec.feed((uint8_t)s[i])) {
            assert(!hit);
            hit = true;
            if (expectPayload) {
                assert(strcmp(dec.payload(), expectPayload) == 0);
            }
        }
    }
    assert(hit == expectHit);
}

void testEncodeLineAndQuery() {
    char out[64];
    size_t n = fpvgate::encodeLine("Q", out, sizeof(out));
    assert(n == 5);
    assert(strcmp(out, "Q*51\n") == 0);

    n = fpvgate::encodeStatus(0, 24, "SCAN", "2.2.1", "sf-xiaoc5", out, sizeof(out));
    assert(n > 0);
    fpvgate::LineDecoder dec;
    feedStr(dec, out, true, "S,0,24,SCAN,2,2.2.1,sf-xiaoc5");

    n = fpvgate::encodeSingleSample(7, 650, out, sizeof(out));
    assert(n > 0);
    feedStr(dec, out, true, "R,7,650");
}

void testLineDecoderNoiseAndBinary() {
    fpvgate::LineDecoder dec;
    // StarForge binary HELLO frame whose trailing CRC byte happens to be
    // non-printable (0x01) leaves the decoder clean; if the trailing CRC byte
    // is printable (0x34), the caller resets on valid binary decode OR the next
    // newline flushes it cleanly.
    const uint8_t sflinkCleanTail[] = {0xA5, 0x5A, 0x01, 0x01, 0x00, 0x00, 0x12, 0xFF};
    for (uint8_t b : sflinkCleanTail) {
        assert(!dec.feed(b));
    }
    feedStr(dec, "Q*51\r\n", true, "Q");

    // Trailing printable garbage before a command: first line dropped, next
    // command recovers cleanly without wedging the decoder.
    const uint8_t sflinkAsciiTail[] = {0xA5, 0x5A, 0x01, 0x01, 0x00, 0x00, 0x12, 0x34};
    for (uint8_t b : sflinkAsciiTail) {
        assert(!dec.feed(b));
    }
    feedStr(dec, "Q*51\n", false);
    feedStr(dec, "Q*51\n", true, "Q");

    // Reset after binary frame decode lets the very next command succeed.
    for (uint8_t b : sflinkAsciiTail) {
        assert(!dec.feed(b));
    }
    dec.reset();
    feedStr(dec, "Q*51\n", true, "Q");

    // Lowercase hex accepted.
    char line[64];
    fpvgate::encodeLine("G,30", line, sizeof(line));
    for (size_t i = 0; line[i]; ++i) {
        if (line[i] >= 'A' && line[i] <= 'F' && i > 4) line[i] = (char)(line[i] - 'A' + 'a');
    }
    feedStr(dec, line, true, "G,30");
    // Bad checksum rejected.
    feedStr(dec, "Q*52\n", false);
    // Missing checksum rejected.
    feedStr(dec, "Q\n", false);
}

void testParseCommands() {
    fpvgate::ParsedCmd cmd;

    fpvgate::parseCommand("Q", &cmd);
    assert(cmd.type == fpvgate::CmdType::Query && cmd.valid);

    fpvgate::parseCommand("F,5800", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetFreq && cmd.valid && cmd.freq == 5800);

    fpvgate::parseCommand("F,5362", &cmd);  // LowRace allowed
    assert(cmd.type == fpvgate::CmdType::SetFreq && cmd.valid && cmd.freq == 5362);

    fpvgate::parseCommand("F,4999", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetFreq && !cmd.valid);

    fpvgate::parseCommand("G,30", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetGain && cmd.valid && cmd.gain == 30);

    fpvgate::parseCommand("G,89", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetGain && cmd.valid && cmd.gain == 89);

    fpvgate::parseCommand("G,90", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetGain && !cmd.valid);

    // Full 8-pilot Raceband list.
    fpvgate::parseCommand("P,5658,5695,5732,5769,5806,5843,5880,5917", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetScanList && cmd.valid);
    assert(cmd.mask == 0xFF);
    assert(cmd.slots[0] == 5658 && cmd.slots[7] == 5917);

    // Sparse list (slots 0, 2, 5 enabled; shared frequencies allowed).
    fpvgate::parseCommand("P,5800,0,5800,0,0,5740,0,0", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetScanList && cmd.valid);
    assert(cmd.mask == ((1u << 0) | (1u << 2) | (1u << 5)));
    assert(cmd.slots[0] == 5800 && cmd.slots[1] == 0 && cmd.slots[2] == 5800 && cmd.slots[5] == 5740);

    // Storage-pause all-zero list: valid with mask == 0!
    fpvgate::parseCommand("P,0,0,0,0,0,0,0,0", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetScanList && cmd.valid && cmd.mask == 0);

    // All-or-nothing rejection when one entry is out of range.
    fpvgate::parseCommand("P,5658,9999,5732,0,0,0,0,0", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetScanList && !cmd.valid);

    // Too many slots rejected.
    fpvgate::parseCommand("P,5658,5695,5732,5769,5806,5843,5880,5917,5800", &cmd);
    assert(cmd.type == fpvgate::CmdType::SetScanList && !cmd.valid);
}

void testEncodeScanRecord() {
    uint16_t vals[8] = {460, 0, 650, 0, 0, 500, 0, 0};
    uint32_t times[8] = {1000000, 0, 1000250, 0, 0, 1000600, 0, 0};
    const uint8_t mask = (1u << 0) | (1u << 2) | (1u << 5);
    const uint8_t valid = (1u << 0) | (1u << 2);  // slot 5 marked failed -> 0x8000

    uint8_t wire[fpvgate::kWireMax];
    size_t n = fpvgate::encodeScanRecord(42, 1000000, mask, valid, vals, times,
                                         wire, sizeof(wire));
    // 3 slots -> len = 7 + 12 = 19, wire = 22 bytes.
    assert(n == 22);
    assert(wire[0] == 0xA5);
    assert(wire[1] == 19);
    assert(wire[2] == 'M');
    assert(wire[3] == 42);
    uint32_t t0 = (uint32_t)wire[4] | ((uint32_t)wire[5] << 8) |
                  ((uint32_t)wire[6] << 16) | ((uint32_t)wire[7] << 24);
    assert(t0 == 1000000);
    assert(wire[8] == mask);

    // Slot 0: val=460, dt=0
    uint16_t v0 = (uint16_t)(wire[9] | (wire[10] << 8));
    uint16_t dt0 = (uint16_t)(wire[11] | (wire[12] << 8));
    assert(v0 == 460 && dt0 == 0);

    // Slot 2: val=650, dt=250
    uint16_t v2 = (uint16_t)(wire[13] | (wire[14] << 8));
    uint16_t dt2 = (uint16_t)(wire[15] | (wire[16] << 8));
    assert(v2 == 650 && dt2 == 250);

    // Slot 5: failed -> 0x8000, dt=0
    uint16_t v5 = (uint16_t)(wire[17] | (wire[18] << 8));
    uint16_t dt5 = (uint16_t)(wire[19] | (wire[20] << 8));
    assert(v5 == 0x8000 && dt5 == 0);

    // CRC-8 covers [len, payload...] (wire[1..20]).
    assert(wire[21] == fpvgate::crc8(wire + 1, 20));
}

void testDbmToRssi10Alignment() {
    // 10-bit mapping / 4 must stay aligned with 8-bit dbmToRssi across range.
    for (int16_t dbm = -100; dbm <= -20; ++dbm) {
        uint8_t r8 = dbmToRssi(dbm, -100, -20);
        uint16_t r10 = fpvgate::dbmToRssi10(dbm, -100, -20);
        assert(r10 >= 4 && r10 <= 1019);
        int diff = (int)(r10 / 4) - (int)r8;
        if (diff < 0) diff = -diff;
        assert(diff <= 2);
    }
}

}  // namespace

int main() {
    testEncodeLineAndQuery();
    testLineDecoderNoiseAndBinary();
    testParseCommands();
    testEncodeScanRecord();
    testDbmToRssi10Alignment();
    printf("fpvgate_proto: all checks passed\n");
    return 0;
}
