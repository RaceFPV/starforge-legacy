// The eight-seat firmware, main.cpp and all, on a simulated C5: the radio hops,
// RotorHazard is on USB and a StarForgeOS host on the UART, both at once.
// (The host side of the UART link is tested in StarForgeOS/test/compat.)
#include "sim.h"

#include "config/config.h"
#include "multipilot/c5_hop_radio.h"

static uint16_t hopped = 0;
namespace mp {
bool C5HopRadio::begin() { ready_ = true; return true; }
bool C5HopRadio::setRxGain(uint8_t index) { rxGain_ = index; return true; }
void C5HopRadio::hop(uint16_t mhz) { hopped = mhz; simUs += 105; }
int16_t C5HopRadio::readDbm() const { return (int16_t)(-90 + lround(onAir(hopped) * 50)); }
uint8_t C5HopRadio::toRssi(int16_t dbm) { return (uint8_t)((dbm - C5_RSSI_DBM_FLOOR) * 255 / (C5_RSSI_DBM_CEIL - C5_RSSI_DBM_FLOOR)); }
uint16_t C5HopRadio::toRssi10(int16_t dbm) { return (uint16_t)(toRssi(dbm) * 4); }
}  // namespace mp
void digitalWrite(uint8_t, uint8_t) {}
void analogSetAttenuation(int) {}
uint16_t analogRead(uint8_t) { return 0; }

namespace {
struct Frame { uint8_t type; std::vector<uint8_t> p; };
uint16_t crc(const uint8_t* d, size_t n) {
    uint16_t c = 0xFFFF;
    while (n--) { c ^= (uint16_t)(*d++ << 8); for (int b = 0; b < 8; ++b) c = (uint16_t)(c & 0x8000 ? c << 1 ^ 0x1021 : c << 1); }
    return c;
}
void hostSend(uint8_t type, std::vector<uint8_t> p) {
    std::vector<uint8_t> f = {0xA5, 0x5A, 1, type, 0, (uint8_t)p.size()};
    f.insert(f.end(), p.begin(), p.end());
    const uint16_t c = crc(f.data() + 2, f.size() - 2);
    f.push_back((uint8_t)c); f.push_back((uint8_t)(c >> 8));
    Serial1.in.insert(Serial1.in.end(), f.begin(), f.end());
}
std::vector<Frame> hostRead() {
    std::vector<Frame> frames;
    std::vector<uint8_t>& o = Serial1.out;
    size_t i = 0;
    while (i + 8 <= o.size()) {
        const size_t n = o[i + 5];
        CHECK(o[i] == 0xA5 && o[i + 1] == 0x5A);
        CHECK(crc(&o[i + 2], 4 + n) == (o[i + 6 + n] | o[i + 7 + n] << 8));
        frames.push_back({o[i + 3], {o.begin() + (long)i + 6, o.begin() + (long)(i + 6 + n)}});
        i += 8 + n;
    }
    o.clear();
    return frames;
}
const Frame* find(const std::vector<Frame>& f, uint8_t type) {
    for (const Frame& x : f) if (x.type == type) return &x;
    return nullptr;
}
}  // namespace

int main() {
    simUs = 4294967296LL - 30000000;
    setup();

    // --- no UART host: probing must neither print nor reinstall the driver ----
    runMs(5000);
    CHECK(Serial.out.empty());
    CHECK(Serial1.begins == 1);

    // --- RotorHazard: eight seats on Raceband -------------------------------
    CHECK(ask(0x39)[0] == 8);
    CHECK(ask(0x22)[1] == 36);
    const int raceband[8] = {5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917};
    for (uint8_t i = 0; i < 8; ++i) {
        tell(0x7A, {i});
        CHECK(be16(ask(0x03), 0) == raceband[i]);
        CHECK(be16(ask(0x0D), 6) < 1300);   // every seat near 1 kHz
    }

    // --- StarForgeOS joins --------------------------------------------------
    const int rx = Serial1.rx;
    hostSend(0x01, {});
    runMs(5);
    std::vector<Frame> f = hostRead();
    CHECK(find(f, 0x81) && find(f, 0x81)->p.size() == 9 && find(f, 0x81)->p[4] == 8);
    CHECK(Serial1.rx == rx);
    hostSend(0x04, {2, 140, 90});
    hostSend(0x04, {2, 80, 130});         // exit above enter: refused
    hostSend(0x03, {2, 0x10, 0x00});      // 4096 MHz: refused
    hostSend(0x02, {2, 0x16, 0x44, 0x10, 0x00});   // a table with one bad entry
    runMs(5);
    f = hostRead();
    CHECK(f.size() == 4 && f[0].type == 0x84 && f[1].type == 0x86 && f[2].type == 0x86 && f[3].type == 0x86);
    tell(0x7A, {2});
    CHECK(ask(0x31)[0] == 140 && ask(0x32)[0] == 90 && be16(ask(0x03), 0) == 5732);
    tell(0x7A, {0});
    CHECK(be16(ask(0x03), 0) == 5658);    // the good half was not applied either

    // --- a race across the clock wrap: both hosts see the same passes --------
    const int64_t first = simUs + 2000000;
    for (int s : {0, 2, 7}) {
        Vtx v = {(uint16_t)raceband[s], {}};
        for (int i = 0; i < 10; ++i) v.passes.push_back(first + s * 150000 + i * 5000000LL);
        air.push_back(v);
    }
    std::vector<uint32_t> uart[8];
    std::vector<int64_t> usb;
    tell(0x7A, {7});
    int lap = ask(0x0D)[0];
    hostRead();
    while (simUs < first + 52000000LL) {
        hostSend(0x07, {1, 2, 3, 4});
        // The host repeats its table now and then; a pass in progress survives it.
        hostSend(0x03, {0, 0x16, 0x1A});
        const std::vector<uint8_t> r = ask(0x0D);
        CHECK(sumOk(r, 8));
        if (r[0] != lap) { lap = r[0]; usb.push_back(simUs - be16(r, 1) * 1000LL); }
        runMs(60);
        for (const Frame& x : hostRead()) {
            if (x.type != 0x82) continue;
            CHECK(x.p.size() == 11 && x.p[10] >= 150);
            uart[x.p[0]].push_back((uint32_t)(x.p[2] | x.p[3] << 8 | x.p[4] << 16 | (uint32_t)x.p[5] << 24));
        }
    }
    for (int s = 0; s < 8; ++s) {
        CHECK(uart[s].size() == (s == 0 || s == 2 || s == 7 ? 10u : 0u));
        for (size_t i = 1; i < uart[s].size(); ++i) CHECK(abs((int)(uart[s][i] - uart[s][i - 1]) - 5000000) < 6000);
    }
    CHECK(usb.size() == 10);
    for (size_t i = 0; i < usb.size() && i < uart[7].size(); ++i) {
        CHECK(abs((int)((uint32_t)usb[i] - uart[7][i])) < 6000);   // ask() takes 3 ms
    }

    // --- the host goes away for two minutes: no stale pass on its return -----
    air.clear();
    air.push_back({(uint16_t)raceband[0], {simUs + 8000000}});
    runMs(120000);
    hostRead();
    CHECK(Serial1.begins == 1);
    for (int i = 0; i < 4 && !find(f = hostRead(), 0x81); ++i) { hostSend(0x01, {}); runMs(700); }
    runMs(100);
    for (const Frame& x : hostRead()) CHECK(x.type != 0x82);

    if (!failures) printf("PASS: eight-seat firmware on a simulated C5\n");
    return failures ? 1 : 0;
}
