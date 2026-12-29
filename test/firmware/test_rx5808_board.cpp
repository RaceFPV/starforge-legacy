// The single-seat firmware, main.cpp and all, on a simulated board with an
// RX5808. The module is modelled from its serial bus: it only delivers a level
// for the frequency that was really clocked into it.
#include "sim.h"

#include "config/config.h"

namespace {
// Pins in use (a test may move them through NVS).
uint8_t pinRssi = RSSI_INPUT_PIN, pinData = RX5808_DATA_PIN, pinClk = RX5808_CLK_PIN, pinSel = RX5808_SEL_PIN;
int level[64] = {0};
uint32_t shift = 0;
int bits = 0;
struct Write { uint8_t reg; uint32_t value; int64_t at; };
std::vector<Write> bus;
int tuned = 0;
}  // namespace

void digitalWrite(uint8_t pin, uint8_t value) {
    if (pin == pinSel && value == LOW && level[pin] == HIGH) { shift = 0; bits = 0; }
    if (pin == pinClk && value == HIGH && level[pin] == LOW && level[pinSel] == LOW) {
        shift |= (uint32_t)level[pinData] << bits++;
    }
    if (pin == pinSel && value == HIGH && level[pin] == LOW && bits > 0) {
        CHECK(bits == 25);
        CHECK((shift >> 4 & 1) == 1);   // write flag
        const Write w = {(uint8_t)(shift & 0xF), shift >> 5, simUs};
        bus.push_back(w);
        if (w.reg == 1) tuned = (int)((w.value >> 7) * 32 + (w.value & 0x7F)) * 2 + 479;
    }
    if (pin == pinSel && value == HIGH) bits = 0;
    level[pin] = value;
}
void analogSetAttenuation(int) {}
uint16_t analogRead(uint8_t pin) {
    simUs += 40;
    if (pin != pinRssi) return 0;
    if (!bus.empty() && simUs - bus.back().at < 30000) return 4095;   // garbage while the PLL locks
    return (uint16_t)((40 + onAir((uint16_t)tuned) * 170) * 8);
}

int main() {
    // --- boot: near the clock wrap, custom pins in NVS -----------------------
    simUs = 4294967296LL - 20000000;
    nvs = {{"pin_enabled", 1}, {"pin_rssi_input", 2}, {"pin_rx5808_data", 20}, {"pin_rx5808_clk", 21}, {"pin_rx5808_sel", 22}};
    pinRssi = 2; pinData = 20; pinClk = 21; pinSel = 22;
    for (uint8_t b : std::vector<uint8_t>{'E', 'S', 'P', 0x51}) Serial.in.push_back(b);   // bootloader text
    setup();
    runMs(200);
    CHECK(Serial.out.empty());   // nothing but replies may appear on this port
    CHECK(bus.size() == 3);
    CHECK(bus[0].reg == 0xF && bus[0].value == 0);
    CHECK(bus[1].reg == 0xA && bus[1].value == 0b11010000110111110011);
    CHECK(tuned == RX5808_DEFAULT_MHZ - 1);   // the synthesizer has 2 MHz steps

    // --- identity RotorHazard relies on --------------------------------------
    CHECK((ask(0x22) == std::vector<uint8_t>{0x25, 35, 0x25 + 35}));
    CHECK(ask(0x39)[0] == 1);
    CHECK(text(ask(0x3D)).find("ESP32_" SF_FW_VERSION) != std::string::npos);
    CHECK(be16(ask(0x03), 0) == RX5808_DEFAULT_MHZ);
    CHECK(ask(0x31)[0] == ENTER_RSSI && ask(0x32)[0] == EXIT_RSSI);

    // --- every frequency the server may send reaches the module --------------
    for (int mhz : {5645, 5658, 5732, 5843, 5917, 5945}) {
        tellFreq((uint16_t)mhz);
        CHECK(be16(ask(0x03), 0) == mhz);
        CHECK(mhz - tuned == 0 || mhz - tuned == 1);
    }
    tellFreq(5300);                     // out of reach: refused, and it reads back so
    CHECK(be16(ask(0x03), 0) == 5945);
    tellFreq(5733);
    CHECK(tuned == 5733);
    // Two retunes at once still respect the module's bus gap.
    bus.clear();
    Serial.in.insert(Serial.in.end(), {0x51, 0x16, 0x1A, 0x30});   // 5658
    loop();
    Serial.in.insert(Serial.in.end(), {0x51, 0x16, 0x65, 0x7B});   // 5733
    runMs(200);
    CHECK(bus.size() == 2 && bus[1].at - bus[0].at >= RX5808_BUS_GAP_MS * 1000);

    // --- levels: no sample from the time the PLL was locking -----------------
    runMs(1500);
    std::vector<uint8_t> s = ask(0x0D);
    CHECK(sumOk(s, 8));
    CHECK(s[3] >= 39 && s[3] <= 41);
    CHECK(s[4] <= 41);                  // node peak: the garbage was never seen
    CHECK(be16(s, 6) >= 900 && be16(s, 6) <= 1200);   // 1 kHz

    // --- a race: ten 6 s laps across the clock wrap, a bounce after each -----
    const int64_t first = simUs + 2000000;
    Vtx pilot = {5733, {}};
    for (int i = 0; i < 10; ++i) {
        pilot.passes.push_back(first + i * 6000000LL);
        pilot.passes.push_back(first + i * 6000000LL + 330000);   // multipath: same pass
    }
    air = {pilot};
    int lap = s[0], laps = 0;
    std::vector<int64_t> at;
    while (simUs < first + 62000000LL) {
        s = ask(0x0D);
        CHECK(sumOk(s, 8) && s[3] > 0);
        if (s[0] != lap) {
            CHECK((uint8_t)(s[0] - lap) == 1);
            CHECK(s[5] >= 140 && s[5] <= 212);   // the filter rounds a fast pass off
            lap = s[0]; ++laps;
            at.push_back(simUs / 1000 - be16(s, 1));
        }
        CHECK(sumOk(ask(0x0E), 8));
        runMs(40);
    }
    CHECK(laps == 10);
    for (size_t i = 1; i < at.size(); ++i) CHECK(llabs(at[i] - at[i - 1] - 6000) <= 5);

    // --- a quiet hour: "ms since pass" must not start over ---------------------
    air.clear();
    const int64_t hour = simUs + 80LL * 60 * 1000000;
    for (int last = 0; simUs < hour; runMs(10000)) {
        const int since = be16(ask(0x0D), 1);
        CHECK(since >= last);
        last = since;
    }
    CHECK(be16(ask(0x0D), 1) == 65535);
    CHECK(ask(0x0D)[0] == lap);

    if (!failures) printf("PASS: single-seat firmware on a simulated RX5808 board\n");
    return failures ? 1 : 0;
}
