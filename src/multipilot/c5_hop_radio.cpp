#include "multipilot/c5_hop_radio.h"

#if SF_RECEIVER_C5_NATIVE
#include <Arduino.h>
#include <esp_event.h>
#include <esp_wifi.h>
#include <string.h>

#include "filters/burst_filter.h"
#include "multipilot/fpvgate_proto.h"

// libphy entry points: not public API, see docs/ESP32_C5.md.
extern "C" {
void phy_check_sigrssi_en(bool enable);
int8_t phy_get_sigrssi(void);
extern uint8_t phy_param[];
void phy_param_track_tot(bool wifi_track, bool ble_track);
// The stages of phy_set_rf_freq_offset(), the synthesizer retune.
void phy_rfpll_set_freq(uint32_t mhz, uint8_t xtalSel, int16_t trim, void* sdm);
void phy_write_rfpll_sdm(void* sdm);
void phy_set_freq_i2c_new(uint32_t mhz);
void phy_restart_cal(void);
void phy_i2c_sdm_en(uint8_t is5g);
void phy_ckgen_5g_cal(uint32_t mhz);
void phy_freq_mem_change_5g_(void* sdm);
}

// Forced RX gain register: bits 24-31 hold the index, bit 23 forces it, bits
// 8-14 report the hardware maximum.
static constexpr uintptr_t kGainReg = 0x600A702C;

namespace mp {

namespace {
// The PHY's own xtal selector byte (phy_chip_set_chan forwards the same byte to
// the PLL setter). Reading it beats hardcoding a board assumption.
constexpr int kParamXtalSel = 49;
constexpr int kParamTrim = 30;   // int16 crystal trim phy_chip_set_chan forwards
constexpr int kParamMhz = 714;   // uint16 slot phy_set_rfpll_freq stores MHz in
constexpr int kParam5g = 42;     // 5G-band flag

uint8_t xtalSelector() { return phy_param[kParamXtalSel]; }

int16_t freqTrim() {
    int16_t trim = 0;
    memcpy(&trim, phy_param + kParamTrim, sizeof trim);
    return trim;
}

void writeGainReg(uint8_t index) {
    volatile uint32_t* gain_reg = reinterpret_cast<volatile uint32_t*>(kGainReg);
    uint32_t gain_value = *gain_reg;
    gain_value &= ~(0xFFu << 24);
    gain_value &= ~(1u << 23);
    gain_value |= (uint32_t(index) << 24);
    gain_value |= (1u << 23);
    *gain_reg = gain_value;
}
}  // namespace

bool C5HopRadio::begin() {
    if (ready_) return true;
#if defined(C5_ANT_SELECT_PIN)
    pinMode(C5_ANT_SELECT_PIN, OUTPUT);
    digitalWrite(C5_ANT_SELECT_PIN, C5_ANT_EXTERNAL ? HIGH : LOW);
#endif

    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&cfg) != ESP_OK) return false;
    if (esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK) return false;
    if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK) return false;
    if (esp_wifi_start() != ESP_OK) return false;
    esp_wifi_set_ps(WIFI_PS_NONE);

    // Park on a 5 GHz channel once so the PHY configures the 5 GHz RF chain
    // and calibration tables; hops afterwards stay inside 5 GHz.
    esp_wifi_set_band_mode(WIFI_BAND_MODE_5G_ONLY);
    esp_wifi_set_channel(149, WIFI_SECOND_CHAN_NONE);
    // Stop periodic PHY tracking: it runs every few seconds and moves the
    // channel back to the driver's parked frequency right under a hop.
    phy_param_track_tot(false, false);

    // Promiscuous keeps the receive chain active without associating; the
    // management-only filter avoids queuing data frames nobody reads.
    wifi_promiscuous_filter_t filt = {};
    filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
    esp_wifi_set_promiscuous_filter(&filt);
    if (esp_wifi_set_promiscuous(true) != ESP_OK) return false;

    phy_check_sigrssi_en(true);
    ready_ = true;

    // Read the hardware gain ceiling from bits 8-14 before locking the index.
    const uint32_t reg = *reinterpret_cast<volatile uint32_t*>(kGainReg);
    const uint8_t hwMax = (uint8_t)((reg >> 8) & 0x7Fu);
    maxRxGain_ = (hwMax > 0 && hwMax <= fpvgate::kGainMax) ? hwMax : fpvgate::kGainMax;

    // Hold the RX gain at a fixed index. Free AGC tracks the strongest signal
    // in the room, so a VTX passing the gate pumps the front end and the level
    // stops being linear - which is what puts full-strength readings on
    // channels far from the carrier. Written once here: rewriting the force
    // while it already holds disturbs the receiver.
    //
    // Measured on a 25 mW VTX at gate distance (8 seats): index 24 keeps the
    // tuned seat at -49 dBm and puts the neighbouring channel back on the noise
    // floor at -64 (15 dB separation), against 11 dB with AGC free. Index 31 is
    // the absolute minimum gain and costs 5 dB of signal for no extra
    // separation.
    rxGain_ = C5_RX_GAIN_INDEX;
    writeGainReg(rxGain_);
    return true;
}

bool C5HopRadio::setRxGain(uint8_t index) {
    if (index > fpvgate::kGainMax) return false;
    const uint8_t regIdx = index > maxRxGain_ ? maxRxGain_ : index;
    if (ready_) {
        const uint32_t reg = *reinterpret_cast<volatile uint32_t*>(kGainReg);
        const bool forced = ((reg >> 23) & 1u) != 0;
        const uint8_t cur = (uint8_t)(reg >> 24);
        if (!forced || cur != regIdx) {
            writeGainReg(regIdx);
        }
    }
    rxGain_ = index;
    return true;
}

void C5HopRadio::hop(uint16_t mhz) {
    if (!ready_) return;
    uint32_t sdm[3] = {0, 0, 0};
    memcpy(phy_param + kParamMhz, &mhz, sizeof mhz);
    phy_rfpll_set_freq(mhz, xtalSelector(), freqTrim(), sdm);
    phy_write_rfpll_sdm(sdm);
    phy_set_freq_i2c_new(mhz);
    phy_restart_cal();
    const bool is5g = phy_param[kParam5g] != 0;
    phy_i2c_sdm_en(is5g);
    if (is5g) phy_ckgen_5g_cal(mhz);
    if (is5g || mhz > 2482) phy_freq_mem_change_5g_(sdm);
}

int16_t C5HopRadio::readDbm() const { return ready_ ? phy_get_sigrssi() : -128; }

uint8_t C5HopRadio::toRssi(int16_t dbm) {
    return dbmToRssi(dbm, C5_RSSI_DBM_FLOOR, C5_RSSI_DBM_CEIL);
}

uint16_t C5HopRadio::toRssi10(int16_t dbm) {
    return fpvgate::dbmToRssi10(dbm, C5_RSSI_DBM_FLOOR, C5_RSSI_DBM_CEIL);
}

}  // namespace mp

#endif  // SF_RECEIVER_C5_NATIVE
