#include "multipilot/c5_seat_sampler.h"

#if SF_RECEIVER_C5_NATIVE
#include <Arduino.h>
#include <esp_timer.h>
#include <math.h>

#include "multipilot/bench_counters.h"

namespace mp {

#if SF_BENCH
volatile uint32_t g_sampler_passes = 0;
volatile uint32_t g_sampler_samples = 0;
volatile int16_t g_last_raw[kBenchSeats] = {0};
volatile uint16_t g_last_freq[kBenchSeats] = {0};
volatile uint32_t g_last_count[kBenchSeats] = {0};
volatile int16_t g_filtered[kBenchSeats] = {0};
#endif

int16_t C5SeatSampler::SeatFilter::median(int16_t dbm) {
    hist[histHead] = dbm;
    histHead = (uint8_t)((histHead + 1) % C5_MP_MEDIAN_N);
    if (histCount < C5_MP_MEDIAN_N) ++histCount;

    int16_t v[C5_MP_MEDIAN_N];
    for (uint8_t i = 0; i < histCount; ++i) {  // insertion sort, N is small
        const int16_t key = hist[i];
        int8_t j = (int8_t)i - 1;
        while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; --j; }
        v[j + 1] = key;
    }
    return v[histCount / 2];
}

int16_t C5SeatSampler::SeatFilter::push(int16_t dbm) {
    const int16_t value = median(dbm);
    if (!started) {
        burst.reset(value);
        kalman.reset();
        started = true;
    }
    return (int16_t)lroundf(kalman.filter(burst.push(value)));
}

bool C5SeatSampler::begin(RhNode* node) {
    node_ = node;
    // On failure the protocol stays alive with every seat at the noise floor, so
    // the host sees a node that is present but deaf instead of a dead port.
    return radio_.begin();
}

void C5SeatSampler::tick() {
    if (node_ == nullptr) return;

    uint8_t validMask = 0;
    for (unsigned seat = 0; seat < node_->seats(); ++seat) {
        SeatFilter& filter = filters_[seat];
        if (!node_->engine().enabled(seat)) {
            filter.restart(0);
            continue;
        }
        const uint16_t freq = node_->engine().frequency(seat);
        if (freq != filter.freq) filter.restart(freq);

        radio_.hop(freq);
        delayMicroseconds(C5_HOP_SETTLE_US);
        const int16_t dbm = radio_.readDbm();
#if SF_BENCH
        g_last_raw[seat] = dbm;
        g_last_freq[seat] = freq;
        g_last_count[seat] = g_last_count[seat] + 1;
#endif
        // Outside what the front end can produce: a stale register.
        if (dbm < -110 || dbm > -15) continue;

        const int16_t level = filter.push(dbm);
        const uint32_t sampleUs = (uint32_t)esp_timer_get_time();
        lastRssi10_[seat] = C5HopRadio::toRssi10(level);
        lastSampleUs_[seat] = sampleUs;
        validMask |= (uint8_t)(1u << seat);
        node_->sample(seat, C5HopRadio::toRssi(level), sampleUs);
#if SF_BENCH
        g_filtered[seat] = level;
        g_sampler_samples = g_sampler_samples + 1;
#endif
    }
#if SF_BENCH
    g_sampler_passes = g_sampler_passes + 1;
#endif

    lastValidMask_ = validMask;
    if (validMask != 0) {
        ++sweepCount_;
    } else {
        vTaskDelay(1);  // no seat enabled: do not spin the CPU
    }
}

}  // namespace mp

#endif  // SF_RECEIVER_C5_NATIVE
