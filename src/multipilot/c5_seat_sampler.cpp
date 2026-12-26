#include <Arduino.h>  // first: defines CONFIG_IDF_TARGET_* used by config.h
#include "multipilot/c5_seat_sampler.h"
#include "multipilot/bench_counters.h"

#if SF_SEAT_COUNT > 1 && SF_RECEIVER_C5_NATIVE
#include <esp_timer.h>
#include <math.h>

namespace mp {

volatile uint32_t g_sampler_passes = 0;
volatile uint32_t g_sampler_samples = 0;
volatile int16_t g_last_raw[kBenchSeats] = {0};
volatile uint16_t g_last_freq[kBenchSeats] = {0};
volatile uint32_t g_last_count[kBenchSeats] = {0};
volatile int16_t g_filtered[kBenchSeats] = {0};

bool C5SeatSampler::begin(RhNode* node) {
    node_ = node;
    if (!radio_.begin()) {
        // Keep the protocol alive: the seats will report the noise floor and
        // the register test still answers, so the host sees a node that is
        // present but deaf instead of a dead port.
        return false;
    }
    return true;
}

void C5SeatSampler::tick() {
    if (node_ == nullptr) return;
    const unsigned seats = node_->seats();
    if (seats == 0) return;

    unsigned sampled = 0;
    unsigned scanned = 0;
    uint8_t validMask = 0;
    while (sampled < kSeatsPerTick && scanned < seats) {
        unsigned seat = next_;
        next_ = (next_ + 1 >= seats) ? 0 : next_ + 1;
        scanned++;

        uint16_t freq = node_->engine().frequency(seat);
#if SF_BENCH_SETTLE_PROBE
        if (seat == 0) {
            static bool alternate = false;
            alternate = !alternate;
            freq = alternate ? (uint16_t)SF_BENCH_PROBE_MHZ
                             : (uint16_t)SF_BENCH_QUIET_MHZ;
        }
#endif
        SeatFilter& filter = filters_[seat];
        // 1111 is "not used" (stored and read back as written, but not tuned).
        if (freq == 0 || freq == 1111) {
            filter.started = false;
            continue;
        }
        if (freq != filter.freq) {
            filter.freq = freq;
            filter.started = false;
            filter.resetHistory();
            filter.resetWindow();
            filter.resetEma();
        }

#if !(SF_BENCH_SKIP & 1)
        radio_.hop(freq);
#endif
        // A retune reprograms the baseband; give the PLL and the RSSI register
        // time to settle before the reading is trusted.
#if C5_HOP_SETTLE_US > 0
        delayMicroseconds(C5_HOP_SETTLE_US);
#endif
#if SF_BENCH_SKIP & 2
        int16_t dbm = -80;
#else
        // Several reads inside the dwell, keeping the strongest: the scalar is
        // only occasionally correct, and a signal is what we must not miss.
        int16_t dbm = radio_.readDbm();
        for (int r = 1; r < C5_MP_READS; ++r) {
            int16_t again = radio_.readDbm();
            if (again > dbm) dbm = again;
        }
        if (seat < (unsigned)kBenchSeats) {
            g_last_raw[seat] = dbm;
            g_last_freq[seat] = freq;
            ++g_last_count[seat];
        }
#endif

        // Reject readings the front end cannot produce (a stale register), then
        // take the median of the last few: one outlier used to drag the filters
        // for tens of passes.
        if (dbm < -110 || dbm > -15) {
            continue;
        }
        int16_t value = filter.pushAndMedian(dbm);

#if C5_MP_EMA_SHIFT > 0
        // Average across passes: the scalar varies between passes, so a median
        // inside one pass cannot help, but an exponential average over tens of
        // passes holds the floor still.
        if (!filter.emaStarted) {
            filter.ema = value;
            filter.emaStarted = true;
        } else {
            filter.ema = (int16_t)(filter.ema + ((value - filter.ema) >> C5_MP_EMA_SHIFT));
        }
        value = filter.ema;
#endif

        if (!filter.started) {
            filter.burst.reset(value);
            filter.kalman = KalmanFilter();
            filter.started = true;
        }
#if SF_BENCH_SKIP & 8
        int16_t filtered = dbm;
#else
        int16_t filtered = filter.burst.push(value);
#endif
        // The Kalman filter works on unsigned values; shift dBm into range.
#if SF_BENCH_SKIP & 8
        int16_t level = filtered;
#else
        float smoothed = filter.kalman.filter((uint16_t)(filtered + 128));
        int16_t level = (int16_t)lroundf(smoothed) - 128;
#endif
        // What RotorHazard is shown: the peak of the last ~250 ms.
        level = filter.pushPeak(level);

        const uint32_t sampleUs = (uint32_t)esp_timer_get_time();
        if (seat < SeatEngine::kMaxSeats) {
            lastRssi10_[seat] = C5HopRadio::toRssi10(level);
            lastSampleUs_[seat] = sampleUs;
            validMask |= (uint8_t)(1u << seat);
        }

#if !(SF_BENCH_SKIP & 4)
        if (seat < (unsigned)kBenchSeats) g_filtered[seat] = level;
        node_->sample(seat, C5HopRadio::toRssi(level), sampleUs);
#endif
        sampled++;
    }

    lastValidMask_ = validMask;
    if (sampled > 0) {
        ++sweepCount_;
    }

    ++g_sampler_passes;
    g_sampler_samples += sampled;

    if (sampled == 0) {
        // No seat is enabled: do not spin the CPU.
        vTaskDelay(1);
    }
}

}  // namespace mp

#endif  // SF_SEAT_COUNT > 1 && SF_RECEIVER_C5_NATIVE
