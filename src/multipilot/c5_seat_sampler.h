// Drives the eight-seat engine from one hopping radio.
//
// The radio sees one frequency at a time, so this visits the enabled seats in
// turn: retune, settle, one reading, next seat. Everything happens in loop(),
// between serial polls, so the protocol handler is never blocked for longer
// than one hop - there is no second task and no sharing to get wrong on a
// single-core chip.
//
// Tuning knobs (config.h): C5_HOP_SETTLE_US is how long a reading is ignored
// after a retune; kSeatsPerTick is how many seats are visited before the loop
// services the serial port again. Measure both on the bench - see
// docs/ROTORHAZARD_8PILOT.md phase 0.
#ifndef MP_C5_SEAT_SAMPLER_H
#define MP_C5_SEAT_SAMPLER_H

#include <stdint.h>

#include <Arduino.h>  // first: defines CONFIG_IDF_TARGET_* used by config.h
#include "config/config.h"

#if SF_SEAT_COUNT > 1 && SF_RECEIVER_C5_NATIVE

#include "filters/burst_filter.h"
#include "filters/kalman.h"
#include "multipilot/c5_hop_radio.h"
#include "multipilot/rh_node.h"

namespace mp {

class C5SeatSampler {
public:
    // Must be called after RhNode::begin().
    bool begin(RhNode* node);

    // Visit up to kSeatsPerTick enabled seats. Call as often as possible.
    void tick();

    // Radio handle (used by the FPVGate UART link for G,<gain>).
    C5HopRadio* radio() { return &radio_; }

    // Per-sweep snapshot for the FPVGate UART scan-record stream.
    uint32_t sweepCount() const { return sweepCount_; }
    uint8_t lastValidMask() const { return lastValidMask_; }
    const uint16_t* lastRssi10() const { return lastRssi10_; }
    const uint32_t* lastSampleUs() const { return lastSampleUs_; }

    // Seats visited per tick: a full sweep is ~1-2 ms of loop time at the
    // 150 us settle, which keeps the host's serial reads timely and gives
    // every seat a reading at about 1 kHz - the rate eight-pilot runs have
    // been shown to work at.
    static constexpr unsigned kSeatsPerTick = 8;

private:
    struct SeatFilter {
        BurstFilter<C5_MP_FILTER_OPEN, C5_MP_FILTER_CLOSE> burst;
        KalmanFilter kalman;
        uint16_t freq = 0;
        bool started = false;

        int16_t ema = 0;
        bool emaStarted = false;

        // recent raw readings, for the median (C5_MP_MEDIAN_N)
        int16_t hist[C5_MP_MEDIAN_N] = {0};
        uint8_t histCount = 0;
        uint8_t histHead = 0;

        // rolling peak, for RotorHazard's ~250 ms window (C5_MP_PEAK_WINDOW)
        int16_t window[C5_MP_PEAK_WINDOW] = {0};
        uint16_t windowIdx = 0;
        uint16_t windowCount = 0;

        void resetHistory() {
            histCount = 0;
            histHead = 0;
        }

        void resetEma() {
            emaStarted = false;
        }

        void resetWindow() {
            windowIdx = 0;
            windowCount = 0;
        }

        int16_t pushAndMedian(int16_t dbm) {
            hist[histHead] = dbm;
            histHead = (uint8_t)((histHead + 1) % C5_MP_MEDIAN_N);
            if (histCount < C5_MP_MEDIAN_N) ++histCount;
            int16_t v[C5_MP_MEDIAN_N];
            uint8_t n = histCount;
            for (uint8_t i = 0; i < n; ++i) v[i] = hist[i];
            for (uint8_t i = 1; i < n; ++i) {      // insertion sort, N is small
                int16_t key = v[i];
                int8_t j = (int8_t)i - 1;
                while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; --j; }
                v[j + 1] = key;
            }
            return n ? v[n / 2] : dbm;
        }

        int16_t pushPeak(int16_t v) {
            window[windowIdx] = v;
            windowIdx = (uint16_t)((windowIdx + 1) % C5_MP_PEAK_WINDOW);
            if (windowCount < C5_MP_PEAK_WINDOW) ++windowCount;
            int16_t top = window[0];
            for (uint16_t i = 1; i < windowCount; ++i) {
                if (window[i] > top) top = window[i];
            }
            return top;
        }
    };

    RhNode* node_ = nullptr;
    C5HopRadio radio_;
    SeatFilter filters_[SeatEngine::kMaxSeats];
    unsigned next_ = 0;

    uint32_t sweepCount_ = 0;
    uint8_t lastValidMask_ = 0;
    uint16_t lastRssi10_[SeatEngine::kMaxSeats] = {};
    uint32_t lastSampleUs_[SeatEngine::kMaxSeats] = {};
};

}  // namespace mp

#endif  // SF_SEAT_COUNT > 1 && SF_RECEIVER_C5_NATIVE
#endif  // MP_C5_SEAT_SAMPLER_H
