// Drives the seat engine from one hopping radio.
//
// The radio sees one frequency at a time, so this visits the enabled seats in
// turn: retune, settle, one reading, next seat. Everything happens in loop(),
// between serial polls, so the protocol handler is never blocked for longer
// than one hop - there is no second task and no sharing to get wrong on a
// single-core chip.
//
// Settings and the measurements behind them: config.h and
// docs/ROTORHAZARD_8PILOT.md.
#ifndef MP_C5_SEAT_SAMPLER_H
#define MP_C5_SEAT_SAMPLER_H

#include <stdint.h>

#include "config/config.h"

#if SF_RECEIVER_C5_NATIVE

#include "filters/burst_filter.h"
#include "filters/kalman.h"
#include "multipilot/c5_hop_radio.h"
#include "multipilot/rh_node.h"

namespace mp {

class C5SeatSampler {
public:
    // Must be called after RhNode::begin().
    bool begin(RhNode* node);

    // One sweep: every enabled seat once. Call as often as possible.
    void tick();

    // Radio handle (used by the FPVGate UART link for G,<gain>).
    C5HopRadio* radio() { return &radio_; }

    // Per-sweep snapshot for the FPVGate UART scan-record stream.
    uint32_t sweepCount() const { return sweepCount_; }
    uint8_t lastValidMask() const { return lastValidMask_; }
    const uint16_t* lastRssi10() const { return lastRssi10_; }
    const uint32_t* lastSampleUs() const { return lastSampleUs_; }

private:
    struct SeatFilter {
        uint16_t freq = 0;
        bool started = false;
        int16_t hist[C5_MP_MEDIAN_N] = {0};
        uint8_t histCount = 0;
        uint8_t histHead = 0;
        BurstFilter<C5_MP_FILTER_OPEN, C5_MP_FILTER_CLOSE> burst;
        KalmanFilter kalman{C5_KALMAN_PROCESS, C5_KALMAN_MEASURE};

        void restart(uint16_t mhz) {
            freq = mhz;
            started = false;
            histCount = 0;
            histHead = 0;
        }
        int16_t median(int16_t dbm);
        int16_t push(int16_t dbm);  // all three stages
    };

    RhNode* node_ = nullptr;
    C5HopRadio radio_;
    SeatFilter filters_[SeatEngine::kMaxSeats];

    uint32_t sweepCount_ = 0;
    uint8_t lastValidMask_ = 0;
    uint16_t lastRssi10_[SeatEngine::kMaxSeats] = {};
    uint32_t lastSampleUs_[SeatEngine::kMaxSeats] = {};
};

}  // namespace mp

#endif  // SF_RECEIVER_C5_NATIVE
#endif  // MP_C5_SEAT_SAMPLER_H
