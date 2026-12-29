#pragma once

// Sampler counters, readable over the node link with 0x7D-0x7F in a build with
// -DSF_BENCH=1 (docs/ROTORHAZARD_8PILOT.md). A normal build has neither the
// counters nor the commands.
#ifndef SF_BENCH
#define SF_BENCH 0
#endif

#include <stdint.h>

namespace mp {

constexpr int kBenchSeats = 8;

extern volatile uint32_t g_sampler_passes;
extern volatile uint32_t g_sampler_samples;
// Last unfiltered reading per seat, the frequency it was taken on, and a count.
extern volatile int16_t g_last_raw[kBenchSeats];
extern volatile uint16_t g_last_freq[kBenchSeats];
extern volatile uint32_t g_last_count[kBenchSeats];
// The level after all filters, as the node reports it.
extern volatile int16_t g_filtered[kBenchSeats];

}  // namespace mp
