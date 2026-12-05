// Host-test stand-in for the bench counters that c5_seat_sampler.cpp defines
// on the ESP32. rh_node.cpp references them for the bench read commands
// (0x7D-0x7F), so the host link needs a definition even though no test
// exercises those commands.
#include "multipilot/bench_counters.h"

namespace mp {

volatile uint32_t g_sampler_passes = 0;
volatile uint32_t g_sampler_samples = 0;
volatile int16_t g_last_raw[kBenchSeats] = {0};
volatile uint16_t g_last_freq[kBenchSeats] = {0};
volatile uint32_t g_last_count[kBenchSeats] = {0};
volatile int16_t g_filtered[kBenchSeats] = {0};

}  // namespace mp
