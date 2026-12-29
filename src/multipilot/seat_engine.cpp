#include "multipilot/seat_engine.h"

namespace mp {

namespace {
constexpr uint32_t kPassOldUs = 65535000u;  // the most a u16 of ms can say

bool isOff(uint16_t mhz) { return mhz == 0 || mhz == 1111; }
uint8_t clampLevel(int level) {
    if (level < 1) return 1;
    if (level > 254) return 254;
    return (uint8_t)level;
}
}  // namespace

void SeatEngine::begin(unsigned seatCount, uint8_t defaultEnter, uint8_t defaultExit) {
    count_ = seatCount == 0 ? 1 : (seatCount > kMaxSeats ? kMaxSeats : seatCount);
    programmed_ = 0;
    for (unsigned i = 0; i < kMaxSeats; ++i) {
        seats_[i] = Seat();
        seats_[i].enter = defaultEnter;
        seats_[i].exit = defaultExit;
    }
}

void SeatEngine::setFrequency(unsigned seat, uint16_t mhz, uint32_t nowUs) {
    if (seat >= count_) return;
    Seat& s = seats_[seat];
    // The written value is kept exactly: 1111 means "not used" and RotorHazard
    // reads it back to confirm the write, like any other frequency.
    s.frequency = mhz;
    if (!isOff(mhz)) programmed_++;
    resetDetection(s, nowUs);
}

void SeatEngine::setThresholds(unsigned seat, uint8_t enter, uint8_t exit) {
    if (seat >= count_) return;
    seats_[seat].enter = enter;
    seats_[seat].exit = exit;
}

void SeatEngine::forceEndCrossing(unsigned seat) {
    if (seat >= count_) return;
    Seat& s = seats_[seat];
    s.crossing = false;
    s.ending = false;
    s.provisional = false;
}

uint16_t SeatEngine::frequency(unsigned seat) const {
    return seat < count_ ? seats_[seat].frequency : 0;
}

bool SeatEngine::enabled(unsigned seat) const {
    return seat < count_ && !isOff(seats_[seat].frequency);
}

uint8_t SeatEngine::enter(unsigned seat) const {
    return seat < count_ ? seats_[seat].enter : 0;
}

uint8_t SeatEngine::exit(unsigned seat) const {
    return seat < count_ ? seats_[seat].exit : 0;
}

void SeatEngine::resetDetection(Seat& s, uint32_t nowUs) {
    s.crossing = false;
    s.ending = false;
    // Node peak/nadir are "since the frequency was set" (doc): a retune starts
    // them over from the same values a fresh seat has.
    s.rssi = 1;
    s.peak = 1;
    s.nadir = 254;
    s.peakFirstUs = s.peakLastUs = s.passUs = 0;
    s.havePass = s.passOld = false;
    s.quiet = false;
    s.quietSinceUs = 0;
    s.floorLastUs = 0;
    s.provisional = false;
    s.provisionalUntilUs = 0;
    s.settling = true;
    s.settleUntilUs = nowUs + kFrequencySettleUs;
    s.passPeak = 1;
    s.passNadir = 254;
    for (unsigned b = 0; b < kShowBuckets; ++b) {
        s.bucketUsed[b] = false;
        s.bucketMax[b] = 0;
        s.bucketId[b] = 0;
    }
    s.pendingPeak = ExtremumRec();
    s.pendingNadir = ExtremumRec();
}

void SeatEngine::showLevel(Seat& s, uint8_t level, uint32_t nowUs) {
    uint32_t id = nowUs / kShowBucketUs;
    unsigned slot = id % kShowBuckets;
    if (!s.bucketUsed[slot] || s.bucketId[slot] != id) {
        s.bucketUsed[slot] = true;
        s.bucketId[slot] = id;
        s.bucketMax[slot] = level;
    } else if (level > s.bucketMax[slot]) {
        s.bucketMax[slot] = level;
    }
}

uint8_t SeatEngine::shownLevel(const Seat& s, uint32_t nowUs) const {
    uint32_t newest = nowUs / kShowBucketUs;
    uint8_t best = 1;
    for (unsigned b = 0; b < kShowBuckets; ++b) {
        if (!s.bucketUsed[b]) continue;
        // Only buckets inside the last 250 ms count.
        uint32_t id = s.bucketId[b];
        if ((newest - id) > kShowBuckets) continue;
        if (s.bucketMax[b] > best) best = s.bucketMax[b];
    }
    return best;
}

void SeatEngine::recordExtrema(Seat& s, uint8_t level, uint32_t nowUs) {
    // Node peak/nadir since reset.
    if (level > s.peak) s.peak = level;
    if (level < s.nadir) s.nadir = level;

    // Extremums pending since the host's last read: track max and min, and the
    // span each was held.
    if (!s.pendingPeak.used || level > s.pendingPeak.rssi) {
        s.pendingPeak.used = true;
        s.pendingPeak.rssi = level;
        s.pendingPeak.firstUs = nowUs;
        s.pendingPeak.lastUs = nowUs;
    } else if (level == s.pendingPeak.rssi) {
        s.pendingPeak.lastUs = nowUs;
    }
    if (!s.pendingNadir.used || level < s.pendingNadir.rssi) {
        s.pendingNadir.used = true;
        s.pendingNadir.rssi = level;
        s.pendingNadir.firstUs = nowUs;
        s.pendingNadir.lastUs = nowUs;
    } else if (level == s.pendingNadir.rssi) {
        s.pendingNadir.lastUs = nowUs;
    }
    if (!s.crossing && !isOff(s.frequency)) {
        // Pass nadir: the lowest level since the last pass ended.
        if (level < s.passNadir) s.passNadir = level;
    }
}

void SeatEngine::sample(unsigned seat, uint8_t level, uint32_t nowUs) {
    if (seat >= count_) return;
    Seat& s = seats_[seat];
    if (isOff(s.frequency)) return;

    if (s.haveSample) {
        uint32_t delta = nowUs - s.lastSampleUs;
        s.loopUs = delta > 65535 ? 65535 : (uint16_t)delta;
    }
    s.haveSample = true;
    s.lastSampleUs = nowUs;

    // The radio is not settled yet: keep the bookkeeping, decide nothing.
    if (s.settling) {
        if ((int32_t)(nowUs - s.settleUntilUs) < 0) return;
        s.settling = false;
    }
    if (s.havePass && nowUs - s.passUs >= kPassOldUs) s.passOld = true;

    level = clampLevel(level);

    // Floor tracking: a pass that crosses EnterAt within Reject::riseUs of
    // leaving the floor, after at least Reject::quietUs at the floor, is a
    // suspect VTX switch-on. It is still detected and timed normally, but if
    // the level collapses before Reject::holdUs it is dropped as a lap.
    bool atFloor = level <= (uint16_t)s.nadir + reject_.margin;
    if (atFloor) {
        if (!s.quiet) {
            s.quiet = true;
            s.quietSinceUs = nowUs;
        }
        s.floorLastUs = nowUs;
    } else {
        s.quiet = false;
    }

    if (s.provisional) {
        if (atFloor) {
            // Collapsed inside the window: a VTX switched on, not a pass.
            s.provisional = false;
            s.crossing = false;
            s.ending = false;
            s.passPeak = 1;
            s.passNadir = 254;
            return;
        }
        if ((int32_t)(nowUs - s.provisionalUntilUs) >= 0) {
            // It lasted: a real signal after all.
            s.provisional = false;
        }
    }

    showLevel(s, level, nowUs);
    s.rssi = level;
    recordExtrema(s, level, nowUs);
    detect(s, level, nowUs);
}

void SeatEngine::detect(Seat& s, uint8_t level, uint32_t nowUs) {
    if (!s.crossing) {
        if (level >= s.enter) {
            s.crossing = true;
            s.ending = false;
            s.passPeak = level;
            s.passNadir = 254;
            s.peakFirstUs = nowUs;
            s.peakLastUs = nowUs;
            bool fastRise = (nowUs - s.floorLastUs) <= reject_.riseUs;
            bool longQuiet = s.floorLastUs != 0 &&
                             (s.floorLastUs - s.quietSinceUs) >= reject_.quietUs;
            s.provisional = fastRise && longQuiet;
            s.provisionalUntilUs = nowUs + reject_.holdUs;
        }
        return;
    }

    // Track the peak plateau: a new highest sample starts a new plateau, and
    // samples within one count of the peak extend it.
    if (level > s.passPeak) {
        s.passPeak = level;
        s.peakFirstUs = nowUs;
        s.peakLastUs = nowUs;
    } else if (level + 1 >= s.passPeak) {
        s.peakLastUs = nowUs;
    }

    if (level <= s.exit) {
        if (!s.ending) {
            s.ending = true;
            s.endingUs = nowUs;
        } else if ((nowUs - s.endingUs) >= detect_.mergeUs) {
            endPass(s);
        }
    } else {
        // Back over the exit threshold: the same pass, multipath dip over.
        s.ending = false;
    }
}

void SeatEngine::endPass(Seat& s) {
    if (s.provisional) {
        // A VTX blink that crossed EnterAt and fell back inside Reject::holdUs.
        s.provisional = false;
        s.crossing = false;
        s.ending = false;
        s.passPeak = 1;
        s.passNadir = 254;
        return;
    }
    // Timed at the middle of the peak plateau, on the node's clock. The host
    // applies its own round-trip correction, so no poll delay is added here.
    s.passUs = s.peakFirstUs + (s.peakLastUs - s.peakFirstUs) / 2;
    s.havePass = true;
    s.passOld = false;
    s.lap = (uint8_t)(s.lap + 1);
    s.crossing = false;
    s.ending = false;
    // The next pass's nadir starts from here.
    s.passNadir = 254;
}

SeatView SeatEngine::view(unsigned seat, uint32_t nowUs) const {
    SeatView v;
    if (seat >= count_) return v;
    const Seat& s = seats_[seat];
    v.frequency = s.frequency;
    v.enter = s.enter;
    v.exit = s.exit;
    v.rssi = isOff(s.frequency) ? 1 : (live_ ? s.rssi : shownLevel(s, nowUs));
    v.peak = s.peak;
    v.nadir = s.nadir;
    v.passPeak = s.passPeak;
    v.passNadir = s.passNadir;
    v.lap = s.lap;
    // The live crossing state: the doc's 0x0E flags bit 0 ("pass in
    // progress"). It drops as soon as the pass ends; the pass itself is still
    // reported through the lap count and ms-since-peak in 0x0D.
    v.crossing = s.crossing;
    v.enabled = !isOff(s.frequency);
    v.passUs = s.passUs;
    if (s.havePass) {
        const uint32_t since = nowUs - s.passUs;
        v.msSincePass = s.passOld || since >= kPassOldUs ? 65535 : (uint16_t)(since / 1000);
    }
    v.loopUs = s.loopUs;
    return v;
}

bool SeatEngine::popExtremum(unsigned seat, Extremum* out) {
    if (seat >= count_ || out == nullptr) return false;
    Seat& s = seats_[seat];
    bool havePeak = s.pendingPeak.used;
    bool haveNadir = s.pendingNadir.used;
    if (!havePeak && !haveNadir) return false;

    bool takePeak;
    if (havePeak && haveNadir) {
        // Oldest first: the host draws its history in order.
        takePeak = (int32_t)(s.pendingPeak.firstUs - s.pendingNadir.firstUs) <= 0;
    } else {
        takePeak = havePeak;
    }

    const ExtremumRec& rec = takePeak ? s.pendingPeak : s.pendingNadir;
    out->rssi = rec.rssi;
    out->firstUs = rec.firstUs;
    out->lastUs = rec.lastUs;
    out->isPeak = takePeak;
    (takePeak ? s.pendingPeak : s.pendingNadir) = ExtremumRec();
    return true;
}

}  // namespace mp
