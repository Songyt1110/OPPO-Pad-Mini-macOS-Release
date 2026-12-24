// SPDX-License-Identifier: BSD-2-Clause-Patent
// Is what the battery says fresh and does it make sense? Everything that sends current into the cell asks here first. The battery driver keeps
// the samples and their times (Opd2515Battery.cpp), the charging thread reads the verdict (Opd2515FastChg.cpp). Kernel-free: the tests in
// tests/battery_watch_host_test.cpp compile the same code.
#ifndef OPD2515_BATTERY_WATCH_H
#define OPD2515_BATTERY_WATCH_H

#include <stdint.h>

namespace opd2515_watch {

enum Value : uint8_t { kSoc = 0, kVolt, kCurr, kTemp, kOemTemp, kValues };

constexpr uint32_t kNever    = 0xffffffffu;   // no good answer since the channel came up
constexpr uint32_t kMaxAgeMs = 5000u;         // while fast charging each value is read every 500 ms; a lost answer costs 1.5 s, so this is three in a row

// ---- The thermistor ----
// Two properties tell the battery's temperature (12 and OPPO's 67). When the charge pumps start, the gauge reads about 8 C less and gets it
// back when they stop (seen on the tablet: 38.0 -> 30.0 C and 30.0 -> 37.0 C). Property 67 follows within seconds, 12 in one step 10.7-11.2 s
// after the start, also when the pumps have stopped again by then. That is added back, but only in part: a fall of less than 3 C from one
// reading to the next is taken for the battery's own. Of the 8 C in the tablet's log 6 come back (testRecordedStart), so in a session the
// battery may be some 2 C hotter than the value that everything goes by, and more if the fall should come in small pieces. What is added back
// is bounded and belongs to the start of the pumps: a sensor that comes loose looks the same, only that it falls further, or later.
constexpr int32_t  kTempOpenCentiC  = -2000;   // from here down nothing is connected (the stock driver says "no battery" at -39 C)
constexpr int32_t  kTempShortCentiC = 12000;   // from here up it is a short circuit, not a battery
constexpr int32_t  kTempJumpCentiC  = 300;     // more than this between two readings is not the battery's doing
constexpr int32_t  kTempStepCentiC  = 1200;    // the largest step the pumps' start may have
constexpr int32_t  kTempApartCentiC = 1200;    // the two properties read the same sensor, one of them may be a reading behind
constexpr uint64_t kTempStepMs      = 30000u;  // and it comes within this time

struct TempWatch {
    int32_t  last;     // the reading before
    int32_t  hidden;   // added back now; not all that is missing, see above
    int32_t  step;     // what this start of the pumps has taken away
    uint64_t since;    // the pumps have run, or rested, since then
    uint64_t started;  // their last start, 0 = none yet
    bool     pumps, known, bad;
};

static inline bool tempInRange(int32_t centiC) { return centiC > kTempOpenCentiC && centiC < kTempShortCentiC; }

// The hotter of both sensors' readings. False: none, or one of them is not connected. Enough to switch a hot battery off.
static inline bool tempHottest(bool has, int32_t centiC, bool hasOem, int32_t oemCentiC, int32_t *out) {
    if (!has && !hasOem) return false;
    if ((has && !tempInRange(centiC)) || (hasOem && !tempInRange(oemCentiC))) return false;
    *out = !has ? oemCentiC : (!hasOem || centiC > oemCentiC) ? centiC : oemCentiC;
    return true;
}
// To charge by it they must not contradict each other either.
static inline bool tempHotter(bool has, int32_t centiC, bool hasOem, int32_t oemCentiC, int32_t *out) {
    if (!tempHottest(has, centiC, hasOem, oemCentiC, out)) return false;
    const int32_t apart = !has || !hasOem ? 0 : (centiC > oemCentiC) ? centiC - oemCentiC : oemCentiC - centiC;
    return apart <= kTempApartCentiC;
}

// One new reading. True: *out is the battery's temperature. Once wrong with the pumps on it stays wrong until they rest.
static inline bool tempWatchStep(TempWatch &w, int32_t raw, bool pumps, uint64_t now, int32_t *out) {
    if (pumps != w.pumps) {
        w.pumps = pumps;
        w.since = now;
        w.step = w.hidden;
        if (pumps) w.started = now != 0u ? now : 1u;
    }
    const bool inTime = w.started != 0u && now - w.started <= kTempStepMs;
    const int32_t delta = raw - w.last;
    if (!pumps) {
        w.bad = false;
        if (now - w.since > kTempStepMs) w.hidden = 0;   // the pumps rest: the sensor has had its time to come back
        else if (w.known && inTime && delta <= -kTempJumpCentiC && w.hidden - delta <= kTempStepCentiC) w.hidden -= delta;   // the start's step, late
    } else if (!w.known || raw < 0) {                    // nothing to compare with, or colder than fast charging ever begins
        w.bad = true;
    } else if (delta <= -kTempJumpCentiC) {
        const int32_t most = inTime ? kTempStepCentiC : w.step;   // later only what had come back before
        if (w.hidden - delta <= most) {
            w.hidden -= delta;
            if (w.hidden > w.step) w.step = w.hidden;
        } else {
            w.bad = true;
        }
    }
    if (w.known && w.hidden != 0 && delta >= kTempJumpCentiC) w.hidden = (delta >= w.hidden) ? 0 : w.hidden - delta;
    w.last = raw;
    w.known = true;
    *out = raw + w.hidden;
    return !w.bad;
}

// ---- The whole sample ----
struct BatterySample {
    bool     up;               // the channel to the charger's processor
    bool     plug;             // it says that there is VBUS
    bool     tempOk;
    uint32_t ageMs[kValues];
    uint32_t socPct;
    int32_t  vbatMv;           // the gauge's
    int32_t  ibatMa;           // into the battery: positive
    int32_t  centiC;           // the hotter sensor, with the larger part of the pumps' step added back
    int32_t  oemCentiC;        // property 67 as read
    int32_t  hidden;
    bool     hotOk;            // for the power-off alone: both are within the sensor's range, whatever tempOk says
    int32_t  hotCentiC;
};

enum Fault : uint8_t { kFine = 0, kNoChannel, kOldSoc, kOldVolt, kOldCurr, kOldTemp, kOddSoc, kOddVolt, kOddTemp };

static inline Fault judge(const BatterySample &s, uint32_t maxAgeMs = kMaxAgeMs) {
    if (!s.up) return kNoChannel;
    if (s.ageMs[kSoc] > maxAgeMs) return kOldSoc;
    if (s.ageMs[kVolt] > maxAgeMs) return kOldVolt;
    if (s.ageMs[kCurr] > maxAgeMs) return kOldCurr;
    if (s.ageMs[kTemp] > maxAgeMs || (s.ageMs[kOemTemp] != kNever && s.ageMs[kOemTemp] > maxAgeMs)) return kOldTemp;
    if (s.socPct > 100u) return kOddSoc;
    if (s.vbatMv < 2500 || s.vbatMv > 4800) return kOddVolt;
    return s.tempOk ? kFine : kOddTemp;
}

static inline const char *faultName(Fault f) {
    switch (f) {
    case kFine:      return "fine";
    case kNoChannel: return "no channel";
    case kOldSoc:    return "old charge level";
    case kOldVolt:   return "old voltage";
    case kOldCurr:   return "old current";
    case kOldTemp:   return "old temperature";
    case kOddSoc:    return "odd charge level";
    case kOddVolt:   return "odd voltage";
    case kOddTemp:   return "odd temperature";
    }
    return "?";
}

// The cell's voltage for every limit: the higher of what the gauge and the pump measure. The pump reads 0 while its converter is off.
static inline uint32_t cellMv(const BatterySample &s, uint32_t pumpMv) {
    const uint32_t gauge = s.vbatMv > 0 ? static_cast<uint32_t>(s.vbatMv) : 0u;
    return (pumpMv > gauge && pumpMv <= 5000u) ? pumpMv : gauge;
}

// A session has ended because of a fault, or none could begin: a minute without one, after the third time none until the plug is pulled.
struct SampleRest {
    uint32_t times;
    uint64_t untilMs;
};
constexpr uint32_t kRestTimes = 3u;
constexpr uint64_t kRestMs    = 60000u;
static inline void restAfterFault(SampleRest &r, uint64_t now) {
    if (r.times < kRestTimes) r.times++;
    r.untilMs = now + kRestMs;
}
static inline bool restOver(const SampleRest &r, uint64_t now) { return r.times < kRestTimes && now >= r.untilMs; }

// Under the pumps the charger's own input has to be off. True: it was asked for and is not confirmed after so long; the session ends, and the
// next one waits like after any other fault. Without that wait one began after the other.
constexpr uint32_t kInputOffMs = 5000u;
static inline bool inputStaysOn(SampleRest &r, bool asked, uint64_t askedAt, bool off, uint64_t now) {
    if (!asked || off || now - askedAt <= kInputOffMs) return false;
    restAfterFault(r, now);
    return true;
}

} // namespace opd2515_watch

#endif // OPD2515_BATTERY_WATCH_H
