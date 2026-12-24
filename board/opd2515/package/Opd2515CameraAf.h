// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): focus motor of the rear camera and focus by contrast. No kernel dependency: the driver and
// tests/camera_af_host_test.cpp compile the same code.
//
// All numbers of the motor are from stock OPD2515_16.0.8.310(CN01): com.qti.sensormodule.ivymain.bin (file offsets below) and
// camera.qcom.core.so (CamX, virtual addresses). The files do not name the motor chip; address, registers and init have
// the shape of a DW9800W, so the names of the bits are from the public map of that family (Linux dw9719.c).
#ifndef OPD2515_CAMERA_AF_H
#define OPD2515_CAMERA_AF_H

#include <stdbool.h>
#include <stdint.h>

namespace opd2515_cam_af {

// ---- Motor: 8-bit registers, on the rear sensor's I2C bus, supplied by L8B (1.8 V) and L14B (2.8 V) ----
constexpr uint8_t  kMotorAddr7       = 0x0cu;  // 0x6bd6: 0x18 as 8-bit address
constexpr uint8_t  kMotorRegControl  = 0x02u;  // bit 0 power-down, bit 1 ringing control
constexpr uint8_t  kMotorRegDac      = 0x03u;  // 0xbea4: 16-bit data, high byte first, not shifted
constexpr uint8_t  kMotorRegStatus   = 0x05u;  // only printed: stock does not poll it for this module
constexpr uint32_t kMotorRegCount    = 8u;     // 0x00..0x07, what "cam af probe" reads
constexpr uint16_t kMotorDacMax      = 1023u;  // 0x6be8: 10 bits
constexpr uint32_t kMotorSettleMs    = 7u;     // 0xc014: 7000 us
constexpr uint32_t kMotorInitDelayUs = 100u;   // after each write of the init

struct MotorWrite { uint8_t reg; uint8_t val; };
constexpr MotorWrite kMotorInit[5] = {         // 0xbecc
    { 0x02u, 0x01u }, { 0x02u, 0x00u }, { 0x02u, 0x02u }, { 0x06u, 0x80u }, { 0x07u, 0x79u },
};
constexpr uint8_t kMotorPowerDown = 0x01u;     // register 0x02; the first write of the init

static inline void encodeDac(uint16_t dac, uint8_t out[2]) {
    out[0] = static_cast<uint8_t>(dac >> 8);
    out[1] = static_cast<uint8_t>(dac & 0xffu);
}

// ---- Range: a higher code moves the lens out, to near focus. At rest it is at the far end ----
struct AfRange {
    uint16_t lo;          // far end of the stock step table
    uint16_t hi;          // near end
    uint16_t inf;         // code for a far subject (5 m when calibrated)
    bool     calibrated;
};

// Without calibration: initialCode 40 (0x6c3e), 416 steps of 1 (0xbff8), so 40..455 (CamX 0xae07d8).
constexpr AfRange kDefaultRange = { 40u, 455u, 40u, false };

// ---- Calibration in the camera's EEPROM: 16-bit register address, high byte first (0x5ca8, 0x5d52) ----
constexpr uint8_t  kEepromAddr7    = 0x58u;
constexpr uint16_t kEepromAfOff    = 0x071fu;  // code at 100 mm, then code at 5 m (0x0721)
constexpr uint32_t kEepromAfBytes  = 4u;
constexpr int32_t  kMinCalSpan     = 64;       // ours: less than this between 5 m and 100 mm is not a calibration

// CamX CalibrateActuatorDriverData (0xae04f8): 22 % of the span beyond the far code, 24 % beyond the near code (0x5df2).
static inline bool rangeFromEeprom(const uint8_t raw[kEepromAfBytes], AfRange *out) {
    const int32_t macro = (static_cast<int32_t>(raw[0]) << 8) | raw[1];
    const int32_t inf   = (static_cast<int32_t>(raw[2]) << 8) | raw[3];
    if (macro > kMotorDacMax || inf == 0 || macro - inf < kMinCalSpan) return false;   // empty, or the wrong way round
    const int32_t span = macro - inf;
    int32_t lo = inf - (span * 22) / 100;
    int32_t hi = macro + (span * 24) / 100;
    if (lo < 0) lo = 0;
    if (hi > kMotorDacMax) hi = kMotorDacMax;
    out->lo = static_cast<uint16_t>(lo);
    out->hi = static_cast<uint16_t>(hi);
    out->inf = static_cast<uint16_t>(inf);
    out->calibrated = true;
    return true;
}

static inline bool dacInRange(const AfRange &r, uint32_t dac) { return dac >= r.lo && dac <= r.hi; }

// ---- Letting the lens down before the supply goes ----
// Stock only drops the supply for this module. This is CamX's ramp for modules without a rule of their own (0xade964):
// first to the far end, then a quarter of the code less each time, 4 steps of 10 ms.
constexpr uint32_t kParkSteps  = 4u;
constexpr uint32_t kParkStepMs = 10u;

static inline uint16_t nextParkDac(uint16_t cur, uint16_t lo) {
    if (cur > lo) return lo;
    return (cur < kParkSteps) ? 0u : static_cast<uint16_t>(cur - cur / kParkSteps);
}

// Decimal number of a console command: digits only, nothing after them, at most `max`.
static inline bool parseDac(const char *s, uint32_t max, uint32_t *out) {
    if (*s == '\0') return false;
    uint32_t v = 0u;
    for (; *s != '\0'; ++s) {
        if (*s < '0' || *s > '9') return false;
        v = v * 10u + static_cast<uint32_t>(*s - '0');
        if (v > max) return false;
    }
    *out = v;
    return true;
}

// ---- Sharpness of the middle of a RAW10 frame ----
// Squared differences of green pixels 2 and 4 columns apart, in every 4th row of the middle ninth of the picture,
// divided by the square of the brightness, so that the same scene gives the same number in any light.
struct AfMeasure {
    uint32_t sharp;
    uint32_t mean;     // green above black, 10 bits
};

constexpr uint32_t kSharpMax = 40000000u;      // reached only next to black

static inline AfMeasure measureSharpness(const uint8_t *frame, uint32_t w, uint32_t h, uint32_t stride,
                                         uint32_t black) {
    AfMeasure m = { 0u, 0u };
    if (!frame || w < 24u || h < 12u) return m;
    const uint32_t g0 = (w / 3u) >> 2, g1 = (w * 2u / 3u) >> 2;   // groups of 4 pixels in 5 bytes
    uint64_t edges = 0ULL, sum = 0ULL;
    uint32_t n = 0u;
    for (uint32_t y = (h / 3u) & ~1u; y < h * 2u / 3u; y += 4u) {  // even rows: B Gb B Gb
        const uint8_t *p = frame + static_cast<uint64_t>(y) * stride + g0 * 5u;
        int32_t prev = -1;
        for (uint32_t g = g0; g < g1; ++g, p += 5u) {
            const int32_t a = (static_cast<int32_t>(p[1]) << 2) | ((p[4] >> 2) & 3);
            const int32_t b = (static_cast<int32_t>(p[3]) << 2) | (p[4] >> 6);
            const int32_t two = a + b;
            edges += static_cast<uint64_t>((a - b) * (a - b));
            if (prev >= 0) edges += static_cast<uint64_t>((two - prev) * (two - prev)) >> 2;
            prev = two;
            sum += static_cast<uint64_t>(two);
            ++n;
        }
    }
    if (n == 0u) return m;
    const uint64_t mean = sum / (2ULL * n);
    if (mean <= black) return m;
    m.mean = static_cast<uint32_t>(mean) - black;
    const uint64_t q = (edges << 16) / (static_cast<uint64_t>(n) * m.mean * m.mean);
    m.sharp = (q > kSharpMax) ? kSharpMax : static_cast<uint32_t>(q);
    return m;
}

// ---- Search by contrast ----
// Wait until the picture is steady; walk from far to near in 12 steps; walk again around the best one in quarter steps;
// go to the top, from below as during the walks, because the lens does not stop at the same place from both sides.
// Then either stop ("once") or watch: a new search starts only when the sharpness has been far from its value for a
// while and is steady again. A picture without contrast sends the lens to the code for a far subject.
enum AfMode : uint8_t { kAfOff = 0u, kAfOn = 1u, kAfOnce = 2u };
enum AfPhase : uint8_t { kAfIdle = 0u, kAfSteady, kAfCoarse, kAfFine, kAfBack, kAfFinal, kAfHold };

constexpr uint32_t kAfCoarseMax    = 13u;
constexpr uint32_t kAfFineMax      = 12u;
constexpr uint32_t kAfMinMean      = 16u;  // darker than this, noise decides
constexpr uint32_t kAfSteadyFrames = 3u;
constexpr uint32_t kAfOnceWait     = 60u;  // frames "once" waits for a steady picture
constexpr uint32_t kAfHoldEvery    = 4u;   // look at every 4th frame while watching
constexpr uint32_t kAfChanged      = 5u;   // looks in a row that must differ
constexpr uint32_t kAfTries        = 3u;

struct AfSearch {
    AfRange  range;
    uint8_t  mode, phase;
    uint8_t  skip;         // frames that were still exposed while the lens moved
    uint8_t  tick;
    uint8_t  count, waited, tries;
    uint8_t  n, best;      // sample now, best sample
    bool     focused;
    uint16_t pos, step, first, target;
    uint32_t startMean;
    uint32_t last;         // latest sharpness
    uint32_t ref;          // sharpness to compare with: best of the search, then value while holding
    uint32_t coarse[kAfCoarseMax];
    uint32_t fine[kAfFineMax];
    uint8_t  coarseN, fineN;
    uint32_t sweeps, found, flat, disturbed, gaveUp;
};

static inline void beginSearch(AfSearch *s, const AfRange &range, AfMode mode, uint16_t pos) {
    s->range = range;
    s->mode = mode;
    s->phase = (mode == kAfOff) ? kAfIdle : kAfSteady;
    s->step = static_cast<uint16_t>((range.hi - range.lo + 11u) / 12u);
    s->pos = pos;
    s->skip = s->tick = s->count = s->waited = s->tries = 0u;
    s->last = s->ref = 0u;
    s->focused = false;
}

// Automatic exposure must not touch the picture while two positions are compared.
static inline bool holdsExposure(const AfSearch &s) { return s.phase >= kAfCoarse && s.phase <= kAfFinal; }

// Call for every frame; true: measure this one and call onMeasure().
static inline bool needsFrame(AfSearch *s) {
    if (s->mode == kAfOff || s->phase == kAfIdle) return false;
    if (s->skip != 0u) { s->skip--; return false; }
    if (s->phase == kAfHold) return (++s->tick % kAfHoldEvery) == 0u;
    return true;
}

static inline uint32_t fineStep(const AfSearch &s) { return (s.step / 4u > 2u) ? s.step / 4u : 2u; }

namespace detail {

static inline uint16_t coarsePos(const AfSearch &s, uint32_t i) {
    const uint32_t p = s.range.lo + i * s.step;
    return static_cast<uint16_t>(p > s.range.hi ? s.range.hi : p);
}

// Frames of 2132 lines of 15.6 us, 1560 of them read out, exposure up to 2127 lines: the next frame is being exposed
// while the lens moves; the middle of the one after it starts at the earliest 17 ms after the end of the frame just
// measured, and the lens needs 7 ms. One more frame for long ways.
static inline int32_t go(AfSearch *s, uint32_t to) {
    const uint32_t way = (to > s->pos) ? to - s->pos : s->pos - to;
    s->skip = (way > s->step) ? 2u : 1u;
    s->pos = static_cast<uint16_t>(to);
    return static_cast<int32_t>(to);
}

static inline int32_t waitSteady(AfSearch *s) {
    s->phase = kAfSteady;
    s->count = s->waited = 0u;
    s->last = 0u;
    return -1;
}

static inline int32_t goFar(AfSearch *s) {
    s->focused = false;
    s->ref = 0u;
    s->phase = kAfFinal;
    return go(s, s->range.inf);
}

static inline int32_t rest(AfSearch *s, uint32_t sharp) {
    s->ref = sharp;
    s->count = s->tick = 0u;
    s->phase = kAfHold;
    if (s->mode == kAfOnce) { s->mode = kAfOff; s->phase = kAfIdle; }
    return -1;
}

// Someone switched the light, or a hand came in: the samples cannot be compared.
static inline bool lightChanged(const AfSearch &s, uint32_t mean) {
    return mean * 10u < s.startMean * 7u || mean * 7u > s.startMean * 10u;
}

static inline int32_t again(AfSearch *s) {
    s->disturbed++;
    return (++s->tries >= kAfTries) ? goFar(s) : waitSteady(s);
}

} // namespace detail

// One measured frame. Returns the code to send to the motor, or -1.
static inline int32_t onMeasure(AfSearch *s, const AfMeasure &m, bool exposureSteady) {
    using namespace detail;
    const uint32_t before = s->last;
    s->last = m.sharp;
    const uint32_t quarter = fineStep(*s);

    switch (s->phase) {
    case kAfSteady: {
        const bool dark = m.mean < kAfMinMean;
        const uint32_t diff = (m.sharp > before) ? m.sharp - before : before - m.sharp;
        const bool same = before != 0u && diff * 100ULL <= before * 15ULL;
        s->count = (exposureSteady && same && !dark) ? static_cast<uint8_t>(s->count + 1u) : 0u;
        if (s->waited < 255u) s->waited++;
        const bool late = s->mode == kAfOnce && s->waited >= kAfOnceWait;
        if (late && dark) {
            s->gaveUp++;
            return rest(s, m.sharp);
        }
        if (s->count < kAfSteadyFrames && !late) return -1;
        s->sweeps++;
        s->startMean = m.mean;
        s->phase = kAfCoarse;
        s->n = s->best = s->coarseN = s->fineN = 0u;
        return go(s, s->range.lo);
    }
    case kAfCoarse: {
        if (lightChanged(*s, m.mean)) return again(s);
        s->coarse[s->n] = m.sharp;
        s->coarseN = static_cast<uint8_t>(s->n + 1u);
        if (m.sharp > s->coarse[s->best]) s->best = s->n;
        uint32_t low = m.sharp;
        for (uint32_t i = 0u; i < s->n; ++i) if (s->coarse[i] < low) low = s->coarse[i];
        const uint64_t top = s->coarse[s->best];
        const bool clear = top * 100ULL >= low * 125ULL && top != 0u;
        const bool past  = clear && s->n >= s->best + 2u && m.sharp * 10ULL < top * 7ULL;
        if (!past && s->pos < s->range.hi && s->n + 1u < kAfCoarseMax) {
            s->n++;
            return go(s, coarsePos(*s, s->n));
        }
        if (!clear) {
            s->flat++;
            return goFar(s);
        }
        const uint32_t mid = coarsePos(*s, s->best);
        s->first = static_cast<uint16_t>(mid > s->range.lo + static_cast<uint32_t>(s->step) ? mid - s->step : s->range.lo);
        s->target = static_cast<uint16_t>(mid + s->step < s->range.hi ? mid + s->step : s->range.hi);
        s->phase = kAfFine;
        s->n = s->best = 0u;
        return go(s, s->first);
    }
    case kAfFine: {
        if (lightChanged(*s, m.mean)) return again(s);
        s->fine[s->n] = m.sharp;
        s->fineN = static_cast<uint8_t>(s->n + 1u);
        if (m.sharp > s->fine[s->best]) s->best = s->n;
        if (s->pos + quarter <= s->target && s->n + 1u < kAfFineMax) {
            s->n++;
            return go(s, s->pos + quarter);
        }
        s->ref = s->fine[s->best];
        s->target = static_cast<uint16_t>(s->first + s->best * quarter);
        s->phase = kAfBack;
        return go(s, s->target > s->range.lo + static_cast<uint32_t>(s->step) ? s->target - s->step : s->range.lo);
    }
    case kAfBack:
        s->phase = kAfFinal;
        return go(s, s->target);
    case kAfFinal:
        if (s->ref != 0u) {
            if (m.sharp * 10ULL < s->ref * 6ULL) return again(s);   // not what the walk promised: the scene moved
            s->focused = true;
            s->found++;
        }
        return rest(s, m.sharp);
    case kAfHold: {
        if (m.mean < kAfMinMean) return -1;
        const uint64_t now = m.sharp, ref = s->ref;
        if (now * 10ULL < ref * 6ULL || now * 6ULL > ref * 10ULL) s->count++;
        else if (now * 100ULL >= ref * 75ULL && now * 75ULL <= ref * 100ULL) s->count = 0u;
        if (s->count < kAfChanged) return -1;
        s->tries = 0u;
        return waitSteady(s);
    }
    default:
        return -1;
    }
}

} // namespace opd2515_cam_af

#endif // OPD2515_CAMERA_AF_H
