// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of Opd2515CameraAf.h: focus motor of the rear camera.
// Expected values are from stock OPD2515_16.0.8.310(CN01), not from the header: file offsets are in
// com.qti.sensormodule.ivymain.bin, addresses in camera.qcom.core.so (CamX).
// The search runs against a small optical model: packed BGGR10 frames of a scene whose blur follows the lens.
#include "../board/opd2515/package/Opd2515CameraAf.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace opd2515_cam_af;

static int gFail = 0;

#define EXPECT_EQ(a, b) do { \
    const long long _a = static_cast<long long>(a), _b = static_cast<long long>(b); \
    if (_a != _b) { \
        std::fprintf(stderr, "FAIL %s:%d: %s (%lld) != %s (%lld)\n", __FILE__, __LINE__, #a, _a, #b, _b); \
        ++gFail; \
    } \
} while (0)
#define EXPECT_TRUE(x) EXPECT_EQ(!!(x), true)

static void testMotorCommandsAreStock() {
    // 0x6bd6: slave address 0x18 with the write bit's place included
    EXPECT_EQ(kMotorAddr7 << 1, 0x18);
    // 0xbecc: five writes, 100 us after each
    static const uint8_t stock[5][2] = { {0x02, 0x01}, {0x02, 0x00}, {0x02, 0x02}, {0x06, 0x80}, {0x07, 0x79} };
    EXPECT_EQ(sizeof(kMotorInit) / sizeof(kMotorInit[0]), 5);
    for (int i = 0; i < 5; ++i) {
        EXPECT_EQ(kMotorInit[i].reg, stock[i][0]);
        EXPECT_EQ(kMotorInit[i].val, stock[i][1]);
    }
    EXPECT_EQ(kMotorInitDelayUs, 100);
    // 0xbea4: register 3, word data (high byte first on the wire), no shift. 450 = 0x1c2 is CameraHWConfiguration's
    // position at camera open.
    EXPECT_EQ(kMotorRegDac, 0x03);
    uint8_t b[2];
    encodeDac(450, b);
    EXPECT_EQ(b[0], 0x01);
    EXPECT_EQ(b[1], 0xc2);
    encodeDac(1023, b);
    EXPECT_EQ(b[0], 0x03);
    EXPECT_EQ(b[1], 0xff);
    // 0xc014: 7000 us
    EXPECT_EQ(kMotorSettleMs * 1000, 7000);
}

static void testRange() {
    // initialCode 40, macroStepBoundary 416, codePerStep 1: 40 + 415 = 455
    EXPECT_EQ(kDefaultRange.lo, 40);
    EXPECT_EQ(kDefaultRange.hi, 40 + 415);
    EXPECT_TRUE(dacInRange(kDefaultRange, 450));      // stock's own first position
    EXPECT_TRUE(!dacInRange(kDefaultRange, 39));
    EXPECT_TRUE(!dacInRange(kDefaultRange, 456));

    // CalibrateActuatorDriverData by hand: near 400 (0x190), far 150 (0x096), span 250:
    // far - 0.22 * 250 = 95, near + 0.24 * 250 = 460
    AfRange r = kDefaultRange;
    const uint8_t good[4] = { 0x01, 0x90, 0x00, 0x96 };
    EXPECT_TRUE(rangeFromEeprom(good, &r));
    EXPECT_EQ(r.lo, 95);
    EXPECT_EQ(r.hi, 460);
    EXPECT_EQ(r.inf, 150);
    EXPECT_TRUE(r.calibrated);

    // Kept inside the 10 bits: near 900, far 100, span 800: 100 - 176 -> 0, 900 + 192 -> 1023
    const uint8_t wide[4] = { 0x03, 0x84, 0x00, 0x64 };
    EXPECT_TRUE(rangeFromEeprom(wide, &r));
    EXPECT_EQ(r.lo, 0);
    EXPECT_EQ(r.hi, 1023);

    // Empty, erased, swapped or byte-swapped data changes nothing
    const uint8_t bad[5][4] = {
        { 0, 0, 0, 0 }, { 0xff, 0xff, 0xff, 0xff }, { 0x00, 0x96, 0x01, 0x90 }, { 0x90, 0x01, 0x96, 0x00 },
        { 0x01, 0x90, 0x00, 0x00 },
    };
    for (const auto &raw : bad) {
        AfRange k = kDefaultRange;
        EXPECT_TRUE(!rangeFromEeprom(raw, &k));
        EXPECT_EQ(k.lo, 40);
        EXPECT_EQ(k.hi, 455);
        EXPECT_TRUE(!k.calibrated);
    }
}

static void testPark() {
    // CamX ParkLens (0xade964) with its default of 4 steps, traced by hand from code 450 and far end 40
    static const uint16_t want[4] = { 40, 30, 23, 18 };
    uint16_t p = 450;
    for (uint16_t w : want) { p = nextParkDac(p, 40); EXPECT_EQ(p, w); }
    EXPECT_EQ(kParkSteps, 4);
    EXPECT_EQ(kParkStepMs, 10);
    EXPECT_EQ(nextParkDac(3, 40), 0);
    EXPECT_EQ(nextParkDac(0, 40), 0);
    for (uint32_t c = 0; c <= kMotorDacMax; ++c) EXPECT_TRUE(nextParkDac(static_cast<uint16_t>(c), 40) <= c);
}

static void testParse() {
    uint32_t v = 7;
    EXPECT_TRUE(parseDac("0", 1023, &v) && v == 0);
    EXPECT_TRUE(parseDac("1023", 1023, &v) && v == 1023);
    v = 7;
    static const char *const bad[] = { "", "1024", "-1", "12a", " 5", "4294967297", "99999999999999999999" };
    for (const char *s : bad) {
        EXPECT_TRUE(!parseDac(s, 1023, &v));
        EXPECT_EQ(v, 7);
    }
}

// ---- Sharpness ----
constexpr uint32_t kW = 480u, kH = 360u, kStride = 608u, kBlack = 64u;   // 600 bytes of pixels, padded rows

static void putPixel(std::vector<uint8_t> &f, uint32_t x, uint32_t y, uint32_t v) {
    uint8_t *g = f.data() + y * kStride + (x / 4u) * 5u;
    const uint32_t lane = x & 3u;
    g[lane] = static_cast<uint8_t>(v >> 2);
    g[4] = static_cast<uint8_t>((g[4] & ~(3u << (2u * lane))) | ((v & 3u) << (2u * lane)));
}

static AfMeasure stripes(uint32_t a, uint32_t b, bool onlyOutside) {
    std::vector<uint8_t> f(kStride * kH, 0u);
    for (uint32_t y = 0; y < kH; ++y) for (uint32_t x = 0; x < kW; ++x) {
        const bool middle = x >= kW / 3u && x < kW * 2u / 3u && y >= kH / 3u && y < kH * 2u / 3u;
        putPixel(f, x, y, (onlyOutside && middle) ? a : ((x & 2u) ? b : a));
    }
    return measureSharpness(f.data(), kW, kH, kStride, kBlack);
}

static void testSharpness() {
    // Greens 264 and 164 side by side over black 64: mean 150, difference 100, sums all equal:
    // 100^2 * 65536 / 150^2 = 29127.1
    AfMeasure m = stripes(264, 164, false);
    EXPECT_EQ(m.mean, 150);
    EXPECT_EQ(m.sharp, 29127);
    // Twice the light, same scene: 200^2 * 65536 / 300^2, the same number
    m = stripes(464, 264, false);
    EXPECT_EQ(m.mean, 300);
    EXPECT_EQ(m.sharp, 29127);
    // Only the middle counts; an even area has no sharpness; no light, no number
    EXPECT_EQ(stripes(264, 164, true).sharp, 0);
    EXPECT_EQ(stripes(300, 300, false).sharp, 0);
    m = stripes(60, 40, false);
    EXPECT_EQ(m.sharp, 0);
    EXPECT_EQ(m.mean, 0);
    EXPECT_EQ(measureSharpness(nullptr, kW, kH, kStride, kBlack).sharp, 0);
}

// ---- Search against the model ----
struct Sim {
    AfSearch s = {};
    double focus = 240.0;       // code at which the scene is sharp
    double contrast = 1.0;      // 0: a white wall
    double light = 1.0;
    uint32_t lens = 0u;         // where the motor stands
    uint32_t shown = 0u;        // where it stood when the frame being read out was exposed
    uint32_t seed = 1u, scene = 7u;
    uint32_t frames = 0u, moves = 0u, outside = 0u, held = 0u;
    std::vector<uint8_t> f = std::vector<uint8_t>(kStride * kH, 0u);

    uint32_t rnd() { seed = seed * 1103515245u + 12345u; return (seed >> 16) & 0x7fffu; }

    void render(uint32_t at) {
        // Bars of irregular width, blurred by a box that grows by one pixel each 12 codes away from the focus.
        double bar[kW + 1], sum[kW + 2];
        uint32_t q = scene, left = 0u;
        double v = 0.0;
        for (uint32_t x = 0; x <= kW; ++x) {
            if (left == 0u) { q = q * 1103515245u + 12345u; left = 5u + ((q >> 16) % 17u); v = ((q >> 8) & 0xffu) / 255.0; }
            --left;
            bar[x] = v;
        }
        sum[0] = 0.0;
        for (uint32_t x = 0; x <= kW; ++x) sum[x + 1] = sum[x] + bar[x];
        const double r = 0.8 + std::fabs(static_cast<double>(at) - focus) / 12.0;
        const auto upTo = [&](double x) {
            if (x < 0.0) x = 0.0;
            if (x > kW) x = kW;
            const uint32_t i = static_cast<uint32_t>(x);
            return sum[i] + (x - i) * bar[i < kW ? i : kW];
        };
        double row[kW];
        for (uint32_t x = 0; x < kW; ++x) {
            const double blurred = (upTo(x + 0.5 + r) - upTo(x + 0.5 - r)) / (2.0 * r);
            row[x] = 220.0 * light * (1.0 + contrast * (blurred - 0.5));
        }
        for (uint32_t y = kH / 3u; y < kH * 2u / 3u; y += 4u) for (uint32_t x = 1u; x < kW; x += 2u) {
            const double n = (static_cast<double>(rnd() % 7u) - 3.0) * std::sqrt(light);
            const double p = kBlack + row[x] + n;
            putPixel(f, x, y, p < 0.0 ? 0u : (p > 1023.0 ? 1023u : static_cast<uint32_t>(p)));
        }
    }

    void frame(bool exposureSteady = true) {
        ++frames;
        if (holdsExposure(s)) ++held;
        const uint32_t exposedAt = shown;
        shown = lens;                       // the next frame is exposed from now on
        if (!needsFrame(&s)) return;
        render(exposedAt);
        const int32_t dac = onMeasure(&s, measureSharpness(f.data(), kW, kH, kStride, kBlack), exposureSteady);
        if (dac < 0) return;
        ++moves;
        if (!dacInRange(s.range, static_cast<uint32_t>(dac))) ++outside;
        lens = static_cast<uint32_t>(dac);
    }
    void run(uint32_t n) { while (n--) frame(); }
    uint32_t runUntil(uint8_t phase, uint32_t most) {
        uint32_t n = 0u;
        while (s.phase != phase && n < most) { frame(); ++n; }
        return n;
    }
    double off() const { return std::fabs(static_cast<double>(lens) - focus); }
};

static const AfRange kCal = { 95u, 460u, 150u, true };

static void testFindsFocus() {
    // Half a fine step is about 4 codes; the lens must be nearer than one fine step wherever the subject is.
    static const AfRange ranges[] = { kDefaultRange, kCal };
    for (const AfRange &range : ranges) {
        for (uint32_t at = range.lo + 8u; at + 8u <= range.hi; at += 23u) {
            Sim sim;
            sim.focus = at;
            sim.scene = at;
            beginSearch(&sim.s, range, kAfOn, 0u);
            const uint32_t n = sim.runUntil(kAfHold, 200u);
            EXPECT_EQ(sim.s.phase, kAfHold);
            EXPECT_TRUE(sim.s.focused);
            EXPECT_TRUE(n < 90u);
            EXPECT_EQ(sim.outside, 0);
            if (sim.off() > 6.0) {
                std::fprintf(stderr, "FAIL: focus at %u, lens at %u\n", at, sim.lens);
                ++gFail;
            }
            const uint32_t moved = sim.moves;
            sim.run(600u);                  // 20 s of the same scene: no pumping
            EXPECT_EQ(sim.moves, moved);
            EXPECT_EQ(sim.s.sweeps, 1);
        }
    }
}

static void testNothingToFocusOn() {
    Sim wall;
    wall.contrast = 0.0;
    beginSearch(&wall.s, kCal, kAfOn, 0u);
    wall.run(150u);
    EXPECT_EQ(wall.s.phase, kAfHold);
    EXPECT_TRUE(!wall.s.focused);
    EXPECT_EQ(wall.s.flat, 1);
    EXPECT_EQ(wall.lens, 150);              // the code for 5 m
    wall.run(900u);
    EXPECT_EQ(wall.s.sweeps, 1);

    Sim night;
    night.light = 0.04;                     // 9 of 1023 above black
    beginSearch(&night.s, kCal, kAfOn, 0u);
    night.run(600u);
    EXPECT_EQ(night.moves, 0);
    beginSearch(&night.s, kCal, kAfOnce, 0u);
    night.run(100u);
    EXPECT_EQ(night.moves, 0);
    EXPECT_EQ(night.s.gaveUp, 1);
    EXPECT_EQ(night.s.mode, kAfOff);
}

static void testSceneChanges() {
    Sim sim;
    sim.focus = 130.0;
    beginSearch(&sim.s, kDefaultRange, kAfOn, 0u);
    sim.runUntil(kAfHold, 200u);
    EXPECT_TRUE(sim.off() <= 6.0);

    // A hand for half a second (15 frames, at most 4 looks): the lens stays
    const uint32_t moved = sim.moves;
    sim.focus = 420.0; sim.run(15u);
    sim.focus = 130.0; sim.run(300u);
    EXPECT_EQ(sim.moves, moved);
    // Nor do several short ones add up
    for (int i = 0; i < 6; ++i) {
        sim.focus = 420.0; sim.run(10u);
        sim.focus = 130.0; sim.run(40u);
    }
    EXPECT_EQ(sim.moves, moved);

    // Something near, and it stays: one new search, focused again
    sim.focus = 400.0;
    sim.run(200u);
    EXPECT_EQ(sim.s.phase, kAfHold);
    EXPECT_EQ(sim.s.sweeps, 2);
    EXPECT_TRUE(sim.off() <= 6.0);
    sim.run(600u);
    EXPECT_EQ(sim.s.sweeps, 2);

    // Light alone (the exposure has not followed yet) is no reason to move
    const uint32_t still = sim.moves;
    sim.light = 0.6; sim.run(200u);
    EXPECT_EQ(sim.moves, still);
}

static void testLightDuringTheWalk() {
    Sim sim;
    beginSearch(&sim.s, kDefaultRange, kAfOn, 0u);
    sim.runUntil(kAfCoarse, 50u);
    sim.run(9u);
    sim.light = 2.0;
    sim.run(200u);
    EXPECT_EQ(sim.s.disturbed, 1);
    EXPECT_EQ(sim.s.sweeps, 2);
    EXPECT_EQ(sim.s.phase, kAfHold);
    EXPECT_TRUE(sim.s.focused && sim.off() <= 6.0);

    // The scene moves between the walks and the last look: search again
    Sim late;
    late.focus = 120.0;
    beginSearch(&late.s, kDefaultRange, kAfOn, 0u);
    late.runUntil(kAfFinal, 200u);
    late.focus = 380.0;
    late.runUntil(kAfHold, 200u);
    EXPECT_EQ(late.s.disturbed, 1);
    EXPECT_TRUE(late.s.focused && late.off() <= 6.0);

    // Light that never rests ends the search at the far code, not in an endless one
    Sim disco;
    beginSearch(&disco.s, kCal, kAfOn, 0u);
    for (uint32_t i = 0; i < 400u && disco.s.phase != kAfHold; ++i) {
        disco.light = (i / 12u) % 2u ? 2.0 : 0.7;
        disco.frame();
    }
    EXPECT_EQ(disco.s.phase, kAfHold);
    EXPECT_TRUE(!disco.s.focused);
    EXPECT_EQ(disco.s.disturbed, kAfTries);
    EXPECT_EQ(disco.lens, 150);
}

static void testOnceAndExposure() {
    // Not before the exposure rests, and the exposure is only held during the walk
    Sim sim;
    beginSearch(&sim.s, kDefaultRange, kAfOn, 0u);
    for (int i = 0; i < 100; ++i) sim.frame(false);
    EXPECT_EQ(sim.moves, 0);
    EXPECT_EQ(sim.held, 0);
    sim.runUntil(kAfHold, 200u);
    EXPECT_TRUE(sim.held > 10u);
    EXPECT_TRUE(!holdsExposure(sim.s));

    // Once: one search, then the lens stays, whatever comes
    Sim once;
    once.focus = 300.0;
    beginSearch(&once.s, kDefaultRange, kAfOnce, 0u);
    once.runUntil(kAfIdle, 200u);
    EXPECT_EQ(once.s.mode, kAfOff);
    EXPECT_TRUE(once.s.focused && once.off() <= 6.0);
    const uint32_t moved = once.moves;
    once.focus = 80.0;
    once.run(300u);
    EXPECT_EQ(once.moves, moved);

    Sim off;
    beginSearch(&off.s, kDefaultRange, kAfOff, 0u);
    off.run(100u);
    EXPECT_EQ(off.moves, 0);
}

int main() {
    testMotorCommandsAreStock();
    testRange();
    testPark();
    testParse();
    testSharpness();
    testFindsFocus();
    testNothingToFocusOn();
    testSceneChanges();
    testLightDuringTheWalk();
    testOnceAndExposure();
    if (gFail != 0) {
        std::fprintf(stderr, "camera_af_host_test: %d failure(s)\n", gFail);
        return 1;
    }
    std::printf("camera_af_host_test: ALL PASSED (motor commands, range, calibration, parking, sharpness, search)\n");
    return 0;
}
