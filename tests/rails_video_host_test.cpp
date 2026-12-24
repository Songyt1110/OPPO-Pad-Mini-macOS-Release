// SPDX-License-Identifier: BSD-2-Clause-Patent
// Shared supply rails (Opd2515Rails.h) and the video core's clock levels (Opd2515VideoScale.h)
#include <cassert>
#include <cstdio>
#include "../board/opd2515/package/Opd2515Rails.h"
#include "../board/opd2515/package/Opd2515VideoScale.h"
using namespace opd2515_video;
namespace rails = opd2515_rails;

static void testRails() {
    rails::State s = {};
    s.need[rails::kDisplay][rails::kMmcx] = s.need[rails::kDisplay][rails::kMxc] = rails::kDisplayLevel;
    assert(rails::highest(s, rails::kMmcx) == 128u && rails::highest(s, rails::kMxc) == 128u && rails::highest(s, rails::kMx) == 0u);
    s.need[rails::kVideo][rails::kMmcx] = rails::kNom;                      // the memory rail follows its logic
    assert(rails::highest(s, rails::kMmcx) == 256u && rails::highest(s, rails::kMxc) == 256u);
    s.need[rails::kCamera][rails::kMmcx] = s.need[rails::kCamera][rails::kMx] = rails::kTurbo;
    s.need[rails::kVideo][rails::kMmcx] = 0u;                               // one leaves, the other's need stays
    assert(rails::highest(s, rails::kMmcx) == 320u && rails::highest(s, rails::kMx) == 320u);
    s.need[rails::kCamera][rails::kMmcx] = s.need[rails::kCamera][rails::kMx] = 0u;
    assert(rails::highest(s, rails::kMmcx) == 128u && rails::highest(s, rails::kMx) == 0u);
}

static void testCorners() {
    for (uint32_t i = 0; i < kCornerCount; ++i) {
        const Corner &c = kCorners[i];
        const double core = 19.2 * (c.coreL + c.coreAlpha / 65536.0), ctl = 19.2 * (c.ctlL + c.ctlAlpha / 65536.0);
        assert(core > 2.0 * c.coreMhz - 0.1 && core < 2.0 * c.coreMhz + 0.1);
        assert(ctl > c.ctlMhz - 0.1 && ctl < c.ctlMhz + 0.1);
        if (i) assert(c.coreMhz > kCorners[i - 1].coreMhz && c.level > kCorners[i - 1].level);
    }
}

static uint64_t frameCycles(uint32_t w, uint32_t h, bool encoder) {
    const uint64_t blocks = static_cast<uint64_t>((w + 15u) / 16u) * ((h + 15u) / 16u);
    return workCycles(encoder ? 0u : blocks, encoder ? blocks : 0u, 1u);
}

// Plays `fps` pictures a second for `ms`; a core slower than that finishes only what it can.
static uint32_t play(ScaleState &s, uint32_t &t, uint64_t &cycles, uint64_t &bits, uint32_t w, uint32_t h, uint32_t fps, uint32_t mbit, uint32_t ms, uint32_t now, bool encoder = false) {
    for (uint32_t end = t + ms; t < end;) {
        t += kScaleTickMs;
        uint64_t work = frameCycles(w, h, encoder) * fps * kScaleTickMs / 1000u;
        const uint64_t room = static_cast<uint64_t>(kCorners[now].coreMhz) * 1000u * kScaleTickMs;
        if (work > room) work = room;
        cycles += work; bits += static_cast<uint64_t>(mbit) * 1000u * kScaleTickMs;
        now = scaleStep(s, t, cycles, bits, now);
    }
    return now;
}

static void testScale() {
    struct { uint32_t w, h, fps, mbit, corner; } const films[] = {
        {1280, 720, 30, 5, 0}, {1920, 1080, 30, 10, 0}, {1920, 1080, 60, 20, 0}, {3840, 2160, 30, 40, 1}, {3840, 2160, 60, 60, 4}, {1920, 1080, 30, 80, 4}};
    for (const auto &f : films) {
        ScaleState s = {}; uint32_t t = 0xfffff000u, now = kTopCorner; uint64_t cycles = 5, bits = 7;
        t = 1000u;
        (void)scaleStep(s, t, cycles, bits, now);
        now = play(s, t, cycles, bits, f.w, f.h, f.fps, f.mbit, 1000u, now);
        assert(now == kTopCorner);                                                     // the first second at the full rate
        now = play(s, t, cycles, bits, f.w, f.h, f.fps, f.mbit, 4000u, now);
        if (now != f.corner) std::printf("%ux%u@%u: %u, not %u (need %u)\n", f.w, f.h, f.fps, now, f.corner, s.needMhz);
        assert(now == f.corner);
        // As fast as it goes (an export): the full rate within two ticks.
        now = play(s, t, cycles, bits, 3840, 2160, 500, 100, 2u * kScaleTickMs, now);
        assert(now == kTopCorner);
        now = play(s, t, cycles, bits, 3840, 2160, 500, 100, 5000u, now);
        assert(now == kTopCorner);
    }
    ScaleState s = {}; uint32_t t = 0u, now = kTopCorner; uint64_t cycles = 0, bits = 0;   // a camera picture being encoded
    (void)scaleStep(s, t, cycles, bits, now);
    assert(play(s, t, cycles, bits, 1280, 720, 30, 4, 4000u, now, true) == 0u);
    assert(scaleStep(s, t + 1u, cycles, bits, 3u) == 3u);                              // too soon: nothing changes
}

int main() {
    testRails(); testCorners(); testScale();
    std::puts("rails_video_host_test: OK");
}
