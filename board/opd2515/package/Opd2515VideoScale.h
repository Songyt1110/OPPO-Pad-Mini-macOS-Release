// SPDX-License-Identifier: BSD-2-Clause-Patent
// Clock levels of the video core and the choice between them.
// Rates and rail levels: OPPO's published sources for this tablet (oppo/sm8845_b_16.0_pad_mini): msm_vidc_alor.c (alor_clk_table) and
// videocc-canoe.c (rate_max, fixup for alor). Cycles per macroblock: msm_vidc_clock_iris4.c (one pipe).
#pragma once
#include <stdint.h>

namespace opd2515_video {

struct Corner {
    uint32_t coreMhz;            // mvs0 and mvs0b: PLL1 and PLL2, divided by 2
    uint32_t ctlMhz;             // mvs0c: PLL0
    uint32_t level;              // mmcx.lvl and mxc.lvl
    uint32_t coreL, coreAlpha;   // PLL1, PLL2 from 19.2 MHz
    uint32_t ctlL, ctlAlpha;     // PLL0
};
constexpr Corner kCorners[] = {
    {240u, 360u,  56u, 25u, 0x0000u, 18u, 0xc000u},
    {338u, 507u,  64u, 35u, 0x3555u, 26u, 0x6800u},
    {420u, 630u, 128u, 43u, 0xc000u, 32u, 0xd000u},
    {444u, 666u, 192u, 46u, 0x4000u, 34u, 0xb000u},
    {533u, 800u, 256u, 55u, 0x8555u, 41u, 0xaaabu},
};
constexpr uint32_t kCornerCount = sizeof(kCorners) / sizeof(kCorners[0]);
constexpr uint32_t kTopCorner = kCornerCount - 1u;

// Core cycles of what was done: Android counts 202..218 per 16x16 block decoding and twice 141..146 encoding, plus the firmware's own work.
inline uint64_t workCycles(uint64_t blocksDecoded, uint64_t blocksEncoded, uint64_t pictures) {
    return blocksDecoded * 218u + blocksEncoded * 300u + pictures * 50000u;
}

constexpr uint32_t kScaleTickMs  = 250u;
constexpr uint32_t kDownAfterMs  = 1000u;   // less wanted for this long
constexpr uint32_t kLoadPercent  = 70u;     // of a level's rate, at most: a picture must also be ready in time
constexpr uint32_t kFullPercent  = 85u;     // the level is the limit (a file being converted, a bigger picture): straight to the top
constexpr uint32_t kMhzPerMbit   = 5u;      // entropy decoding, the most expensive codec (VP9: 90 Mbit/s at 444 MHz)

struct ScaleState {
    uint64_t cycles, bits;
    uint32_t atMs, lessSinceMs;
    uint32_t needMhz;
    bool     init, less;
};

inline void scaleRestart(ScaleState &s) { s = {}; }

// Every kScaleTickMs while the core is on; `cycles` and `bits` only ever grow. Returns the level to run at.
inline uint32_t scaleStep(ScaleState &s, uint32_t nowMs, uint64_t cycles, uint64_t bits, uint32_t now) {
    if (now > kTopCorner) now = kTopCorner;
    if (!s.init) {
        s = {};
        s.init = true;
        s.atMs = nowMs; s.cycles = cycles; s.bits = bits;
        return now;
    }
    const uint32_t dt = nowMs - s.atMs;
    if (dt < kScaleTickMs / 2u) return now;
    const uint64_t vpp = (cycles - s.cycles) / dt / 1000u;                // MHz
    const uint64_t vsp = (bits - s.bits) * kMhzPerMbit / dt / 1000u;      // Mbit/s times MHz per Mbit/s
    s.atMs = nowMs; s.cycles = cycles; s.bits = bits;
    s.needMhz = static_cast<uint32_t>(vpp > vsp ? vpp : vsp);
    uint32_t want = 0u;
    while (want < kTopCorner && kCorners[want].coreMhz * kLoadPercent / 100u < s.needMhz) ++want;
    if (s.needMhz * 100u >= kCorners[now].coreMhz * kFullPercent) want = kTopCorner;
    if (want >= now) { s.less = false; return want; }
    if (!s.less) { s.less = true; s.lessSinceMs = nowMs; return now; }
    if (nowMs - s.lessSinceMs < kDownAfterMs) return now;
    s.less = false;
    return want;
}

} // namespace opd2515_video
