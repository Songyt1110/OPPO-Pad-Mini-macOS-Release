// SPDX-License-Identifier: BSD-2-Clause-Patent
// The display's colour matrix (PCC, one per half of the picture): what macOS's compositor asks for (Night Shift, True Tone, white point) and an
// extra dimming, as three gains. No kernel dependency: tests/colour_host_test.cpp builds this file.
#pragma once
#include <stdint.h>

namespace opd2515_colour {

constexpr uint32_t kOne = 0x8000u;        // 1.0 in the block's registers (15 fraction bits)
constexpr uint32_t kFloor = kOne / 10u;   // nothing makes the picture unreadable
struct Gains { uint32_t r, g, b; };
inline bool same(const Gains &a, const Gains &b) { return a.r == b.r && a.g == b.g && a.b == b.b; }
inline bool neutral(const Gains &a) { return a.r == kOne && a.g == kOne && a.b == kOne; }

// The compositor's matrix is meant for linear light, the block sees the picture's coded values: x -> x^(1/2.2). Squares the way up from a table
// of 33 points and interpolates; exact at 0 and 1, at most 0.3 % off above 0.1.
inline uint32_t encode(uint32_t lin) {
    if (lin >= kOne) return kOne;
    static constexpr uint16_t k[33] = {
            0,  6781,  9292, 11173, 12734, 14093, 15311, 16422, 17450, 18409, 19312,
        20167, 20981, 21758, 22504, 23221, 23912, 24580, 25227, 25855, 26465, 27058,
        27636, 28201, 28751, 29290, 29817, 30333, 30838, 31334, 31821, 32299, 32768 };
    const uint32_t i = lin >> 10, f = lin & 1023u;
    if (i == 0u) {   // steep near black: one more table for the first step
        static constexpr uint16_t s[9] = {0, 2635, 3611, 4342, 4948, 5477, 5950, 6382, 6781};
        const uint32_t j = f >> 7, h = f & 127u;
        return s[j] + ((s[j + 1] - s[j]) * h + 64u) / 128u;
    }
    return k[i] + ((k[i + 1] - k[i]) * f + 512u) / 1024u;
}

// m: rows = red, green, blue output; columns = inputs; signed, 1.0 = 1 << 16, linear light. The white point and all greys come out exactly; the
// matrix's (small) crosstalk between the colours is not reproduced, because it would be wrong in coded values anyway.
inline Gains fromMatrix(const int32_t m[3][3]) {
    uint32_t v[3];
    for (int i = 0; i < 3; ++i) {
        int64_t sum = static_cast<int64_t>(m[i][0]) + m[i][1] + m[i][2];
        if (sum < 0) sum = 0;
        if (sum > 0x10000) sum = 0x10000;
        v[i] = encode(static_cast<uint32_t>(sum >> 1));
    }
    return { v[0], v[1], v[2] };
}

// Nine signed 32.32 numbers: is this a colour correction near "nothing"? Everything else is ignored.
inline bool plausible(const int64_t *m) {
    for (int i = 0; i < 9; ++i) {
        const int64_t limit = i % 4 == 0 ? (3LL << 31) : (1LL << 31);   // 1.5 on the diagonal, 0.5 beside it
        if (m[i] > limit || m[i] < (i % 4 == 0 ? 0 : -limit)) return false;
    }
    return true;
}

// A colour temperature as the stock system sets it on this panel (gains in coded values, one per 0x8000); between the points straight lines.
constexpr uint32_t kNeutralK = 6940u, kWarmestK = 2610u;
inline Gains fromKelvin(uint32_t k) {
    static constexpr struct { uint16_t k, r, g, b; } t[] = {
        {2610, 0x8000, 0x5f5c, 0x3333}, {3275, 0x8000, 0x699a, 0x45c3}, {3601, 0x8000, 0x6d71, 0x4d71}, {4290, 0x8000, 0x73d7, 0x5c29},
        {5028, 0x8000, 0x78f6, 0x68f6}, {5864, 0x8000, 0x7ccd, 0x73f8}, {6423, 0x8000, 0x7ed9, 0x7a5e}, {6940, 0x8000, 0x8000, 0x8000} };
    constexpr uint32_t n = sizeof(t) / sizeof(t[0]);
    if (k == 0u || k >= t[n - 1u].k) return { kOne, kOne, kOne };
    if (k <= t[0].k) return { t[0].r, t[0].g, t[0].b };
    uint32_t i = 1u;
    while (k > t[i].k) ++i;
    const uint32_t d = t[i].k - t[i - 1u].k, x = k - t[i - 1u].k;
    auto mix = [d, x](uint32_t a, uint32_t b) { return a + ((b - a) * x + d / 2u) / d; };   // the table only rises
    return { mix(t[i - 1u].r, t[i].r), mix(t[i - 1u].g, t[i].g), mix(t[i - 1u].b, t[i].b) };
}

inline Gains both(const Gains &a, const Gains &b) {
    auto mul = [](uint32_t x, uint32_t y) { return static_cast<uint32_t>((static_cast<uint64_t>(x) * y) >> 15); };
    return { mul(a.r, b.r), mul(a.g, b.g), mul(a.b, b.b) };
}

// percent of the light that is left (0 or 100 = all), on top of the gains.
inline Gains dimmed(const Gains &g, uint32_t percent) {
    const uint32_t d = percent == 0u || percent >= 100u ? kOne : encode(percent * kOne / 100u);
    auto one = [d](uint32_t v) { const uint32_t x = static_cast<uint32_t>((static_cast<uint64_t>(v) * d) >> 15); return x < kFloor ? kFloor : x; };
    return { one(g.r), one(g.g), one(g.b) };
}

}  // namespace opd2515_colour
