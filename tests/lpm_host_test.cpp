// SPDX-License-Identifier: BSD-2-Clause-Patent
// Real-source Mac host unit tests for OPD2515 B5 Deep Sleep & DDR/LLCC policy (Opd2515LpmProto.h).
#include <cstdio>
#include <cstdlib>
#include "Opd2515LpmProto.h"

using namespace opd2515_lpm;

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        std::exit(1); \
    } \
} while (0)

static void testPsciOsiSelection() {
    uint64_t pops[8];
    const uint64_t now = 1000000ULL;
    const uint64_t resCl5 = 9144ULL;
    const uint64_t resSs3 = 10150ULL;
    for (int i = 0; i < 8; ++i) pops[i] = now + 20000ULL;

    // OSI disabled or mode < 2 -> always C4 (1).
    CHECK(selectPsciOsiState(3u, false, true, 0x3fu, 0xc0u, 0xffu, pops, now, resCl5, resSs3) == 1u);
    CHECK(selectPsciOsiState(1u, true,  true, 0x3fu, 0xc0u, 0xffu, pops, now, resCl5, resSs3) == 1u);

    // Partial cluster0 idle -> C4 (not last man!).
    CHECK(selectPsciOsiState(2u, true, false, 0x3fu, 0xc0u, 0x1fu, pops, now, resCl5, resSs3) == 1u);
    // All 6 Perf CPUs idle -> CL5 (2).
    CHECK(selectPsciOsiState(2u, true, false, 0x3fu, 0xc0u, 0x3fu, pops, now, resCl5, resSs3) == 2u);
    // One Perf CPU waking in 5000 us (< 9144 us) -> C4 (1).
    pops[2] = now + 5000ULL;
    CHECK(selectPsciOsiState(2u, true, false, 0x3fu, 0xc0u, 0x3fu, pops, now, resCl5, resSs3) == 1u);
    pops[2] = now + 20000ULL;

    // Cluster1 (Prime, cpu6..7) only -> CL5 when both idle, even if cluster0 awake.
    CHECK(selectPsciOsiState(2u, true, true, 0x3fu, 0xc0u, 0x40u, pops, now, resCl5, resSs3) == 1u);
    CHECK(selectPsciOsiState(2u, true, true, 0x3fu, 0xc0u, 0xc0u, pops, now, resCl5, resSs3) == 2u);

    // Incomplete cluster mask seen (e.g. only 1 prime CPU seen during boot) -> refuse CL5.
    CHECK(selectPsciOsiState(2u, true, true, 0x3fu, 0x40u, 0x40u, pops, now, resCl5, resSs3) == 1u);

    // SS3 requires mode >= 3, all 8 CPUs idle, and min_pop >= 10150 us.
    CHECK(selectPsciOsiState(3u, true, true, 0x3fu, 0xc0u, 0xc0u, pops, now, resCl5, resSs3) == 2u);
    CHECK(selectPsciOsiState(3u, true, true, 0x3fu, 0xc0u, 0xffu, pops, now, resCl5, resSs3) == 3u);
    // One Perf CPU waking in 9500 us (>= CL5, < SS3) -> drops to CL5 (2).
    pops[0] = now + 9500ULL;
    CHECK(selectPsciOsiState(3u, true, true, 0x3fu, 0xc0u, 0xffu, pops, now, resCl5, resSs3) == 2u);
}

static void testDdrFloorsAnd4cc() {
    auto d0 = clampDdrSleepPair(0u);
    CHECK(d0.mcKbps == 0u && d0.shKbps == 0u);
    auto d1 = clampDdrSleepPair(1000000u); // clamped to 2188800 MC0, 4512000 SH0
    CHECK(d1.mcKbps == kDdrMinSleepMcKbps && d1.shKbps == kDdrMinSleepShKbps);
    auto d2 = clampDdrSleepPair(8171875u);
    CHECK(d2.mcKbps == 8171875u && d2.shKbps == 8171875u);

    CHECK(!isLitDdrVoteAllowed(4800000u, 0u)); // refused before SwapEnd
    CHECK(!isLitDdrVoteAllowed(2500000u, 5u)); // refused below min LLCC OPP
    CHECK(isLitDdrVoteAllowed(4512000u, 1u));
    CHECK(isLitDdrVoteAllowed(16500000u, 1u));
    CHECK(!isLitDdrVoteAllowed(99999999u, 1u));

    // 'apss' = 0x73737061 LE
    CHECK(isPrintable4cc(0x73737061u));
    CHECK(isPrintable4cc(0x20726464u)); // 'ddr '
    CHECK(!isPrintable4cc(0u));
    CHECK(!isPrintable4cc(0xffffffffu));
    CHECK(!isPrintable4cc(0x00737061u));
    CHECK(qtimerTicksToMs(19200000ULL) == 1000ULL);
}

static void testDarkGrid() {
    // Pollers started at different times and with different multiples meet on the same grid.
    for (uint64_t t = 12345u; t < 12345u + 600u; ++t) {
        for (uint32_t mult = 1u; mult <= 2u; ++mult) {
            const uint32_t d = darkGridDelayMs(t, mult);
            CHECK(d >= kDarkMinDelayMs && d <= kDarkGridMs * mult + 1u);
            CHECK((t + d) % (kDarkGridMs * mult) == 0u);
        }
    }
    CHECK(darkGridDelayMs(59u, 1u) == 31u); // 1 ms before the grid: take the next point, never spin
    CHECK(darkGridDelayMs(60u, 0u) == 30u);
    // Every gap must leave room for the CL5 minimum residency.
    CHECK(kDarkGridMs * 1000u > 3u * kResCl5Us);
}

static void testQuiet() {
    QuietState st = {};
    CHECK(!quietStep(st, 5000u, 0u, false, false));            // starts as "something is going on"
    CHECK(!quietStep(st, 5990u, 50u, false, false));
    CHECK(quietStep(st, 6000u, 50u, false, false));
    CHECK(quietStep(st, 6016u, 800u, false, false));           // one short job does not end it
    CHECK(!quietStep(st, 6032u, 950u, false, false));          // a core busy for a whole tick does
    uint64_t t = 6032u;
    unsigned n = 0u;
    do { t += 12u; ++n; } while (!quietStep(st, t, 50u, false, false) && n < 1000u);
    CHECK(t - 6032u >= kQuietLoadMs && t - 6032u < kQuietLoadMs + 200u);
    CHECK(!quietStep(st, t + 12u, 50u, true, false));          // input: at once, back after a second
    CHECK(!quietStep(st, t + 900u, 50u, false, false) && quietStep(st, t + 1012u, 50u, false, false));
    CHECK(!quietStep(st, t + 1024u, 50u, false, true));        // display off has its own grid
    n = 0u;
    t += 5000u;
    (void)quietStep(st, t, 0u, false, false);
    while (quietStep(st, t += 12u, 600u, false, false) && n < 1000u) ++n;
    CHECK(n < 16u);                                            // lasting load below a full core ends it too
    CHECK(gridDelayMs(15u, 16u) == 17u && gridDelayMs(16u, 16u) == 16u);
}

static void testDarkMode() {
    DarkModeState st = {};
    CHECK(darkModeStep(st, false, 1u, 2u) == -1);
    CHECK(darkModeStep(st, true, 1u, 2u) == 2);   // enter: C4 -> CL5
    CHECK(darkModeStep(st, true, 2u, 2u) == -1);  // steady
    CHECK(darkModeStep(st, false, 2u, 2u) == 1);  // wake: back to C4
    CHECK(darkModeStep(st, true, 1u, 3u) == 3);
    CHECK(darkModeStep(st, false, 2u, 3u) == 1);  // kernel stepped SS3 down to CL5
    CHECK(darkModeStep(st, true, 1u, 3u) == 3);
    CHECK(darkModeStep(st, false, 0u, 3u) == -1); // USB host took WFI meanwhile: do not touch
    CHECK(darkModeStep(st, true, 0u, 2u) == -1);  // WFI held by USB host: never raised
    CHECK(darkModeStep(st, false, 0u, 2u) == -1);
    CHECK(darkModeStep(st, true, 1u, 1u) == -1);  // grid only
    CHECK(darkModeStep(st, false, 1u, 0u) == -1);
}

int main() {
    testPsciOsiSelection();
    testDdrFloorsAnd4cc();
    testDarkGrid();
    testDarkMode();
    testQuiet();
    std::printf("lpm_host_test: ALL PASS (4/4 suites)\n");
    return 0;
}
