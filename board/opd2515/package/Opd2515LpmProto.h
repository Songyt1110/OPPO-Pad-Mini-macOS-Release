// SPDX-License-Identifier: BSD-2-Clause-Patent
// Zero-kernel-dependency protocol & policy core for OPD2515 B5 Deep Sleep (CL5/SS3) & DDR/LLCC scaling.
// Shared directly between Opd2515Lpm.cpp (kernel) and tests/lpm_host_test.cpp (Gate C).
// Verified against capture/live.dts, qcom_lpm.ko, and capture/groundtruth/thermal_power/cmd_db.txt.
#ifndef OPD2515_LPM_PROTO_H
#define OPD2515_LPM_PROTO_H

#include <stdbool.h>
#include <stdint.h>

namespace opd2515_lpm {

// ---------------------------------------------------------------------------
// 1. Hardware read-only sleep-stats addresses (capture/live.dts)
// ---------------------------------------------------------------------------
constexpr uint64_t kRpmhStatsPhys      = 0x0c3f0000ULL; // qcom,rpmh-stats-v4 (size 0x400)
constexpr uint32_t kRpmhStatsSize      = 0x400u;
constexpr uint64_t kCpussSleepPhys     = 0x18870000ULL; // qcom,cpuss-sleep-stats-v6 (size 0x4000)
constexpr uint32_t kCpussSleepSize     = 0x4000u;
constexpr uint64_t kSysPmVxPhys        = 0x0c320000ULL; // qcom,sys-pm-violators (size 0x400)
constexpr uint32_t kSysPmVxSize        = 0x400u;
constexpr uint32_t kQtimerHz           = 19200000u;     // 19.2 MHz always-on arch timer

// ---------------------------------------------------------------------------
// 2. PSCI CPU_SUSPEND OSI state selection (matches 0014-opd2515-psci-cpu-idle.patch)
// ---------------------------------------------------------------------------
constexpr uint32_t kPsciMaxCpus        = 8u;
constexpr uint32_t kPsciStateC4        = 0x00000004u;
constexpr uint32_t kPsciStateCl5       = 0x01000054u; // cluster-pd0 / cluster-pd1 (level 1)
constexpr uint32_t kPsciStateSs3       = 0x0200b354u; // cluster-pd2 (level 2, do NOT OR with CL5!)

constexpr uint32_t kResC4PerfUs        = 560u;
constexpr uint32_t kResC4PrimeUs       = 686u;
constexpr uint32_t kResCl5Us           = 9144u;
constexpr uint32_t kResSs3Us           = 10150u;

constexpr uint32_t kCluster0Size       = 6u; // cpu@0..500 (Aff2=0)
constexpr uint32_t kCluster1Size       = 2u; // cpu@10000..10100 (Aff2=1)
constexpr uint32_t kAllCpusSize        = 8u;

static inline uint32_t popcount8(uint32_t m) {
    m &= 0xffu;
    uint32_t c = 0u;
    while (m) { m &= (m - 1u); ++c; }
    return c;
}

static inline uint64_t minPopForMask(uint32_t mask, const uint64_t nextPop[kPsciMaxCpus]) {
    uint64_t best = ~0ULL;
    for (uint32_t i = 0u; i < kPsciMaxCpus; ++i) {
        if ((mask & (1u << i)) != 0u && nextPop[i] < best) {
            best = nextPop[i];
        }
    }
    return best;
}

// Pure OSI last-man decision mirroring 0014-opd2515-psci-cpu-idle.patch.
// Caller has already verified cpu is C4-eligible and added cpu's bit into idleMask.
// Returns 1=C4, 2=CL5, 3=SS3.
static inline uint32_t selectPsciOsiState(uint32_t mode, bool osiEnabled, bool isPrime,
                                          uint32_t cl0Mask, uint32_t cl1Mask, uint32_t idleMask,
                                          const uint64_t nextPop[kPsciMaxCpus], uint64_t nowTicks,
                                          uint64_t resCl5Ticks, uint64_t resSs3Ticks) {
    if (!osiEnabled || mode < 2u) return 1u;
    const uint32_t allMask = (cl0Mask | cl1Mask) & 0xffu;
    if (mode >= 3u && popcount8(allMask) == kAllCpusSize && (idleMask & allMask) == allMask) {
        const uint64_t mp = minPopForMask(allMask, nextPop);
        if (mp > nowTicks && (mp - nowTicks) >= resSs3Ticks) {
            return 3u;
        }
    }
    const uint32_t clMask = isPrime ? (cl1Mask & 0xffu) : (cl0Mask & 0xffu);
    const uint32_t clNeed = isPrime ? kCluster1Size : kCluster0Size;
    if (popcount8(clMask) == clNeed && (idleMask & clMask) == clMask) {
        const uint64_t mp = minPopForMask(clMask, nextPop);
        if (mp > nowTicks && (mp - nowTicks) >= resCl5Ticks) {
            return 2u;
        }
    }
    return 1u;
}

// ---------------------------------------------------------------------------
// 3. DDR / LLCC paired safety floors (live.dts ddr-freq-table / llcc-freq-table)
// ---------------------------------------------------------------------------
constexpr uint32_t kDdrMinLitKbps      = 4512000u;  // LLCC min OPP 282 MHz @ buswidth=16
constexpr uint32_t kDdrMinSleepMcKbps  = 2188800u;  // DDR min OPP 547.2 MHz @ buswidth=4 (Android idle)
constexpr uint32_t kDdrMinSleepShKbps  = 4512000u;  // LLCC min OPP 282 MHz @ buswidth=16
constexpr uint32_t kDdrRestoreKbps     = 16500000u; // safe active high floor (AB=IB)
constexpr uint32_t kDdrMaxKbps         = 20832031u; // matches iceland max

struct DdrVotePair {
    uint32_t mcKbps;
    uint32_t shKbps;
};

// Clamp a requested sleep floor (when display is dark & in DSI ULPS).
// mcKbps == 0 means disabled (returns {0, 0}).
static inline DdrVotePair clampDdrSleepPair(uint32_t reqMcKbps) {
    if (reqMcKbps == 0u) return { 0u, 0u };
    uint32_t mc = reqMcKbps;
    if (mc < kDdrMinSleepMcKbps) mc = kDdrMinSleepMcKbps;
    if (mc > kDdrMaxKbps)        mc = kDdrMaxKbps;
    uint32_t sh = (mc < kDdrMinSleepShKbps) ? kDdrMinSleepShKbps : mc;
    return { mc, sh };
}

static inline bool isLitDdrVoteAllowed(uint32_t reqKbps, uint32_t swapAcceptedCount) {
    return swapAcceptedCount > 0u && reqKbps >= kDdrMinLitKbps && reqKbps <= kDdrMaxKbps;
}

// ---------------------------------------------------------------------------
// 4. rpmh-stats-v4 4CC helper (qcom_stats.c: stat_type is 4 printable ASCII chars)
// ---------------------------------------------------------------------------
static inline bool isPrintable4cc(uint32_t v) {
    if (v == 0u || v == 0xffffffffu) return false;
    for (uint32_t i = 0u; i < 4u; ++i) {
        const uint8_t c = static_cast<uint8_t>((v >> (i * 8u)) & 0xffu);
        if (c < 0x20u || c > 0x7eu) return false;
    }
    return true;
}

static inline uint64_t qtimerTicksToMs(uint64_t ticks) {
    return ticks / 19200ULL;
}

// ---------------------------------------------------------------------------
// 5. Dark idle: one shared wakeup grid for all board pollers while the display is off
// ---------------------------------------------------------------------------
// CL5 needs >= 9.144 ms with a whole cluster idle. Independent 4/8/12/15/30 ms pollers never
// leave such a gap, so while the display is off they all sleep until the same absolute-time grid.
// 30 ms keeps the existing screen-off power-key latency (50-120 ms taps).
constexpr uint32_t kDarkGridMs     = 30u;
constexpr uint32_t kDarkMinDelayMs = 2u;

static inline uint32_t gridDelayMs(uint64_t nowMs, uint32_t grid) {
    const uint32_t d = grid - static_cast<uint32_t>(nowMs % grid);
    return (d < kDarkMinDelayMs) ? (d + grid) : d;
}

static inline uint32_t darkGridDelayMs(uint64_t nowMs, uint32_t mult) {
    return gridDelayMs(nowMs, kDarkGridMs * (mult != 0u ? mult : 1u));
}

// The same with the display on while nothing happens: no input, no animation and idle processors for one second. Pollers then share a 16 ms
// grid. The first input, a fast sequence of frames or load on any core ends it with the governor's next tick (input wakes the governor).
constexpr uint32_t kQuietGridMs   = 16u;
constexpr uint32_t kQuietAfterMs  = 1000u; // after the last input or animation
constexpr uint32_t kQuietLoadMs   = 300u;  // after the last load
constexpr uint32_t kQuietAvgPm    = 250u;  // busiest core, per mille, averaged over about 16 ticks: single short jobs do not count
constexpr uint32_t kQuietFullPm   = 900u;  // a core busy for a whole tick is load at once

struct QuietState {
    uint64_t uiMs;   // last moment with input or animation
    uint64_t loadMs; // last moment with load
    uint32_t avgPm;
    bool     init;
};

static inline bool quietStep(QuietState &st, uint64_t nowMs, uint32_t busiestPm, bool uiBusy, bool off) {
    st.avgPm = (st.avgPm * 15u + (busiestPm > 1000u ? 1000u : busiestPm) + 8u) / 16u;
    if (!st.init || uiBusy || off) st.uiMs = nowMs;
    if (!st.init || st.avgPm >= kQuietAvgPm || busiestPm >= kQuietFullPm) st.loadMs = nowMs;
    st.init = true;
    return nowMs - st.uiMs >= kQuietAfterMs && nowMs - st.loadMs >= kQuietLoadMs;
}

// Decides the PSCI idle mode on dark-idle entry/exit. Returns the mode to set, or -1 for no change.
// Only C4 (1) is ever raised: WFI (USB host holds it) and a manually chosen mode are left alone.
struct DarkModeState {
    bool active;
    bool raised;
};

static inline int32_t darkModeStep(DarkModeState &st, bool want, uint32_t curMode, uint32_t deepMode) {
    if (want == st.active) return -1;
    st.active = want;
    if (want) {
        st.raised = (curMode == 1u && deepMode >= 2u);
        return st.raised ? static_cast<int32_t>(deepMode) : -1;
    }
    // The kernel may have stepped SS3 down to CL5 after repeated failures; still go back to C4.
    const bool restore = st.raised && curMode >= 2u;
    st.raised = false;
    return restore ? 1 : -1;
}

} // namespace opd2515_lpm

#endif // OPD2515_LPM_PROTO_H
