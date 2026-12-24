// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// L0.2 Closed-Loop 12ms 2nd-Order RC Thermal-Power-Frequency Digital Twin Simulator.
//
// Directly `#include`s production `board/opd2515/package/Opd2515PowerProto.h` (zero copied code!)
// and drives the REAL production `ThermalDomainCap`, `shellGearStep`, `kShellCpuCap100Khz`,
// `diePressureStepProfile`, `ThermalShutdownTracker`, `cpuGovStep`, and `gpuDcvsStep`
// over 180s CPU multi-core, 180s GPU ALU, 210s dual burn, intermittent UI, and runaway
// thermal shutdown fault workloads using a calibrated 2-node (Die <-> Shell <-> Ambient) RC plant.

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "../board/opd2515/package/Opd2515PowerProto.h"

using namespace opd2515_power;

namespace {

// Representative SM8845P Perf & Prime OPP tables (kHz) and 1-based GPU OPP table (MHz),
// matching Opd2515PowerProto.h (`gpuOppForMhz` & `gpuDcvsStep` index 1..kMaxGpuOpp).
static constexpr ScmiPerfLevel kPerfOpps[] = {
    { 0u,  556800u }, { 1u,  748800u }, { 2u,  960000u }, { 3u, 1171200u },
    { 4u, 1382400u }, { 5u, 1612800u }, { 6u, 1843200u }, { 7u, 2073600u },
    { 8u, 2304000u }, { 9u, 2534400u }, {10u, 2764800u }, {11u, 2995200u },
    {12u, 3225600u }, {13u, 3456000u }, {14u, 3628800u },
};
static constexpr uint32_t kNumPerfOpps = sizeof(kPerfOpps) / sizeof(kPerfOpps[0]);

static constexpr ScmiPerfLevel kPrimeOpps[] = {
    { 0u,  806400u }, { 1u, 1056000u }, { 2u, 1324800u }, { 3u, 1612800u },
    { 4u, 1881600u }, { 5u, 2150400u }, { 6u, 2419200u }, { 7u, 2688000u },
    { 8u, 2995200u }, { 9u, 3264000u }, {10u, 3532800u }, {11u, 3801600u },
};
static constexpr uint32_t kNumPrimeOpps = sizeof(kPrimeOpps) / sizeof(kPrimeOpps[0]);

// 1-based Adreno 829 (SM8845P) GPU OPP table (index 0 unused/sentinel, 1..17 = 195..1225 MHz),
// aligned bit-for-bit with production `board/opd2515/package/Opd2515GpuProbe.cpp::kAlorGpuOpps`
// and stock OPD2515 DTS (`qcom,gpu-freq`). Cross-checked by `scripts/audit_oppo_dts_specs.py`.
static constexpr uint32_t kGpuOppsMhz[] = {
    0u,
    195u, 301u, 403u, 500u, 589u, 646u, 714u, 732u,
    795u, 826u, 891u, 925u, 975u, 1025u, 1075u, 1150u, 1225u,
};
static constexpr uint32_t kMaxGpuOpp = (sizeof(kGpuOppsMhz) / sizeof(kGpuOppsMhz[0])) - 1u;

struct RcThermalPlant {
    double cDie     = 1.20;   // J/C (aligned with scripts/calibrate_thermal_model.py REFERENCE_MODEL)
    double rDieSh   = 6.64;   // C/W (fitted die-to-vapor-chamber thermal resistance)
    double cShell   = 109.1;  // J/C (fitted 8.8" chassis thermal capacitance, 0.5C RMS)
    double rShAmb   = 2.30;   // C/W (fitted chassis-to-ambient thermal resistance)
    double tAmb     = 26.0;   // C
    double tDie     = 36.0;
    double tShell   = 31.0;

    void step(double socPowerW, double dtSec) {
        const double qDs = (tDie - tShell) / rDieSh;
        const double qSa = (tShell - tAmb) / rShAmb;
        tDie   += ((socPowerW - qDs) / cDie) * dtSec;
        tShell += ((qDs - qSa) / cShell) * dtSec;
    }
};

double estimateCpuClusterPowerW(double mhz, double maxMhz, double util01, double maxPowerW) {
    const double r = (mhz > 0.0) ? (mhz / maxMhz) : 0.0;
    return util01 * maxPowerW * std::pow(r, 2.35) + 0.08;
}

double estimateGpuPowerW(double mhz, double util01) {
    const double r = (mhz > 0.0) ? (mhz / 1225.0) : 0.0;
    return util01 * 9.8 * std::pow(r, 2.25) + (util01 > 0.01 ? 0.25 : 0.02);
}

struct SimWorkload {
    const char *name;
    uint32_t    durationSec;
    double      perfUtil;
    double      primeUtil;
    double      gpuUtil;
    bool        intermittentUi;
};

struct SimMetrics {
    double   avgPowerW;
    double   maxDieC;
    double   maxShellC;
    double   avgPerfMhz;
    double   avgPrimeMhz;
    double   avgGpuMhz;
    double   gpuMhzStdDev;
    double   computeScore;
    uint8_t  shutdownReason;
    uint32_t gpuDropTransitions;
};

static uint32_t floorGpuOppForMhz(uint32_t capMhz) {
    uint32_t best = 1u;
    for (uint32_t i = 1u; i <= kMaxGpuOpp; ++i) {
        if (kGpuOppsMhz[i] <= capMhz) best = i;
    }
    return best;
}

SimMetrics runClosedLoopSim(uint8_t profile, const SimWorkload &wl, RcThermalPlant plant = {}) {
    const ThermalPolicyParams &pol = thermalPolicyParams(profile);

    ThermalDomainCap perfCap = {};
    ThermalDomainCap primeCap = {};
    perfCap.init(kNumPerfOpps - 1u, 3u);
    primeCap.init(kNumPrimeOpps - 1u, 2u);

    CpuGovConfig perfCfg = { 125u, 4u, 7u, kNumPerfOpps - 1u, kNumPerfOpps - 1u, false, pol.boostMaxTempDeciC, true, 125u, 2u };
    CpuGovConfig primeCfg = { 125u, 3u, 5u, kNumPrimeOpps - 2u, kNumPrimeOpps - 1u, true, pol.boostMaxTempDeciC, true, 125u, 2u };
    CpuGovDomainState perfGov = {};
    CpuGovDomainState primeGov = {};
    perfGov.curIdx = 6u;
    primeGov.curIdx = 4u;

    GpuDcvsState gpuSt = {};
    gpuSt.init(12u, kMaxGpuOpp, 5u);

    ThermalShutdownTracker shut = {};
    shut.init();

    int32_t shellGear = 0;
    uint8_t diePress = 0u;
    uint32_t curGpuOpp = 12u;
    uint32_t prevGpuOpp = curGpuOpp;
    uint32_t gpuDrops = 0u;

    constexpr double kTickSec = 0.012; // real 12 ms governor loop
    const uint32_t totalTicks = static_cast<uint32_t>(wl.durationSec / kTickSec);

    double sumPower = 0.0;
    double sumPerfMhz = 0.0;
    double sumPrimeMhz = 0.0;
    double sumGpuMhz = 0.0;
    double sumGpuMhzSq = 0.0;
    double maxDie = plant.tDie;
    double maxShell = plant.tShell;

    for (uint32_t tick = 0u; tick < totalTicks; ++tick) {
        const uint64_t nowMs = static_cast<uint64_t>(tick) * 12ULL;
        const bool isBase100ms = ((tick % 8u) == 0u);

        double uPerf  = wl.perfUtil;
        double uPrime = wl.primeUtil;
        double uGpu   = wl.gpuUtil;
        bool uiActive = false;
        if (wl.intermittentUi) {
            const bool burst = ((tick * 12u) % 6000u) < 2000u;
            uPerf  = burst ? 0.55 : 0.08;
            uPrime = burst ? 0.35 : 0.02;
            uGpu   = burst ? 0.45 : 0.03;
            uiActive = burst;
        }

        const int32_t dieDeciC   = static_cast<int32_t>(plant.tDie * 10.0);
        const int32_t shellDeciC = static_cast<int32_t>(plant.tShell * 10.0) + pol.shellOffsetDeciC;

        // 1. Production emergency shutdown tracker
        shut.stepDie(dieDeciC);

        // 2. Production shell gear & die pressure
        if (isBase100ms) {
            shellGear = shellGearStep(shellGear, shellDeciC);
            diePress  = diePressureStepProfile(dieDeciC, diePress, pol);
        }
        const uint8_t shellPress = shellGearPressure(shellGear);

        // 3. Production CPU predictive + step-trip thermal cap + Stage 2 shell CPU cap
        perfCap.step20ms(dieDeciC, isBase100ms, nowMs, pol.dieSoftDeciC, pol.dieCoolDeciC, pol.dieHotDeciC);
        primeCap.step20ms(dieDeciC, isBase100ms, nowMs, pol.dieSoftDeciC, pol.dieCoolDeciC, pol.dieHotDeciC);

        uint32_t shellPerfCap = kNumPerfOpps - 1u;
        uint32_t shellPrimeCap = kNumPrimeOpps - 1u;
        if (shellGear > 0 && shellGear < static_cast<int32_t>(kShellGearCount)) {
            if (kShellCpuCap100Khz[0][shellGear] > 0u) {
                shellPerfCap = scmiLevelAtMostKhz(kPerfOpps, kNumPerfOpps, kShellCpuCap100Khz[0][shellGear] * 100u);
            }
            if (kShellCpuCap100Khz[1][shellGear] > 0u) {
                shellPrimeCap = scmiLevelAtMostKhz(kPrimeOpps, kNumPrimeOpps, kShellCpuCap100Khz[1][shellGear] * 100u);
            }
        }
        uint32_t effPerfCeil = perfCap.effectiveCeiling();
        uint32_t effPrimeCeil = primeCap.effectiveCeiling();
        if (uPerf > 0.85 && uPrime > 0.85) {
            if (pol.mcHotCapKhz[0] > 0u) {
                uint32_t c = scmiLevelAtMostKhz(kPerfOpps, kNumPerfOpps, pol.mcHotCapKhz[0]);
                if (c < effPerfCeil) effPerfCeil = c;
            }
            if (pol.mcHotCapKhz[1] > 0u) {
                uint32_t c = scmiLevelAtMostKhz(kPrimeOpps, kNumPrimeOpps, pol.mcHotCapKhz[1]);
                if (c < effPrimeCeil) effPrimeCeil = c;
            }
        }

        // Drive REAL production cpuGovStep() for both Perf and Prime clusters!
        const uint32_t perfBusyPm = static_cast<uint32_t>(uPerf * 1000.0 + 0.5);
        const uint32_t primeBusyPm = static_cast<uint32_t>(uPrime * 1000.0 + 0.5);
        const uint8_t effPressCpu = (diePress > shellPress) ? diePress : shellPress;
        const uint32_t curPerfIdx = cpuGovStep(
            kPerfOpps, kNumPerfOpps, perfCfg, perfGov,
            perfBusyPm, dieDeciC, effPerfCeil, shellPerfCap,
            effPressCpu, uiActive, shut.latchedReason != 0u);
        const uint32_t curPrimeIdx = cpuGovStep(
            kPrimeOpps, kNumPrimeOpps, primeCfg, primeGov,
            primeBusyPm, dieDeciC, effPrimeCeil, shellPrimeCap,
            effPressCpu, uiActive, shut.latchedReason != 0u);

        // 4. Drive REAL production gpuDcvsStep() with smooth 1-OPP thermalCapOpp + shell caps!
        constexpr uint64_t kSpanNs = 12000000ULL; // 12 ms tick
        const uint64_t gpuBusyNs = static_cast<uint64_t>(uGpu * static_cast<double>(kSpanNs));
        const uint8_t effPressGpu = pol.gpuDecoupleDie ? shellPress
                                                       : (diePress > shellPress ? diePress : shellPress);
        curGpuOpp = gpuDcvsStep(
            kGpuOppsMhz, gpuSt, gpuBusyNs, kSpanNs, uGpu > 0.05,
            uiActive, dieDeciC, isBase100ms, effPressGpu, nowMs,
            50u, pol.gpuPassiveDeciC, pol.gpuCoolDeciC, pol.gpuShellCapMhz, 0u);
        if (shellPress > 0u && shellPress < 4u && pol.gpuShellCapMhz[shellPress] > 0u) {
            uint32_t sc = floorGpuOppForMhz(pol.gpuShellCapMhz[shellPress]);
            if (curGpuOpp > sc) curGpuOpp = sc;
        }
        if (curGpuOpp < prevGpuOpp && tick > 500u) gpuDrops++;
        prevGpuOpp = curGpuOpp;

        // 5. Advance physical RC thermal plant
        const double perfMhz  = kPerfOpps[curPerfIdx].khz / 1000.0;
        const double primeMhz = kPrimeOpps[curPrimeIdx].khz / 1000.0;
        const double gpuMhz   = kGpuOppsMhz[curGpuOpp];

        const double pPerf  = estimateCpuClusterPowerW(perfMhz,  3628.8, uPerf,  6.2);
        const double pPrime = estimateCpuClusterPowerW(primeMhz, 3801.6, uPrime, 4.8);
        const double pGpu   = estimateGpuPowerW(gpuMhz, uGpu);
        const double pSoc   = pPerf + pPrime + pGpu;
        plant.step(pSoc, kTickSec);

        sumPower    += (pSoc + 1.1);
        sumPerfMhz  += perfMhz;
        sumPrimeMhz += primeMhz;
        sumGpuMhz   += gpuMhz;
        sumGpuMhzSq += gpuMhz * gpuMhz;
        if (plant.tDie > maxDie) maxDie = plant.tDie;
        if (plant.tShell > maxShell) maxShell = plant.tShell;
    }

    const double invN = 1.0 / static_cast<double>(totalTicks);
    const double avgGpu = sumGpuMhz * invN;
    const double varGpu = (sumGpuMhzSq * invN) - (avgGpu * avgGpu);
    const double avgPerf = sumPerfMhz * invN;
    const double avgPrime = sumPrimeMhz * invN;

    return SimMetrics{
        sumPower * invN,
        maxDie,
        maxShell,
        avgPerf,
        avgPrime,
        avgGpu,
        std::sqrt(varGpu > 0.0 ? varGpu : 0.0),
        (avgPerf * 6.0 + avgPrime * 2.0) / 1000.0 + (avgGpu / 1000.0) * 8.0,
        shut.latchedReason,
        gpuDrops,
    };
}

// One core at work: its hot spot follows the clock within tens of milliseconds, and the reading jumps. Fitted to a trace from the tablet (power mode
// "free", one thread of Cinebench, 2026-12-24): 68 C at 2.1 GHz, 80 C at 3.25 GHz, jumps of up to 7 C both ways, highest reading 87 C.
struct HotSpotResult { double topMhz, avgMhz, maxC, overShare; };
HotSpotResult runHotSpot(bool averaged, double gainC, const ThermalPolicyParams &pol) {
    ThermalDomainCap cap = {};
    const uint32_t top = scmiLevelAtMostKhz(kPrimeOpps, kNumPrimeOpps, 3436800u);
    cap.init(top, scmiLevelAtLeastKhz(kPrimeOpps, kNumPrimeOpps, kThermalCeilFloorKhz));
    double t = 61.0, sum = 0.0, maxC = 0.0, jump = 0.0, over = 0.0;
    uint32_t idx = top, seed = 2463534242u;
    constexpr uint32_t kTicks = 5000u;   // one minute
    for (uint32_t tick = 0u; tick < kTicks; ++tick) {
        const double r = tick < 50u ? 0.0 : kPrimeOpps[idx].khz / 3436800.0;   // idle first, then the load from one tick to the next
        t += (61.0 + gainC * std::pow(r, 2.35) - t) * (12.0 / 40.0);
        if (tick % 3u == 0u) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; jump = (seed % 1401u) / 100.0 - 7.0; }
        const double read = t + jump;
        cap.step20ms(static_cast<int32_t>(read * 10.0), (tick % 8u) == 0u, tick * 12ull, pol.dieSoftDeciC, pol.dieCoolDeciC, pol.dieHotDeciC, averaged);
        idx = cap.effectiveCeiling();
        sum += kPrimeOpps[idx].khz / 1000.0;
        if (read > maxC) maxC = read;
        if (read > pol.dieHotDeciC / 10.0) over += 1.0;
    }
    return { kPrimeOpps[top].khz / 1000.0, sum / kTicks, maxC, over / kTicks };
}

void testJumpingReadingIsNoTrend() {
    const ThermalPolicyParams &pol = thermalPolicyParams(kThermalProfileFree);
    // Settles at 83 C with the highest clock: below the 90 C where the ceiling begins, so there is nothing to take away.
    const HotSpotResult wasCool = runHotSpot(false, 21.7, pol), isCool = runHotSpot(true, 21.7, pol);
    // Would settle at 116 C: the limit holds as before. Only the very first rise out of idle is seen one tick (12 ms) later; it stays below the 105 C
    // where the firmware used to begin, and on the tablet the hardware limiter (95 C) stands behind it.
    const HotSpotResult wasHot = runHotSpot(false, 55.0, pol), isHot = runHotSpot(true, 55.0, pol);
    std::printf("  one core, 83 C : %.0f -> %.0f MHz, max %.1f -> %.1f C | 116 C: %.0f -> %.0f MHz, max %.1f -> %.1f C, over the limit %.1f -> %.1f %%\n",
                wasCool.avgMhz, isCool.avgMhz, wasCool.maxC, isCool.maxC, wasHot.avgMhz, isHot.avgMhz, wasHot.maxC, isHot.maxC,
                wasHot.overShare * 100.0, isHot.overShare * 100.0);
    std::fflush(stdout);
    assert(wasCool.avgMhz < wasCool.topMhz * 0.93);                    // the defect
    assert(isCool.avgMhz > isCool.topMhz * 0.99 && isCool.maxC < 90.0);
    assert(isHot.maxC < 105.0 && isHot.overShare <= wasHot.overShare + 0.002);
    assert(isHot.avgMhz >= wasHot.avgMhz * 0.98);
}

void testAllStandardWorkloadsAndShutdownFault() {
    const SimWorkload kCpu180  = { "cpu_multi_180s", 180u, 1.0,  1.0,  0.0,  false };
    const SimWorkload kGpu180  = { "gpu_alu_180s",   180u, 0.10, 0.05, 1.0,  false };
    const SimWorkload kDual210 = { "dual_burn_210s", 210u, 0.90, 0.90, 0.95, false };
    const SimWorkload kUi120   = { "ui_intermittent",120u, 0.0,  0.0,  0.0,  true  };

    // 1. CPU Multi-Core 180s
    const SimMetrics cpuBal  = runClosedLoopSim(kThermalProfileBalanced, kCpu180);
    const SimMetrics cpuPerf = runClosedLoopSim(kThermalProfilePerf,     kCpu180);
    assert(cpuBal.shutdownReason == 0u && cpuPerf.shutdownReason == 0u);
    assert(cpuBal.maxDieC < 105.0 && cpuPerf.maxDieC < 110.0);
    assert(cpuBal.avgPowerW <= cpuPerf.avgPowerW);
    assert(cpuPerf.computeScore >= cpuBal.computeScore);

    // 2. GPU ALU 180s (driven by REAL production gpuDcvsStep)
    const SimMetrics gpuBal  = runClosedLoopSim(kThermalProfileBalanced, kGpu180);
    const SimMetrics gpuPerf = runClosedLoopSim(kThermalProfilePerf,     kGpu180);
    const SimMetrics gpuLeg  = runClosedLoopSim(kThermalProfileLegacy,   kGpu180);
    assert(gpuBal.shutdownReason == 0u && gpuPerf.shutdownReason == 0u);
    assert(gpuBal.maxDieC < 105.0 && gpuPerf.maxDieC < 110.0);
    assert(gpuPerf.avgGpuMhz >= gpuBal.avgGpuMhz);
    assert(gpuBal.avgPowerW <= gpuPerf.avgPowerW);
    assert(gpuBal.gpuMhzStdDev < 220.0);
    assert(gpuPerf.avgGpuMhz >= gpuLeg.avgGpuMhz);

    // 3. Dual Burn 210s
    const SimMetrics dualBal  = runClosedLoopSim(kThermalProfileBalanced, kDual210);
    const SimMetrics dualPerf = runClosedLoopSim(kThermalProfilePerf,     kDual210);
    assert(dualBal.shutdownReason == 0u && dualPerf.shutdownReason == 0u);
    assert(dualBal.maxDieC < 115.0 && dualPerf.maxDieC < 118.0);
    assert(dualBal.maxShellC < 50.0 && dualPerf.maxShellC < 52.0);
    assert(dualBal.avgPowerW <= dualPerf.avgPowerW + 0.3);

    // 4. Intermittent UI touch/scroll workload
    const SimMetrics uiBal = runClosedLoopSim(kThermalProfileBalanced, kUi120);
    assert(uiBal.shutdownReason == 0u);
    assert(uiBal.maxDieC < 75.0 && uiBal.maxShellC < 38.0);
    assert(uiBal.avgPowerW < 6.0);

    // 5. Negative safety test: external thermal runaway / stuck heat soak where even floor OPP
    //    cannot cool die below 120 C MUST latch ThermalShutdownTracker::latchedReason == 1.
    RcThermalPlant brokenHeatsink = {};
    brokenHeatsink.rDieSh = 40.0;
    brokenHeatsink.tAmb   = 85.0;
    brokenHeatsink.tDie   = 123.0;
    brokenHeatsink.tShell = 116.0;
    const SimMetrics runaway = runClosedLoopSim(kThermalProfilePerf, kDual210, brokenHeatsink);
    assert(runaway.shutdownReason == 1u);

    std::printf(
        "PASS: power_thermal_sim_host_test (5/5 workloads: real cpuGovStep+gpuDcvsStep+shellCap+runaway shutdown)\n"
        "  cpu_multi_180s : Bal=%.2fW maxDie=%.1fC sh=%.1fC | Perf=%.2fW maxDie=%.1fC sh=%.1fC\n"
        "  gpu_alu_180s   : Bal=%.2fW gpu=%.0fMHz(sd=%.1f) | Perf=%.2fW gpu=%.0fMHz | Leg=%.0fMHz\n"
        "  dual_burn_210s : Bal=%.2fW maxDie=%.1fC sh=%.1fC | Perf=%.2fW maxDie=%.1fC sh=%.1fC\n"
        "  ui_intermittent: Bal=%.2fW maxDie=%.1fC sh=%.1fC | runaway_shutdown=%u\n",
        cpuBal.avgPowerW, cpuBal.maxDieC, cpuBal.maxShellC,
        cpuPerf.avgPowerW, cpuPerf.maxDieC, cpuPerf.maxShellC,
        gpuBal.avgPowerW, gpuBal.avgGpuMhz, gpuBal.gpuMhzStdDev,
        gpuPerf.avgPowerW, gpuPerf.avgGpuMhz, gpuLeg.avgGpuMhz,
        dualBal.avgPowerW, dualBal.maxDieC, dualBal.maxShellC,
        dualPerf.avgPowerW, dualPerf.maxDieC, dualPerf.maxShellC,
        uiBal.avgPowerW, uiBal.maxDieC, uiBal.maxShellC,
        runaway.shutdownReason);
}

} // namespace

int main() {
    testAllStandardWorkloadsAndShutdownFault();
    testJumpingReadingIsNoTrend();
    return 0;
}
