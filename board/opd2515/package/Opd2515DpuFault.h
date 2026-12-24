// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// What an SMMU fault of the display costs: the picture it hit, not the boot.
//
// The display fetches through its own bank of the apps SMMU. One fault there used to end direct scan-out until the next restart: every later picture
// was copied by a CPU into the boot loader's framebuffer. Now a fault is told, counted and cleared, and the pictures go on. Only a run of faults
// (a table or a surface that is really wrong) sends the pictures to the copy, for a pause; after a few such pauses in a row it stays there.
// The translation is left on in all of this and no table is changed: the boot loader's framebuffer is mapped at its own address.
//
// The rule and the HUPCF bit are those of the OnePlus Pad 2 Pro port (yzddmr6, commit 1169f7094, BSD-2-Clause-Patent) and of Linux
// (arm_smmu_context_fault; qcom_adreno_smmu_write_sctlr). The limit on tries is ours.
#pragma once
#include <stdint.h>

namespace opd2515_dpufault {

// A context bank's registers (Arm IHI 0062, SMMU_CBn_*).
constexpr uint32_t kSctlr = 0x00u, kFsr = 0x58u, kFarLo = 0x60u, kFarHi = 0x64u;
// SCTLR: M translate, TRE, AFE, CFRE report a fault to the device, CFCFG 1 = hold a faulting access (never wanted for a display),
// HUPCF 1 = accesses after a fault are served although the fault has not been cleared; with 0 every one of them ends, which is a black panel.
constexpr uint32_t kSctlrM = 1u << 0, kSctlrTre = 1u << 1, kSctlrAfe = 1u << 2, kSctlrCfre = 1u << 5, kSctlrCfcfg = 1u << 7,
                   kSctlrHupcf = 1u << 8, kSctlrAsidpne = 1u << 12;
constexpr uint32_t kSctlrOn = kSctlrAsidpne | kSctlrHupcf | kSctlrCfre | kSctlrAfe | kSctlrTre | kSctlrM;
constexpr uint32_t kSctlrCheck = kSctlrHupcf | kSctlrCfre | kSctlrAfe | kSctlrTre | kSctlrM;   // read back after a sleep
constexpr uint32_t kFsrFaults = 0x1feu | (1u << 30) | (1u << 31);   // write one to clear

constexpr uint32_t kWindowMs     = 2000u;    // more than kWindowFaults faults within this time are a run
constexpr uint32_t kWindowFaults = 8u;
constexpr uint32_t kPauseMs      = 5000u;    // copies for this long, then direct again
constexpr uint32_t kTries        = 3u;       // ... this many times
constexpr uint32_t kGoodMs       = 60000u;   // a try that lasted this long counts as a success

enum Mode : uint32_t { kDirect = 0u, kPaused = 1u, kOff = 2u };

struct State {
    uint32_t mode;
    uint32_t seen;       // faults since the boot
    uint32_t pauses;
    uint32_t tries;      // returns from a pause that have not proved themselves yet
    uint32_t sinceMs;    // the mode's begin
    uint32_t windowMs, inWindow;
};

struct Fault {
    uint32_t fsr;        // 0 = none
    uint64_t address;
};

// Reads a fault and clears it. `bank` has rd(offset) and wr(offset, value).
template <class Bank>
inline Fault take(Bank &bank) {
    Fault f = {bank.rd(kFsr), 0u};
    if ((f.fsr & kFsrFaults) == 0u) return Fault{0u, 0u};
    f.address = static_cast<uint64_t>(bank.rd(kFarHi)) << 32 | bank.rd(kFarLo);   // only valid until the status is cleared
    bank.wr(kFsr, f.fsr);
    return f;
}

// A fault was seen. True when it ends direct scan-out for now.
inline bool note(State &s, uint32_t nowMs) {
    ++s.seen;
    if (s.mode != kDirect) return false;
    if (s.inWindow == 0u || nowMs - s.windowMs > kWindowMs) {
        s.windowMs = nowMs;
        s.inWindow = 0u;
    }
    if (++s.inWindow <= kWindowFaults) return false;
    s.inWindow = 0u;
    if (nowMs - s.sinceMs >= kGoodMs) s.tries = 0u;
    s.mode = s.tries >= kTries ? kOff : kPaused;
    s.sinceMs = nowMs;
    ++s.pauses;
    return true;
}

// May the next picture be shown directly? Ends a pause that is over.
inline bool mayShow(State &s, uint32_t nowMs) {
    if (s.mode == kDirect) return true;
    if (s.mode == kOff || nowMs - s.sinceMs < kPauseMs) return false;
    s.mode = kDirect;
    s.sinceMs = nowMs;
    ++s.tries;
    return true;
}

// Log the first ones and then one in a thousand: a fault may come with every picture.
inline bool tell(uint32_t seen) { return seen <= 8u || seen % 1000u == 0u; }

} // namespace opd2515_dpufault
