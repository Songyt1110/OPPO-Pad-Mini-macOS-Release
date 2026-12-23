// SPDX-License-Identifier: BSD-2-Clause-Patent
// Display idle policy: what to slow down while the picture does not change.
//
// The BOE XN254 is a DSI command-mode panel with its own frame memory, but the DPU runs with
// autorefresh = every TE, so a still picture is fetched from DRAM and sent 144 times a second, and
// the panel itself keeps scanning at the selected rate. Two independent savings:
//   slow refresh  autorefresh only every Nth TE while nothing is flipped (undone by the next flip)
//   low rate      panel at 60 Hz while there is neither input nor animation
#pragma once
#include <stdint.h>

namespace opd2515_dispidle {

constexpr uint32_t kSlowAfterMs    = 250u;   // no flip and no input for this long -> slow refresh
constexpr uint32_t kLowRateAfterMs = 1500u;  // no input and no animation for this long -> low rate
constexpr uint32_t kInputActiveMs  = 200u;
constexpr uint32_t kWindowMs       = 100u;   // animation = this many flips inside one window
constexpr uint32_t kAnimFlips      = 3u;
constexpr uint32_t kAutorefEnable  = 0x80000000u;

// INTF_TEAR_AUTOREFRESH_CONFIG: bit 31 enable, bits 15:0 TEs per refresh.
inline uint32_t slowAutoref(uint32_t panelHz, uint32_t refreshHz) {
    if (refreshHz == 0u || panelHz == 0u) return kAutorefEnable | 1u;
    uint32_t n = panelHz / refreshHz;
    if (n < 1u) n = 1u;
    if (n > 0xffffu) n = 0xffffu;
    return kAutorefEnable | n;
}

struct State {
    uint32_t winStartMs;
    uint32_t winFlips;
    uint32_t lastFlips;
    uint32_t lastFlipMs;
    uint32_t lastAnimMs;
    bool     init;
    bool     lowRate;
};

struct Want {
    bool slowRefresh;
    bool lowRate;
};

// Called every governor tick. inputAgoMs = time since the last touch/HID event (UINT32_MAX = never).
inline Want step(State &s, uint32_t nowMs, uint32_t flips, uint32_t inputAgoMs, bool off) {
    if (!s.init) {
        s = {};
        s.init = true;
        s.winStartMs = s.lastFlipMs = s.lastAnimMs = nowMs;
        s.lastFlips = flips;
    }
    const uint32_t df = flips - s.lastFlips;
    s.lastFlips = flips;
    if (nowMs - s.winStartMs >= kWindowMs) {
        s.winStartMs = nowMs;
        s.winFlips = 0u;
    }
    if (df != 0u) {
        s.winFlips += df;
        s.lastFlipMs = nowMs;
        if (s.winFlips >= kAnimFlips) s.lastAnimMs = nowMs;
    }
    if (off) { // the panel sleep path owns the hardware
        s.lastAnimMs = nowMs;
        s.lowRate = false;
        return { false, false };
    }
    const bool input = inputAgoMs < kInputActiveMs;
    if (input || s.lastAnimMs == nowMs) s.lowRate = false;
    else if (inputAgoMs >= kLowRateAfterMs && nowMs - s.lastAnimMs >= kLowRateAfterMs) s.lowRate = true;
    return { !input && inputAgoMs >= kSlowAfterMs && nowMs - s.lastFlipMs >= kSlowAfterMs, s.lowRate };
}

} // namespace opd2515_dispidle
