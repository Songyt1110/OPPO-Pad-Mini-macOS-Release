// SPDX-License-Identifier: BSD-2-Clause-Patent
// Display idle policy: what to slow down while the picture does not change.
//
// The BOE XN254 is a DSI command-mode panel with its own frame memory, but the DPU runs with
// autorefresh = every TE, so a still picture is fetched from DRAM and sent 144 times a second, and
// the panel itself keeps scanning at the selected rate. Two independent savings:
//   slow refresh  autorefresh only every Nth TE while nothing is flipped (undone by the next flip)
//   low rate      panel at 60 Hz while there is neither input nor animation, and while the only thing that
//                 moves is a film of 30 or 60 pictures a second (every picture still shown as long as any
//                 other; 24 and 25 stay at 120 Hz, where 24 comes out even)
#pragma once
#include <stdint.h>

namespace opd2515_dispidle {

constexpr uint32_t kSlowAfterMs    = 250u;   // no flip and no input for this long -> slow refresh
constexpr uint32_t kLowRateAfterMs = 1500u;  // no input and no animation for this long -> low rate
constexpr uint32_t kInputActiveMs  = 200u;
constexpr uint32_t kWindowMs       = 100u;   // animation = this many flips inside one window
constexpr uint32_t kAnimFlips      = 3u;
constexpr uint32_t kFilmWindowMs   = 500u;   // a film = this rate in each of kFilmWindows windows
constexpr uint32_t kFilmWindows    = 3u;
constexpr uint32_t kFilmLook      = 10u;    // at 60 Hz nothing can show more than 60: after this many windows a look at the full rate, then after twice as many ...
constexpr uint32_t kFilmLookMost  = 160u;   // ... up to this
constexpr uint32_t kFilmOverFlips  = 6u;     // this many flips in kWindowMs are more than a film of 30 a second
constexpr uint32_t kAutorefEnable  = 0x80000000u;

// Flips in a window of a film's rate: 30 or 60, 0 = no film.
inline uint32_t filmRate(uint32_t flips, uint32_t ms) {
    const uint32_t perS = ms ? (flips * 1000u + ms / 2u) / ms : 0u;
    return perS >= 28u && perS <= 32u ? 30u : perS >= 57u && perS <= 63u ? 60u : 0u;
}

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
    uint32_t filmStartMs, filmFlips;
    uint32_t film, filmSeen;   // the rate of the last window and how many windows in a row had it
    uint32_t filmLook;         // the next look; 0 = no steady film yet
    bool     filmMissed;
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
        s.winStartMs = s.lastFlipMs = s.lastAnimMs = s.filmStartMs = nowMs;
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
    s.filmFlips += df;
    if (nowMs - s.filmStartMs >= kFilmWindowMs) {
        const uint32_t rate = filmRate(s.filmFlips, nowMs - s.filmStartMs);
        if (rate != 0u && rate == s.film) { ++s.filmSeen; s.filmMissed = false; }
        else if (s.filmSeen >= kFilmWindows && !s.filmMissed) s.filmMissed = true;   // one bad window (a late picture) is forgiven
        else { s.film = rate; s.filmSeen = rate != 0u ? 1u : 0u; s.filmMissed = false; }
        s.filmStartMs = nowMs;
        s.filmFlips = 0u;
    }
    if (s.film == 30u && s.winFlips >= kFilmOverFlips) s.filmSeen = 0u;   // something else moves as well
    if (off) { // the panel sleep path owns the hardware
        s.lastAnimMs = nowMs;
        s.filmSeen = 0u;
        s.lowRate = false;
        return { false, false };
    }
    const bool input = inputAgoMs < kInputActiveMs;
    if (input) s.filmSeen = 0u;
    if (input || s.film != 60u) s.filmLook = 0u;
    else if (s.filmLook == 0u && s.filmSeen >= kFilmWindows) s.filmLook = kFilmLook;
    else if (s.filmLook != 0u && s.filmSeen >= kFilmWindows + s.filmLook) {   // a game in a heavy scene looks the same: does it want more by now?
        s.filmSeen = 0u;
        s.filmLook = s.filmLook * 2u < kFilmLookMost ? s.filmLook * 2u : kFilmLookMost;
    }
    if (s.filmSeen >= kFilmWindows && inputAgoMs >= kLowRateAfterMs) s.lowRate = true;
    else if (input || s.lastAnimMs == nowMs) s.lowRate = false;
    else if (inputAgoMs >= kLowRateAfterMs && nowMs - s.lastAnimMs >= kLowRateAfterMs) s.lowRate = true;
    return { !input && inputAgoMs >= kSlowAfterMs && nowMs - s.lastFlipMs >= kSlowAfterMs, s.lowRate };
}

} // namespace opd2515_dispidle
