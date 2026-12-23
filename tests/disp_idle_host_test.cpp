// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdio>
#include "../board/opd2515/package/Opd2515DispIdle.h"
using namespace opd2515_dispidle;
constexpr uint32_t kNever = 0xffffffffu;

int main() {
    assert(slowAutoref(144, 10) == (kAutorefEnable | 14u));
    assert(slowAutoref(60, 10) == (kAutorefEnable | 6u));
    assert(slowAutoref(60, 0) == (kAutorefEnable | 1u) && slowAutoref(0, 10) == (kAutorefEnable | 1u));
    assert(slowAutoref(60, 144) == (kAutorefEnable | 1u));

    // Still picture, no input: slow refresh first, then the low rate.
    State s{}; Want w{}; uint32_t t = 1000u, f = 7u;
    uint32_t slowAt = 0u, lowAt = 0u;
    for (uint32_t i = 0; i < 200u; ++i, t += 12u) {
        w = step(s, t, f, kNever, false);
        if (w.slowRefresh && !slowAt) slowAt = t - 1000u;
        if (w.lowRate && !lowAt) lowAt = t - 1000u;
    }
    assert(slowAt >= kSlowAfterMs && slowAt < kSlowAfterMs + 24u);
    assert(lowAt >= kLowRateAfterMs && lowAt < kLowRateAfterMs + 24u);

    // One flip (clock, blinking cursor) ends slow refresh but keeps the low rate.
    ++f; w = step(s, t, f, kNever, false); assert(!w.slowRefresh && w.lowRate);
    for (uint32_t i = 0; i < 40u; ++i) { t += 12u; if (i % 42u == 0u) ++f; w = step(s, t, f, kNever, false); assert(w.lowRate); }

    // A touch restores everything on the next tick.
    t += 12u; w = step(s, t, f, 5u, false); assert(!w.slowRefresh && !w.lowRate);
    // ... and stays off until the full quiet time has passed since the input.
    for (uint32_t ago = 5u; ago < kLowRateAfterMs; ago += 12u) { t += 12u; w = step(s, t, f, ago, false); assert(!w.lowRate); }

    // An animation without input (video, spinner) restores the rate within a few frames and holds it.
    for (uint32_t i = 0; i < 300u; ++i) { t += 12u; w = step(s, t, f, kNever, false); }
    assert(w.lowRate);
    uint32_t start = t;
    for (uint32_t i = 0; i < 100u; ++i) {
        t += 12u; f += 1u; w = step(s, t, f, kNever, false);
        if (t - start >= kWindowMs + 48u) assert(!w.lowRate && !w.slowRefresh);
    }

    // Screen off: never touch the hardware; no immediate low rate after waking.
    for (uint32_t i = 0; i < 400u; ++i) { t += 12u; w = step(s, t, f, kNever, true); assert(!w.slowRefresh && !w.lowRate); }
    t += 12u; w = step(s, t, f, kNever, false); assert(!w.lowRate);

    // 32-bit millisecond wrap.
    State v{}; uint32_t n = 0xffffff00u;
    for (uint32_t i = 0; i < 300u; ++i, n += 12u) w = step(v, n, 1u, kNever, false);
    assert(w.lowRate && w.slowRefresh);
    std::puts("disp_idle_host_test: OK");
}
