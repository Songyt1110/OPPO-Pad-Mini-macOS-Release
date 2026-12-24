// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdio>
#include <initializer_list>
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

    // A film of 30 or 60 pictures a second: the full rate first, the low rate once it is steady, and it stays there.
    assert(filmRate(15, 500) == 30u && filmRate(16, 520) == 30u && filmRate(30, 500) == 60u && filmRate(31, 512) == 60u);
    assert(filmRate(12, 500) == 0u && filmRate(20, 500) == 0u && filmRate(45, 500) == 0u && filmRate(60, 500) == 0u && filmRate(5, 0) == 0u);
    for (const uint32_t fps : {30u, 60u}) {
        State z{}; uint32_t at = 5000u, low = 0u, changes = 0u; bool was = false;
        for (uint32_t i = 0; i < 1000u; ++i, at += 12u) {
            w = step(z, at, (at - 5000u) * fps / 1000u, kNever, false);
            assert(!w.slowRefresh);
            if (w.lowRate && !low) low = at - 5000u;
            changes += w.lowRate != was; was = w.lowRate;
        }
        assert(low >= kLowRateAfterMs && low < 2600u && changes == (fps == 60u ? 3u : 1u) && w.lowRate);   // 60: one look at the full rate
        // One late picture is no reason to leave.
        uint32_t base = (at - 5000u) * fps / 1000u;
        for (uint32_t i = 0; i < 100u; ++i, at += 12u) { w = step(z, at, (at - 5000u) * fps / 1000u - (i > 50u ? 1u : 0u), kNever, false); assert(w.lowRate); }
        (void)base;
        // A touch: the full rate at once, and for as long as there is input.
        for (uint32_t i = 0; i < 200u; ++i, at += 12u) { w = step(z, at, (at - 5000u) * fps / 1000u, (i % 80u) * 12u, false); assert(!w.lowRate); }
    }
    {   // A game that managed 60 for a while and could do 120 later: at 60 Hz the panel shows it no more than 60, only a look at the full rate tells.
        State g{}; Want v{}; uint32_t now = 1000u, shown = 0u, due = 0u, lowMs = 0u, lateLow = 0u;
        for (uint32_t i = 0; i < 20000u; ++i, now += 5u) {
            const uint32_t wants = now < 6000u ? 60u : 120u, fps = v.lowRate && wants > 60u ? 60u : wants;
            due += 5u * fps;
            if (due >= 1000u) { due -= 1000u; ++shown; }
            v = step(g, now, shown, kNever, false);
            if (v.lowRate) { lowMs += 5u; if (now > 12000u) lateLow += 5u; }
        }
        assert(lowMs > 1000u && lateLow == 0u);
    }
    {   // A real film of 60: the looks get rare, over two minutes less than a tenth of the time is spent at the full rate.
        State g{}; Want v{}; uint32_t now = 1000u, shown = 0u, due = 0u, full = 0u, changes = 0u; bool was = false;
        for (uint32_t i = 0; i < 48000u; ++i, now += 5u) {
            due += 5u * 60u;
            if (due >= 1000u) { due -= 1000u; ++shown; }
            v = step(g, now, shown, kNever, false);
            if (!v.lowRate) full += 5u;
            changes += v.lowRate != was; was = v.lowRate;
        }
        assert(full < 24000u && changes >= 5u && changes <= 14u);
    }
    {   // Something else moves on top of a film of 30: the full rate within a few ticks.
        State z{}; uint32_t at = 5000u, n30 = 0u;
        for (uint32_t i = 0; i < 400u; ++i, at += 12u) w = step(z, at, n30 = (at - 5000u) * 30u / 1000u, kNever, false);
        assert(w.lowRate);
        const uint32_t from = at;
        for (uint32_t i = 0; i < 30u; ++i, at += 12u) { w = step(z, at, n30 + (at - from) * 60u / 1000u, kNever, false); if (at - from > 230u) assert(!w.lowRate); }
    }
    for (const uint32_t fps : {24u, 25u, 45u, 120u}) {   // films that do not come out even at 60 Hz, a game, a scroll: never
        State z{}; uint32_t at = 5000u;
        for (uint32_t i = 0; i < 1000u; ++i, at += 12u) { w = step(z, at, (at - 5000u) * fps / 1000u, kNever, false); assert(!w.lowRate); }
    }
    std::puts("disp_idle_host_test: OK");
}
