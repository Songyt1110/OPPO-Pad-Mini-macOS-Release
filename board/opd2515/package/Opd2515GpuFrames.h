// SPDX-License-Identifier: BSD-2-Clause-Patent
// The lowest GPU clock at which the frames still arrive in time (`gpu dcvs frame on`, off by default).
//
// The governor of Opd2515PowerProto.h only knows how busy the GPU was. A frame that takes 9 ms of a 120 Hz refresh keeps it 60 % busy
// and shows at 60 Hz; a light one gets 589 MHz after each touch although less would do. Here two measurements ask for a clock:
//   the work: a window of time in which the GPU was busy for a share of it wants the clock that makes this share 75 %;
//   the frames: what the GPU did for a frame the display took, against the time it had until the refresh that should show it.
// Both count GPU cycles, so the answer does not depend on the clock it was measured at: a raised clock does not raise the next answer.
// The most that was asked for in the last six windows holds.
//
// The two rules, the wait of a second after frames that no clock makes, the treatment of a video's frames and the start after a rest come
// from the OnePlus Pad 2 Pro port (yzddmr6/onepluspad-2pro-macos, A830Governor.h, MIT; commits bbe979e29, f0f342799, e54958447). The code
// is our own: this driver has one ring and one fence, and sees a job begin and end by its fence and its interrupt.
//
// No kernel headers: the driver and tests/gpu_frames_host_test.cpp compile the same code. All times are nanoseconds.
#pragma once
#include <stdint.h>

namespace opd2515_gpu_frames {

constexpr uint32_t kStamps = 128u, kNotes = 16u, kWindows = 6u, kSteps = 8u;   // powers of two but for kWindows
constexpr uint64_t kMs = 1000000ULL;
constexpr uint64_t kMarginNs = 1000000ULL;      // so long before its refresh a frame has to be done: the display programs its registers
constexpr uint64_t kWindowNs = 14ULL * kMs;     // the governor looks every 16 ms
constexpr uint64_t kRestNs = 80ULL * kMs;       // without work: a rest. Fewer than kWindows windows, so the last load's answer survives it
constexpr uint64_t kGiveUpNs = 1000ULL * kMs;
constexpr uint32_t kBusyTarget = 75u, kBusySlow = 45u, kBusyFull = 90u;   // per cent
constexpr uint32_t kFrameMargin = 110u;         // per cent
constexpr uint32_t kInARow = 8u;
constexpr uint32_t kResumeMhz = 700u;           // an animation opens with its heaviest frame

// ---- When a job was given to the GPU, and when it was done ----
// given() runs under the driver's submit lock before the GPU hears of the job, done() in the interrupt.
struct Stamp { uint32_t fence, compositor; uint64_t given, done; };
struct Log { Stamp job[kStamps]; uint32_t seen; };

inline void given(Log &l, uint32_t fence, bool compositor, uint64_t now) {
    Stamp &s = l.job[fence % kStamps];
    __atomic_store_n(&s.fence, ~fence, __ATOMIC_RELAXED);   // nobody's until all of it is written
    __atomic_store_n(&s.done, 0ULL, __ATOMIC_RELEASE);
    __atomic_store_n(&s.given, now, __ATOMIC_RELAXED);
    __atomic_store_n(&s.compositor, compositor ? 1u : 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&s.fence, fence, __ATOMIC_RELEASE);
}

inline void done(Log &l, uint32_t retired, uint64_t now) {
    if (static_cast<int32_t>(retired - l.seen) <= 0) return;
    if (retired - l.seen > kStamps) l.seen = retired - kStamps;
    while (l.seen != retired) {
        Stamp &s = l.job[++l.seen % kStamps];
        if (__atomic_load_n(&s.fence, __ATOMIC_ACQUIRE) == l.seen) __atomic_store_n(&s.done, now, __ATOMIC_RELEASE);
    }
}

// ---- Which clock ran when ----
struct Clock {
    struct Step { uint64_t at; uint32_t mhz; } step[kSteps];
    uint32_t n;

    void is(uint64_t now, uint32_t mhz) {
        if (n != 0u && step[(n - 1u) % kSteps].mhz == mhz) return;
        step[n++ % kSteps] = { now, mhz };
    }
    uint64_t cycles(uint64_t from, uint64_t to) const {   // the oldest clock known counts for all the time before it
        const uint32_t have = n < kSteps ? n : kSteps;
        uint64_t sum = 0ULL;
        for (uint32_t i = 0; i < have && to > from; ++i) {
            const Step &s = step[(n - 1u - i) % kSteps];
            if (s.at >= to && i + 1u < have) continue;
            const uint64_t at = s.at > from && i + 1u < have ? s.at : from;
            sum += (to - at) * s.mhz;
            to = at;
        }
        return sum / 1000ULL;
    }
};

// ---- What the GPU did for a frame ----
struct Work { uint64_t since, done, idle, cycles; };   // idle: the GPU had nothing to do in between, no clock makes that shorter

// The jobs after the last frame's fence, from the compositor's first one on: jobs of others in between go first on the one ring, so the
// frame waits for them too. False: nothing was drawn for it, or not all of it was seen.
inline bool measure(const Log &l, const Clock &c, uint32_t before, uint32_t last, Work &w) {
    uint64_t free = 0ULL;
    bool found = false;
    w = {};
    if (last == before || last - before > kStamps / 2u) return false;
    const Stamp &b = l.job[before % kStamps];
    if (__atomic_load_n(&b.fence, __ATOMIC_ACQUIRE) == before) free = __atomic_load_n(&b.done, __ATOMIC_ACQUIRE);
    for (uint32_t f = before + 1u; f != last + 1u; ++f) {
        const Stamp &s = l.job[f % kStamps];
        const uint64_t end = __atomic_load_n(&s.done, __ATOMIC_ACQUIRE), at = __atomic_load_n(&s.given, __ATOMIC_RELAXED);
        if (__atomic_load_n(&s.fence, __ATOMIC_ACQUIRE) != f || end <= at || end < free) {
            if (f == last || found) return false;
            continue;   // a job of the driver's own, before the frame
        }
        if (!found && s.compositor == 0u) continue;
        const uint64_t start = at > free ? at : free;
        if (!found) w.since = start;
        else w.idle += start - free;
        w.cycles += c.cycles(start, end);
        found = true;
        free = end;
    }
    w.done = free;
    return found && w.done > w.since && w.cycles != 0ULL;
}

// ---- The frames the display took: written by its work loop, read by the governor's thread ----
struct Note { uint32_t fence; uint64_t taken, refresh, period; };   // refresh: when some refresh was, 0 = not known
struct Notes { Note at[kNotes]; uint32_t put, got, full; };

inline void take(Notes &n, const Note &frame) {
    const uint32_t put = n.put;
    if (put - __atomic_load_n(&n.got, __ATOMIC_ACQUIRE) >= kNotes) {
        n.full = n.full + 1u;
        return;
    }
    n.at[put % kNotes] = frame;
    __atomic_store_n(&n.put, put + 1u, __ATOMIC_RELEASE);
}

// The first refresh after the display took the frame, less the margin. Its phase is not known after a rest: then a whole refresh.
inline uint64_t dueAt(const Note &n, uint64_t since) {
    if (n.refresh == 0ULL || n.taken < n.refresh || n.taken - n.refresh > 120ULL * n.period) return since + n.period - kMarginNs;
    uint64_t due = n.refresh + ((n.taken - n.refresh) / n.period + 1ULL) * n.period - kMarginNs;
    if (due <= n.taken) due += n.period;
    return due;
}

// ---- The governor ----
struct Governor {
    struct Ask { uint32_t work, frame; } ask[kWindows];
    uint32_t next, frame;              // frame: the most a frame asked for since the last window
    uint64_t span, busy, cycles;       // the window so far
    uint64_t idleNs, lastSince, deafUntil;
    uint32_t late, slow;               // in a row: late for all the clock did; two refreshes apart or more
    bool resting, resuming, unhurried;
    uint32_t resumeMhz;                // 0 = kResumeMhz
};

struct Tally { uint32_t frames, late, hopeless, empty, unseen; uint64_t cycles, gpuNs, mhzNs, ns; };   // hopeless: late at any clock

inline void frame(Governor &g, Tally &t, const Work &w, const Note &n, uint32_t topMhz) {
    if (n.period <= kMarginNs || topMhz == 0u) return;
    uint64_t due = dueAt(n, w.since);
    const uint64_t soonest = w.since + w.idle + w.cycles * 1000ULL / topMhz + 1ULL;
    t.frames++;
    t.cycles += w.cycles;
    t.gpuNs += w.done - w.since;

    // A video's frames come at every other refresh and leave the GPU idle for longer than one: no clock shows more of them, so each may
    // take a whole refresh, whenever it began.
    g.slow = w.since - g.lastSince >= n.period * 3ULL / 2ULL ? (g.slow < kInARow ? g.slow + 1u : kInARow) : 0u;
    g.lastSince = w.since;
    if (g.slow >= kInARow && g.unhurried && due < w.since + n.period - kMarginNs) due = w.since + n.period - kMarginNs;
    if (w.done > due) (soonest <= due ? t.late : t.hopeless)++;

    uint64_t by = w.done < g.deafUntil ? due + n.period : due;
    if (by < soonest) by += (soonest - by + n.period - 1ULL) / n.period * n.period;
    g.late = w.done <= due ? 0u : g.late != 0u || by == due ? g.late + 1u : 0u;
    uint64_t mhz = w.cycles * 10ULL * kFrameMargin / (by - w.since - w.idle);
    if (mhz > topMhz) mhz = topMhz;
    if (mhz > g.frame) g.frame = static_cast<uint32_t>(mhz);
}

struct Look { uint64_t now, span, busy; uint32_t mhz; bool moved, pending; };   // since the last look: busy time, clock, new jobs; jobs not done

inline uint32_t asked(const Governor &g) {   // MHz; 0 = the lowest will do
    uint32_t most = 0u;
    if (g.resting) return 0u;
    for (const Governor::Ask &a : g.ask) {
        if (a.work > most) most = a.work;
        if (a.frame > most) most = a.frame;
    }
    const uint32_t least = g.resumeMhz != 0u ? g.resumeMhz : kResumeMhz;
    return !g.resuming ? most : most * 2u > least ? most * 2u : least;
}

inline uint32_t look(Governor &g, const Look &l) {
    const uint64_t busy = l.busy < l.span ? l.busy : l.span;
    const bool active = l.moved || l.pending || busy * 100ULL >= l.span;
    g.idleNs = active ? 0ULL : g.idleNs + l.span;
    if (g.idleNs >= kRestNs) {
        g.resting = true;
        g.resuming = false;
        g.span = g.busy = g.cycles = 0ULL;
        return 0u;
    }
    if (g.resting) {
        if (!active) return 0u;
        // Work after a rest. This look is about the rest; what the work needs is not known before the next one, so it starts at twice what
        // the last load asked for (as Linux' msm_devfreq_active does). Not when it is done already.
        g.resting = false;
        g.resuming = l.pending;
        if (l.pending) return asked(g);
    }
    g.span += l.span;
    g.busy += busy;
    g.cycles += busy * l.mhz / 1000ULL;
    if (g.span < kWindowNs) return asked(g);

    if (g.late >= kInARow) {   // the clock went up and they were late all the same: a refresh more for each, and one new try a second
        g.deafUntil = l.now + kGiveUpNs;
        g.late = 0u;
        g.frame = 0u;
        for (Governor::Ask &a : g.ask) a.frame = 0u;
    }
    g.unhurried = g.slow >= kInARow && g.busy * 100ULL < g.span * 50ULL;
    const uint32_t target = g.unhurried ? kBusySlow : kBusyTarget;
    const uint64_t rate = g.cycles * 1000ULL / g.span;   // MHz at which the GPU would have been busy all the time
    g.ask[g.next++ % kWindows] = { static_cast<uint32_t>(g.busy * 100ULL >= g.span * kBusyFull ? rate * 2ULL : rate * 100ULL / target), g.frame };
    g.frame = 0u;
    g.span = g.busy = g.cycles = 0ULL;
    g.resuming = false;
    return asked(g);
}

// The lowest step that is fast enough, oppMhz[1..cap]; the cap (heat, power) always wins.
inline uint32_t step(const uint32_t *oppMhz, uint32_t cap, uint32_t mhz) {
    uint32_t o = 1u;
    while (o < cap && oppMhz[o] < mhz) ++o;
    return o;
}

// All of it; about 4 KiB, allocated by the driver.
struct State {
    Log log;
    Notes notes;
    Clock clock;
    Governor governor;
    Tally tally;
    uint32_t before;        // the last frame's fence
    bool started;
};

// The frames whose jobs are done by now.
inline void frames(State &s, uint32_t retired, uint32_t topMhz) {
    const uint32_t put = __atomic_load_n(&s.notes.put, __ATOMIC_ACQUIRE);
    for (uint32_t got = s.notes.got; got != put; ++got) {
        const Note n = s.notes.at[got % kNotes];
        if (static_cast<int32_t>(retired - n.fence) < 0) return;
        Work w;
        if (s.started && n.fence == s.before) s.tally.empty++;
        else if (s.started && measure(s.log, s.clock, s.before, n.fence, w)) frame(s.governor, s.tally, w, n, topMhz);
        else s.tally.unseen++;
        s.before = n.fence;
        s.started = true;
        __atomic_store_n(&s.notes.got, got + 1u, __ATOMIC_RELEASE);
    }
}

}  // namespace opd2515_gpu_frames
