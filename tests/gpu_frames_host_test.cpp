// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C host test (ASan+UBSan) for Opd2515GpuFrames.h: the GPU's clock by frame time.
//
// A small desktop in steps of 50 us: a window server that draws a frame per refresh, a GPU that needs work / clock for it, a 120 Hz panel
// that shows a frame at the first refresh after the GPU finished it. The governor sees it as in the driver: a stamp per submission, one
// per interrupt, a note when the display takes a frame, a look every 16 ms. The clock table is the tablet's (tests/power_host_test.cpp).
//
// What to expect is computed from the load alone: needs() is the clock at which the frame just makes its refresh. The loads (0.7, 2.75,
// 4.2 million cycles a frame) are those named by the OnePlus Pad 2 Pro port; there is no trace of this tablet's own desktop yet.
// The same desktop also runs under today's governor (gpuDcvsStep), to show what changes.

#include "Opd2515GpuFrames.h"
#include "Opd2515PowerProto.h"

#include <cstdio>
#include <deque>
#include <memory>

namespace {

using namespace opd2515_gpu_frames;

int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

constexpr uint32_t kOppMhz[18] = { 0, 195, 301, 403, 500, 589, 646, 714, 732, 795, 826, 891, 925, 975, 1025, 1075, 1150, 1225 };
constexpr uint64_t kStep = 50000, kRefresh = 8333333, kFlush = 500000;

struct Load {
    double kcycles;           // of a frame
    double startMs = 0.5;     // after the refresh
    double fixedMs = 0;       // of a frame, whatever the clock
    unsigned every = 1;       // refreshes
    unsigned ahead = 1;       // frames drawn or waiting to be shown at most
    double otherKcycles = 0;  // another program's job in front of each frame
};

// The clock that just finishes the frame before its refresh, by hand.
double needs(const Load &l) { return (l.kcycles + l.otherKcycles) / (kRefresh / 1e6 - l.startMs - l.fixedMs - kFlush / 1e6); }   // kcycles a ms

struct Desk {
    enum Rule { Today, Frames } rule;
    bool phaseKnown = true, touched = false;
    std::unique_ptr<State> s = std::make_unique<State>();
    opd2515_power::GpuDcvsState old = {};
    struct Job { double kcycles, fixedNs; uint32_t fence; };
    struct Picture { uint32_t fence; bool taken; };
    std::deque<Job> gpu;
    std::deque<Picture> pictures;
    uint64_t now = 1000000000ULL, refresh = now / kRefresh, lookAt = 0, lastLook = now, ready = 0;
    uint32_t issued = 0xffffff00u, retired = issued, lastIssued = issued, opp = 5, cap = 17;   // the fence wraps during the test
    double busyNs = 0, mhzNs = 0, ns = 0;
    bool fresh = true, kick = false;
    unsigned shown = 0;

    explicit Desk(Rule r) : rule(r) { old.init(5u, 17u, 5u); s->log.seen = issued; s->clock.is(now, kOppMhz[opp]); }
    double fps() const { return shown * 1e9 / ns; }
    double mhz() const { return mhzNs / ns; }
    void count() { shown = 0; mhzNs = ns = 0; s->tally = {}; }

    void submit(double kcycles, double fixedMs, bool compositor) {
        gpu.push_back({kcycles, fixedMs * 1e6, ++issued});
        given(s->log, issued, compositor, now);
        if (s->governor.resting) kick = true;
    }
    void look() {
        const uint64_t span = now - lastLook, busy = static_cast<uint64_t>(busyNs);
        const bool moved = issued != lastIssued;
        lastLook = now; lastIssued = issued; busyNs = 0; kick = false; lookAt = now + 16 * kMs;
        if (span == 0) return;
        const uint32_t before = opp;
        frames(*s, retired, kOppMhz[cap]);
        const uint32_t want = opd2515_gpu_frames::look(s->governor, {now, span, busy, kOppMhz[opp], moved, issued != retired});
        const uint32_t today = opd2515_power::gpuDcvsStep(kOppMhz, old, busy, span, moved, touched, 450, false, 0u, now / kMs, touched ? 50u : 85u);
        opp = rule == Today ? today : step(kOppMhz, cap, want);
        if (opp != before) s->clock.is(now, kOppMhz[opp]);
    }
    bool over(uint32_t fence) const { return static_cast<int32_t>(retired - fence) >= 0; }
    void run(const Load *l, double ms) {
        for (const uint64_t end = now + static_cast<uint64_t>(ms * 1e6); now < end; now += kStep) {
            if (now / kRefresh != refresh) {
                refresh = now / kRefresh; fresh = true;
                if (!pictures.empty() && pictures.front().taken && over(pictures.front().fence) && ready + kFlush <= now) {
                    pictures.pop_front(); ++shown;
                }
            }
            if (l && fresh && refresh % l->every == 0 && now % kRefresh >= static_cast<uint64_t>(l->startMs * 1e6)) {
                fresh = false;
                if (pictures.size() < l->ahead) {
                    if (l->otherKcycles > 0) submit(l->otherKcycles, 0, false);
                    submit(l->kcycles / 2, l->fixedMs / 2, true);   // two jobs a frame
                    submit(l->kcycles / 2, l->fixedMs / 2, true);
                    pictures.push_back({issued, false});
                }
            }
            if (!pictures.empty() && !pictures.front().taken) {
                pictures.front().taken = true;
                if (over(pictures.front().fence)) ready = now;
                take(s->notes, {pictures.front().fence, now, phaseKnown ? now / kRefresh * kRefresh : 0, kRefresh});
            }
            mhzNs += static_cast<double>(kOppMhz[opp]) * kStep; ns += kStep;
            for (double left = kStep; left > 0 && !gpu.empty();) {   // each job's interrupt at its own time
                Job &j = gpu.front();
                const double f = j.fixedNs < left ? j.fixedNs : left;
                j.fixedNs -= f; left -= f; busyNs += f;
                const double c = j.kcycles * 1e6 / kOppMhz[opp], t = c < left ? c : left;
                j.kcycles -= t * kOppMhz[opp] / 1e6; left -= t; busyNs += t;
                if (j.fixedNs > 0 || j.kcycles > 1e-9) continue;
                const uint64_t at = now + kStep - static_cast<uint64_t>(left);
                retired = j.fence;
                gpu.pop_front();
                done(s->log, retired, at);
                if (!pictures.empty() && pictures.front().taken && pictures.front().fence == retired) ready = at;
            }
            if (now >= lookAt || kick) look();
        }
    }
    Desk &settled(const Load &l) { run(nullptr, 1000); run(&l, 1500);   // from a rest, as an animation begins
        count(); run(&l, 5000); return *this; }
};

void print(const char *what, const Load &l) {
    Desk a(Desk::Today), t(Desk::Today), b(Desk::Frames);
    t.touched = true;
    a.settled(l); t.settled(l); b.settled(l);
    std::printf("%-26s needs %4.0f MHz | today %5.1f fps %4.0f MHz | after a touch %5.1f fps %4.0f MHz | by frames %5.1f fps %4.0f MHz, late %u\n",
                what, needs(l), a.fps(), a.mhz(), t.fps(), t.mhz(), b.fps(), b.mhz(), b.s->tally.late);
}

void steadyLoads() {
    print("light repaint, begun late", {700, 4.5});
    print("light repaint", {700});
    print("2.75 Mcycles, two ahead", {2750, 4.5, 0, 1, 2});
    print("full screen", {4200});
    print("full screen, two ahead", {4200, 0.5, 0, 1, 2});
    print("60 frames/s video", {2500, 3.0, 0, 2});
    {   // light: after a touch today's governor keeps 589 MHz for it
        const Load l = {700, 4.5};
        Desk touched(Desk::Today), frames(Desk::Frames);
        touched.touched = true;
        touched.settled(l); frames.settled(l);
        CHECK(frames.fps() > 119 && frames.mhz() >= needs(l) && frames.mhz() < 1.7 * needs(l));
        CHECK(touched.mhz() > 1.4 * frames.mhz());
        CHECK(frames.s->tally.late == 0 && frames.s->tally.hopeless == 0);
    }
    {   // the full screen has to make every refresh: without a touch today's governor leaves it at less
        const Load l = {4200};
        Desk today(Desk::Today), frames(Desk::Frames);
        today.settled(l); frames.settled(l);
        CHECK(frames.fps() > 119 && frames.mhz() >= needs(l) && frames.mhz() < 1.35 * needs(l));
        CHECK(frames.s->tally.late == 0 && frames.s->tally.frames > 590 && frames.s->tally.unseen == 0);
        CHECK(today.fps() < 100);
    }
}

void framesNoClockMakes() {
    {   // 8 ms whatever the clock: it is tried, given up, and tried again once a second
        const Load l = {600, 0.5, 8.0};
        Desk d(Desk::Frames);
        d.settled(l);
        CHECK(d.fps() > 59 && d.fps() < 61 && d.mhz() < 700);
    }
    {   // more work than the top clock does in a refresh: what 60 Hz needs is enough
        const Load l = {11000};
        Desk d(Desk::Frames);
        d.settled(l);
        CHECK(d.fps() > 59 && d.fps() < 61 && d.mhz() < 1150 && d.mhz() > 11000 / 15.7);
        CHECK(d.s->tally.late == 0 && d.s->tally.hopeless > 290);
    }
}

void video() {   // begun late in a refresh, at every other one: the clock is not hurried by the little that was left
    const Load l = {2500, 5.0, 0, 2};
    Desk d(Desk::Frames);
    d.settled(l);
    CHECK(d.fps() > 59 && d.fps() < 61);
    CHECK(d.mhz() < 600 && needs(l) > 850);
}

void restAndResume() {
    const Load film = {6000, 0.5, 0, 2}, caret = {300, 0.5, 0, 60};
    Desk d(Desk::Frames);
    d.settled(film);
    const uint32_t running = d.opp;
    d.run(nullptr, 200);
    CHECK(d.opp == 1 && d.s->governor.resting);
    d.run(&film, 18);   // the first job after the rest: the clock goes up at once, not at the next look
    CHECK(kOppMhz[d.opp] >= 700 && d.opp >= running);
    d.run(&film, 400);
    CHECK(d.opp == running);
    // a caret that blinks twice a second lets the GPU rest nearly all the time
    d.run(&caret, 2000);
    d.count();
    d.run(&caret, 4000);
    CHECK(d.mhz() < 260);
    // the first frame of an animation after a rest is shown at the next refresh
    Desk a(Desk::Frames);
    a.run(nullptr, 1000);
    while (a.now % kRefresh >= kStep) a.run(nullptr, 0.05);
    const Load opening = {4200, 0.5};
    a.count();
    a.run(&opening, kRefresh / 1e6 + 0.2);
    CHECK(a.shown == 1);
}

void oneHeavyFrame() {
    const Load light = {700}, heavy = {6000};
    Desk d(Desk::Frames);
    d.settled(light);
    const uint32_t before = d.opp;
    uint32_t most = 0;
    d.run(&heavy, 9);
    for (unsigned i = 0; i < 20; ++i) {
        d.run(&light, 10);
        if (d.opp > most) most = d.opp;
    }
    CHECK(most > before && d.opp == before);   // it raised the clock, and was forgotten
}

void otherPrograms() {
    // another program's job goes first on the one ring: the frame needs a clock for both
    const Load l = {2000, 0.5, 0, 1, 1, 2000};
    Desk d(Desk::Frames);
    d.settled(l);
    CHECK(d.fps() > 119);
    // a computation without frames gets all there is
    Desk c(Desk::Frames);
    c.submit(1e9, 0, false);
    c.run(nullptr, 500);
    CHECK(c.opp == 17);
    c.cap = 6;   // the heat limit wins
    c.run(nullptr, 50);
    CHECK(c.opp == 6);
}

void phaseNotKnown() {   // no refresh time from the display: a whole refresh for each frame
    const Load l = {4200};
    Desk d(Desk::Frames);
    d.phaseKnown = false;
    d.settled(l);
    CHECK(d.fps() > 119 && d.mhz() < 1.35 * needs(l));
}

void parts() {
    Clock c = {};
    c.is(1000, 200); c.is(2000, 400); c.is(2000, 400);
    CHECK(c.n == 2 && c.cycles(0, 1000) == 200 && c.cycles(1500, 2500) == 100 + 200 && c.cycles(3000, 3000) == 0);
    for (unsigned i = 0; i < 20; ++i) c.is(10000 + i * 1000, 300 + (i & 1));
    CHECK(c.cycles(28000, 30000) == 300 + 301);

    // due: refresh at 100 ms, frame taken 2 ms after the third one behind it
    const Note n = {1, 100 * kMs + 3 * kRefresh + 2 * kMs, 100 * kMs, kRefresh};
    CHECK(dueAt(n, 0) == 100 * kMs + 4 * kRefresh - kMarginNs);
    const Note tooLate = {1, 100 * kMs + kRefresh - kMarginNs / 2, 100 * kMs, kRefresh};
    CHECK(dueAt(tooLate, 0) == 100 * kMs + 2 * kRefresh - kMarginNs);
    const Note old = {1, 5000 * kMs, 100 * kMs, kRefresh};
    CHECK(dueAt(old, 4999 * kMs) == 4999 * kMs + kRefresh - kMarginNs);

    auto l = std::make_unique<Log>();
    Clock k = {};
    k.is(0, 500);
    Work w;
    l->seen = 9;
    given(*l, 10, true, 100); done(*l, 10, 200);
    given(*l, 11, false, 300); done(*l, 11, 400);             // another program's, over long before the frame
    given(*l, 12, true, 10000); done(*l, 12, 12000);
    given(*l, 13, true, 15000); done(*l, 13, 16000);
    CHECK(measure(*l, k, 10, 13, w) && w.since == 10000 && w.done == 16000 && w.idle == 3000 && w.cycles == 1500);
    CHECK(!measure(*l, k, 13, 13, w) && !measure(*l, k, 10, 14, w) && !measure(*l, k, 10, 11, w));
    // the last frame is still being drawn when this one is given: its time begins when the GPU gets to it
    given(*l, 14, true, 20100); given(*l, 15, true, 20200); done(*l, 14, 21000); done(*l, 15, 22000);
    CHECK(measure(*l, k, 14, 15, w) && w.since == 21000 && w.idle == 0 && w.cycles == 500);

    // 11 million cycles: 9 ms at the top clock, too long for this refresh, so it asks for what the next one needs: 11 / (16.67 - 1) ms + 10 %
    Governor g = {};
    Tally t = {};
    const uint64_t at = 100 * kMs;
    frame(g, t, {at, at + 15 * kMs, 0, 11000000}, {1, at, at, kRefresh}, 1225);
    CHECK(t.hopeless == 1 && t.late == 0 && g.frame > 770 && g.frame < 774);

    // the most of the last six windows holds: 16 ms, half busy at 600 MHz = 400 MHz at 75 %, then a tenth of it
    Governor h = {};
    CHECK(look(h, {at, 16 * kMs, 8 * kMs, 600, true, false}) == 400);
    for (unsigned i = 0; i < kWindows - 1; ++i) CHECK(look(h, {at, 16 * kMs, 8 * kMs / 10, 600, true, false}) == 400);
    CHECK(look(h, {at, 16 * kMs, 8 * kMs / 10, 600, true, false}) == 40);

    auto notes = std::make_unique<Notes>();
    for (uint32_t i = 0; i < kNotes + 3; ++i) take(*notes, {i, 1, 1, kRefresh});
    CHECK(notes->put == kNotes && notes->full == 3);
}

}  // namespace

int main() {
    steadyLoads();
    framesNoClockMakes();
    video();
    restAndResume();
    oneHeavyFrame();
    otherPrograms();
    phaseNotKnown();
    parts();
    if (failures) { std::printf("%d checks failed\n", failures); return 1; }
    std::printf("gpu_frames_host_test: all passed\n");
    return 0;
}
