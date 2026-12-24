// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C host test (ASan+UBSan) for Opd2515GpuJobs.h: a hang costs the program that caused it, and nobody else.
//
// A simulated GPU runs what is on its ring, one job after the other. Each command buffer is a program's own; what it does (draw, stop
// for ever, compute for seconds) and what must be there at the end is decided here, not by the driver's code. The driver's part is the
// same sequence as in Opd2515GpuProbe.cpp: submit, look every 16 ms, restart, hand over again.

#include "Opd2515GpuJobs.h"

#include <cstdio>
#include <deque>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <vector>

namespace {

using namespace opd2515_gpu_jobs;

int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

constexpr uint32_t kRing = 8192u;
constexpr uint64_t kEndless = 0xdead0000ULL, kWaits = 0xbeef0000ULL;      // command buffers that never end: a shader's loop, a wait

struct Entry { uint32_t fence, space; std::vector<uint64_t> ibs; };

struct Driver {
    std::unique_ptr<Journal> journal = std::make_unique<Journal>();
    std::deque<Entry> ring;                             // the GPU's
    std::map<uint64_t, uint32_t> costMs;                // how long a command buffer takes, 1 if not said
    std::vector<std::pair<uint32_t, uint64_t>> drawn;   // space, command buffer: in the order they were finished
    std::map<uint32_t, Strikes> strikes;
    std::set<uint32_t> dead;                            // address spaces that are gone
    uint32_t compositor = 1, retired, issued, rptr = 0, restarted = 0, restarts = 0, allLost = 0;
    uint64_t now = 1000, left = 0;
    bool broken = false, keep = true;
    uint32_t look = kLookNever, looks = 0;
    int shades = -2;                                    // -2: as it is
    Watch watch = {};
    Plan last = {};
    explicit Driver(uint32_t start = 100) : retired(start), issued(start) {}

    bool submit(uint32_t space, std::vector<uint64_t> ibs) {
        if (refused(strikes[space], space == compositor)) return false;
        const std::vector<uint32_t> dw(ibs.size(), 64u);
        const uint32_t f = ++issued;
        if (keep) (void)note(*journal, retired, f, space, 0x1000ULL * space, ibs.data(), dw.data(), static_cast<uint32_t>(ibs.size()));
        ring.push_back({f, space, std::move(ibs)});
        return true;
    }
    bool room(size_t ibs) const {                       // as the driver's ringRoom(), were nothing read before it is done
        uint32_t words = jobWords(static_cast<uint32_t>(ibs));
        for (const Entry &e : ring) words += e.space == kNobody ? kFenceWords : jobWords(static_cast<uint32_t>(e.ibs.size()));
        return words <= kRing - 64u;
    }
    void own() { ring.push_back({++issued, kNobody, {}}); }     // the driver's: a fence only
    void job(const Job &j, const Journal &from) {               // Ring, for replay()
        Entry e{j.fence, j.space, {}};
        for (uint32_t i = 0; i < j.ibs; ++i) e.ibs.push_back(from.ibs[(j.first + i) % kIbs].at);
        ring.push_back(std::move(e));
    }
    void fence(uint32_t f) { ring.push_back({f, kNobody, {}}); }
    static bool never(uint64_t ib) { return (ib & 0xffff0000ULL) == kEndless || (ib & 0xffff0000ULL) == kWaits; }
    void gpu(uint32_t ms) {
        while (!ring.empty() && !broken) {
            Entry &e = ring.front();
            if (left == 0) for (const uint64_t ib : e.ibs) left += costMs.count(ib) ? costMs[ib] : 0;
            for (const uint64_t ib : e.ibs) if (never(ib)) return;
            if (left > ms) { left -= ms; return; }
            ms -= static_cast<uint32_t>(left);
            left = 0;
            for (const uint64_t ib : e.ibs) drawn.push_back({e.space, ib});
            CHECK(!e.fence || passed(e.fence, retired + 1u));   // fences never go back
            retired = e.fence;
            ++rptr;
            ring.pop_front();
        }
    }
    int shading() const {
        if (shades != -2) return shades;
        if (ring.empty() || broken) return 0;
        for (const uint64_t ib : ring.front().ibs) if ((ib & 0xffff0000ULL) == kWaits) return 0;
        return 1;
    }
    void restart() {
        ++restarts;
        last = plan(keep ? journal.get() : nullptr, retired, issued, restarted, kRing - 64u,
                    [&](const Job &j) { return !dead.count(j.space) && j.tables == 0x1000ULL * j.space; });
        ring.clear();
        left = 0;
        ++rptr;
        if (!last.again) {
            allLost += issued - retired;
            retired = ++issued;                         // everything is over, and the first fence of the restarted GPU
            restarted = began(last);
            return;
        }
        if (last.space != kNobody) strike(strikes[last.space], now * 1000000ULL);
        restarted = began(last);
        retired = last.hung;                            // the first fence of the restarted GPU is the lost job's
        replay(*journal, last, *this);
    }
    void run(uint32_t ms) {
        for (uint32_t t = 0; t < ms; t += 16) {
            now += 16;
            gpu(16);
            if (stuck(watch, issued, retired, rptr, now, 6000u, look, [&] { ++looks; return shading(); })) { restart(); watch = {}; }
        }
    }
    unsigned times(uint32_t space, uint64_t ib) const {
        unsigned n = 0;
        for (const auto &d : drawn) n += d.first == space && d.second == ib;
        return n;
    }
};

void theOthersLoseNothing(bool journal) {
    Driver d;
    d.keep = journal;
    CHECK(d.submit(1, {0x10}) && d.submit(2, {0x20, 0x21}));
    CHECK(d.submit(7, {0x70, kEndless}));                       // the bad one
    CHECK(d.submit(1, {0x11}) && d.submit(7, {0x71}) && d.submit(3, {0x30, 0x31, 0x32}) && d.submit(1, {0x12}));
    d.own();
    CHECK(d.submit(7, {0x72}) && d.submit(2, {0x22}));
    d.run(7000);
    CHECK(d.restarts == 1 && d.retired == d.issued);            // everybody who waits comes back
    if (!journal) {                                             // as it was: five pictures of three programs that did nothing wrong
        CHECK(d.allLost == 8 && d.times(1, 0x11) + d.times(1, 0x12) + d.times(3, 0x30) + d.times(2, 0x22) == 0);
        return;
    }
    const std::vector<std::pair<uint32_t, uint64_t>> want = {{1, 0x10}, {2, 0x20}, {2, 0x21}, {1, 0x11}, {3, 0x30}, {3, 0x31}, {3, 0x32}, {1, 0x12}, {2, 0x22}};
    CHECK(d.drawn == want);
    CHECK(d.allLost == 0 && d.last.lost == 4 && d.last.repeated == 4 && d.last.space == 7 && d.strikes[7].all == 1);
    CHECK(d.submit(7, {0x73}));                                 // once is no reason to lock it out
    d.run(100);
    CHECK(d.times(7, 0x73) == 1);
}

void whoHangsItAgainAndAgain() {
    Driver d;
    for (int i = 0; i < 3; ++i) {
        CHECK(d.submit(7, {kEndless}) && d.submit(1, {0x100u + static_cast<unsigned>(i)}));
        d.run(8000);
        CHECK(d.times(1, 0x100u + static_cast<unsigned>(i)) == 1);
    }
    CHECK(d.restarts == 3 && !d.submit(7, {0x70}) && d.submit(1, {0x110}));
    Driver slow;                                                // the same, but a minute apart
    for (int i = 0; i < 6; ++i) { CHECK(slow.submit(7, {kEndless})); slow.run(70000); }
    CHECK(slow.restarts == 6);
    Driver desk;                                                // the compositor is never locked out, or the screen is gone
    for (int i = 0; i < 6; ++i) { CHECK(desk.submit(1, {kEndless})); desk.run(8000); }
    CHECK(desk.restarts == 6 && desk.submit(1, {0x10}));
}

void aBrokenGpuIsNotTheirFault() {
    Driver d;
    d.broken = true;
    for (uint32_t s = 1; s < 6; ++s) CHECK(d.submit(s, {0x10ULL * s}));
    d.run(6100);
    CHECK(d.restarts == 1 && d.last.again && d.retired != d.issued);
    d.run(6100);                                                // nothing got through: the old way, not one program after the other
    CHECK(d.restarts == 2 && !d.last.again && d.retired == d.issued);
    d.broken = false;
    CHECK(d.submit(2, {0x99}));
    d.run(100);
    CHECK(d.times(2, 0x99) == 1);
    CHECK(d.submit(3, {kEndless}) && d.submit(2, {0x98}));      // and a later hang is judged on its own
    d.run(6100);
    CHECK(d.restarts == 3 && d.last.again && d.times(2, 0x98) == 1);
}

void aNewJobIsJudgedOnItsOwn() {     // it hangs right after a restart that had nothing to hand over again
    Driver d;
    CHECK(d.submit(7, {kEndless}));
    d.run(6100);
    CHECK(d.restarts == 1 && d.submit(7, {kEndless}) && d.submit(1, {0x10}));
    d.run(6100);
    CHECK(d.restarts == 2 && d.last.again && d.times(1, 0x10) == 1);
}

void twoBadOnes() {     // the second one hangs after something got through: its turn, and still nobody else's loss
    Driver d;
    CHECK(d.submit(7, {kEndless}) && d.submit(1, {0x10}) && d.submit(8, {kEndless}) && d.submit(1, {0x11}));
    d.run(14000);
    CHECK(d.restarts == 2 && d.allLost == 0 && d.times(1, 0x10) == 1 && d.times(1, 0x11) == 1);
    CHECK(d.strikes[7].all == 1 && d.strikes[8].all == 1 && d.strikes[1].all == 0);
}

void whatCannotBeRepeated() {
    {
        Driver d;                       // the driver's own job hangs (gpu hang test): nobody is to blame, all others run again
        d.own();
        d.ring.back().ibs = {kWaits};
        CHECK(d.submit(1, {0x10}));
        d.run(6100);
        CHECK(d.last.again && d.last.lost == 1 && d.last.space == kNobody && d.times(1, 0x10) == 1);
    }
    {
        Driver d;                       // an address space that is gone: nothing may run in it
        CHECK(d.submit(7, {kEndless}) && d.submit(2, {0x20}));
        d.dead.insert(2);
        d.run(6100);
        CHECK(!d.last.again && d.times(2, 0x20) == 0 && d.retired == d.issued);
    }
    {
        Driver d;                       // more than the ring holds
        CHECK(d.submit(7, {kEndless}));
        for (int i = 0; i < 16; ++i) CHECK(d.submit(2, std::vector<uint64_t>(128, 0x20)));
        d.run(6100);
        CHECK(!d.last.again && d.retired == d.issued && d.journal->missed != 0);
    }
}

void aLongComputationIsNoHang() {
    for (const uint32_t look : {0u, 1u, 2u}) {              // `gpu hang early`: no look, look and act, look and count
        const bool early = look == 1u;
        Driver d;
        d.look = look;
        d.costMs[0x70] = 5000;
        CHECK(d.submit(7, {0x70}) && d.submit(1, {0x10}));
        d.run(5200);
        CHECK(d.restarts == 0 && d.times(7, 0x70) == 1 && d.times(1, 0x10) == 1 && d.watch.sawIdle == 0);
        // A look takes the lock of the ring and may wait for the GMU with it, in front of every program: only when asked for.
        CHECK(look == 0 ? d.looks == 0 && d.watch.sawBusy == 0 : d.looks >= 7 && d.watch.sawBusy == d.looks);

        Driver w;                       // waits for a number that never comes: seen early only when asked to
        w.look = look;
        CHECK(w.submit(7, {kWaits}) && w.submit(1, {0x10}));
        w.run(1700);
        CHECK(w.restarts == (early ? 1u : 0u) && w.times(1, 0x10) == (early ? 1u : 0u));
        w.run(4600);
        CHECK(w.restarts == 1 && w.times(1, 0x10) == 1 && (w.looks == 0) == (look == 0));
        if (look == 2) CHECK(w.looks >= 9);

        Driver u;                       // cannot be read: as before
        u.look = look;
        u.shades = -1;
        CHECK(u.submit(7, {kWaits}));
        u.run(5900);
        CHECK(u.restarts == 0);
        u.run(200);
        CHECK(u.restarts == 1);
    }
    Watch off = {};
    for (uint64_t t = 1; t < 100000; t += 16) CHECK(!stuck(off, 2, 1, 0, t, 0u, kLookAct, [] { return 0; }));
}

void anyOrderAnyFence() {   // random programs, hangs and lengths, over the wrap of the fence; what is lost belongs to who hung
    std::mt19937 random(4711);
    for (int round = 0; round < 60; ++round) {
        Driver d(0xffffffffu - random() % 300u);
        std::map<uint64_t, uint32_t> sent;
        uint64_t next = 0x100;
        for (int step = 0; step < 300; ++step) {
            const uint32_t s = 1 + random() % 6;
            const bool bad = s == 5 && random() % 40 == 0;
            std::vector<uint64_t> ibs(1 + random() % 20);
            for (uint64_t &ib : ibs) ib = next++;
            if (bad) ibs[random() % ibs.size()] = kEndless;
            if (d.room(ibs.size()) && d.submit(s, ibs)) for (const uint64_t ib : ibs) sent[ib] = s;
            if (random() % 9 == 0 && d.room(0)) d.own();
            d.run(16u * (random() % 3));
        }
        d.run(60000);
        CHECK(d.retired == d.issued && d.allLost == 0);
        for (const auto &x : sent) if (x.second != 5) CHECK(d.times(x.second, x.first) == 1);
    }
}

void theJournal() {
    auto j = std::make_unique<Journal>();
    std::vector<uint64_t> ib(128);
    std::vector<uint32_t> dw(128);
    std::mt19937 random(7);
    std::deque<std::pair<uint32_t, std::vector<uint64_t>>> truth;
    uint32_t done = 0xfffffff0u, last = done;
    for (int n = 0; n < 20000; ++n) {
        const uint32_t k = 1 + random() % 128;
        for (uint32_t i = 0; i < k; ++i) { ib[i] = random(); dw[i] = random(); }
        const bool ok = note(*j, done, ++last, 3, 9, ib.data(), dw.data(), k);
        while (!truth.empty() && passed(done, truth.front().first)) truth.pop_front();
        size_t words = 0;
        for (const auto &t : truth) words += t.second.size();
        CHECK(ok == (truth.size() < kJobs && words + k <= kIbs));
        if (ok) truth.push_back({last, {ib.begin(), ib.begin() + k}});
        for (const auto &t : truth) {
            const Job *const job = find(*j, t.first);
            CHECK(job != nullptr && job->ibs == t.second.size());
            if (job && random() % 8 == 0) for (uint32_t i = 0; i < job->ibs; ++i) CHECK(j->ibs[(job->first + i) % kIbs].at == t.second[i]);
        }
        if (random() % 2) done += random() % (last - done + 1u);
    }
}

}  // namespace

int main() {
    theOthersLoseNothing(false);
    theOthersLoseNothing(true);
    whoHangsItAgainAndAgain();
    aBrokenGpuIsNotTheirFault();
    aNewJobIsJudgedOnItsOwn();
    twoBadOnes();
    whatCannotBeRepeated();
    aLongComputationIsNoHang();
    anyOrderAnyFence();
    theJournal();
    if (failures) return std::printf("gpu_jobs_host_test: %d failure(s)\n", failures), 1;
    std::puts("gpu_jobs_host_test: all passed (a hang costs the program that caused it, the others run again)");
    return 0;
}
