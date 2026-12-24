// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C host test (ASan+UBSan) for Opd2515AgxSurface.h: IOSurfaceLock waits until the GPU has finished writing the surface.
//
// The driver's half runs here against a model of IOSurface.kext as it is in macOS 27.3 (26C5035r): read from the disassembly of
// IOSurface::lockSurface, synchronize_device_caches, set_current_device_cache, deviceCacheForAccelerator, setPurgeable and
// IOSurfaceDeviceCache::release. The idea of such a model, whose lock tells a thread that takes it twice, and the case "emptied, then
// asked for again" are from the OnePlus Pad 2 Pro port (github.com/yzddmr6/onepluspad-2pro-macos, 14e60b833,
// drivers/soc/gpu/tests/IOSurfaceModel.h, MIT). What a surface must hold after a lock is decided by the simulated GPU, not by the driver.

#include "Opd2515AgxSurface.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <list>
#include <map>
#include <mutex>
#include <random>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace opd2515_surface;

int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

// ---- IOSurface.kext ----
class Mutex {   // one a surface; the kernel panics when its owner takes it again
    std::mutex m_;
    std::atomic<std::thread::id> owner_{};
public:
    bool mine() const { return owner_ == std::this_thread::get_id(); }
    void lock() {
        if (mine()) {
            std::printf("FAIL: panic: Mutex is unexpectedly owned by thread\n");
            std::_Exit(1);
        }
        m_.lock();
        owner_ = std::this_thread::get_id();
    }
    void unlock() { owner_ = std::thread::id(); m_.unlock(); }
};

struct Object { virtual ~Object() = default; virtual void retain() = 0; virtual void release() = 0; };

struct Surface;
struct Cache final : Object {
    std::atomic<int> refs{1};
    Surface *const surface;
    void *const accelerator;
    const unsigned id;          // 0 is the CPU: a lock does not wait for a "device" with its own number
    void (*func)(void *, Cache *, unsigned, unsigned long long, unsigned long long) = nullptr;
    Cache(Surface *s, void *a, unsigned i) : surface(s), accelerator(a), id(i) {}
    void retain() override { ++refs; }
    void release() override;
    void call(unsigned op, unsigned long long arg = 0) { if (func) func(accelerator, this, op, arg, 0); }
};

struct Surface final : Object {
    enum Purge { NonVolatile, Volatile, Empty };
    Mutex lock;
    std::atomic<int> refs{1};
    std::atomic<Cache *> current{nullptr};     // not retained; read without the lock by getCurrentDeviceCache
    std::list<Cache *> caches;
    std::atomic<unsigned> settling{0}, sleepers{0};
    unsigned seed = 1;
    bool memoryValid = true;                   // bit 3 of the flags at +1000: set_current_device_cache clears it, processorDataUpdated sets it
    Purge purge = NonVolatile;
    std::atomic<uint32_t> pixels{0};           // the last job whose drawing has reached memory

    void retain() override { ++refs; }
    void release() override { --refs; }

    std::list<Cache *> listed() { for (Cache *c : caches) c->retain(); return caches; }
    void synchronize(bool writes) {            // lock held, as on return
        while (settling) { ++sleepers; lock.unlock(); std::this_thread::yield(); lock.lock(); --sleepers; }    // no limit of its own
        Cache *const c = current;
        if (c && c->id != 0) {
            c->retain();
            current = nullptr;
            ++settling;
            lock.unlock();
            c->call(0); c->call(2, !writes); c->call(3);
            lock.lock();
            --settling;
        } else if (writes) {
            const std::list<Cache *> all = listed();
            lock.unlock();
            for (Cache *x : all) { x->call(2); x->call(3); }
            lock.lock();
        }
    }
    bool cpuLock(bool writes, bool avoidSync = false) {
        lock.lock();
        const bool refused = avoidSync && current != nullptr;       // kIOReturnCannotLock
        if (!refused && !avoidSync) synchronize(writes);
        if (!refused && writes) ++seed;
        lock.unlock();
        return !refused;
    }
    Purge setPurgeable(Purge state) {
        lock.lock();
        const Purge old = purge;
        purge = state == Volatile && current && !memoryValid ? Empty : state;
        if (old != Empty || state != NonVolatile) {
            const std::list<Cache *> all = listed();
            lock.unlock();
            for (Cache *c : all) { c->call(7, state); c->call(3); }
            lock.lock();
        } else if (memoryValid = false; caches.empty()) {            // what was in memory is gone
            if (Cache *c = current) { c->retain(); c->release(); }   // the panic: release() takes the lock
        } else {
            Cache *const c = current;
            if (c) c->retain();
            const std::list<Cache *> all = listed();
            lock.unlock();
            if (c) { c->call(6); c->call(3); }
            for (Cache *x : all) { x->call(6); x->call(3); }
            lock.lock();
            for (Cache *x : caches) x->call(5);
        }
        lock.unlock();
        return old;
    }
};
void Cache::release() {
    Surface *const s = surface;
    s->retain();
    s->lock.lock();
    if (--refs == 0) {
        call(4);
        s->caches.remove(this);
        if (s->current == this) s->current = nullptr;
        s->release();
        delete this;
    }
    s->lock.unlock();
    s->release();
}

// ---- the GPU: jobs in order, each writes surfaces; a fence retires when its job is through ----
struct Gpu {
    std::mutex m;
    std::map<uint32_t, std::vector<Surface *>> jobs;
    std::atomic<uint32_t> retired{100};
    uint32_t last = 100;
    bool hung = false;
    uint32_t submit(std::vector<Surface *> writes) {
        std::lock_guard<std::mutex> g(m);
        jobs[++last] = std::move(writes);
        return last;
    }
    bool step() {
        std::lock_guard<std::mutex> g(m);
        const uint32_t next = retired + 1u;
        const auto j = jobs.find(next);
        if (hung || j == jobs.end()) return false;
        for (Surface *s : j->second) s->pixels = next;
        jobs.erase(j);
        retired = next;
        return true;
    }
    bool done(uint32_t f) const { return static_cast<int32_t>(retired - f) >= 0; }
};

// ---- the driver ----
int gAccelerator;
thread_local bool compositor = false;       // this thread is WindowServer's
struct Os;
Os *gOs;
Table gTable;
Stats gStats;
void entry(void *accelerator, Cache *cache, unsigned op, unsigned long long a, unsigned long long b);

struct Os {
    Gpu &gpu;
    std::mutex tableLock;
    std::thread::id tableOwner{};
    bool threaded = false;
    std::atomic<uint32_t> waits{0}, setCurrents{0};
    std::atomic<uint64_t> clock{0};
    uint32_t limit = 1000;                                  // 0: the driver's own
    std::function<void()> onWait;
    uint64_t signalled = 0;
    explicit Os(Gpu &g) : gpu(g) {}

    bool done(uint32_t f) { return gpu.done(f); }
    int wait(uint32_t f, uint32_t ms) {
        ++waits;
        if (onWait) std::exchange(onWait, nullptr)();
        for (uint32_t t = 0; t < ms || threaded; ++t) {     // a step is a millisecond
            if (gpu.done(f)) return 0;
            if (threaded) std::this_thread::yield(); else (void)gpu.step();
            ++clock;
        }
        return gpu.done(f) ? 0 : -1;
    }
    uint32_t limitMs() { return limit ? limit : waitLimitMs(compositor); }
    uint64_t now() { return clock; }
    void *cacheFor(void *surface) {
        Surface *const s = static_cast<Surface *>(surface);
        s->lock.lock();
        Cache *found = nullptr;
        for (Cache *c : s->caches) if (c->accelerator == &gAccelerator) found = c;
        if (found) found->retain();
        else { s->retain(); s->caches.push_front(found = new Cache(s, &gAccelerator, 1)); }
        s->lock.unlock();
        return found;
    }
    void setControl(void *cache) { static_cast<Cache *>(cache)->func = entry; }
    void *current(void *surface) { return static_cast<Surface *>(surface)->current; }
    void setCurrent(void *cache) {
        Cache *const c = static_cast<Cache *>(cache);
        ++setCurrents;
        CHECK(tableOwner != std::this_thread::get_id());    // never the surface's lock inside the table's
        c->surface->lock.lock();
        if (c->surface->current == nullptr || c->surface->current == c) { c->surface->current = c; ++c->surface->seed; c->surface->memoryValid = false; }
        c->surface->lock.unlock();
    }
    void markValid(void *cache) {                           // processorDataUpdated(false): the seed stays
        Cache *const c = static_cast<Cache *>(cache);
        CHECK(tableOwner != std::this_thread::get_id());
        c->surface->lock.lock();
        c->surface->memoryValid = true;
        c->surface->lock.unlock();
    }
    void signal(void *, uint64_t value) { signalled = value; }
    void release(void *object) {
        CHECK(tableOwner != std::this_thread::get_id());
        static_cast<Object *>(object)->release();
    }
    void lockTable() { tableLock.lock(); tableOwner = std::this_thread::get_id(); }
    void unlockTable() { tableOwner = std::thread::id(); tableLock.unlock(); }
};
void entry(void *, Cache *cache, unsigned op, unsigned long long a, unsigned long long) { control(*gOs, gTable, gStats, static_cast<Object *>(cache), op, a); }

struct Rig {
    Gpu gpu;
    Os os{gpu};
    std::vector<Entry> room = std::vector<Entry>(64);
    Rig() { gOs = &os; gTable = Table{room.data(), 64u, 0u, 0u}; gStats = Stats{}; }
    int import(Surface &s) { s.retain(); return attach(os, gTable, gStats, static_cast<void *>(static_cast<Object *>(&s))); }
    // One submission: draws into `real` in truth; the client's manifest gives the surface this access.
    uint32_t draw(Surface &s, int slot, uint32_t access) {
        const uint32_t f = gpu.submit({&s});
        if (slot >= 0 && isLastWriter(access)) wrote(os, gTable, gStats, slot, f);
        return f;
    }
};

void theWire() {
    uint32_t id = 0;
    const char good[12] = {'I', 'O', 'S', 'u', 'r', 'f', 'I', 'D', 0x78, 0x56, 0x34, 0x12};
    CHECK(parseName(good, 12, &id) && id == 0x12345678u);
    CHECK(!parseName(good, 11, &id) && !parseName(good, 13, &id));
    char bad[12];
    for (unsigned i = 0; i < 8; ++i) {
        for (unsigned k = 0; k < 12; ++k) bad[k] = good[k];
        bad[i] ^= 1;
        CHECK(!parseName(bad, 12, &id));
    }
    const char zero[12] = {'I', 'O', 'S', 'u', 'r', 'f', 'I', 'D', 0, 0, 0, 0};
    CHECK(!parseName(zero, 12, &id));       // no surface has the number 0
    CHECK(!isLastWriter(0) && !isLastWriter(1) && !isLastWriter(2) && isLastWriter(3));
    CHECK(!invalidatesCpuLines(0) && !invalidatesCpuLines(1) && invalidatesCpuLines(2) && invalidatesCpuLines(3));
}

void aLockWaitsForTheWriter() {
    {   // as it was: a surface nobody named; the lock returns and the picture is not there
        Rig r;
        Surface s;
        const uint32_t f = r.draw(s, -1, kAccessReadWrite);
        CHECK(s.cpuLock(false) && s.pixels != f);
        (void)r.gpu.step();
    }
    for (const bool writes : {false, true}) {
        Rig r;
        Surface s;
        const int slot = r.import(s);
        CHECK(slot >= 0 && gStats.named == 1);
        uint32_t f = 0;
        for (int i = 0; i < 5; ++i) f = r.draw(s, slot, kAccessReadWrite);
        CHECK(s.cpuLock(writes) && s.pixels == f);
        CHECK(r.os.waits == 1 && gStats.waited == 1 && gStats.late == 0 && gStats.waitedAbs == 5 && gStats.longestAbs == 5);
        CHECK(s.cpuLock(writes) && r.os.waits == 1);         // nothing new: at once
        f = r.draw(s, slot, kAccessReadWrite);              // and the next drawing is waited for again
        CHECK(s.cpuLock(writes) && s.pixels == f && r.os.waits == 2);
        detach(r.os, gTable, slot);
        CHECK(s.refs == 1 && s.caches.empty() && s.current == nullptr && gTable.used == 0);
    }
}

void onlyTheLastWriterCounts() {
    Rig r;
    Surface s, texture;
    const int slot = r.import(s), other = r.import(texture);
    const uint32_t f = r.draw(s, slot, kAccessReadWrite);
    while (r.gpu.step()) {}
    for (int i = 0; i < 50; ++i) {                          // resident in 50 jobs, sampled in 50: neither writes it for certain
        (void)r.draw(s, slot, kAccessMayWrite);
        (void)r.draw(texture, other, kAccessRead);
    }
    CHECK(s.cpuLock(false) && s.pixels >= f && texture.cpuLock(true) && r.os.waits == 0);
    while (r.gpu.step()) {}
    detach(r.os, gTable, slot);
    detach(r.os, gTable, other);
}

void doneMeansAtOnce() {
    Rig r;
    Surface s;
    const int slot = r.import(s);
    (void)r.draw(s, slot, kAccessReadWrite);
    while (r.gpu.step()) {}
    r.os.tableLock.lock();                                  // held by somebody else: the lock's way must not need it
    CHECK(s.cpuLock(false) && s.cpuLock(true));
    r.os.tableLock.unlock();
    CHECK(gStats.asked == 2 && gStats.waited == 0 && r.os.waits == 0);
    detach(r.os, gTable, slot);
}

void aHangDoesNotHoldTheProgram() {
    Rig r;
    Surface s;
    const int slot = r.import(s);
    (void)r.draw(s, slot, kAccessReadWrite);
    r.gpu.hung = true;
    r.os.limit = 50;
    CHECK(s.cpuLock(true) && gStats.late == 1 && gStats.waitedAbs == 50);
    r.gpu.hung = false;
    while (r.gpu.step()) {}
    detach(r.os, gTable, slot);
}

// A program waits for its long job; the compositor comes to the same surface and sleeps in IOSurface until that wait is over, whatever
// its own limit is. A frame or two late is a hiccup, a second is a desktop that stands still.
void theCompositorBehindAWaitingProgram() {
    for (const bool writes : {false, true}) {
        Rig r;
        Surface s;
        const int slot = r.import(s);
        r.os.limit = 0;
        r.gpu.hung = true;
        (void)r.draw(s, slot, kAccessReadWrite);
        uint64_t came = 0, went = 0;
        std::thread server;
        r.os.onWait = [&] {
            came = r.os.clock;
            server = std::thread([&] { compositor = true; CHECK(s.cpuLock(writes)); went = r.os.clock; });
            while (s.sleepers == 0) std::this_thread::yield();
        };
        CHECK(s.cpuLock(false));                            // the program's
        server.join();
        CHECK(went - came >= 200 && went - came <= 300);    // the program's 250, and its own 50 if it writes
        CHECK(r.os.waits == (writes ? 2u : 1u) && gStats.late == r.os.waits);
        r.gpu.hung = false;
        while (r.gpu.step()) {}
        detach(r.os, gTable, slot);
    }
    Rig r;                                                  // first at the surface, it has its own limit
    Surface s;
    const int slot = r.import(s);
    r.os.limit = 0;
    r.gpu.hung = true;
    (void)r.draw(s, slot, kAccessReadWrite);
    compositor = true;
    CHECK(s.cpuLock(true) && r.os.clock == 50);
    compositor = false;
    r.gpu.hung = false;
    while (r.gpu.step()) {}
    detach(r.os, gTable, slot);
}

void emptiedAndAskedForAgain() {
    Rig r;
    Surface s;
    const int slot = r.import(s);
    (void)r.draw(s, slot, kAccessReadWrite);
    while (r.gpu.step()) {}
    CHECK(s.setPurgeable(Surface::Empty) == Surface::NonVolatile);
    CHECK(s.setPurgeable(Surface::NonVolatile) == Surface::Empty);
    (void)r.draw(s, slot, kAccessReadWrite);
    while (r.gpu.step()) {}
    CHECK(s.setPurgeable(Surface::Volatile) == Surface::NonVolatile);
    CHECK(s.setPurgeable(Surface::NonVolatile) == Surface::Volatile);      // the picture is in memory: not lost
    // Made volatile, and the kernel took the pages: IOSurface empties it. Our cache stays the current one all the time.
    for (int round = 0; round < 3; ++round) {
        const unsigned before = r.os.setCurrents;
        CHECK(s.current != nullptr && s.setPurgeable(Surface::Empty) == Surface::NonVolatile);
        CHECK(s.setPurgeable(Surface::NonVolatile) == Surface::Empty && !s.memoryValid);
        (void)r.draw(s, slot, kAccessReadWrite);
        while (r.gpu.step()) {}
        CHECK(s.memoryValid && r.os.setCurrents == before);
        CHECK(s.setPurgeable(Surface::Volatile) == Surface::NonVolatile);
        CHECK(s.setPurgeable(Surface::NonVolatile) == Surface::Volatile);
    }
    detach(r.os, gTable, slot);
    CHECK(s.refs == 1);
}

// A client's name for an import counts only if the import is that surface's memory. Physical pages, as the driver compares them.
void theImportIsTheSurfaces() {
    using Pages = std::vector<uint64_t>;
    const auto at = [](const Pages &p, uint64_t head = 0) {
        return [&p, head](uint64_t offset) -> uint64_t { offset += head; return offset / 4096 < p.size() ? p[offset / 4096] + offset % 4096 : 0; };
    };
    const Pages surface{0x9000, 0x4000, 0x7000, 0x1000}, other{0x20000, 0x21000, 0x22000, 0x23000};
    const Span whole = spanOf(4 * 4096, at(surface));
    CHECK(whole.first == 0x9000 && whole.last == 0x1000 && whole.bytes == 4 * 4096);
    CHECK(isItsMemory(whole, 4 * 4096, at(surface)));
    CHECK(isItsMemory(whole, 3 * 4096 + 1, at(surface)));                               // the client rounds up to whole pages
    CHECK(!isItsMemory(whole, 3 * 4096, at(surface)));                                  // longer than the surface
    CHECK(isItsMemory(spanOf(2 * 4096, at(surface)), 4 * 4096, at(surface)));           // a part, from its beginning
    CHECK(isItsMemory(spanOf(4096, at(surface)), 100, at(surface)));
    CHECK(!isItsMemory(whole, 4 * 4096, at(other)));                                    // the number of another surface
    CHECK(!isItsMemory(spanOf(4096, at(surface, 4096)), 4 * 4096, at(surface)));        // not from its beginning
    CHECK(!isItsMemory(Span{0x9000, 0x8000, 4 * 4096}, 4 * 4096, at(surface)));         // begins alike, goes on elsewhere
    CHECK(isItsMemory(whole, 4 * 4096 - 0x100, at(surface, 0x100)));                    // the surface begins inside its first page
    CHECK(isItsMemory(whole, 3 * 4096, at(surface, 0x100)));
    CHECK(!isItsMemory(whole, 3 * 4096 - 0x100, at(surface, 0x100)));
    for (const uint64_t bytes : {0ull, 1ull, 4095ull, 4097ull}) CHECK(spanOf(bytes, at(surface)).bytes == 0);
    CHECK(!isItsMemory(Span{}, 4 * 4096, at(surface)) && !isItsMemory(whole, 0, at(surface)));
    CHECK(!isItsMemory(spanOf(4096, at(Pages{})), 4096, at(Pages{})));                  // no page is not the same page
}

void framesLeaveTheSeedAlone() {
    Rig r;
    Surface s;
    const int slot = r.import(s);
    const unsigned seed = s.seed;
    for (int i = 0; i < 100; ++i) { (void)r.draw(s, slot, kAccessReadWrite); (void)r.gpu.step(); }
    CHECK(r.os.setCurrents == 1 && s.seed == seed + 1);     // the clients clean a surface again when its seed changes
    CHECK(!s.cpuLock(true, true));                          // "avoid sync" is refused while the GPU is the last writer
    CHECK(s.cpuLock(false) && s.cpuLock(true, true));
    detach(r.os, gTable, slot);
}

void twoProgramsOneSurface() {
    Rig r;
    Surface s;
    const int a = r.import(s), b = r.import(s);
    CHECK(a == b && gTable.used == 1 && gStats.named == 1 && s.refs == 3 && s.caches.size() == 1);
    const uint32_t f = r.draw(s, a, kAccessReadWrite);
    detach(r.os, gTable, b);
    CHECK(gTable.used == 1 && s.cpuLock(false) && s.pixels == f);
    hold(gTable, a);                                        // a submission in flight while the buffer is freed
    detach(r.os, gTable, a);
    CHECK(gTable.used == 1);
    detach(r.os, gTable, a);
    CHECK(gTable.used == 0 && s.refs == 1 && s.caches.empty());
}

void anEventIsSignalledAfterTheWrite() {
    Rig r;
    Surface s;
    const int slot = r.import(s);
    const uint32_t f = r.draw(s, slot, kAccessReadWrite);
    SignalRequest q{0, 77, nullptr, -1};
    s.current.load()->call(9, reinterpret_cast<uintptr_t>(&q));
    CHECK(s.pixels == f && r.os.signalled == 77 && q.result == 0);
    detach(r.os, gTable, slot);
}

void fencesWrapAndComeOutOfOrder() {
    std::vector<Entry> room(8);
    Table t{room.data(), 8u, 0u, 0u};
    int x = 0, y = 0;
    bool fresh = false;
    uint32_t f = 0;
    const int slot = watch(t, &x, &y, &fresh);
    CHECK(slot >= 0 && fresh && !lastWrite(t, &x, &f));     // never written
    noteWrite(t, slot, 0xfffffffeu);
    noteWrite(t, slot, 0xfffffff0u);
    CHECK(lastWrite(t, &x, &f) && f == 0xfffffffeu);
    noteWrite(t, slot, 3u);
    noteWrite(t, slot, 0xffffffffu);
    CHECK(lastWrite(t, &x, &f) && f == 3u);
}

void theTableAgainstAMap() {
    std::vector<Entry> room(32);
    Table t{room.data(), 32u, 0u, 0u};
    std::vector<uint64_t> objects(80);
    std::map<int, std::pair<int, uint32_t>> truth;          // object -> references, fence
    std::map<int, int> at;
    std::mt19937 random(829);
    for (int n = 0; n < 200000; ++n) {
        const int o = static_cast<int>(random() % objects.size());
        if (random() % 2) {
            bool fresh = false;
            const int slot = watch(t, &objects[o], &objects[o], &fresh);
            if (truth.count(o)) {
                CHECK(slot == at[o] && !fresh);
                ++truth[o].first;
            } else if (truth.size() == 32) {
                CHECK(slot == -1);
            } else {
                CHECK(slot >= 0 && fresh);
                truth[o] = {1, 0};
                at[o] = slot;
            }
        } else if (truth.count(o)) {
            if (random() % 4 == 0) { noteWrite(t, at[o], static_cast<uint32_t>(n + 1)); truth[o].second = static_cast<uint32_t>(n + 1); }
            void *c = nullptr, *s = nullptr;
            const bool last = drop(t, at[o], &c, &s);
            CHECK(last == (truth[o].first == 1));
            if (last) { CHECK(c == &objects[o] && s == c); truth.erase(o); at.erase(o); } else --truth[o].first;
        }
        const int q = static_cast<int>(random() % objects.size());
        uint32_t f = 0;
        const bool found = lastWrite(t, &objects[q], &f);
        CHECK(found == (truth.count(q) && truth[q].second != 0) && (!found || f == truth[q].second));
        CHECK(t.used == truth.size());
    }
    CHECK(t.full != 0);
}

// Whatever a submission had finished telling before a lock began is in memory when the lock returns, with everybody at it at once.
void threads() {
    Rig r;
    r.os.threaded = true;
    Surface s;
    const int slot = r.import(s);
    std::atomic<uint32_t> told{0};
    std::atomic<bool> stop{false};
    std::thread gpu([&] { while (!stop) if (!r.gpu.step()) std::this_thread::yield(); while (r.gpu.step()) {} });
    std::thread draws([&] { for (int i = 0; i < 40000; ++i) told = r.draw(s, slot, kAccessReadWrite); stop = true; });
    std::thread imports([&] { while (!stop) { Surface o; const int n = r.import(o); (void)r.import(s); detach(r.os, gTable, n); detach(r.os, gTable, slot); } });
    std::vector<std::thread> locks;
    std::atomic<int> wrong{0};
    for (int k = 0; k < 2; ++k) {
        locks.emplace_back([&, k] {
            while (!stop) {
                const uint32_t before = told;
                (void)s.cpuLock(k != 0);
                if (before != 0 && static_cast<int32_t>(s.pixels - before) < 0) ++wrong;
            }
        });
    }
    draws.join();
    imports.join();
    for (std::thread &t : locks) t.join();
    gpu.join();
    CHECK(wrong == 0 && gStats.waited != 0);
    detach(r.os, gTable, slot);
    CHECK(s.refs == 1 && gTable.used == 0);
}

}  // namespace

int main() {
    theWire();
    aLockWaitsForTheWriter();
    onlyTheLastWriterCounts();
    doneMeansAtOnce();
    aHangDoesNotHoldTheProgram();
    theCompositorBehindAWaitingProgram();
    emptiedAndAskedForAgain();
    framesLeaveTheSeedAlone();
    theImportIsTheSurfaces();
    twoProgramsOneSurface();
    anEventIsSignalledAfterTheWrite();
    fencesWrapAndComeOutOfOrder();
    theTableAgainstAMap();
    threads();
    if (failures) return std::printf("agx_surface_host_test: %d failure(s)\n", failures), 1;
    std::puts("agx_surface_host_test: all passed (a CPU lock waits for the last writer, and for nobody else)");
    return 0;
}
