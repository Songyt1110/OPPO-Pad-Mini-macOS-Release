/*
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * IOSurfaceLock waits until the GPU has finished writing the surface. The part that needs no kernel, shared by the driver
 * (Opd2515AgxAccelerator.cpp) and the host test (tests/agx_surface_host_test.cpp, against a model of IOSurface.kext).
 *
 * How IOSurface does it: a surface has a list of "device caches", one for each device that uses it, and one of them can be the
 * current one: that device wrote the surface last. A CPU lock (IOSurface::lockSurface, reached only from IOSurface's own user
 * client; the display does not call it) takes the current one off, lets go of the surface's lock, and calls the cache's control
 * function: wait (2), then "give back the reference I took for this call" (3). A lock for writing asks every cache of the list if
 * none is current. The driver never had a cache, so a lock returned while the GPU was still drawing.
 *
 * What the driver does now:
 *   - a surface the client named (below) gets a cache from IOSurface::deviceCacheForAccelerator, which lists it with the surface.
 *     A cache that is not listed panics the kernel when such a surface is emptied and asked for again
 *     (IOSurfaceSetPurgeable: Empty, then NonVolatile);
 *   - a submission that wrote the surface notes its fence here and makes the cache the current one, before it returns to its
 *     program;
 *   - the control function waits for that fence, at most 250 ms (50 ms in the compositor), and never takes a lock of the driver.
 *
 * Who counts as the last writer: ONLY an access with both bits, read and write (3). Write without read (2) means "may be written":
 * the client's residency sets name what shaders can reach, not what they write, and the kernel cleans and invalidates the CPU's
 * cache for it as for a write, but nobody waits for it. Otherwise every lock would wait for everything that is resident.
 *
 * Order of the two sides, without a common lock. The driver: note the fence, full barrier, look whether the cache is the current
 * one, make it so if not. The lock: take the current one off (under the surface's lock), full barrier, read the fence. So either
 * the lock sees the fence, or the driver sees that its cache was taken off and puts it back for the next lock.
 *
 * How long: whoever comes to a surface while somebody waits for it sleeps in IOSurface until that wait is over, with no limit of its
 * own. So the compositor's 50 ms hold only together with everybody's limit: 250 + 50 ms behind one program that waits. A program that
 * reads back a job which takes longer gets its lock after 250 ms with the picture not finished, as it always did before the driver had
 * caches (`late` counts them). Who wants the end of a long job waits for the command buffer; that wait has no such limit.
 *
 * Learnt from the OnePlus Pad 2 Pro port, github.com/yzddmr6/onepluspad-2pro-macos, commits 0bc4e3660 and 14e60b833 (MIT): the
 * device cache as the place for this, the control function's operations and their meaning, the trap with a cache that is not
 * listed, and testing against a model of IOSurface.kext. The code is our own; theirs orders all work by surface, ours has one fence.
 */
#ifndef OPD2515_AGX_SURFACE_H
#define OPD2515_AGX_SURFACE_H

#include <stdint.h>

namespace opd2515_surface {

// ---- a manifest's access (bits 31:30 of pages_and_flags) ----
enum : uint32_t { kAccessRead = 1u, kAccessMayWrite = 2u, kAccessReadWrite = 3u };
constexpr bool invalidatesCpuLines(uint32_t access) { return (access & 2u) != 0u; }
constexpr bool isLastWriter(uint32_t access) { return access == kAccessReadWrite; }

// ---- the client names an import ----
// BoImport carries an address only. Afterwards the client calls SetMetadata (method 9) on the handle it got, with 12 bytes of text:
// "IOSurfID", then IOSurfaceGetID() as 32 bits, low byte first. Kernels that do not know it store it and do nothing.
constexpr uint32_t kNameBytes = 12u;
inline bool parseName(const char *text, uint32_t bytes, uint32_t *id) {
    const char tag[8] = {'I', 'O', 'S', 'u', 'r', 'f', 'I', 'D'};
    if (bytes != kNameBytes) return false;
    for (unsigned i = 0; i < 8u; ++i) {
        if (text[i] != tag[i]) return false;
    }
    uint32_t v = 0;
    for (unsigned i = 0; i < 4u; ++i) v |= static_cast<uint32_t>(static_cast<uint8_t>(text[8u + i])) << (8u * i);
    *id = v;
    return v != 0u;
}

// The number could be any surface's: the import must be that surface's own memory, from its first page on and not longer than it.
constexpr uint64_t kPageBytes = 4096u;
struct Span { uint64_t first, last, bytes; };       // the first and the last page's physical address; bytes 0: nothing
// at(offset): the physical address there, 0 = none. bytes: whole pages.
template <class At> Span spanOf(uint64_t bytes, At at) {
    if (bytes < kPageBytes || (bytes & (kPageBytes - 1u)) != 0u) return Span{0u, 0u, 0u};
    return Span{at(0u), at(bytes - kPageBytes), bytes};
}
// A surface may begin inside a page; the import begins with that page.
template <class At> bool isItsMemory(const Span &import, uint64_t surfaceBytes, At at) {
    if (import.bytes == 0u || import.first == 0u || import.last == 0u || surfaceBytes == 0u) return false;
    const uint64_t begin = at(0u), head = begin & (kPageBytes - 1u);
    if (begin - head != import.first || import.bytes - 1u > ((head + surfaceBytes - 1u) | (kPageBytes - 1u))) return false;
    return import.bytes == kPageBytes || at(import.bytes - kPageBytes - head) == import.last;
}

// ---- how long a CPU lock waits, in ms ----
constexpr uint32_t waitLimitMs(bool compositor) { return compositor ? 50u : 250u; }

// ---- the surfaces that are watched ----
// Open addressing, keyed by the cache. watch() and drop() run under one lock of the caller's; lastWrite() takes none: whoever calls
// it holds a reference to the cache, so its key cannot come to mean another one while it looks.
struct Entry {
    void *cache;            // nullptr: never used since the slots behind it were; kGone: removed
    void *surface;
    uint32_t refs;          // buffers of the connections that import it, and submissions that note a write
    uint32_t fence;         // the last submission that wrote it, 0 = none
};
struct Table {
    Entry *entries;
    uint32_t size;          // a power of two
    uint32_t used, full;    // now, and how often there was no room
};
constexpr uint32_t kTableEntries = 1024u;   // 24 KiB, made at the first name

inline void *goneKey() { return reinterpret_cast<void *>(static_cast<uintptr_t>(1)); }
inline uint32_t slotOf(const Table &t, const void *cache) {
    const uint64_t v = reinterpret_cast<uintptr_t>(cache);
    return static_cast<uint32_t>((v >> 4) * 0x9e3779b97f4a7c15ULL >> 40) & (t.size - 1u);
}

// One more user of the cache's entry. *fresh: the entry is new and has taken the caller's references to cache and surface; if not,
// they are the caller's to give back. -1: no room.
inline int watch(Table &t, void *cache, void *surface, bool *fresh) {
    int room = -1;
    *fresh = false;
    for (uint32_t n = 0, i = slotOf(t, cache); n < t.size; ++n, i = (i + 1u) & (t.size - 1u)) {
        Entry &e = t.entries[i];
        void *const key = __atomic_load_n(&e.cache, __ATOMIC_RELAXED);
        if (key == cache) {
            __atomic_add_fetch(&e.refs, 1u, __ATOMIC_ACQ_REL);
            return static_cast<int>(i);
        }
        if (key == goneKey() || key == nullptr) {
            if (room < 0) room = static_cast<int>(i);
            if (key == nullptr) break;
        }
    }
    if (room < 0) {
        t.full = t.full + 1u;
        return -1;
    }
    Entry &e = t.entries[room];
    e.surface = surface;
    __atomic_store_n(&e.fence, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&e.refs, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&e.cache, cache, __ATOMIC_RELEASE);
    t.used = t.used + 1u;
    *fresh = true;
    return room;
}

// Somebody who already has the entry (a buffer that names it, under its connection's lock) keeps it for a while longer.
inline void hold(Table &t, int slot) { __atomic_add_fetch(&t.entries[slot].refs, 1u, __ATOMIC_ACQ_REL); }

// One user less, if it is not the last one: no lock needed, the entry stays.
inline bool letGo(Table &t, int slot) {
    uint32_t *const at = &t.entries[slot].refs;
    uint32_t was = __atomic_load_n(at, __ATOMIC_RELAXED);
    while (was > 1u) {
        if (__atomic_compare_exchange_n(at, &was, was - 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) return true;
    }
    return false;
}

// One user less. True: that was the last, the entry is gone and *cache, *surface are the caller's to release, without the lock.
inline bool drop(Table &t, int slot, void **cache, void **surface) {
    Entry &e = t.entries[slot];
    if (__atomic_sub_fetch(&e.refs, 1u, __ATOMIC_ACQ_REL) != 0u) return false;
    *cache = e.cache;
    *surface = e.surface;
    e.surface = nullptr;
    t.used = t.used - 1u;
    // Removed keys right before a free slot lead nowhere: free again, so that a search stays short.
    uint32_t i = static_cast<uint32_t>(slot);
    void *const next = __atomic_load_n(&t.entries[(i + 1u) & (t.size - 1u)].cache, __ATOMIC_RELAXED);
    __atomic_store_n(&e.cache, next == nullptr ? nullptr : goneKey(), __ATOMIC_RELEASE);
    while (next == nullptr) {
        i = (i - 1u) & (t.size - 1u);
        if (__atomic_load_n(&t.entries[i].cache, __ATOMIC_RELAXED) != goneKey()) break;
        __atomic_store_n(&t.entries[i].cache, nullptr, __ATOMIC_RELEASE);
    }
    return true;
}

// Fences count up and wrap: the later one stays, whichever submission gets here first.
inline void noteWrite(Table &t, int slot, uint32_t fence) {
    uint32_t *const at = &t.entries[slot].fence;
    uint32_t was = __atomic_load_n(at, __ATOMIC_RELAXED);
    while ((was == 0u || static_cast<int32_t>(fence - was) > 0) &&
           !__atomic_compare_exchange_n(at, &was, fence, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
    }
}

inline bool lastWrite(const Table &t, const void *cache, uint32_t *fence) {
    const Entry *const entries = __atomic_load_n(&t.entries, __ATOMIC_ACQUIRE);
    if (entries == nullptr) return false;
    for (uint32_t n = 0, i = slotOf(t, cache); n < t.size; ++n, i = (i + 1u) & (t.size - 1u)) {
        const void *const key = __atomic_load_n(&entries[i].cache, __ATOMIC_ACQUIRE);
        if (key == nullptr) return false;
        if (key != cache) continue;
        const uint32_t f = __atomic_load_n(&entries[i].fence, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&entries[i].cache, __ATOMIC_ACQUIRE) != cache || f == 0u) return false;
        *fence = f;
        return true;
    }
    return false;
}

// ---- the driver's side, over the few things it needs from the system ----
// Os: done(fence), wait(fence, ms) -> 0 or not, limitMs(), now(); cacheFor(surface) -> retained and listed, or null;
// setControl(cache); current(surface); setCurrent(cache); markValid(cache); signal(event, value); release(object); lockTable(),
// unlockTable().
enum : uint32_t { kCacheWait = 2u, kCacheRelease = 3u, kCacheSignal = 9u };
struct SignalRequest {              // the argument of operation 9 (IOSurfaceDeviceCache::signalEventOperation)
    uint64_t operation, value;
    void *event;
    int32_t result;
};
struct Stats {
    uint32_t named, refused;        // surfaces with a cache; names that led to none
    uint32_t other;                 // of these: the import is not that surface's memory
    uint32_t marks;                 // times a cache was made the current one
    uint32_t asked, waited, late;   // waits asked for; the GPU was not done yet; it was not done in time either
    uint64_t waitedAbs, longestAbs;
};

template <class Os>
void waitForWriter(Os &os, const Table &t, Stats &s, const void *cache) {
    uint32_t fence = 0;
    __atomic_add_fetch(&s.asked, 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (!lastWrite(t, cache, &fence) || os.done(fence)) return;
    const uint64_t began = os.now();
    const bool ok = os.wait(fence, os.limitMs()) == 0;
    const uint64_t took = os.now() - began;
    __atomic_add_fetch(&s.waited, 1u, __ATOMIC_RELAXED);
    if (!ok) __atomic_add_fetch(&s.late, 1u, __ATOMIC_RELAXED);
    __atomic_add_fetch(&s.waitedAbs, took, __ATOMIC_RELAXED);
    if (took > __atomic_load_n(&s.longestAbs, __ATOMIC_RELAXED)) __atomic_store_n(&s.longestAbs, took, __ATOMIC_RELAXED);
}

// The cache's control function. 2, 3 and 9 come without the surface's lock. Everything else is not for us; 4 (the cache goes) and 5
// come with it, and must do nothing. A wait that ran out counts as over: the lock returns, as it always did, and is counted.
template <class Os>
void control(Os &os, const Table &t, Stats &s, void *cache, uint32_t operation, uint64_t argument) {
    if (operation == kCacheWait) {
        waitForWriter(os, t, s, cache);
    } else if (operation == kCacheRelease) {
        os.release(cache);
    } else if (operation == kCacheSignal) {
        SignalRequest *const r = reinterpret_cast<SignalRequest *>(static_cast<uintptr_t>(argument));
        waitForWriter(os, t, s, cache);
        os.signal(r->event, r->value);
        r->result = 0;
    }
}

template <class Os>
void detach(Os &os, Table &t, int slot) {
    void *cache = nullptr, *surface = nullptr;
    if (letGo(t, slot)) return;
    os.lockTable();
    const bool last = drop(t, slot, &cache, &surface);
    os.unlockTable();
    if (last) {                     // takes the surface's lock
        os.release(cache);
        os.release(surface);
    }
}

// A surface the client named; takes over the caller's reference to it. Without any lock of the driver: IOSurface takes its own.
template <class Os>
int attach(Os &os, Table &t, Stats &s, void *surface) {
    bool fresh = false;
    void *const cache = os.cacheFor(surface);
    if (cache == nullptr) {
        os.release(surface);
        return -1;
    }
    os.setControl(cache);           // before anybody can make it the current one
    os.lockTable();
    const int slot = watch(t, cache, surface, &fresh);
    os.unlockTable();
    if (!fresh) {
        os.release(cache);
        os.release(surface);
    } else {
        __atomic_add_fetch(&s.named, 1u, __ATOMIC_RELAXED);
    }
    return slot;
}

// A submission wrote the surface: after its fence is known, before it returns to its program, and without any lock of the driver.
// Each time the surface is told that its memory holds the picture, also when our cache is still the current one since the last write:
// a surface that was emptied and asked for again keeps its current cache but has forgotten this, and would be emptied at once the next
// time it is made volatile. It takes the surface's lock for a moment and leaves its seed alone.
template <class Os>
void wrote(Os &os, Table &t, Stats &s, int slot, uint32_t fence) {
    noteWrite(t, slot, fence);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (os.current(t.entries[slot].surface) != t.entries[slot].cache) {
        os.setCurrent(t.entries[slot].cache);
        __atomic_add_fetch(&s.marks, 1u, __ATOMIC_RELAXED);
    }
    os.markValid(t.entries[slot].cache);
}

}  // namespace opd2515_surface

#endif  // OPD2515_AGX_SURFACE_H
