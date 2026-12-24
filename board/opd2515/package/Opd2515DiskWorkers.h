// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): large requests to the Data disk are cut into pieces, which threads of the disk's own carry out side by side.
// NativeRamBlock did every request on the thread that asked: read all of it from the storage, then copy all of it, then return. The storage
// stood still during the copy, and the layers above, which send the next piece of a file while the first is on its way, had to wait.
// Small requests stay with the caller: handing them over would cost more than it gives.
#pragma once

#include <stdint.h>

namespace opd2515_disk {

// First in, first out; N is a power of two. The lock is the caller's.
template <typename T, unsigned N> class JobRing {
    static_assert(N != 0u && (N & (N - 1u)) == 0u, "size of the ring");
    T slot_[N];
    unsigned head_ = 0u, count_ = 0u;
public:
    unsigned count() const { return count_; }
    unsigned room() const { return N - count_; }
    bool push(const T &job) {
        if (count_ == N) return false;
        slot_[(head_ + count_) & (N - 1u)] = job;
        ++count_;
        return true;
    }
    bool pop(T *job) {
        if (count_ == 0u) return false;
        *job = slot_[head_];
        head_ = (head_ + 1u) & (N - 1u);
        --count_;
        return true;
    }
};

// limitKb: requests of this size and more go to the threads; 0 = none.
inline bool forWorkers(uint64_t bytes, int limitKb) {
    return limitKb > 0 && bytes >= (static_cast<uint64_t>(limitKb) << 10);
}

constexpr uint64_t kPieceMin = 128u << 10, kPage = 4096u;
// One piece for each of <threads>, not below kPieceMin.
inline uint64_t pieceBytes(uint64_t bytes, unsigned threads) {
    const uint64_t each = (bytes / threads + kPieceMin - 1u) / kPieceMin * kPieceMin;
    return each < kPieceMin ? kPieceMin : each;
}
// Where the piece that starts at <at> ends. Cuts fall on whole pages of the disk: two pieces never share one.
inline uint64_t pieceEnd(uint64_t diskOffset, uint64_t at, uint64_t piece, uint64_t bytes) {
    const uint64_t end = ((diskOffset + at + piece) & ~(kPage - 1u)) - diskOffset;
    return end >= bytes || bytes - end < kPage ? bytes : end;
}
inline unsigned pieceCount(uint64_t diskOffset, uint64_t piece, uint64_t bytes) {
    unsigned n = 0u;
    for (uint64_t at = 0u; at < bytes; at = pieceEnd(diskOffset, at, piece, bytes)) ++n;
    return n;
}

// What the pieces of one request add up to. After an error only the bytes before the first gap count.
struct Tally {
    unsigned left;
    int result;
    uint64_t good;
    void begin(unsigned pieces, uint64_t bytes) { left = pieces; result = 0; good = bytes; }
    // true: this was the last piece
    bool add(uint64_t at, uint64_t bytes, uint64_t done, int why, int unnamed) {
        if (why != 0 || done < bytes) {
            if (at + done < good || result == 0) result = why != 0 ? why : unnamed;
            if (at + done < good) good = at + done;
        }
        return --left == 0u;
    }
};

}  // namespace opd2515_disk

#ifdef KERNEL
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/storage/IOStorage.h>

extern "C" volatile int opd2515_disk_async_kb = 256;   // kern.opd2515.disk_async_kb
extern "C" volatile int opd2515_disk_zero_copy = 0;    // kern.opd2515.disk_zero_copy
extern "C" volatile uint64_t opd2515_disk_zero_count[2] = {};   // requests without a copy, requests that needed one although it was asked for
extern "C" int opd2515_store_pages(uint64_t rel, uint32_t blocks, const uint64_t *pages, int write, int fua);

// The memory of a request, one physical address per 4 KB. false: it is not made of whole pages.
inline bool opd2515_disk_pages(IOMemoryDescriptor *buffer, uint64_t at, uint64_t bytes, uint64_t *pages) {
    for (uint64_t done = 0u; done < bytes;) {
        IOByteCount run = 0u;
        const addr64_t pa = buffer->getPhysicalSegment(at + done, &run, kIOMemoryMapperNone);
        if (pa == 0u || (pa & (opd2515_disk::kPage - 1u)) != 0u || run < opd2515_disk::kPage) return false;
        for (uint64_t in = 0u; in + opd2515_disk::kPage <= run && done < bytes; in += opd2515_disk::kPage, done += opd2515_disk::kPage) *pages++ = pa + in;
    }
    return true;
}

struct Opd2515DiskWhole {
    opd2515_disk::Tally tally;
    bool used;
};
struct Opd2515DiskJob {
    IOMemoryDescriptor *buffer;
    uint64_t offset, bytes, entered, waited;   // offset: on the disk
    IOStorageCompletion done;
    uint64_t at;                               // where in the buffer this piece begins
    Opd2515DiskWhole *whole;                   // null: the job is the whole request
};

struct Opd2515DiskWorkers {
    static constexpr unsigned kThreads = 4u;
    using Run = void (*)(void *disk, const Opd2515DiskJob &job);
    IOLock *lock = nullptr;
    opd2515_disk::JobRing<Opd2515DiskJob, 64u> ring;
    Opd2515DiskWhole wholes[16] = {};
    void *disk = nullptr;
    Run run = nullptr;
    unsigned up = 0u;

    // Once, before the first request in direct mode. The disk lives as long as the system.
    void start(void *owner, Run how) {
        if (lock || !(lock = IOLockAlloc())) return;
        disk = owner;
        run = how;
        for (unsigned i = 0u; i < kThreads; ++i) {
            thread_t t = THREAD_NULL;
            if (kernel_thread_start(work, this, &t) != KERN_SUCCESS) break;
            thread_deallocate(t);
            ++up;
        }
    }
    // false: the caller does it (small, switched off, no thread, too many waiting already).
    bool give(const Opd2515DiskJob &job) {
        using namespace opd2515_disk;
        if (up == 0u || !forWorkers(job.bytes, opd2515_disk_async_kb)) return false;
        const uint64_t piece = pieceBytes(job.bytes, up);
        const unsigned n = pieceCount(job.offset, piece, job.bytes);
        IOLockLock(lock);
        Opd2515DiskWhole *whole = nullptr;
        for (Opd2515DiskWhole &w : wholes) if (!w.used) { whole = &w; break; }
        const bool ok = whole != nullptr && ring.room() >= n;
        if (ok) {
            whole->used = true;
            whole->tally.begin(n, job.bytes);
            Opd2515DiskJob part = job;
            part.whole = whole;
            for (uint64_t at = 0u; at < job.bytes; at = part.at + part.bytes) {
                part.at = at;
                part.offset = job.offset + at;
                part.bytes = pieceEnd(job.offset, at, piece, job.bytes) - at;
                (void)ring.push(part);
            }
            IOLockWakeup(lock, &ring, n == 1u);
        }
        IOLockUnlock(lock);
        return ok;
    }
    // A piece is done. true: the request is, with its *result and *bytes.
    bool last(const Opd2515DiskJob &job, IOReturn *result, uint64_t *bytes) {
        if (job.whole == nullptr) return true;
        IOLockLock(lock);
        const bool end = job.whole->tally.add(job.at, job.bytes, *bytes, *result, kIOReturnIOError);
        if (end) {
            *result = job.whole->tally.result;
            *bytes = job.whole->tally.good;
            job.whole->used = false;
        }
        IOLockUnlock(lock);
        return end;
    }
    static void work(void *self, wait_result_t) {
        Opd2515DiskWorkers *w = static_cast<Opd2515DiskWorkers *>(self);
        for (;;) {
            Opd2515DiskJob job;
            IOLockLock(w->lock);
            while (!w->ring.pop(&job)) IOLockSleep(w->lock, &w->ring, THREAD_UNINT);
            IOLockUnlock(w->lock);
            w->run(w->disk, job);
        }
    }
};
#endif
