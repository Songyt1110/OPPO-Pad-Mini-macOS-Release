// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): requests to the Data disk without a copy, and large ones on threads of their own.
// NativeRamBlock did every request on the thread that asked: read all of it into a buffer, copy the buffer, then return. The storage stood
// still during the copy, and the layers above, which ask for what a program will read next while it still works on the last piece, had to
// wait for it. Measured 2026-12-24, 1 GB file: read through the file cache 0.97 -> 2.2 GB/s, past it 1.7 -> 2.9, written 1.4 -> 2.2.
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

constexpr uint64_t kPage = 4096u;

// The memory of one request for its own blocks in the store. The same store also writes blocks that are not the request's (the bitmap of the pages
// that are present, when every write goes through to the medium): those have no memory here and must come from the pointer that was given.
struct RequestPages {
    const uint64_t *list = nullptr;
    uint64_t firstBlock = 0u, count = 0u;
    const uint64_t *at(uint64_t block, uint32_t blocks) const {
        if (!list || block < firstBlock || block - firstBlock >= count || blocks > count - (block - firstBlock)) return nullptr;
        return list + (block - firstBlock);
    }
};

}  // namespace opd2515_disk

#ifdef KERNEL
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/storage/IOStorage.h>

// Defined in Opd2515RootWindows.cpp.
extern "C" volatile int opd2515_disk_async_kb;          // kern.opd2515.disk_async_kb
extern "C" volatile int opd2515_disk_zero_copy;         // kern.opd2515.disk_zero_copy
extern "C" volatile uint64_t opd2515_disk_zero_count[2];   // requests without a copy, requests that needed one although it was asked for
extern "C" int opd2515_store_pages(uint64_t rel, uint32_t blocks, const uint64_t *pages, int write, int fua);

// The memory of a request, one physical address per 4 KB. false: it is not made of whole pages.
inline bool opd2515_disk_pages(IOMemoryDescriptor *buffer, uint64_t bytes, uint64_t *pages) {
    for (uint64_t done = 0u; done < bytes;) {
        IOByteCount run = 0u;
        const addr64_t pa = buffer->getPhysicalSegment(done, &run, kIOMemoryMapperNone);
        if (pa == 0u || (pa & (opd2515_disk::kPage - 1u)) != 0u || run < opd2515_disk::kPage) return false;
        for (uint64_t in = 0u; in + opd2515_disk::kPage <= run && done < bytes; in += opd2515_disk::kPage, done += opd2515_disk::kPage) *pages++ = pa + in;
    }
    return true;
}

struct Opd2515DiskJob {
    void *disk;
    IOMemoryDescriptor *buffer;
    uint64_t offset, bytes, entered, waited;
    IOStorageCompletion done;
};

struct Opd2515DiskWorkers {
    static constexpr unsigned kThreads = 4u;
    using Run = void (*)(const Opd2515DiskJob &job);
    IOLock *lock = nullptr;
    opd2515_disk::JobRing<Opd2515DiskJob, 32u> ring;
    Run run = nullptr;
    unsigned up = 0u;

    // Once, before the first request. The threads stay; so do the disks they serve.
    void start(Run how) {
        if (lock || !(lock = IOLockAlloc())) return;
        run = how;
        for (unsigned i = 0u; i < kThreads; ++i) {
            thread_t t = THREAD_NULL;
            if (kernel_thread_start(work, this, &t) != KERN_SUCCESS) break;
            thread_deallocate(t);
            ++up;
        }
    }
    // false: the caller does it (small, switched off, no thread, 32 are waiting already).
    bool give(const Opd2515DiskJob &job, int limitKb) {
        if (up == 0u || !opd2515_disk::forWorkers(job.bytes, limitKb)) return false;
        IOLockLock(lock);
        const bool ok = ring.push(job);
        if (ok) IOLockWakeup(lock, &ring, true);
        IOLockUnlock(lock);
        return ok;
    }
    static void work(void *self, wait_result_t) {
        Opd2515DiskWorkers *w = static_cast<Opd2515DiskWorkers *>(self);
        for (;;) {
            Opd2515DiskJob job;
            IOLockLock(w->lock);
            while (!w->ring.pop(&job)) IOLockSleep(w->lock, &w->ring, THREAD_UNINT);
            IOLockUnlock(w->lock);
            w->run(job);
        }
    }
};
#endif
