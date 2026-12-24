// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): large requests to the Data disk are carried out by threads of their own.
// NativeRamBlock did every request on the thread that asked and returned when it was finished. The layers above count on the opposite:
// they send the next piece of a file, or what will be read soon, while the first piece is on its way. So one reader only ever had
// one request at the storage. Small requests stay with the caller: handing them over would cost more than it gives.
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

}  // namespace opd2515_disk

#ifdef KERNEL
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/storage/IOStorage.h>

extern "C" volatile int opd2515_disk_async_kb = 128;   // kern.opd2515.disk_async_kb

struct Opd2515DiskJob {
    IOMemoryDescriptor *buffer;
    uint64_t offset, bytes, entered, waited;
    IOStorageCompletion done;
};

struct Opd2515DiskWorkers {
    static constexpr unsigned kThreads = 4u;
    using Run = void (*)(void *disk, const Opd2515DiskJob &job);
    IOLock *lock = nullptr;
    opd2515_disk::JobRing<Opd2515DiskJob, 32u> ring;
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
    // false: the caller does it (small, switched off, no thread, 32 are waiting already).
    bool give(const Opd2515DiskJob &job) {
        if (up == 0u || !opd2515_disk::forWorkers(job.bytes, opd2515_disk_async_kb)) return false;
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
            w->run(w->disk, job);
        }
    }
};
#endif
