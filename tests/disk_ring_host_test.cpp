// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C host test (ASan+UBSan) for the queue of the disk's own threads, Opd2515DiskWorkers.h.
#include <cassert>
#include <cstdio>
#include <deque>

#include "../board/opd2515/package/Opd2515DiskWorkers.h"

using namespace opd2515_disk;

int main() {
    // The order in is the order out, also over the end of the ring, and a full ring refuses instead of overwriting. The reference is std::deque.
    JobRing<unsigned, 8u> ring;
    std::deque<unsigned> want;
    unsigned next = 1u, seed = 12345u, got = 0u;
    assert(!ring.pop(&got));
    for (int i = 0; i < 100000; ++i) {
        seed = seed * 1103515245u + 12345u;
        if ((seed >> 16) % 100u < 55u) {
            const bool ok = ring.push(next);
            assert(ok == (want.size() < 8u));
            if (ok) want.push_back(next);
            ++next;
        } else {
            const bool ok = ring.pop(&got);
            assert(ok == !want.empty());
            if (ok) { assert(got == want.front()); want.pop_front(); }
        }
        assert(ring.count() == want.size());
    }
    // Small requests stay with the caller; 0 or less switches the threads off.
    assert(!forWorkers(4096u, 128) && !forWorkers(131071u, 128) && forWorkers(131072u, 128) && forWorkers(4u << 20, 128));
    assert(!forWorkers(4u << 20, 0) && !forWorkers(4u << 20, -1));
    assert(forWorkers(4096ull << 30, 1) && !forWorkers(4095u, 4));
    // Which memory a block of the store belongs to. The layout is PersistOverlay's: block 0 the header, then the bitmap, then the pages. A request
    // of 4 pages at page 100 of a disk with 1680 blocks of bitmap: its own blocks come from its list, a block of the bitmap never does (it did, with a
    // wrapped index, when every write goes through to the medium).
    const uint64_t memory[4] = {0x1000u, 0x2000u, 0x3000u, 0x4000u};
    const RequestPages own = {memory, 1u + 1680u + 100u, 4u};
    for (uint64_t block = 0u; block < 4000u; ++block)
        for (uint32_t blocks = 1u; blocks <= 6u; ++blocks) {
            bool inside = true;
            for (uint32_t k = 0u; k < blocks; ++k) inside = inside && block + k >= 1781u && block + k <= 1784u;
            assert(own.at(block, blocks) == (inside ? memory + (block - 1781u) : nullptr));
        }
    assert(own.at(~0ull, 1u) == nullptr && RequestPages{}.at(0u, 1u) == nullptr);
    printf("disk_ring_host_test: PASS\n");
    return 0;
}
