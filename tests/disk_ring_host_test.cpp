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
    printf("disk_ring_host_test: PASS\n");
    return 0;
}
