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
    // The pieces of a request cover it once, without a gap; no page of the disk is in two of them; there are never more than the threads plus one.
    const uint64_t sizes[] = { 262144u, 262144u + 512u, 1u << 20, (1u << 20) + 4096u, 3u << 20, (4u << 20) - 512u, 4u << 20 };
    const uint64_t starts[] = { 0u, 512u, 4096u, 123456u * 512u };
    for (uint64_t bytes : sizes) for (uint64_t start : starts) for (unsigned threads = 1u; threads <= 8u; ++threads) {
        const uint64_t piece = pieceBytes(bytes, threads);
        assert(piece >= 131072u);
        uint64_t at = 0u;
        unsigned n = 0u;
        while (at < bytes) {
            const uint64_t end = pieceEnd(start, at, piece, bytes);
            assert(end > at && end <= bytes && (end == bytes || (start + end) % 4096u == 0u));
            at = end;
            ++n;
        }
        assert(at == bytes && n == pieceCount(start, piece, bytes) && n <= threads + 1u);
    }
    // Four pieces of 100: all good; one short in the middle and a later one that fails, in any order of arrival.
    Tally t;
    t.begin(4u, 400u);
    assert(!t.add(100u, 100u, 100u, 0, -5) && !t.add(0u, 100u, 100u, 0, -5) && !t.add(300u, 100u, 100u, 0, -5) && t.add(200u, 100u, 100u, 0, -5));
    assert(t.result == 0 && t.good == 400u);
    t.begin(4u, 400u);
    assert(!t.add(300u, 100u, 0u, -7, -5) && !t.add(0u, 100u, 100u, 0, -5) && !t.add(100u, 100u, 40u, 0, -5) && t.add(200u, 100u, 100u, 0, -5));
    assert(t.result == -5 && t.good == 140u);
    t.begin(2u, 200u);
    assert(!t.add(0u, 100u, 30u, -9, -5) && t.add(100u, 100u, 0u, -7, -5) && t.result == -9 && t.good == 30u);
    printf("disk_ring_host_test: PASS\n");
    return 0;
}
