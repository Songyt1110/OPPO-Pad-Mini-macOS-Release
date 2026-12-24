// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

enum class OpdWpssState { Waiting, Ready, Failed };

// Check the same condition on the last poll. Until bring-up completes, the
// observed fatal bit and QRTR endpoint may still belong to the old firmware.
inline OpdWpssState opdWpssState(uint32_t ticket, uint32_t issued, uint32_t done,
                                 bool up, uint32_t node, uint32_t port, bool fatal, bool bringupOk) {
    if (ticket != issued) return OpdWpssState::Failed;
    if (ticket != done) return OpdWpssState::Waiting;
    if (!bringupOk || fatal) return OpdWpssState::Failed;
    return up && node && port ? OpdWpssState::Ready : OpdWpssState::Waiting;
}

// enqueueCmd issues tickets under the ring lock. The sole FIFO consumer
// publishes the result before advancing done, even on early bring-up errors.
struct OpdWpssTickets {
    uint32_t issued = 0, done = 0;
    bool ok = false;

    uint32_t issue() { return __atomic_add_fetch(&issued, 1u, __ATOMIC_RELEASE); }
    uint32_t generation() const { return __atomic_load_n(&issued, __ATOMIC_ACQUIRE); }
    void complete(bool success) {
        __atomic_store_n(&ok, success, __ATOMIC_RELAXED);
        __atomic_add_fetch(&done, 1u, __ATOMIC_RELEASE);
    }
    uint32_t completed() const { return __atomic_load_n(&done, __ATOMIC_ACQUIRE); }
    OpdWpssState state(uint32_t ticket, uint32_t observedDone, bool up,
                       uint32_t node, uint32_t port, bool fatal) const {
        const bool success = __atomic_load_n(&ok, __ATOMIC_RELAXED);
        return opdWpssState(ticket, generation(), observedDone, up, node, port, fatal, success);
    }
};

struct OpdWlfwEndpoint {
    uint32_t generation, node, port;

    bool matches(uint32_t epoch, uint32_t srcNode, uint32_t srcPort) const {
        return generation == epoch && node == srcNode && port == srcPort;
    }
};

inline bool opdWlfwReply(uint8_t ctrl, uint16_t msg, uint16_t txn, uint16_t wantMsg, uint16_t wantTxn) {
    return ctrl == 2 && msg == wantMsg && txn == wantTxn;
}

enum class OpdWlfwResult { Aborted, Timeout, Done };

// One step consumes at most one datagram or sleeps one poll interval. The
// deadline advances even if the queue never empties.
template <typename Healthy, typename Expired, typename Step>
OpdWlfwResult opdWlfwWait(Healthy healthy, Expired expired, Step step) {
    while (healthy()) {
        if (expired()) return OpdWlfwResult::Timeout;
        if (step()) return healthy() ? OpdWlfwResult::Done : OpdWlfwResult::Aborted;
    }
    return OpdWlfwResult::Aborted;
}
