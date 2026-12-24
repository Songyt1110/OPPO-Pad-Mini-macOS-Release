// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// How long the Wi-Fi worker (Opd2515Wifi.cpp) may sleep between two looks at the rings. Portable: tests/awdl_host_test.cpp.
#pragma once

#include <stdint.h>

namespace opd2515_wifi_wake {

struct Load {
    bool     scan;         // a scan is running
    bool     joining;      // authentication up to the keys: steps with their own time-outs
    bool     up;           // en0 has a link
    bool     awdl;         // AirDrop's interface is on (macOS keeps it on while the screen is)
    uint32_t awdlPeers;    // peers heard within the peer time-out
    uint32_t awdlQueued;   // frames and requests that wait for the worker
    uint64_t en0IdleMs;    // since the last data on each interface
    uint64_t awdlIdleMs;
};

constexpr uint32_t kIdleMs = 8u;
constexpr uint32_t kAwdlDataMs = 3000u;   // as long as the AWDL scheduler calls a transfer active

// AWDL divides the time into availability windows (AW) of 16 TU = 16.384 ms; four of them on one channel are a slot of 65.536 ms, and
// 16 slots repeat every 1.049 s. A quarter of one AW is short enough to work with: the answer to the first frame of a new peer leaves
// in the same AW or the next one of the slot. Nothing else gets worse by waiting 4 ms: received frames carry the hardware's clock, so
// the synchronisation does not depend on when they are read; our own beacons take their time stamp when they are sent, and their
// 110 to 1000 ms only become up to 4 ms longer; 128 management buffers last far longer than 4 ms.
constexpr uint32_t kAwdlIdleMs = 4u;

inline uint32_t stepMs(const Load &l) {
    if (l.scan || l.joining) return 1u;
    if (l.awdl && (l.awdlPeers != 0u || l.awdlQueued != 0u || l.awdlIdleMs < kAwdlDataMs)) return 1u;
    uint32_t step = kIdleMs;
    if (l.up) step = l.en0IdleMs < 100u ? 1u : (l.en0IdleMs < 1000u ? 4u : kIdleMs);
    return l.awdl && step > kAwdlIdleMs ? kAwdlIdleMs : step;
}

}  // namespace opd2515_wifi_wake
