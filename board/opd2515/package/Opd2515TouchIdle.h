// SPDX-License-Identifier: BSD-2-Clause-Patent
// Touch frame pacing while nobody touches the panel.
//
// The GT9966 raw-matrix loop reads and processes a 3 KB frame at the full panel cadence even with no
// finger down (measured: 13 % of one core, 27 % -> 17 % for all kernel threads at 30 Hz). After a
// quiet period the loop may poll slower; any finger, palm, pen or half-threshold signal restores the
// full rate on the very next frame.
#pragma once
#include <stdint.h>

namespace opd2515_touch {

constexpr uint32_t kIdlePaceAfterMs = 2000u; // quiet time before slowing down
constexpr uint32_t kIdlePaceMinHz   = 20u;
constexpr uint32_t kIdlePaceMaxHz   = 120u;

inline bool idlePaceHzValid(uint32_t hz) {
    return hz == 0u || (hz >= kIdlePaceMinHz && hz <= kIdlePaceMaxHz);
}

// Signal strong enough to be (the start of) a contact. Noise peaks are ~25 counts, threshold ~120.
inline bool idlePaceActive(uint32_t contacts, uint32_t prevContacts, uint32_t cancelMask,
                           int32_t maxPos, int32_t maxNeg, int32_t thresh) {
    if (contacts != 0u || prevContacts != 0u || cancelMask != 0u) return true;
    const int32_t half = thresh > 1 ? thresh / 2 : 1;
    return maxPos >= half || maxNeg >= half;
}

// Period for the next frame. Never faster than the configured cadence; idleHz 0 = feature off.
inline uint32_t idlePacePeriodUs(uint32_t targetUs, uint32_t idleHz, uint64_t quietMs) {
    if (idleHz == 0u || targetUs == 0u || quietMs < kIdlePaceAfterMs) return targetUs;
    const uint32_t idleUs = 1000000u / idleHz;
    return idleUs > targetUs ? idleUs : targetUs;
}

} // namespace opd2515_touch
