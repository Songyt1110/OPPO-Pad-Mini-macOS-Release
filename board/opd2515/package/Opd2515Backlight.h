// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace opd2515_bl {
// Nominal SDR mapping for XN254. Keep HBM and panel blanking separate.
// Percentages refer to DCS drive, not calibrated photometer measurements.
constexpr uint32_t kMaxNits = 600;
constexpr uint32_t kMinPct = 5;
constexpr uint32_t kSliderMax = 65536;
constexpr uint32_t kMaxDbv = 3515;
constexpr uint32_t clampPct(int pct) {
    return pct < 5 ? kMinPct : pct > 100 ? 100u : static_cast<uint32_t>(pct);
}
constexpr uint32_t pctFromFixedNits(int32_t fixed) {
    return fixed <= 0 ? kMinPct : clampPct(static_cast<int>(
        (static_cast<uint64_t>(fixed) * 100u + (kMaxNits << 15)) / (kMaxNits << 16)));
}
constexpr uint32_t pctFromSlider(uint32_t value) {
    return value >= kSliderMax ? 100u : clampPct((value * 100u + kSliderMax / 2) / kSliderMax);
}
constexpr uint32_t dbv(int pct) { return clampPct(pct) * kMaxDbv / 100u; }
constexpr uint32_t slider(int pct) { return (clampPct(pct) * kSliderMax + 50u) / 100u; }
constexpr uint32_t milliNits(int pct) { return clampPct(pct) * kMaxNits * 10u; }

// macOS keeps its own brightness level and does not see what the light sensor sets.
// Its automatic fades (idle dimming, and back) therefore apply as a fraction of the
// sensor's level; only a change that follows a touch is a new level from the user.
struct NativeLevel {
    uint32_t osPct;     // macOS's undimmed level; 0 = not known yet
    uint32_t sensorPct; // panel level when dimming began
    bool     dimmed;
};
struct NativeResult { uint32_t pct; bool manual; };
// While settling, macOS fades to the level it saved; that only tells its level.
inline NativeResult nativeRequest(NativeLevel &st, uint32_t reqPct, uint32_t livePct, bool touched, bool settling = false) {
    if (st.osPct == 0 || (settling && !touched)) {
        st.osPct = reqPct;
        return { livePct, false };
    }
    if (st.dimmed) {
        if (reqPct < st.osPct) return { clampPct(static_cast<int>(st.sensorPct * reqPct / st.osPct)), false };
        st.dimmed = false;
        if (reqPct == st.osPct) return { st.sensorPct, false };
    }
    if (reqPct == st.osPct) return { livePct, false };
    if (!touched && reqPct < st.osPct) {
        st.dimmed = true;
        st.sensorPct = livePct;
        return { clampPct(static_cast<int>(livePct * reqPct / st.osPct)), false };
    }
    st.osPct = reqPct;
    return { reqPct, true };
}
}
