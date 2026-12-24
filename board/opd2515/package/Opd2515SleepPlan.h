// SPDX-License-Identifier: BSD-2-Clause-Patent
// Decisions around a platform sleep that depend on nothing but what the parts say (Opd2515Sleep.cpp, tests/sleep_plan_host_test.cpp).
//
// goDown() makes the plan for a deep sleep while the system still runs. Until the cores go off, seconds pass (the disk's cache alone may take
// 20 s): somebody presses the power key, an external screen ends late, a part refuses. So the last core looks once more, and only a plan that
// still holds is carried out. A display that is lit must keep its rail (mmcx.lvl) and the memory's bandwidth (MC0, SH0, MM0): without them the
// tablet restarts, or the first access to the display after the wake never ends.
#ifndef OPD2515_SLEEP_PLAN_H
#define OPD2515_SLEEP_PLAN_H
#include <stdint.h>

namespace opd2515_sleep {

enum Cut : uint32_t {
    kAsPlanned = 0u,
    kSomebodyWaits = 1u,    // no votes, awake at once
    kDisplayRestless = 2u,  // no votes, awake after limitMs()
    kPartRefused = 3u,      // the votes did not go out: a shallow sleep, awake after limitMs()
};
constexpr uint32_t kPanelRests = 1u, kDisplayOff = 2u;   // opd2515_dpu_rest_state()
constexpr int kDisplayStored = 0;                        // opd2515_dpu_power_save(): the plan has a vote for the display's rail

// down: goDown() has run and comeUp() has not. wanted: the screen was asked for since.
constexpr Cut cutOf(bool down, bool wanted, uint32_t display, int stored) {
    if (wanted) return kSomebodyWaits;
    if (!down || (display & kPanelRests) == 0u) return kDisplayRestless;
    if (stored == kDisplayStored && (display & kDisplayOff) == 0u) return kDisplayRestless;
    return kAsPlanned;
}

// A sleep that saves little ends by itself and is tried again; one that is refused every time soon costs no more than the wakes: 1, 2, 4 .. 64 min.
constexpr uint32_t limitMs(uint32_t row) { return 60000u << (row < 6u ? row : 6u); }
constexpr bool again(uint32_t cut, uint32_t row, uint32_t asleepMs) { return cut >= kDisplayRestless && asleepMs >= limitMs(row); }

enum class Reason : uint32_t { kNone, kKey, kTimerTest, kTimerLongest, kAgain, kAlarm };
struct Wake {
    bool active;   // ask macOS for a full wake; otherwise the screen stays dark and the system goes back to sleep by itself
    bool screen;   // switch the panel on
};
constexpr Wake wakeOf(bool slept, bool wanted, Reason r) {
    const bool nobody = !slept || r == Reason::kTimerLongest || r == Reason::kAgain;
    return {wanted || !nobody, wanted || (slept && r == Reason::kKey)};
}
constexpr uint32_t nextRow(uint32_t row, uint32_t cut, Reason r) { return r == Reason::kAgain && cut >= kDisplayRestless ? row + 1u : 0u; }

}  // namespace opd2515_sleep
#endif
