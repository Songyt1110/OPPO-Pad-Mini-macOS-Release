// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of Opd2515SleepPlan.h: which plan for a deep sleep may still be carried out when the cores go off.
// The rule it checks comes from the hardware, not from the header: a lit display never loses its rail or the memory's bandwidth, and a
// display whose rail goes was stored and switched off before. (Seen on the tablet 2026-12-23: the rail taken from a running display restarted it.)
#include "../board/opd2515/package/Opd2515SleepPlan.h"

#include <cstdio>
#include <initializer_list>

using namespace opd2515_sleep;

static int gFail = 0;
#define EXPECT_EQ(a, b) do { \
    const long long _a = static_cast<long long>(a), _b = static_cast<long long>(b); \
    if (_a != _b) { std::fprintf(stderr, "FAIL %s:%d: %s (%lld) != %s (%lld)\n", __FILE__, __LINE__, #a, _a, #b, _b); ++gFail; } \
} while (0)

// The tablet as the steps of a sleep see it.
struct Tablet {
    bool down = false, wanted = false, panelRests = false, displayOff = false, restarted = false;
    int stored = 1;
    void screenOff() { panelRests = true; }
    void goDown(bool refuse = false) {
        down = true;
        stored = refuse ? -3 : panelRests ? 0 : -3;
        displayOff = stored == 0;
    }
    void displayBack() { displayOff = false; }
    // The driver before this change: the key lit the panel at once, and the votes went out as planned.
    void keyBefore() { displayBack(); panelRests = false; }
    void key() { if (down) wanted = true; else { displayBack(); panelRests = false; } }
    void late() { down = false; displayBack(); }   // comeUp() by the late check
    uint32_t state() const { return (panelRests ? kPanelRests : 0u) | (displayOff ? kDisplayOff : 0u); }
    void coresOff(bool looksAgain) {
        const Cut cut = looksAgain ? cutOf(down, wanted, state(), stored) : kAsPlanned;
        const bool votes = cut == kAsPlanned, rail = votes && stored == 0;
        if (votes && !panelRests) restarted = true;      // no bandwidth for a picture that is shown
        if (rail && !displayOff) restarted = true;       // the rail under a running display
    }
};

static void testPlanIsLookedAtAgain() {
    for (int how = 0; how < 2; ++how) {
        const bool now = how == 1;
        { Tablet t; t.screenOff(); t.goDown(); t.coresOff(now); EXPECT_EQ(t.restarted, false); }
        { Tablet t; t.screenOff(); t.goDown(); if (now) t.key(); else t.keyBefore(); t.coresOff(now); EXPECT_EQ(t.restarted, !now); }
        { Tablet t; t.screenOff(); t.goDown(); t.late(); t.coresOff(now); EXPECT_EQ(t.restarted, !now); }
        { Tablet t; t.goDown(); t.coresOff(now); EXPECT_EQ(t.restarted, !now); }                       // the panel never slept
        { Tablet t; t.screenOff(); t.goDown(true); t.coresOff(now); EXPECT_EQ(t.restarted, false); }   // refused: the rail stays, the rest goes
    }
    // whatever happened before: never votes with a lit panel, never the rail under a display that is on
    for (uint32_t bits = 0; bits < 16u; ++bits) {
        for (int stored : {0, 1, -3, -4, -5, -6}) {
            const uint32_t display = bits & 3u;
            if (cutOf((bits & 4u) != 0u, (bits & 8u) != 0u, display, stored) != kAsPlanned) continue;
            EXPECT_EQ(display & kPanelRests, kPanelRests);
            if (stored == 0) EXPECT_EQ(display & kDisplayOff, kDisplayOff);
            EXPECT_EQ(bits & 12u, 4u);
        }
    }
}

static void testSomebodyWaits() {
    EXPECT_EQ(cutOf(true, true, kPanelRests | kDisplayOff, 0), kSomebodyWaits);
    EXPECT_EQ(cutOf(false, true, 0u, 0), kSomebodyWaits);
    const Wake w = wakeOf(true, true, Reason::kAgain);   // the request came while it went down, whatever ended the sleep
    EXPECT_EQ(w.active, true);
    EXPECT_EQ(w.screen, true);
    const Wake c = wakeOf(false, true, Reason::kNone);   // the sleep was cancelled
    EXPECT_EQ(c.active, true);
    EXPECT_EQ(c.screen, true);
}

static void testShallowSleepsGetRarer() {
    // eight hours in which some part refuses every time: at most a dozen wakes, and the first try comes after a minute
    uint32_t row = 0, wakes = 0;
    unsigned long long ms = 0;
    while (ms < 8ull * 3600 * 1000) {
        EXPECT_EQ(again(kPartRefused, row, limitMs(row) - 1u), false);
        EXPECT_EQ(again(kPartRefused, row, limitMs(row)), true);
        ms += limitMs(row);
        row = nextRow(row, kPartRefused, Reason::kAgain);
        ++wakes;
    }
    EXPECT_EQ(limitMs(0), 60000);
    EXPECT_EQ(wakes <= 14u, true);
    EXPECT_EQ(limitMs(1000), 64 * 60000);
    EXPECT_EQ(nextRow(5, kPartRefused, Reason::kKey), 0);
    EXPECT_EQ(nextRow(5, kAsPlanned, Reason::kTimerLongest), 0);
    EXPECT_EQ(again(kAsPlanned, 0, ~0u), false);   // a deep sleep is not ended by this
}

static void testWhoWakesIt() {
    EXPECT_EQ(wakeOf(true, false, Reason::kKey).active, true);
    EXPECT_EQ(wakeOf(true, false, Reason::kKey).screen, true);
    EXPECT_EQ(wakeOf(true, false, Reason::kTimerLongest).active, false);   // it used to stay awake in the dark
    EXPECT_EQ(wakeOf(true, false, Reason::kTimerLongest).screen, false);
    EXPECT_EQ(wakeOf(true, false, Reason::kAgain).active, false);
    EXPECT_EQ(wakeOf(true, false, Reason::kTimerTest).active, true);
    EXPECT_EQ(wakeOf(true, false, Reason::kTimerTest).screen, false);
    EXPECT_EQ(wakeOf(false, false, Reason::kNone).active, false);
}

int main() {
    testPlanIsLookedAtAgain();
    testSomebodyWaits();
    testShallowSleepsGetRarer();
    testWhoWakesIt();
    if (gFail) { std::fprintf(stderr, "sleep_plan_host_test: %d failure(s)\n", gFail); return 1; }
    std::printf("sleep_plan_host_test: ALL PASSED (plan looked at again, somebody waits, shallow sleeps, who wakes it)\n");
    return 0;
}
