// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test: touch pacing slows down only when untouched and recovers on the next frame.
#include "Opd2515TouchIdle.h"
#include <cstdio>
#include <initializer_list>
using namespace opd2515_touch;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++fails; } } while (0)
int main() {
    // off: cadence never changes, whatever the quiet time
    for (uint64_t q : {0ull, 1999ull, 2000ull, 3600000ull}) CHECK(idlePacePeriodUs(8333u, 0u, q) == 8333u);
    // on: only after the quiet period
    CHECK(idlePacePeriodUs(8333u, 40u, 1999u) == 8333u);
    CHECK(idlePacePeriodUs(8333u, 40u, 2000u) == 25000u);
    // never faster than the configured cadence, and 0 (= no pacing) stays 0
    CHECK(idlePacePeriodUs(33333u, 40u, 9000u) == 33333u);
    CHECK(idlePacePeriodUs(0u, 40u, 9000u) == 0u);
    CHECK(idlePaceHzValid(0u) && idlePaceHzValid(20u) && idlePaceHzValid(120u));
    CHECK(!idlePaceHzValid(1u) && !idlePaceHzValid(19u) && !idlePaceHzValid(121u));
    // noise seen on the device (+24/-21) is quiet; half threshold in either polarity is activity
    CHECK(!idlePaceActive(0, 0, 0, 24, 21, 120));
    CHECK(idlePaceActive(0, 0, 0, 60, 0, 120) && idlePaceActive(0, 0, 0, 0, 60, 120));
    CHECK(!idlePaceActive(0, 0, 0, 59, 59, 120));
    // contact, lift-off frame and palm cancel all count as activity
    CHECK(idlePaceActive(1, 0, 0, 0, 0, 120) && idlePaceActive(0, 1, 0, 0, 0, 120) && idlePaceActive(0, 0, 2, 0, 0, 120));
    CHECK(!idlePaceActive(0, 0, 0, 0, 0, 0)); // broken threshold must not pin the full rate on silence
    // timeline: 5 s quiet, then a touch at an idle frame -> full rate from that frame on
    uint64_t lastActive = 0, now = 0; int slow = 0, frames = 0;
    while (now < 5000000u) { ++frames; uint32_t p = idlePacePeriodUs(8333u, 40u, (now - lastActive) / 1000u); slow += p > 8333u; now += p; }
    CHECK(slow > 100 && frames < 400);
    lastActive = now; CHECK(idlePacePeriodUs(8333u, 40u, (now - lastActive) / 1000u) == 8333u);
    if (fails) std::printf("%d FAILED\n", fails); else std::printf("touch idle pacing: all passed\n");
    return fails != 0;
}
