// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C host test (ASan+UBSan) of Opd2515BatteryWatch.h: what the battery says is only believed while it is fresh and makes sense.
#undef NDEBUG
#include <cassert>
#include <cstdio>
#include <cstring>

#include "../board/opd2515/package/Opd2515BatteryWatch.h"

using namespace opd2515_watch;

namespace {

struct Sim {
    TempWatch w = {};
    uint64_t now = 100000u;
    int32_t out = 0;
    bool step(int32_t raw, bool pumps, uint64_t dt = 500u) { now += dt; return tempWatchStep(w, raw, pumps, now, &out); }
};

void testKnownStep() {
    // Seen on the tablet: 38.0 -> 30.0 C when the pumps start, 30.0 -> 37.0 C when they stop.
    Sim s;
    assert(s.step(3800, false) && s.out == 3800);
    assert(s.step(3800, true) && s.out == 3800);
    assert(s.step(3000, true) && s.out == 3800);
    assert(s.step(3100, true) && s.out == 3900);      // the real warming goes on
    assert(s.step(3200, true) && s.out == 4000);
    for (int i = 0; i < 1200; ++i) assert(s.step(3200, true) && s.out == 4000);
    // Partly back, and away again by as much: still the same step, never more than it was.
    assert(s.step(3700, true) && s.out == 4000);
    assert(s.step(3200, true) && s.out == 4000);
    assert(!s.step(2700, true));
    // Two readings may share the step.
    Sim t;
    assert(t.step(3800, false) && t.step(3400, true) && t.out == 3800 && t.step(3000, true) && t.out == 3800);
    // The pumps stop: the reading stays corrected until the sensor has come back, so that a session does not begin again too early.
    assert(t.step(3000, false) && t.out == 3800);
    assert(t.step(3750, false) && t.out == 3800);
    assert(t.step(3700, false, 10001u) && t.out == 3700 && t.w.hidden == 0);
}

void testLooseThermistor() {
    // An open thermistor reads very cold. The filter used to add the whole fall back: 38 C for ever.
    const int32_t loose[] = { -100, -1500, 1000, 2500 };
    for (const int32_t open : loose) {
        Sim s;
        assert(s.step(3800, false) && s.step(3800, true));
        assert(!s.step(open, true));                     // colder than 0 C or by more than 12 C
        assert(!s.step(open, true) && !s.step(3800, true));   // and it is not believed again before the pumps have stopped
        assert(s.step(3800, false) && s.out == 3800);
    }
    // The known step is hidden once. A second one, and one that comes later than the pumps' start, is a fault.
    Sim s;
    assert(s.step(3800, false) && s.step(3000, true) && s.out == 3800);
    assert(!s.step(2200, true));
    Sim l;
    assert(l.step(3800, false));
    for (int i = 0; i < 21; ++i) assert(l.step(3800, true));
    assert(!l.step(3000, true));
    // Without a reading from before the pumps there is nothing to compare with.
    Sim n;
    assert(!n.step(3000, true));
    // How much is added back is bounded, however the fall is cut into pieces.
    Sim c;
    assert(c.step(4400, false));
    int32_t raw = 4400;
    bool ok = true;
    for (int i = 0; i < 12 && ok; ++i) { raw -= 400; ok = c.step(raw, true); assert(c.w.hidden <= kTempStepCentiC); }
    assert(!ok);
}

void testTwoSensors() {
    int32_t r = 0;
    assert(!tempHotter(false, 3000, false, 3000, &r));
    assert(tempHotter(true, 3000, false, 0, &r) && r == 3000);
    assert(tempHotter(true, 3000, true, 3800, &r) && r == 3800);   // one of them a reading behind
    assert(tempHotter(true, 3800, true, 3000, &r) && r == 3800);
    assert(!tempHotter(true, -4000, true, 3000, &r));               // the working one does not hide the open one
    assert(!tempHotter(true, 3000, true, 15000, &r));
    assert(!tempHotter(true, 1500, true, 3000, &r));
}

BatterySample good() {
    BatterySample s = {};
    s.up = s.plug = s.tempOk = true;
    s.socPct = 50u;
    s.vbatMv = 4000;
    s.ibatMa = 9000;
    s.centiC = 3300;
    for (uint32_t &a : s.ageMs) a = 700u;
    return s;
}

void testJudge() {
    assert(judge(good()) == kFine);
    BatterySample s = good();
    s.up = false;
    assert(judge(s) == kNoChannel);
    const Fault old[kValues] = { kOldSoc, kOldVolt, kOldCurr, kOldTemp, kOldTemp };
    for (unsigned i = 0; i < kValues; ++i) {
        s = good();
        s.ageMs[i] = 5000u;
        assert(judge(s) == kFine);          // three lost answers in a row, 1.5 s each, end no session ...
        s.ageMs[i] = 5001u;
        assert(judge(s) == old[i]);         // ... the next one does
        s.ageMs[i] = kNever;
        assert(judge(s) == (i == kOemTemp ? kFine : old[i]));   // a firmware without property 67 is no fault
    }
    s = good(); s.tempOk = false;  assert(judge(s) == kOddTemp);
    s = good(); s.socPct = 101u;   assert(judge(s) == kOddSoc);
    s = good(); s.vbatMv = 0;      assert(judge(s) == kOddVolt);   // it used to count as 4000 mV
    s = good(); s.vbatMv = 5000;   assert(judge(s) == kOddVolt);
    s = {};                        assert(judge(s) == kNoChannel);
    for (int f = 0; f <= kOddTemp; ++f) assert(strlen(faultName(static_cast<Fault>(f))) > 3u);
    // The higher voltage counts, a pump without a reading does not.
    s = good();
    assert(cellMv(s, 0u) == 4000u && cellMv(s, 3990u) == 4000u && cellMv(s, 4555u) == 4555u && cellMv(s, 9000u) == 4000u);
}

void testRest() {
    SampleRest r = {};
    assert(restOver(r, 5u));
    restAfterFault(r, 1000u);
    assert(!restOver(r, 60999u) && restOver(r, 61000u));
    restAfterFault(r, 61000u);
    assert(restOver(r, 121000u));
    restAfterFault(r, 121000u);
    assert(!restOver(r, 100000000u));
}

} // namespace

int main() {
    testKnownStep();
    testLooseThermistor();
    testTwoSensors();
    testJudge();
    testRest();
    printf("battery_watch_host_test: ALL PASSED\n");
    return 0;
}
