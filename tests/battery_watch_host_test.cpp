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
    assert(t.step(3700, false, 30001u) && t.out == 3700 && t.w.hidden == 0);
}

// The console of the tablet, one start of the pumps (their switch: 167.902 s): property 67 falls at once, 12 stays and follows in one step
// 11.2 s later. Whatever the moments at which the driver looks, that is no fault.
void testRecordedStart() {
    static const struct { uint32_t ms; int32_t p12, p67; } kSeen[] = {
        {160000u, 3600, 3800}, {168318u, 3600, 3800}, {168732u, 3600, 3500}, {173685u, 3600, 3100},
        {178642u, 3600, 3000}, {179054u, 3000, 3000}, {198000u, 3100, 3100},
    };
    for (uint32_t phase = 0u; phase < 500u; phase += 50u) {
        TempWatch w = {};
        int32_t out = 0;
        for (uint32_t t = 160000u + phase; t < 200000u; t += 500u) {
            const auto *p = &kSeen[0];
            for (const auto &q : kSeen) if (q.ms <= t) p = &q;
            int32_t raw = 0;
            assert(tempHotter(true, p->p12, true, p->p67, &raw));
            assert(tempWatchStep(w, raw, t >= 167902u, t, &out));
            assert(out >= 3600 && out <= 3800);          // never colder than the sensor that had not fallen yet
        }
        assert(w.hidden == 600);                         // of 800: the first 2 C fell in one that is less than 3
    }
}

// The session ends before the step has come: it comes in the pause and still belongs to that start. The next session knows about it.
void testStepInThePause() {
    for (uint32_t fall = 1000u; fall <= 25000u; fall += 500u) {
        TempWatch w = {};
        int32_t out = 0;
        for (uint32_t t = 0u; t < 60000u; t += 500u) {   // the pumps run from 5.0 to 11.4 s and from 15.9 s on
            const bool pumps = (t >= 5000u && t < 11400u) || t >= 15900u;
            assert(tempWatchStep(w, t >= 5000u + fall ? 3800 : 4400, pumps, 100000u + t, &out));
            assert(out == 4400);
        }
        // And the sensor comes back after the last stop.
        assert(tempWatchStep(w, 4400, false, 160000u, &out) && out == 4400 && w.hidden == 0);
    }
    // In the pause the same bound holds, and what falls later than that has nothing to do with the pumps.
    Sim s;
    assert(s.step(4400, false) && s.step(4400, true) && s.step(4400, false));
    assert(s.step(3700, false) && s.out == 4400);
    assert(s.step(3100, false) && s.out == 3800);         // 13 C together: the second one is not added back
    Sim l;
    assert(l.step(4400, false) && l.step(4400, true));
    for (int i = 0; i < 60; ++i) assert(l.step(4400, i < 59));
    assert(l.step(3800, false) && l.out == 3800);
    // Without a start there is nothing to add back, however the reading falls.
    Sim n;
    assert(n.step(4400, false) && n.step(3800, false) && n.out == 3800);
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
    for (int i = 0; i < 61; ++i) assert(l.step(3800, true));   // half a minute: the real step has come long before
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

// The firmware never confirms that the charger's input is off. The charging thread looks every 3 s whether a session may begin.
void testInputStaysOn() {
    SampleRest r = {};
    unsigned sessions = 0u;
    uint64_t begun[8] = {};
    for (uint64_t now = 1000u; now < 3600000u; now += 3000u) {
        if (!restOver(r, now)) continue;
        assert(sessions < kRestTimes);
        begun[sessions++] = now;
        const uint64_t since = now;
        while (!inputStaysOn(r, true, since, false, now)) now += 200u;
        assert(now - since > 5000u && now - since <= 5200u);
    }
    assert(sessions == kRestTimes && begun[1] - begun[0] >= 60000u && begun[2] - begun[1] >= 60000u);
    r = {};
    assert(!inputStaysOn(r, true, 1000u, true, 100000u) && !inputStaysOn(r, false, 1000u, false, 100000u) && restOver(r, 100000u));
}

} // namespace

int main() {
    testKnownStep();
    testRecordedStart();
    testStepInThePause();
    testLooseThermistor();
    testTwoSensors();
    testJudge();
    testRest();
    testInputStaysOn();
    printf("battery_watch_host_test: ALL PASSED\n");
    return 0;
}
