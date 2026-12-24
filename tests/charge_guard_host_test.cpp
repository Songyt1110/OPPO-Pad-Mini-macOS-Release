// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C host test (ASan+UBSan) of Opd2515ChargeGuard.h against a charger firmware that loses messages, refuses and restarts.
#undef NDEBUG
#include <cassert>
#include <cstdio>
#include <cstring>

#include "../board/opd2515/package/Opd2515ChargeGuard.h"

using namespace opd2515_guard;
using opd2515_watch::kNever;

namespace {

// The firmware's side: its own values after a start, and what it was told.
struct Firmware {
    int32_t v[kSettings] = { 4490, 3300000, 1, -1 };
    int32_t pumps = 0;   // property 34
    int32_t mv = 5000, wantMv = 0;   // VBUS, and what it was told (property 71)
    int lose = 0;        // so many messages get lost
    int refuse = 0;      // so many are answered with an error
    unsigned got = 0u;
    void restart() { v[kVolt] = 4490; v[kCurr] = 3300000; v[kOutput] = 1; v[kInput] = -1; }
};

struct Sim {
    Guard g = {};
    Firmware fw;
    Look l = {};
    uint32_t events = 0u;
    GiveStep told = kGiveNone;
    Sim() {
        l.now = 1000000u;
        l.screenOn = true;
        l.iclUa = -1;
        l.s.up = l.s.plug = l.s.tempOk = true;
        l.s.socPct = 50u;
        l.s.vbatMv = 4000;
        l.s.centiC = 3000;
        for (uint32_t &a : l.s.ageMs) a = 100u;
    }
    // Every step is one look, 5 s apart as with a charger.
    void step(uint32_t ms = 5000u) {
        l.now += ms;
        l.newTemp = l.s.ageMs[opd2515_watch::kTemp] < ms;
        l.newCurr = l.s.ageMs[opd2515_watch::kCurr] < ms;
        events |= guardStep(g, l);
        told = giveBack(g, l, [this](uint32_t prop, int32_t val) {
            if (prop == opd2515_fastchg::kPropCpWorkStart) { assert(fw.wantMv == 0); fw.pumps = val; }
            else { assert(prop == opd2515_fastchg::kPropFixedPdMv); fw.wantMv = val; }
        });
        for (unsigned i = 0u; i < kSettings; ++i) {
            if (!guardDue(g, i, l.session, l.now)) continue;
            keepSent(g.k[i], l.now);
            fw.got++;
            if (fw.lose > 0) { fw.lose--; continue; }
            if (fw.refuse > 0) { fw.refuse--; keepAnswer(g.k[i], 1); continue; }
            fw.v[i] = g.k[i].want;
            keepAnswer(g.k[i], 0);
        }
    }
    void steps(unsigned n, uint32_t ms = 5000u) { for (unsigned i = 0u; i < n; ++i) step(ms); }
};

// The stock tables of this tablet (live.dts, oplus,wired and oplus,comm): from 45 C at most 1 A and 4130 mV, nothing from 53 C on. Neither
// the fast-charging thread (wall) nor a session is needed for it.
void testWarmWithoutFastCharging() {
    Sim s;
    s.step();
    assert(s.fw.got == 0u);                    // nothing there, nothing to say
    s.l.plug = true;                           // a computer's port, or fast charging switched off
    s.steps(3u);
    assert(s.fw.v[kCurr] == 3300000 && s.g.k[kCurr].used == false);   // cool: the firmware's own limits stay
    s.l.s.centiC = 3600;
    s.step();
    assert(s.fw.v[kVolt] == 4470 && s.g.k[kCurr].used == false);      // from 35 C on ("oplus_spec,fv-mv", live.dts:38288)
    s.l.s.centiC = 3400;
    s.step();
    assert(s.fw.v[kVolt] == 4470);
    s.l.s.centiC = 3200;
    s.step();
    assert(s.fw.v[kVolt] == 4490);
    s.l.s.centiC = 4600;
    s.step();
    assert(s.fw.v[kVolt] == 4130 && s.fw.v[kCurr] == 1000000);
    s.l.s.centiC = 5300;
    s.step();
    assert(s.fw.v[kCurr] == 0);
    s.l.s.centiC = 3800;
    s.step();
    assert(s.fw.v[kCurr] == 3300000);
    s.l.s.centiC = -100;
    s.step();
    assert(s.fw.v[kCurr] == 0);
    // The battery is hot already when the plug goes in.
    Sim p;
    p.l.s.centiC = 4600;
    p.l.plug = true;
    p.step();
    assert(p.fw.v[kVolt] == 4130 && p.fw.v[kCurr] == 1000000);
    // Under the pumps the charger is off and its limits are left alone; they are set as soon as the pumps rest.
    Sim d;
    d.l.plug = d.l.wall = d.l.session = true;
    d.l.s.centiC = 4600;
    d.steps(3u);
    assert(d.fw.v[kInput] == 0 && d.fw.v[kCurr] == 3300000);
    d.l.session = false;
    d.step();
    assert(d.fw.v[kVolt] == 4130 && d.fw.v[kCurr] == 1000000 && d.fw.v[kInput] == -1);
}

void testLimitsCountOnlyWhenConfirmed() {
    Sim s;
    s.l.plug = s.l.wall = true;
    s.fw.lose = 3;                             // the first round is lost
    s.step();
    assert(!keepDone(s.g.k[kVolt]));
    s.step();
    assert(keepDone(s.g.k[kVolt]) && keepDone(s.g.k[kCurr]) && keepDone(s.g.k[kOutput]));
    const unsigned before = s.fw.got;
    s.steps(100u);
    assert(s.fw.got == before);                // confirmed: not sent again
    s.l.s.centiC = 4600;
    s.fw.refuse = 4;                           // refused twice
    s.step();
    assert(s.fw.v[kCurr] == 3300000 && !keepDone(s.g.k[kCurr]));
    s.steps(2u);
    assert(s.fw.v[kCurr] == 1000000 && s.fw.v[kVolt] == 4130);
    // A late answer to an older value confirms nothing about the new one.
    Keep k = {};
    keepWant(k, 5);
    keepSent(k, 10u);
    keepWant(k, 6);
    keepAnswer(k, 0);
    assert(!keepDone(k));
    // The firmware never answers: 5 quick tries, then every 10 s, for as long as there is a charger.
    Sim n;
    n.l.plug = true;
    n.l.atLimit = true;
    n.fw.lose = 1000000;
    n.steps(3600u, 100u);                      // six minutes
    assert(n.fw.got >= 35u && n.fw.got <= 45u);
    n.l.plug = false;
    n.steps(3600u, 100u);
    const unsigned rest = n.fw.got;
    n.steps(3600u, 100u);
    assert(n.fw.got == rest);                  // on battery nobody is woken for it
}

// The firmware does not take a setting, and says so: this was sent every 10 s for as long as the charger was there.
void testRefused() {
    Sim s;
    s.l.plug = true;
    s.l.atLimit = true;
    s.fw.refuse = 1000000;
    s.step(500u);
    assert(!guardSettled(s.g));                // worth waiting for before a sleep
    s.steps(19u, 500u);
    assert(s.fw.got == 5u && keepRefused(s.g.k[kOutput]) && !keepDone(s.g.k[kOutput]) && guardSettled(s.g));
    s.steps(7200u, 500u);                      // an hour. A stop, so every ten seconds
    assert(s.fw.got >= 5u + 358u && s.fw.got <= 5u + 360u);
    // The charger's input is to go off and stays on: taken at the latest ten seconds after the firmware has come to its senses.
    Sim off;
    off.l.plug = off.l.session = true;
    off.fw.refuse = 40;
    off.steps(200u, 500u);
    off.fw.refuse = 0;
    off.steps(20u, 500u);
    assert(off.fw.v[kInput] == 0 && keepDone(off.g.k[kInput]));
    // What stops nothing: every five minutes.
    Sim slow;
    slow.l.plug = true;
    slow.l.s.centiC = 3600;                    // 4470 mV instead of 4490
    slow.step(500u);
    slow.fw.v[kVolt] = 4490;
    keepAgain(slow.g.k[kVolt]);
    slow.fw.refuse = 1000000;
    slow.steps(20u, 500u);
    const unsigned had = slow.fw.got;
    assert(keepRefused(slow.g.k[kVolt]));
    slow.steps(7200u, 500u);
    assert(slow.fw.got >= had + 11u && slow.fw.got <= had + 12u);
    // A new value, a new plug, a firmware that has started again: at once.
    unsigned got = s.fw.got;
    s.l.atLimit = false;
    s.step(500u);
    assert(s.fw.got == got + 1u && !keepRefused(s.g.k[kOutput]));
    s.steps(100u, 500u);
    got = s.fw.got;
    s.l.plug = false;
    s.step(500u);
    s.l.plug = true;
    s.step(500u);
    assert(s.fw.got >= got + 2u);
    s.steps(100u, 500u);
    got = s.fw.got;
    for (Keep &k : s.g.k) keepAgain(k);
    s.fw.refuse = 0;
    s.step(500u);
    assert(s.fw.got >= got + 1u && keepDone(s.g.k[kOutput]));
    // Four refusals and it is taken: as before.
    Keep k = {};
    keepWant(k, 7);
    for (int i = 0; i < 4; ++i) {
        assert(keepDue(k, 10000u + static_cast<uint64_t>(i) * kKeepAgainMs));
        keepSent(k, 10000u + static_cast<uint64_t>(i) * kKeepAgainMs);
        assert(!keepAnswer(k, 5));
    }
    keepSent(k, 20000u);
    assert(!keepAnswer(k, 0) && keepDone(k) && k.have == 7 && k.refused == 0u);
}

// Finding 8: one lost message and the charge limit was gone for good.
void testChargeLimitHolds() {
    Sim s;
    s.l.plug = s.l.wall = true;
    s.steps(3u);
    s.l.atLimit = true;
    s.fw.lose = 1;
    s.step();
    assert(s.fw.v[kOutput] == 1);
    s.step();
    assert(s.fw.v[kOutput] == 0);
    // The firmware forgets it: the battery is charged against the setting. Seen three times, then sent again.
    s.fw.restart();
    s.l.s.ibatMa = 2500;
    s.steps(4u);
    assert(s.fw.v[kOutput] == 0 && (s.events & kEvOdd) != 0u);
    s.l.s.ibatMa = -300;
    const unsigned got = s.fw.got;
    s.steps(50u);
    assert(s.fw.got == got);
    // The channel comes back after a restart: everything once more, without waiting for the current.
    s.fw.restart();
    for (Keep &k : s.g.k) keepAgain(k);
    s.step();
    assert(s.fw.v[kOutput] == 0);
    s.l.atLimit = false;
    s.step();
    assert(s.fw.v[kOutput] == 1);
}

// Finding 8, lower: whoever wants the input back during direct charging does not get it.
void testInputDuringSession() {
    Sim s;
    s.l.plug = s.l.wall = true;
    s.l.userOff = true;                        // s6 pm battery 1
    s.step();
    assert(s.fw.v[kInput] == 0);
    s.l.session = true;
    s.l.userOff = false;                       // its guard timer runs out while the pumps work
    s.steps(20u);
    assert(s.fw.v[kInput] == 0);
    s.l.session = false;
    s.step();
    assert(s.fw.v[kInput] == -1);
    s.l.session = true;                        // and the other way round
    s.step();
    s.l.userOff = true;
    s.step();
    s.l.session = false;
    s.steps(3u);
    assert(s.fw.v[kInput] == 0);
    s.l.userOff = false;
    s.l.iclUa = 2000000;                       // agreed with a PD charger
    s.step();
    assert(s.fw.v[kInput] == 2000000);
}

// A kernel that died in the middle of a session leaves the charger's input off, or the battery's current at zero. The next one knows nothing
// of it; the battery may be nearly empty.
void testAfterACrash() {
    const bool kWall[] = { false, true };
    for (const bool wall : kWall) {
        Sim s;
        s.fw.v[kInput] = 0;                    // under the pumps
        s.fw.v[kCurr] = 0;                     // no temperature, or 53 C
        s.fw.v[kVolt] = 4130;
        s.fw.v[kOutput] = 0;                   // at the charge limit
        guardAnew(s.g);                        // the channel has come up
        s.l.s.socPct = 2u;
        s.steps(5u);
        assert(s.fw.got == 0u);                // nothing is plugged in
        s.l.plug = true;
        s.l.wall = wall;
        s.l.s.ageMs[opd2515_watch::kTemp] = kNever;   // the first round of reading is still under way
        s.steps(5u, 500u);
        assert(s.fw.v[kInput] != 0);           // the input does not wait for that
        s.l.s.ageMs[opd2515_watch::kTemp] = 100u;
        s.step(500u);
        assert(s.fw.v[kCurr] == 3300000 && s.fw.v[kVolt] == 4490 && s.fw.v[kOutput] == 1);
        const unsigned got = s.fw.got;
        s.steps(50u);
        assert(s.fw.got == got && !s.g.fresh);   // once
    }
    // What has to be off now stays off.
    Sim h;
    guardAnew(h.g);
    h.l.plug = h.l.plugOff = true;
    h.fw.v[kInput] = 0;
    h.steps(5u);
    assert(h.fw.v[kInput] == 0);
    Sim w;
    guardAnew(w.g);
    w.l.plug = true;
    w.l.s.centiC = 5400;
    w.steps(5u);
    assert(w.fw.v[kCurr] == 0 && w.fw.v[kInput] == -1);
}

// The kernel has died in a session: the firmware believes in pumps, the charger is at 9 V, the input is off. Looks every 200 ms.
void testGiveBack() {
    // VBUS, what the last look before the first word said, so long until it is down, is it read, the input is back after
    struct Case { int32_t mv, first; uint32_t downMs; bool read; uint32_t want; };
    const Case cases[] = {
        { 9000, 9000,  300u, true,  600u },    // read at 400 ms at the earliest
        { 9000, 9000, 1500u, true, 1600u },
        { 9000, 9000,    0u, true, 2000u },    // the charger does not listen
        { 9000, 5000,  300u, true,  600u },    // a look from before the plug: asked with the next one
        { 9000,    0,  300u, true,  600u },    // not read yet: asked at once
        { 5000, 5000,    0u, true,  200u },    // a computer: never asked
        { 5000, 5000,    0u, false, 2000u },   // nobody knows
        { 5000,    0,    0u, true,  200u },
        { 0,       0,    0u, true, 2000u },
    };
    for (const Case &c : cases) {
        Sim s;
        s.fw.v[kInput] = 0;
        s.fw.pumps = 1;
        s.fw.mv = c.mv;
        guardAnew(s.g);
        s.steps(3u);
        assert(s.fw.got == 0u && s.fw.pumps == 1 && s.g.back.due);   // nothing is plugged in
        s.l.plug = true;
        s.l.s.socPct = 0u;
        s.l.vbusMv = c.first;
        s.l.vbusAt = s.l.now;
        s.step(200u);
        assert(s.told == kGiveSay && s.fw.pumps == 0 && s.fw.wantMv == (c.first == 5000 ? 0 : 5000) && s.fw.v[kInput] == 0);
        for (unsigned i = 0u; i < kSettings; ++i) assert(s.g.k[i].used && keepDone(s.g.k[i]) == (i != kInput));   // the limits at once
        uint32_t ms = 0u;
        while (s.fw.v[kInput] == 0) {
            assert(ms <= kGiveWaitMs);
            ms += 200u;
            if (c.downMs != 0u && ms > c.downMs) s.fw.mv = 5000;
            if (c.read) { s.l.vbusMv = s.fw.mv; s.l.vbusAt = s.l.now + 200u; }
            s.step(200u);
        }
        assert(ms <= c.want && ms + 400u >= c.want && s.told == kGiveNow && !s.g.back.due);
        assert(s.fw.wantMv == (c.mv == 9000 || c.first == 0 ? 5000 : 0));
        s.steps(10u, 200u);
        assert(s.told == kGiveNone);
        // The next plug finds everything in order.
        s.l.plug = false;
        s.step();
        s.l.plug = true;
        s.fw.wantMv = 0;
        s.step();
        assert(s.fw.v[kInput] == -1 && s.fw.wantMv == 0);
    }
    // A charger that answers by going away for a second gets its input at once when it is back, and is not asked again (it would never charge).
    // A session, a sleep, a socket that is too hot.
    Sim s;
    s.fw.v[kInput] = 0;
    guardAnew(s.g);
    s.l.plug = true;
    s.steps(2u, 200u);
    assert(s.told == kGiveWait);
    s.l.plug = false;
    s.steps(20u);
    assert(!s.g.back.due && s.told == kGiveNone);
    s.l.plug = true;
    s.fw.wantMv = 0;
    s.step(200u);
    assert(s.told == kGiveNone && s.fw.wantMv == 0 && s.fw.v[kInput] == -1);
    s = Sim();
    s.fw.v[kInput] = 0;
    guardAnew(s.g);
    s.l.plug = true;
    s.steps(2u, 200u);
    s.l.session = true;
    s.steps(20u);
    assert(s.g.back.due && s.fw.v[kInput] == 0 && s.told == kGiveNone);
    s.l.session = false;
    s.fw.wantMv = 0;
    s.step(200u);
    assert(s.told == kGiveSay && s.fw.v[kInput] == 0);
    s.l.sleeping = true;
    s.step(20u);
    assert(s.told == kGiveNow && s.fw.v[kInput] != 0);
    Sim h;
    guardAnew(h.g);
    h.l.plug = h.l.plugOff = true;
    h.step(200u);
    assert(h.fw.v[kInput] == 0);               // off at once, whatever VBUS is
}

// The socket: 1 A until it has been read, five seconds at most.
void testBlind() {
    for (unsigned after = 0u; after < 12u; ++after) {
        Sim s;
        guardAnew(s.g);
        assert(blindIcl(s.g.back, false, false, -1, s.l.now) == -1);
        const uint64_t from = s.l.now;
        for (unsigned i = 0u; i < 30u; ++i) {
            const uint64_t t = from + 500u * i;
            const bool little = i < after && 500u * i < 5000u;
            assert(blindIcl(s.g.back, true, i == after, -1, t) == (little ? 1000000 : -1));
        }
        guardAnew(s.g);
        assert(blindIcl(s.g.back, true, false, 3000000, 1u) == 1000000 && blindIcl(s.g.back, true, false, 500000, 2u) == 500000);
        assert(blindIcl(s.g.back, true, true, 3000000, 3u) == 3000000 && blindIcl(s.g.back, true, false, 3000000, 4u) == 3000000);
    }
}

// Ten seconds without a sign of life, and no clock that jumps may look like that.
void testQuiet() {
    const uint32_t kEvery[] = { 100u, 500u, 1900u };
    for (const uint32_t every : kEvery) {
        Quiet q = {};
        uint64_t t = 1000000u;
        uint32_t beat = 7u;
        for (unsigned i = 0u; i < 100u; ++i) assert(!quietTooLong(q, false, beat, t += every));   // nobody waits for it
        assert(q.most == 0u);
        for (unsigned i = 0u; i < 100u; ++i) assert(!quietTooLong(q, true, ++beat, t += every));
        const uint64_t last = t;
        unsigned found = 0u;
        for (unsigned i = 0u; i < 1000u && found == 0u; ++i) {
            if (!quietTooLong(q, true, beat, t += every)) continue;
            found++;
            assert(t - last >= 10000u && t - last < 10000u + every && q.most == t - last);
        }
        assert(found == 1u);
        const uint64_t again = t;                                      // still nothing: once more every ten seconds
        while (!quietTooLong(q, true, beat, t += every)) {}
        assert(t - again >= 10000u && t - again < 10000u + every);
        assert(!quietTooLong(q, true, ++beat, t += every) && q.ms == 0u);
        // It is watched anew: what was before does not count.
        for (unsigned i = 0u; i < 4u; ++i) (void)quietTooLong(q, true, beat, t += 2000u);
        assert(!quietTooLong(q, false, beat, t += every));
        for (unsigned i = 0u; i < 5u; ++i) assert(!quietTooLong(q, true, beat, t += 2000u));
        // Asleep for hours in the middle of it: that is one look.
        Quiet s = {};
        (void)quietTooLong(s, true, 1u, t);
        for (unsigned i = 0u; i < 4u; ++i) assert(!quietTooLong(s, true, 1u, t += 10000000u));
        assert(s.most == 8000u);
    }
}

// What was agreed with the last charger must not reach the next plug, whatever the charging thread is doing while the plug is changed.
void testPlugChange() {
    // The thread looks every 500 ms, after a session after 3 s, at a hot battery after 15 s; asleep on, asleep off, in all phases.
    const uint32_t kBlindMs[] = { 500u, 3000u, 15000u }, kAwayMs[] = { 300u, 1500u, 10000u };
    for (const uint32_t blind : kBlindMs) for (const uint32_t away : kAwayMs) for (uint32_t phase = 0u; phase < blind; phase += blind / 5u) {
        Sim s;
        Supply u = { 0u, -1 };
        PlugSeen seen = {}, now = {};
        s.l.plug = true;                                       // a PD charger, 9 V and 3 A
        assert(supplyAgree(u, 3000000, seen.supply));
        s.l.iclUa = u.iclUa;
        s.steps(4u, 500u);
        assert(s.fw.v[kInput] == 3000000);
        uint32_t look = s.l.now + phase;                       // the thread's next look
        const uint32_t out = s.l.now + 1000u, in = out + away;  // a computer's port comes after it
        bool gone = false, second = false, thread = false;
        for (int i = 0; i < 400; ++i) {
            const uint32_t t = s.l.now + 100u;
            if (!gone && t >= out) { gone = true; supplyGone(u); now.supply = u.count; now.unplugs++; s.l.plug = false; }
            if (!second && t >= in) { second = true; s.l.plug = true; }
            if (t >= look) {
                look = t + 500u;
                if (plugNews(seen, now) == kPlugOther) thread = true;   // it forgets the old charger's profiles, too
                else if (!thread) (void)supplyAgree(u, 3000000, seen.supply);   // still at work for the old one
                seen = now;
            }
            s.l.iclUa = u.iclUa;
            s.step(100u);
            if (second) assert(s.fw.v[kInput] == -1);
        }
        assert(gone && second && thread && u.count == 1u);
    }
    // Agreeing takes a while: the charger may go before it, in the middle, or after it.
    Supply u = { 7u, -1 };
    supplyGone(u);
    assert(!supplyAgree(u, 3000000, 7u) && u.iclUa == -1);
    assert(supplyAgree(u, 3000000, 8u) && u.iclUa == 3000000);
    supplyGone(u);
    assert(u.iclUa == -1 && u.count == 9u);
    assert(supplyAgree(u, -1, 0u));                            // nothing agreed is always true
    // VBUS is away for a moment and the plug still in: only what was agreed goes, not what was learned about the adapter.
    assert(plugNews({ 3u, 1u }, { 4u, 1u }) == kPlugAway && plugNews({ 3u, 1u }, { 4u, 2u }) == kPlugOther && plugNews({ 3u, 1u }, { 3u, 1u }) == kPlugSame);
    // Without a plug there is no agreement either.
    Sim n;
    n.l.plug = true;
    n.l.iclUa = 3000000;
    n.step();
    n.l.plug = false;
    n.step();
    assert(n.fw.v[kInput] == -1);
}

void testNoTemperature() {
    Sim s;
    s.l.plug = true;
    s.steps(3u);
    // Answers stay away for a moment: nothing happens.
    s.l.s.ageMs[opd2515_watch::kTemp] = 16000u;
    s.steps(5u);
    assert(s.events == 0u && s.fw.v[kInput] == -1);
    s.l.s.ageMs[opd2515_watch::kTemp] = 100u;
    s.steps(2u);
    // The thermistor is open: half a minute, then no more charging, told once, and the tablet stays on.
    s.l.s.tempOk = false;
    s.steps(6u);
    assert(s.fw.v[kInput] == -1);
    s.step();
    assert(s.events == kEvNoTemp && s.fw.v[kInput] == 0 && s.fw.v[kOutput] == 0 && s.fw.v[kCurr] == 0);
    s.events = 0u;
    s.steps(500u);
    assert(s.events == 0u && s.fw.v[kInput] == 0);
    // Nearly empty: the charger runs the tablet again, the battery still gets nothing.
    s.l.s.socPct = 19u;
    s.step();
    assert(s.fw.v[kInput] == -1 && s.fw.v[kOutput] == 0 && s.fw.v[kCurr] == 0);
    s.l.s.socPct = 50u;
    s.step();
    // A loose contact: one good reading is not enough.
    s.l.s.tempOk = true;
    s.steps(5u);
    s.l.s.tempOk = false;
    s.step();
    s.l.s.tempOk = true;
    s.steps(12u);
    assert(s.fw.v[kInput] == 0 && s.events == 0u);
    s.steps(2u);
    assert(s.events == kEvTempBack && s.fw.v[kInput] == -1 && s.fw.v[kOutput] == 1);
    // Before a sleep there is no half minute: nobody would look for the next five.
    Sim z;
    z.l.plug = true;
    z.step();
    z.l.s.tempOk = false;
    z.l.sleeping = true;
    z.step();
    assert(z.events == kEvNoTemp && z.fw.v[kInput] == 0);
    // Awake for two seconds every five minutes: the first reading is enough, as if there had been no sleep. It took 60 s awake, many wakes.
    z.l.sleeping = false;
    z.step(300000u);                           // before the first answer
    assert(z.fw.v[kInput] == 0);
    z.l.s.tempOk = true;
    z.step(500u);
    assert(z.events == (kEvNoTemp | kEvTempBack) && z.fw.v[kInput] == -1 && z.fw.v[kOutput] == 1);
    // Also when the answer comes before the sleep has begun.
    z.l.s.tempOk = false;
    z.l.sleeping = true;
    z.step(500u);
    assert(z.fw.v[kInput] == 0);
    z.l.s.tempOk = true;
    z.step(500u);
    assert(z.fw.v[kInput] == -1);
    // But a temperature that stays away awake as well is the ordinary fault, with its minute.
    z.l.s.tempOk = false;
    z.step(500u);
    z.l.sleeping = false;
    z.steps(8u);
    z.l.s.tempOk = true;
    z.steps(12u);
    assert(z.fw.v[kInput] == 0);
    z.steps(2u);
    assert(z.fw.v[kInput] == -1);
    // And so is one that was already away for half a minute before the sleep.
    z.l.s.tempOk = false;
    z.steps(8u);
    z.l.sleeping = true;
    z.step(500u);
    z.l.sleeping = false;
    z.l.s.tempOk = true;
    z.steps(5u);
    assert(z.fw.v[kInput] == 0);
    // Without a charger a missing sensor changes nothing.
    Sim n;
    n.l.s.tempOk = false;
    n.steps(1000u);
    assert(n.events == 0u && n.fw.got == 0u);
}

// OPPO's sys_high_temp_protect: the battery's shutdown at 70 C. By the clock: it used to count the ticks of the governor's thread.
void testPowerOff() {
    Sim s;
    s.l.s.centiC = 7000;
    s.step(500u);
    s.step(500u);
    assert(s.events == 0u);
    s.step(500u);
    assert(s.events == kEvPowerOff);
    // The same reading looked at often is one reading.
    Sim r;
    r.l.s.centiC = 7100;
    r.step(500u);
    r.l.s.ageMs[opd2515_watch::kTemp] = 600u;
    r.steps(10u, 500u);
    assert(r.events == 0u);
    // It cools down in between, or nobody knows: no shutdown.
    Sim c;
    for (int i = 0; i < 50; ++i) { c.l.s.centiC = (i % 3 == 2) ? 6900 : 7100; c.step(500u); }
    assert(c.events == 0u);
    Sim u;
    u.l.plug = true;
    u.l.s.centiC = 9000;
    u.l.s.tempOk = false;
    u.steps(100u);
    assert((u.events & kEvPowerOff) == 0u && (u.events & kEvNoTemp) != 0u);
    // The two properties are 18 C apart: nobody charges by that, but the hotter one is enough to switch off.
    const auto two = [](Sim &s, int32_t p12, int32_t p67) {
        opd2515_watch::BatterySample &b = s.l.s;
        b.tempOk = opd2515_watch::tempHotter(true, p12, true, p67, &b.centiC);
        b.hotOk = opd2515_watch::tempHottest(true, p12, true, p67, &b.hotCentiC);
    };
    Sim a;
    two(a, 6700, 8500);
    assert(!a.l.s.tempOk);
    a.steps(3u, 500u);
    assert(a.events == kEvPowerOff);
    Sim b;                                     // apart, but not hot; and one that is not connected says nothing
    two(b, 5000, 6900);
    b.steps(100u, 500u);
    assert(b.events == 0u);
    two(b, 8500, -4000);
    b.steps(100u, 500u);
    assert(!b.l.s.hotOk && b.events == 0u);
    two(b, 6700, 8500);                        // read long ago
    b.l.s.ageMs[opd2515_watch::kOemTemp] = 16000u;
    b.steps(100u, 500u);
    assert(b.events == 0u);
}

void testSleep() {
    assert(sleepSeconds(0u, 7200u, false) == 7200u);
    assert(sleepSeconds(0u, 7200u, true) == 300u);
    assert(sleepSeconds(0u, 0u, true) == 300u && sleepSeconds(0u, 0u, false) == 0u);
    assert(sleepSeconds(1000u, 7200u, true) == 300u && sleepSeconds(1000u, 7200u, false) == 1000u && sleepSeconds(60u, 7200u, true) == 60u);
}

} // namespace

int main() {
    testWarmWithoutFastCharging();
    testLimitsCountOnlyWhenConfirmed();
    testRefused();
    testChargeLimitHolds();
    testInputDuringSession();
    testPlugChange();
    testAfterACrash();
    testGiveBack();
    testBlind();
    testQuiet();
    testNoTemperature();
    testPowerOff();
    testSleep();
    printf("charge_guard_host_test: ALL PASSED\n");
    return 0;
}
