// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C test for the UFCS messages (board/opd2515/package/Opd2515UfcsProto.h). The byte strings are written by hand from the field
// layout of the protocol (address 3 bits, number 4, version 6, type 3; big endian; 10 mV and 10 mA), not taken from the code.

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../board/opd2515/package/Opd2515UfcsProto.h"

using namespace opd2515_ufcs;

static void same(const uint8_t *got, uint32_t len, const uint8_t *want, uint32_t wantLen) {
    assert(len == wantLen);
    assert(memcmp(got, want, len) == 0);
}

static void testBuild() {
    uint8_t b[kMaxMsg];
    // 001 0000 000001 000 = 0x2008
    const uint8_t ping[] = {0x20, 0x08, 0x00};
    same(b, buildCtrl(b, 0, kPing), ping, sizeof(ping));
    // number 3: 001 0011 000001 000 = 0x2608; 19 is number 3 again
    const uint8_t caps[] = {0x26, 0x08, 0x06};
    same(b, buildCtrl(b, 3, kGetOutputCaps), caps, sizeof(caps));
    same(b, buildCtrl(b, 19, kGetOutputCaps), caps, sizeof(caps));
    // number 15, data: 001 1111 000001 001 = 0x3e09; mode 1, 9000 mV = 0x384, 3000 mA = 0x12c
    const uint8_t req[] = {0x3e, 0x09, 0x02, 0x08, 0x10, 0, 0, 0, 0x03, 0x84, 0x01, 0x2c};
    same(b, buildRequest(b, 15, 1, 9000, 3000), req, sizeof(req));
    // rounded down to the step
    const uint8_t req2[] = {0x20, 0x09, 0x02, 0x08, 0x20, 0, 0, 0, 0x04, 0x4c, 0x01, 0x90};
    same(b, buildRequest(b, 0, 2, 11009, 4009), req2, sizeof(req2));
    // 3000 ms = 0xbb8
    const uint8_t wd[] = {0x22, 0x09, 0x08, 0x02, 0x0b, 0xb8};
    same(b, buildWatchdog(b, 1, 3000), wd, sizeof(wd));
}

static void testParse() {
    Msg m;
    // to the sink: 010 0101 000001 000 = 0x4a08
    const uint8_t accept[] = {0x4a, 0x08, 0x03};
    assert(parse(accept, 3, m) && m.addr == kSink && m.number == 5 && m.version == 1 && m.type == kTypeCtrl && m.command == kAccept);
    assert(!parse(accept, 2, m) && !parse(nullptr, 3, m));

    // two modes: 1 = 3.40-5.90 V, 0-5.00 A, steps 10/10; 2 = 5.50-11.00 V, 0.50-4.00 A, steps 20 mV/50 mA
    uint8_t caps[] = {0x40, 0x09, 0x01, 0x10,
                      0x10, 0x02, 0x4e, 0x01, 0x54, 0x01, 0xf4, 0x00,
                      0x29, 0x04, 0x4c, 0x02, 0x26, 0x01, 0x90, 0x32, 0xaa};
    Mode md[kMaxModes];
    assert(parse(caps, 20, m) && m.type == kTypeData && parseCaps(m, md, kMaxModes) == 2);
    assert(md[0].index == 1 && md[0].minMv == 3400 && md[0].maxMv == 5900 && md[0].stepMv == 10);
    assert(md[0].minMa == 0 && md[0].maxMa == 5000 && md[0].stepMa == 10);
    assert(md[1].index == 2 && md[1].minMv == 5500 && md[1].maxMv == 11000 && md[1].stepMv == 20);
    assert(md[1].minMa == 500 && md[1].maxMa == 4000 && md[1].stepMa == 50);
    assert(parseCaps(m, md, 1) == 1);
    assert(parse(caps, 21, m) && m.len == 16);          // a byte behind it
    assert(!parse(caps, 19, m));                        // cut off
    caps[3] = 0x0f;
    assert(parse(caps, 20, m) && parseCaps(m, md, kMaxModes) == 0);   // not a whole number of modes
    caps[3] = 0xff;
    assert(!parse(caps, 20, m));
    // a voltage beyond what fits is not wrapped into a small one
    const Mode wild = parseMode(0x10ffffffffffff00ull);
    assert(wild.maxMv == 0xffff && wild.minMv == 0xffff && wild.maxMa == 0xffff);

    // 27 C inside (77 = 0x4d), plug unknown (0), 8.63 V = 0x35f, 3.02 A = 0x12e
    const uint8_t info[] = {0x42, 0x09, 0x03, 0x08, 0, 0, 0x4d, 0, 0x03, 0x5f, 0x01, 0x2e};
    SourceInfo s;
    assert(parse(info, sizeof(info), m) && parseSourceInfo(m, s));
    assert(s.devC == 27 && s.plugC == -50 && s.mv == 8630 && s.ma == 3020);
    assert(!parseSourceInfo(Msg{}, s));

    const uint8_t vendor[] = {0x40, 0x0a, 0x22, 0xd9, 0x02, 0x11, 0x22};
    assert(parse(vendor, sizeof(vendor), m) && m.type == kTypeVendor && m.vendor == 0x22d9 && m.len == 2 && m.data[1] == 0x22);
    assert(!parse(vendor, 6, m));
    const uint8_t odd[] = {0x40, 0x0d, 0x01, 0x00};
    assert(!parse(odd, sizeof(odd), m));
}

static void testModeAndCable() {
    // What an OPPO adapter offered on 2026-12-24: 3.3-5 V and 5-11 V, 3 A each.
    const uint8_t caps[] = {0x40, 0x09, 0x01, 0x10, 0x19, 0x01, 0xf4, 0x01, 0x4a, 0x01, 0x2c, 0x14, 0x29, 0x04, 0x4c, 0x01, 0xf4, 0x01, 0x2c, 0x14};
    Msg m;
    Mode md[kMaxModes];
    assert(parse(caps, sizeof(caps), m));
    const uint32_t n = parseCaps(m, md, kMaxModes);
    assert(n == 2 && md[0].minMv == 3300 && md[0].maxMv == 5000 && md[1].minMv == 5000 && md[1].maxMv == 11000 && md[1].maxMa == 3000);
    const Mode *p = pickMode(md, n, 6600, 9400);
    assert(p == &md[1]);
    assert(pickMode(md, 1, 6600, 9400) == nullptr && pickMode(md, 0, 6600, 9400) == nullptr);
    md[0] = md[1];
    md[0].maxMa = 2000;
    assert(pickMode(md, 2, 6600, 9400) == &md[1]);

    // refused: message 5, a data message, REQUEST, out of range
    const uint8_t no[] = {0x42, 0x09, 0x09, 0x04, 0x05, 0x01, 0x02, 0x04};
    Refusal r;
    assert(parse(no, sizeof(no), m) && parseRefusal(m, r));
    assert(r.number == 5 && r.type == kTypeData && r.command == kRequest && r.reason == 4);

    // the device tree's table; from 480 mOhm on no more than ordinary charging takes (1.77 A), from 700 nothing
    assert(impedanceLimitMa(0) == 6100 && impedanceLimitMa(189) == 6100);
    assert(impedanceLimitMa(190) == 5000 && impedanceLimitMa(249) == 5000 && impedanceLimitMa(250) == 4000);
    assert(impedanceLimitMa(340) == 3000 && impedanceLimitMa(380) == 2000 && impedanceLimitMa(479) == 2000);
    assert(impedanceLimitMa(480) <= 1770 && impedanceLimitMa(480) >= 1000 && impedanceLimitMa(699) == impedanceLimitMa(480) && impedanceLimitMa(700) == 0);
    // 9.00 V there, 8.40 V here, 3 A: 200 mOhm, known after ten rounds; too little current says nothing
    Impedance im;
    for (int i = 0; i < 9; ++i) assert(!im.add(9000, 8400, 3000));
    assert(!im.add(9000, 5000, 999));
    assert(im.add(9000, 8400, 3000) && im.mohm == 200);
    for (int i = 0; i < 9; ++i) assert(!im.add(8400, 8420, 2000));
    assert(im.add(8400, 8420, 2000) && im.mohm == 0);
    // measured on 2026-12-24 with a cable the adapter called bad: 9.44 V there, 8.505 V here, 1.917 A = 487 mOhm
    Impedance bad;
    for (int i = 0; i < 9; ++i) assert(!bad.add(9440, 8505, 1917));
    assert(bad.add(9440, 8505, 1917) && bad.mohm == 487 && !bad.worse() && bad.limitMa(true) == 1700);
    assert(bad.limitMa(false) == 0);      // nobody knows how warm the socket is: the stock's step, <480 0> (live.dts:38653)
    // the same cable with a plug that heats up: 1.2 V over 1.6 A = 750 mOhm
    for (int i = 0; i < 9; ++i) assert(!bad.add(9640, 8440, 1600));
    assert(bad.add(9640, 8440, 1600) && bad.mohm == 750 && bad.worse() && bad.limitMa(true) == 0);
    // Averages as measured one after the other with that cable, at the 480 step: the current does not go up and down with them.
    Impedance edge;
    const uint32_t seen[] = {477, 480, 473, 479, 481, 471, 478}, want[] = {2000, 1700, 1700, 1700, 1700, 1700, 1700};
    for (int k = 0; k < 7; ++k) {
        for (int i = 0; i < 10; ++i) (void)edge.add(8400 + seen[k] * 2, 8400, 2000);
        assert(edge.mohm == seen[k] && edge.limitMa(true) == want[k]);
    }
    for (int i = 0; i < 10; ++i) (void)edge.add(8400 + 455 * 2, 8400, 2000);
    assert(edge.limitMa(false) == 2000);
    // a good way that goes from 100 to 200 is still a good way
    Impedance ok;
    for (int i = 0; i < 10; ++i) (void)ok.add(8700, 8500, 2000);
    for (int i = 0; i < 10; ++i) (void)ok.add(8900, 8500, 2000);
    assert(ok.first == 100 && ok.mohm == 200 && !ok.worse() && ok.limitMa(false) == 5000);
}

// No charging without the adapter's watchdog, no ordinary charging before 5 V is back.
static void testWatchdogAndBack() {
    Msg m = {};
    m.type = kTypeCtrl;
    m.command = kAccept;
    assert(watchdogAnswer(m) == 1);
    m.command = kPing;
    assert(watchdogAnswer(m) == 0);
    const uint8_t no[] = {0x42, 0x09, 0x09, 0x04, 0x05, 0x01, 0x02, 0x04};
    assert(parse(no, sizeof(no), m) && watchdogAnswer(m) == -1);

    assert(backStep(5050, 0, false) == kBackThere && backStep(0, 0, false) == kBackThere && backStep(5599, 9999, true) == kBackThere);
    // 9 V, and a pump that says nothing, are not 5 V
    assert(backStep(9000, 999, false) == kBackWait && backStep(kBackUnread, 999, false) == kBackWait);
    assert(backStep(9000, 1000, false) == kBackReset && backStep(9000, 1050, true) == kBackWait && backStep(kBackUnread, 1000, false) == kBackReset);
    assert(backStep(9000, 2999, true) == kBackWait && backStep(9000, 3000, true) == kBackGiveUp);
}

int main() {
    testWatchdogAndBack();
    assert(flagWord(0x40, 0x01, 0x80) == (kFlagHandshakeOk | kFlagHardReset | kFlagConflict));
    testBuild();
    testParse();
    testModeAndCable();
    printf("ufcs_host_test: ALL PASSED\n");
    return 0;
}
