// SPDX-License-Identifier: BSD-2-Clause-Patent
// Real-source Mac host unit tests (ASan+UBSan) for Opd2515StylusProto.h.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "Opd2515StylusProto.h"
#include "../tools/tablet/OPDPenBridge/PenPressure.h"

using namespace opd2515_stylus;

static void wr16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

static void wr16s(uint8_t *p, int16_t v) {
    wr16(p, static_cast<uint16_t>(v));
}

static void finalizeHeader(std::vector<uint8_t> &buf, uint8_t mask, uint16_t fidx,
                           uint8_t flags9 = 0, uint8_t customLen = 0) {
    const uint16_t flen = static_cast<uint16_t>(buf.size());
    buf[0] = 0x80u;
    buf[1] = 0x05u;
    buf[2] = mask;
    buf[3] = 0x02u;
    wr16(&buf[4], fidx);
    wr16(&buf[6], flen);
    buf[8] = 0x00u;
    buf[9] = flags9;
    buf[10] = 0x00u;
    buf[11] = customLen;
    uint32_t sum = 0;
    for (int i = 0; i < 12; ++i) sum += buf[i];
    wr16(&buf[12], static_cast<uint16_t>(sum & 0xffffu));
    wr16(&buf[flen - 2], fidx);
}

static void testIsqrt() {
    assert(isqrt32(0) == 0);
    assert(isqrt32(1) == 1);
    assert(isqrt32(3 * 3 + 4 * 4) == 5);
    assert(isqrt32(300 * 300 + 400 * 400) == 500);
    assert(isqrt32(32767u * 32767u + 32767u * 32767u) == 46339u);
}

static void testFrameLayoutsMatchLiveCaptures() {
    // 1. mask=0x78 (bits 3,4,5,6), custom=0 -> 14 + 320 + 320 + 160 + 32 + 2 = 848
    {
        std::vector<uint8_t> f(848, 0);
        size_t infoOff = 14 + 320 + 320 + 160;
        f[infoOff + 0x06] = 1; // tipValid
        f[infoOff + 0x07] = 1; // ringValid
        f[infoOff + 0x16] = 3; // OPPO Pencil 3
        finalizeHeader(f, 0x78, 0x0002, 0x00, 0x00);
        assert(rd16(&f[12]) == 0x0154u); // matches live Boot #179 capture!
        ParsedFrame pf{};
        assert(parseType05Frame(f.data(), f.size(), pf));
        assert(pf.hasTip && pf.tipIsIq && pf.hasRing && pf.ringIsIq);
        assert(pf.hasInfo && pf.tipValid == 1 && pf.ringValid == 1 && pf.penType == 3);
        assert(pf.uplink == nullptr);

        // Corrupt checksum / trailing frame index -> rejected
        f[12] ^= 1u;
        assert(!parseType05Frame(f.data(), f.size(), pf));
        f[12] ^= 1u;
        f[846] ^= 1u;
        assert(!parseType05Frame(f.data(), f.size(), pf));
    }

    // 2. mask=0xf0 (bits 4,5,6,7), comp_len=0, custom=0x4c -> 778
    {
        std::vector<uint8_t> f(778, 0);
        // comp block at 14 + 320 + 320 = 654, comp_len = 0
        size_t infoOff = 14 + 320 + 320 + 14;
        f[infoOff + 0x06] = 1;
        f[infoOff + 0x16] = 3;
        finalizeHeader(f, 0xf0, 0x0001, 0x00, 0x4c);
        assert(rd16(&f[12]) == 0x01d1u); // matches live Boot #179 capture!
        ParsedFrame pf{};
        assert(parseType05Frame(f.data(), f.size(), pf));
        assert(pf.hasInfo && pf.tipValid == 1 && pf.penType == 3);
    }

    // 3. mask=0xf0, comp_len=456, custom=0x4c -> 1234
    {
        std::vector<uint8_t> f(1234, 0);
        wr16(&f[14 + 320 + 320 + 12], 456);
        size_t infoOff = 14 + 320 + 320 + 14 + 456;
        f[infoOff + 0x06] = 1;
        f[infoOff + 0x02] = 1; // side key
        finalizeHeader(f, 0xf0, 0x0007, 0x00, 0x4c);
        assert(rd16(&f[12]) == 0x02a0u); // matches live Boot #179 capture!
        ParsedFrame pf{};
        assert(parseType05Frame(f.data(), f.size(), pf));
        assert(pf.hasInfo && pf.sideKeys == 1 && pf.compLen == 456);
    }

    // 4. Optional uplink block (flags9 bit 4)
    {
        std::vector<uint8_t> f(848 + 1 + 27, 0);
        size_t ulOff = 14 + 320 + 320 + 160 + 32;
        f[ulOff] = 27;
        f[ulOff + 1] = 0x05;
        f[ulOff + 2] = 0x0f;
        finalizeHeader(f, 0x78, 0x0010, 0x10, 0x00);
        ParsedFrame pf{};
        assert(parseType05Frame(f.data(), f.size(), pf));
        assert(pf.uplink != nullptr && pf.uplinkLen == 27 && pf.uplink[0] == 0x05);
    }
}

static void testCentroidTiltAndFilter() {
    std::vector<uint8_t> f(848, 0);
    // Add +12/-10 DC IQ offset to all channels to verify baseline rejection
    for (uint32_t i = 0; i < 80; ++i) {
        wr16s(&f[14 + i * 4], 12);
        wr16s(&f[14 + i * 4 + 2], -10);
        wr16s(&f[14 + 320 + i * 4], 8);
        wr16s(&f[14 + 320 + i * 4 + 2], -6);
    }
    // Tip peak centered halfway between TX 15 and 16, RX 23 and 24 (exact center of 32x48)
    wr16s(&f[14 + 14 * 4], 100);
    wr16s(&f[14 + 15 * 4], 300); wr16s(&f[14 + 15 * 4 + 2], 400); // amp ~500
    wr16s(&f[14 + 16 * 4], 300); wr16s(&f[14 + 16 * 4 + 2], 400);
    wr16s(&f[14 + 17 * 4], 100);

    wr16s(&f[14 + (32 + 23) * 4], 400);
    wr16s(&f[14 + (32 + 24) * 4], 400);

    // Ring peak shifted +1 TX, -1 RX -> tiltX ~ +30, tiltY ~ -30
    wr16s(&f[14 + 320 + 16 * 4], 250);
    wr16s(&f[14 + 320 + 17 * 4], 250);
    wr16s(&f[14 + 320 + (32 + 22) * 4], 250);
    wr16s(&f[14 + 320 + (32 + 23) * 4], 250);

    size_t infoOff = 14 + 320 + 320 + 160;
    f[infoOff + 0x06] = 1;
    f[infoOff + 0x07] = 1;
    f[infoOff + 0x16] = 3;
    finalizeHeader(f, 0x78, 0x0042);

    ParsedFrame pf{};
    assert(parseType05Frame(f.data(), f.size(), pf));
    int32_t scratch[48] = {};
    StylusSample s{};
    decodeStylusSample(pf, 4000, scratch, s);
    assert(s.valid && s.inRange && s.tipDown);
    assert(s.pressure == 4000);
    assert(s.x > 13000 && s.x < 13900); // ~13439
    assert(s.y > 19800 && s.y < 20500); // ~20159
    assert(s.tiltX >= 25 && s.tiltX <= 35);
    assert(s.tiltY <= -25 && s.tiltY >= -35);

    // Encode HID report (10 bytes, Report ID 8)
    uint8_t rep[kStylusReportLen] = {};
    encodeStylusReport(s, rep);
    assert(rep[0] == kStylusReportId);
    assert((rep[1] & (kFlagInRange | kFlagTipSwitch)) == (kFlagInRange | kFlagTipSwitch));
    assert(rd16(rep + 2) == s.x && rd16(rep + 4) == s.y && rd16(rep + 6) == 4000);
    assert(static_cast<int8_t>(rep[8]) == s.tiltX && static_cast<int8_t>(rep[9]) == s.tiltY);

    // The smoother starts at the first position
    StylusFilter flt{};
    StylusSample out{};
    smoothStylusSample(flt, s, out);
    assert(out.inRange && out.x == s.x && out.y == s.y);

    // Hover (pressure=0 -> inRange=1, tipDown=0)
    decodeStylusSample(pf, 0, scratch, s);
    assert(s.valid && s.inRange && !s.tipDown);

    // Descriptor compiles cleanly
    static const uint8_t desc[] = { OPD2515_STYLUS_HID_DESCRIPTOR };
    assert(sizeof(desc) > 60 && desc[0] == 0x05 && desc[1] == 0x0d && desc[3] == 0x02);
}

static void testBlePressureScaling() {
    // Issue #20: actual Pro samples above 4095 must retain distinct pressure values.
    assert(opdPenScalePressure(0, true) == 0);
    assert(opdPenScalePressure(1696, true) == 1696);
    assert(opdPenScalePressure(4347, true) < opdPenScalePressure(7063, true));
    assert(opdPenScalePressure(7063, true) < opdPenScalePressure(9353, true));
    assert(opdPenScalePressure(9353, true) == 9353);
    assert(opdPenScalePressure(16383, true) == 16383);
    assert(opdPenScalePressure(65535, true) == 16383);

    // Preserve the existing Pencil 3 / unknown-model range and clamp.
    assert(opdPenScalePressure(0, false) == 0);
    assert(opdPenScalePressure(1, false) == 4);
    assert(opdPenScalePressure(1696, false) == 6784);
    assert(opdPenScalePressure(4095, false) == 16380);
    assert(opdPenScalePressure(4096, false) == 16383);
    assert(opdPenScalePressure(65535, false) == 16383);
}

// ---- lines that must not break (issue #99) ----
// Frames and pressures come at their own times; the driver looks at the controller every half millisecond or so (here: every millisecond).
struct Pen {
    StylusContact c;
    PenPressure p;
    uint32_t now = 1000, frameMs = 8, pressMs = 8, x = 5000;
    uint32_t nextFrame = 1000, nextPress = 1000;
    bool position = true, frames = true;
    uint32_t press = 6000;
    uint32_t ups = 0, downs = 0, leaves = 0, upAt = 0, leftAt = 0, upX = 0, lastContactX = 0;
    bool tip = false, near = false;

    void took(bool any, const StylusSample &o) {
        if (!any) return;
        if (o.tipDown && !tip) ++downs;
        if (!o.tipDown && tip) { ++ups; upAt = now; upX = o.x; }
        if (!o.inRange && near) { ++leaves; leftAt = now; }
        if (o.tipDown) { lastContactX = o.x; assert(o.pressure >= kTipPressDeadzone); }
        tip = o.tipDown;
        near = o.inRange;
    }
    void run(uint32_t ms) {
        for (const uint32_t stop = now + ms; now != stop; ++now) {
            if (pressMs != 0u && now >= nextPress) { p.came(press, now); nextPress = now + pressMs; }
            StylusSample o{};
            if (frames && now >= nextFrame) {
                StylusSample raw{};
                raw.loss = kLossWeak;
                if (position) { raw = StylusSample{}; raw.valid = raw.inRange = true; x += 10; raw.x = static_cast<uint16_t>(x); raw.y = 9000; }
                took(c.frame(raw, p, now, o), o);
                nextFrame = now + frameMs;
            } else {
                took(c.quiet(p, now, o), o);
            }
        }
    }
};

// A lost position is measured in time. Three frames were 25 ms at 120 Hz but only 12 at 240.
static void testLostPositionIsTime() {
    for (uint32_t frameMs : {4u, 8u}) {
        Pen pen;
        pen.frameMs = frameMs;
        pen.press = 0;
        pen.run(200);
        assert(pen.near && !pen.tip);
        const uint32_t seen = pen.c.seenMs;
        pen.position = false;
        pen.run(100);
        assert(pen.leaves == 1 && pen.leftAt - seen == 25u);
        assert(pen.c.ups[kLossWeak] == 0);     // hovering: no line ended
    }
    // No frames at all: 40 ms, as before.
    Pen pen;
    pen.press = 0;
    pen.run(200);
    const uint32_t seen = pen.c.seenMs;
    pen.frames = false;
    pen.run(100);
    assert(pen.leaves == 1 && pen.leftAt - seen == 40u);
}

// The pen itself says that its tip is pressed: a gap in the position does not end the line, up to 60 ms.
static void testPressedPenKeepsItsLine() {
    Pen pen;
    pen.run(200);
    assert(pen.downs == 1 && pen.tip);
    pen.position = false;                       // six frames of 8 ms without a position: 56 ms from the last to the next good one
    pen.run(44);
    pen.position = true;
    pen.run(100);
    assert(pen.ups == 0 && pen.downs == 1 && pen.c.bridged[kLossWeak] == 1 && pen.c.cuts[kLossWeak] == 0);
    assert(pen.c.bridgeMaxMs == 56u);

    pen.position = false;                       // longer: it ends, and is counted as a cut, for the pressure never went away
    pen.run(90);
    pen.position = true;
    pen.run(100);
    assert(pen.ups == 1 && pen.downs == 2 && pen.c.ups[kLossWeak] == 1 && pen.c.cuts[kLossWeak] == 1);

    // The same gap when the last word from the pen is old: 25 ms.
    Pen old;
    old.run(200);
    old.pressMs = 0;
    old.run(60);
    const uint32_t seen = old.c.seenMs;
    old.position = false;
    old.run(60);
    assert(old.ups == 1 && old.upAt - seen == 25u);
}

// OPPO's driver keeps the last pressure for three more values at the end of a soft stroke (touch_pen_press_debounce: below 200 of 4095, last
// change below 200), and from a firm one takes the first 0. Ours forgives one value there.
static void testShortDipOfPressure() {
    Pen soft;
    soft.press = 600;                           // 150 of 4095
    soft.run(200);
    soft.press = 0;
    soft.run(24);                               // three values
    soft.press = 560;
    soft.run(100);
    assert(soft.ups == 0 && soft.downs == 1 && soft.c.bridged[kLossPressure] == 1);
    assert(soft.p.dips[1] == 1 && soft.p.dips[0] == 0 && soft.p.dipMaxMs == 24u);

    Pen firm;
    firm.press = 9000;
    firm.run(200);
    firm.press = 0;
    firm.run(8);                                // one value
    firm.press = 9100;
    firm.run(100);
    assert(firm.ups == 0 && firm.downs == 1 && firm.c.bridged[kLossPressure] == 1 && firm.p.dips[0] == 1);

    firm.press = 0;                             // two values: the line ends; back after 24 ms, which no hand can do
    firm.run(24);
    firm.press = 9000;
    firm.run(100);
    assert(firm.ups == 1 && firm.downs == 2 && firm.c.cuts[kLossPressure] == 1);
}

// A real lift: how late it is reported, and where.
static void testRealLift() {
    Pen firm;
    firm.press = 9000;
    firm.run(200);
    firm.press = 0;                             // the pen goes on hovering and moving
    firm.run(200);
    assert(firm.ups == 1 && firm.upAt - firm.p.lowMs == 12u);
    assert(firm.upX == firm.lastContactX);      // no tail
    assert(firm.near && firm.c.cuts[kLossPressure] == 0 && firm.leaves == 0);

    Pen fast;                                   // 2000, 900, 120, 0 of 4095: light at the end, but falling fast
    fast.press = 8000; fast.run(200);
    fast.press = 3600; fast.run(8);
    fast.press = 480;  fast.run(8);
    fast.press = 0;    fast.run(100);
    assert(fast.ups == 1 && fast.upAt - fast.p.lowMs == 12u);

    Pen soft;
    soft.press = 600;
    soft.run(200);
    soft.press = 0;
    soft.run(200);
    assert(soft.ups == 1 && soft.upAt - soft.p.lowMs == 25u && soft.upX == soft.lastContactX);

    // Two dots, 70 ms apart, stay two dots.
    Pen dots;
    dots.run(100);
    dots.press = 0;    dots.run(70);
    dots.press = 6000; dots.run(100);
    assert(dots.downs == 2 && dots.ups == 1 && dots.c.cuts[kLossPressure] == 0);

    // The pressure is stamped by another thread, possibly after the frame was: that is no lift long ago.
    Pen race;
    race.press = 9000;
    race.run(200);
    StylusSample raw{}, o{};
    raw.valid = raw.inRange = true;
    race.p.came(0, race.now + 1);
    assert(!race.c.frame(raw, race.p, race.now, o) && race.c.down);

    // All holds at 0: the first frame without pressure ends the line, as it was before.
    Pen off;
    off.c.hold.lightMs = off.c.hold.firmMs = 0;
    off.run(200);
    off.press = 0;
    off.run(9);
    assert(off.ups == 1);
}

// A command to the controller can keep the driver busy for 100 ms. Nothing was lost in that time: a frame is waiting afterwards.
static void testBusyDriver() {
    Pen pen;
    pen.run(200);
    pen.now += 100;
    pen.p.came(pen.press, pen.now);
    pen.run(100);
    assert(pen.ups == 0 && pen.downs == 1 && pen.c.stalls == 1 && pen.c.stallMaxMs >= 100u);
    // But a pen lifted meanwhile is lifted at the next look.
    pen.p.came(0, pen.now + 20);
    pen.press = 0;
    pen.now += 100;
    const uint32_t back = pen.now;
    pen.run(100);
    assert(pen.ups == 1 && pen.upAt == back);
}

static void testControllerRestartEndsLine() {
    Pen pen;
    pen.run(200);
    StylusSample o{};
    assert(pen.c.end(kLossReset, pen.now, o) && !o.inRange && !o.tipDown && o.pressure == 0 && o.x == pen.lastContactX);
    assert(pen.c.ups[kLossReset] == 1 && !pen.c.near && !pen.c.down);
    assert(!pen.c.end(kLossReset, pen.now, o));
}

// Every reason has a counter of its own, from the frame to the line that ended.
static void testReasons() {
    std::vector<uint8_t> f(848, 0);
    const size_t info = 14 + 320 + 320 + 160;
    int32_t scratch[48] = {};
    ParsedFrame pf{};
    StylusSample s{};
    auto decode = [&](uint8_t mask) {
        finalizeHeader(f, mask, 7);
        assert(parseType05Frame(f.data(), f.size(), pf));
        decodeStylusSample(pf, 4000, scratch, s);
        return s.loss;
    };
    f[info + 0x06] = 1;
    assert(decode(0x78) == kLossWeak && !s.inRange);            // the controller sees a tip, we see no signal
    wr16s(&f[14 + 10 * 4], 27); wr16s(&f[14 + (32 + 20) * 4], 400);
    assert(decode(0x78) == kLossWeak && s.tipPeakX == 27);
    wr16s(&f[14 + 10 * 4], 400);
    assert(decode(0x78) == kLossNone && s.inRange);
    f[info + 0x0a] = 1;
    assert(decode(0x78) == kLossState && !s.inRange);
    f[info + 0x0a] = 0; f[info + 0x06] = 0; f[info + 0x07] = 0;
    assert(decode(0x78) == kLossNoTip && !s.inRange);

    for (uint8_t why : {kLossWeak, kLossNoTip, kLossState, kLossBadFrame}) {
        Pen pen;
        pen.run(200);
        StylusSample raw{}, o{};
        raw.loss = why;
        pen.p.came(6000, pen.now);
        assert(!pen.c.frame(raw, pen.p, pen.now, o));
        assert(pen.c.frames[why] == 1 && pen.c.lost && pen.c.lostWhy == why);
        pen.frames = false;
        pen.run(100);
        assert(pen.ups == 1 && pen.c.ups[why] == 1);
        for (uint32_t k = 0; k < kLossKinds; ++k) assert(k == why || pen.c.ups[k] == 0);
        assert(std::strcmp(penLossName(why), "?") != 0);
    }
}

// Messages from the controller to the pen: each one, in order, also when several come between two readings.
static void testUplinkRing() {
    PenUplinkRing r;
    PenUplinkRing::Msg m;
    assert(!r.next(0, m) && !r.newest(m));
    for (uint8_t i = 1; i <= 3; ++i) { const uint8_t d[4] = {6, i, 0, 0}; r.put(d, 4, 100u + i); }
    uint32_t seen = 0;
    for (uint8_t i = 1; i <= 3; ++i) {
        assert(r.next(seen, m) && m.seq == i && m.len == 4 && m.data[1] == i && m.ms == 100u + i);
        seen = m.seq;
    }
    assert(!r.next(seen, m));
    assert(r.newest(m) && m.seq == 3);
    for (uint8_t i = 4; i <= 20; ++i) { const uint8_t d[4] = {6, i, 0, 0}; r.put(d, 4, 100u + i); }
    assert(r.next(seen, m) && m.seq == 13 && m.data[1] == 13);  // eight are kept
    assert(r.from(~0u) == 20 && r.from(5) == 5 && !r.next(r.from(~0u), m));
    // The controller repeats itself in every frame: once each 100 ms, as often as it was fetched before.
    const uint8_t again[4] = {7, 1, 2, 3};
    for (uint32_t ms = 1000; ms < 1200; ms += 8) r.put(again, 4, ms);
    assert(r.seq == 22 && r.same == 23);
    const uint8_t big[40] = {};
    r.put(big, 33, 0); r.put(big, 0, 0); r.put(nullptr, 4, 0);  // refused
    assert(r.seq == 22 && r.bad == 3);
}

int main() {
    testBlePressureScaling();
    testIsqrt();
    testFrameLayoutsMatchLiveCaptures();
    testCentroidTiltAndFilter();
    testLostPositionIsTime();
    testPressedPenKeepsItsLine();
    testShortDipOfPressure();
    testRealLift();
    testBusyDriver();
    testControllerRestartEndsLine();
    testReasons();
    testUplinkRing();
    std::printf("  PASS: stylus_host_test (GT9966 type=0x05 848/778/1234B live vectors + IQ centroid + tilt + filter + contact holds + uplink ring + HID ID 8 ASan+UBSan 100%% OK)\n");
    return 0;
}
