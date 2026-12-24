// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515 / SM8845P): Zero-kernel-dependency Goodix GT9966 HBP
// type=0x05 active stylus frame parser, IQ demodulator, 1D centroid/tilt solver,
// and standard USB HID Pen/Stylus (UsagePage 0x0d, Usage 0x02/0x20, Report ID 8) encoder.
//
// Shared directly between Opd2515TouchProbe.cpp / Opd2515TouchHid.cpp (XNU kernel)
// and tests/stylus_host_test.cpp (Mac host ASan+UBSan Gate C suite).
//
// Ground-truth verified from OPD2515_16.0.8.310 libafepanel_gt9966.so (ParseFramedata,
// TpdParseStylusData, StylusDataPreProc, IqToRawDataBySqrt, AppStylusProc) & live Boot #179 captures.
#ifndef OPD2515_STYLUS_PROTO_H
#define OPD2515_STYLUS_PROTO_H

#include <stdint.h>
#include <stddef.h>

namespace opd2515_stylus {

static constexpr uint8_t  kStylusReportId  = 0x08u;
static constexpr uint32_t kStylusReportLen = 10u; // [id, flags, x(2), y(2), pressure(2), tiltX(1), tiltY(1)]

static constexpr uint32_t kTxNum = 32u; // X axis (0..26879)
static constexpr uint32_t kRxNum = 48u; // Y axis (0..40319)

// 16x sub-pixel logical range matching stock Android touchpanel_pen (event4: 26880 x 40320)
// Physical 8.8" BOE XN254 panel: 121 x 182 mm
static constexpr uint16_t kStylusMaxX     = 26879u;
static constexpr uint16_t kStylusMaxY     = 40319u;
static constexpr uint16_t kStylusMaxPress = 16383u;
static constexpr int8_t   kStylusMaxTilt  = 60;

// Signal detection thresholds (above per-axis far-from-peak baseline; noise floor ~10-15)
static constexpr int32_t  kTipDetectThresh  = 28;
static constexpr int32_t  kRingDetectThresh = 22;
static constexpr uint16_t kTipPressDeadzone = 4u;

static constexpr uint8_t kFlagTipSwitch    = (1u << 0);
static constexpr uint8_t kFlagBarrelSwitch = (1u << 1);
static constexpr uint8_t kFlagInvert       = (1u << 2);
static constexpr uint8_t kFlagEraser       = (1u << 3);
static constexpr uint8_t kFlagInRange      = (1u << 4);

static inline uint16_t rd16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8));
}

static inline int16_t rd16s(const uint8_t *p) {
    return static_cast<int16_t>(rd16(p));
}

// Fast exact integer sqrt(n) for uint32_t (-mgeneral-regs-only safe)
static inline uint32_t isqrt32(uint32_t n) {
    uint32_t x = n;
    uint32_t y = 0u;
    uint32_t bit = 1u << 30;
    while (bit > x) bit >>= 2;
    while (bit != 0u) {
        if (x >= y + bit) {
            x -= y + bit;
            y = (y >> 1) + bit;
        } else {
            y >>= 1;
        }
        bit >>= 2;
    }
    return y;
}

struct ParsedFrame {
    uint16_t frameIndex = 0;
    uint16_t frameLen   = 0;
    uint8_t  mask       = 0;
    uint8_t  flags9     = 0;

    bool     hasTip     = false;
    bool     tipIsIq    = false;
    const uint8_t *tipData = nullptr;

    bool     hasRing    = false;
    bool     ringIsIq   = false;
    const uint8_t *ringData = nullptr;

    bool     hasInfo    = false;
    uint8_t  sideKeys   = 0;
    uint8_t  freqIdx    = 0;
    uint8_t  tipValid   = 0;
    uint8_t  ringValid  = 0;
    uint8_t  forceState = 0; // info[0x0a]
    uint8_t  penType    = 0; // info[0x16]: 3 = OPPO Pencil 3

    const uint8_t *uplink    = nullptr;
    uint8_t        uplinkLen = 0;
    uint16_t       compLen   = 0;
};

// Why a frame gives no position, or why a line ended.
enum PenLoss : uint8_t {
    kLossNone = 0u,
    kLossWeak,      // the tip's signal is below kTipDetectThresh
    kLossNoTip,     // no tip in the frame, or the controller's own flags say that it sees none
    kLossState,     // the frame's state byte is not 0
    kLossBadFrame,  // header, length or trailer wrong
    kLossQuiet,     // no pen frame at all
    kLossPressure,  // the position is there, the pressure is gone: the pen was lifted
    kLossReset,     // controller restarted or switched off
    kLossKinds,
};

static inline const char *penLossName(uint32_t k) {
    switch (k) {
        case kLossWeak:     return "weak";
        case kLossNoTip:    return "notip";
        case kLossState:    return "state";
        case kLossBadFrame: return "bad";
        case kLossQuiet:    return "quiet";
        case kLossPressure: return "pressure";
        case kLossReset:    return "reset";
        default:            return "?";
    }
}

struct StylusSample {
    bool     valid    = false;
    bool     inRange  = false;
    bool     tipDown  = false;
    uint8_t  buttons  = 0;
    uint8_t  penType  = 0;
    uint8_t  loss     = kLossNone; // without a position: why
    uint16_t x        = 0;
    uint16_t y        = 0;
    uint16_t pressure = 0;
    int8_t   tiltX    = 0;
    int8_t   tiltY    = 0;
    int32_t  tipPeakX = 0;
    int32_t  tipPeakY = 0;
    uint16_t frameIdx = 0;
};

struct StylusFilter {
    bool     active    = false;
    int32_t  fx        = 0; // Q4 fixed-point
    int32_t  fy        = 0; // Q4 fixed-point
    int32_t  ftx       = 0; // Q4 tiltX
    int32_t  fty       = 0; // Q4 tiltY

    void reset() {
        active = false;
        fx = fy = ftx = fty = 0;
    }
};

// Parse GT9966 HBP type=0x05 stylus frame header, verify checksum & trailing frame_index,
// and locate exact sub-block pointers in strict TpdParseStylusData wire order.
static inline bool parseType05Frame(const uint8_t *buf, size_t readLen, ParsedFrame &out) {
    out = ParsedFrame{};
    if (!buf || readLen < 16u) return false;
    if (buf[0] != 0x80u || buf[1] != 0x05u) return false;

    const uint16_t flen = rd16(buf + 6u);
    if (flen < 16u || static_cast<size_t>(flen) > readLen) return false;

    const uint16_t fidx = rd16(buf + 4u);
    const uint16_t fidxEnd = rd16(buf + flen - 2u);
    if (fidx != fidxEnd) return false;

    uint32_t csum = 0u;
    for (uint32_t i = 0u; i < 12u; ++i) csum += buf[i];
    if ((csum & 0xffffu) != rd16(buf + 12u)) return false;

    const uint8_t mask = buf[2];
    const uint8_t flags9 = buf[9];
    const uint8_t customLen = buf[11];
    const size_t bodyEnd = static_cast<size_t>(flen) - 2u;
    size_t off = 14u;

    out.frameIndex = fidx;
    out.frameLen = flen;
    out.mask = mask;
    out.flags9 = flags9;

    // 1. Tip (bit 0 raw amp 160B, else bit 5 interleaved IQ 320B)
    if (mask & 0x01u) {
        if (off + 160u > bodyEnd) return false;
        out.hasTip = true; out.tipIsIq = false; out.tipData = buf + off;
        off += 160u;
    } else if (mask & 0x20u) {
        if (off + 320u > bodyEnd) return false;
        out.hasTip = true; out.tipIsIq = true; out.tipData = buf + off;
        off += 320u;
    }

    // 2. Ring (bit 1 raw amp 160B, else bit 6 interleaved IQ 320B)
    if (mask & 0x02u) {
        if (off + 160u > bodyEnd) return false;
        out.hasRing = true; out.ringIsIq = false; out.ringData = buf + off;
        off += 160u;
    } else if (mask & 0x40u) {
        if (off + 320u > bodyEnd) return false;
        out.hasRing = true; out.ringIsIq = true; out.ringData = buf + off;
        off += 320u;
    }

    // 3. Aux raw3 (bit 2, 160B)
    if (mask & 0x04u) {
        if (off + 160u > bodyEnd) return false;
        off += 160u;
    }

    // 4. Self-cap raw (bit 3, 160B)
    if (mask & 0x08u) {
        if (off + 160u > bodyEnd) return false;
        off += 160u;
    }

    // 5. Compressed mutual (bit 7, 14B header + comp_len; always advance 14 even when comp_len==0!)
    if (mask & 0x80u) {
        if (off + 14u > bodyEnd) return false;
        const uint16_t compLen = rd16(buf + off + 12u);
        if (off + 14u + compLen > bodyEnd) return false;
        out.compLen = compLen;
        off += 14u + compLen;
    }

    // 6. Stylus info block (bit 4, 32B)
    if (mask & 0x10u) {
        if (off + 32u > bodyEnd) return false;
        const uint8_t *info = buf + off;
        out.hasInfo    = true;
        out.sideKeys   = info[0x02];
        out.freqIdx    = info[0x04];
        out.tipValid   = info[0x06];
        out.ringValid  = info[0x07];
        out.forceState = info[0x0a];
        out.penType    = info[0x16];
        off += 32u;
    }

    // 7. Optional FW request / uplink block (flags9 bit 4)
    if (flags9 & 0x10u) {
        if (off + 1u > bodyEnd) return false;
        const uint8_t rlen = buf[off];
        if (rlen == 0u || off + 1u + rlen > bodyEnd) return false;
        out.uplink = buf + off + 1u;
        out.uplinkLen = rlen;
        off += 1u + rlen;
    }

    // 8. Optional custom OPPO tail (customLen != 0, typically 76B)
    if (customLen != 0u) {
        if (off + customLen > bodyEnd) return false;
        off += customLen;
    }

    return off <= bodyEnd;
}

// Compute 1D peak & 1/16-channel centroid from N channels (either IQ or raw int16).
// Uses an inline 48-entry buffer on caller's scratch (192B max, caller keeps frame <= 512B).
// Returns peak-minus-baseline amplitude; writes pos16 in [0 .. (N-1)*16].
static inline int32_t solveAxis1D(const uint8_t *data, bool isIq, uint32_t chOff, uint32_t n,
                                  int32_t *ampScratch, int32_t &outPos16) {
    int32_t maxV = -1;
    uint32_t maxI = 0u;
    for (uint32_t i = 0u; i < n; ++i) {
        const uint32_t idx = chOff + i;
        int32_t v = 0;
        if (isIq) {
            const int32_t re = rd16s(data + idx * 4u);
            const int32_t im = rd16s(data + idx * 4u + 2u);
            v = static_cast<int32_t>(isqrt32(static_cast<uint32_t>(re * re + im * im)));
        } else {
            int32_t s = rd16s(data + idx * 2u);
            v = (s < 0) ? -s : s;
        }
        ampScratch[i] = v;
        if (v > maxV) {
            maxV = v;
            maxI = i;
        }
    }

    // Estimate per-axis floor from channels at least 6 away from peak (avoids DC offset bias)
    int32_t baseSum = 0;
    int32_t baseCnt = 0;
    for (uint32_t i = 0u; i < n; ++i) {
        uint32_t dist = (i > maxI) ? (i - maxI) : (maxI - i);
        if (dist >= 6u) {
            baseSum += ampScratch[i];
            baseCnt++;
        }
    }
    const int32_t base = (baseCnt > 0) ? (baseSum / baseCnt) : 0;
    const int32_t peak = maxV - base;
    if (peak <= 0) {
        outPos16 = static_cast<int32_t>(maxI) * 16;
        return 0;
    }

    // 5-point weighted centroid around maxI (clamped to [0 .. n-1])
    int32_t wSum = 0;
    int32_t wiSum = 0;
    const int32_t lo = (maxI >= 2u) ? static_cast<int32_t>(maxI) - 2 : 0;
    const int32_t hi = (maxI + 2u < n) ? static_cast<int32_t>(maxI) + 2 : static_cast<int32_t>(n) - 1;
    for (int32_t i = lo; i <= hi; ++i) {
        int32_t w = ampScratch[i] - base;
        if (w > 0) {
            wSum += w;
            wiSum += w * (i - static_cast<int32_t>(maxI));
        }
    }
    int32_t pos16 = static_cast<int32_t>(maxI) * 16;
    if (wSum > 0) {
        // Round toward nearest 1/16 channel
        int32_t num = wiSum * 16;
        pos16 += (num >= 0) ? ((num + wSum / 2) / wSum) : ((num - wSum / 2) / wSum);
    }
    const int32_t maxPos = static_cast<int32_t>(n - 1u) * 16;
    if (pos16 < 0) pos16 = 0;
    if (pos16 > maxPos) pos16 = maxPos;
    outPos16 = pos16;
    return peak;
}

static inline int8_t clampTilt(int32_t v) {
    if (v < -kStylusMaxTilt) return -kStylusMaxTilt;
    if (v > kStylusMaxTilt) return kStylusMaxTilt;
    return static_cast<int8_t>(v);
}

// Decode a parsed type=0x05 frame into a StylusSample (combines BLE pressure).
// ampScratch must have >= 48 int32_t entries (passed by caller to keep stack small).
static inline void decodeStylusSample(const ParsedFrame &pf, uint16_t blePressure,
                                      int32_t *ampScratch, StylusSample &out) {
    out = StylusSample{};
    out.frameIdx = pf.frameIndex;
    out.penType = pf.penType;
    out.loss = !pf.hasTip ? kLossNoTip : kLossState;
    if (!pf.hasTip || (pf.hasInfo && pf.forceState != 0u)) return;

    int32_t tipX16 = 0, tipY16 = 0;
    const int32_t pkX = solveAxis1D(pf.tipData, pf.tipIsIq, 0u, kTxNum, ampScratch, tipX16);
    const int32_t pkY = solveAxis1D(pf.tipData, pf.tipIsIq, kTxNum, kRxNum, ampScratch, tipY16);
    out.tipPeakX = pkX;
    out.tipPeakY = pkY;

    const bool infoOk = !pf.hasInfo || (pf.tipValid != 0u || pf.ringValid != 0u);
    out.loss = infoOk ? kLossWeak : kLossNoTip;
    if (!infoOk || pkX < kTipDetectThresh || pkY < kTipDetectThresh) {
        return;
    }

    out.loss = kLossNone;
    out.valid = true;
    out.inRange = true;
    out.x = static_cast<uint16_t>((static_cast<uint32_t>(tipX16) * kStylusMaxX) / ((kTxNum - 1u) * 16u));
    out.y = static_cast<uint16_t>((static_cast<uint32_t>(tipY16) * kStylusMaxY) / ((kRxNum - 1u) * 16u));

    uint32_t p = blePressure;
    if (p > kStylusMaxPress) p = kStylusMaxPress;
    out.pressure = static_cast<uint16_t>(p);
    out.tipDown = (p >= kTipPressDeadzone);

    if (pf.hasInfo) {
        out.buttons = static_cast<uint8_t>((pf.sideKeys & 0x01u) ? 1u : 0u);
    }

    if (pf.hasRing && (!pf.hasInfo || pf.ringValid == 1u)) {
        int32_t ringX16 = 0, ringY16 = 0;
        const int32_t rPkX = solveAxis1D(pf.ringData, pf.ringIsIq, 0u, kTxNum, ampScratch, ringX16);
        const int32_t rPkY = solveAxis1D(pf.ringData, pf.ringIsIq, kTxNum, kRxNum, ampScratch, ringY16);
        if (rPkX >= kRingDetectThresh && rPkY >= kRingDetectThresh) {
            out.tiltX = clampTilt(((ringX16 - tipX16) * 30) / 16);
            out.tiltY = clampTilt(((ringY16 - tipY16) * 30) / 16);
        }
    }
}

// Adaptive integer EMA smoother for a sample that has a position. When a line begins and ends is StylusContact's business.
static inline void smoothStylusSample(StylusFilter &st, const StylusSample &raw, StylusSample &out) {
    const int32_t rx = static_cast<int32_t>(raw.x) * 16;
    const int32_t ry = static_cast<int32_t>(raw.y) * 16;
    const int32_t rtx = static_cast<int32_t>(raw.tiltX) * 16;
    const int32_t rty = static_cast<int32_t>(raw.tiltY) * 16;

    if (!st.active) {
        st.active = true;
        st.fx = rx; st.fy = ry;
        st.ftx = rtx; st.fty = rty;
    } else {
        int32_t dx = rx - st.fx; if (dx < 0) dx = -dx;
        int32_t dy = ry - st.fy; if (dy < 0) dy = -dy;
        // Fast move (> ~4 logical px = 64 subpx): alpha = 3/4; slow/still: alpha = 3/8
        const bool fast = (dx + dy) > (64 * 16);
        if (fast) {
            st.fx += ((rx - st.fx) * 3) / 4;
            st.fy += ((ry - st.fy) * 3) / 4;
        } else {
            st.fx += ((rx - st.fx) * 3) / 8;
            st.fy += ((ry - st.fy) * 3) / 8;
        }
        st.ftx += (rtx - st.ftx) / 4;
        st.fty += (rty - st.fty) / 4;
    }

    out = raw;
    int32_t ox = (st.fx + 8) / 16;
    int32_t oy = (st.fy + 8) / 16;
    if (ox < 0) ox = 0; else if (ox > kStylusMaxX) ox = kStylusMaxX;
    if (oy < 0) oy = 0; else if (oy > kStylusMaxY) oy = kStylusMaxY;
    out.x = static_cast<uint16_t>(ox);
    out.y = static_cast<uint16_t>(oy);
    out.tiltX = clampTilt((st.ftx >= 0 ? (st.ftx + 8) : (st.ftx - 8)) / 16);
    out.tiltY = clampTilt((st.fty >= 0 ? (st.fty + 8) : (st.fty - 8)) / 16);
}

// ---- when a line begins and when it ends -------------------------------------------------------------------------------------------
//
// The position comes from the touch controller, the pressure over Bluetooth: two ways that fail independently, and a gap in either used to end
// the line at once (issue #99). All waiting is in milliseconds, because neither side has a fixed rate. While a gap is waited out nothing is
// reported: the tip stays where it was, so a line that really ends has no tail, and one that goes on is joined.
//
// Where the times come from:
//   light    OPPO's touch driver (oppo-source, sm8845 pad_mini, touch_pen_algo.c, touch_pen_press_debounce) lets the last pressure stand for three
//            more values when it was below 200 of 4095 and the last change below 200: hesitating at the end of a soft stroke, not lifting. The pen
//            sends about 120 values a second, three are 25 ms.
//   firm     from a firm or quickly falling pressure OPPO takes a 0 for a lift at once. Here one single value (8 ms) is bridged as well.
//   lost     what three frames were at 120 Hz.
//   pressed  no position, but the pen itself keeps saying that its tip is pressed: it is on the glass. Long enough for a change of the radio
//            frequency, which goes chip -> Bluetooth -> pen -> Bluetooth -> chip.
//   quiet    no pen frames at all. As before; 40 ms is also what the port for the Lenovo tablet (juniorWee) waits.
struct PenHold {
    uint16_t lightMs   = 25u;
    uint16_t firmMs    = 12u;
    uint16_t lostMs    = 25u;
    uint16_t pressedMs = 60u;
    uint16_t quietMs   = 40u;
};

static constexpr uint32_t kPenLightPress = 200u * 4u; // OPPO's 200 of 4095 in our 0..16383
static constexpr uint32_t kPenSlowStep   = 200u * 4u;
static constexpr uint32_t kPenFreshMs    = 40u;       // a pressure older than this says nothing about now
static constexpr uint32_t kPenDipMs      = 60u;       // gone and back within this: no hand lifts and lands so fast
static constexpr uint32_t kPenLookMs     = 10u;       // the driver looks at the controller at least this often, unless it was busy
static constexpr uint32_t kPenGapMs      = 20u;       // a pause between two pen frames worth counting

// Two threads read the clock: a time that seems to lie ahead is now.
static inline uint32_t penAge(uint32_t nowMs, uint32_t thenMs) {
    const int32_t d = static_cast<int32_t>(nowMs - thenMs);
    return d > 0 ? static_cast<uint32_t>(d) : 0u;
}

// The pressure as it comes from the pen. Written by whoever brings it, read by the touch thread.
struct PenPressure {
    uint16_t value  = 0;    // the newest
    uint16_t firm   = 0;    // the last one that was a contact
    uint16_t step   = 0;    // its distance to the one before
    uint32_t atMs   = 0;    // when the newest came
    uint32_t lowMs  = 0;    // since when there is none
    uint32_t downMs = 0;    // since when there is some
    uint32_t dips[2] = {};  // gone and back within kPenDipMs: from firm, from light pressure
    uint32_t dipMaxMs = 0;
    uint32_t gapMaxMs = 0;  // longest time without a value while pressed

    bool pressed() const { return value >= kTipPressDeadzone; }
    bool light() const { return firm < kPenLightPress && step < kPenSlowStep; }

    void came(uint32_t v, uint32_t nowMs) {
        if (v > kStylusMaxPress) v = kStylusMaxPress;
        const bool was = pressed(), is = v >= kTipPressDeadzone;
        if (was && penAge(nowMs, atMs) > gapMaxMs) gapMaxMs = penAge(nowMs, atMs);
        if (was && !is) lowMs = nowMs;
        if (!was && is) {
            const uint32_t away = penAge(nowMs, lowMs);
            if (firm != 0u && away < kPenDipMs) {
                ++dips[light() ? 1 : 0];
                if (away > dipMaxMs) dipMaxMs = away;
            }
            downMs = nowMs;
        }
        if (is) {
            step = static_cast<uint16_t>(!was ? 0u : v > firm ? v - firm : firm - v);
            firm = static_cast<uint16_t>(v);
        }
        value = static_cast<uint16_t>(v);
        atMs = nowMs;
    }
};

struct StylusContact {
    PenHold      hold;
    StylusFilter flt;
    StylusSample last;              // as reported
    bool     near    = false;       // the pen is in range, as far as macOS knows
    bool     down    = false;       // its tip is down, as far as macOS knows
    bool     lost    = false;       // the last frames had no position ...
    uint8_t  lostWhy = kLossNone;   // ... and why the first of them had none
    bool     waiting = false;       // the pressure is gone and the hold runs
    uint8_t  upWhy   = kLossNone;
    uint32_t upMs    = 0;
    uint32_t seenMs  = 0;           // last position
    uint32_t lookMs  = 0;           // last look at the controller

    uint32_t frames[kLossKinds]  = {};  // pen frames without a position, while the pen was near
    uint32_t bridged[kLossKinds] = {};  // gaps in a line that did not end it
    uint32_t ups[kLossKinds]     = {};  // lines that ended
    uint32_t cuts[kLossKinds]    = {};  // of these: the pen had not been lifted, or was back too soon for a hand
    uint32_t downs      = 0;
    uint32_t bridgeMaxMs = 0;
    uint32_t stalls     = 0;            // the driver was busy (a command to the controller) and did not look
    uint32_t stallMaxMs = 0;

    // A pen frame. True: `out` is to be reported.
    bool frame(const StylusSample &raw, const PenPressure &p, uint32_t nowMs, StylusSample &out) {
        look(nowMs);
        if (!raw.inRange) {
            if (!near) return false;
            const uint8_t why = raw.loss != kLossNone ? raw.loss : static_cast<uint8_t>(kLossNoTip);
            ++frames[why];
            if (!lost) { lost = true; lostWhy = why; }
            return gap(p, nowMs, out);
        }
        const uint32_t away = penAge(nowMs, seenMs);
        if (down && (lost || away > kPenGapMs)) bridge(lost ? lostWhy : static_cast<uint8_t>(kLossQuiet), away);
        lost = false;
        seenMs = nowMs;
        near = true;
        StylusSample s;
        smoothStylusSample(flt, raw, s);
        if (p.pressed()) {
            if (waiting) bridge(kLossPressure, penAge(nowMs, p.lowMs));
            waiting = false;
            if (!down) begin(p, nowMs);
            s.tipDown = true;
            s.pressure = p.value;
        } else {
            if (down) {
                waiting = true;
                if (!liftDue(p, nowMs)) return false;
                lift(kLossPressure, nowMs, out);
                return true;
            }
            s.tipDown = false;
            s.pressure = 0u;
        }
        last = s;
        out = s;
        return true;
    }

    // The driver looked and there was no new pen frame.
    bool quiet(const PenPressure &p, uint32_t nowMs, StylusSample &out) {
        look(nowMs);
        return near && gap(p, nowMs, out);
    }

    // Controller restarted, or off.
    bool end(uint8_t why, uint32_t nowMs, StylusSample &out) {
        if (!near) return false;
        leave(why, nowMs, out);
        return true;
    }

private:
    // While the driver did not look at the controller, nothing was lost: that time does not count.
    void look(uint32_t nowMs) {
        const uint32_t since = penAge(nowMs, lookMs);
        if (near && since > kPenLookMs) {
            seenMs += since - kPenLookMs;
            ++stalls;
            if (since > stallMaxMs) stallMaxMs = since;
        }
        lookMs = nowMs;
    }
    bool liftDue(const PenPressure &p, uint32_t nowMs) const {
        return penAge(nowMs, p.lowMs) >= (p.light() ? hold.lightMs : hold.firmMs);
    }
    bool gap(const PenPressure &p, uint32_t nowMs, StylusSample &out) {
        if (down && !p.pressed()) {
            waiting = true;
            if (liftDue(p, nowMs)) {
                lift(kLossPressure, nowMs, out);
                return true;
            }
        }
        const bool onGlass = down && p.pressed() && penAge(nowMs, p.atMs) <= kPenFreshMs;
        const uint32_t limit = onGlass ? hold.pressedMs : lost ? hold.lostMs : hold.quietMs;
        if (penAge(nowMs, seenMs) < limit) return false;
        leave(lost ? lostWhy : static_cast<uint8_t>(kLossQuiet), nowMs, out);
        return true;
    }
    void bridge(uint8_t why, uint32_t ms) {
        ++bridged[why];
        if (ms > bridgeMaxMs) bridgeMaxMs = ms;
    }
    void begin(const PenPressure &p, uint32_t nowMs) {
        down = true;
        ++downs;
        if (upWhy == kLossNone) return;
        // After a lost position the pen itself knows better than any clock: pressed all the time means that the line was cut.
        const bool cut = upWhy == kLossPressure ? penAge(nowMs, upMs) < kPenDipMs : static_cast<int32_t>(upMs - p.downMs) >= 0;
        if (cut) ++cuts[upWhy];
        upWhy = kLossNone;
    }
    void lift(uint8_t why, uint32_t nowMs, StylusSample &out) {
        if (down) { ++ups[why]; upWhy = why; upMs = nowMs; }
        down = waiting = false;
        last.tipDown = false;
        last.pressure = 0u;
        out = last;
    }
    void leave(uint8_t why, uint32_t nowMs, StylusSample &out) {
        lift(why, nowMs, out);
        near = lost = false;
        flt.reset();
        last.inRange = false;
        last.buttons = 0u;
        last.tiltX = last.tiltY = 0;
        out = last;
    }
};

// Messages from the touch controller to the pen (its timing, a change of the radio frequency, its size). Each has to reach the pen, in order;
// OPPO's driver keeps 32 and wakes the service that sends them on. Here the reader waits in the kernel, so a few are enough. The same message once
// more within 100 ms is dropped: the pen gets it no more often than when it was fetched ten times a second.
struct PenUplinkRing {
    static constexpr uint32_t kSlots = 8u, kMax = 32u, kSameMs = 100u;
    struct Msg {
        uint32_t seq = 0;
        uint32_t ms  = 0;
        uint8_t  len = 0;
        uint8_t  data[kMax] = {};
    };
    Msg      msg[kSlots];
    uint32_t seq  = 0;              // of the newest one; 0: none yet
    uint32_t same = 0;              // dropped: the newest one again
    uint32_t bad  = 0;              // dropped: no sensible length

    bool put(const uint8_t *d, uint32_t n, uint32_t nowMs) {
        if (!d || n == 0u || n > kMax) { ++bad; return false; }
        const Msg &old = msg[seq % kSlots];
        if (seq != 0u && old.len == n && penAge(nowMs, old.ms) < kSameMs) {
            uint32_t i = 0u;
            while (i < n && old.data[i] == d[i]) ++i;
            if (i == n) { ++same; return false; }
        }
        Msg &m = msg[++seq % kSlots];
        m.seq = seq;
        m.ms = nowMs;
        m.len = static_cast<uint8_t>(n);
        for (uint32_t i = 0u; i < n; ++i) m.data[i] = d[i];
        return true;
    }
    // A reader that knows none yet passes ~0: only what comes from now on.
    uint32_t from(uint32_t seen) const { return seen > seq ? seq : seen; }
    // The oldest one after `seen` that is still there.
    bool next(uint32_t seen, Msg &out) const {
        if (seen >= seq) return false;
        const uint32_t oldest = seq > kSlots ? seq - kSlots + 1u : 1u;
        out = msg[(seen + 1u > oldest ? seen + 1u : oldest) % kSlots];
        return true;
    }
    bool newest(Msg &out) const {
        if (seq == 0u) return false;
        out = msg[seq % kSlots];
        return true;
    }
};

static inline void encodeStylusReport(const StylusSample &s, uint8_t out[kStylusReportLen]) {
    uint8_t flags = 0u;
    if (s.inRange) {
        flags |= kFlagInRange;
        if (s.tipDown) flags |= kFlagTipSwitch;
        if (s.buttons & 1u) flags |= kFlagBarrelSwitch;
    }
    const uint16_t press = (s.inRange && s.tipDown) ? s.pressure : 0u;
    out[0] = kStylusReportId;
    out[1] = flags;
    out[2] = static_cast<uint8_t>(s.x & 0xffu);
    out[3] = static_cast<uint8_t>((s.x >> 8) & 0xffu);
    out[4] = static_cast<uint8_t>(s.y & 0xffu);
    out[5] = static_cast<uint8_t>((s.y >> 8) & 0xffu);
    out[6] = static_cast<uint8_t>(press & 0xffu);
    out[7] = static_cast<uint8_t>((press >> 8) & 0xffu);
    out[8] = static_cast<uint8_t>(s.tiltX);
    out[9] = static_cast<uint8_t>(s.tiltY);
}

// Standard USB HID Pen / Stylus descriptor (UsagePage 0x0d, Usage 0x02 Pen / 0x20 Stylus)
// Matches macOS BKHIDDirectTouchEventProcessor & IOHIDEventDriver natively.
#define OPD2515_STYLUS_HID_DESCRIPTOR \
    0x05, 0x0d,             /* Usage Page (Digitizers) */ \
    0x09, 0x02,             /* Usage (Pen) */ \
    0xa1, 0x01,             /* Collection (Application) */ \
    0x85, kStylusReportId,  /*   Report ID (8) */ \
    0x09, 0x20,             /*   Usage (Stylus) */ \
    0xa1, 0x00,             /*   Collection (Physical) */ \
    0x09, 0x42,             /*     Usage (Tip Switch) */ \
    0x09, 0x44,             /*     Usage (Barrel Switch) */ \
    0x09, 0x3c,             /*     Usage (Invert) */ \
    0x09, 0x45,             /*     Usage (Eraser) */ \
    0x09, 0x32,             /*     Usage (In Range) */ \
    0x15, 0x00,             /*     Logical Minimum (0) */ \
    0x25, 0x01,             /*     Logical Maximum (1) */ \
    0x75, 0x01,             /*     Report Size (1) */ \
    0x95, 0x05,             /*     Report Count (5) */ \
    0x81, 0x02,             /*     Input (Data, Var, Abs) */ \
    0x95, 0x03,             /*     Report Count (3) padding */ \
    0x81, 0x03,             /*     Input (Const, Var, Abs) */ \
    0x05, 0x01,             /*     Usage Page (Generic Desktop) */ \
    0x09, 0x30,             /*     Usage (X) */ \
    0x55, 0x0e,             /*     Unit Exponent (-2) -> 0.01 cm */ \
    0x65, 0x11,             /*     Unit (Centimeter, SI Linear) */ \
    0x35, 0x00,             /*     Physical Minimum (0) */ \
    0x46, 0xba, 0x04,       /*     Physical Maximum (1210 = 12.10 cm = 121.0 mm) */ \
    0x26, 0xff, 0x68,       /*     Logical Maximum (26879) */ \
    0x75, 0x10,             /*     Report Size (16) */ \
    0x95, 0x01,             /*     Report Count (1) */ \
    0x81, 0x02,             /*     Input (Data, Var, Abs) */ \
    0x09, 0x31,             /*     Usage (Y) */ \
    0x46, 0x1c, 0x07,       /*     Physical Maximum (1820 = 18.20 cm = 182.0 mm) */ \
    0x27, 0x7f, 0x9d, 0x00, 0x00, /* Logical Maximum (40319; 32-bit so signed HID parser stays positive) */ \
    0x81, 0x02,             /*     Input (Data, Var, Abs) */ \
    0x05, 0x0d,             /*     Usage Page (Digitizers) */ \
    0x09, 0x30,             /*     Usage (Tip Pressure) */ \
    0x55, 0x00,             /*     Unit Exponent (0) */ \
    0x65, 0x00,             /*     Unit (None) */ \
    0x35, 0x00,             /*     Physical Minimum (0) */ \
    0x46, 0xff, 0x3f,       /*     Physical Maximum (16383) */ \
    0x26, 0xff, 0x3f,       /*     Logical Maximum (16383) */ \
    0x81, 0x02,             /*     Input (Data, Var, Abs) */ \
    0x09, 0x3d,             /*     Usage (X Tilt) */ \
    0x09, 0x3e,             /*     Usage (Y Tilt) */ \
    0x15, 0xc4,             /*     Logical Minimum (-60) */ \
    0x25, 0x3c,             /*     Logical Maximum (60) */ \
    0x35, 0xc4,             /*     Physical Minimum (-60) */ \
    0x45, 0x3c,             /*     Physical Maximum (60) */ \
    0x65, 0x14,             /*     Unit (Degrees, Eng Rot) */ \
    0x75, 0x08,             /*     Report Size (8) */ \
    0x95, 0x02,             /*     Report Count (2) */ \
    0x81, 0x02,             /*     Input (Data, Var, Abs) */ \
    0xc0,                   /*   End Collection (Physical) */ \
    0xc0                    /* End Collection (Application) */

} // namespace opd2515_stylus

#endif // OPD2515_STYLUS_PROTO_H
