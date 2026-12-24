// SPDX-License-Identifier: BSD-2-Clause-Patent
// Zero-kernel-dependency HID Digitizer & Touch Protocol helpers for OPPO Pad Mini (OPD2515).
// Shared directly between kernel driver (Opd2515TouchHid.cpp) and Mac host ASan/UBSan unit tests
// (tests/touch_host_test.cpp -> Gate C).

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace opd2515_touch {

constexpr uint8_t  kTouchReportId   = 0x01u;
constexpr uint8_t  kMaxContacts     = 5u;
constexpr uint32_t kTouchSlotBytes  = 8u; // [flags, id, x_lo, x_hi, y_lo, y_hi, width, height]
constexpr uint32_t kTouchReportLen  = 1u + kMaxContacts * kTouchSlotBytes + 2u + 1u; // 44 bytes

constexpr int32_t  kPanelMaxX       = 1679;
constexpr int32_t  kPanelMaxY       = 2519;

// HID Digitizer flags byte (bit0=TipSwitch 0x42, bit1=InRange 0x32, bit2=Confidence/TouchValid 0x47)
constexpr uint8_t  kFlagTip         = 0x01u;
constexpr uint8_t  kFlagInRange     = 0x02u;
constexpr uint8_t  kFlagConfidence  = 0x04u;

// Default fingertip contact diameter in 0.01 cm physical units (90 = 9.0 mm -> 4.5 mm radius).
constexpr uint8_t  kDefaultFingerDiam01Mm = 90u;
constexpr uint8_t  kMinFingerDiam01Mm     = 65u;
constexpr uint8_t  kMaxFingerDiam01Mm     = 140u;

// 5-contact USB-HID Digitizer / Touch Screen report descriptor aligned with macOS 27.3
// IOHIDEventDriver::parseDigitizerElement + createDigitizerTransducerEventForReport:
// - 5 fixed Logical Finger collections (slots 0..4), each with:
//   TipSwitch(0x42), InRange(0x32), Confidence(0x47), ContactID(0x51),
//   X(0..1679 -> 0..12.10 cm), Y(0..2519 -> 0..18.20 cm),
//   Width(0x48, 0..2.55 cm), Height(0x49, 0..2.55 cm)
// - Top-level RelativeScanTime(0x56, 16-bit, 100 us units), ContactCount(0x54),
//   and Feature ContactCountMaximum(0x55).
#define OPD2515_FINGER_SLOT_DESC \
    0x05, 0x0d, 0x09, 0x22, 0xa1, 0x02, /* UsagePage(Dig), Usage(Finger), Collection(Logical) */ \
    0x09, 0x42, 0x09, 0x32, 0x09, 0x47, /* TipSwitch, InRange, Confidence */ \
    0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x03, 0x81, 0x02, \
    0x95, 0x05, 0x81, 0x03,             /* 5-bit padding */ \
    0x09, 0x51, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02, /* ContactID 0..255 */ \
    0x05, 0x01, 0x65, 0x11, 0x55, 0x0e, 0x75, 0x10, 0x15, 0x00, 0x35, 0x00, /* cm * 10^-2 */ \
    0x09, 0x30, 0x26, 0x8f, 0x06, 0x46, 0xba, 0x04, 0x81, 0x02, /* X: 0..1679 -> 0..1210 (12.10cm) */ \
    0x09, 0x31, 0x26, 0xd7, 0x09, 0x46, 0x1c, 0x07, 0x81, 0x02, /* Y: 0..2519 -> 0..1820 (18.20cm) */ \
    0x05, 0x0d, 0x65, 0x11, 0x55, 0x0e, /* UsagePage(Dig), cm * 10^-2 */ \
    0x15, 0x00, 0x26, 0xff, 0x00, 0x35, 0x00, 0x46, 0xff, 0x00, /* 0..255 -> 0..2.55 cm */ \
    0x75, 0x08, 0x95, 0x02, 0x09, 0x48, 0x09, 0x49, 0x81, 0x02, /* Width, Height (8-bit each) */ \
    0x65, 0x00, 0x55, 0x00, 0x35, 0x00, 0x45, 0x00,             /* Reset Unit/Exp/Phys */ \
    0xc0,                                                        /* End Collection */

struct TouchSlotState {
    bool     active[kMaxContacts];
    uint16_t lastX[kMaxContacts];
    uint16_t lastY[kMaxContacts];
    uint8_t  lastDiam[kMaxContacts];
    uint8_t  lastDiamW[kMaxContacts];
    uint8_t  lastDiamH[kMaxContacts];
};

inline void initTouchSlotState(TouchSlotState &st) {
    memset(&st, 0, sizeof(st));
}

inline uint16_t clampAxis(int32_t v, int32_t hi) {
    if (v < 0) return 0u;
    if (v > hi) return static_cast<uint16_t>(hi);
    return static_cast<uint16_t>(v);
}

// Map Goodix GT9966 HBP peak capacitive signal (typical 120..400) to realistic fingertip
// diameter in 0.01 cm physical units (6.5 mm .. 14.0 mm). When strength <= 0 (e.g. synthetic
// tap), use a standard 9.0 mm fingertip diameter so macOS 27 direct-touch hit expansion engages.
inline uint8_t strengthToDiameter01Mm(int32_t strength) {
    if (strength <= 0) return kDefaultFingerDiam01Mm;
    // Linear map: 120 -> 70 (7.0 mm), 250 -> 95 (9.5 mm), 450 -> 135 (13.5 mm)
    int32_t d = 50 + (strength * 18) / 100;
    if (d < static_cast<int32_t>(kMinFingerDiam01Mm)) d = static_cast<int32_t>(kMinFingerDiam01Mm);
    if (d > static_cast<int32_t>(kMaxFingerDiam01Mm)) d = static_cast<int32_t>(kMaxFingerDiam01Mm);
    return static_cast<uint8_t>(d);
}

// Encode a 44-byte USB-HID Digitizer input report while preserving:
//  1. Fixed 1:1 slot-to-ContactID pinning (slot s ALWAYS carries ContactID = s),
//  2. Exact last (X, Y) coordinates + Confidence=1 on lift-up frames (prevents macOS 27
//     BackBoardHIDTouchEventProcessor from jumping touchUp to (0,0) or demoting Finger->Hand),
//  3. Physical fingertip Width/Height for macOS 27 majorRadius/minorRadius hit expansion,
//  4. 16-bit RelativeScanTime (100 us units) for flick/scroll velocity calculation.
// Returns true if the report contains any active contact OR any newly lifted contact
// (false if all slots were already idle both last frame and this frame).
// Extended encoder supporting:
//   - Per-slot retroactive cancellation via `cancelMask` (bit s set -> emit TipSwitch=0,
//     InRange=0, Confidence=0 ONLY for slot s while keeping all other active fingers untouched!),
//   - True physical 2nd-moment ellipse Width/Height (widths01Mm, heights01Mm) when provided.
inline bool encodeTouchReportEx(
    TouchSlotState &st,
    uint32_t count,
    const int32_t *xs,
    const int32_t *ys,
    const int32_t *ids,
    const int32_t *strengths,
    const uint8_t *widths01Mm,
    const uint8_t *heights01Mm,
    uint32_t cancelMask,
    uint16_t scanTime100us,
    uint8_t out[kTouchReportLen]
) {
    bool curActive[kMaxContacts] = {};
    if (count > kMaxContacts) count = kMaxContacts;

    for (uint32_t i = 0; i < count; ++i) {
        int32_t rawId = ids ? ids[i] : static_cast<int32_t>(i);
        uint32_t s = static_cast<uint32_t>(rawId < 0 ? 0 : rawId) % kMaxContacts;
        if ((cancelMask & (1u << s)) != 0u) continue;
        curActive[s] = true;
        st.lastX[s] = clampAxis(xs ? xs[i] : 0, kPanelMaxX);
        st.lastY[s] = clampAxis(ys ? ys[i] : 0, kPanelMaxY);
        uint8_t fallback = strengthToDiameter01Mm(strengths ? strengths[i] : 0);
        st.lastDiam[s] = fallback;
        st.lastDiamW[s] = (widths01Mm && widths01Mm[i] > 0u) ? widths01Mm[i] : fallback;
        st.lastDiamH[s] = (heights01Mm && heights01Mm[i] > 0u) ? heights01Mm[i] : fallback;
    }

    bool anyChangedOrActive = false;
    uint8_t activeCount = 0u;

    memset(out, 0, kTouchReportLen);
    out[0] = kTouchReportId;

    for (uint32_t s = 0; s < kMaxContacts; ++s) {
        uint8_t *slot = out + 1u + s * kTouchSlotBytes;
        const bool isDown = curActive[s];
        const bool wasDown = st.active[s];
        const bool isCancelled = (cancelMask & (1u << s)) != 0u;
        if (isDown) {
            ++activeCount;
            anyChangedOrActive = true;
            slot[0] = kFlagTip | kFlagInRange | kFlagConfidence;
            slot[6] = st.lastDiamW[s];
            slot[7] = st.lastDiamH[s];
        } else if (isCancelled && wasDown) {
            // Single-contact iPadOS cancellation: Confidence=0 + TipSwitch=0 -> touchesCancelled!
            anyChangedOrActive = true;
            slot[0] = 0u;
            slot[6] = 0u;
            slot[7] = 0u;
        } else {
            if (wasDown) {
                anyChangedOrActive = true;
            }
            // Keep Confidence=1 so IOHIDEventDriver keeps transducerType == Finger on normal lift-up!
            // Keep lastX/lastY so touchUp lands at the exact release position, NEVER (0, 0)!
            slot[0] = kFlagConfidence;
            slot[6] = 0u;
            slot[7] = 0u;
        }
        slot[1] = static_cast<uint8_t>(s);
        slot[2] = static_cast<uint8_t>(st.lastX[s] & 0xffu);
        slot[3] = static_cast<uint8_t>((st.lastX[s] >> 8) & 0xffu);
        slot[4] = static_cast<uint8_t>(st.lastY[s] & 0xffu);
        slot[5] = static_cast<uint8_t>((st.lastY[s] >> 8) & 0xffu);
        st.active[s] = isDown;
    }

    const uint32_t tail = 1u + kMaxContacts * kTouchSlotBytes;
    out[tail + 0u] = static_cast<uint8_t>(scanTime100us & 0xffu);
    out[tail + 1u] = static_cast<uint8_t>((scanTime100us >> 8) & 0xffu);
    out[tail + 2u] = activeCount;
    return anyChangedOrActive;
}

inline bool encodeTouchReport(
    TouchSlotState &st,
    uint32_t count,
    const int32_t *xs,
    const int32_t *ys,
    const int32_t *ids,
    const int32_t *strengths,
    uint16_t scanTime100us,
    uint8_t out[kTouchReportLen]
) {
    return encodeTouchReportEx(st, count, xs, ys, ids, strengths, nullptr, nullptr, 0u, scanTime100us, out);
}

// Emit an explicit iPadOS-style touch-cancellation frame (TipSwitch=0, InRange=0, Confidence=0)
// for all currently active slots so macOS WindowServer / AppKit delivers touchesCancelled rather
// than a spurious click when an edge/multi-finger system gesture or palm classifier claims the touch.
inline bool encodeTouchCancelReport(
    TouchSlotState &st,
    uint16_t scanTime100us,
    uint8_t out[kTouchReportLen]
) {
    bool hadActive = false;
    memset(out, 0, kTouchReportLen);
    out[0] = kTouchReportId;
    for (uint32_t s = 0; s < kMaxContacts; ++s) {
        uint8_t *slot = out + 1u + s * kTouchSlotBytes;
        if (st.active[s]) {
            hadActive = true;
            st.active[s] = false;
        }
        // Confidence=0 + TipSwitch=0 signals explicit cancellation to IOHIDEventDriver/BackBoard
        slot[0] = 0u;
        slot[1] = static_cast<uint8_t>(s);
        slot[2] = static_cast<uint8_t>(st.lastX[s] & 0xffu);
        slot[3] = static_cast<uint8_t>((st.lastX[s] >> 8) & 0xffu);
        slot[4] = static_cast<uint8_t>(st.lastY[s] & 0xffu);
        slot[5] = static_cast<uint8_t>((st.lastY[s] >> 8) & 0xffu);
        slot[6] = 0u;
        slot[7] = 0u;
    }
    const uint32_t tail = 1u + kMaxContacts * kTouchSlotBytes;
    out[tail + 0u] = static_cast<uint8_t>(scanTime100us & 0xffu);
    out[tail + 1u] = static_cast<uint8_t>((scanTime100us >> 8) & 0xffu);
    out[tail + 2u] = 0u;
    return hadActive;
}

// -----------------------------------------------------------------------------
// Stage 1 (P0): Fixed-Point (Q8) 1-Euro Speed-Adaptive Touch Filter
// Eliminates stationary micro-jitter (alpha ~0.35 when slow) while dropping to
// near-zero lag (alpha -> 0.96..1.00) on brisk swipes & flicks. Zero FP regs.
// -----------------------------------------------------------------------------
struct TouchOneEuroSlot {
    bool    active;
    int32_t xQ8;
    int32_t yQ8;
    int32_t vxQ8;
    int32_t vyQ8;
};

inline void resetOneEuroSlot(TouchOneEuroSlot &slot) {
    slot.active = false;
    slot.xQ8 = 0;
    slot.yQ8 = 0;
    slot.vxQ8 = 0;
    slot.vyQ8 = 0;
}

// strengthLevel: 0=raw bypass, 1=light, 2=default balanced (iPadOS feel), 3..6=stronger smoothing
inline void filterOneEuroStep(
    TouchOneEuroSlot &slot,
    int32_t rawX,
    int32_t rawY,
    uint32_t strengthLevel,
    int32_t &outX,
    int32_t &outY
) {
    if (!slot.active || strengthLevel == 0u) {
        slot.active = true;
        slot.xQ8 = rawX * 256;
        slot.yQ8 = rawY * 256;
        slot.vxQ8 = 0;
        slot.vyQ8 = 0;
        outX = rawX;
        outY = rawY;
        return;
    }

    const int32_t rxQ8 = rawX * 256;
    const int32_t ryQ8 = rawY * 256;
    const int32_t dxQ8 = rxQ8 - slot.xQ8;
    const int32_t dyQ8 = ryQ8 - slot.yQ8;

    // Low-pass derivative estimate (alpha_d = 0.25: prevents single-frame noise spikes from boosting alpha)
    slot.vxQ8 = (slot.vxQ8 * 3 + dxQ8) / 4;
    slot.vyQ8 = (slot.vyQ8 * 3 + dyQ8) / 4;

    const int32_t avx = slot.vxQ8 < 0 ? -slot.vxQ8 : slot.vxQ8;
    const int32_t avy = slot.vyQ8 < 0 ? -slot.vyQ8 : slot.vyQ8;
    const int32_t speedPx = (avx + avy) / 256; // Manhattan px/frame (~8.33 ms)

    // Base alpha at rest (out of 256): strength=2 -> 72 (~0.28), strength=1 -> 104 (~0.41)
    int32_t minAlpha = 136 - static_cast<int32_t>(strengthLevel) * 32;
    if (minAlpha < 36) minAlpha = 36;
    if (minAlpha > 224) minAlpha = 224;

    // Speed ramp: by speed >= 13 px/frame (~1560 px/s), alpha reaches 252/256 (~0.984 -> zero drag lag)
    int32_t alpha = minAlpha + speedPx * 14;
    if (alpha > 252) alpha = 252;

    slot.xQ8 += (dxQ8 * alpha) / 256;
    slot.yQ8 += (dyQ8 * alpha) / 256;

    outX = (slot.xQ8 + 128) / 256;
    outY = (slot.yQ8 + 128) / 256;
    if (outX < 0) outX = 0; else if (outX > kPanelMaxX) outX = kPanelMaxX;
    if (outY < 0) outY = 0; else if (outY > kPanelMaxY) outY = kPanelMaxY;
}

// -----------------------------------------------------------------------------
// Stage 1/2: 32x48 Capacitive Matrix Palm Rejection Classifier
// Inspects the 9x9 taxel neighborhood around a local peak (br, bc) on the BOE XN254
// mutual-capacitance matrix (~3.8 mm pitch). Normal fingertip covers 4..16 taxels
// (2x2 to 4x4); resting palm/heel covers >=26 taxels or >=7x7 span or saturates >=110 taxels.
// -----------------------------------------------------------------------------
struct BlobMetrics {
    uint16_t areaTaxels;
    uint8_t  spanR;
    uint8_t  spanC;
    bool     isPalm;
};

inline BlobMetrics classifyTouchBlob(
    const int32_t *delta,
    uint32_t rows,
    uint32_t cols,
    int32_t br,
    int32_t bc,
    int32_t activeThresh,
    uint32_t totalFrameHotTaxels
) {
    BlobMetrics m = {};
    if (!delta || rows == 0u || cols == 0u) return m;
    int32_t minR = br, maxR = br, minC = bc, maxC = bc;
    uint16_t area = 0u;
    for (int32_t dr = -4; dr <= 4; ++dr) {
        const int32_t rr = br + dr;
        if (rr < 0 || rr >= static_cast<int32_t>(rows)) continue;
        for (int32_t dc = -4; dc <= 4; ++dc) {
            const int32_t cc = bc + dc;
            if (cc < 0 || cc >= static_cast<int32_t>(cols)) continue;
            const int32_t v = delta[static_cast<uint32_t>(rr) * cols + static_cast<uint32_t>(cc)];
            if (v >= activeThresh) {
                ++area;
                if (rr < minR) minR = rr;
                if (rr > maxR) maxR = rr;
                if (cc < minC) minC = cc;
                if (cc > maxC) maxC = cc;
            }
        }
    }
    m.areaTaxels = area;
    m.spanR = static_cast<uint8_t>((maxR - minR) + 1);
    m.spanC = static_cast<uint8_t>((maxC - minC) + 1);
    m.isPalm = (area >= 26u) || (m.spanR >= 7u && m.spanC >= 7u) || (totalFrameHotTaxels >= 110u);
    return m;
}

// -----------------------------------------------------------------------------
// Zero-stack rolling performance percentile ring (128 samples, uint32_t us)
// -----------------------------------------------------------------------------
struct TouchPerfRing {
    static constexpr uint32_t kCap = 128u;
    uint32_t samples[kCap];
    uint32_t head;
    uint32_t count;
};

inline void initTouchPerfRing(TouchPerfRing &r) {
    memset(&r, 0, sizeof(r));
}

inline void recordTouchPerfSample(TouchPerfRing &r, uint32_t valUs) {
    r.samples[r.head & (TouchPerfRing::kCap - 1u)] = valUs;
    r.head++;
    if (r.count < TouchPerfRing::kCap) r.count++;
}

// Computes P50/P95/P99 into a caller-supplied scratch buffer (avoids >512B kernel stack frames!).
inline void computeTouchPerfPercentiles(
    const TouchPerfRing &r,
    uint32_t scratch[TouchPerfRing::kCap],
    uint32_t &p50,
    uint32_t &p95,
    uint32_t &p99
) {
    const uint32_t n = r.count < TouchPerfRing::kCap ? r.count : TouchPerfRing::kCap;
    if (n == 0u) { p50 = p95 = p99 = 0u; return; }
    for (uint32_t i = 0; i < n; ++i) scratch[i] = r.samples[i];
    // Insertion sort (n <= 128, fast and zero recursion)
    for (uint32_t i = 1u; i < n; ++i) {
        uint32_t key = scratch[i];
        uint32_t j = i;
        while (j > 0u && scratch[j - 1u] > key) {
            scratch[j] = scratch[j - 1u];
            --j;
        }
        scratch[j] = key;
    }
    p50 = scratch[(n - 1u) * 50u / 100u];
    p95 = scratch[(n - 1u) * 95u / 100u];
    p99 = scratch[(n - 1u) * 99u / 100u];
}

// -----------------------------------------------------------------------------
// Goodix GT9966 HBP Frame Header Validation, IC/WDT Reset Classification, and
// SPI DFS Clock Plan (clean-room integer-only helpers shared with Gate C tests)
// -----------------------------------------------------------------------------
inline bool goodixChecksum16LeValid(const uint8_t *buf, size_t len) {
    if (!buf || len < 2u) return false;
    uint32_t sum = 0u;
    for (size_t i = 0u; i + 2u < len; ++i) {
        sum += buf[i];
    }
    const uint16_t expected = static_cast<uint16_t>(
        static_cast<uint16_t>(buf[len - 2u]) |
        static_cast<uint16_t>(static_cast<uint16_t>(buf[len - 1u]) << 8u));
    return static_cast<uint16_t>(sum & 0xffffu) == expected;
}

enum GoodixHbpProto : uint8_t {
    kHbpProtoAuto     = 0u,
    kHbpProtoLegacy14 = 1u, // 14-byte header: len@[6..7], flags@9 (0x10 uplink, 0x80 reset), csum@[12..13]
    kHbpProtoNew16    = 2u, // 16-byte header: len@[3..4], flags@7 (0x01 reset), csum@[14..15]
};

enum GoodixHbpHdrStatus : uint8_t {
    kHbpHdrOk          = 0u,
    kHbpHdrNotReady    = 1u, // hdr[0] != 0x80 (no new frame ready)
    kHbpHdrBadChecksum = 2u, // sync 0x80 present, but 16-bit LE checksum mismatch
    kHbpHdrBadLength   = 3u, // non-reset frame length outside [16, maxFrameLen]
};

struct GoodixHbpHeader {
    GoodixHbpHdrStatus status;
    GoodixHbpProto     proto;
    uint8_t            frameType;
    uint8_t            flags;
    uint16_t           frameLen;
    uint16_t           seqTag;
    uint32_t           frameTag;  // tells one frame from the next: seqTag, a mere sum of the bytes, can be the same for two of them
    bool               hasUplink;
    bool               hasReset;
};

// 14-byte header: the frame's number @[4..5] above the sum @[12..13].
inline uint32_t legacyFrameTag(const uint8_t *hdr) {
    return static_cast<uint32_t>(hdr[12]) | static_cast<uint32_t>(hdr[13]) << 8u |
           static_cast<uint32_t>(hdr[4]) << 16u | static_cast<uint32_t>(hdr[5]) << 24u;
}

// The controller shows a frame until it is acknowledged, then the next. The one we had already is gone after a moment; if it still stands
// kFrameStuckMs later, the controller did not get our answer and waits for it.
enum GoodixFrameAge : uint8_t { kFrameNew = 0u, kFrameSeen = 1u, kFrameStuck = 2u };
static constexpr uint32_t kFrameStuckMs = 20u;
inline GoodixFrameAge judgeFrame(uint32_t tag, uint32_t lastTag, uint64_t msSinceAck) {
    if (tag != lastTag) return kFrameNew;
    return msSinceAck >= kFrameStuckMs ? kFrameStuck : kFrameSeen;
}

// Parse and validate a 16-byte Goodix GT9966 HBP header against one concrete protocol candidate.
inline GoodixHbpHeader parseGoodixHbpHeaderAs(
    const uint8_t *hdr,
    GoodixHbpProto cand,
    uint16_t maxFrameLen
) {
    GoodixHbpHeader out = {};
    out.proto = cand;
    if (!hdr || hdr[0] != 0x80u) {
        out.status = kHbpHdrNotReady;
        return out;
    }

    if (cand == kHbpProtoLegacy14) {
        if (!goodixChecksum16LeValid(hdr, 14u)) {
            out.status = kHbpHdrBadChecksum;
            return out;
        }
        out.frameType = hdr[1];
        out.frameLen  = static_cast<uint16_t>(
            static_cast<uint16_t>(hdr[6]) |
            static_cast<uint16_t>(static_cast<uint16_t>(hdr[7]) << 8u));
        out.flags     = hdr[9];
        out.hasUplink = (hdr[9] & 0x10u) != 0u;
        out.hasReset  = (hdr[9] & 0x80u) != 0u;
        out.seqTag    = static_cast<uint16_t>(
            static_cast<uint16_t>(hdr[12]) |
            static_cast<uint16_t>(static_cast<uint16_t>(hdr[13]) << 8u));
        out.frameTag  = legacyFrameTag(hdr);
    } else if (cand == kHbpProtoNew16) {
        if (!goodixChecksum16LeValid(hdr, 16u)) {
            out.status = kHbpHdrBadChecksum;
            return out;
        }
        out.frameType = hdr[1];
        out.frameLen  = static_cast<uint16_t>(
            static_cast<uint16_t>(hdr[3]) |
            static_cast<uint16_t>(static_cast<uint16_t>(hdr[4]) << 8u));
        out.flags     = hdr[7];
        out.hasUplink = false;
        out.hasReset  = (hdr[7] & 0x01u) != 0u;
        out.seqTag    = static_cast<uint16_t>(
            static_cast<uint16_t>(hdr[14]) |
            static_cast<uint16_t>(static_cast<uint16_t>(hdr[15]) << 8u));
        out.frameTag  = out.seqTag; // where this header has the frame's number is not known
    } else {
        out.status = kHbpHdrBadChecksum;
        return out;
    }

    if (!out.hasReset && (out.frameLen < 16u || (maxFrameLen > 0u && out.frameLen > maxFrameLen))) {
        out.status = kHbpHdrBadLength;
        return out;
    }
    out.status = kHbpHdrOk;
    return out;
}

// Parse and checksum-verify a 16-byte Goodix GT9966 HBP frame header.
// Auto-locks `lockedProto` on the first fully valid header (14B legacy first, then 16B new),
// only after both checksum and frameLen validation succeed so a corrupted first frame or a
// 14B checksum collision on a 16B header cannot lock onto the wrong protocol.
// Reset-flag headers are allowed through even when frameLen == 0 so IC reset status
// at touch_data/ges_addr (0x10274) is always inspected and cleared.
inline GoodixHbpHeader parseGoodixHbpHeader(
    const uint8_t *hdr,
    GoodixHbpProto &lockedProto,
    uint16_t maxFrameLen
) {
    GoodixHbpHeader out = {};
    out.proto = lockedProto;
    if (!hdr || hdr[0] != 0x80u) {
        out.status = kHbpHdrNotReady;
        return out;
    }

    if (lockedProto == kHbpProtoAuto) {
        GoodixHbpHeader h14 = parseGoodixHbpHeaderAs(hdr, kHbpProtoLegacy14, maxFrameLen);
        if (h14.status == kHbpHdrOk) {
            lockedProto = kHbpProtoLegacy14;
            return h14;
        }
        GoodixHbpHeader h16 = parseGoodixHbpHeaderAs(hdr, kHbpProtoNew16, maxFrameLen);
        if (h16.status == kHbpHdrOk) {
            lockedProto = kHbpProtoNew16;
            return h16;
        }
        if (h14.status == kHbpHdrBadLength) {
            h14.proto = kHbpProtoAuto;
            return h14;
        }
        if (h16.status == kHbpHdrBadLength) {
            h16.proto = kHbpProtoAuto;
            return h16;
        }
        out.status = kHbpHdrBadChecksum;
        return out;
    }

    return parseGoodixHbpHeaderAs(hdr, lockedProto, maxFrameLen);
}

enum GoodixResetEvent : uint8_t {
    kGoodixResetNone     = 0u,
    kGoodixResetNormal   = 1u, // 0x01: normal status packet, no fault recovery needed
    kGoodixResetError    = 2u, // 0x04: IC/firmware error reset
    kGoodixResetWatchdog = 3u, // 0x08: IC watchdog reset
    kGoodixResetOther    = 4u, // non-0x01 abnormal reset reason
};

struct GoodixResetInfo {
    GoodixResetEvent kind;
    uint8_t          rawCode;
    bool             needsRecovery;
};

// Classify the 8-byte status packet read from GT9966 touch_data/ges_addr (0x10274)
// when an HBP header raises its reset flag.
inline GoodixResetInfo classifyGoodixResetEvent(const uint8_t *statusBuf) {
    GoodixResetInfo info = {};
    if (!statusBuf) return info;
    info.rawCode = statusBuf[3];
    if (statusBuf[0] != 0x40u || statusBuf[2] != 0x06u) {
        info.kind = kGoodixResetNone;
        info.needsRecovery = false;
        return info;
    }
    if (info.rawCode == 0x01u) {
        info.kind = kGoodixResetNormal;
        info.needsRecovery = false;
    } else if (info.rawCode == 0x04u) {
        info.kind = kGoodixResetError;
        info.needsRecovery = true;
    } else if (info.rawCode == 0x08u) {
        info.kind = kGoodixResetWatchdog;
        info.needsRecovery = true;
    } else {
        info.kind = kGoodixResetOther;
        info.needsRecovery = true;
    }
    return info;
}

constexpr uint32_t kGoodixSpiMinSafeHz    = 4800000u;
constexpr uint32_t kGoodixSpiDfs0FastHz   = 9600000u;
constexpr uint32_t kGoodixSpiDefaultMaxHz = 10000000u; // Conservative default cap (10 MHz)
constexpr uint32_t kGoodixSpiHbpMaxHz     = 19000000u; // Stock OPD2515 HBP DTS max (19 MHz, opt-in)

struct GoodixSpiCandidate {
    uint32_t targetHz;
    uint32_t sclkHz;
    uint32_t actualHz;
    uint32_t dfsIdx;
};

inline bool findBestGoodixSpiDfs(
    const uint64_t *dfsHz,
    uint32_t capHz,
    uint32_t minActualHz,
    GoodixSpiCandidate &out
) {
    if (!dfsHz || capHz <= minActualHz) return false;
    uint32_t bestDfs = 0u;
    uint32_t bestSclk = 0u;
    uint32_t bestActual = minActualHz;
    for (uint32_t i = 1u; i < 8u; ++i) {
        const uint64_t hz = dfsHz[i];
        if (hz < 10000000ULL || hz > 200000000ULL) continue;
        const uint32_t sclk = static_cast<uint32_t>(hz);
        uint32_t div = (sclk + capHz - 1u) / capHz;
        if (div == 0u) div = 1u;
        const uint32_t actual = sclk / div;
        if (actual <= capHz && actual > bestActual) {
            bestActual = actual;
            bestSclk = sclk;
            bestDfs = i;
        }
    }
    if (bestDfs == 0u) return false;
    out.targetHz = capHz;
    out.sclkHz   = bestSclk;
    out.actualHz = bestActual;
    out.dfsIdx   = bestDfs;
    return true;
}

// Build a descending-speed SPI clock upgrade plan capped at maxSpeedHz (clamped to
// [4.8 MHz, 19.0 MHz]), ending with 9.6 MHz and 4.8 MHz DFS[0] fallbacks.
inline uint32_t buildGoodixSpiPlan(
    const uint64_t *dfsHz,
    uint32_t maxSpeedHz,
    GoodixSpiCandidate out[4]
) {
    if (maxSpeedHz > kGoodixSpiHbpMaxHz) maxSpeedHz = kGoodixSpiHbpMaxHz;
    if (maxSpeedHz < kGoodixSpiMinSafeHz) maxSpeedHz = kGoodixSpiMinSafeHz;

    uint32_t n = 0u;
    GoodixSpiCandidate top = {};
    bool hasTop = false;
    if (maxSpeedHz > kGoodixSpiDfs0FastHz) {
        hasTop = findBestGoodixSpiDfs(dfsHz, maxSpeedHz, kGoodixSpiDfs0FastHz, top);
        if (hasTop) {
            out[n++] = top;
        }
    }
    // In opt-in >10 MHz mode, add an intermediate <=10 MHz DFS step before 9.6 MHz.
    if (maxSpeedHz > kGoodixSpiDefaultMaxHz) {
        GoodixSpiCandidate mid = {};
        if (findBestGoodixSpiDfs(dfsHz, kGoodixSpiDefaultMaxHz, kGoodixSpiDfs0FastHz, mid)) {
            if (!hasTop || mid.actualHz < top.actualHz) {
                out[n++] = mid;
            }
        }
    }
    if (maxSpeedHz >= kGoodixSpiDfs0FastHz && n < 4u) {
        out[n++] = { kGoodixSpiDfs0FastHz, 19200000u, kGoodixSpiDfs0FastHz, 0u };
    }
    if (n < 4u) {
        out[n++] = { kGoodixSpiMinSafeHz, 19200000u, kGoodixSpiMinSafeHz, 0u };
    }
    return n;
}

} // namespace opd2515_touch
