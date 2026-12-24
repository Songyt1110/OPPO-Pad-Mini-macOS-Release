// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// Gate C real-source host test for board/opd2515/package/Opd2515Tfa9866Proto.h.
// Regression coverage for Issue #105: dual TFA9866 speakers MUST map to distinct
// play slots. The field is 0x21[11:8] (tdm_sink0_slot in OPPO's tfa986x_tfafieldnames.h); 0x22[3:0] is the slot the chip sends on.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../board/opd2515/package/Opd2515KbdProto.h"
#include "../board/opd2515/package/Opd2515OrientProto.h"
#include "../board/opd2515/package/Opd2515SpeakerTurn.h"
#include "../board/opd2515/package/Opd2515Tfa9866Proto.h"

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            std::exit(1);                                                        \
        }                                                                        \
    } while (0)

static void testDualTfa9866StereoSlotMapping() {
    using namespace opd2515_tfa9866;

    Tfa9866TdmConfig left{};
    Tfa9866TdmConfig right{};

    CHECK(tdmConfigForAddr(kLeftAddr, &left));
    CHECK(tdmConfigForAddr(kRightAddr, &right));

    // Expected values: play slot and send slot from the two devices of the stock ColorOS tfa98xx.cnt (0x101f / 0x0210 and 0x011f / 0x0211, of
    // which the bus format and the sending do not apply here).
    CHECK(left.i2cAddr == 0x34u);
    CHECK(left.rxSlot == 0u);
    CHECK(left.reg20 == 0x0021u);
    CHECK(left.reg21 == 0x0007u);
    CHECK(left.reg22 == 0x0210u);
    CHECK(playSlotFromReg21(left.reg21) == playSlotFromReg21(0x101fu));

    CHECK(right.i2cAddr == 0x35u);
    CHECK(right.rxSlot == 1u);
    CHECK(right.reg20 == 0x0021u);
    CHECK(right.reg21 == 0x0107u);
    CHECK(right.reg22 == 0x0211u);
    CHECK(playSlotFromReg21(right.reg21) == playSlotFromReg21(0x011fu));

    // Every slot lies inside the frame: 32 clocks (15:12 = 0), two slots (7:6 = 0) of 16 bits (9:8 = 0).
    CHECK((left.reg20 & 0xf3c0u) == 0u && (left.reg20 & 1u) == 1u && left.reg20 == right.reg20);

    // Fail-before-Fix invariant: the two amplifiers must never play the same slot.
    CHECK(playSlotFromReg21(left.reg21) != playSlotFromReg21(right.reg21));
    CHECK(left.reg22 != right.reg22);
    CHECK((left.reg22 & 0xfff0u) == (right.reg22 & 0xfff0u));
}

static void testFailClosedOnInvalidInputs() {
    using namespace opd2515_tfa9866;

    Tfa9866TdmConfig cfg{};
    CHECK(!tdmConfigForAddr(kLeftAddr, nullptr));
    CHECK(!tdmConfigForAddr(0x00u, &cfg));
    CHECK(!tdmConfigForAddr(0x36u, &cfg));
    CHECK(!tdmConfigForAddr(0x42u, &cfg)); // WAS4783 shares I2C20 bus; must never match TFA9866
}

// Which side. Expected: the stock table (ColorOS 16.0.8.310, /odm/etc/resourcemanager.xml, smartpa_rotation_cmd_mapping: 0x01 for Android's
// rotations 0 and 90, 0x10 for 180 and 270), and the panel: in both landscapes an amplifier at the top edge must play the side it lies on.
static void testSpeakersFollowTheScreen() {
    using namespace opd2515_spk;
    const uint8_t stock[4] = {0x01u, 0x01u, 0x10u, 0x10u};
    for (int android = 0; android < 4; ++android) {
        const int32_t mac = opd2515_orient::mapDeviceOrientMilli(android * 1000, false, 1u);
        CHECK(mac >= 0 && mac <= 3);
        const uint32_t rot = static_cast<uint32_t>(mac);
        CHECK(changed(kFollow, rot) == (stock[android] == 0x10u));
        CHECK(changed(kFollowOther, rot) != changed(kFollow, rot));
        CHECK(!changed(kFixed, rot));
        if (rot == 1u || rot == 3u) {
            // The left half of what the user sees, on the panel: does it hold the top edge (y = 0)?
            const auto leftHalf = opd2515_kbd::logicalRectQ16ToSensorRect(0, 0, 32768, 65536, static_cast<int>(rot * 90u));
            const bool topIsLeft = leftHalf.y0 == 0;
            CHECK(changed(kFollow, rot) == !topIsLeft);
        }
    }
}

// The change itself, on a full-scale worst case and on a sine.
static void testTurnWithoutClick() {
    using namespace opd2515_spk;
    constexpr uint32_t kPeriod = 240u;
    int16_t f[kPeriod * 2u];
    Turn t{};
    reset(t, false);

    // Steady and not changed: not one bit moves.
    for (uint32_t i = 0; i < kPeriod * 2u; ++i) f[i] = static_cast<int16_t>(i * 97u);
    int16_t before[kPeriod * 2u];
    std::memcpy(before, f, sizeof(f));
    apply(f, kPeriod, t, false);
    CHECK(std::memcmp(before, f, sizeof(f)) == 0);

    // A tone on the left, silence on the right; the screen turns at once. A tone of f Hz moves at most A * 2 pi f / 48000 a sample.
    // 437 Hz: when the change may begin, after 300 ms, the tone is not passing through zero.
    const double amp = 30000.0, w = 2.0 * 3.14159265358979 * 437.0 / 48000.0;
    const int limit = static_cast<int>(amp * w + amp / 2048.0 + 2.0);
    int lastL = 0, lastR = 0, steps = 0;
    uint32_t firstMove = 0u, lastMove = 0u, n = 0u;
    for (uint32_t p = 0; p < 120u; ++p) {
        for (uint32_t i = 0; i < kPeriod; ++i) {
            f[2u * i] = static_cast<int16_t>(std::lrint(amp * std::sin(w * (n + i))));
            f[2u * i + 1u] = 0;
        }
        apply(f, kPeriod, t, true);
        for (uint32_t i = 0; i < kPeriod; ++i, ++n) {
            const int l = f[2u * i], r = f[2u * i + 1u], in = static_cast<int>(std::lrint(amp * std::sin(w * n)));
            if (std::abs(l - lastL) > limit || std::abs(r - lastR) > limit) ++steps;
            CHECK(std::abs(l + r - in) <= 1);               // nothing is lost on the way
            if (r != 0 && firstMove == 0u) firstMove = n;
            if (std::abs(in) > 1 && l != 0) lastMove = n;
            lastL = l;
            lastR = r;
        }
    }
    CHECK(steps == 0);
    CHECK(firstMove >= 48000u * 3u / 10u);                      // not before the rotation has stayed for 300 ms
    CHECK(firstMove <= 48000u * 4u / 10u);
    CHECK(lastMove > firstMove && lastMove - firstMove < 4800u);   // and done within a tenth of a second
    CHECK(t.side && t.turns == 1u && t.mix == kMixFrames);
    CHECK(lastL == 0);

    // Opposite full scale: no overflow, no step of more than the slope of the change.
    t = Turn{};
    reset(t, false);
    lastL = 32767;
    for (uint32_t p = 0; p < 120u; ++p) {
        for (uint32_t i = 0; i < kPeriod; ++i) { f[2u * i] = 32767; f[2u * i + 1u] = -32768; }
        apply(f, kPeriod, t, true);
        for (uint32_t i = 0; i < kPeriod; ++i) {
            CHECK(std::abs(f[2u * i] - lastL) <= 65535 / 2048 + 1);
            lastL = f[2u * i];
        }
    }
    CHECK(lastL == -32768 && f[1] == 32767);

    // The same sound on both sides does not change at all while it turns.
    t = Turn{};
    reset(t, false);
    for (uint32_t p = 0; p < 120u; ++p) {
        for (uint32_t i = 0; i < kPeriod * 2u; ++i) before[i] = static_cast<int16_t>(((i / 2u) * 251u + p * 7919u) & 0xffffu);
        std::memcpy(f, before, sizeof(f));
        apply(f, kPeriod, t, true);
        CHECK(std::memcmp(before, f, sizeof(f)) == 0);
    }
    CHECK(t.turns == 1u);

    // A tablet that is waved about: a new angle every 250 ms never changes the sides.
    t = Turn{};
    reset(t, false);
    for (uint32_t p = 0; p < 4000u; ++p) {
        std::memset(f, 0, sizeof(f));
        apply(f, kPeriod, t, ((p / 50u) & 1u) != 0u);
        CHECK(!t.side && t.mix == 0u);
    }
    CHECK(t.turns == 0u);

    // A stream that starts turned is turned from its first sample.
    t = Turn{};
    reset(t, true);
    f[0] = 1000;
    f[1] = -2000;
    apply(f, 1u, t, true);
    CHECK(f[0] == -2000 && f[1] == 1000 && t.turns == 0u);
}

int main() {
    testSpeakersFollowTheScreen();
    testTurnWithoutClick();
    testDualTfa9866StereoSlotMapping();
    testFailClosedOnInvalidInputs();
    std::printf("PASS: tfa9866_host_test (4/4 suites: play slot 0 on 0x34, 1 on 0x35, fail-closed invalid addr, sides follow the screen, no click)\n");
    return 0;
}
