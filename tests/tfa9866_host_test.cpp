// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// Gate C real-source host test for board/opd2515/package/Opd2515Tfa9866Proto.h.
// Regression coverage for Issue #105: dual TFA9866 speakers MUST map to distinct
// play slots. The field is 0x21[11:8] (tdm_sink0_slot in OPPO's tfa986x_tfafieldnames.h); 0x22[3:0] is the slot the chip sends on.

#include <cstdio>
#include <cstdlib>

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

int main() {
    testDualTfa9866StereoSlotMapping();
    testFailClosedOnInvalidInputs();
    std::printf("PASS: tfa9866_host_test (2/2 suites: play slot 0 on 0x34, 1 on 0x35, fail-closed invalid addr)\n");
    return 0;
}
