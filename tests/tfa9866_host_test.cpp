// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// Gate C real-source host test for board/opd2515/package/Opd2515Tfa9866Proto.h.
// Regression coverage for Issue #105: dual TFA9866 speakers MUST map to distinct
// I2S RX slots (0x34 -> Slot 0 / 0x0210 Left, 0x35 -> Slot 1 / 0x0211 Right).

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

    // Verified against stock ColorOS tfa98xx.cnt & live OPD2515 I2C20 read-back (Issue #105):
    // Left (0x34) reads I2S Slot 0 (0x0210); Right (0x35) reads I2S Slot 1 (0x0211).
    CHECK(left.i2cAddr == 0x34u);
    CHECK(left.rxSlot == 0u);
    CHECK(left.reg20 == 0x0f21u);
    CHECK(left.reg21 == 0x0107u);
    CHECK(left.reg22 == 0x0210u);
    CHECK(rxSlotFromReg22(left.reg22) == 0u);

    CHECK(right.i2cAddr == 0x35u);
    CHECK(right.rxSlot == 1u);
    CHECK(right.reg20 == 0x0f21u);
    CHECK(right.reg21 == 0x0107u);
    CHECK(right.reg22 == 0x0211u);
    CHECK(rxSlotFromReg22(right.reg22) == 1u);

    // Fail-before-Fix invariant: the two amplifiers must never share the same RX slot.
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
    std::printf("PASS: tfa9866_host_test (2/2 suites: stereo L/R I2S slot mapping 0x34->0x0210 / 0x35->0x0211, fail-closed invalid addr)\n");
    return 0;
}
