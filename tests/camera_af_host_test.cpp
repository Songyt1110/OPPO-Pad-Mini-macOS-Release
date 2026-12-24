// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of Opd2515CameraAf.h: focus motor of the rear camera.
// Expected values are from stock OPD2515_16.0.8.310(CN01), not from the header: file offsets are in
// com.qti.sensormodule.ivymain.bin, addresses in camera.qcom.core.so (CamX).
#include "../board/opd2515/package/Opd2515CameraAf.h"

#include <cstdio>
#include <cstring>

using namespace opd2515_cam_af;

static int gFail = 0;

#define EXPECT_EQ(a, b) do { \
    const long long _a = static_cast<long long>(a), _b = static_cast<long long>(b); \
    if (_a != _b) { \
        std::fprintf(stderr, "FAIL %s:%d: %s (%lld) != %s (%lld)\n", __FILE__, __LINE__, #a, _a, #b, _b); \
        ++gFail; \
    } \
} while (0)
#define EXPECT_TRUE(x) EXPECT_EQ(!!(x), true)

static void testMotorCommandsAreStock() {
    // 0x6bd6: slave address 0x18 with the write bit's place included
    EXPECT_EQ(kMotorAddr7 << 1, 0x18);
    // 0xbecc: five writes, 100 us after each
    static const uint8_t stock[5][2] = { {0x02, 0x01}, {0x02, 0x00}, {0x02, 0x02}, {0x06, 0x80}, {0x07, 0x79} };
    EXPECT_EQ(sizeof(kMotorInit) / sizeof(kMotorInit[0]), 5);
    for (int i = 0; i < 5; ++i) {
        EXPECT_EQ(kMotorInit[i].reg, stock[i][0]);
        EXPECT_EQ(kMotorInit[i].val, stock[i][1]);
    }
    EXPECT_EQ(kMotorInitDelayUs, 100);
    // 0xbea4: register 3, word data (high byte first on the wire), no shift. 450 = 0x1c2 is CameraHWConfiguration's
    // position at camera open.
    EXPECT_EQ(kMotorRegDac, 0x03);
    uint8_t b[2];
    encodeDac(450, b);
    EXPECT_EQ(b[0], 0x01);
    EXPECT_EQ(b[1], 0xc2);
    encodeDac(1023, b);
    EXPECT_EQ(b[0], 0x03);
    EXPECT_EQ(b[1], 0xff);
    // 0xc014: 7000 us
    EXPECT_EQ(kMotorSettleMs * 1000, 7000);
}

static void testRange() {
    // initialCode 40, macroStepBoundary 416, codePerStep 1: 40 + 415 = 455
    EXPECT_EQ(kDefaultRange.lo, 40);
    EXPECT_EQ(kDefaultRange.hi, 40 + 415);
    EXPECT_TRUE(dacInRange(kDefaultRange, 450));      // stock's own first position
    EXPECT_TRUE(!dacInRange(kDefaultRange, 39));
    EXPECT_TRUE(!dacInRange(kDefaultRange, 456));

    // CalibrateActuatorDriverData by hand: near 400 (0x190), far 150 (0x096), span 250:
    // far - 0.22 * 250 = 95, near + 0.24 * 250 = 460
    AfRange r = kDefaultRange;
    const uint8_t good[4] = { 0x01, 0x90, 0x00, 0x96 };
    EXPECT_TRUE(rangeFromEeprom(good, &r));
    EXPECT_EQ(r.lo, 95);
    EXPECT_EQ(r.hi, 460);
    EXPECT_EQ(r.inf, 150);
    EXPECT_TRUE(r.calibrated);

    // Kept inside the 10 bits: near 900, far 100, span 800: 100 - 176 -> 0, 900 + 192 -> 1023
    const uint8_t wide[4] = { 0x03, 0x84, 0x00, 0x64 };
    EXPECT_TRUE(rangeFromEeprom(wide, &r));
    EXPECT_EQ(r.lo, 0);
    EXPECT_EQ(r.hi, 1023);

    // Empty, erased, swapped or byte-swapped data changes nothing
    const uint8_t bad[5][4] = {
        { 0, 0, 0, 0 }, { 0xff, 0xff, 0xff, 0xff }, { 0x00, 0x96, 0x01, 0x90 }, { 0x90, 0x01, 0x96, 0x00 },
        { 0x01, 0x90, 0x00, 0x00 },
    };
    for (const auto &raw : bad) {
        AfRange k = kDefaultRange;
        EXPECT_TRUE(!rangeFromEeprom(raw, &k));
        EXPECT_EQ(k.lo, 40);
        EXPECT_EQ(k.hi, 455);
        EXPECT_TRUE(!k.calibrated);
    }
}

static void testPark() {
    // CamX ParkLens (0xade964) with its default of 4 steps, traced by hand from code 450 and far end 40
    static const uint16_t want[4] = { 40, 30, 23, 18 };
    uint16_t p = 450;
    for (uint16_t w : want) { p = nextParkDac(p, 40); EXPECT_EQ(p, w); }
    EXPECT_EQ(kParkSteps, 4);
    EXPECT_EQ(kParkStepMs, 10);
    EXPECT_EQ(nextParkDac(3, 40), 0);
    EXPECT_EQ(nextParkDac(0, 40), 0);
    for (uint32_t c = 0; c <= kMotorDacMax; ++c) EXPECT_TRUE(nextParkDac(static_cast<uint16_t>(c), 40) <= c);
}

static void testParse() {
    uint32_t v = 7;
    EXPECT_TRUE(parseDac("0", 1023, &v) && v == 0);
    EXPECT_TRUE(parseDac("1023", 1023, &v) && v == 1023);
    v = 7;
    static const char *const bad[] = { "", "1024", "-1", "12a", " 5", "4294967297", "99999999999999999999" };
    for (const char *s : bad) {
        EXPECT_TRUE(!parseDac(s, 1023, &v));
        EXPECT_EQ(v, 7);
    }
}

int main() {
    testMotorCommandsAreStock();
    testRange();
    testPark();
    testParse();
    if (gFail != 0) {
        std::fprintf(stderr, "camera_af_host_test: %d failure(s)\n", gFail);
        return 1;
    }
    std::printf("camera_af_host_test: ALL PASSED (motor commands, range, calibration, parking)\n");
    return 0;
}
