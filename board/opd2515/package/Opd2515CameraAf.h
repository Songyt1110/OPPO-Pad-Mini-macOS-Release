// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): focus motor of the rear camera. No kernel dependency: the driver and
// tests/camera_af_host_test.cpp compile the same code.
//
// All numbers are from stock OPD2515_16.0.8.310(CN01): com.qti.sensormodule.ivymain.bin (file offsets below) and
// camera.qcom.core.so (CamX, virtual addresses). The files do not name the motor chip; address, registers and init have
// the shape of a DW9800W, so the names of the bits are from the public map of that family (Linux dw9719.c).
#ifndef OPD2515_CAMERA_AF_H
#define OPD2515_CAMERA_AF_H

#include <stdbool.h>
#include <stdint.h>

namespace opd2515_cam_af {

// ---- Motor: 8-bit registers, on the rear sensor's I2C bus, supplied by L8B (1.8 V) and L14B (2.8 V) ----
constexpr uint8_t  kMotorAddr7       = 0x0cu;  // 0x6bd6: 0x18 as 8-bit address
constexpr uint8_t  kMotorRegControl  = 0x02u;  // bit 0 power-down, bit 1 ringing control
constexpr uint8_t  kMotorRegDac      = 0x03u;  // 0xbea4: 16-bit data, high byte first, not shifted
constexpr uint8_t  kMotorRegStatus   = 0x05u;  // only printed: stock does not poll it for this module
constexpr uint32_t kMotorRegCount    = 8u;     // 0x00..0x07, what "cam af probe" reads
constexpr uint16_t kMotorDacMax      = 1023u;  // 0x6be8: 10 bits
constexpr uint32_t kMotorSettleMs    = 7u;     // 0xc014: 7000 us
constexpr uint32_t kMotorInitDelayUs = 100u;   // after each write of the init

struct MotorWrite { uint8_t reg; uint8_t val; };
constexpr MotorWrite kMotorInit[5] = {         // 0xbecc
    { 0x02u, 0x01u }, { 0x02u, 0x00u }, { 0x02u, 0x02u }, { 0x06u, 0x80u }, { 0x07u, 0x79u },
};
constexpr uint8_t kMotorPowerDown = 0x01u;     // register 0x02; the first write of the init

static inline void encodeDac(uint16_t dac, uint8_t out[2]) {
    out[0] = static_cast<uint8_t>(dac >> 8);
    out[1] = static_cast<uint8_t>(dac & 0xffu);
}

// ---- Range: a higher code moves the lens out, to near focus. At rest it is at the far end ----
struct AfRange {
    uint16_t lo;          // far end of the stock step table
    uint16_t hi;          // near end
    uint16_t inf;         // code for a far subject (5 m when calibrated)
    bool     calibrated;
};

// Without calibration: initialCode 40 (0x6c3e), 416 steps of 1 (0xbff8), so 40..455 (CamX 0xae07d8).
constexpr AfRange kDefaultRange = { 40u, 455u, 40u, false };

// ---- Calibration in the camera's EEPROM: 16-bit register address, high byte first (0x5ca8, 0x5d52) ----
constexpr uint8_t  kEepromAddr7    = 0x58u;
constexpr uint16_t kEepromAfOff    = 0x071fu;  // code at 100 mm, then code at 5 m (0x0721)
constexpr uint32_t kEepromAfBytes  = 4u;
constexpr int32_t  kMinCalSpan     = 64;       // ours: less than this between 5 m and 100 mm is not a calibration

// CamX CalibrateActuatorDriverData (0xae04f8): 22 % of the span beyond the far code, 24 % beyond the near code (0x5df2).
static inline bool rangeFromEeprom(const uint8_t raw[kEepromAfBytes], AfRange *out) {
    const int32_t macro = (static_cast<int32_t>(raw[0]) << 8) | raw[1];
    const int32_t inf   = (static_cast<int32_t>(raw[2]) << 8) | raw[3];
    if (macro > kMotorDacMax || inf == 0 || macro - inf < kMinCalSpan) return false;   // empty, or the wrong way round
    const int32_t span = macro - inf;
    int32_t lo = inf - (span * 22) / 100;
    int32_t hi = macro + (span * 24) / 100;
    if (lo < 0) lo = 0;
    if (hi > kMotorDacMax) hi = kMotorDacMax;
    out->lo = static_cast<uint16_t>(lo);
    out->hi = static_cast<uint16_t>(hi);
    out->inf = static_cast<uint16_t>(inf);
    out->calibrated = true;
    return true;
}

static inline bool dacInRange(const AfRange &r, uint32_t dac) { return dac >= r.lo && dac <= r.hi; }

// ---- Letting the lens down before the supply goes ----
// Stock only drops the supply for this module. This is CamX's ramp for modules without a rule of their own (0xade964):
// first to the far end, then a quarter of the code less each time, 4 steps of 10 ms.
constexpr uint32_t kParkSteps  = 4u;
constexpr uint32_t kParkStepMs = 10u;

static inline uint16_t nextParkDac(uint16_t cur, uint16_t lo) {
    if (cur > lo) return lo;
    return (cur < kParkSteps) ? 0u : static_cast<uint16_t>(cur - cur / kParkSteps);
}

// Decimal number of a console command: digits only, nothing after them, at most `max`.
static inline bool parseDac(const char *s, uint32_t max, uint32_t *out) {
    if (*s == '\0') return false;
    uint32_t v = 0u;
    for (; *s != '\0'; ++s) {
        if (*s < '0' || *s > '9') return false;
        v = v * 10u + static_cast<uint32_t>(*s - '0');
        if (v > max) return false;
    }
    *out = v;
    return true;
}

} // namespace opd2515_cam_af

#endif // OPD2515_CAMERA_AF_H
