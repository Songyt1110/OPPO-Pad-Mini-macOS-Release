// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// Zero-kernel-dependency TFA9866 dual-speaker I2S/TDM slot configuration shared by:
//   - board/opd2515/package/Opd2515Rproc.cpp (runTfaInit)
//   - tests/tfa9866_host_test.cpp (Gate C Mac host ASan+UBSan real-source test)
#pragma once

#include <stdint.h>

namespace opd2515_tfa9866 {

constexpr uint8_t  kLeftAddr      = 0x34u;
constexpr uint8_t  kRightAddr     = 0x35u;
constexpr uint16_t kChipRev9866   = 0x9866u;

constexpr uint8_t  kRegControl0   = 0x00u;
constexpr uint8_t  kRegRev        = 0x03u;
constexpr uint8_t  kRegStatus0    = 0x10u;
constexpr uint8_t  kRegTdm0       = 0x20u;
constexpr uint8_t  kRegTdm1       = 0x21u;
constexpr uint8_t  kRegTdm2       = 0x22u;
constexpr uint8_t  kRegIntClear   = 0x44u;

// Fields as OPPO's own header names them (tfa986x_tfafieldnames.h in the GPL source of this tablet, codecs/tfa98xx-v6):
//   0x20  15:12 bit clocks per frame (0 = 32)   11:10 sample size   9:8 slot length (0 = 16 bit, 3 = 32 bit)   7:6 slots (0 = 2)   0 enable
//   0x21  11:8  the slot the speaker PLAYS (tdm_sink0_slot)         4 the chip sends on the bus (off here)
//   0x22  3:0   the slot the chip SENDS current and voltage on (tdm_source0_slot); without the sending it does nothing
// Our bus has 32 clocks per frame: two slots of 16 bits. With slots of 32 bits the second one lies outside the frame.
constexpr uint16_t kTdm0Val32fs2s = 0x0021u;
constexpr uint16_t kTdm1Base      = 0x0007u;
constexpr unsigned kTdm1PlayShift = 8u;
constexpr uint16_t kTdm1PlayMask  = 0x0f00u;
constexpr uint16_t kTdm2Base      = 0x0210u;
constexpr uint16_t kTdm2SlotMask  = 0x000fu;

struct Tfa9866TdmConfig {
    uint8_t  i2cAddr;
    uint8_t  rxSlot;   // 0 = I2S Slot 0 (Left), 1 = I2S Slot 1 (Right)
    uint16_t reg20;
    uint16_t reg21;
    uint16_t reg22;
};

static inline uint8_t playSlotFromReg21(uint16_t reg21) {
    return static_cast<uint8_t>((reg21 & kTdm1PlayMask) >> kTdm1PlayShift);
}

// Resolve per-amplifier I2S/TDM registers for OPD2515's dual TFA9866 speakers.
// Stock ColorOS tfa98xx.cnt: 0x34 speaker plays slot 0, 0x35 speakerR plays slot 1. Heard on the tablet with its own microphone (Issue #105): a tone in
// one channel comes from exactly one amplifier. Fails closed for unknown addresses.
static inline bool tdmConfigForAddr(uint8_t i2cAddr, Tfa9866TdmConfig *out) {
    if (!out) {
        return false;
    }
    uint8_t slot = 0u;
    if (i2cAddr == kLeftAddr) {
        slot = 0u;
    } else if (i2cAddr == kRightAddr) {
        slot = 1u;
    } else {
        return false;
    }
    out->i2cAddr = i2cAddr;
    out->rxSlot  = slot;
    out->reg20   = kTdm0Val32fs2s;
    out->reg21   = static_cast<uint16_t>(kTdm1Base | (slot << kTdm1PlayShift));
    out->reg22   = static_cast<uint16_t>(kTdm2Base | (slot & kTdm2SlotMask));
    return true;
}

} // namespace opd2515_tfa9866
