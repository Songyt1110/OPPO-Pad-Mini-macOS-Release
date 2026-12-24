// SPDX-License-Identifier: BSD-2-Clause-Patent
// Zero-kernel-dependency protocol, register & safety-guard core for OPD2515 67W Fast Charging:
//   - SOCCP PMIC-GLINK (PMIC_RTR_SOCCP_APPS, owner=0x800a) OEM & PPS/PDO framing
//   - Dual SouthChip SC8547D (0x6A) 2:1 charge-pump constants, ADC LSB math, WDT & fault decoder
//   - WAS4783 (0x42) USB D+/D- analog switch state decoder
//   - SuperVOOC v5 (VOOCPHY) 10-bit frame encoder/decoder, cmd 0x0c 14-bit permutation,
//     42-bit svooc_batt_sys_curve framing, voltage/current encoding
//   - Dual-CP hysteresis & strict hardware safety guardrails
//
// Shared directly between Opd2515FastChg.cpp (kernel) and tests/fastchg_host_test.cpp (Gate C).
// Every constant & bitfield below is verified against capture/live.dts, oplus_chg_v2.ko, and
// oplus_typec_switch_i2c.ko (see docs/27-OPD2515-67W快充协议签收与实施方案.md).

#ifndef OPD2515_FASTCHG_PROTO_H
#define OPD2515_FASTCHG_PROTO_H

#include <stdbool.h>
#include <stdint.h>

namespace opd2515_fastchg {

// ============================================================================
// 1. Hardware Bus & GPIO Constants (capture/live.dts)
// ============================================================================
constexpr uint64_t kTlmmPhys          = 0x0f100000ULL;
constexpr uint64_t kTlmmStride        = 0x1000ULL;

// Master SC8547D (i2c@1988000 / i2c18)
constexpr uint32_t kGpioMasterSda     = 80u;
constexpr uint32_t kGpioMasterScl     = 81u;
constexpr uint32_t kGpioMasterIrq     = 61u; // 0x3d

// Slave SC8547D (i2c@a8c000 / i2c3)
constexpr uint32_t kGpioSlaveSda      = 44u;
constexpr uint32_t kGpioSlaveScl      = 45u;
constexpr uint32_t kGpioSlaveIrq      = 28u; // 0x1c

// WAS4783 Type-C D+/D- switch (i2c@1990000 / i2c20, shared with TFA9866@34/35)
constexpr uint32_t kGpioSwSda         = 52u;
constexpr uint32_t kGpioSwScl         = 53u;

constexpr uint8_t  kI2cAddrSc8547     = 0x6au;
constexpr uint8_t  kI2cAddrWas4783    = 0x42u;

// ============================================================================
// 2. SOCCP PMIC-GLINK Constants & Framing (owner=0x800a)
// ============================================================================
constexpr uint32_t kBattmgrOwner      = 0x800au;
constexpr uint32_t kMsgTypeReqResp    = 1u;
constexpr uint32_t kMsgTypeNotify     = 2u;

constexpr uint32_t kOpUsbGet          = 0x32u;
constexpr uint32_t kOpSoccpSet        = 0x300u;
constexpr uint32_t kOpSoccpGet        = 0x301u;
constexpr uint32_t kOpPpsReadBuf      = 0x10004u;
constexpr uint32_t kPpsBufMaxBytes    = 512u; // 0x200
constexpr uint32_t kPpsMaxPdos        = 7u;

// SOCCP OEM property IDs (oplus,soccp_support == 1)
constexpr uint32_t kPropIclOrSusp     = 5u;    // uA (0=input_suspend, -1=resume)
constexpr uint32_t kPropChgType       = 7u;
constexpr uint32_t kPropChgSubType    = 8u;
constexpr uint32_t kPropVbusCollapse  = 9u;
constexpr uint32_t kPropCcOrient      = 15u;
constexpr uint32_t kPropTypecMode     = 17u;
constexpr uint32_t kPropPpsStatus     = 28u;   // 0x1c (PPSDB)
constexpr uint32_t kPropPpsVoltMv     = 29u;   // 0x1d (mV)
constexpr uint32_t kPropPpsCurrMa     = 30u;   // 0x1e (mA)
constexpr uint32_t kPropCpWorkStart   = 34u;   // 0x22 (0/1)
constexpr uint32_t kPropPpsAuth       = 37u;   // 0x25
constexpr uint32_t kPropInputPresent  = 45u;   // 0x2d
constexpr uint32_t kPropAiclRerun     = 62u;   // 0x3e
constexpr uint32_t kPropFcc           = 66u;   // 0x42 (uA)
constexpr uint32_t kPropBattTempOem   = 67u;   // 0x43 (centi-C, oplus_sm8350_get_batt_temp)
constexpr uint32_t kPropOutputSusp    = 70u;   // 0x46 (0=pause, 1=resume)
constexpr uint32_t kPropFixedPdMv     = 71u;   // 0x47 (mV: 5000/9000/12000 only)
constexpr uint32_t kPropQcMv          = 72u;   // 0x48 (mV: 5000/9000/12000 only)
constexpr uint32_t kPropFvMv          = 104u;  // 0x68 (mV)
constexpr uint32_t kPropPdSvooc       = 121u;  // 0x79
constexpr uint32_t kPropPowerRole     = 126u;  // 0x7e

// Charger type mapping (oplus_chg_8350_get_charger_type)
static inline uint32_t mapChargerType(uint32_t prop7, uint32_t prop8, bool *needProp8 = nullptr) {
    uint32_t t = prop7;
    if (t == 9u) t = 2u;
    else if (t == 17u) t = 9u;
    const bool isPd = (t >= 6u && t <= 8u);
    if (needProp8) *needProp8 = !isPd;
    if (!isPd) {
        if (prop8 == 1u) t = 13u;
        else if (prop8 == 2u) t = 14u;
        else if (prop8 == 4u) t = 11u;
    }
    return t;
}

// Fail-closed guard: ONLY allow switching WAS4783 away from SoC USB (or >5V PD) when SOCCP
// explicitly returned prop7 (valid=true) AND the type is a confirmed non-host wall charger.
// Unknown/unfetched (0 or valid=false), SDP (1), and CDP (3) are strictly rejected!
static inline bool isUsbDataHostType(uint32_t chgType) {
    return chgType == 0u || chgType == 1u || chgType == 3u;
}

static inline bool isConfirmedWallCharger(bool prop7Valid, uint32_t chgType) {
    if (!prop7Valid) return false;
    return chgType == 2u || (chgType >= 4u && chgType <= 14u);
}

static inline bool isValidFixedPdMv(uint32_t mv) {
    return mv == 5000u || mv == 9000u || mv == 12000u;
}

static inline bool isPdChargerType(uint32_t chgType) {
    return chgType >= 6u && chgType <= 8u;
}

enum FastChgMode : uint8_t {
    kFcModeIdle    = 0,
    kFcModeSvooc   = 1,
    kFcModeFixedPd = 2,
    kFcModePps     = 3,
    kFcModeUfcs    = 4,
};

static inline void putLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

static inline uint32_t getLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline void buildSoccpPropGetPkt(uint8_t out[24], uint32_t prop) {
    putLe32(out + 0,  kBattmgrOwner);
    putLe32(out + 4,  kMsgTypeReqResp);
    putLe32(out + 8,  kOpSoccpGet);
    putLe32(out + 12, 0u); // battery_id
    putLe32(out + 16, prop);
    putLe32(out + 20, 0u);
}

static inline void buildSoccpPropSetPkt(uint8_t out[24], uint32_t prop, int32_t val) {
    putLe32(out + 0,  kBattmgrOwner);
    putLe32(out + 4,  kMsgTypeReqResp);
    putLe32(out + 8,  kOpSoccpSet);
    putLe32(out + 12, 0u); // battery_id
    putLe32(out + 16, prop);
    putLe32(out + 20, static_cast<uint32_t>(val));
}

// The answer to a setting names its property (battery_charger_resp_msg: oplus_hal_adsp.h:508, checked in oplus_hal_adsp.c:3095). The stock
// driver has one request under way at a time; here the battery driver's settings and the charging thread's cross. guardWaits: the battery
// driver has taken it for one of its own.
constexpr uint32_t kNoSetProp = 0xffffffffu;
static inline bool setAnswerFor(uint32_t waiting, uint32_t prop, bool guardWaits) {
    return waiting != kNoSetProp && (prop != 0u ? prop == waiting : !guardWaits);   // 0: a short answer, which names nothing
}

static inline void buildPpsReadBufReqPkt(uint8_t out[16]) {
    putLe32(out + 0,  kBattmgrOwner);
    putLe32(out + 4,  kMsgTypeReqResp);
    putLe32(out + 8,  kOpPpsReadBuf);
    putLe32(out + 12, kPpsBufMaxBytes); // 0x200
}

struct PdoInfo {
    uint32_t raw;
    uint8_t  type;   // 0=Fixed, 3=PPS APDO
    uint16_t minMv;
    uint16_t maxMv;
    uint16_t maxMa;
};

static inline PdoInfo decodePdo(uint32_t raw) {
    PdoInfo info = {};
    info.raw = raw;
    info.type = static_cast<uint8_t>((raw >> 30) & 0x3u);
    if (info.type == 0u) {
        const uint32_t mv = ((raw >> 10) & 0x3ffu) * 50u;
        const uint32_t ma = (raw & 0x3ffu) * 10u;
        info.minMv = static_cast<uint16_t>(mv);
        info.maxMv = static_cast<uint16_t>(mv);
        info.maxMa = static_cast<uint16_t>(ma);
    } else if (info.type == 3u) {
        info.minMv = static_cast<uint16_t>(((raw >> 8) & 0xffu) * 100u);
        info.maxMv = static_cast<uint16_t>(((raw >> 17) & 0xffu) * 100u);
        info.maxMa = static_cast<uint16_t>((raw & 0xffu) * 50u);
    }
    return info;
}

// Parse RX packet of opcode 0x10004 (up to 528 bytes):
//   +0x00..+0x08 hdr, +0x0c data[512] (u32 words: [0]=imax, [1]=vmax, [2..8]=PDOs), +0x20c size.
static inline bool parsePpsReadBufResp(const uint8_t *msg, uint32_t len,
                                       uint32_t outPdos[kPpsMaxPdos], uint32_t *outCount,
                                       uint32_t *outVmax, uint32_t *outImax) {
    if (!msg || len < 16u || len > 12u + kPpsBufMaxBytes + 4u) return false;
    if (getLe32(msg + 0) != kBattmgrOwner || getLe32(msg + 8) != kOpPpsReadBuf) return false;
    uint32_t dataBytes = len - 12u;
    if (len >= 12u + kPpsBufMaxBytes + 4u) {
        const uint32_t declared = getLe32(msg + 12u + kPpsBufMaxBytes);
        if (declared == 0u || declared > kPpsBufMaxBytes) return false;
        dataBytes = declared;
    } else if (dataBytes > kPpsBufMaxBytes) {
        dataBytes = kPpsBufMaxBytes;
    }
    const uint32_t words = dataBytes / 4u;
    if (outImax) *outImax = (words >= 1u) ? getLe32(msg + 12u) : 0u;
    if (outVmax) *outVmax = (words >= 2u) ? getLe32(msg + 16u) : 0u;
    uint32_t cnt = 0u;
    for (uint32_t i = 0u; i < kPpsMaxPdos; ++i) {
        uint32_t w = (words > 2u + i) ? getLe32(msg + 20u + i * 4u) : 0u;
        if (outPdos) outPdos[i] = w;
        if (w != 0u) cnt = i + 1u;
    }
    if (outCount) *outCount = cnt;
    return true;
}

// ============================================================================
// 3. WAS4783 USB D+/D- Switch Constants (oplus_typec_switch_i2c.ko)
// ============================================================================
constexpr uint8_t kWasRegDeviceId     = 0x00u;
constexpr uint8_t kWasRegSwEnable     = 0x04u;
constexpr uint8_t kWasRegSwSelect     = 0x05u;
constexpr uint8_t kWasRegSwStatus0    = 0x06u;

constexpr uint8_t kWasIdWas4783       = 0x31u;
constexpr uint8_t kWasSelUsb          = 0x18u; // DP1/DN1 -> AP USB 2.0
constexpr uint8_t kWasSelFastChg      = 0x80u; // DP2/DN2 -> SC8547D VOOCPHY/UFCS
constexpr uint8_t kWasEnDefault       = 0x98u;
constexpr uint8_t kWasEnOpen          = 0x80u;

enum WasRoute : uint8_t {
    kWasRouteOpen    = 0,
    kWasRouteUsb     = 1, // (status0 & 0x0f) == 0x05
    kWasRouteAudio   = 2, // (dn==2 || dp==2)
    kWasRouteFastChg = 3, // (status0 & 0x0f) == 0x0f
    kWasRouteMixed   = 4,
};

static inline WasRoute decodeWas4783Route(uint8_t status0) {
    const uint8_t dn = status0 & 0x03u;
    const uint8_t dp = (status0 >> 2) & 0x03u;
    if (dn == 2u || dp == 2u) return kWasRouteAudio;
    if (dn == 1u && dp == 1u) return kWasRouteUsb;
    if (dn == 3u && dp == 3u) return kWasRouteFastChg;
    if (dn == 0u && dp == 0u) return kWasRouteOpen;
    return kWasRouteMixed;
}

static inline const char *wasRouteStr(WasRoute r) {
    switch (r) {
    case kWasRouteOpen:    return "OPEN";
    case kWasRouteUsb:     return "USB(DP1/DN1)";
    case kWasRouteAudio:   return "AUDIO";
    case kWasRouteFastChg: return "FASTCHG(DP2/DN2)";
    default:               return "MIXED";
    }
}

// ============================================================================
// 4. SC8547D Charge Pump Constants, ADC, Watchdog & Faults (oplus_chg_v2.ko)
// ============================================================================
constexpr uint8_t kScRegVbatOvp       = 0x00u;
constexpr uint8_t kScRegVbatOvpAlm    = 0x01u;
constexpr uint8_t kScRegVacOvp        = 0x02u;
constexpr uint8_t kScRegVbusOvp       = 0x04u;
constexpr uint8_t kScRegIbusOcp       = 0x05u;
constexpr uint8_t kScRegConvStat      = 0x06u; // bit2=CP_SWITCHING_STAT, bit7=TSD, bit3=SS_TO, bit0=PIN_DIAG
constexpr uint8_t kScRegChgCtrl       = 0x07u; // bit7=CHG_EN, bit6=REG_RST; read resets WDT
constexpr uint8_t kScRegSsTimeout     = 0x08u; // bits[7:5]
constexpr uint8_t kScRegCtrl2Wdt      = 0x09u; // bit7=1:1 bypass (0=2:1), bit3=WDT_FLAG, bits[2:0]=WDT_TIME
constexpr uint8_t kScRegPmid2Out0     = 0x0cu;
constexpr uint8_t kScRegPmid2Out1     = 0x0du; // bit3=UVP, bit2=OVP
constexpr uint8_t kScRegIntStat       = 0x0eu;
constexpr uint8_t kScRegIntFlag       = 0x0fu; // bit7=VOUT_OVP,6=VBAT_OVP,5=IBAT_OCP,4=VBUS_OVP,3=IBUS_OCP
constexpr uint8_t kScRegIntMask       = 0x10u;
constexpr uint8_t kScRegAdcCtrl       = 0x11u; // bit7=ADC_EN, bit5=ADC_FREEZE
constexpr uint8_t kScRegAdcIbusHi     = 0x13u; // 0x13..0x1c: 10 bytes (5 × 12-bit BE)
constexpr uint8_t kScRegDpdmCtrl      = 0x21u;
constexpr uint8_t kScRegVoocCtrl0     = 0x22u;
constexpr uint8_t kScRegVoocCtrl      = 0x2bu; // 0x81 = VOOC_EN | HANDSHAKE_EN
constexpr uint8_t kScRegVoocTxHi      = 0x2cu;
constexpr uint8_t kScRegVoocTxLo      = 0x2du;
constexpr uint8_t kScRegVoocRxData    = 0x2eu;
constexpr uint8_t kScRegVoocFlag      = 0x2fu; // bit0=RX_START, bit1=RX_DONE, bit2=TX_DONE, bit3=TX_FAIL
constexpr uint8_t kScRegVoocIntMask   = 0x30u;
constexpr uint8_t kScRegVoocPreHi     = 0x31u;
constexpr uint8_t kScRegVoocPreLo     = 0x32u;
constexpr uint8_t kScRegVoocCfg       = 0x33u; // 0xd1
constexpr uint8_t kScRegVoocMisc      = 0x34u; // 0x60
constexpr uint8_t kScRegDeviceId      = 0x36u; // 0x49 = SC8547D, 0x4a = SC8547G
constexpr uint8_t kScRegOtgCtrl       = 0x3bu; // bit2 = always_otg_en
constexpr uint8_t kScRegAuxCtrl       = 0x3cu; // 0x60

constexpr uint8_t kScId8547D          = 0x49u;
constexpr uint8_t kScId8547G          = 0x4au;

// Stock DT protection encodings for OPD2515
constexpr uint8_t kScDtVbatOvp        = 0x36u; // 0x20 | (0x36 & 0x1f)
constexpr uint8_t kScDtVbusOvp        = 0x5au;
constexpr uint8_t kScDtIbusOcpMaster  = 0x2fu; // 0x20 | 0x0f
constexpr uint8_t kScDtIbusOcpSlave   = 0x2eu; // 0x20 | 0x0e

// Under-current protection of the master pump: it stops by itself when the current ends, so that the battery does not push it back into the
// cable. Off only while a session starts, on again above 600 mA with the longest start time, 81.92 s (oplus_ap_voocphy.c:1809-1811,
// oplus_chg_ufcs.c:4511 and 4528-4531; bits: oplus_hal_sc8547d.c:3287-3322).
constexpr uint32_t kUcpFromMa = 600u;
static inline bool ucpDue(bool on, uint32_t ibusMa) { return !on && ibusMa > kUcpFromMa; }
static inline uint8_t ucpReg05(uint8_t r05, bool on) { return static_cast<uint8_t>(on ? r05 & 0x7fu : r05 | 0x80u); }
static inline uint8_t ucpReg08(uint8_t r08, bool on) { return static_cast<uint8_t>((r08 & 0x1fu) | (on ? 0xe0u : 0u)); }

// Has the pump stopped by itself? Bit 2 of register 0x06: it switches. Three looks that say no; a look that failed says neither yes nor no. After
// five of those in a row, a second and more, it has stopped as well: its watchdog is fed by the same reads.
struct PumpLook { uint8_t still, unread; };
constexpr uint8_t kPumpStillLooks = 3u, kPumpUnreadLooks = 5u;
static inline bool pumpStopped(PumpLook &p, bool running, bool read, uint8_t r06) {
    if (!running) { p = {}; return false; }
    if (!read) return ++p.unread >= kPumpUnreadLooks;
    p.unread = 0u;
    p.still = ((r06 >> 2) & 1u) != 0u ? static_cast<uint8_t>(0u) : static_cast<uint8_t>(p.still + 1u);
    return p.still >= kPumpStillLooks;
}

// Fault bitmask synthesized from 4 bytes: reg 0x06, 0x09, 0x0d, 0x0f
enum ScFaultBit : uint32_t {
    kScFaultTsd          = 1u << 0,
    kScFaultSsTimeout    = 1u << 1,
    kScFaultPinDiag      = 1u << 2,
    kScFaultWdt          = 1u << 3,
    kScFaultPmidUvp      = 1u << 4,
    kScFaultPmidOvp      = 1u << 5,
    kScFaultVoutOvp      = 1u << 6,
    kScFaultVbatOvp      = 1u << 7,
    kScFaultIbatOcp      = 1u << 8,
    kScFaultVbusOvp      = 1u << 9,
    kScFaultIbusOcp      = 1u << 10,
};

static inline uint32_t decodeSc8547Faults(uint8_t r06, uint8_t r09, uint8_t r0d, uint8_t r0f) {
    uint32_t f = 0u;
    if (r06 & 0x80u) f |= kScFaultTsd;
    if (r06 & 0x08u) f |= kScFaultSsTimeout;
    if (r06 & 0x01u) f |= kScFaultPinDiag;
    if (r09 & 0x08u) f |= kScFaultWdt;
    if (r0d & 0x08u) f |= kScFaultPmidUvp;
    if (r0d & 0x04u) f |= kScFaultPmidOvp;
    if (r0f & 0x80u) f |= kScFaultVoutOvp;
    if (r0f & 0x40u) f |= kScFaultVbatOvp;
    if (r0f & 0x20u) f |= kScFaultIbatOcp;
    if (r0f & 0x10u) f |= kScFaultVbusOvp;
    if (r0f & 0x08u) f |= kScFaultIbusOcp;
    return f;
}

// Returns WDT code (0..5) for REG 0x09 bits[2:0], or -1 if > 30000 ms.
static inline int encodeSc8547Wdt(uint32_t ms) {
    if (ms == 0u) return 0;
    if (ms <= 200u) return 1;
    if (ms <= 500u) return 2;
    if (ms <= 1000u) return 3;
    if (ms <= 5000u) return 4;
    if (ms <= 30000u) return 5;
    return -1;
}

struct Sc8547Adc {
    uint32_t ibusMa;
    uint32_t vbusMv;
    uint32_t vacMv;
    uint32_t vsysMv;
    uint32_t vbatMv;
};

static inline uint16_t raw12Be(uint8_t hi, uint8_t lo) {
    return static_cast<uint16_t>(((static_cast<uint16_t>(hi) & 0x0fu) << 8) | lo);
}

static inline Sc8547Adc decodeSc8547Adc10(const uint8_t buf[10]) {
    Sc8547Adc a = {};
    a.ibusMa = (static_cast<uint32_t>(raw12Be(buf[0], buf[1])) * 1875u) / 1000u;
    a.vbusMv = (static_cast<uint32_t>(raw12Be(buf[2], buf[3])) * 375u) / 100u;
    a.vacMv  = static_cast<uint32_t>(raw12Be(buf[4], buf[5])) * 5u;
    a.vsysMv = (static_cast<uint32_t>(raw12Be(buf[6], buf[7])) * 125u) / 100u;
    a.vbatMv = (static_cast<uint32_t>(raw12Be(buf[8], buf[9])) * 125u) / 100u;
    return a;
}

static inline uint8_t sc8547ChgCtrlVal(uint8_t devId, bool isSlave, bool enable) {
    const bool isG = (devId == kScId8547G);
    uint8_t base = isSlave ? (isG ? 0x04u : 0x01u) : (isG ? 0x03u : 0x00u);
    return enable ? static_cast<uint8_t>(base | 0x80u) : base;
}

// ============================================================================
// 5. SuperVOOC v5 (VOOCPHY) Frame Codec (oplus_chg_v2.ko verified)
// ============================================================================
constexpr uint8_t kVoocFlagRxStart    = 0x01u;
constexpr uint8_t kVoocFlagRxDone     = 0x02u;
constexpr uint8_t kVoocFlagTxDone     = 0x04u;
constexpr uint8_t kVoocFlagTxFail     = 0x08u;

enum VoocProtoType : uint8_t {
    kVoocUnknown = 0xff,
    kVooc20      = 0,
    kVooc30      = 1,
    kVoocSvooc   = 2,
};

struct VoocRxFrame {
    VoocProtoType type;
    uint8_t       replyHead; // 3-bit: 0x1=SVOOC, 0x6=VOOC30, 0x5=VOOC20
    uint8_t       mesg;      // 4-bit adapter command
    bool          moveHead;
    bool          valid;
};

static inline VoocRxFrame decodeVoocRx(uint8_t rx) {
    VoocRxFrame f = {};
    f.type = kVoocUnknown;
    const uint8_t head = static_cast<uint8_t>(rx >> 5);
    const uint8_t mhead = static_cast<uint8_t>((rx >> 4) & 0x7u);
    if (head == 5u && mhead == 3u) {
        f.type = kVooc20; f.replyHead = 0x5u; f.moveHead = false; f.valid = true;
    } else if (head == 4u) {
        f.type = kVoocSvooc; f.replyHead = 0x1u; f.moveHead = false; f.valid = true;
    } else if (head == 3u) {
        f.type = kVooc30; f.replyHead = 0x6u; f.moveHead = false; f.valid = true;
    } else if (head == 5u) {
        f.type = kVooc20; f.replyHead = 0x5u; f.moveHead = false; f.valid = true;
    } else if (mhead == 4u) {
        f.type = kVoocSvooc; f.replyHead = 0x1u; f.moveHead = true; f.valid = true;
    } else if (mhead == 3u) {
        f.type = kVooc30; f.replyHead = 0x6u; f.moveHead = true; f.valid = true;
    } else if (mhead == 5u) {
        f.type = kVooc20; f.replyHead = 0x5u; f.moveHead = true; f.valid = true;
    }
    if (f.valid) {
        f.mesg = static_cast<uint8_t>((rx >> (f.moveHead ? 0u : 1u)) & 0x0fu);
    }
    return f;
}

static inline uint8_t rbitN(uint32_t v, unsigned bits) {
    uint32_t r = 0u;
    for (unsigned i = 0u; i < bits; ++i) {
        r = (r << 1) | ((v >> i) & 1u);
    }
    return static_cast<uint8_t>(r);
}

static inline uint16_t rbit10(uint16_t v) {
    uint16_t r = 0u;
    for (unsigned i = 0u; i < 10u; ++i) {
        r = static_cast<uint16_t>((r << 1) | ((v >> i) & 1u));
    }
    return r;
}

// Encodes (replyHead[2:0], payload[6:0]) into SC8547D reg[0x2c] (outHi) and reg[0x2d] (outLo).
// Verified bit-exact against oplus_voocphy_send_mesg_to_adapter (0x200b48..0x200b8c) + set_txbuff.
static inline void encodeVoocTx(uint8_t replyHead, uint8_t payload7, bool moveHead,
                                uint8_t *outReg2c, uint8_t *outReg2d) {
    const uint8_t txL = static_cast<uint8_t>((replyHead & 0x07u) | ((payload7 & 0x1fu) << 3));
    const uint8_t txH = static_cast<uint8_t>((payload7 >> 5) & 0x03u);
    const uint16_t w9 = static_cast<uint16_t>(static_cast<uint16_t>(rbitN(txL, 8u)) << 2);
    uint8_t newH = 0u, newL = 0u;
    if (moveHead) {
        newH = static_cast<uint8_t>((w9 >> 9) & 0xffu);
        newL = static_cast<uint8_t>(((w9 | static_cast<uint16_t>((txH & 1u) << 1)) >> 1) & 0xffu);
    } else {
        newH = static_cast<uint8_t>((w9 >> 8) & 0xffu);
        newL = static_cast<uint8_t>((w9 | rbitN(txH, 2u)) & 0xffu);
    }
    if (outReg2c) *outReg2c = newH;
    if (outReg2d) *outReg2d = newL;
}

// Exact 14-bit permutation for SuperVOOC cmd 0x0c (verified from ARM64 @ 0x1ff4a0..0x1ff544).
static inline void svoocEncodeIdent(uint8_t randL7, uint8_t randH7,
                                    uint8_t *outPayload1, uint8_t *outPayload2,
                                    uint16_t *outCodeIdLocal) {
    const uint8_t w2 = randL7 & 0x7fu;
    const uint8_t w3 = randH7 & 0x7fu;
    const uint8_t p1 = static_cast<uint8_t>(
        (((w2 >> 6) & 1u) << 0) |
        (((w2 >> 4) & 1u) << 1) |
        (((w3 >> 6) & 1u) << 2) |
        (((w2 >> 0) & 1u) << 3) |
        (((w3 >> 0) & 1u) << 4) |
        (((w3 >> 4) & 1u) << 5) |
        (((w2 >> 2) & 1u) << 6));
    const uint8_t p2 = static_cast<uint8_t>(
        (((w2 >> 3) & 1u) << 0) |
        (((w3 >> 5) & 1u) << 1) |
        (((w2 >> 5) & 1u) << 2) |
        (((w3 >> 1) & 1u) << 3) |
        (((w3 >> 2) & 1u) << 4) |
        (((w2 >> 1) & 1u) << 5) |
        (((w3 >> 3) & 1u) << 6));
    if (outPayload1) *outPayload1 = p1;
    if (outPayload2) *outPayload2 = p2;
    if (outCodeIdLocal) {
        *outCodeIdLocal = static_cast<uint16_t>((static_cast<uint16_t>(w3) << 9) |
                                                (static_cast<uint16_t>(w2) << 1));
    }
}

static inline bool svoocVerifyIdent(uint16_t codeIdFar, uint16_t codeIdLocal) {
    return (codeIdFar & 0xfefeu) == codeIdLocal;
}

static inline uint8_t svoocEncodeVbatPayload(int32_t vbatMv) {
    int32_t step = (vbatMv - 3404) / 10;
    if (step < 0) step = 0;
    if (step > 125) step = 125;
    return rbitN(static_cast<uint32_t>(step), 7u);
}

static inline uint8_t svoocEncodeCurrPayload(uint8_t currLevel100mA) {
    uint8_t clamped = (currLevel100mA > 61u) ? 61u : currLevel100mA; // OPD2515 max 6.1A (67W)
    return rbitN(clamped, 7u);
}

// OPD2515 svooc_batt_sys_curve (capture/live.dts:24427), 42 bits packed into 6 × 7-bit payloads
// indexed by (step - 1) for 0xf3 step 6..1 (LSB first: bit k = curve[(step-1)*7 + k]).
constexpr uint8_t kSvoocBattCurvePayload[6] = {
    0x5eu, // step 1: curve[0..6]   = 0,1,1,1,1,0,1 -> [2c]=0x02, [2d]=0x3d
    0x40u, // step 2: curve[7..13]  = 0,0,0,0,0,0,1 -> [2c]=0x02, [2d]=0x01
    0x2cu, // step 3: curve[14..20] = 0,0,1,1,0,1,0 -> [2c]=0x02, [2d]=0x1a
    0x3fu, // step 4: curve[21..27] = 1,1,1,1,1,1,0 -> [2c]=0x02, [2d]=0x7e
    0x50u, // step 5: curve[28..34] = 0,0,0,0,1,0,1 -> [2c]=0x02, [2d]=0x05
    0x3fu, // step 6: curve[35..41] = 1,1,1,1,1,1,0 -> [2c]=0x02, [2d]=0x7e
};

// SVOOC compensated vbat (mV) for cmd 0x01 (oplus_chg_v2.ko @ 0x200784, bidirect=0, parallel=0).
static inline int32_t svoocComputeCompVbatMv(uint32_t cpVbusMv, uint32_t cpVsysMv,
                                             int32_t gaugeVbatMv, uint32_t cpIchgMa) {
    const int32_t halfVbus = static_cast<int32_t>(cpVbusMv >> 1);
    const int32_t diff = static_cast<int32_t>(cpVsysMv) - gaugeVbatMv;
    return halfVbus - (diff / 4) - static_cast<int32_t>((cpIchgMa * 75u) / 1000u);
}

// ============================================================================
// 5b. SuperVOOC v5 Protocol State Machine (zero-kernel-dependency, bit-exact)
// ============================================================================
struct SvoocFsm {
    bool     firstFrameOk;
    uint8_t  firstFrameTries;
    bool     cmd04Seen;
    bool     idOk;
    bool     fastchgAllow;     // set when 0xf3 step 1 completes
    bool     fastchgAllowedTx; // set after cmd 0x04 replied allow
    bool     needPredata;
    uint8_t  askCmd;           // 0xff = idle, or 0xf1/0xf2/0xf3
    uint8_t  identStep;        // [0xa6]: 6 -> 5..1
    uint8_t  modelStep;        // [0x123]: 3 -> 2..1
    uint8_t  curveStep;        // [0x124]: 7 -> 6..1
    uint8_t  identNextPayload;
    uint16_t codeIdLocal;
    uint16_t codeIdFar;
    uint8_t  adapterModel;
    uint8_t  targetCurrLevel;  // 100 mA/unit (10..61)
    uint8_t  sentCurrLevel;
    uint8_t  currChangeReq;
    uint8_t  adjustState;      // 0=idle, 1=0x7f_sent, 2=cmd03_replied (matches oplus_chg_v2 chip+0x161)
    uint8_t  adjustFailCnt;    // retries exhausted / TX_FAIL count (chip+0x162, max 3)
    uint8_t  overCurrStreak;   // consecutive slow ticks where actual/sent > target
    uint8_t  lowTicks;         // slow ticks at clearly less than the level that is wanted, see kSvoocLowCurrTicks
    uint8_t  lastCmdHandled;   // previous adapter cmd (for TX_FAIL retry on cmd 0x03)
    bool     pumpsOn;          // told by the caller: the master pump runs
    bool     modelDone;        // the battery curve has been told
    bool     volAsked;         // the adapter has asked for the battery voltage at least once
    bool     levelLost;        // the first answer about the current level was not heard
    uint8_t  badData;          // frames in a row with a command that does not exist
    uint8_t  badHead;          // frames in a row with a head that does not exist
    uint8_t  replyHead;        // [0x163]: starts 0x1 (SVOOC), falls back 0x6 (VOOC30) -> 0x5 (VOOC20)
    uint8_t  headRetry;        // [0xa1]: starts 3; keeps replyHead across 3 head=5 frames before fallback
    bool     triedVooc30;      // [0x208]: 0 -> try VOOC30 next, 1 -> fall back to VOOC20
    VoocProtoType protoType;   // [0x238]: starts kVoocSvooc (2)
    uint32_t rxFrames;
};

struct SvoocStepOut {
    bool    sendTx;
    uint8_t reg2c;
    uint8_t reg2d;
    bool    writePredataSame; // cmd 0x01: mirror reg2c/2d into reg31/32
    bool    apAllowFastchg;   // suspend buck, predata=0x2002, master/slave hw_setting(2)
    bool    enableMasterCp;   // cmd 0x02 OK: set master CHG_EN=1
    bool    abortSession;     // fatal error / usb bad / 7 non-0xa8 frames
    bool    garbled;          // damaged on the wire: not answered
    uint8_t cmdHandled;
};

static inline void svoocFsmInit(SvoocFsm &s, uint8_t targetLevel100mA) {
    s = {};
    s.askCmd = 0xffu;
    // Matches oplus_voocphy_reset_variables (0x20729c..0x20735c):
    // Adapters begin by advertising VOOC 2.0 header 0xa8; phone replies with SVOOC
    // replyHead=0x1 for 3 frames to upgrade them before falling back to VOOC30/VOOC20.
    s.protoType = kVoocSvooc;
    s.replyHead = 0x1u;
    s.headRetry = 3u;
    s.triedVooc30 = false;
    s.targetCurrLevel = (targetLevel100mA < 10u) ? 10u
                      : (targetLevel100mA > 61u) ? 61u : targetLevel100mA;
}

constexpr uint8_t  kSvoocCurrChangeRetries = 5u;   // oplus_voocphy_set_fastchg_current @ 0x201e18
constexpr uint8_t  kSvoocMaxAdjustFails    = 3u;   // oplus_voocphy_svooc_commu_with_voocphy chip+0x162
constexpr uint32_t kSvoocOverCurrMarginMa  = 300u; // expect*100 + 300 mA watchdog @ 0x1ff7a8
// Seen once, 2026-12-24: 1.5 A for the whole session although no limit was in force; a new session gave 3.6 A. The cause is not known. The
// stock driver does nothing about that; here it is noted in the log, once.
constexpr uint8_t  kSvoocLowCurrTicks      = 60u;  // of 500 ms
// The stock driver lets one damaged frame pass, and only between two questions for the voltage while the pumps run (ADAPTER_CHECK_CMD_DATA_TIMES,
// ADAPTER_CHECK_VOOC_HEAD_TIMES).
constexpr uint8_t  kSvoocMaxGarbled        = 2u;
// Frames come every 44..48 ms. After this long without one the stock driver stops the pumps (VOOC_COMMU_EVENT_TIME).
constexpr uint32_t kSvoocSilenceMs         = 200u;

static inline void svoocFsmSetTargetCurr(SvoocFsm &s, uint8_t targetLevel100mA) {
    const uint8_t c = (targetLevel100mA < 10u) ? 10u
                    : (targetLevel100mA > 61u) ? 61u : targetLevel100mA;
    if (c != s.targetCurrLevel) {
        s.targetCurrLevel = c;
        s.adjustFailCnt = 0u;
        s.overCurrStreak = 0u;
        if (s.sentCurrLevel != 0u && s.sentCurrLevel != c) {
            s.currChangeReq = kSvoocCurrChangeRetries;
            s.adjustState = 0u;
        }
    }
}

// Called when the VOOC flags report TX_FAIL (0x08): the answer came after the adapter's time for it was over. Then the chip has sent its
// "predata", the battery voltage of the answer before, so nothing is lost. The stock driver (oplus_voocphy_interrupt_handler) only counts that,
// with two exceptions: before the battery curve is told the handshake starts again, and a new current level that was not heard is told again.
enum SvoocTxFail : uint8_t { kTxFailCounted = 0, kTxFailLevelAgain, kTxFailRestart };
static inline SvoocTxFail svoocFsmOnTxFail(SvoocFsm &s, uint8_t flag) {
    if (!s.modelDone && s.firstFrameOk && (flag == 0x0fu || ((flag == 0x08u || flag == 0x09u) && !s.volAsked))) return kTxFailRestart;
    if (s.lastCmdHandled == 0x03u && s.adjustState == 0u && !s.volAsked) s.levelLost = true;   // starts again, see cmd 0x01
    if (s.lastCmdHandled == 0x03u && s.adjustState == 2u) {
        s.adjustState = 0u;
        if (s.adjustFailCnt <= kSvoocMaxAdjustFails) {
            s.adjustFailCnt++;
            if (s.adjustFailCnt <= kSvoocMaxAdjustFails) {
                s.currChangeReq = kSvoocCurrChangeRetries;
                return kTxFailLevelAgain;
            }
        }
    }
    return kTxFailCounted;
}

// True once when far less current than wanted has been arriving for half a minute.
static inline bool svoocFsmLowCurrent(SvoocFsm &s, uint32_t totalIbusMa) {
    if (s.sentCurrLevel == 0u || s.targetCurrLevel < 15u || totalIbusMa >= static_cast<uint32_t>(s.targetCurrLevel) * 60u) {
        s.lowTicks = 0u;
        return false;
    }
    if (s.lowTicks > kSvoocLowCurrTicks) return false;
    return ++s.lowTicks == kSvoocLowCurrTicks;
}

// Closed-loop current-change watchdog (call on the slow tick while masterCpOn).
// Re-arms 0x7f if the adapter ignored previous retries or measured IBUS stays > target + 300 mA.
// Returns true when 0x7f was re-armed; sets *outStuck=true if retries are exhausted while
// trying to taper DOWN (caller should safely teardown to prevent overheating).
static inline bool svoocFsmPollCurrWatchdog(SvoocFsm &s, uint32_t totalIbusMa, bool *outStuck = nullptr) {
    if (outStuck) *outStuck = false;
    if (s.sentCurrLevel == 0u) return false;
    if (s.currChangeReq > 0u) {
        s.overCurrStreak = 0u;
        return false;
    }
    const bool levelMismatch = (s.sentCurrLevel != s.targetCurrLevel);
    const uint32_t maxAllowedMa = static_cast<uint32_t>(s.targetCurrLevel) * 100u + kSvoocOverCurrMarginMa;
    const bool overCurr = (totalIbusMa > maxAllowedMa);
    if (!levelMismatch && !overCurr) {
        s.overCurrStreak = 0u;
        if (s.adjustState == 1u) s.adjustState = 0u;
        return false;
    }
    if (s.overCurrStreak < 255u) s.overCurrStreak++;
    if (s.overCurrStreak < 3u) return false;
    s.overCurrStreak = 0u;
    if (s.adjustState == 1u || overCurr) {
        if (s.adjustFailCnt <= kSvoocMaxAdjustFails) s.adjustFailCnt++;
    }
    if (s.adjustFailCnt <= kSvoocMaxAdjustFails) {
        s.currChangeReq = kSvoocCurrChangeRetries;
        s.adjustState = 0u;
        return true;
    }
    if (outStuck && (s.sentCurrLevel > s.targetCurrLevel || overCurr)) {
        *outStuck = true;
    }
    return false;
}

// A damaged frame. It gets no answer: the chip then sends the voltage of the answer before by itself. An invented answer is worse than none,
// 0x00 for one would say "the battery is at 3.4 V", and the adapter, which knows its own voltage, concludes that the cable is bad.
static inline void svoocFsmGarbled(SvoocFsm &s, uint8_t &count, SvoocStepOut &out) {
    out.garbled = true;
    if (count < 255u) count++;
    if (!s.pumpsOn || s.lastCmdHandled != 0x01u || count >= kSvoocMaxGarbled || s.adjustState == 1u) out.abortSession = true;
}

static inline SvoocStepOut svoocFsmOnRx(SvoocFsm &s, uint8_t rx, uint16_t rand16,
                                        uint32_t cpVbusMv, uint32_t cpVsysMv,
                                        int32_t gaugeVbatMv, uint32_t cpIchgMa,
                                        bool hostAllowFastchg) {
    SvoocStepOut out = {};
    if (!s.firstFrameOk) {
        s.firstFrameTries++;
        if (rx != 0xa8u && rx != 0x54u && rx != 0x88u && rx != 0x44u) {
            if (s.firstFrameTries >= 7u) out.abortSession = true;
            return out;
        }
        s.firstFrameOk = true;
    }

    // Exact header/fallback state machine (oplus_voocphy_svooc_commu_with_voocphy @ 0x1feb34..0x1ff080)
    const uint8_t head = static_cast<uint8_t>(rx >> 5);
    uint8_t mhead = static_cast<uint8_t>((rx >> 4) & 0x7u);
    if (head == 5u && mhead == 3u) mhead = 0u;
    bool moveHead = false;
    if (head == 4u || mhead == 4u) {
        moveHead = (head != 4u);
        s.replyHead = 0x1u;
        s.protoType = kVoocSvooc;
    } else if (head == 3u || mhead == 3u) {
        moveHead = (head != 3u);
        s.replyHead = 0x6u;
        s.protoType = kVooc30;
    } else if (head == 5u || mhead == 5u) {
        moveHead = (mhead == 5u);
        if (s.headRetry > 0u) {
            s.headRetry--;
            // Keep current protoType & replyHead (SVOOC 0x1 initially) to negotiate upgrade
        } else if (!s.triedVooc30) {
            s.triedVooc30 = true;
            s.fastchgAllow = false;
            s.headRetry = 3u;
            s.protoType = kVooc30;
            s.replyHead = 0x6u;
        } else {
            s.fastchgAllow = false;
            s.protoType = kVooc20;
            s.replyHead = 0x5u;
        }
    } else {
        svoocFsmGarbled(s, s.badHead, out);
        return out;
    }
    s.badHead = 0u;
    const uint8_t mesg = static_cast<uint8_t>((rx >> (moveHead ? 0u : 1u)) & 0x0fu);
    s.rxFrames++;
    if (s.lastCmdHandled == 0x03u && s.adjustState == 2u) {
        // Adapter answered next frame without TX_FAIL after cmd 0x03: adjustment succeeded.
        s.adjustState = 0u;
        s.adjustFailCnt = 0u;
    }

    if (s.askCmd != 0xf1u && s.askCmd != 0xf2u && s.askCmd != 0xf3u) {
        s.askCmd = mesg;
    }
    out.cmdHandled = s.askCmd;

    uint8_t payload7 = 0x00u;
    const uint8_t cmd = s.askCmd;
    if (cmd == 0x00u || cmd == 0x0eu || cmd == 0x0fu) {
        svoocFsmGarbled(s, s.badData, out);
        s.lastCmdHandled = cmd;
        return out;
    }
    s.badData = 0u;

    if (cmd == 0x04u) { // ASK_FASTCHG_ORNOT (0x1ff0f4..0x200988, bidirect=0, parallel=0)
        s.cmd04Seen = true;
        if (s.protoType == kVoocSvooc) {
            const bool allow = s.fastchgAllow && hostAllowFastchg;
            payload7 = allow ? 0x07u : 0x06u; // 0x38>>3 / 0x30>>3
            if (allow && !s.fastchgAllowedTx) {
                s.fastchgAllowedTx = true;
                out.apAllowFastchg = true;
                s.needPredata = false;
            }
        } else if (s.protoType == kVooc30) {
            payload7 = 0x0cu; // 0x60>>3 deny (1:1 bypass VOOC30 not enabled)
        } else {
            payload7 = 0x04u; // 0x20>>3 deny (VOOC20)
        }
    } else if (cmd == 0x0cu) { // IDENTIFICATION
        s.identStep = 6u;
        s.askCmd = 0xf1u;
        uint8_t p1 = 0u, p2 = 0u;
        uint16_t loc = 0u;
        svoocEncodeIdent(static_cast<uint8_t>(rand16 & 0x7fu),
                         static_cast<uint8_t>((rand16 >> 8) & 0x7fu), &p1, &p2, &loc);
        payload7 = p1;
        s.identNextPayload = p2;
        s.codeIdLocal = loc;
        s.codeIdFar = 0u;
    } else if (cmd == 0xf1u) {
        if (s.identStep == 5u) {
            payload7 = s.identNextPayload;
        } else if (s.identStep == 4u) {
            s.codeIdFar = static_cast<uint16_t>(static_cast<uint16_t>(mesg) << 12);
            payload7 = 0x04u;
        } else if (s.identStep == 3u) {
            s.codeIdFar |= static_cast<uint16_t>(static_cast<uint16_t>(mesg) << 8);
            payload7 = 0x04u;
        } else if (s.identStep == 2u) {
            s.codeIdFar |= static_cast<uint16_t>(static_cast<uint16_t>(mesg) << 4);
            payload7 = 0x04u;
        } else if (s.identStep == 1u) {
            s.codeIdFar = static_cast<uint16_t>((s.codeIdFar | mesg) & 0xfefeu);
            s.idOk = svoocVerifyIdent(s.codeIdFar, s.codeIdLocal);
            s.askCmd = 0xffu;
            payload7 = 0x04u;
            if (!s.idOk) out.abortSession = true;
        }
    } else if (cmd == 0x05u) { // TELL_MODEL
        s.modelStep = 3u;
        s.askCmd = 0xf2u;
        s.adapterModel = 0u;
        payload7 = 0x0au;
    } else if (cmd == 0xf2u) {
        if (s.modelStep == 2u) {
            s.adapterModel = static_cast<uint8_t>(mesg << 4);
            payload7 = 0x04u;
        } else if (s.modelStep == 1u) {
            s.adapterModel = static_cast<uint8_t>((s.adapterModel | mesg) & 0x7fu);
            s.askCmd = 0xffu;
            payload7 = 0x04u;
        }
    } else if (cmd == 0x0du) { // ASK_BAT_MODEL
        s.curveStep = 7u;
        s.askCmd = 0xf3u;
        payload7 = 0x0cu;
    } else if (cmd == 0xf3u) {
        if (s.curveStep >= 1u && s.curveStep <= 6u) {
            payload7 = kSvoocBattCurvePayload[s.curveStep - 1u];
            if (s.curveStep == 1u) {
                s.fastchgAllow = (s.adapterModel != 0u && hostAllowFastchg);
                s.modelDone = true;
                s.needPredata = true;
                s.askCmd = 0xffu;
            }
        }
    } else if (cmd == 0x02u) { // IS_VBUS_OK (delta = cpVbus - 2*vbat, OK = [100, 200] mV)
        const int32_t vbat = (gaugeVbatMv > 0) ? gaugeVbatMv : 4000;
        const int32_t delta = static_cast<int32_t>(cpVbusMv) - (2 * vbat);
        if (delta < 100) {
            payload7 = 0x04u; // LOW
        } else if (delta > 200) {
            payload7 = 0x02u; // HIGH
        } else {
            payload7 = 0x06u; // OK
            out.enableMasterCp = true;
        }
    } else if (cmd == 0x03u) { // ASK_CURRENT_LEVEL
        s.sentCurrLevel = s.targetCurrLevel;
        s.currChangeReq = 0u;
        if (s.adjustState == 1u) s.adjustState = 2u;
        payload7 = svoocEncodeCurrPayload(s.targetCurrLevel);
    } else if (cmd == 0x01u) { // GET_BATT_VOL (heartbeat)
        if (!s.volAsked && s.levelLost) out.abortSession = true;
        s.volAsked = true;
        if (s.currChangeReq > 0u && s.adjustFailCnt <= kSvoocMaxAdjustFails) {
            s.currChangeReq--;
            s.adjustState = 1u;
            payload7 = 0x7fu; // request adapter to re-send cmd 0x03
        } else {
            const int32_t comp = (cpVbusMv > 0u && cpVsysMv > 0u)
                               ? svoocComputeCompVbatMv(cpVbusMv, cpVsysMv, gaugeVbatMv, cpIchgMa)
                               : gaugeVbatMv;
            payload7 = svoocEncodeVbatPayload(comp);
        }
        out.writePredataSame = true;
    } else if (cmd == 0x09u) { // TELL_USB_BAD
        out.abortSession = true;
    }                          // everything else, 0x0a "nothing" among them: an empty answer

    // Mutually exclusive step decrement before sending (oplus_voocphy_send_mesg_to_adapter @ 0x200b18)
    if (s.identStep > 0u) s.identStep--;
    else if (s.modelStep > 0u) s.modelStep--;
    else if (s.curveStep > 0u) s.curveStep--;

    s.lastCmdHandled = cmd;
    out.sendTx = true;
    // SC8547D + OPPO 67W (model=0x24) wire-verified: even when SC8547D RX is shifted
    // right by 1 bit (e.g. 0x4c/0x41), the adapter samples our TX unshifted (moveHead=false).
    encodeVoocTx(s.replyHead, payload7, false, &out.reg2c, &out.reg2d);
    return out;
}

// ============================================================================
// 6. Dual-CP Hysteresis & Safety Guardrails
// ============================================================================
struct DualCpState {
    bool    slaveEnabled;
    uint8_t lowStreak; // requires 3 consecutive hits < closeThrMa to turn off (VOOCPHY)
};

static inline bool evalSlaveCpHyst(DualCpState &st, uint32_t totalIbusMa,
                                   uint32_t openThrMa, uint32_t closeThrMa,
                                   uint8_t closeDebounce = 1u) {
    if (!st.slaveEnabled) {
        st.lowStreak = 0u;
        if (totalIbusMa >= openThrMa) st.slaveEnabled = true;
    } else {
        if (totalIbusMa <= closeThrMa) {
            if (st.lowStreak < 255u) st.lowStreak++;
            if (st.lowStreak >= closeDebounce) {
                st.slaveEnabled = false;
                st.lowStreak = 0u;
            }
        } else {
            st.lowStreak = 0u;
        }
    }
    return st.slaveEnabled;
}

// Conservative hard safety envelope for high-power fast charging on OPD2515 (1S cell).
constexpr int32_t  kSafeMinTempCentiC        = 500;   //  5.00 C
constexpr int32_t  kSafeMaxTempCentiC        = 4500;  // 45.00 C
constexpr int32_t  kSafeReenterMinTempCentiC = 700;   //  7.00 C (2.0 C hysteresis)
constexpr int32_t  kSafeReenterMaxTempCentiC = 4000;  // 40.00 C (5.0 C hysteresis)
constexpr uint32_t kSafeMinVbatMv            = 3200u;
constexpr uint32_t kSafeMaxVbatMv            = 4560u;
constexpr uint32_t kSafeMaxPumpVbatMv        = 4650u; // the pump's own reading, only a second opinion
constexpr int32_t  kSvoocMaxIbatMa           = 13600; // the stock driver's limits for the battery current, for 7 s:
constexpr int32_t  kSvoocMinIbatMa           = -3000; // too much, or empties while it should charge
constexpr uint8_t  kSvoocOddCurrTicks        = 14u;   // of 500 ms
constexpr uint32_t kSafeMaxSocPct            = 90u;
// Two ways to charge, the user's choice (kern.opd2515.charge_mode). 0: the stock driver's rules. 1, "fast": the current is chosen by the cell
// voltage alone, not by the state of charge at which the plug went in, a row has no time limit, a warm case takes nothing away until the
// battery itself has 43 C, and it goes on above 90 %. At no voltage and no temperature is more asked for than by the stock curves, and the
// limits for the battery (45 C, cell voltage, current) are the same in both.
constexpr uint32_t kFastMaxSocPct            = 97u;
constexpr int32_t  kFastCaseFromCentiC       = 4300;
static inline uint32_t chargeMaxSoc(bool fast) { return fast ? kFastMaxSocPct : kSafeMaxSocPct; }
constexpr uint8_t  kMaxNoHandshakeRetries    = 3u;
// UFCS once SuperVOOC has shown that it does not work with this adapter and cable: the adapter has called the cable bad so often, or
// has not answered. (The stock system asks for UFCS first; an OPPO adapter then only gives 3 A to a stranger, SuperVOOC gives 6 A.)
constexpr uint32_t kUfcsAfterBadCable        = 1u;   // like the stock system, which then drops SuperVOOC until the plug is pulled
constexpr uint32_t kUfcsMaxFails             = 2u;

// When a fast session ends badly the adapter takes VBUS away for a moment and begins anew. The stock driver (state_keep.c and
// vooc_disconnect_detection.c in OPPO's published source, both switched on in this tablet's device tree) looks at the plug's own contact then:
// as long as it says "plugged in" and VBUS is back within 3 s the tablet stays "charging" for the user, and every such return counts. The more
// of them, the less current is asked for, two tries each; at last fast charging is left alone until the plug is pulled. Six minutes without
// one and the count begins at zero.
constexpr uint32_t kSvoocKeepMaxMs    = 3000u;
constexpr uint32_t kSvoocKeepForgetMs = 360000u;
constexpr uint32_t kSvoocSettleMs     = 8000u;     // just plugged in or a session is beginning: charging, though the gauge has not seen the current yet
constexpr uint8_t  kSvoocKeepOff      = 14u;
static constexpr uint8_t kSvoocKeepLevel[kSvoocKeepOff] = { 0u, 0u, 70u, 70u, 60u, 60u, 50u, 50u, 40u, 40u, 30u, 30u, 20u, 20u };   // 100 mA, 0 = no limit

struct SvoocKeep {
    uint8_t  returns;    // times VBUS came back with the plug still in
    bool     kept;       // VBUS is away, the plug still in
    uint64_t lostMs;     // since when VBUS is away, 0 = it is there
    uint64_t backMs;     // the last such return
};

enum SvoocKeepEvent : uint8_t { kKeepNone = 0, kKeepLost, kKeepBack, kKeepUnplugged, kKeepPlugged };

// contact: 1 = plugged in, 0 = not, -1 = not known. fast: the charger has been dealt with since the plug was put in, a session or a voltage above 5 V.
static inline SvoocKeepEvent svoocKeepStep(SvoocKeep &k, bool online, int contact, bool fast, uint64_t now) {
    if (online && k.lostMs == 0ULL) return kKeepNone;
    if (!online && k.lostMs == 0ULL) {
        k.lostMs = (now != 0ULL) ? now : 1ULL;
        k.kept = fast && contact != 0;
        if (k.kept) return kKeepLost;
    } else if (!k.kept) {            // the unplugging has been told already
        if (!online) return kKeepNone;
        k.lostMs = 0ULL;
        return kKeepPlugged;
    } else if ((now - k.lostMs) <= kSvoocKeepMaxMs && (online || contact != 0)) {
        if (!online) return kKeepNone;
        k.lostMs = 0ULL;
        k.kept = false;
        if (k.backMs != 0ULL && (now - k.backMs) > kSvoocKeepForgetMs) k.returns = 0u;
        k.backMs = now;
        if (k.returns < 255u) k.returns++;
        return kKeepBack;
    }
    k.kept = false;
    k.returns = 0u;
    k.backMs = 0ULL;
    if (online) k.lostMs = 0ULL;
    return kKeepUnplugged;
}

static inline uint8_t svoocKeepLimit(uint32_t returns, uint8_t level) {
    const uint8_t cap = (returns < kSvoocKeepOff) ? kSvoocKeepLevel[returns] : kSvoocKeepLevel[kSvoocKeepOff - 1u];
    return (cap != 0u && cap < level) ? cap : level;
}

enum SafetyReject : uint8_t {
    kSafeOk = 0,
    kSafeRejectUnplugged,
    kSafeRejectUsbHost,
    kSafeRejectTemp,
    kSafeRejectVbat,
    kSafeRejectSoc,
    kSafeRejectCpFault,
    kSafeRejectLimitPaused,
};

// Re-entry hysteresis gate: prevents 3s bounce loop after over/under-temp shutdown.
struct SvoocThermalGate {
    bool overTempLocked;
    bool underTempLocked;
};

static inline void thermalGateOnTrip(SvoocThermalGate &g, int32_t batCentiC) {
    if (batCentiC >= kSafeMaxTempCentiC) g.overTempLocked = true;
    else if (batCentiC <= kSafeMinTempCentiC) g.underTempLocked = true;
}

static inline bool thermalGateAllows(SvoocThermalGate &g, bool tempValid, int32_t batCentiC) {
    if (!tempValid) return false;
    if (g.overTempLocked) {
        if (batCentiC <= kSafeReenterMaxTempCentiC) g.overTempLocked = false;
        else return false;
    }
    if (g.underTempLocked) {
        if (batCentiC >= kSafeReenterMinTempCentiC) g.underTempLocked = false;
        else return false;
    }
    return batCentiC >= kSafeMinTempCentiC && batCentiC <= kSafeMaxTempCentiC;
}

// Stock OPD2515 oplus,vooc "cgcl" shell-temp throttling table (capture/live.dts:38368).
// Verified against oplus_chg_v2.ko cgcl_strategy_get_data (0x194de0) & cp_curr_table (2:1 IBUS = IBAT/2).
struct CgclEntry {
    int16_t minDeciC;
    int16_t maxDeciC;
    uint8_t ibusLevel; // 100 mA/unit (clamped to 61)
    uint8_t upIdx;
    uint8_t downIdx;
};

constexpr uint8_t kCgclCount = 5u;
static constexpr CgclEntry kSvoocCgclTable[kCgclCount] = {
    {   0, 380, 61u, 1u, 0u }, // [0] 0.0..38.0 C -> lvl 19 (12600/2=6300 mA, capped 6.1A)
    { 370, 400, 35u, 2u, 0u }, // [1] 37.0..40.0 C -> lvl 12 (7000/2=3500 mA)
    { 390, 420, 25u, 3u, 1u }, // [2] 39.0..42.0 C -> lvl  8 (5000/2=2500 mA)
    { 410, 430, 20u, 4u, 2u }, // [3] 41.0..43.0 C -> lvl  6 (4000/2=2000 mA)
    { 420, 440, 15u, 4u, 3u }, // [4] 42.0..44.0 C -> lvl  4 (3000/2=1500 mA)
};

struct CgclState {
    uint8_t idx;
};

// Matches Opd2515ThermalPower.cpp:694 shell estimate (battery + 2.0 C bias).
static inline int32_t estimateShellDeciC(int32_t batCentiC) {
    return (batCentiC / 10) + 20;
}

static inline uint8_t evalSvoocCgcl(CgclState &st, int32_t shellDeciC) {
    if (st.idx >= kCgclCount) st.idx = 0u;
    for (uint8_t step = 0u; step < kCgclCount; ++step) {
        const CgclEntry &e = kSvoocCgclTable[st.idx];
        if (shellDeciC > e.maxDeciC && e.upIdx != st.idx) {
            st.idx = e.upIdx;
        } else if (shellDeciC < e.minDeciC && e.downIdx != st.idx) {
            st.idx = e.downIdx;
        } else {
            break;
        }
    }
    return kSvoocCgclTable[st.idx].ibusLevel;
}

// Above 75 % and 85 % the stock driver lets the heat limit rise again only so far, so that the current does not swing up and down near the end
// (oplus,cp_cooldown_limit_percent_75 = 3.0 A, _85 = 2.0 A).
static inline uint8_t svoocHoldThermalCap(uint8_t &last, uint8_t cap, uint32_t socPct) {
    const uint8_t floor = (socPct > 85u) ? 20u : (socPct > 75u) ? 30u : 0u;
    if (floor == 0u) { last = cap; return cap; }
    if (cap > last) cap = last;
    last = (cap > floor) ? cap : floor;
    return cap;
}

// Cap SuperVOOC current under elevated SoC/shell thermal pressure (0..3 from Opd2515ThermalPower).
// Aligns with oplus_spec,cool_down_vooc_curr_ma (live.dts:38272: 1200..3000 mA).
static inline uint8_t thermalPressureMaxLevel(uint8_t pressure) {
    if (pressure >= 3u) return 15u;
    if (pressure == 2u) return 20u;
    if (pressure == 1u) return 30u;
    return 61u;
}

// Stock charging curves, "svooc_charge_strategy" of this tablet's device tree. The stock driver chooses one when a session starts, by the
// temperature and the state of charge at that moment, and from then on goes down row by row: when the gauge's voltage is above the row's (four
// readings in a row, one every 500 ms) or the row's time is over. The state of charge is not looked at again: a battery that is plugged in
// at 30 % still gets the row that its voltage allows at 60 %.
struct SvoocCurveRow {
    uint16_t vbatMv;
    uint8_t  ibusLevel; // 100 mA/unit
    uint8_t  ticks;     // of 500 ms, 0 = only the voltage counts
};

enum SvoocTempBand : uint8_t { kBandCool = 0, kBandLittleCool, kBandLittleCoolHigh, kBandNormalLow, kBandNormalHigh, kBandWarm, kSvoocBands };

static constexpr SvoocCurveRow kSvoocRows[] = {
    { 4150u, 29u, 0u }, { 4150u, 25u, 0u }, { 4150u, 20u, 0u }, { 4500u, 17u, 0u }, { 4500u, 15u, 0u }, { 4510u, 10u, 0u },   // cool
    { 4150u, 37u, 0u }, { 4150u, 35u, 0u }, { 4150u, 30u, 0u }, { 4230u, 29u, 0u }, { 4230u, 25u, 0u }, { 4230u, 20u, 0u },   // little cool
    { 4540u, 17u, 0u }, { 4540u, 15u, 0u }, { 4550u, 10u, 0u },
    { 4150u, 61u, 0u }, { 4150u, 60u, 0u }, { 4230u, 56u, 0u }, { 4230u, 55u, 0u }, { 4230u, 50u, 0u }, { 4510u, 45u, 0u },   // little cool, high
    { 4510u, 40u, 0u }, { 4510u, 35u, 0u }, { 4510u, 30u, 0u }, { 4540u, 29u, 0u }, { 4540u, 25u, 0u }, { 4540u, 20u, 0u },
    { 4540u, 15u, 0u }, { 4550u, 10u, 0u },
    { 4150u, 61u, 60u }, { 4150u, 60u, 60u }, { 4230u, 56u, 120u }, { 4230u, 55u, 240u }, { 4230u, 50u, 0u }, { 4510u, 45u, 0u }, // normal
    { 4510u, 40u, 0u }, { 4510u, 35u, 0u }, { 4510u, 30u, 0u }, { 4540u, 29u, 0u }, { 4540u, 25u, 0u }, { 4540u, 20u, 0u },
    { 4540u, 15u, 0u }, { 4550u, 10u, 0u },
    { 4120u, 20u, 0u }, { 4120u, 15u, 0u }, { 4130u, 10u, 0u },                                                                 // warm
};

struct SvoocCurveBand {
    int16_t  fromCentiC;       // up to the next band's
    uint8_t  first, last;      // rows of kSvoocRows
    uint8_t  start[6];         // first row (from "first") by state of charge: <=20, <=35, <=55, <=75, <=85, <=90 %
    uint16_t fullOnceMv;       // "oplus_spec,full_voltage": one reading above ends the session ...
    uint16_t fullMv;           // ... or six above this one
};

// In the normal_high band the device tree ends one row earlier, at 1.5 A.
static constexpr SvoocCurveBand kSvoocCurves[kSvoocBands] = {
    {  500,  0u,  5u, { 0u, 0u, 1u, 4u,  4u,  5u }, 4520u, 4510u },
    { 1200,  6u, 14u, { 0u, 0u, 0u, 4u,  5u,  7u }, 4560u, 4550u },
    { 1600, 15u, 28u, { 0u, 0u, 6u, 8u, 10u, 11u }, 4560u, 4550u },
    { 2100, 29u, 42u, { 0u, 0u, 0u, 8u,  8u, 11u }, 4560u, 4550u },
    { 3500, 29u, 41u, { 0u, 0u, 0u, 7u,  8u, 10u }, 4560u, 4550u },
    { 4400, 43u, 45u, { 0u, 0u, 0u, 2u,  2u,  2u }, 4140u, 4130u },
};

// ---- Adapters of other makers over UFCS and PPS ----
// The same rules with "ufcs_charge_third_strategy" (live.dts:38515-38580) and "pps_charge_third_strategy" (38750-38815): never more than 4 A
// over UFCS, and the voltages end 60 mV lower. When the last row's voltage is passed, too, the curve is over
// (oplus_strategy_pps_ufcs_curve_v2.c:781-812). Below 12 C UFCS ends at 4080 mV ("oplus,ufcs_full_cool_sw_vbat_third"), otherwise at 4500
// ("..._normal_hw_vbat_third"). An OPPO adapter would have to prove itself for more; this driver does not ask it to.
static constexpr SvoocCurveRow kThirdRows[] = {
    { 4150u, 29u, 0u }, { 4150u, 25u, 0u }, { 4150u, 20u, 0u }, { 4480u, 17u, 0u }, { 4480u, 15u, 0u }, { 4490u, 10u, 0u },   // cool
    { 4150u, 37u, 0u }, { 4150u, 35u, 0u }, { 4150u, 30u, 0u }, { 4230u, 29u, 0u }, { 4230u, 25u, 0u }, { 4230u, 20u, 0u },   // little cool
    { 4480u, 17u, 0u }, { 4480u, 15u, 0u }, { 4490u, 10u, 0u },
    { 4230u, 50u, 0u }, { 4480u, 45u, 0u }, { 4480u, 40u, 0u }, { 4480u, 35u, 0u }, { 4480u, 30u, 0u }, { 4480u, 29u, 0u },   // 16..35 C
    { 4480u, 25u, 0u }, { 4480u, 20u, 0u }, { 4480u, 15u, 0u }, { 4490u, 10u, 0u },
    { 4230u, 50u, 0u }, { 4460u, 45u, 0u }, { 4460u, 40u, 0u }, { 4460u, 35u, 0u }, { 4460u, 30u, 0u }, { 4460u, 29u, 0u },   // 35..44 C
    { 4460u, 25u, 0u }, { 4460u, 20u, 0u }, { 4460u, 15u, 0u }, { 4470u, 10u, 0u },
    { 4120u, 20u, 0u }, { 4120u, 15u, 0u }, { 4130u, 10u, 0u },                                                                 // warm
};
static constexpr SvoocCurveBand kUfcsCurves[kSvoocBands] = {
    {  500,  0u,  5u, { 0u, 0u, 1u, 4u, 4u, 5u }, 4150u, 4080u },
    { 1200,  6u, 14u, { 0u, 0u, 0u, 4u, 5u, 7u }, 4520u, 4500u },
    { 1600, 15u, 24u, { 2u, 2u, 2u, 4u, 6u, 7u }, 4520u, 4500u },
    { 2100, 15u, 24u, { 2u, 2u, 2u, 4u, 4u, 7u }, 4520u, 4500u },
    { 3500, 25u, 34u, { 2u, 2u, 2u, 3u, 4u, 6u }, 4520u, 4500u },
    { 4400, 35u, 37u, { 0u, 0u, 0u, 2u, 2u, 2u }, 4140u, 4130u },
};
static constexpr SvoocCurveBand kPpsCurves[kSvoocBands] = {
    {  500,  0u,  5u, { 0u, 0u, 1u, 4u, 4u, 5u }, 4520u, 4500u },
    { 1200,  6u, 14u, { 0u, 0u, 0u, 4u, 5u, 7u }, 4520u, 4500u },
    { 1600, 15u, 24u, { 0u, 0u, 2u, 4u, 6u, 7u }, 4520u, 4500u },
    { 2100, 15u, 24u, { 0u, 0u, 0u, 4u, 4u, 7u }, 4520u, 4500u },
    { 3500, 25u, 34u, { 0u, 0u, 0u, 3u, 4u, 6u }, 4520u, 4500u },
    { 4400, 35u, 37u, { 0u, 0u, 0u, 2u, 2u, 2u }, 4140u, 4130u },
};
enum CurveKind : uint8_t { kCurveOwn = 0, kCurveUfcs, kCurvePps };
// "oplus_spec,ufcs_high_soc_third", last step of "oplus,pps_charge_strategy_soc": above it no session begins.
constexpr uint32_t kDirectMaxStartSoc = 85u;
static inline bool directMayStart(uint32_t socPct, bool fast) { return socPct <= (fast ? kFastMaxSocPct : kDirectMaxStartSoc); }

constexpr uint32_t kSvoocCurveTickMs    = 500u;
constexpr uint32_t kSvoocCurveOverMa    = 1000u;   // TARGET_VOL_OFFSET_THR: with more current than told the voltage says nothing
constexpr int32_t  kSvoocBandHystCentiC = 100;     // VOOC_TEMP_RANGE_THD

struct SvoocCurveState {
    uint8_t  band;
    uint8_t  row;        // in kSvoocRows or kThirdRows
    uint8_t  streak;     // readings in a row that say "next row"
    uint8_t  fullStreak;
    uint8_t  kind;       // CurveKind
    bool     fast;       // the mode it was chosen for
    uint16_t ticks;      // spent in this row
    uint32_t restMs;
};

// "Fast" goes by one table of currents for every adapter, the user's wish; it ends at the adapter's own voltages all the same.
static inline bool curveOwnRows(const SvoocCurveState &st) { return st.fast || st.kind == kCurveOwn; }
static inline const SvoocCurveBand &curveEnd(const SvoocCurveState &st) {
    return (st.kind == kCurveUfcs ? kUfcsCurves : st.kind == kCurvePps ? kPpsCurves : kSvoocCurves)[st.band];
}
static inline const SvoocCurveBand &curveBand(const SvoocCurveState &st) { return curveOwnRows(st) ? kSvoocCurves[st.band] : curveEnd(st); }
static inline const SvoocCurveRow &curveRow(const SvoocCurveState &st) { return (curveOwnRows(st) ? kSvoocRows : kThirdRows)[st.row]; }

static inline uint8_t svoocTempBand(int32_t batCentiC) {
    uint8_t b = 0u;
    while (b + 1u < kSvoocBands && batCentiC >= kSvoocCurves[b + 1u].fromCentiC) b++;
    return b;
}

static inline uint8_t svoocCurveLevel(const SvoocCurveState &st) { return curveRow(st).ibusLevel; }

// Above 44 C the stock system begins, and goes on into that band, only with an empty battery: "oplus_spec,vooc_warm_vol_thr" and "..._soc_thr"
// (live.dts:24414-24415), "oplus,ufcs_warm_allow_vol/_soc" (38456-38457), the same for PPS (38692-38693).
constexpr uint32_t kWarmStartMv = 4000u, kWarmStartSoc = 55u;

// Highest level (100 mA) that a session may begin with, 0 = no fast charging now.
static inline uint8_t svoocCurveSelect(SvoocCurveState &st, uint32_t socPct, int32_t batCentiC, uint32_t vbatMv, bool fast = false,
                                       CurveKind kind = kCurveOwn) {
    st = {};
    st.fast = fast;
    st.kind = kind;
    if (socPct > chargeMaxSoc(fast) || batCentiC < kSafeMinTempCentiC || batCentiC > kSafeMaxTempCentiC) return 0u;
    st.band = svoocTempBand(batCentiC);
    const SvoocCurveBand &b = curveBand(st);
    if (vbatMv > curveEnd(st).fullMv) return 0u;
    if (!fast && st.band == kBandWarm && (vbatMv > kWarmStartMv || socPct > kWarmStartSoc)) return 0u;
    const uint8_t s = (socPct <= 20u) ? 0u : (socPct <= 35u) ? 1u : (socPct <= 55u) ? 2u : (socPct <= 75u) ? 3u : (socPct <= 85u) ? 4u : 5u;
    st.row = static_cast<uint8_t>(b.first + (fast ? 0u : b.start[s]));
    while (st.row < b.last && vbatMv > curveRow(st).vbatMv) st.row++;
    return svoocCurveLevel(st);
}

// The temperature has left the band: choose again, as the stock driver does by starting the session anew. The two normal bands count as one.
static inline bool svoocCurveBandLeft(const SvoocCurveState &st, int32_t batCentiC) {
    const uint8_t now = svoocTempBand(batCentiC);
    const uint8_t lo = (st.band == kBandNormalHigh) ? static_cast<uint8_t>(kBandNormalLow) : st.band;
    const uint8_t hi = (st.band == kBandNormalLow) ? static_cast<uint8_t>(kBandNormalHigh) : st.band;
    if (now > hi) return true;
    return now < lo && batCentiC < kSvoocCurves[lo].fromCentiC - kSvoocBandHystCentiC;
}

// Level for now (100 mA), 0 = full. vbatMv is the gauge's.
static inline uint8_t svoocCurveStep(SvoocCurveState &st, uint32_t vbatMv, uint32_t ibusMa, uint32_t dtMs, bool fast = false) {
    const SvoocCurveBand &b = curveBand(st);
    st.restMs += dtMs;
    if (st.restMs < kSvoocCurveTickMs) return svoocCurveLevel(st);
    st.restMs = (st.restMs < 2u * kSvoocCurveTickMs) ? st.restMs - kSvoocCurveTickMs : 0u;
    if (vbatMv > curveEnd(st).fullOnceMv) return 0u;
    if (vbatMv > curveEnd(st).fullMv) {
        if (++st.fullStreak > 5u) return 0u;
    } else {
        st.fullStreak = 0u;
    }
    const SvoocCurveRow &r = curveRow(st);
    if (st.row >= b.last) {
        if (curveOwnRows(st)) return svoocCurveLevel(st);
        st.streak = vbatMv > r.vbatMv ? static_cast<uint8_t>(st.streak + 1u) : static_cast<uint8_t>(0u);
        return st.streak > 3u ? static_cast<uint8_t>(0u) : r.ibusLevel;
    }
    if (st.ticks < 0xffffu) st.ticks++;
    const bool volt = vbatMv > r.vbatMv && ibusMa < static_cast<uint32_t>(r.ibusLevel) * 100u + kSvoocCurveOverMa;
    if (volt || (!fast && r.ticks != 0u && st.ticks >= r.ticks)) {
        if (++st.streak > 3u) {
            st.streak = 0u;
            st.ticks = 0u;
            st.row++;
        }
    } else {
        st.streak = 0u;
    }
    return svoocCurveLevel(st);
}

// During a session. When the temperature has left the band or the user has changed the mode the curve is chosen again. Above the state of charge
// up to which a session may begin that never gives more than now.
static inline uint8_t svoocCurveFollow(SvoocCurveState &st, uint32_t socPct, int32_t batCentiC, uint32_t vbatMv, uint32_t ibusMa, uint32_t dtMs,
                                       bool fast, CurveKind kind, bool *again) {
    *again = st.fast != fast || svoocCurveBandLeft(st, batCentiC);
    if (!*again) return svoocCurveStep(st, vbatMv, ibusMa, dtMs, fast);
    const uint32_t most = chargeMaxSoc(fast);
    const uint8_t was = svoocCurveLevel(st);
    if (svoocCurveSelect(st, socPct > most ? most : socPct, batCentiC, vbatMv, fast, kind) == 0u) return 0u;
    while (socPct > most && st.row < curveBand(st).last && svoocCurveLevel(st) > was) st.row++;
    return svoocCurveLevel(st);
}

// ---- Little current at a high voltage: full ----
// "strategy_temp_range_t1..t5" of this tablet's device tree (live.dts:24431-24443, the same for UFCS and PPS at 38488-38513): so little into the
// battery at so much voltage, seven looks in a row, one a second (oplus_strategy_low_curr_full.c:584-600). Without it the pumps go on pressing
// at 4.5 V until the voltage alone says stop.
struct LowCurrFull { int16_t fromCentiC; uint16_t maMv[5][2]; };
constexpr LowCurrFull kLowCurrFull[] = {
    {  500, { {  400u, 4510u }, {  365u, 4505u }, {  330u, 4490u }, {  295u, 4480u }, {  260u, 4470u } } },
    { 1200, { { 1009u, 4550u }, {  959u, 4545u }, {  859u, 4530u }, {  759u, 4520u }, {  609u, 4510u } } },
    { 1600, { { 1926u, 4550u }, { 1876u, 4545u }, { 1776u, 4530u }, { 1676u, 4520u }, { 1526u, 4510u } } },
    { 3800, { { 2554u, 4546u }, { 2354u, 4543u }, { 1904u, 4505u }, { 1454u, 4488u }, { 1000u, 4471u } } },
};
constexpr int32_t  kLowCurrFullToCentiC = 4400;
constexpr uint32_t kLowCurrFullMs = 7000u;

static inline bool lowCurrentFull(uint32_t &ms, int32_t batCentiC, uint32_t vbatMv, int32_t ibatMa, uint32_t dtMs) {
    bool low = false;
    if (batCentiC >= kLowCurrFull[0].fromCentiC && batCentiC < kLowCurrFullToCentiC) {
        unsigned b = 0u;
        while (b + 1u < sizeof(kLowCurrFull) / sizeof(kLowCurrFull[0]) && batCentiC >= kLowCurrFull[b + 1u].fromCentiC) b++;
        for (unsigned i = 0u; i < 5u && !low; ++i) low = ibatMa <= static_cast<int32_t>(kLowCurrFull[b].maMv[i][0]) && vbatMv >= kLowCurrFull[b].maMv[i][1];
    }
    ms = low ? ms + (dtMs < 1000u ? dtMs : 1000u) : 0u;
    return ms >= kLowCurrFullMs;
}

// Main PMIC buck thermal cap (capture/live.dts:38265-38291, oplus,wired & oplus,comm).
// The current only when warm (>=41.0 C) or extreme cold (<0 C), restored once cooled to <=39.0 C, so cool normal charging (including USB host
// SDP) is left untouched. The voltage from 35 C on ("oplus_spec,fv-mv" with "batt-them-thr", live.dts:38283-38288; 2 C back, BATT_TEMP_HYST). The battery driver applies it (Opd2515ChargeGuard.h).
struct BuckThermalLimit {
    bool    apply; // true = send fccUa & fvMv to SOCCP
    bool    capped;
    int32_t fccUa;
    int32_t fvMv;
    bool    fvLow; // from 35 C on 4470 instead of 4490 mV, back below 33 C
};

static inline BuckThermalLimit computeBuckThermalLimit(int32_t batCentiC, bool screenOn,
                                                       bool currentlyCapped, bool fvLowNow = false) {
    const bool fvLow = batCentiC >= (fvLowNow ? 3300 : 3500);
    BuckThermalLimit lim = { false, false, 3300000, fvLow ? 4470 : 4490, fvLow };
    if (batCentiC < 0 || batCentiC >= 5300) {
        lim.apply = true; lim.capped = true; lim.fccUa = 0; lim.fvMv = 4130;
    } else if (batCentiC >= 4500) {
        // Warm (45..53 C): fv-mv=4130 (0x1022), led_on-fccmax-ma=1000 (0x3e8)
        lim.apply = true; lim.capped = true;
        lim.fccUa = screenOn ? 1000000 : 2000000;
        lim.fvMv = 4130;
    } else if (batCentiC >= 4300) {
        lim.apply = true; lim.capped = true;
        lim.fccUa = screenOn ? 1500000 : 2000000;
        lim.fvMv = 4470;
    } else if (batCentiC >= 4100) {
        lim.apply = true; lim.capped = true;
        lim.fccUa = screenOn ? 2000000 : 2500000;
        lim.fvMv = 4470;
    } else if (currentlyCapped && batCentiC <= 3900) {
        // Cooled back down with 2.0 C hysteresis -> restore stock defaults
        lim.apply = true;
    } else if (currentlyCapped) {
        // Hold current cap inside 39..41 C hysteresis band
        lim.apply = false; lim.capped = true;
    }
    return lim;
}

static inline SafetyReject checkFastChgSafety(bool usbOnline, uint32_t chgType,
                                              int32_t batCentiC, uint32_t vbatMv,
                                              uint32_t socPct, uint32_t cpFaultMask,
                                              bool limitPaused, bool requiresDpdmSwitch, bool fast = false) {
    if (!usbOnline) return kSafeRejectUnplugged;
    if (requiresDpdmSwitch && isUsbDataHostType(chgType)) return kSafeRejectUsbHost;
    if (batCentiC < kSafeMinTempCentiC || batCentiC > kSafeMaxTempCentiC) return kSafeRejectTemp;
    if (vbatMv < kSafeMinVbatMv || vbatMv > kSafeMaxVbatMv) return kSafeRejectVbat;
    if (socPct > chargeMaxSoc(fast)) return kSafeRejectSoc;
    if (cpFaultMask != 0u) return kSafeRejectCpFault;
    if (limitPaused) return kSafeRejectLimitPaused;
    return kSafeOk;
}

// ============================================================================
// 7. USB-PD Fixed (9V/12V Buck) & PPS Direct-Charge (Dual SC8547D 2:1 CP) Policy
// ============================================================================
constexpr uint32_t kPpsStepMv         = 20u;
constexpr uint32_t kPpsStepMa         = 50u;
constexpr uint32_t kPpsHardMaxMv      = 10500u; // >= 2.0V below SC8547D VBUS_OVP (~12.5V)
constexpr uint32_t kPpsHardMaxMa      = 5000u;  // OPD2515 55W PPS ceiling
constexpr uint32_t kPpsMinTargetMa    = 1000u;  // below 1.0A IBUS hand back to PMIC buck
constexpr uint32_t kPpsExitVbatMv     = 4520u;  // CV handoff ceiling to PMIC buck
constexpr uint32_t kPpsReenterVbatMv  = 4300u;  // re-enter PPS only after real discharge
constexpr uint32_t kPpsReenterSocPct  = 80u;

// Prevents 3s PPS <-> Fixed-PD bounce loops when OCV relaxes below kPpsExitVbatMv after CV handoff.
struct PpsHandoffGate {
    bool latched;
};

static inline void ppsHandoffOnExit(PpsHandoffGate &g) {
    g.latched = true;
}

static inline bool ppsHandoffAllows(PpsHandoffGate &g, uint32_t vbatMv, uint32_t socPct) {
    if (!g.latched) return true;
    if (vbatMv <= kPpsReenterVbatMv && socPct < kPpsReenterSocPct) {
        g.latched = false;
        return true;
    }
    return false;
}

struct PdSelection {
    bool     hasPps;
    uint8_t  ppsIdx;
    uint16_t ppsMinMv;
    uint16_t ppsMaxMv;
    uint16_t ppsMaxMa;
    bool     hasFixedHv;
    uint16_t fixedMv;     // 9000 preferred over 12000 for 1S PMIC buck efficiency
    uint16_t fixedMaxMa;
};

static inline PdSelection selectBestPdProfile(const uint32_t pdos[kPpsMaxPdos], uint32_t count) {
    PdSelection sel = {};
    sel.fixedMv = 5000u;
    if (!pdos || count == 0u) return sel;
    const uint32_t n = (count > kPpsMaxPdos) ? kPpsMaxPdos : count;
    uint16_t best5vMa = 0u, best9vMa = 0u, best12vMa = 0u;
    bool bestPpsIs11v = false;
    for (uint32_t i = 0u; i < n; ++i) {
        if (pdos[i] == 0u) continue;
        const PdoInfo p = decodePdo(pdos[i]);
        if (p.type == 0u && p.maxMa >= 1000u) {
            if (p.maxMv == 5000u && p.maxMa > best5vMa) best5vMa = p.maxMa;
            else if (p.maxMv == 9000u && p.maxMa > best9vMa) best9vMa = p.maxMa;
            else if (p.maxMv == 12000u && p.maxMa > best12vMa) best12vMa = p.maxMa;
        } else if (p.type == 3u && p.minMv <= 5000u && p.maxMv >= 10000u && p.maxMa >= 2000u) {
            // Prefer 11V-class PPS APDO (<= 11.5V hardware cap) over 20V-class APDO.
            const bool is11v = (p.maxMv <= 11500u);
            const uint16_t cappedMa = (p.maxMa > kPpsHardMaxMa)
                ? static_cast<uint16_t>(kPpsHardMaxMa) : p.maxMa;
            const bool better = !sel.hasPps ||
                                (is11v && !bestPpsIs11v) ||
                                (is11v == bestPpsIs11v && cappedMa > sel.ppsMaxMa);
            if (better) {
                sel.hasPps = true;
                sel.ppsIdx = static_cast<uint8_t>(i);
                sel.ppsMinMv = p.minMv;
                sel.ppsMaxMv = p.maxMv;
                sel.ppsMaxMa = cappedMa;
                bestPpsIs11v = is11v;
            }
        }
    }
    if (best9vMa > 0u) {
        sel.hasFixedHv = true;
        sel.fixedMv = 9000u;
        sel.fixedMaxMa = (best9vMa > 3000u) ? 3000u : best9vMa;
    } else if (best12vMa > 0u) {
        sel.hasFixedHv = true;
        sel.fixedMv = 12000u;
        sel.fixedMaxMa = (best12vMa > 3000u) ? 3000u : best12vMa;
    } else if (best5vMa > 0u) {
        sel.fixedMv = 5000u;
        sel.fixedMaxMa = (best5vMa > 3000u) ? 3000u : best5vMa;
    }
    return sel;
}

struct PdBuckPlan {
    bool     enableCharging;
    uint16_t fixedPdMv;      // 5000, 9000, or 12000
    int32_t  iclUa;          // 1000000..3000000
};   // the battery's own limits (FCC, FV) are the battery driver's: computeBuckThermalLimit

static inline PdBuckPlan computePdBuckPlan(const PdSelection &sel, int32_t batCentiC,
                                           uint32_t armedLevel, bool limitPaused) {
    PdBuckPlan p = {};
    if (limitPaused || batCentiC < 0 || batCentiC >= 5300) {
        p.enableCharging = false;
        p.fixedPdMv = 5000u;
        p.iclUa = 2000000;
        return p;
    }
    p.enableCharging = true;
    uint32_t iclMa = (sel.fixedMaxMa >= 1000u) ? sel.fixedMaxMa : 2000u;
    if (iclMa > 3000u) iclMa = 3000u;
    if (armedLevel > 0u && armedLevel * 100u < iclMa) {
        iclMa = (armedLevel * 100u < 1000u) ? 1000u : (armedLevel * 100u);
    }
    if (batCentiC >= 4500) {
        p.fixedPdMv = 5000u;
        if (iclMa > 2000u) iclMa = 2000u;
    } else {
        p.fixedPdMv = (armedLevel > 0u && sel.hasFixedHv) ? sel.fixedMv : 5000u;
    }
    p.iclUa = static_cast<int32_t>(iclMa * 1000u);
    return p;
}

// Is the voltage still there that was agreed with a PD charger? One that starts anew, or a plug pulled and put back quickly, is at 5 V again,
// and nobody has to tell. Two readings from after the agreement.
constexpr uint32_t kPdSettleMs = 2000u;
constexpr uint8_t  kPdLowTimes = 3u;   // so often may an agreed voltage be lost, then the charger stays at 5 V until the plug is pulled
struct PdLow {
    uint64_t readAt;
    uint8_t  looks, times;
};
static inline bool pdVoltageGone(PdLow &p, uint32_t agreedMv, uint64_t agreedAt, int32_t vbusMv, uint64_t readAt) {
    if (agreedMv <= 5000u || readAt == p.readAt || readAt < agreedAt + kPdSettleMs) return false;
    p.readAt = readAt;
    if (vbusMv < 3500 || static_cast<uint32_t>(vbusMv) * 2u >= agreedMv + 5000u) { p.looks = 0u; return false; }   // below: no VBUS at all
    if (++p.looks < 2u) return false;
    p.looks = 0u;
    return true;
}

static inline uint32_t ppsAlignMv(uint32_t mv) {
    return (mv / kPpsStepMv) * kPpsStepMv;
}

static inline uint32_t ppsAlignMa(uint32_t ma) {
    return (ma / kPpsStepMa) * kPpsStepMa;
}

static inline uint32_t ppsClampMv(uint32_t mv, uint32_t floorMv, uint16_t ppsMinMv, uint16_t ppsMaxMv) {
    uint32_t lo = (ppsMinMv > floorMv) ? static_cast<uint32_t>(ppsMinMv) : floorMv;
    uint32_t hi = (ppsMaxMv < kPpsHardMaxMv) ? static_cast<uint32_t>(ppsMaxMv) : kPpsHardMaxMv;
    if (lo > hi) lo = hi;
    if (mv < lo) mv = lo;
    if (mv > hi) mv = hi;
    return ppsAlignMv(mv);
}

static inline uint32_t ppsComputePrePosMv(uint32_t vbatMv, uint16_t ppsMinMv, uint16_t ppsMaxMv) {
    const uint32_t want = 2u * vbatMv + 200u;
    const uint32_t floorMv = (2u * vbatMv > 6400u) ? (2u * vbatMv) : 6400u;
    return ppsClampMv(want, floorMv, ppsMinMv, ppsMaxMv);
}

static inline bool ppsIsPrePosReady(uint32_t cpVbusMv, uint32_t vbatMv) {
    const uint32_t twoVbat = 2u * vbatMv;
    return cpVbusMv >= (twoVbat + 80u) && cpVbusMv <= (twoVbat + 450u);
}

static inline uint32_t ppsAdjustPrePosMv(uint32_t curReqMv, uint32_t cpVbusMv, uint32_t vbatMv,
                                         uint16_t ppsMinMv, uint16_t ppsMaxMv) {
    const uint32_t targetVbus = 2u * vbatMv + 220u;
    uint32_t next = curReqMv;
    if (cpVbusMv < 2u * vbatMv + 80u) {
        uint32_t diff = targetVbus - cpVbusMv;
        if (diff > 200u) diff = 200u;
        if (diff < 40u) diff = 40u;
        next = curReqMv + diff;
    } else if (cpVbusMv > 2u * vbatMv + 450u) {
        uint32_t diff = cpVbusMv - targetVbus;
        if (diff > 200u) diff = 200u;
        if (diff < 40u) diff = 40u;
        next = (curReqMv > diff) ? (curReqMv - diff) : 0u;
    }
    return ppsClampMv(next, 6400u, ppsMinMv, ppsMaxMv);
}

static inline void ppsRegStep(uint32_t curReqMv, uint32_t totalIbusMa, uint32_t targetIbusMa,
                              uint32_t vbatMv, uint32_t vbatCutoffMv,
                              uint16_t ppsMinMv, uint16_t ppsMaxMv, uint16_t pdoMaxMa,
                              uint32_t *outNewReqMv, uint32_t *outNewReqMa) {
    uint32_t nextMv = curReqMv;
    if (vbatMv >= vbatCutoffMv) {
        nextMv = (curReqMv > 40u) ? (curReqMv - 40u) : 0u;
    } else if (totalIbusMa > targetIbusMa + 350u) {
        nextMv = (curReqMv > 80u) ? (curReqMv - 80u) : 0u;
    } else if (totalIbusMa > targetIbusMa + 120u) {
        nextMv = (curReqMv > 20u) ? (curReqMv - 20u) : 0u;
    } else if (totalIbusMa + 400u < targetIbusMa && vbatMv + 30u < vbatCutoffMv) {
        nextMv = curReqMv + 60u;
    } else if (totalIbusMa + 120u < targetIbusMa && vbatMv + 20u < vbatCutoffMv) {
        nextMv = curReqMv + 20u;
    }
    const uint32_t floorMv = (2u * vbatMv > 6400u) ? (2u * vbatMv) : 6400u;
    nextMv = ppsClampMv(nextMv, floorMv, ppsMinMv, ppsMaxMv);

    uint32_t maxCap = (pdoMaxMa < kPpsHardMaxMa) ? static_cast<uint32_t>(pdoMaxMa) : kPpsHardMaxMa;
    uint32_t nextMa = targetIbusMa + 300u;
    if (nextMa < 1500u) nextMa = 1500u;
    if (nextMa > maxCap) nextMa = maxCap;
    nextMa = ppsAlignMa(nextMa);
    if (nextMa < 1500u && maxCap >= 1500u) nextMa = 1500u;

    if (outNewReqMv) *outNewReqMv = nextMv;
    if (outNewReqMa) *outNewReqMa = nextMa;
}

// ---- Too much current with an adapter that is told voltage and current (PPS, UFCS) ----
// The regulator above takes an answer for granted. An adapter that does not follow keeps its current, and the battery may take more than the
// stock driver allows: "oplus,ufcs_ibat_over_third" 9400 mA and "oplus,pps_ibat_over_third" 11400 mA of this tablet's device tree, looked at
// once a second, eight times in a row (oplus_chg_ufcs.c:4521, 4547-4560). Charging "fast" goes past the curves for foreign adapters by the
// user's wish; there the limit for the maker's own holds, 13600 mA. A battery that is emptied by 3 A while it should charge: the same (4565).
constexpr int32_t  kUfcsMaxIbatMa      = 9400;
constexpr int32_t  kPpsMaxIbatMa       = 11400;
constexpr uint32_t kDirectOverMs       = 8000u;
constexpr uint32_t kDirectOverMarginMa = 500u;

struct DirectOver { uint32_t busMs, battMs; };
enum DirectOverWhat : uint8_t { kOverNone = 0, kOverBus, kOverBattery };

static inline int32_t directMaxIbatMa(bool ufcs, bool fast) { return fast ? kSvoocMaxIbatMa : ufcs ? kUfcsMaxIbatMa : kPpsMaxIbatMa; }

static inline DirectOverWhat directOverStep(DirectOver &o, uint32_t ibusMa, uint32_t targetMa, int32_t ibatMa, int32_t maxIbatMa, uint32_t dtMs) {
    if (dtMs > 1000u) dtMs = 1000u;       // one look counts for a second at most
    o.busMs  = ibusMa > targetMa + kDirectOverMarginMa ? o.busMs + dtMs : 0u;
    o.battMs = ibatMa > maxIbatMa || ibatMa < kSvoocMinIbatMa ? o.battMs + dtMs : 0u;
    return o.battMs >= kDirectOverMs ? kOverBattery : o.busMs >= kDirectOverMs ? kOverBus : kOverNone;
}

// ---- Who uses the pumps' two wires ----
// They are driven by hand. A console command in the middle of a session would garble a frame or read away the pump's fault flags.
enum BusUser : uint32_t { kBusFree = 0u, kBusConsole, kBusSession };
static inline bool busTake(volatile uint32_t &who, uint32_t user) {
    uint32_t none = kBusFree;
    return __atomic_compare_exchange_n(&who, &none, user, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}
static inline void busGive(volatile uint32_t &who) { __atomic_store_n(&who, static_cast<uint32_t>(kBusFree), __ATOMIC_RELEASE); }

} // namespace opd2515_fastchg

#endif // OPD2515_FASTCHG_PROTO_H
