// SPDX-License-Identifier: BSD-2-Clause-Patent
// UFCS, the common Chinese fast charging protocol (T/TAF 083): messages between the tablet (sink) and the adapter (source) over D+/D-.
// The charge pump SC8547D has the line driver: it sends and receives whole messages, checks and adds the CRC and answers with ACK by
// itself. This file only knows what is inside a message, so the driver and tests/ufcs_host_test.cpp share it.
// Field layout, commands, times and the pump's registers were learnt from OPPO's published kernel sources (ufcs_msg.h, ufcs_timer.h,
// oplus_hal_sc8547d.c); the code is our own.

#ifndef OPD2515_UFCS_PROTO_H
#define OPD2515_UFCS_PROTO_H

#include <stdbool.h>
#include <stdint.h>

namespace opd2515_ufcs {

// ---- The line driver in the SC8547D ----
constexpr uint8_t kRegDpdm = 0x21u;            // 0x01: D+/D- to the pump; bits 4 and 5: 20 k pull-downs
constexpr uint8_t kRegCtrl1 = 0x40u, kRegCtrl2 = 0x41u;
constexpr uint8_t kRegFlag1 = 0x43u;           // three registers, read together, reading clears them
constexpr uint8_t kRegMask1 = 0x46u, kRegMask2 = 0x47u;
constexpr uint8_t kRegTxLen = 0x49u, kRegTxBuf = 0x4au;
constexpr uint8_t kRegRxLen = 0x8au, kRegRxBuf = 0x8bu;
constexpr uint8_t kRegTiming = 0xccu;          // 0x80: hard reset 1.9 ms, ACK awaited for 10 ms

constexpr uint8_t kCtrl1On = 0x80u, kCtrl1Handshake = 0x20u, kCtrl1BaudMask = 0x18u, kCtrl1Send = 0x04u, kCtrl1HardReset = 0x01u;
constexpr uint8_t kCtrl2Clear = 0x30u;
constexpr uint32_t kBaudShift = 3u, kBauds = 4u;   // 115200, 57600, 38400, 19200

// The three flag registers in one word.
constexpr uint32_t kFlagAckTimeout = 1u << 0, kFlagSendFail = 1u << 1, kFlagRxBusy = 1u << 2, kFlagRxOverflow = 1u << 3;
constexpr uint32_t kFlagDataReady = 1u << 4, kFlagSent = 1u << 5, kFlagHandshakeOk = 1u << 6, kFlagHandshakeFail = 1u << 7;
constexpr uint32_t kFlagHardReset = 1u << 8, kFlagConflict = 1u << 23;

constexpr uint32_t flagWord(uint8_t f1, uint8_t f2, uint8_t f3) {
    return static_cast<uint32_t>(f1) | (static_cast<uint32_t>(f2) << 8) | (static_cast<uint32_t>(f3) << 16);
}

// ---- Times (ms) ----
constexpr uint32_t kHandshakeMs = 300u, kAnswerMs = 100u, kPowerReadyMs = 550u, kBetweenMs = 10u;

// ---- Messages ----
constexpr uint32_t kMaxMsg = 64u, kMaxModes = 7u;
enum Addr : uint8_t { kSource = 1u, kSink = 2u, kCable = 3u };
enum Type : uint8_t { kTypeCtrl = 0u, kTypeData = 1u, kTypeVendor = 2u };
enum Ctrl : uint8_t {
    kPing = 0x00u, kAck = 0x01u, kNck = 0x02u, kAccept = 0x03u, kSoftReset = 0x04u, kPowerReady = 0x05u,
    kGetOutputCaps = 0x06u, kGetSourceInfo = 0x07u, kGetSinkInfo = 0x08u, kGetCableInfo = 0x09u, kGetDeviceInfo = 0x0au,
    kGetErrorInfo = 0x0bu, kDetectCable = 0x0cu, kStartCable = 0x0du, kEndCable = 0x0eu, kExit = 0x0fu,
};
enum Data : uint8_t {
    kOutputCaps = 0x01u, kRequest = 0x02u, kSourceInfo = 0x03u, kSinkInfo = 0x04u, kCableInfo = 0x05u, kDeviceInfo = 0x06u,
    kErrorInfo = 0x07u, kWatchdog = 0x08u, kRefuse = 0x09u, kVerifyRequest = 0x0au, kVerifyResponse = 0x0bu, kPowerChange = 0x0cu,
};

inline void put16(uint8_t *p, uint16_t v) { p[0] = static_cast<uint8_t>(v >> 8); p[1] = static_cast<uint8_t>(v); }
inline uint16_t get16(const uint8_t *p) { return static_cast<uint16_t>((p[0] << 8) | p[1]); }
inline void put64(uint8_t *p, uint64_t v) {
    for (int i = 7; i >= 0; --i, v >>= 8) p[i] = static_cast<uint8_t>(v);
}
inline uint64_t get64(const uint8_t *p) {
    uint64_t v = 0u;
    for (int i = 0; i < 8; ++i) v = (v << 8) | p[i];
    return v;
}

// addr 15..13, number 12..9, version 8..3 (1), type 2..0
inline uint16_t header(uint8_t addr, uint8_t number, uint8_t type) {
    return static_cast<uint16_t>(((addr & 7u) << 13) | ((number & 15u) << 9) | (1u << 3) | (type & 7u));
}

inline uint32_t buildCtrl(uint8_t *out, uint8_t number, uint8_t command) {
    put16(out, header(kSource, number, kTypeCtrl));
    out[2] = command;
    return 3u;
}

inline uint32_t buildData(uint8_t *out, uint8_t number, uint8_t command, const uint8_t *payload, uint8_t len) {
    put16(out, header(kSource, number, kTypeData));
    out[2] = command;
    out[3] = len;
    for (uint32_t i = 0u; i < len; ++i) out[4u + i] = payload[i];
    return 4u + len;
}

// mode 63..60, voltage 31..16 in 10 mV, current 15..0 in 10 mA
inline uint32_t buildRequest(uint8_t *out, uint8_t number, uint8_t mode, uint32_t mv, uint32_t ma) {
    uint8_t p[8];
    put64(p, (static_cast<uint64_t>(mode & 15u) << 60) | (static_cast<uint64_t>((mv / 10u) & 0xffffu) << 16) | ((ma / 10u) & 0xffffu));
    return buildData(out, number, kRequest, p, 8u);
}

// The adapter goes back to 5 V when it hears nothing for so long; 0 = never.
inline uint32_t buildWatchdog(uint8_t *out, uint8_t number, uint16_t ms) {
    uint8_t p[2];
    put16(p, ms);
    return buildData(out, number, kWatchdog, p, 2u);
}

struct Msg {
    uint8_t addr = 0u, number = 0u, version = 0u, type = 0u, command = 0u, len = 0u;
    uint16_t vendor = 0u;
    const uint8_t *data = nullptr;
};

// False for anything shorter than it says. The line driver may count bytes behind the message (the CRC): they are ignored.
inline bool parse(const uint8_t *in, uint32_t len, Msg &m) {
    m = Msg{};
    if (in == nullptr || len < 3u) return false;
    const uint16_t h = get16(in);
    m.addr = static_cast<uint8_t>(h >> 13);
    m.number = static_cast<uint8_t>((h >> 9) & 15u);
    m.version = static_cast<uint8_t>((h >> 3) & 63u);
    m.type = static_cast<uint8_t>(h & 7u);
    if (m.type == kTypeCtrl) {
        m.command = in[2];
        return true;
    }
    if (m.type == kTypeData) {
        if (len < 4u || len < 4u + in[3]) return false;
        m.command = in[2];
        m.len = in[3];
        m.data = in + 4;
        return true;
    }
    if (m.type == kTypeVendor) {
        if (len < 5u || len < 5u + in[4]) return false;
        m.vendor = get16(in + 2);
        m.len = in[4];
        m.data = in + 5;
        return true;
    }
    return false;
}

struct Mode {
    uint8_t index = 0u;
    uint16_t minMv = 0u, maxMv = 0u, stepMv = 0u, minMa = 0u, maxMa = 0u, stepMa = 0u;
};

inline Mode parseMode(uint64_t v) {
    Mode m;
    m.index = static_cast<uint8_t>(v >> 60);
    m.stepMa = static_cast<uint16_t>((((v >> 57) & 7u) + 1u) * 10u);
    m.stepMv = static_cast<uint16_t>((((v >> 56) & 1u) + 1u) * 10u);
    const uint32_t maxMv = static_cast<uint32_t>((v >> 40) & 0xffffu) * 10u, minMv = static_cast<uint32_t>((v >> 24) & 0xffffu) * 10u;
    const uint32_t maxMa = static_cast<uint32_t>((v >> 8) & 0xffffu) * 10u;
    m.maxMv = static_cast<uint16_t>(maxMv > 0xffffu ? 0xffffu : maxMv);
    m.minMv = static_cast<uint16_t>(minMv > 0xffffu ? 0xffffu : minMv);
    m.maxMa = static_cast<uint16_t>(maxMa > 0xffffu ? 0xffffu : maxMa);
    m.minMa = static_cast<uint16_t>((v & 0xffu) * 10u);
    return m;
}

inline uint32_t parseCaps(const Msg &m, Mode *out, uint32_t max) {
    if (m.type != kTypeData || m.command != kOutputCaps || (m.len % 8u) != 0u) return 0u;
    uint32_t n = 0u;
    for (; n < max && (n + 1u) * 8u <= m.len; ++n) out[n] = parseMode(get64(m.data + n * 8u));
    return n;
}

struct SourceInfo { int32_t devC = 0, plugC = 0; uint32_t mv = 0u, ma = 0u; };   // -50 = the adapter does not know

inline bool parseSourceInfo(const Msg &m, SourceInfo &s) {
    if (m.type != kTypeData || m.command != kSourceInfo || m.len != 8u) return false;
    const uint64_t v = get64(m.data);
    s.devC = static_cast<int32_t>((v >> 40) & 0xffu) - 50;
    s.plugC = static_cast<int32_t>((v >> 32) & 0xffu) - 50;
    s.mv = static_cast<uint32_t>((v >> 16) & 0xffffu) * 10u;
    s.ma = static_cast<uint32_t>(v & 0xffffu) * 10u;
    return true;
}

struct Refusal { uint8_t number = 0u, type = 0u, command = 0u, reason = 0u; };

inline bool parseRefusal(const Msg &m, Refusal &r) {
    if (m.type != kTypeData || m.command != kRefuse || m.len != 4u) return false;
    r.number = m.data[0] & 15u;
    r.type = m.data[1] & 7u;
    r.command = m.data[2];
    r.reason = m.data[3];
    return true;
}

// The pumps halve the voltage, so the adapter has to follow twice the battery's: about 6.6 to 9.4 V. Of the modes that reach over all
// of it the one with the most current; nullptr when there is none.
inline const Mode *pickMode(const Mode *modes, uint32_t n, uint32_t lowMv, uint32_t highMv) {
    const Mode *best = nullptr;
    for (uint32_t i = 0u; i < n; ++i) {
        const Mode &m = modes[i];
        if (m.minMv <= lowMv && m.maxMv >= highMv && (best == nullptr || m.maxMa > best->maxMa)) best = &m;
    }
    return best;
}

// ---- The way from the adapter to the pump ----
// What the adapter measures at its end less what the pump measures here, divided by the current: cable and plugs. The current allowed
// for it is the stock device tree's (ufcs_input_impedance, current_drop_table): it keeps a bad cable cool now that nobody else looks.
// One step differs. From 480 mOhm on the stock system leaves for ordinary charging at 5 V, which draws 1.77 A through the same cable.
// Heat in the cable comes from the current alone, so we stay and take no more than that, for nearly twice the power at the battery, but only
// while the temperature of the socket is really being read and nothing is unusual about it (Opd2515PlugTemp.h). Otherwise the stock's 0.
struct ImpedanceStep { uint16_t mohm, ma; };
constexpr uint16_t kImpedanceOwnMa = 1700u;    // the step that differs
constexpr ImpedanceStep kImpedance[] = {{125u, 10000u}, {130u, 8000u}, {190u, 5000u}, {250u, 4000u}, {340u, 3000u}, {380u, 2000u}, {480u, kImpedanceOwnMa}, {700u, 0u}};
constexpr uint32_t kImpedanceFreeMa = 6100u, kImpedanceAvg = 10u, kImpedanceFromMa = 1000u;

inline uint32_t impedanceLimitMa(uint32_t mohm) {
    uint32_t ma = kImpedanceFreeMa;
    for (const ImpedanceStep &s : kImpedance) {
        if (mohm >= s.mohm) ma = s.ma;
    }
    return ma < kImpedanceFreeMa ? ma : kImpedanceFreeMa;
}

// A plug that gets hot gets worse: half as much again as at the start ends the session, whatever the table says.
struct Impedance {
    static constexpr uint32_t kBackMohm = 20u;    // a higher current again only when the way is better by so much: at a step the average jumps by 10
    uint32_t sum = 0u, n = 0u, mohm = 0u, first = 0u, allowed = kImpedanceFreeMa;
    // True when a new average is there.
    bool add(uint32_t sourceMv, uint32_t pumpMv, uint32_t ma) {
        if (ma < kImpedanceFromMa) return false;
        sum += (sourceMv > pumpMv) ? (sourceMv - pumpMv) * 1000u / ma : 0u;
        if (++n < kImpedanceAvg) return false;
        mohm = sum / n;
        sum = n = 0u;
        if (first == 0u) first = mohm;
        const uint32_t now = impedanceLimitMa(mohm), careful = impedanceLimitMa(mohm + kBackMohm);
        if (now < allowed) allowed = now;
        else if (careful > allowed) allowed = careful;
        return true;
    }
    bool worse() const { return mohm >= 250u && mohm > first + first / 2u; }
    uint32_t limitMa(bool plugFine) const { return worse() || (allowed <= kImpedanceOwnMa && !plugFine) ? 0u : allowed; }
};

// ---- The adapter's watchdog ----
// If this driver dies the adapter goes back to 5 V by itself. An adapter that does not promise that is not used (oplus_chg_ufcs.c:3145-3149).
// 1 = promised, -1 = refused, 0 = another message.
inline int watchdogAnswer(const Msg &m) {
    Refusal r;
    if (m.type == kTypeCtrl && m.command == kAccept) return 1;
    return parseRefusal(m, r) ? -1 : 0;
}

// ---- After the end ----
// The ordinary charger's input is off while the pumps work. It must not get 9 V when it comes back: wait for 5 V, ask again with a hard reset,
// and only after three seconds without success do what the stock driver does after 300 ms, go on (oplus_chg_ufcs.c:2565; its input has its own
// limit against too much voltage).
constexpr uint32_t kBackMv = 5600u, kBackResetMs = 1000u, kBackMs = 3000u;
enum Back : uint8_t { kBackWait = 0, kBackReset, kBackThere, kBackGiveUp };
constexpr uint32_t kBackUnread = ~0u;       // no measurement in this round
inline Back backStep(uint32_t mv, uint32_t waitedMs, bool resetSent) {
    if (mv < kBackMv) return kBackThere;
    if (waitedMs >= kBackMs) return kBackGiveUp;
    return !resetSent && waitedMs >= kBackResetMs ? kBackReset : kBackWait;
}

}  // namespace opd2515_ufcs

#endif
