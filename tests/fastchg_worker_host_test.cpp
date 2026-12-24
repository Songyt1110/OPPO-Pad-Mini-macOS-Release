// SPDX-License-Identifier: BSD-2-Clause-Patent
// The charging thread itself, for hours: Opd2515FastChg.cpp as a whole, its loop, its sessions and its teardown, against a model of what is
// around it: the clock, the battery driver's loop (with the real Opd2515ChargeGuard.h), the charger's firmware, both charge pumps with their
// watchdogs, the switch at D+/D-, and adapters that lose VBUS after a session. The other tests look at single rules; here is counted what
// comes out when they meet: how often a fault is repeated, at what voltage the charger ends up, who gives the input back.
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <functional>
#include <vector>

#undef NDEBUG
#include <assert.h>

#include "../board/opd2515/package/Opd2515ChargeGuard.h"
#include "../board/opd2515/package/Opd2515PowerProto.h"
#include "../board/opd2515/package/Opd2515FastChgProto.h"
#include "../board/opd2515/package/Opd2515UfcsProto.h"
#include "../board/opd2515/package/Opd2515DpProto.h"
#include "../board/opd2515/package/Opd2515PlugTemp.h"
#include "../board/opd2515/package/Opd2515FastChg.h"
#include "../board/opd2515/package/Opd2515Usb.h"
#include "../board/opd2515/package/Opd2515Dp.h"

using namespace opd2515_fastchg;

static bool gSay = false;

// ---- The clock ----
static uint64_t gUs = 5000000ULL;
static uint64_t now() { return gUs / 1000ULL; }
static void tick();                       // every millisecond, whatever the thread is doing
static void pass(uint64_t us) {
    const uint64_t to = gUs + us;
    while (gUs / 1000ULL < to / 1000ULL) {     // a tick may take time itself: the console asks the firmware and waits
        gUs = (gUs / 1000ULL + 1ULL) * 1000ULL;
        tick();
    }
    if (gUs < to) gUs = to;
}

// ---- The world ----
enum Chip : unsigned { kMaster = 0u, kSlave, kSwitch, kChips };
enum Adapter : uint8_t { kPlain, kVooc, kPdFixed, kPdPps };   // plain: a wall charger that answers to nothing

// Where the charging thread may stand still: in any wait, while it waits for the firmware, setting up the slave pump, right before a pump goes on.
enum Where : uint8_t { kAnywhere, kAsking, kSlaveSetup, kBeforePump };

struct World {
    // The plug and the charger behind it
    Adapter  kind = kPlain;
    bool     in = true, vbus = true;        // the plug; VBUS
    int      contact = -2;                  // what the plug's contact says, -2: the truth
    uint32_t mv = 5000u, mvNext = 0u, mvMost = 5000u;
    bool     only5 = false;                 // its fixed profiles
    uint64_t mvAt = 0u, awayAt = 0u, backAt = 0u;
    uint32_t slowMs = 200u;                 // from being told a voltage to having it
    uint32_t awayAfterSession = 0u;         // ms: the adapter takes VBUS away for so long when a session is over
    uint32_t fallsAfter9 = 0u;              // ms: so long after 9 V the charger falls over
    uint32_t sessions = 0u, ufcs = 0u, asked9 = 0u, falls = 0u;
    bool     sessionWas = false, ufcsWas = false;
    uint32_t ppsMv = 0u;

    // The battery
    int32_t  centiC = 3000, vbatMv = 3900;
    uint32_t soc = 40u;
    bool     tempOddUnderPumps = false;
    uint8_t  plugCap = 61u;
    bool     plugRead = true;

    // The firmware
    struct Msg { uint32_t prop; int32_t val; uint64_t at; };
    std::vector<Msg> answers;
    struct Said { uint32_t prop; int32_t val; uint64_t at; uint32_t mv; };
    std::vector<Said> said;                 // everything it was told
    int32_t  fw[128] = {};
    uint32_t answerMs = 20u;
    int32_t  refuse = -1;                   // it answers this property with an error
    uint32_t lose = kNoSetProp, loseTimes = 0u;   // this one gets lost on the way
    uint32_t getProp = 0u;
    uint64_t getAt = 0u, pdoAt = 0u;

    // The chips
    uint8_t  r[kChips][256] = {};
    uint64_t fedAt[2] = {};
    uint32_t enables = 0u, watchdogs = 0u;
    uint32_t enableMs = 0u;                 // so long did the pumps run
    uint32_t pinReg = 0u;
    bool     pinFired = false;

    // The SuperVOOC adapter
    uint32_t step = 0u, frames = 0u;
    uint64_t frameAt = 0u;

    // The charging thread stands still, once, at the first opportunity from this time on
    uint64_t hangAt = 0u, hungAt = 0u;
    uint32_t hangMs = 0u;
    Where    hangWhere = kAnywhere;

    std::vector<std::pair<uint64_t, std::function<void()>>> plans;
};
static World W;
static bool gConsoleAsks = false;           // what runs now is not the charging thread
static void mayHang(Where where) {
    if (W.hangAt == 0u || now() < W.hangAt || gConsoleAsks || where != W.hangWhere) return;
    W.hangAt = 0u;
    W.hungAt = now();
    pass(W.hangMs * 1000ULL);
}
static void at(uint64_t ms, std::function<void()> f) { W.plans.push_back({ now() + ms, std::move(f) }); }

// The battery driver's loop: Opd2515Battery.cpp, as much of it as the thread notices.
struct Driver {
    uint64_t next = 0u, wholeAt = 0u;
    bool     online = false, wasOnline = false, kept = false, anew = false;   // anew: somebody wants every value now
    bool     waitVbus = false;
    bool     dead = false, byHand = false;                             // its loop hangs; the thread has done its part
    int32_t  vbusMv = 0, centiC = 3000, ibatMa = 0;
    uint64_t vbusAt = 0u, readAt = 0u, sawAt = 0u;
    bool     tempOk = true;
    opd2515_guard::Guard guard = {};
    opd2515_guard::Supply supply = { 0u, -1 };
    uint32_t inputHeld = 0u, guardReq = 0u, fcActive = 0u, fcWatch = 0u, pumps = 0u;
    uint32_t want = kNoSetProp, setSeq = 0u, getSeq = 0u, getProp = 0u, pdoSeq = 0u;
    int32_t  setRes = -1, getVal = 0;
};
static Driver D;

static bool pumpOn(unsigned c) { return (W.r[c][kScRegChgCtrl] & 0x80u) != 0u; }
static uint32_t pumpedMa() {                 // out of the adapter
    if (!pumpOn(kMaster) || !W.vbus) return 0u;
    if (W.kind == kVooc) return 2500u;
    const uint32_t half = 2u * static_cast<uint32_t>(W.vbatMv);
    return W.mv > half ? (W.mv - half) * 10u : 0u;      // 100 mOhm
}

// ---- What the kernel gives ----
// Under names of its own: on a Mac the system's headers may know some of these already.
#undef __printflike
#undef NSEC_PER_MSEC
#undef KERN_SUCCESS
#undef THREAD_NULL
#undef THREAD_UNINT
#undef THREAD_AWAKENED
#undef THREAD_TIMED_OUT
#undef THREAD_CONTINUE_NULL
#undef USER_ADDR_NULL
#undef SYSCTL_OUT
#undef OID_AUTO
#undef SYSCTL_OID_VERSION
#undef CTLTYPE_INT
#undef CTLTYPE_STRING
#undef CTLFLAG_RW
#undef CTLFLAG_RD
#undef CTLFLAG_LOCKED
#undef CTLFLAG_OID2
#undef CTLFLAG_ANYBODY
#define mach_absolute_time modelTime
#define thread_t ModelThread
#define wait_result_t ModelWait
#define event_t ModelEvent
#define kern_return_t ModelReturn
#define user_addr_t ModelAddr
#define sysctl_oid ModelOid
#define sysctl_req ModelReq
#define __printflike(a, b) __attribute__((format(printf, a, b)))
struct IOLock { bool held; };
struct IOSimpleLock { bool held; };
static IOLock gLocks[4];
static IOSimpleLock gSimple;
static unsigned gLockCount = 0u;
static IOLock *IOLockAlloc() { assert(gLockCount < 4u); return &gLocks[gLockCount++]; }
static IOSimpleLock *IOSimpleLockAlloc() { return &gSimple; }
static void IOLockLock(IOLock *l) { assert(!l->held); l->held = true; }
static void IOLockUnlock(IOLock *l) { assert(l->held); l->held = false; }
static void IOSimpleLockLock(IOSimpleLock *l) { assert(!l->held); l->held = true; }
static void IOSimpleLockUnlock(IOSimpleLock *l) { assert(l->held); l->held = false; }
static void IOSleep(uint32_t ms) {
    mayHang(kAnywhere);
    if (gLocks[1].held) mayHang(kAsking);                              // gFc.soccpLock
    pass(ms * 1000ULL);
}
static void IODelay(uint32_t us) { mayHang(kAnywhere); pass(us); }
static uint64_t mach_absolute_time() { return gUs * 1000ULL; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }

typedef int thread_storage;
typedef thread_storage *thread_t;
typedef int wait_result_t;
typedef void *event_t;
typedef int kern_return_t;
static thread_storage gThread, gConsoleThread;
static unsigned gThreadsStarted = 0u;
constexpr int KERN_SUCCESS = 0, THREAD_UNINT = 0, THREAD_AWAKENED = 0, THREAD_TIMED_OUT = 1;
#define THREAD_NULL nullptr
#define THREAD_CONTINUE_NULL nullptr
#define NSEC_PER_MSEC 1000000ULL
static kern_return_t kernel_thread_start(void (*)(void *, wait_result_t), void *, thread_t *out) { gThreadsStarted++; *out = &gThread; return KERN_SUCCESS; }
static void thread_deallocate(thread_t) {}
static void thread_terminate(thread_t) {}
static thread_t current_thread() { return gConsoleAsks ? &gConsoleThread : &gThread; }
static bool gWoken = false;
static uint32_t gWaitMs = 0u;
static void thread_wakeup(event_t) { gWoken = true; }
static int assert_wait_timeout(event_t, int, uint32_t ms, uint64_t) { gWoken = false; gWaitMs = ms; return 0; }
static int clear_wait(thread_t, int) { return 0; }
static wait_result_t thread_block(void *) {
    mayHang(kAnywhere);
    for (uint32_t i = 0u; i < gWaitMs && !gWoken; ++i) pass(1000u);
    return gWoken ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}

typedef uint64_t user_addr_t;
constexpr user_addr_t USER_ADDR_NULL = 0u;
struct sysctl_req { user_addr_t oldptr, newptr; };
struct sysctl_oid {
    void *oid_parent;
    int oid_number, oid_kind;
    const char *oid_name;
    int (*oid_handler)(struct sysctl_oid *, void *, int, struct sysctl_req *);
    const char *oid_fmt, *oid_descr;
    int oid_version;
};
static int sysctl__kern_children;
constexpr int OID_AUTO = -1, SYSCTL_OID_VERSION = 1, CTLTYPE_INT = 2, CTLTYPE_STRING = 3;
constexpr int CTLFLAG_RW = 0, CTLFLAG_RD = 0, CTLFLAG_LOCKED = 0, CTLFLAG_OID2 = 0, CTLFLAG_ANYBODY = 0;
static void sysctl_register_oid(sysctl_oid *) {}
static int sysctl_io_number(sysctl_req *, int, size_t, void *, int *) { return 0; }
static char gOut[4096];
static int SYSCTL_OUT(sysctl_req *, const void *p, size_t len) {
    if (p != nullptr) memcpy(gOut, p, len < sizeof(gOut) ? len : sizeof(gOut));
    return 0;
}
static bool PE_parse_boot_argn(const char *, void *, size_t) { return false; }

static char gConsole[256];
static void sm8845_usbcon_printf(const char *fmt, ...) __printflike(1, 2);
static void sm8845_usbcon_printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(gConsole, sizeof(gConsole), fmt, ap);
    va_end(ap);
    if (gSay) printf("    %8.3f %s\n", static_cast<double>(now()) / 1000.0, gConsole);
}
static void sm8845_usbcon_register_reset_hook(void (*)(void)) {}
static int opd2515_buttons_is_screen_off() { return 0; }
static uint8_t opd2515_thermal_get_charge_pressure() { return 0u; }
extern "C" int opd2515_usb_is_host_active(void) { return 0; }
extern "C" int opd2515_usb_is_own_bus(void) { return 0; }
extern "C" int opd2515_usb_is_ufp_or_dp_active(void) { return 0; }
extern "C" int opd2515_dp_is_active(void) { return 0; }
extern "C" void opd2515_cmd_refuse(void) {}
static void (*gIrq)(void *) = nullptr;
static bool gIrqMasked = true;
static int armcpu_spi_share(uint32_t, void (*handler)(void *), void *) { gIrq = handler; return 0; }
static int armcpu_spi_mask(uint32_t, bool masked) { gIrqMasked = masked; return 0; }

// ---- The wires ----
struct Window {
    volatile uint8_t *va = nullptr;
    bool open(uint64_t, uint64_t) { static volatile uint8_t pin; va = &pin; return true; }
    void close() { va = nullptr; }
};
static uint32_t mmioRd32(volatile uint8_t *, uint64_t off) {   // only the master pump's interrupt line
    return off == 0x04u ? ((W.r[kMaster][kScRegVoocFlag] != 0u) ? 0u : 1u) : off == 0x0cu ? (W.pinFired ? 1u : 0u) : W.pinReg;
}
static void mmioWr32(volatile uint8_t *, uint64_t off, uint32_t v) {
    if (off == 0x0cu) W.pinFired = false;
    else if (off == 0x08u) W.pinReg = v;
}

struct BbI2cBus {
    unsigned chip = kChips;
    bool active = false;
    bool begin(uint32_t sda, uint32_t, uint32_t = 5000u) {
        chip = sda == kGpioMasterSda ? kMaster : sda == kGpioSlaveSda ? kSlave : kSwitch;
        active = true;
        return true;
    }
    void end() { active = false; }
    uint8_t get(uint8_t reg) const {
        uint8_t *r = W.r[chip];
        if (chip == kSwitch) return reg == kWasRegDeviceId ? kWasIdWas4783 : reg == kWasRegSwStatus0 ? ((r[kWasRegSwSelect] & 0x80u) != 0u ? 0x0fu : 0x05u) : r[reg];
        if (reg == kScRegChgCtrl) W.fedAt[chip] = now();
        if (reg == kScRegDeviceId) return kScId8547D;
        if (reg == kScRegConvStat) return pumpOn(chip) ? 0x04u : 0x00u;
        if (reg == kScRegCtrl2Wdt) return r[reg];
        if (reg >= kScRegAdcIbusHi && reg < kScRegAdcIbusHi + 10u) {
            const uint32_t ma = pumpedMa() / (pumpOn(kSlave) ? 2u : 1u);
            const uint32_t raw[5] = { (chip == kMaster || pumpOn(kSlave)) ? ma * 1000u / 1875u : 0u, (W.vbus ? W.mv : 0u) * 100u / 375u, (W.vbus ? W.mv : 0u) / 5u,
                                      static_cast<uint32_t>(W.vbatMv) * 100u / 125u, chip == kMaster ? static_cast<uint32_t>(W.vbatMv) * 100u / 125u : 5u };
            const uint32_t v = raw[(reg - kScRegAdcIbusHi) / 2u];
            return static_cast<uint8_t>(((reg - kScRegAdcIbusHi) & 1u) != 0u ? v : v >> 8);
        }
        const uint8_t v = r[reg];
        if (reg == kScRegVoocFlag || reg == opd2515_ufcs::kRegFlag1) r[reg] = 0u;   // reading clears them
        return v;
    }
    int readReg8(uint8_t, uint8_t reg, uint8_t *out) const { pass(300u); *out = get(reg); return 0; }
    int readBlock(uint8_t, uint8_t reg, uint8_t *out, uint32_t len) const {
        pass(100u + 30u * len);
        for (uint32_t i = 0u; i < len; ++i) out[i] = get(static_cast<uint8_t>(reg + i));
        return 0;
    }
    int writeReg8(uint8_t, uint8_t reg, uint8_t val) const {
        pass(100u);
        if (chip == kSlave && pumpOn(kMaster) && !pumpOn(kSlave)) mayHang(kSlaveSetup);
        uint8_t *r = W.r[chip];
        if (chip != kSwitch && reg == kScRegChgCtrl) {
            if ((val & 0x80u) != 0u) mayHang(kBeforePump);
            if ((val & 0x40u) != 0u) val = 0u;                                       // reset
            if ((val & 0x80u) != 0u && !pumpOn(chip)) { W.enables++; W.fedAt[chip] = now(); }
        }
        if (chip == kMaster && reg == opd2515_ufcs::kRegCtrl1 && (val & opd2515_ufcs::kCtrl1Handshake) != 0u) {
            if (!W.ufcsWas) W.ufcs++;
            W.ufcsWas = true;
            r[opd2515_ufcs::kRegFlag1] = static_cast<uint8_t>(opd2515_ufcs::kFlagHandshakeFail);   // none of these adapters speaks UFCS
        }
        if (chip == kMaster && reg == kScRegVoocCtrl && val == 0x81u) { W.step = 0u; W.frameAt = now() + 60u; }
        r[reg] = val;
        return 0;
    }
    int writeReg16Pair(uint8_t a, uint8_t reg, uint8_t b0, uint8_t b1) const { (void)writeReg8(a, reg, b0); return writeReg8(a, static_cast<uint8_t>(reg + 1u), b1); }
};

// ---- What the battery driver offers ----
static void tell(uint32_t prop, int32_t val) {                    // a SET on its way to the firmware
    W.said.push_back({ prop, val, now(), W.vbus ? W.mv : 0u });
    if (gSay) printf("    %8.3f   firmware <- %u = %d (VBUS %u mV)\n", static_cast<double>(now()) / 1000.0, prop, val, W.vbus ? W.mv : 0u);
    if (prop == kPropFixedPdMv && val > 5000) W.asked9++;
    if (prop == W.lose && W.loseTimes != 0u) { W.loseTimes--; return; }
    if (static_cast<int32_t>(prop) != W.refuse) {
        W.fw[prop] = val;
        if (prop == kPropFixedPdMv && (W.kind == kPdFixed || W.kind == kPdPps) && W.vbus) { W.mvNext = static_cast<uint32_t>(val); W.mvAt = now() + W.slowMs; }
        if (prop == kPropPpsVoltMv) W.ppsMv = static_cast<uint32_t>(val);
        if (prop == kPropPpsCurrMa && W.kind == kPdPps && W.vbus) { W.mvNext = W.ppsMv; W.mvAt = now() + 50u; }
    }
    W.answers.push_back({ prop, val, now() + W.answerMs });
}
extern "C" int opd2515_battery_soccp_set(uint32_t prop, int32_t val) {
    if (!D.dead) tell(prop, val);                                      // its loop sends it
    return 0;
}
extern "C" uint32_t opd2515_battery_expect_set(uint32_t prop) { D.want = prop; return D.setSeq; }
extern "C" int opd2515_battery_soccp_get_ro(uint32_t prop) { W.getProp = prop; W.getAt = now() + 8u; return 0; }
extern "C" int opd2515_battery_req_pdo_ro(void) { W.pdoAt = now() + 15u; return 0; }
extern "C" int opd2515_battery_get_soccp_last(uint32_t prop, int32_t *val, int32_t *res) {
    if (prop != D.getProp) return -1;
    *val = D.getVal;
    *res = 0;
    return 0;
}
extern "C" void opd2515_battery_get_soccp_seqs(uint32_t *get, uint32_t *set, int32_t *res, uint32_t *len, uint32_t *pdo) {
    if (get) *get = D.getSeq;
    if (set) *set = D.setSeq;
    if (res) *res = D.setRes;
    if (len) *len = 24u;
    if (pdo) *pdo = D.pdoSeq;
}
extern "C" int opd2515_battery_get_pdo_cache(uint32_t out[7], uint32_t *cnt, uint32_t *vmax, uint32_t *imax) {
    memset(out, 0, 7u * sizeof(*out));
    out[0] = (100u << 10) | 300u;                                          // 5 V 3 A
    out[1] = W.only5 ? 0u : (180u << 10) | 200u;                                          // 9 V 2 A
    if (W.kind == kPdPps) out[2] = (3u << 30) | (110u << 17) | (33u << 8) | 100u;   // 3.3..11 V 5 A
    *cnt = W.kind == kPdPps ? 3u : 2u;
    *vmax = 9000u;
    *imax = 3000u;
    return 0;
}
extern "C" void opd2515_battery_get_raw_status(int32_t *st, int32_t *type, uint32_t *mask) { *st = 1; *type = 0; *mask = 0u; }
static void askAnew(uint32_t &what, uint32_t on) {
    if (what != on) { D.anew = true; D.next = now() + 10u; }
    what = on;
}
extern "C" void opd2515_battery_set_fastchg_info(uint32_t active, uint32_t, uint32_t) { askAnew(D.fcActive, active); }
extern "C" uint32_t opd2515_battery_charging_paused(void) {
    return (D.guard.noTemp ? kOpdChargingNoTemp : 0u) | (D.guard.back.due ? kOpdChargingGiveBack : 0u);
}
extern "C" uint32_t opd2515_battery_supply(void) { return D.supply.count; }
extern "C" void opd2515_battery_watch(uint32_t on, uint32_t when) { if (on == 0u || when == D.supply.count) askAnew(D.fcWatch, on); }
extern "C" void opd2515_battery_set_pumps(uint32_t on) { D.pumps = on; }
extern "C" void opd2515_battery_hold_input(uint32_t on) { if (D.inputHeld != on) { D.inputHeld = on; D.guardReq = 1u; } }
extern "C" int opd2515_battery_input_is_off(void) {
    const opd2515_guard::Keep &k = D.guard.k[opd2515_guard::kInput];
    return k.used && k.want == 0 && opd2515_guard::keepDone(k) ? 1 : 0;
}
extern "C" void opd2515_battery_set_icl(int32_t ua, uint32_t when) {
    const int32_t was = D.supply.iclUa;
    if (!opd2515_guard::supplyAgree(D.supply, ua, when) || was != ua) D.guardReq = 1u;
}
extern "C" int opd2515_battery_waits(void) { return D.guardReq != 0u ? 1 : 0; }
extern "C" void opd2515_battery_by_hand(int step) {
    if (step == 0) opd2515_guard::sayPumpsOver([](uint32_t prop, int32_t val) { tell(prop, val); });
    else opd2515_guard::inputByHand(W.plugCap == 0u, [](uint32_t prop, int32_t val) { tell(prop, val); });
    D.byHand = true;
    D.guardReq = 1u;
}
extern "C" int opd2515_battery_guard_line(char *out, uint32_t size) { return snprintf(out, size, "model"); }
extern "C" void opd2515_battery_get_plug(Opd2515PlugState *out) {
    *out = {};
    out->cap = W.plugCap;
    out->fine = W.plugCap == 61u ? 1u : 0u;
    out->ok = 3u;
}
static void sample(opd2515_watch::BatterySample &w) {
    w.up = true;
    w.plug = D.online;
    w.tempOk = D.tempOk;
    for (uint32_t &age : w.ageMs) age = static_cast<uint32_t>(now() - D.readAt);
    w.socPct = W.soc;
    w.vbatMv = W.vbatMv;
    w.ibatMa = D.ibatMa;
    w.centiC = w.oemCentiC = w.hotCentiC = D.centiC;
    w.hotOk = true;
}
extern "C" void opd2515_battery_get_telemetry(Opd2515BatteryTelemetry *t) {
    *t = {};
    t->up = t->valid = t->tempValid = 1u;
    t->usbOnline = D.online ? 1u : 0u;
    t->socPct = static_cast<uint8_t>(W.soc);
    t->vbatMv = W.vbatMv;
    t->ibatMa = D.ibatMa;
    t->batCentiC = D.centiC;
    t->vbusMv = D.vbusMv;
    t->vbusAtMs = D.vbusAt;
    sample(t->watch);
}

#define OPD2515_FASTCHG_HOST_TEST
#include "../board/opd2515/package/Opd2515FastChg.cpp"
#undef OPD2515_FASTCHG_HOST_TEST

// ---- One millisecond of the world ----
static void guardCharger() {                                    // Opd2515Battery.cpp, the same steps
    using namespace opd2515_guard;
    if (D.byHand) guardAnew(D.guard);
    D.byHand = false;
    Look l = {};
    l.now = now();
    l.plug = D.wasOnline || D.kept;
    l.wall = D.fcWatch != 0u;
    l.screenOn = true;
    l.session = D.inputHeld != 0u;
    if (opd2515_fastchg_hung(l.session ? 1 : 0) != 0) {        // takeBack
        D.inputHeld = D.pumps = D.fcActive = 0u;
        supplyGone(D.supply);
        D.guard.back = {};
        D.guard.back.due = true;
        l.session = false;
    }
    if (!l.plug && D.guard.plug) D.fcWatch = 0u;
    l.newTemp = l.newCurr = D.readAt != D.sawAt;
    D.sawAt = D.readAt;
    l.iclUa = D.supply.iclUa;
    if (W.plugCap == 0u && (l.iclUa < 0 || l.iclUa > opd2515_plug::kHotIclUa)) l.iclUa = opd2515_plug::kHotIclUa;
    l.iclUa = blindIcl(D.guard.back, l.plug, W.plugRead, l.iclUa, l.now);
    l.vbusMv = D.vbusMv;
    l.vbusAt = D.vbusAt;
    sample(l.s);
    (void)guardStep(D.guard, l);
    const GiveStep step = giveBack(D.guard, l, [](uint32_t prop, int32_t val) { tell(prop, val); });
    D.waitVbus = step == kGiveSay || step == kGiveWait;
    if (step == kGiveSay) D.next = now() + 200u;
    for (unsigned i = 0u; i < kSettings; ++i) {
        if (!guardDue(D.guard, i, l.session, l.now)) continue;
        tell(settingProp(i), D.guard.k[i].want);
        keepSent(D.guard.k[i], l.now);
    }
}

static void driverRound() {
    D.readAt = now();
    D.centiC = W.centiC;
    D.tempOk = !(W.tempOddUnderPumps && D.pumps != 0u);
    D.ibatMa = pumpedMa() != 0u ? static_cast<int32_t>(2u * pumpedMa()) : (W.vbus && W.fw[kPropIclOrSusp] != 0) ? 1500 : -500;
    if (!W.vbus && D.online) opd2515_guard::supplyGone(D.supply);
    D.online = W.vbus;
    const bool fast = (D.fcActive | D.fcWatch | D.inputHeld) != 0u;
    if (D.kept || D.waitVbus || D.anew || !fast || D.online != D.wasOnline || now() - D.wholeAt >= 5000u) {
        D.anew = false;
        D.wholeAt = D.vbusAt = now();
        D.vbusMv = W.vbus ? static_cast<int32_t>(W.mv) : 0;
        D.wasOnline = D.online;
        D.kept = (opd2515_fastchg_note_vbus(D.online ? 1 : 0, W.contact != -2 ? W.contact : W.in ? 1 : 0) & kOpdFastChgHold) != 0u;
    }
    guardCharger();
    D.next = now() + (D.kept || D.waitVbus ? 200u : fast ? 500u : D.wasOnline ? 5000u : 20000u);
}

static void answered(const World::Msg &m) {
    using namespace opd2515_guard;
    const int32_t res = static_cast<int32_t>(m.prop) == W.refuse ? -22 : 0;
    bool guards = false;
    for (unsigned i = 0u; i < kSettings; ++i) {
        if (m.prop != settingProp(i) || D.guard.k[i].sentAt == 0u || D.guard.k[i].known) continue;
        (void)keepAnswer(D.guard.k[i], res);
        guards = true;
    }
    if (!setAnswerFor(D.want, m.prop, guards)) return;
    D.setRes = res;
    D.want = kNoSetProp;
    D.setSeq++;
}

static void firmware() {
    for (size_t i = 0u; i < W.answers.size();) {
        if (now() < W.answers[i].at) { ++i; continue; }
        const World::Msg m = W.answers[i];
        W.answers.erase(W.answers.begin() + static_cast<ptrdiff_t>(i));
        answered(m);
    }
    if (W.getAt != 0u && now() >= W.getAt) {
        W.getAt = 0u;
        const bool pd = W.kind == kPdFixed || W.kind == kPdPps;
        D.getProp = W.getProp;
        D.getVal = W.getProp == kPropChgType ? (!W.vbus ? 0 : pd ? 6 : 2) : W.getProp < 128u ? W.fw[W.getProp] : 0;
        D.getSeq++;
    }
    if (W.pdoAt != 0u && now() >= W.pdoAt) { W.pdoAt = 0u; D.pdoSeq++; }
}

static void charger() {
    if (W.awayAt != 0u && now() >= W.awayAt) {
        W.awayAt = 0u;
        W.vbus = false;
        W.falls++;
        W.mv = 5000u;
        W.mvNext = 0u;
        if (!D.kept && (D.fcActive | D.fcWatch) == 0u) D.next = now() + 20u;                    // the firmware tells of it
    }
    if (W.backAt != 0u && now() >= W.backAt) {
        W.backAt = 0u;
        W.vbus = W.in;
        if (!D.kept && D.fcActive == 0u) D.next = now() + 20u;
    }
    if (W.mvNext != 0u && now() >= W.mvAt) {
        W.mv = W.mvNext;
        if (W.mv > W.mvMost) W.mvMost = W.mv;
        W.mvNext = 0u;
        if (W.mv > 5000u && W.fallsAfter9 != 0u) { W.awayAt = now() + W.fallsAfter9; W.backAt = W.awayAt + 1000u; }
    }
    // A session, as the adapter sees it: D+/D- go to the pump and come back.
    const bool session = gFc.sessionActive != 0u;
    if (session && !W.sessionWas) { W.sessions++; W.ufcsWas = false; }
    if (!session && W.sessionWas) {
        if (W.kind != kPdPps) W.mv = 5000u;
        if (W.awayAfterSession != 0u && W.vbus) { W.awayAt = now() + 300u; W.backAt = W.awayAt + W.awayAfterSession; }
    }
    W.sessionWas = session;
}

static void pumps() {
    if (pumpOn(kMaster) || pumpOn(kSlave)) W.enableMs++;
    for (unsigned c = kMaster; c <= kSlave; ++c) {
        if (!pumpOn(c) || (W.r[c][kScRegCtrl2Wdt] & 7u) != 3u || now() - W.fedAt[c] <= 1000u) continue;
        W.r[c][kScRegChgCtrl] &= 0x7fu;                                     // their own watchdog, 1 s
        W.watchdogs++;
    }
}

// The questions of an OPPO adapter up to charging, then one for the battery's voltage every 46 ms.
static uint8_t voocQuestion() {
    const auto frame = [](unsigned m) { return static_cast<uint8_t>((4u << 5) | ((m & 15u) << 1)); };
    const uint32_t s = W.step++;
    if (s == 0u) return frame(4u);
    if (s == 1u) return frame(12u);
    if (s == 2u) return frame(0u);
    if (s <= 6u) return frame(gFc.fsm.codeIdLocal >> (4u * (6u - s)));     // its half of the identification
    if (s == 7u) return frame(5u);
    if (s <= 9u) return frame(s == 8u ? 2u : 4u);                          // model 0x24
    if (s == 10u) return frame(13u);
    if (s <= 16u) return frame(1u);
    if (s == 17u) return frame(4u);
    if (s == 18u) { W.mv = 2u * static_cast<uint32_t>(W.vbatMv) + 150u; return frame(2u); }
    if (!pumpOn(kMaster)) return frame(2u);
    return (gFc.fsm.sentCurrLevel == 0u || gFc.fsm.adjustState == 1u) ? frame(3u) : frame(1u);
}
static void vooc() {
    uint8_t *r = W.r[kMaster];
    if (W.kind != kVooc || !W.vbus || r[kScRegVoocCtrl] != 0x81u || (W.r[kSwitch][kWasRegSwSelect] & 0x80u) == 0u || now() < W.frameAt) return;
    W.frameAt = now() + 46u;
    W.frames++;
    r[kScRegVoocRxData] = voocQuestion();
    r[kScRegVoocFlag] = kVoocFlagRxStart | kVoocFlagRxDone;
    W.pinFired = true;
    if (gIrq != nullptr && !gIrqMasked) gIrq(nullptr);
}

static void tick() {
    for (size_t i = 0u; i < W.plans.size();) {
        if (now() < W.plans[i].first) { ++i; continue; }
        const std::function<void()> f = W.plans[i].second;
        W.plans.erase(W.plans.begin() + static_cast<ptrdiff_t>(i));
        f();
    }
    charger();
    pumps();
    vooc();
    if (D.dead) return;
    firmware();
    if (D.guardReq != 0u) { D.guardReq = 0u; guardCharger(); }
    if (now() >= D.next) driverRound();
}

// ---- The tests ----
static void begin(Adapter kind) {
    pass(1000000u);
    W = World{};
    D = Driver{};
    gFc = FastChgState{};
    gPumpIrq = PumpIrq{};
    gLockCount = 0u;
    W.kind = kind;
    W.r[kSwitch][kWasRegSwEnable] = kWasEnDefault;
    W.r[kSwitch][kWasRegSwSelect] = kWasSelUsb;
    W.fw[kPropIclOrSusp] = -1;
    opd2515_fastchg_init();
}
// The thread runs so long. The end is the ordinary one: fast charging is switched off.
static uint32_t gSilence = 0u;                                          // the longest one of a healthy thread with the input off
static void run(uint64_t seconds) {
    setArmedLevel(61u);
    at(seconds * 1000u, [] { setArmedLevel(0u); });
    svoocWorkerEntry(nullptr, 0);
    pass(3000000u);                                                        // the battery driver does its part
    if (W.hungAt == 0u && gFc.quiet.most > gSilence) gSilence = gFc.quiet.most;
    if (gSay) printf("  -- %u sessions, 9 V asked for %u times, VBUS away %u times\n", W.sessions, W.asked9, W.falls);
}
static bool logHas(const char *what) {
    static char log[kTraceCap + 1u];
    memcpy(log, gFc.traceBuf, gFc.traceLen);
    log[gFc.traceLen] = '\0';
    return strstr(log, what) != nullptr;
}

// Counts are all compared before the test ends: they belong together.
static unsigned gWrong = 0u;
static void same(const char *what, uint32_t got, uint32_t want) {
    if (got == want) return;
    gWrong++;
    printf("%s: %u, wanted %u\n", what, got, want);
}

// Everything in order: the model's adapters get the thread to charge, and it stops when told.
static void testCharges() {
    begin(kVooc);
    uint32_t ma = 0u;
    at(60000u, [&] { ma = pumpedMa(); });
    run(90);
    assert(W.sessions == 1u && ma >= 2000u && W.watchdogs == 0u);
    assert(W.fw[kPropIclOrSusp] == -1 && W.fw[kPropCpWorkStart] == 0 && !pumpOn(kMaster) && !pumpOn(kSlave));
    assert((W.r[kSwitch][kWasRegSwSelect] & 0x80u) == 0u && logHas("worker exited"));

    begin(kPdPps);
    ma = 0u;
    at(60000u, [&] { ma = pumpedMa(); });
    run(90);
    assert(W.sessions == 1u && ma >= 2000u && W.watchdogs == 0u && W.mv == 5000u && W.fw[kPropIclOrSusp] == -1);

    begin(kPdFixed);
    uint32_t mv = 0u;
    int32_t icl = 0;
    at(60000u, [&] { mv = W.mv; icl = W.fw[kPropIclOrSusp]; });
    run(90);
    assert(W.asked9 == 1u && mv == 9000u && icl == 2000000 && W.mv == 5000u);
}

// A fault is repeated only so often, also when the adapter takes VBUS away for a second after each session (seen on the tablet; the stock
// driver's state_keep.c counts these returns for that reason): that is no unplugging.
static void testFaultsAreCounted() {
    // The charger's input is never confirmed as off: three times, then not before the plug is pulled.
    begin(kVooc);
    W.awayAfterSession = 1200u;
    W.refuse = static_cast<int32_t>(kPropIclOrSusp);
    run(3600);
    same("sessions with the input on, in an hour", W.sessions, opd2515_watch::kRestTimes);

    // The battery's temperature makes no sense as soon as the pumps run.
    begin(kVooc);
    W.awayAfterSession = 1200u;
    W.tempOddUnderPumps = true;
    run(3600);
    same("sessions with an odd temperature, in an hour", W.sessions, opd2515_watch::kRestTimes);

    // A wall charger that knows neither SuperVOOC nor UFCS, and restarts whenever somebody plays with D+/D-.
    begin(kPlain);
    W.awayAfterSession = 1200u;
    run(3600);
    same("sessions with a charger that answers nothing, in an hour", W.sessions, kMaxNoHandshakeRetries + kUfcsMaxFails);
    same("over UFCS", W.ufcs, kUfcsMaxFails);

    // One whose cable SuperVOOC has called bad, and that answers nothing over UFCS.
    begin(kPlain);
    W.awayAfterSession = 1200u;
    gFc.badCable = 1u;
    run(3600);
    same("UFCS sessions that never charge, in an hour", W.ufcs, kUfcsMaxFails);
    // A PD charger that falls over two and a half seconds after it was asked for 9 V.
    begin(kPdFixed);
    W.fallsAfter9 = 2500u;
    uint32_t mv = 0u;
    at(3599000u, [&] { mv = W.mv; });
    run(3600);
    same("9 V asked for, in an hour", W.asked9, kPdLowTimes);
    same("and then it stays at", mv, 5000u);
}

// The firmware does what it is told at once, but its answer takes longer than the thread waits (the stock driver gives it 2.5 s). What was asked
// for counts all the same: the voltage has to come down again when something gets hot.
static void testLateAnswers() {
    const uint32_t late[4] = { 20u, 350u, 1200u, 2400u };
    for (uint32_t ms : late) {
        begin(kPdFixed);
        W.answerMs = ms;
        uint32_t up = 0u, down = 0u;
        at(8000u, [&] { up = W.mv; W.plugCap = 0u; });                  // the USB socket is too hot for more than 5 V
        at(16000u, [&] { down = W.mv; });
        run(20);
        same("9 V", up, 9000u);
        same("back to 5 V because of a hot socket", down, 5000u);
        same("9 V asked for", W.asked9, 1u);
    }
    // The request gets lost, always: the voltage never comes, and it is not asked for without end.
    begin(kPdFixed);
    W.lose = kPropFixedPdMv;
    W.loseTimes = ~0u;
    run(3600);
    same("9 V asked for in vain, in an hour", W.asked9, kPdLowTimes);
    // PPS: the adapter is at 8 V when the thread gives up, and the way back gets lost three times.
    begin(kPdPps);
    W.answerMs = 1200u;
    W.lose = kPropFixedPdMv;
    W.loseTimes = 3u;
    W.only5 = true;                                                     // no 9 V afterwards that would hide it
    uint32_t end = 0u;
    at(30000u, [&] { end = W.mv; });
    run(40);
    assert(W.mvMost > 7000u && W.loseTimes == 0u);
    same("after PPS without answers", end, 5000u);
}

// At the end of a session the firmware has to know that the pumps are over, before the charger's input comes back.
static void testPumpsAreOver() {
    for (uint32_t lost = 0u; lost < 3u; ++lost) {
        begin(kVooc);
        size_t from = 0u;
        at(15000u, [&] { W.lose = kPropCpWorkStart; W.loseTimes = lost; from = W.said.size(); });
        run(16);
        uint32_t told = 0u, input = 0u, toldFirst = 0u;
        for (size_t i = from; i < W.said.size(); ++i) {
            if (W.said[i].prop == kPropCpWorkStart && W.said[i].val == 0) told++;
            if (W.said[i].prop == kPropIclOrSusp && W.said[i].val != 0 && input++ == 0u) toldFirst = told;
        }
        same("told that the pumps are over", told, lost == 0u ? 1u : 2u);
        same("before the input came back", toldFirst, told);
        same("the firmware believes that they work", static_cast<uint32_t>(W.fw[kPropCpWorkStart]), lost < 2u ? 0u : 1u);
        same("the input is on", input, 1u);
        assert(logHas("'the pumps are over' NOT CONFIRMED") == (lost == 2u));
    }
}

// Switched off while the thread is still finding out what is plugged in: no session begins any more.
static void testOffIsOff() {
    unsigned before = 0u;
    for (uint32_t ms = 0u; ms < 100u; ++ms) {
        begin(kVooc);
        uint32_t had = 0u;
        at(ms, [&] { setArmedLevel(0u); had = W.sessions; });
        run(3);
        same("sessions after fast charging was switched off", W.sessions, had);
        before += had == 0u ? 1u : 0u;
    }
    assert(before > 10u && before < 100u);
}

// The kernel before this one died in a session: the switch keeps its position through the restart.
static void testRouteAtStart() {
    begin(kPlain);
    W.vbus = W.in = false;
    W.r[kSwitch][kWasRegSwSelect] = 0xe0u;                             // D+/D- at the pump, and DisplayPort's own bits, which stay
    uint8_t sel = 0u;
    at(1000u, [&] { sel = W.r[kSwitch][kWasRegSwSelect]; });
    run(2);
    same("the switch, D+/D- back at USB", sel, 0x60u | kWasSelUsb);
    assert(logHas("D+/D- were still at the pump: back to USB"));
    begin(kPlain);                                                     // as usual: nothing is written
    W.vbus = W.in = false;
    W.r[kSwitch][kWasRegSwEnable] = 0x55u;
    run(2);
    same("a switch that is right is left alone", W.r[kSwitch][kWasRegSwEnable], 0x55u);
    assert(!logHas("D+/D-"));
}

// The kernel before this one died in a session: pumps, says the firmware, the charger is at 9 V, the input is off.
static void testAfterADeadKernel() {
    const uint32_t slow[3] = { 200u, 1200u, 5000u };
    for (uint32_t ms : slow) {
        begin(kPdFixed);
        W.fw[kPropCpWorkStart] = 1;
        W.fw[kPropIclOrSusp] = 0;
        W.mv = 9000u;
        W.slowMs = ms;
        W.plugRead = false;
        opd2515_guard::guardAnew(D.guard);
        run(20);
        size_t pumps = 0u, down = 0u, input = 0u, up = 0u;             // where in the list of what the firmware was told, first time
        for (size_t i = W.said.size(); i-- > 0u;) {
            const World::Said &s = W.said[i];
            if (s.prop == kPropCpWorkStart && s.val == 0) pumps = i + 1u;
            if (s.prop == kPropFixedPdMv && s.val == 5000) down = i + 1u;
            if (s.prop == kPropFixedPdMv && s.val == 9000) up = i + 1u;
            if (s.prop == kPropIclOrSusp && s.val != 0) input = i + 1u;
        }
        assert(pumps != 0u && pumps < down && down < input && input < up);   // and 9 V are agreed only then
        const World::Said &first = W.said[input - 1u];
        const uint64_t waited = first.at - W.said[down - 1u].at;
        same("the first input current with a socket that nobody has read", static_cast<uint32_t>(first.val), 1000000u);
        assert(ms > 2000u ? first.mv == 9000u && waited >= 2000u && waited <= 2300u : first.mv == 5000u && waited >= ms && waited <= ms + 300u);
        assert(W.fw[kPropIclOrSusp] == -1 && W.fw[kPropCpWorkStart] == 0);
    }
}

// The charging thread stands still in the middle of a session. The battery driver finds out and takes the charger back, in the order in which a
// session ends; the thread, should it come back, begins nothing any more.
struct Hang { const char *what; Adapter kind; uint32_t at, ms; Where where; bool asks; };
static void hangs(const Hang &h) {
    begin(h.kind);
    W.hangAt = now() + h.at;
    W.hangMs = h.ms;
    W.hangWhere = h.where;
    uint32_t enables = 0u, sessions = 0u, enableMs = 0u, pumpsAfter = 1u;
    size_t from = 0u;
    at(h.at + 5000u, [&] {                                             // the pumps have looked after themselves by now
        enables = W.enables; sessions = W.sessions; from = W.said.size(); enableMs = W.enableMs;
        pumpsAfter = pumpOn(kMaster) || pumpOn(kSlave) ? 1u : 0u;
        same(h.what, D.inputHeld, 1u);
        assert(W.hungAt != 0u && W.fw[kPropIclOrSusp] == 0 && W.fw[kPropCpWorkStart] == 1);
        assert(h.where != kAsking || gFc.soccpLock->held);
    });
    uint32_t again = 0u;
    if (h.asks) for (uint32_t s = 1u; s < 40u; s += 3u) {              // somebody reads the diagnosis all the time
        at(h.at + 1000u * s, [&] {
            gConsoleAsks = true;
            sysctl_req req = { 1u, 0u };
            if (gFc.soccpLock->held && gFc.revoked == 0u) { gConsoleAsks = false; return; }   // it waits behind the thread
            const uint64_t t = now();
            if (gFc.revoked != 0u) assert(opd2515_fastchg_handle_s6_cmd("chg soccp 7") == 1 && now() - t < 300u);
            assert(sysctlFastChgDiag(nullptr, nullptr, 0, &req) == 0 && now() - t < 6000u);
            again += strstr(gOut, "revoked=1") != nullptr ? 1u : 0u;
            gConsoleAsks = false;
        });
    }
    const unsigned started = gThreadsStarted;
    run((h.at + h.ms) / 1000u + 60u);
    same(h.what, now() < W.hungAt + h.ms + 10000u ? 1u : 0u, 1u);      // the thread has ended by itself
    setArmedLevel(0u);
    setArmedLevel(61u);
    pass(60000000u);
    same(h.what, pumpsAfter, 0u);
    size_t pumps = 0u, down = 0u, input = 0u;
    for (size_t i = from; i < W.said.size(); ++i) {
        const World::Said &s = W.said[i];
        if (s.prop == kPropCpWorkStart && s.val == 0 && pumps == 0u) pumps = i + 1u;
        if (s.prop == kPropFixedPdMv && s.val == 5000 && down == 0u) down = i + 1u;
        if (s.prop == kPropIclOrSusp && s.val != 0 && input == 0u) input = i + 1u;
        assert(s.prop != kPropCpWorkStart || s.val == 0);
        assert(s.prop != kPropFixedPdMv || s.val == 5000);
        assert(s.prop != kPropPpsVoltMv);
        assert(s.prop != kPropIclOrSusp || s.val != 0);                // and it is not taken away again
    }
    assert(pumps != 0u && pumps < down && down < input);
    const uint64_t noticed = W.said[pumps - 1u].at - W.hungAt, back = W.said[input - 1u].at - W.said[pumps - 1u].at;
    if (noticed < 10000u || noticed > 12500u || back > 2300u || (W.said[input - 1u].mv > 6000u && back < 2000u)) {
        gWrong++;
        printf("%s: noticed after %u ms, input back after %u ms at %u mV\n", h.what, static_cast<unsigned>(noticed), static_cast<unsigned>(back), W.said[input - 1u].mv);
    }
    // The thread has come back.
    assert(logHas("THE CHARGING THREAD HANGS") && logHas("worker exited") && logHas("nothing until a restart"));
    same(h.what, W.sessions, sessions);
    same(h.what, gThreadsStarted, started + 1u);
    assert(!pumpOn(kMaster) && !pumpOn(kSlave) && (W.r[kSwitch][kWasRegSwSelect] & 0x80u) == 0u);
    assert(W.fw[kPropIclOrSusp] == -1 && W.fw[kPropCpWorkStart] == 0 && D.inputHeld == 0u);
    if (h.where == kAnywhere || h.where == kAsking) assert(logHas("teardown: user-off"));                     // at the first look
    if (h.where == kBeforePump) assert(W.enables == enables + 1u && W.enableMs <= enableMs + 2u && logHas("off again"));   // it was about to do just that
    else assert(W.enables == enables && W.enableMs == enableMs);
    if (h.asks) assert(again >= 5u);
}
static void testHangs() {
    const Hang all[] = {
        { "hangs in SuperVOOC", kVooc, 20000u, 60000u, kAnywhere, false },
        { "hangs in SuperVOOC, read meanwhile", kVooc, 20000u, 60000u, kAnywhere, true },
        { "hangs in PPS", kPdPps, 20000u, 60000u, kAnywhere, false },
        { "hangs in PPS, asking the firmware", kPdPps, 20000u, 60000u, kAsking, true },
        { "hangs before the master pump, SuperVOOC", kVooc, 1u, 30000u, kBeforePump, false },
        { "hangs before the master pump, PPS", kPdPps, 1u, 30000u, kBeforePump, false },
        { "hangs before the slave pump, SuperVOOC", kVooc, 1u, 30000u, kSlaveSetup, false },
        { "hangs before the slave pump, PPS", kPdPps, 1u, 30000u, kSlaveSetup, false },
    };
    for (const Hang &h : all) hangs(h);
    // Nine seconds, and a silence that nobody waits for: the thread goes on.
    begin(kVooc);
    W.hangAt = now() + 20000u;
    W.hangMs = 9000u;
    run(60);
    same("after nine seconds", gFc.revoked, 0u);
    same("sessions after nine seconds", W.sessions, 2u);
    begin(kPlain);
    W.hangAt = now() + 100000u;
    W.hangMs = 60000u;
    run(200);
    same("nothing is held", gFc.revoked, 0u);
    // Taken away, and the thread is somewhere in between: no voltage, not the input again, and a sleep does not wait for it.
    begin(kPdPps);
    gFc.worker = current_thread();
    gFc.revoked = gFc.workerRunning = 1u;
    const size_t said = W.said.size();
    const uint64_t t = now();
    assert(!directAsk(nullptr, 8000u, 3000u) && opd2515_fastchg_sleep(1) == 0 && now() == t);
    holdBuck();
    assert(W.said.size() == said && D.inputHeld == 0u && !gFc.buckSuspended);
}

// The other way round: the battery driver's loop hangs in the middle of a session. The values get old, the thread ends the session, and gives the
// input back itself: 1 A to run the tablet, nothing for a battery that nobody reads any more.
static void testDriverHangs() {
    struct Case { const char *what; Adapter kind; uint32_t back; bool hotSocket, off; };   // back: the loop comes back after so many ms
    const Case cases[] = {
        { "the driver hangs in SuperVOOC", kVooc, 0u, false, false },
        { "the driver hangs in PPS", kPdPps, 0u, false, false },
        { "the driver hangs, a hot socket", kPdPps, 0u, true, false },
        { "the driver hangs, switched off", kVooc, 0u, false, true },
        { "the driver comes back", kPdPps, 60000u, false, false },
        { "the driver comes back in between", kPdPps, 16000u, false, false },
    };
    for (const Case &c : cases) {
        begin(c.kind);
        size_t from = 0u;
        at(20000u, [&] { D.dead = true; from = W.said.size(); same(c.what, D.inputHeld, 1u); });
        if (c.hotSocket) at(23000u, [&] { W.plugCap = 0u; });
        if (c.off) at(21000u, [&] { setArmedLevel(0u); });
        int32_t input = 0, output = 1, curr = 1, pumpsSaid = 1;
        const auto look = [&] { input = W.fw[kPropIclOrSusp]; output = W.fw[kPropOutputSusp]; curr = W.fw[kPropFcc]; pumpsSaid = W.fw[kPropCpWorkStart]; };
        at(50000u, look);
        if (c.back != 0u) at(20000u + c.back, [&] { D.dead = false; D.anew = true; D.next = now(); });
        run(c.back != 0u ? 120u : 60u);
        if (c.off) look();                                             // the thread has ended by then, and waited for this
        if (c.back == 0u || c.back > 30000u) {
            assert(input == (c.hotSocket ? 0 : 1000000) && output == 0 && curr == 0 && pumpsSaid == 0);
            assert(!pumpOn(kMaster) && !pumpOn(kSlave) && gFc.byHand >= 1u);
            uint64_t pumps = 0u, on = 0u;
            for (size_t i = from; i < W.said.size(); ++i) {
                if (W.said[i].prop == kPropCpWorkStart && W.said[i].val == 0 && pumps == 0u) pumps = W.said[i].at;
                if (W.said[i].prop == kPropIclOrSusp && W.said[i].val != 0 && on == 0u) { on = W.said[i].at; assert(W.said[i].mv < 6000u || c.kind == kVooc); }
            }
            assert(pumps != 0u && (c.hotSocket || on == pumps + 2000u));
        }
        if (c.back != 0u) {                                            // and everything is as if nothing had happened
            assert(W.sessions >= 2u && W.fw[kPropIclOrSusp] == -1 && W.fw[kPropOutputSusp] == 1 && W.fw[kPropFcc] == 3300000);
        }
        if (c.back == 0u) assert(W.sessions == 1u);
    }
}

// What is counted belongs to a plug. Pulled out, whatever the thread is doing at that moment, it is all forgotten.
static uint32_t countedFaults() { return gFc.sampleRest.times + gFc.ufcsFails + gFc.ppsFailStreak + gFc.noHsStreak + gFc.pdLow.times; }
static void pull(bool in) { W.in = W.vbus = in; W.mv = 5000u; W.mvNext = 0u; W.awayAt = W.backAt = 0u; if ((D.fcActive | D.fcWatch) == 0u && !D.kept) D.next = now() + 20u; }
static void pulledOut(const char *what, uint64_t ms, bool asleep, int contact, uint32_t wantSession) {
    at(ms, [=] {
        same(what, gFc.sessionActive, wantSession);                    // the test does pull it where it says
        gFc.sampleRest.times = gFc.ufcsFails = gFc.ppsFailStreak = gFc.noHsStreak = gFc.pdLow.times = 1u;
        if (asleep) { gFc.asleep = 1u; D.next = ~0ULL; }               // opd2515_fastchg_sleep; the battery driver sleeps as well
        else { W.contact = contact; pull(false); }
    });
    if (asleep) {
        at(ms + 500u, [] { W.in = W.vbus = false; W.mv = 5000u; });
        at(ms + 60000u, [] { gFc.asleep = 0u; D.anew = true; D.next = now(); });
    }
    const uint64_t later = ms + (asleep ? 60000u : 0u);
    at(later + 4500u, [=] { same(what, countedFaults(), 0u); same(what, gFc.plug.unplugs, 1u); });
    at(later + 5000u, [] { W.contact = -2; pull(true); });
    run(later / 1000u + 30u);
}
static void testUnplugging() {
    begin(kVooc);
    pulledOut("in a session", 20000u, false, -2, 1u);
    assert(W.sessions == 2u);                                          // and the next plug begins with one
    begin(kVooc);
    pulledOut("in a session, the contact sticks", 20000u, false, 1, 1u);
    begin(kVooc);
    pulledOut("in a session, the contact is not known", 20000u, false, -1, 1u);
    begin(kPdPps);
    pulledOut("in a PPS session", 20000u, false, -2, 1u);
    begin(kPdFixed);
    pulledOut("at 9 V", 20000u, false, -2, 0u);
    begin(kPlain);
    pulledOut("from a charger that answers nothing", 60000u, false, -2, 0u);
    begin(kVooc);
    pulledOut("asleep", 20000u, true, -2, 1u);
    assert(W.sessions == 2u);
    // Too warm: the thread waits for 15 s after the session.
    begin(kVooc);
    at(20000u, [] { W.centiC = 4600; });
    at(24000u, [] { assert(gFc.gate.overTempLocked); });
    pulledOut("too warm", 25000u, false, -2, 0u);
    // The three seconds after a session.
    begin(kVooc);
    at(20000u, [] { W.tempOddUnderPumps = true; });
    pulledOut("in the pause", 21500u, false, -2, 0u);
}

int main(int argc, char **) {
    gSay = argc > 1;
    setvbuf(stdout, nullptr, _IONBF, 0u);
    testCharges();
    testFaultsAreCounted();
    testUnplugging();
    testLateAnswers();
    testPumpsAreOver();
    testOffIsOff();
    testRouteAtStart();
    testAfterADeadKernel();
    assert(gSilence < 1000u);
    testHangs();
    testDriverHangs();
    if (gWrong != 0u) return 1;
    puts("fastchg_worker_host_test: OK");
    return 0;
}
