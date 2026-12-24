// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515 / SM8845P): Strictly READ-ONLY PMIC-GLINK Battery IOPMPowerSource.
//
// Connects to SOCCP GLINK channel "PMIC_RTR_SOCCP_APPS" (verified from capture/live.dts),
// queries Qualcomm PMIC-GLINK BATTMGR (owner 32778 = 0x800a) strictly read-only (zero charger
// writes so OPPO VOOC/PMIC firmware remains untouched), and publishes native macOS MenuBar
// battery percentage, charging status, voltage, current, temperature, and adapter details.
//
// Build rule: compiled with __mod_init_func stripped; static init runs via preModLoad/postModLoad.
#ifndef OPD2515_BATTERY_POLL_HOST_TEST
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/clock.h>
#include <mach/kmod.h>
#include <string.h>

#include "Opd2515Rproc.h"
#include "Opd2515PowerProto.h"
#include "Opd2515AuxProto.h"
#include "Opd2515FastChgProto.h"
#include "Opd2515ChargeGuard.h"
#include "Opd2515PlugTemp.h"
#include "Opd2515FastChg.h"

extern "C" {
#include "Opd2515Usb.h"
#include <pexpert/pexpert.h>
void sm8845_usbcon_printf(const char *fmt, ...);
void sm8845_usbcon_register_reset_hook(void (*fn)(void));
void opd2515_buttons_show_plug(void);
int  opd2515_buttons_is_screen_off(void);
uint32_t opd2515_spmi_adc5_read_plug(int32_t outDeciC[2]);
void opd2515_battery_static_init(void) __asm__("__GLOBAL__sub_I_Opd2515Battery.cpp");
}

extern kmod_info_t g_kernel_kmod_info;

static volatile uint32_t gPretendBattery;   // s6 pm battery <0|1>
#endif

namespace {

constexpr uint32_t kBattmgrOwner    = 32778u; // 0x800a
constexpr uint32_t kTypeRequest     = 1u;
constexpr uint32_t kOpNotifyReq     = 0x04u;
constexpr uint32_t kOpNotification  = 0x07u;
constexpr uint32_t kOpBattGet       = 0x30u;
constexpr uint32_t kOpUsbGet        = 0x32u;
constexpr uint32_t kOpSoccpSet      = 0x300u; // Verified from oplus_chg_v2.ko (prop=5: 0=SUSPEND, -1=UNSUSPEND)
constexpr uint32_t kOpSoccpGet      = 0x301u; // Verified from oplus_chg_v2.ko battery_chg_probe

constexpr uint32_t kRingSlots       = 16u;
constexpr uint32_t kMaxMsg          = OPD2515_GLINK_MAX_MSG;
constexpr uint32_t kReqTimeoutMs    = 1500u;
constexpr uint32_t kMaxSendRetries  = 8u;
constexpr uint32_t kRefreshMs       = 5000u;
constexpr uint32_t kRestRefreshMs   = 20000u;   // on battery, as a Mac does it: a charger tells of itself, and every round wakes powerd and its listeners
constexpr uint32_t kFastRefreshMs   = 500u;     // while fast charging: the adapter is told the voltage, the stock driver reads it as often
constexpr uint32_t kKeptRefreshMs   = 200u;     // VBUS is away, the plug still in: back within 3 s or unplugged
constexpr uint32_t kFastFullEvery   = 10u;
constexpr uint32_t kPlugWatchMs     = 3000u;    // as often for this long after the charger side has said that something about the plug changed
#ifndef OPD2515_BATTERY_POLL_HOST_TEST
constexpr uint32_t kMaxGlinkOwners  = 4u;

static uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

// Publish at workloop callback boundaries. Sysctl readers never enter
// the workloop or read a partially advanced cursor/timer pair.
struct PollSnapshot {
    uint32_t up, cycles, cursor, inFlight, retryPending, scanning;
    uint32_t rxOk, rxErr, timeouts, sendErr, sendDrop;
    int32_t lastSendRc;
    uint32_t lastSendOp, lastSendProp;
    uint64_t lastProgressMs, lastFinishMs;
    uint32_t refreshFire, reqArm, reqFire, rxMismatch, recoverStall, chanDownCnt, chanUpCnt;
};
static PollSnapshot gPollSnapshot = {};
static uint32_t timerAddErr = 0, rxDrop = 0;

struct PmicGlinkOwnerSlot {
    uint32_t            owner;
    OpdPmicGlinkStateCb onState;
    OpdPmicGlinkRxCb    onRx;
    void               *ctx;
};

static PmicGlinkOwnerSlot gGlinkOwners[kMaxGlinkOwners] = {};
static volatile uint32_t  gGlinkOwnerLock = 0u;

static inline void glinkOwnerLock() {
    while (__atomic_exchange_n(&gGlinkOwnerLock, 1u, __ATOMIC_ACQUIRE) != 0u) {
        __asm__ volatile("yield" ::: "memory");
    }
}

static inline void glinkOwnerUnlock() {
    __atomic_store_n(&gGlinkOwnerLock, 0u, __ATOMIC_RELEASE);
}

static void notifyGlinkOwnersState(int up) {
    PmicGlinkOwnerSlot snap[kMaxGlinkOwners];
    glinkOwnerLock();
    memcpy(snap, gGlinkOwners, sizeof(snap));
    glinkOwnerUnlock();
    for (uint32_t i = 0; i < kMaxGlinkOwners; ++i) {
        if (snap[i].owner != 0u && snap[i].onState) {
            snap[i].onState(snap[i].ctx, up);
        }
    }
}

#endif

// SM8845P (Alor) / OPD2515 PMIC-GLINK BATTMGR property IDs (verified live via `rproc bat scan` on Boot #50)
enum BatProp : uint32_t {
    kPropStatus      = 0,  // 1=charging, 2=discharging, 3=not charging, 4=full
    kPropPresent     = 2,
    kPropCapacity    = 4,  // hundredths of a percent (e.g. 5239 -> 52.39%)
    kPropVoltNow     = 7,  // uV (e.g. 3915000 -> 3915 mV)
    kPropCurrNow     = 9,  // uA (discharge positive, e.g. 109000 -> -109 mA in macOS)
    kPropTemp        = 12, // hundredths of a degree C (e.g. 3300 -> 33.00 C)
    kPropCharge      = 14, // uAh remaining (e.g. 1833650 -> 1833 mAh)
    kPropCycles      = 15, // cycle count
    kPropFullDesign  = 16, // uAh design (e.g. 8152000 -> 8152 mAh)
    kPropFull        = 17, // uAh full (e.g. 3500000 -> 3500 mAh)
};

enum UsbProp : uint32_t {
    kUsbOnline       = 0,
    kUsbVoltNow      = 1,  // uV
    kUsbCurrNow      = 3,  // uA
    kUsbType         = 6,
};

constexpr uint32_t kPropPlugContact = 16u;   // SOCCP: 1 = the connector's own contact feels a plug
constexpr uint32_t kPropUsbIn       = 45u;   // SOCCP: 1 = there is VBUS (OPLUS_USB_IN_STATUS)
constexpr uint32_t kPropOemTemp     = 67u;   // SOCCP: the battery's temperature as the stock driver reads it (oplus_sm8350_get_batt_temp), 0.01 C

struct QuerySpec {
    uint32_t op;
    uint32_t prop;
};

constexpr QuerySpec kPollList[] = {
    { kOpBattGet, kPropStatus },     // [0]
    { kOpBattGet, kPropPresent },    // [1]
    { kOpBattGet, kPropCapacity },   // [2]
    { kOpBattGet, kPropVoltNow },    // [3]
    { kOpBattGet, kPropCurrNow },    // [4]
    { kOpBattGet, kPropTemp },       // [5]
    { kOpBattGet, kPropCharge },     // [6]
    { kOpBattGet, kPropCycles },     // [7]
    { kOpBattGet, kPropFullDesign }, // [8]
    { kOpBattGet, kPropFull },       // [9]
    { kOpUsbGet,  kUsbOnline },      // [10]
    { kOpUsbGet,  kUsbVoltNow },     // [11]
    { kOpUsbGet,  kUsbCurrNow },     // [12]
    { kOpUsbGet,  kUsbType },        // [13]
    { kOpSoccpGet, kPropPlugContact }, // [14]
    { kOpSoccpGet, kPropUsbIn },       // [15]
    { kOpSoccpGet, kPropOemTemp },     // [16]
};
constexpr unsigned kPollCount = sizeof(kPollList) / sizeof(kPollList[0]);
constexpr unsigned kIdxStatus = 0u, kIdxSoc = 2u, kIdxVolt = 3u, kIdxCurr = 4u, kIdxTemp = 5u, kIdxOnline = 10u, kIdxContact = 14u, kIdxUsbIn = 15u,
                   kIdxOemTemp = 16u;
constexpr uint32_t kPollAll = (1u << kPollCount) - 1u;
// What fast charging decides by (Opd2515BatteryWatch.h) and VBUS.
constexpr uint32_t kPollFast = (1u << kIdxSoc) | (1u << kIdxVolt) | (1u << kIdxCurr) | (1u << kIdxTemp) | (1u << kIdxOemTemp) | (1u << kIdxOnline);
constexpr uint32_t kPollPlug = (1u << kIdxStatus) | (1u << 4) | (1u << kIdxOnline) | (1u << kIdxContact) | (1u << kIdxUsbIn);

// Notifications of the charger side after which the stock driver looks at the plug at once (handle_notification in oplus_hal_adsp.c):
// USB status, OTG off, CID, Type-C state, plug-in interrupt, charger type known.
constexpr char kPackSerial[] = "OPD2515BATTERY0001";
constexpr uint32_t kPlugWoke = 0x100u;   // not a notification: the charge pump ended a sleep
static inline bool isPlugNews(uint32_t code) {
    return code == 0x32u || code == 0x51u || code == 0x53u || code == 0x55u || code == 0x57u || code == 0x58u;
}

static inline uint32_t le32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}
static inline void put32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

} // namespace

#ifndef OPD2515_BATTERY_POLL_HOST_TEST
// powerd reads the battery per pack and per bank and looks for these two objects every 250 ms while they are missing. This battery is one
// pack with one bank.
class AppleSmartBatteryPack : public IOService {
    OSDeclareDefaultStructors(AppleSmartBatteryPack)
};
OSDefineMetaClassAndStructors(AppleSmartBatteryPack, IOService)
class AppleSmartBatteryBank : public IOService {
    OSDeclareDefaultStructors(AppleSmartBatteryBank)
};
OSDefineMetaClassAndStructors(AppleSmartBatteryBank, IOService)

class Opd2515Battery : public IOPMPowerSource {
    OSDeclareDefaultStructors(Opd2515Battery)

    IOWorkLoop *wl = nullptr;
    IOTimerEventSource *reqTimer = nullptr;
    IOTimerEventSource *refreshTimer = nullptr;
    IOTimerEventSource *suspTimer = nullptr;
    IOInterruptEventSource *inbox = nullptr;
    IOSimpleLock *ringLock = nullptr;

    struct { uint32_t len; uint8_t data[kMaxMsg]; } ring[kRingSlots];
    uint8_t rxScratch[kMaxMsg];
    uint32_t ringHead = 0, ringCount = 0;

    OpdGlinkHandle *chan = nullptr;
    volatile uint32_t refreshReq = 0, plugLookReq = 0, probeSuspReq = 0, probeOutSuspReq = 0;
    volatile uint32_t chgSuspReqSec = 0, chgResumeReq = 0;
    volatile uint32_t chgLimitSetReq = 0, chgLimitReqEn = 0, chgLimitReqPct = 80u, chgLimitPaused = 0;
    volatile uint32_t oemGetReq = 0, oemGetProp = 0, oemGetPendingProp = 0xffffffffu;
    volatile uint32_t oemGetSeq = 0, oemSetSeq = 0, pdoSeq = 0;
    volatile int32_t  lastSoccpSetRes = -1;
    volatile uint32_t lastSoccpSetLen = 0;
    volatile uint32_t oemSetWant = opd2515_fastchg::kNoSetProp;   // the charging thread waits for the answer to this one
    struct OemSetItem { uint32_t prop; int32_t val; };
    static constexpr uint32_t kOemSetQCap = 8u;
    OemSetItem oemSetQ[kOemSetQCap];
    uint32_t oemSetHead = 0, oemSetCount = 0;
    volatile uint32_t pdoReq = 0;
    uint32_t pdoCache[opd2515_fastchg::kPpsMaxPdos];
    uint32_t pdoCount = 0, pdoVmax = 0, pdoImax = 0, pdoValid = 0;
    static constexpr uint32_t kSaidProps = 128u;    // printed last, per property
    int32_t soccpSaid[kSaidProps] = {};
    bool soccpSaidOnce[kSaidProps] = {};
    volatile uint32_t lastSoccpProp = 0xffffffffu;
    volatile int32_t  lastSoccpVal = 0, lastSoccpRes = -1;
    volatile uint32_t fcVbusMv = 0, fcIbusMa = 0;
    opd2515_aux::ChargeLimitState chgLimit = {};
    opd2515_guard::Guard guard = {};               // work loop only
    volatile uint32_t inputHeld = 0, goingToSleep = 0, guardReq = 0, byHand = 0;
    uint64_t guardSaw[2] = {};                     // the newest temperature and current it has seen
    opd2515_plug::Plug plug = {};                  // work loop only
    uint64_t plugReadAt = 0ULL;
    uint32_t plugFails = 0u;
    volatile uint64_t plugWord = 0ULL, plugSeenAt = 0ULL;   // for the charging thread
    uint32_t oddSets = 0;
#else
struct Opd2515Battery : BatteryPollFixture {
#endif
    volatile uint32_t chanUp = 0, chanChanged = 0;
    volatile uint32_t scanReq = 0;
    volatile uint32_t chgSuspActive = 0, fcActive = 0;   // both change how often the battery is read
    volatile uint32_t fcWatch = 0;    // the charging thread wants fresh values: a wall charger is there
    volatile uint32_t hotWatch = 0;   // the battery is near the temperature at which the tablet goes off, the socket is hot, or a session runs
    bool waitVbus = false;            // the charger was told to go back to 5 V (giveInputBack)
    volatile uint32_t pumpsOn = 0;    // the charge pumps run, the thermistor reads less
    opd2515_guard::Supply supply = { 0u, -1 };
    bool wasUp = false;
    bool published = false;

    // Poll state
    bool inFlight = false;
    bool retryPending = false;
    uint32_t retryCount = 0;
    uint64_t reqStartMs = 0;
    uint32_t cursor = kPollCount;
    uint32_t cycleMask = 0u;          // which of kPollList this cycle reads
    bool plugCycle = false;           // only the plug (kPollPlug)
    uint32_t fastCycles = 0u;
    bool cycleAgain = false;          // something happened during a cycle
    volatile uint32_t wholeAsked = 0u, wholeDone = 0u;   // rounds over all values: asked for, and the last one that began after it and is over
    uint32_t wholeCycle = 0u;
    bool wasOnline = false, kept = false;
    int32_t wasStatus = -1;
    uint64_t plugWatchUntil = 0ULL;   // nowMs
    uint64_t plugNewsAt = 0ULL;       // the first notification since the last change was told to macOS
    uint32_t plugNews = 0u;           // and which one
    int32_t vals[kPollCount];
    uint32_t validMask = 0;           // answered when last asked
    uint64_t goodAt[kPollCount] = {}; // when the value in vals came, 0 = none since the channel came up
    opd2515_watch::TempWatch tempWatch = {};
    int32_t watchCentiC = 0;
    bool watchTempOk = false;
    int32_t hotCentiC = 0;            // the hotter reading as it is, for the power-off
    bool hotOk = false;

    // Diagnostic scan state (`rproc bat scan`)
    bool scanning = false;
    uint32_t scanOp = kOpBattGet;
    uint32_t scanProp = 0;

    uint32_t rxTotal = 0, rxOk = 0, rxErr = 0, rxNotif = 0, timeouts = 0, cycles = 0;
    uint32_t sendErr = 0, sendDrop = 0, lastSendOp = 0, lastSendProp = 0;
    int32_t lastSendRc = 0;
    uint32_t reqArm = 0, reqFire = 0, refreshFire = 0, rxMismatch = 0, recoverStall = 0;
    uint32_t chanUpCnt = 0, chanDownCnt = 0;
    uint64_t lastProgressMs = 0, lastFinishMs = 0;

#ifndef OPD2515_BATTERY_POLL_HOST_TEST
    void publishPollSnapshot() const {
        glinkOwnerLock();
        gPollSnapshot = {wasUp, cycles, cursor, inFlight, retryPending, scanning,
                         rxOk, rxErr, timeouts, sendErr, sendDrop, lastSendRc, lastSendOp,
                         lastSendProp, lastProgressMs, lastFinishMs, refreshFire, reqArm,
                         reqFire, rxMismatch, recoverStall, chanDownCnt, chanUpCnt};
        glinkOwnerUnlock();
    }

#endif
    static void onState(void *ctx, int up) {
        auto *self = static_cast<Opd2515Battery *>(ctx);
        __atomic_store_n(&self->chanUp, up ? 1u : 0u, __ATOMIC_RELEASE);
        // Preserve a DOWN even if UP arrives before the workloop drains the inbox.
        __atomic_fetch_or(&self->chanChanged, up ? 1u : 2u, __ATOMIC_RELEASE);
        if (self->inbox) self->inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    void processPollRequests() {
        if (const uint32_t changes = __atomic_exchange_n(&chanChanged, 0u, __ATOMIC_ACQ_REL)) {
            if (changes & 2u) setChannelUp(false);
            setChannelUp(__atomic_load_n(&chanUp, __ATOMIC_ACQUIRE) != 0u);
        }
        if (__atomic_exchange_n(&scanReq, 0u, __ATOMIC_ACQ_REL)) startScan();
    }

#ifndef OPD2515_BATTERY_POLL_HOST_TEST
    static void onReceive(void *ctx, const uint8_t *data, uint32_t len) {
        auto *self = static_cast<Opd2515Battery *>(ctx);
        if (!self->ringLock) return;
        IOSimpleLockLock(self->ringLock);
        if (self->ringCount < kRingSlots && len <= kMaxMsg) {
            auto &s = self->ring[(self->ringHead + self->ringCount) % kRingSlots];
            memcpy(s.data, data, len);
            s.len = len;
            self->ringCount++;
        } else {
            __atomic_fetch_add(&rxDrop, 1u, __ATOMIC_RELAXED);
        }
        IOSimpleLockUnlock(self->ringLock);
        if (self->inbox) self->inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    static void onInbox(OSObject *owner, IOInterruptEventSource *, int) {
        if (auto *self = OSDynamicCast(Opd2515Battery, owner)) {
            self->processInbox();
            self->publishPollSnapshot();
        }
    }

    static void onReqTimeout(OSObject *owner, IOTimerEventSource *) {
        if (auto *self = OSDynamicCast(Opd2515Battery, owner)) {
            self->handleTimeout();
            self->publishPollSnapshot();
        }
    }

    static void onRefresh(OSObject *owner, IOTimerEventSource *) {
        if (auto *self = OSDynamicCast(Opd2515Battery, owner)) {
            self->refreshFire++;
            if (self->scanning) self->recoverOverdueRequest();
            else self->beginCycle(self->refreshMask());
            self->lookAtPlug();
            self->guardCharger();   // also when no answer comes any more
            self->publishPollSnapshot();
            self->refreshTimer->setTimeoutMS(self->refreshPeriod());
        }
    }

    static void onSuspTimeout(OSObject *owner, IOTimerEventSource *) {
        if (auto *self = OSDynamicCast(Opd2515Battery, owner)) {
            self->suspendCharger(false, "auto-timeout");
        }
    }

    // Running from the battery on request. The input itself: guardCharger.
    void suspendCharger(bool on, const char *reason) {
        const uint32_t was = __atomic_exchange_n(&chgSuspActive, on ? 1u : 0u, __ATOMIC_ACQ_REL);
        if (!on && suspTimer) suspTimer->cancelTimeout();
        if (was != (on ? 1u : 0u)) sm8845_usbcon_printf("\r\n[bat] INPUT_SUSPEND %s (%s)\r\n", on ? "ON" : "OFF", reason);
        guardCharger();
        if (refreshTimer) refreshTimer->setTimeoutMS(refreshPeriod());
    }

    void sendSetting(uint32_t prop, int32_t val) {
        uint8_t pkt[24] = {};
        opd2515_power::buildSoccpPropSetPkt(pkt, prop, val);
        (void)opd2515_glink_send(chan, pkt, sizeof(pkt));
    }

    // The USB socket's temperature, whenever something is plugged in: with a charger every 500 ms, otherwise every few seconds.
    __attribute__((noinline))
    void lookAtPlug() {
        using namespace opd2515_plug;
        opd2515_plug::Look l = {};
        l.now = nowMs();
        // Waiting for a converter that does not answer costs time. But not while a hot plug is to be followed.
        if (l.now - plugReadAt < (plugFails >= 10u && (!plug.tripped || plug.off) ? 10000u : 400u)) return;
        plugReadAt = l.now;
        l.there = (wasOnline || kept) && opd2515_usb_is_own_bus() == 0;
        l.battKnown = watchTempOk && sampleAge(kIdxTemp) <= opd2515_guard::kTempAgeMs;
        l.battDeciC = watchCentiC / 10;
        l.ibatMa = sampleAge(kIdxCurr) <= opd2515_guard::kTempAgeMs ? -vals[kIdxCurr] / 1000 : 0;
        if (l.there) {
            const uint32_t got = opd2515_spmi_adc5_read_plug(l.deciC);
            l.ok[0] = (got & 1u) != 0u;
            l.ok[1] = (got & 2u) != 0u;
            plugFails = got != 0u ? 0u : plugFails + 1u;
            l.now = nowMs();
        }
        const uint32_t had = (plug.ok[0] ? 1u : 0u) | (plug.ok[1] ? 2u : 0u);
        const uint32_t ev = step(plug, l);
        const uint32_t ok = (plug.ok[0] ? 1u : 0u) | (plug.ok[1] ? 2u : 0u);
        if (ev != 0u || (l.there && ok != had)) {
            sm8845_usbcon_printf("\r\n[bat] USB plug %d/%d C/10 (read %u), battery %d, %d mA: %s\r\n", plug.deciC[0], plug.deciC[1], ok, l.battDeciC, l.ibatMa,
                                 (ev & kEvOff) ? "HOT at 5 V too, input off" : (ev & kEvTrip) ? "HOT, back to 5 V" : (ev & kEvCool) ? "warm, 3 A at most"
                                 : (ev & kEvBackOne) ? "this contact cool for a minute, the other NOT READ: charging again, 3 A at most"
                                 : ev != 0u ? "cool again" : ok == 3u ? "read" : "NOT READ, 3 A at most");
            if (ev & (kEvTrip | kEvOff)) IOLog("opd2515 battery: the USB plug is hot (%d/%d C/10)\n", plug.deciC[0], plug.deciC[1]);
        }
        __atomic_store_n(&plugWord, static_cast<uint64_t>(static_cast<uint16_t>(plug.deciC[0])) | (static_cast<uint64_t>(static_cast<uint16_t>(plug.deciC[1])) << 16) |
                         (static_cast<uint64_t>(ok) << 32) | (plug.tripped ? 1ULL << 40 : 0ULL) | (plug.cooled ? 1ULL << 41 : 0ULL) | (plug.off ? 1ULL << 42 : 0ULL), __ATOMIC_RELEASE);
        __atomic_store_n(&plugSeenAt, plug.seenAt, __ATOMIC_RELEASE);
    }

    // What the battery needs, whoever is awake: Opd2515ChargeGuard.h.
    __attribute__((noinline))
    void guardCharger() {
        using namespace opd2515_guard;
        if (__atomic_exchange_n(&byHand, 0u, __ATOMIC_ACQ_REL) != 0u) {
            guardAnew(guard);
            sm8845_usbcon_printf("\r\n[bat] this loop is back: everything is set anew\r\n");
        }
        Opd2515BatteryTelemetry t = {};
        getTelemetry(&t);
        Look l = {};
        l.now = nowMs();
        l.plug = (wasOnline || kept) && opd2515_usb_is_own_bus() == 0;
        if (l.plug && !guard.plug) lookAtPlug();   // the socket before the charger gets its input
        l.wall = __atomic_load_n(&fcWatch, __ATOMIC_ACQUIRE) != 0u;
        l.screenOn = opd2515_buttons_is_screen_off() == 0;
        l.session = __atomic_load_n(&inputHeld, __ATOMIC_ACQUIRE) != 0u;
        if (opd2515_fastchg_hung(l.session ? 1 : 0) != 0) {
            takeBack();
            l.session = false;
        }
        l.userOff = __atomic_load_n(&chgSuspActive, __ATOMIC_ACQUIRE) != 0u;
        l.plugOff = plug.off;
        l.atLimit = chgLimit.paused;
        l.sleeping = __atomic_load_n(&goingToSleep, __ATOMIC_ACQUIRE) != 0u;
        if (!l.plug && guard.plug) __atomic_store_n(&fcWatch, 0u, __ATOMIC_RELEASE);   // the next plug need not be a wall charger
        l.newTemp = goodAt[kIdxTemp] != guardSaw[0];
        l.newCurr = goodAt[kIdxCurr] != guardSaw[1];
        guardSaw[0] = goodAt[kIdxTemp];
        guardSaw[1] = goodAt[kIdxCurr];
        l.iclUa = __atomic_load_n(&supply.iclUa, __ATOMIC_ACQUIRE);
        if (plug.tripped && (l.iclUa < 0 || l.iclUa > opd2515_plug::kHotIclUa)) l.iclUa = opd2515_plug::kHotIclUa;
        l.iclUa = blindIcl(guard.back, l.plug, plug.ok[0] || plug.ok[1], l.iclUa, l.now);
        l.vbusMv = t.vbusMv;
        l.vbusAt = t.vbusAtMs;
        l.s = t.watch;
        const uint32_t ev = guardStep(guard, l);
        giveInputBack(l);
        int32_t hotC = 0;
        const uint32_t near = (hotKnown(l.s, &hotC) && hotC >= kHotNearCentiC) || opd2515_plug::nearHot(plug) || l.session ? 1u : 0u;   // in a session the thread is watched
        if (near > hotWatch && refreshTimer) refreshTimer->setTimeoutMS(kFastRefreshMs);
        hotWatch = near;
        if (ev & kEvPowerOff) opd2515_thermal_battery_off(hotC);
        if (ev & kEvNoTemp) {
            sm8845_usbcon_printf("\r\n[bat] CHARGING STOPPED: no battery temperature (%d/%d raw, %u/%u ms old), input %s\r\n", t.batCentiC, l.s.oemCentiC,
                                 l.s.ageMs[opd2515_watch::kTemp], l.s.ageMs[opd2515_watch::kOemTemp], guard.k[kInput].want == 0 ? "off" : "on for the tablet");
            IOLog("opd2515 battery: no temperature reading, charging stopped\n");
        }
        if (ev & kEvTempBack) sm8845_usbcon_printf("\r\n[bat] battery temperature is back (%d): charging again\r\n", l.s.centiC);
        if (ev & kEvOdd) {
            oddSets++;
            sm8845_usbcon_printf("\r\n[bat] charged with %d mA against the settings: sent again (#%u)\r\n", l.s.ibatMa, oddSets);
        }
        sendSettings(l.session, l.now);
    }

    // The charging thread hangs with the charger's input off. Its pumps have stopped by themselves, a second after nobody looked at them any
    // more (their own watchdog). What it has left behind is put in order as after a kernel that died: giveInputBack.
    __attribute__((noinline))
    void takeBack() {
        __atomic_store_n(&inputHeld, 0u, __ATOMIC_SEQ_CST);
        __atomic_store_n(&pumpsOn, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&fcActive, 0u, __ATOMIC_RELEASE);
        opd2515_guard::supplyGone(supply);
        guard.back = {};
        guard.back.due = true;
        sm8845_usbcon_printf("\r\n[bat] THE CHARGING THREAD HANGS: the charger's input is taken back, no fast charging until a restart\r\n");
        IOLog("opd2515 battery: the charging thread hangs, no fast charging until a restart\n");
    }

    // At the first plug since the channel has come up, or after takeBack.
    __attribute__((noinline))
    void giveInputBack(const opd2515_guard::Look &l) {
        using namespace opd2515_guard;
        waitVbus = false;
        if (!wasUp || !chan) return;
        const uint64_t toldAt = guard.back.toldAt;
        const GiveStep step = giveBack(guard, l, [this](uint32_t prop, int32_t val) { sendSetting(prop, val); });
        waitVbus = step == kGiveSay || step == kGiveWait;
        if (step == kGiveSay && refreshTimer) refreshTimer->setTimeoutMS(kKeptRefreshMs);
        if (step == kGiveNow) sm8845_usbcon_printf("\r\n[bat] the charger gets its input back: VBUS %d mV after %u ms\r\n", l.vbusMv, static_cast<uint32_t>(l.now - toldAt));
    }

    __attribute__((noinline))
    void sendSettings(bool session, uint64_t now) {
        using namespace opd2515_guard;
        if (!wasUp || !chan) return;
        for (unsigned i = 0u; i < kSettings; ++i) {
            if (!guardDue(guard, i, session, now)) continue;
            Keep &k = guard.k[i];
            sendSetting(settingProp(i), k.want);
            keepSent(k, now);
            if (k.tries == 1u || k.tries == kKeepTries) sm8845_usbcon_printf("[bat] charger setting %u = %d%s\r\n", settingProp(i), k.want, k.tries == 1u ? "" : ": NOT CONFIRMED, asking on");
        }
    }

    // A reply of the short kind does not say for what: then it is for the oldest one that waits. False: none of these.
    bool settingAnswered(uint32_t prop, int32_t res) {
        using namespace opd2515_guard;
        Keep *k = nullptr;
        for (unsigned i = 0u; i < kSettings; ++i) {
            Keep &c = guard.k[i];
            if (c.sentAt == 0u || c.known) continue;
            if (prop == settingProp(i)) { k = &c; break; }
            if (prop == 0u && (k == nullptr || c.sentAt < k->sentAt)) k = &c;
        }
        if (k && keepAnswer(*k, res))
            sm8845_usbcon_printf("[bat] charger setting %u = %d: REFUSED (%d) %u times, asking every %u s\r\n", settingProp(static_cast<unsigned>(k - guard.k)), k->sent, res,
                                 k->refused, keepPauseMs(*k) / 1000u);
        return k != nullptr;
    }

    // The switch itself: guardCharger.
    void evalChargeLimitLocked(bool ext, uint32_t socPct) {
        const bool known = sampleAge(kIdxSoc) <= 3u * kRestRefreshMs;   // one lost answer is no reason to charge on
        const auto act = opd2515_aux::chargeLimitEval(chgLimit, known, ext, socPct, __atomic_load_n(&chgSuspActive, __ATOMIC_ACQUIRE) != 0u);
        __atomic_store_n(&chgLimitPaused, chgLimit.paused ? 1u : 0u, __ATOMIC_RELEASE);
        if (act != opd2515_aux::kChgActionNone)
            sm8845_usbcon_printf("\r\n[bat] CHARGE_LIMIT %s at %u%%\r\n", act == opd2515_aux::kChgActionPause ? "PAUSED" : "RESUMED", socPct);
    }

#endif

    void sendPropGet(uint32_t op, uint32_t prop) {
        uint8_t pkt[24];
        put32(pkt + 0,  kBattmgrOwner);
        put32(pkt + 4,  kTypeRequest);
        put32(pkt + 8,  op);
        put32(pkt + 12, 0u); // battery 0
        put32(pkt + 16, prop);
        put32(pkt + 20, 0u);
        const int rc = opd2515_glink_send(chan, pkt, sizeof(pkt));
        reqStartMs = nowMs();
        if (rc == 0) {
            inFlight = true;
            retryPending = false;
            retryCount = 0;
            reqArm++;
            reqTimer->setTimeoutMS(kReqTimeoutMs);
            return;
        }

        // Nothing went on the wire. Preserve the last sample, especially
        // SOC and USB-online used by the charge-limit pause latch.
        sendErr++;
        lastSendRc = rc;
        lastSendOp = op;
        lastSendProp = prop;
        inFlight = false;
        retryPending = true;
        if (++retryCount < kMaxSendRetries) {
            reqTimer->setTimeoutMS(50u << (retryCount < 4u ? retryCount - 1u : 3u));
            return;
        }
        sendDrop++;
        retryCount = 0;
        if (scanning) {
            scanProp++;
        } else {
            ++cursor;
            skipUnread();
            if (cursor == kPollCount) {
                retryPending = false;
                return; // leave the cached sample untouched until the next cycle
            }
        }
        reqTimer->setTimeoutMS(200u); // advance asynchronously even on a full queue
    }

    void sendEnableNotif() {
        uint8_t pkt[28];
        put32(pkt + 0,  kBattmgrOwner);
        put32(pkt + 4,  kTypeRequest);
        put32(pkt + 8,  kOpNotifyReq);
        put32(pkt + 12, 0u);
        put32(pkt + 16, 0u);
        put32(pkt + 20, 1u);
        put32(pkt + 24, 100u);
        opd2515_glink_send(chan, pkt, sizeof(pkt));
    }

    bool fastPace() const { return (__atomic_load_n(&fcActive, __ATOMIC_ACQUIRE) | __atomic_load_n(&fcWatch, __ATOMIC_ACQUIRE) | hotWatch) != 0u; }

    // What a refresh reads: everything, only the plug while something about it has just changed, or only what fast charging needs.
    uint32_t refreshMask() {
        const bool all = kept || waitVbus;
        const bool fast = !all && fastPace();
        const bool plug = !all && nowMs() < plugWatchUntil;
        fastCycles = fast ? fastCycles + 1u : 0u;
        if (fast) return fastCycles % kFastFullEvery == 0u ? kPollAll : plug ? (kPollFast | kPollPlug) : kPollFast;
        return plug ? kPollPlug : kPollAll;
    }

    uint32_t refreshPeriod() const {
        if (kept || waitVbus) return kKeptRefreshMs;
        if (fastPace()) return kFastRefreshMs;
        if (nowMs() < plugWatchUntil) return kKeptRefreshMs;
        if (__atomic_load_n(&chgSuspActive, __ATOMIC_ACQUIRE)) return 2000u;
        return wasOnline ? kRefreshMs : kRestRefreshMs;
    }

    void resetPoll() {
        reqTimer->cancelTimeout();
        inFlight = retryPending = scanning = false;
        plugCycle = cycleAgain = false;
        cursor = kPollCount;
        retryCount = 0;
        reqStartMs = 0;
    }

    // An answer. The value stays when a later question gets none: how old it is decides what it is still good for.
    void storeSample(unsigned idx, int32_t val) {
        // A plug that is changed within half a second need not be seen without VBUS: the charger's type is sought anew all the same.
        if ((idx == kIdxOnline || idx == kIdxUsbIn) && val == 0 && vals[idx] != 0 && goodAt[idx] != 0u) opd2515_guard::supplyGone(supply);
        vals[idx] = val;
        validMask |= 1u << idx;
        goodAt[idx] = nowMs() | 1u;
        if (idx != kIdxTemp && idx != kIdxOemTemp) return;
        int32_t raw = 0;
        hotOk = opd2515_watch::tempHottest(goodAt[kIdxTemp] != 0u, vals[kIdxTemp], goodAt[kIdxOemTemp] != 0u, vals[kIdxOemTemp], &hotCentiC);
        watchTempOk = opd2515_watch::tempHotter(goodAt[kIdxTemp] != 0u, vals[kIdxTemp], goodAt[kIdxOemTemp] != 0u, vals[kIdxOemTemp], &raw) &&
                      opd2515_watch::tempWatchStep(tempWatch, raw, __atomic_load_n(&pumpsOn, __ATOMIC_ACQUIRE) != 0u, nowMs(), &watchCentiC);
    }

    uint32_t sampleAge(unsigned idx) const {
        const uint64_t at = goodAt[idx], now = nowMs() | 1u;
        if (at == 0u) return opd2515_watch::kNever;
        return now > at ? static_cast<uint32_t>(now - at) : 0u;
    }

public:
    void getTelemetry(Opd2515BatteryTelemetry *out) const {
        if (!out) return;
        memset(out, 0, sizeof(*out));
        out->up = wasUp ? 1u : 0u;
        const uint32_t vm = validMask;
        const auto has = [&](unsigned idx) -> bool { return ((vm >> idx) & 1u) != 0; };
        opd2515_watch::BatterySample &w = out->watch;
        w.up = wasUp;
        w.plug = vbusThere();
        w.ageMs[opd2515_watch::kSoc]     = sampleAge(kIdxSoc);
        w.ageMs[opd2515_watch::kVolt]    = sampleAge(kIdxVolt);
        w.ageMs[opd2515_watch::kCurr]    = sampleAge(kIdxCurr);
        w.ageMs[opd2515_watch::kTemp]    = sampleAge(kIdxTemp);
        w.ageMs[opd2515_watch::kOemTemp] = sampleAge(kIdxOemTemp);
        if (goodAt[kIdxSoc] != 0u) {
            const int raw = vals[kIdxSoc];
            int pct = (raw > 100) ? ((raw + 50) / 100) : raw;
            w.socPct = (pct < 0 || pct > 100) ? 101u : static_cast<uint32_t>(pct);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            out->socPct = static_cast<uint8_t>(pct);
        }
        if (goodAt[kIdxVolt] != 0u && goodAt[kIdxCurr] != 0u) {
            out->valid = has(kIdxVolt) && has(kIdxCurr) ? 1u : 0u;
            opd2515_power::computeBatteryPower(vals[kIdxVolt], vals[kIdxCurr], out);
        } else if (goodAt[kIdxVolt] != 0u) {
            out->vbatMv = vals[kIdxVolt] / 1000;
        }
        if (goodAt[kIdxTemp] != 0u) {
            out->tempValid = has(kIdxTemp) ? 1u : 0u;
            out->batCentiC = vals[kIdxTemp];
        }
        w.vbatMv = out->vbatMv;
        w.ibatMa = out->ibatMa;
        w.tempOk = watchTempOk;
        w.centiC = watchCentiC;
        w.oemCentiC = goodAt[kIdxOemTemp] != 0u ? vals[kIdxOemTemp] : 0;
        w.hidden = tempWatch.hidden;
        w.hotOk = hotOk;
        w.hotCentiC = hotCentiC;
        if (has(10)) out->usbOnline = (vals[10] != 0) ? 1u : 0u;
        if (has(11)) out->vbusMv    = vals[11] / 1000;
        out->vbusAtMs = goodAt[11];
        if (has(12)) out->ibusMa    = vals[12] / 1000;
        if (has(13)) out->usbType   = static_cast<uint8_t>(vals[13] & 0xff);
        out->chgSusp = __atomic_load_n(&chgSuspActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    }

    // Without the channel nothing is known any more: what was read before must not pass for the battery's state.
    void forgetSamples() {
        validMask = 0u;
        for (unsigned i = 0u; i < kPollCount; ++i) goodAt[i] = 0u;
        tempWatch = {};
        watchTempOk = hotOk = false;
    }

    void setChannelUp(bool up) {
        if (up == wasUp) return;
        wasUp = up;
        resetPoll();
        if (!up) {
            forgetSamples();
            opd2515_guard::supplyGone(supply);   // a firmware that starts again has forgotten what was agreed
        }
        if (up) {
            chanUpCnt++;
            sendEnableNotif();
            beginCycle();
            refreshTimer->setTimeoutMS(kRefreshMs);
        } else {
            chanDownCnt++;
        }
        notifyGlinkOwnersState(up ? 1 : 0);
    }

    void startScan() {
        if (!wasUp) {
            sm8845_usbcon_printf("[bat] PMIC_RTR_SOCCP_APPS not up yet; run `rproc soccp` first\r\n");
            return;
        }
        resetPoll();
        scanning = true;
        scanOp = kOpBattGet;
        scanProp = 0;
        sm8845_usbcon_printf("\r\n[bat] === Read-Only PMIC-GLINK BATTMGR Property Scan ===\r\n");
        pumpNext();
    }

    void recoverOverdueRequest() {
        if (!inFlight && !retryPending) {
            recoverStall++;
            retryCount = 0;
            pumpNext();
        } else if (reqStartMs && nowMs() - reqStartMs >= 3u * kReqTimeoutMs) {
            recoverStall++;
            reqTimer->cancelTimeout();
            handleTimeout();
        }
    }

    // The next property of this cycle, over those it does not read.
    void skipUnread() {
        while (cursor < kPollCount && ((cycleMask >> cursor) & 1u) == 0u) cursor++;
    }

    void beginCycle(uint32_t mask = kPollAll) {
        if (!wasUp || scanning) return;
        if (cursor < kPollCount) {
            recoverOverdueRequest();
            return;
        }
        cycleMask = mask;
        plugCycle = mask == kPollPlug;
        wholeCycle = __atomic_load_n(mask == kPollAll ? &wholeAsked : &wholeDone, __ATOMIC_ACQUIRE);
        if (mask != kPollFast && !wasOnline && !kept) {   // nobody asks for the contact while nothing is plugged in
            cycleMask &= ~(1u << kIdxContact);
            validMask &= ~(1u << kIdxContact);
        }
        cursor = 0;
        pumpNext();
    }

    // Somebody wants all values as they are now: at once, or right after the round that is under way.
    void readAnew() {
        if (cursor < kPollCount) cycleAgain = true;
        beginCycle();
    }

    // "There is VBUS" comes with the plug; "online" only when the charger's type is known. The stock driver goes by the first. An answer that
    // did not come is no unplugging.
    bool vbusThere() const {
        const bool hasIn = ((validMask >> kIdxUsbIn) & 1u) != 0u, hasOnline = ((validMask >> kIdxOnline) & 1u) != 0u;
        if (!hasIn && !hasOnline) return wasOnline;
        return (hasIn && vals[kIdxUsbIn] > 0) || (hasOnline && vals[kIdxOnline] != 0);
    }

    void onPlugNews(uint32_t code) {
        const uint64_t now = nowMs();
        sm8845_usbcon_printf("[bat] notification 0x%x at %u ms\r\n", code, static_cast<uint32_t>(now));
        if (plugNewsAt == 0ULL || now - plugNewsAt > 500u) {   // several belong to one plug, the last ones after an unplugging not to the next
            plugNewsAt = now;
            plugNews = code;
        }
        plugWatchUntil = now + kPlugWatchMs;
        if (cursor < kPollCount) cycleAgain = true;      // what this cycle has read may be from before
        beginCycle(kPollPlug);
        refreshTimer->setTimeoutMS(refreshPeriod());
    }

    void endCycle() {
        if (plugCycle) {
            // macOS hears of a change at once, with the rest as it was last read; that is read anew after it.
            const bool status = ((validMask >> kIdxStatus) & 1u) != 0u && vals[kIdxStatus] != wasStatus;
            if (vbusThere() != wasOnline || status) {
                finishCycle();
                cycleAgain = true;
            }
        } else if (cycleMask != kPollFast) {
            finishCycle();
        } else if (((validMask >> kIdxOnline) & 1u) != 0u && (vals[kIdxOnline] != 0) != wasOnline) {
            cycleAgain = true;
        }
        __atomic_store_n(&wholeDone, wholeCycle, __ATOMIC_RELEASE);
        if (cycleAgain) {
            cycleAgain = false;
            beginCycle();
        }
    }

    void pumpNext() {
        if (!wasUp || inFlight || retryPending) return;
        if (scanning) {
            if (scanOp == kOpBattGet && scanProp <= 24u) {
                sendPropGet(kOpBattGet, scanProp);
                return;
            }
            if (scanOp == kOpBattGet) {
                scanOp = kOpUsbGet;
                scanProp = 0;
            }
            if (scanOp == kOpUsbGet && scanProp <= 10u) {
                sendPropGet(kOpUsbGet, scanProp);
                return;
            }
            scanning = false;
            cursor = kPollCount;
            sm8845_usbcon_printf("[bat] === Property Scan Complete ===\r\n");
            beginCycle();
            return;
        }
        skipUnread();
        if (cursor < kPollCount) sendPropGet(kPollList[cursor].op, kPollList[cursor].prop);
        else endCycle();
    }

    void handleTimeout() {
        reqFire++;
        if (retryPending) {
            retryPending = false;
            pumpNext();
            return;
        }
        if (!inFlight) return;
        inFlight = false;
        timeouts++;
        if (scanning) {
            sm8845_usbcon_printf("[bat]   scan op=0x%02x prop=%2u -> TIMEOUT\r\n", scanOp, scanProp);
            scanProp++;
            pumpNext();
            return;
        }
        if (cursor < kPollCount) {
            validMask &= ~(1u << cursor);
            cursor++;
            pumpNext();
        }
    }

#ifdef OPD2515_BATTERY_POLL_HOST_TEST
};
#else
    __attribute__((noinline))
    void pumpFastChgReqs() {
        if (!wasUp || !chan) return;
        if (__atomic_exchange_n(&oemGetReq, 0u, __ATOMIC_ACQ_REL)) {
            const uint32_t prop = __atomic_load_n(&oemGetProp, __ATOMIC_ACQUIRE);
            uint8_t pkt[24] = {};
            opd2515_fastchg::buildSoccpPropGetPkt(pkt, prop);
            (void)opd2515_glink_send(chan, pkt, sizeof(pkt));
        }
        for (uint32_t i = 0u; i < kOemSetQCap; ++i) {
            uint32_t prop = 0u;
            int32_t val = 0;
            bool have = false;
            if (ringLock) IOSimpleLockLock(ringLock);
            if (oemSetCount > 0u) {
                prop = oemSetQ[oemSetHead].prop;
                val  = oemSetQ[oemSetHead].val;
                oemSetHead = (oemSetHead + 1u) % kOemSetQCap;
                oemSetCount--;
                have = true;
            }
            if (ringLock) IOSimpleLockUnlock(ringLock);
            if (!have) break;
            uint8_t pkt[24] = {};
            opd2515_fastchg::buildSoccpPropSetPkt(pkt, prop, val);
            (void)opd2515_glink_send(chan, pkt, sizeof(pkt));
        }
        if (__atomic_exchange_n(&pdoReq, 0u, __ATOMIC_ACQ_REL)) {
            uint8_t pkt[16] = {};
            opd2515_fastchg::buildPpsReadBufReqPkt(pkt);
            (void)opd2515_glink_send(chan, pkt, sizeof(pkt));
        }
    }

    void processInbox() {
        const bool was = wasUp;
        processPollRequests();
        if (wasUp != was) opd2515_guard::guardAnew(guard);
        if (__atomic_exchange_n(&guardReq, 0u, __ATOMIC_ACQ_REL)) guardCharger();   // the input goes off before the pumps are told of
        pumpFastChgReqs();
        if (__atomic_exchange_n(&refreshReq, 0u, __ATOMIC_ACQ_REL)) {
            readAnew();
            if (wasUp) refreshTimer->setTimeoutMS(refreshPeriod());
        }
        if (__atomic_exchange_n(&plugLookReq, 0u, __ATOMIC_ACQ_REL) && wasUp) onPlugNews(kPlugWoke);
        if (__atomic_exchange_n(&probeSuspReq, 0u, __ATOMIC_ACQ_REL)) {
            if (wasUp) {
                uint8_t pkt[20] = {};
                put32(pkt + 0,  kBattmgrOwner);
                put32(pkt + 4,  kTypeRequest);
                put32(pkt + 8,  kOpSoccpGet);
                put32(pkt + 12, 0u); // battery_id = 0
                put32(pkt + 16, 5u); // INPUT_SUSPEND prop = 5 (strictly read-only GET)
                int rc = opd2515_glink_send(chan, pkt, sizeof(pkt));
                sm8845_usbcon_printf("[bat] RO probe op=0x301 prop=5 (INPUT_SUSPEND GET) -> send rc=%d\r\n", rc);
            }
        }
        if (__atomic_exchange_n(&probeOutSuspReq, 0u, __ATOMIC_ACQ_REL)) {
            if (wasUp) {
                uint8_t pkt[24] = {};
                put32(pkt + 0,  kBattmgrOwner);
                put32(pkt + 4,  kTypeRequest);
                put32(pkt + 8,  kOpSoccpGet);
                put32(pkt + 12, 0u);
                put32(pkt + 16, 70u); // OUTPUT_SUSPEND prop = 70 (0x46, strictly RO GET)
                put32(pkt + 20, 0u);
                int rc = opd2515_glink_send(chan, pkt, sizeof(pkt));
                sm8845_usbcon_printf("\r\n[bat] RO probe op=0x301 prop=70 (OUTPUT_SUSPEND GET) -> send rc=%d\r\n", rc);
            }
        }
        if (__atomic_exchange_n(&chgResumeReq, 0u, __ATOMIC_ACQ_REL)) {
            suspendCharger(false, "cmd-resume");
        }
        if (__atomic_exchange_n(&chgLimitSetReq, 0u, __ATOMIC_ACQ_REL)) {
            const bool en = __atomic_load_n(&chgLimitReqEn, __ATOMIC_ACQUIRE) != 0u;
            uint32_t pct = __atomic_load_n(&chgLimitReqPct, __ATOMIC_ACQUIRE);
            if (pct < opd2515_aux::kChgLimitMinPct) pct = opd2515_aux::kChgLimitMinPct;
            if (pct > opd2515_aux::kChgLimitMaxPct) pct = opd2515_aux::kChgLimitMaxPct;
            chgLimit.enabled = en;
            chgLimit.limitPct = static_cast<uint8_t>(pct);
            Opd2515BatteryTelemetry t = {};
            getTelemetry(&t);
            evalChargeLimitLocked(t.watch.plug, t.socPct);
            sm8845_usbcon_printf("\r\n[bat] limit set: en=%u cap=%u%% paused=%u soc=%u%% usb=%u\r\n",
                                 chgLimit.enabled ? 1u : 0u, chgLimit.limitPct,
                                 chgLimit.paused ? 1u : 0u, t.socPct, t.usbOnline);
        }
        if (const uint32_t sec = __atomic_exchange_n(&chgSuspReqSec, 0u, __ATOMIC_ACQ_REL)) {
            if (wasUp) {
                Opd2515BatteryTelemetry t = {};
                getTelemetry(&t);
                uint32_t clamped = 0u;
                const int vrc = opd2515_power::chgSuspendValidate(t.valid, t.socPct, sec, &clamped);
                if (vrc != 0) {
                    sm8845_usbcon_printf("\r\n[bat] INPUT_SUSPEND REFUSED (rc=%d valid=%u soc=%u%% min=20%%)\r\n",
                                         vrc, t.valid, t.socPct);
                } else {
                    suspendCharger(true, "cmd-suspend");
                    if (suspTimer) suspTimer->setTimeoutMS(clamped * 1000u);
                    sm8845_usbcon_printf("[bat] INPUT_SUSPEND guard timer armed for %us (discard first 10s settle)\r\n", clamped);
                }
            }
        }
        for (;;) {
            uint32_t len = 0;
            IOSimpleLockLock(ringLock);
            if (ringCount > 0) {
                auto &s = ring[ringHead];
                len = s.len;
                memcpy(rxScratch, s.data, len);
                ringHead = (ringHead + 1u) % kRingSlots;
                ringCount--;
            }
            IOSimpleLockUnlock(ringLock);
            if (!len) break;
            handleMessage(rxScratch, len);
        }
    }

    void handleMessage(const uint8_t *msg, uint32_t len) {
        rxTotal++;
        if (len < 12) return;
        const uint32_t owner = le32(msg + 0);
        const uint32_t type  = le32(msg + 4);
        const uint32_t op    = le32(msg + 8);
        if (owner != kBattmgrOwner) {
            PmicGlinkOwnerSlot match = {};
            glinkOwnerLock();
            for (uint32_t i = 0; i < kMaxGlinkOwners; ++i) {
                if (gGlinkOwners[i].owner == owner && gGlinkOwners[i].onRx) {
                    match = gGlinkOwners[i];
                    break;
                }
            }
            glinkOwnerUnlock();
            if (match.onRx) match.onRx(match.ctx, msg, len);
            return;
        }
        if (op == kOpNotification) {
            rxNotif++;
            if (len >= 16u) {
                opd2515_usb_on_battmgr_notif(le32(msg + 12));
                // Not while fast charging or while VBUS is away for a moment: those have their own refresh, which needs more than the plug.
                if (isPlugNews(le32(msg + 12)) && !kept && __atomic_load_n(&fcActive, __ATOMIC_ACQUIRE) == 0u) {
                    onPlugNews(le32(msg + 12));
                    return;
                }
            }
            if (cursor < kPollCount) cycleAgain = true;
            beginCycle();
            return;
        }
        if (type != kTypeRequest || op == kOpNotifyReq) return;
        if (op == opd2515_fastchg::kOpPpsReadBuf) {
            const uint32_t was = pdoCount * 1000003u + pdoVmax * 1009u + pdoImax;
            if (opd2515_fastchg::parsePpsReadBufResp(msg, len, pdoCache, &pdoCount, &pdoVmax, &pdoImax)) {
                __atomic_store_n(&pdoValid, 1u, __ATOMIC_RELEASE);
                __atomic_add_fetch(&pdoSeq, 1u, __ATOMIC_ACQ_REL);
                if (was != pdoCount * 1000003u + pdoVmax * 1009u + pdoImax)
                    sm8845_usbcon_printf("[bat] PDO reply op=0x10004 len=%u cnt=%u vmax=%u imax=%u\r\n",
                                         len, pdoCount, pdoVmax, pdoImax);
            }
            return;
        }
        if (op == kOpSoccpGet && len >= 24) {
            const uint32_t prop = le32(msg + 12);
            const int32_t val   = static_cast<int32_t>(le32(msg + 16));
            const int32_t res   = static_cast<int32_t>(le32(msg + 20));
            opd2515_usb_on_battmgr_soccp(op, prop, val, res);
            const uint32_t wantProp = __atomic_load_n(&oemGetPendingProp, __ATOMIC_ACQUIRE);
            if (prop == wantProp || wantProp == 0xffffffffu) {
                __atomic_store_n(&lastSoccpProp, prop, __ATOMIC_RELEASE);
                __atomic_store_n(&lastSoccpVal, val, __ATOMIC_RELEASE);
                __atomic_store_n(&lastSoccpRes, res, __ATOMIC_RELEASE);
                if (prop == wantProp) {
                    __atomic_store_n(&oemGetPendingProp, 0xffffffffu, __ATOMIC_RELEASE);
                }
                __atomic_add_fetch(&oemGetSeq, 1u, __ATOMIC_ACQ_REL);
            }
            // The charging thread asks every few hundred milliseconds: only what is new is worth a line.
            const bool routine = res == 0 && (prop == 7u || prop == 8u || prop == 16u || prop == kPropUsbIn || prop == 67u);
            const int32_t said = (res != 0) ? (0x40000000 ^ res) : val;
            if (!routine && (prop >= kSaidProps || !soccpSaidOnce[prop] || soccpSaid[prop] != said)) {
                if (prop < kSaidProps) {
                    soccpSaidOnce[prop] = true;
                    soccpSaid[prop] = said;
                }
                sm8845_usbcon_printf("[bat] RO reply op=0x301 prop=%u res=%d val=%d (0x%x) len=%u\r\n",
                                     prop, res, val, static_cast<uint32_t>(val), len);
            }
            if (cursor >= kPollCount || kPollList[cursor].op != op || kPollList[cursor].prop != prop) return;   // else also this cycle's answer
        }
        if (op == kOpSoccpSet && len >= 16) {
            const uint32_t prop = (len >= 24) ? le32(msg + 12) : 0u;
            const int32_t  val  = (len >= 24) ? static_cast<int32_t>(le32(msg + 16)) : 0;
            const int32_t  res  = (len >= 24) ? static_cast<int32_t>(le32(msg + 20))
                                              : static_cast<int32_t>(le32(msg + 12));
            opd2515_usb_on_battmgr_soccp(op, prop, val, res);
            const bool guards = settingAnswered(prop, res);
            if (opd2515_fastchg::setAnswerFor(__atomic_load_n(&oemSetWant, __ATOMIC_ACQUIRE), prop, guards)) {
                __atomic_store_n(&lastSoccpSetRes, res, __ATOMIC_RELEASE);
                __atomic_store_n(&lastSoccpSetLen, len, __ATOMIC_RELEASE);
                __atomic_store_n(&oemSetWant, opd2515_fastchg::kNoSetProp, __ATOMIC_RELEASE);
                __atomic_add_fetch(&oemSetSeq, 1u, __ATOMIC_ACQ_REL);
            }
            // The value comes back too, it seems. Printed only: nobody has shown yet that the firmware echoes what was asked for.
            sm8845_usbcon_printf("[bat] SET reply op=0x300 prop=%u val=%d res=%d len=%u active=%u\r\n",
                                 prop, val, res, len, __atomic_load_n(&chgSuspActive, __ATOMIC_ACQUIRE));
            return;
        }
        if (len < 24) {
            if (op == kOpBattGet || op == kOpUsbGet) rxMismatch++;
            return;
        }
        const uint32_t prop = le32(msg + 12);
        const int32_t val   = static_cast<int32_t>(le32(msg + 16));
        const int32_t res   = static_cast<int32_t>(le32(msg + 20));

        if (scanning && inFlight && op == scanOp && prop == scanProp) {
            reqTimer->cancelTimeout();
            inFlight = false;
            lastProgressMs = nowMs();
            sm8845_usbcon_printf("[bat]   scan op=0x%02x prop=%2u -> res=%d val=%d (0x%x)\r\n",
                                 op, prop, res, val, static_cast<uint32_t>(val));
            scanProp++;
            pumpNext();
            return;
        }
        if (!inFlight || cursor >= kPollCount ||
            op != kPollList[cursor].op || prop != kPollList[cursor].prop) {
            if (op == kOpBattGet || op == kOpUsbGet) rxMismatch++;
            return;
        }

        reqTimer->cancelTimeout();
        inFlight = false;
        lastProgressMs = nowMs();
        if (res == 0) {
            rxOk++;
            storeSample(cursor, val);
        } else {
            rxErr++;
            validMask &= ~(1u << cursor);
        }
        cursor++;
        pumpNext();
    }

    void setNum(const char *key, int64_t val) {
        const OSSymbol *sym = OSSymbol::withCString(key);
        OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(val), 32);
        if (sym && n) setPSProperty(sym, n);
        OSSafeReleaseNULL(n);
        OSSafeReleaseNULL(sym);
    }

    void setFlag(const char *key, bool val) {
        const OSSymbol *sym = OSSymbol::withCString(key);
        if (sym) setPSProperty(sym, val ? kOSBooleanTrue : kOSBooleanFalse);
        OSSafeReleaseNULL(sym);
    }

    void setStr(const char *key, const char *val) {
        const OSSymbol *sym = OSSymbol::withCString(key);
        OSString *s = OSString::withCString(val);
        if (sym && s) setPSProperty(sym, s);
        OSSafeReleaseNULL(s);
        OSSafeReleaseNULL(sym);
    }

    // A computer's port gives about 2 W: near the end the battery empties although the cable is in. Then macOS is told that it runs on the
    // battery, so that it warns and sleeps in time.
    uint64_t weakSince = 0;
    uint64_t pretendAt = 0;
    bool weak = false;
    bool weakSupply(bool plugged, int pct, int ma) {
        const uint64_t now = mach_absolute_time();
        if (!plugged || pct > 12 || ma > 30) { weakSince = 0; weak = false; return false; }
        if (pct > 10 || ma > -100) { weakSince = 0; return weak; }
        if (weakSince == 0) weakSince = now;
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(now - weakSince, &ns);
        if (ns > 30ULL * NSEC_PER_SEC) weak = true;
        return weak;
    }

    AppleSmartBatteryPack *pack = nullptr;
    AppleSmartBatteryBank *bank = nullptr;

    static void put(OSDictionary *d, const char *key, int64_t val) {
        if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(val), 64)) {
            d->setObject(key, n);
            n->release();
        }
    }

    void publishPack(int pct, int mv, int ma, int temp, bool full, bool held) {
        const auto val = [&](unsigned idx) -> int64_t { return ((validMask >> idx) & 1u) && vals[idx] > 0 ? vals[idx] : 0; };
        OSDictionary *d = OSDictionary::withCapacity(20);
        if (!d) return;
        const int64_t now = val(6) / 1000, whole = val(9) / 1000;
        put(d, "Temperature", temp);
        put(d, "VirtualTemperature", temp);
        put(d, "Voltage", mv);
        put(d, "StateOfCharge", pct);
        put(d, "DesignCapacity", val(8) / 1000);
        put(d, "FullChargeCapacity", whole);
        put(d, "MaxCapacity", whole);
        put(d, "NominalChargeCapacity", whole);
        put(d, "AppleRawMaxCapacity", whole);
        put(d, "RemainingCapacity", now);
        put(d, "AppleRawCurrentCapacity", now);
        put(d, "AverageCurrent", ma);
        put(d, "InstantAmperage", ma);
        put(d, "FullyCharged", full ? 1 : 0);
        put(d, "CycleCount", val(7));
        put(d, "DesignCycleCount9C", 1000);
        put(d, "PermanentFailureStatus", 0);
        // Without a serial number in here powerd starts its health record anew at every round, with seven errors in the log each time, and
        // says "Service Recommended".
        if (OSString *serial = OSString::withCString(kPackSerial)) { d->setObject("Serial", serial); serial->release(); }
        if (const OSSymbol *k = OSSymbol::withCString("BatteryData")) { setPSProperty(k, d); k->release(); }
        if (OSDictionary *c = OSDictionary::withCapacity(1)) {
            put(c, "NotChargingReason", held ? 1LL << 24 : 0);   // bit 24: held by the charge limit
            if (const OSSymbol *k = OSSymbol::withCString("ChargerData")) { setPSProperty(k, c); k->release(); }
            c->release();
        }
        const bool fresh = !pack;
        if (fresh) {
            AppleSmartBatteryPack *p = new AppleSmartBatteryPack;
            AppleSmartBatteryBank *b = new AppleSmartBatteryBank;
            if (p && b && p->init() && b->init() && p->setProperty("ID", 0ULL, 32) && p->setProperty("BankCount", 1ULL, 32) &&
                b->setProperty("ID", 0ULL, 32) && p->attach(this) && b->attach(p)) {
                pack = p;
                bank = b;
            } else {
                OSSafeReleaseNULL(b);
                OSSafeReleaseNULL(p);
            }
        }
        if (pack) {
            pack->setProperty("BatteryData", d);
            bank->setProperty("BatteryData", d);
            if (fresh) { pack->registerService(); bank->registerService(); }
        }
        d->release();
    }

    void finishCycle() {
        cycles++;
        lastFinishMs = nowMs();
        const auto has = [&](unsigned idx) -> bool { return ((validMask >> idx) & 1u) != 0; };
        int pct = 50;
        if (has(2)) {
            int raw = vals[2];
            pct = (raw > 100) ? ((raw + 50) / 100) : raw;
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
        }
        const bool present  = !has(1) || vals[1] != 0;
        const bool ownBus   = opd2515_usb_is_own_bus() != 0;
        const bool before = wasOnline;
        wasOnline = vbusThere();
        if (has(kIdxStatus)) wasStatus = vals[kIdxStatus];
        const uint32_t fcNote = opd2515_fastchg_note_vbus(wasOnline, has(kIdxContact) ? (vals[kIdxContact] != 0 ? 1 : 0) : -1);
        const bool keptNow  = (fcNote & kOpdFastChgHold) != 0u;
        if (keptNow != kept) {
            kept = keptNow;
            refreshTimer->setTimeoutMS(refreshPeriod());
        }
        const bool plugged  = !ownBus && (wasOnline || keptNow);
        // Whoever pulls the cable and plugs it in wants to see it charge: that ends a test somebody has left on.
        if (before && !plugged && __atomic_exchange_n(&gPretendBattery, 0u, __ATOMIC_ACQ_REL) != 0u) {
            sm8845_usbcon_printf("[bat] unplugged: the test 's6 pm battery 1' is over\r\n");
            suspendCharger(false, "unplugged");
        }
        const bool pretend  = __atomic_load_n(&gPretendBattery, __ATOMIC_ACQUIRE) != 0u;
        const bool ext      = plugged && !pretend && !weakSupply(plugged, pct, has(4) ? (-vals[4] / 1000) : 0);
        const bool full     = has(0) && vals[0] == 4;
        const int mv        = has(3) ? (vals[3] / 1000) : 0;
        const int ma        = has(4) ? (-vals[4] / 1000) : 0; // macOS: positive = charging
        const int temp      = has(5) ? vals[5] : 0;           // 0.01 C (e.g. 3300 = 33.00 C)
        const bool fc       = (__atomic_load_n(&fcActive, __ATOMIC_ACQUIRE) != 0u);
        const bool charging = ext && ((has(0) && vals[0] == 1) || (!full && !chgLimit.paused && (fcNote != 0u || (fc && ma > 50))));

        setBatteryInstalled(present);
        setExternalConnected(ext);
        setExternalChargeCapable(ext);
        setFlag("AppleRawExternalConnected", plugged);
        setIsCharging(charging);
        setFlag("FullyCharged", full);
        setAtWarnLevel(!ext && pct <= 10);
        setAtCriticalLevel(!ext && pct <= 2);
        // powerd only warns; the sleep that saves the open documents has to be asked for by the battery's driver, again at every reading
        // (somebody who wakes the tablet has until the next one).
        if (!ext && has(2) && pct <= 2 && cycles > 3u && mv > 0 && mv < 3700) {   // the voltage agrees
            if (IOPMrootDomain *root = getPMRootDomain()) root->receivePowerNotification(kIOPMPowerEmergency);
        }
        setCurrentCapacity(static_cast<unsigned>(pct));
        setMaxCapacity(100u);
        if (mv > 0) setVoltage(static_cast<unsigned>(mv));
        setAmperage(ma);
        setNum("InstantAmperage", ma);
        if (has(5) && temp > -2000 && temp < 8000) setNum("Temperature", temp);
        if (has(6) && vals[6] > 0) setNum("AppleRawCurrentCapacity", vals[6] / 1000);
        if (has(7) && vals[7] >= 0) setCycleCount(static_cast<unsigned>(vals[7]));
        if (has(9) && vals[9] > 0) {
            setNum("AppleRawMaxCapacity", vals[9] / 1000);
            setNum("NominalChargeCapacity", vals[9] / 1000);
        }
        if (has(8) && vals[8] > 0) setNum("DesignCapacity", vals[8] / 1000);

        if (OSDictionary *adapter = OSDictionary::withCapacity(5)) {
            uint32_t fam = 0xe0004007u;
            if (has(13)) {
                switch (vals[13]) {
                case 1: fam = 0xe0004000u; break; // USB host SDP
                case 2: fam = 0xe0004004u; break; // DCP
                case 3: fam = 0xe0004005u; break; // CDP
                case 5: fam = 0xe0004009u; break; // Type-C
                case 6: case 7: case 8: fam = 0xe000400au; break; // USB-PD
                default: break;
                }
            }
            if (OSNumber *fn = OSNumber::withNumber(fam, 32)) {
                adapter->setObject(kIOPMPSAdapterDetailsFamilyKey, fn);
                fn->release();
            }
            if (ext) {
                const bool adapterFc = (__atomic_load_n(&fcActive, __ATOMIC_ACQUIRE) != 0u);
                const uint32_t fcV = __atomic_load_n(&fcVbusMv, __ATOMIC_ACQUIRE);
                const uint32_t fcI = __atomic_load_n(&fcIbusMa, __ATOMIC_ACQUIRE);
                const int umv = (adapterFc && fcV > 0u) ? static_cast<int>(fcV)
                                                 : (has(11) ? (vals[11] / 1000) : 5000);
                const int uma = (adapterFc && fcI > 0u) ? static_cast<int>(fcI)
                                                 : (has(12) ? (vals[12] / 1000) : 500);
                if (adapterFc) {
                    if (OSNumber *fn = OSNumber::withNumber(0xe000400au, 32)) {
                        adapter->setObject(kIOPMPSAdapterDetailsFamilyKey, fn);
                        fn->release();
                    }
                }
                const int watts = (umv > 0 && uma > 0) ? ((umv * uma + 500000) / 1000000) : 0;
                if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(watts), 32)) {
                    adapter->setObject(kIOPMPSAdapterDetailsWattsKey, n); n->release();
                }
                if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(umv), 32)) {
                    adapter->setObject(kIOPMPSAdapterDetailsVoltage, n); n->release();
                }
                if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(uma), 32)) {
                    adapter->setObject(kIOPMPSAdapterDetailsAmperageKey, n); n->release();
                }
            }
            if (const OSSymbol *ak = OSSymbol::withCString(kIOPMPSAdapterDetailsKey)) {
                setPSProperty(ak, adapter);
                ak->release();
            }
            adapter->release();
        }

        if (has(3) && has(6) && has(9)) publishPack(pct, mv, ma, temp, full, chgLimit.paused);

        if (!published && validMask != 0) {
            published = true;
            registerService();
            sm8845_usbcon_printf("[bat] IOPMPowerSource published! pct=%d%% ext=%u chg=%u %dmV %dmA temp=%d.%02dC\r\n",
                                 pct, ext ? 1u : 0u, charging ? 1u : 0u, mv, ma, temp / 100, (temp < 0 ? -temp : temp) % 100);
        }
        updateStatus();
        if (wasOnline != before) {
            const uint64_t now = nowMs();
            if (ext) opd2515_buttons_show_plug();
            sm8845_usbcon_printf("[bat] macOS told: %s%s, %u ms after notification 0x%x (online %d, vbus %d, status %d)\r\n",
                                 ext ? "plugged in" : "on battery", charging ? ", charging" : "",
                                 plugNewsAt != 0ULL ? static_cast<uint32_t>(now - plugNewsAt) : 0u, plugNews,
                                 has(kIdxOnline) ? vals[kIdxOnline] : -1, has(kIdxUsbIn) ? vals[kIdxUsbIn] : -1, wasStatus);
            plugNewsAt = 0ULL;
        }
        if (pretend) {   // and the charger really rests; asked for again before its guard timer gives it back
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(mach_absolute_time() - pretendAt, &ns);
            if (pretendAt == 0 || ns > 100ULL * NSEC_PER_SEC) { pretendAt = mach_absolute_time(); (void)requestChgSuspend(290u); }
        } else {
            pretendAt = 0;
        }
        evalChargeLimitLocked(ext, static_cast<uint32_t>(pct));
        guardCharger();
        if (!ext) {
            __atomic_store_n(&pdoValid, 0u, __ATOMIC_RELEASE);
        }
    }

public:
    void plugState(Opd2515PlugState *out) const {
        const uint64_t w = __atomic_load_n(&plugWord, __ATOMIC_ACQUIRE);
        opd2515_plug::Plug p = {};
        p.seenAt = __atomic_load_n(&plugSeenAt, __ATOMIC_ACQUIRE);
        p.tripped = ((w >> 40) & 1u) != 0u;
        p.cooled = ((w >> 41) & 1u) != 0u;
        const uint64_t now = nowMs();
        out->cap = opd2515_plug::cap(p, now);
        out->fine = opd2515_plug::fine(p, now) ? 1u : 0u;
        out->ok = static_cast<uint8_t>((w >> 32) & 3u);
        out->off = static_cast<uint8_t>((w >> 42) & 1u);
        out->deciC[0] = static_cast<int16_t>(w & 0xffffu);
        out->deciC[1] = static_cast<int16_t>((w >> 16) & 0xffffu);
    }

    bool isChannelUp() const {
        return __atomic_load_n(&chanUp, __ATOMIC_ACQUIRE) != 0u;
    }

    int sendRaw(const void *data, uint32_t len) {
        if (!chan || !isChannelUp() || !data || len < 12u || len > kMaxMsg) return -19;
        return opd2515_glink_send(chan, data, len);
    }

    bool startBattery() {
        bzero(vals, sizeof(vals));
        uint32_t bootLim = 0u;
        (void)PE_parse_boot_argn("opd-chglimit", &bootLim, sizeof(bootLim));
        if (bootLim >= opd2515_aux::kChgLimitMinPct && bootLim < 100u) {
            opd2515_aux::chargeLimitInit(chgLimit, true, static_cast<uint8_t>(bootLim));
        } else {
            opd2515_aux::chargeLimitInit(chgLimit, false, 80u);
        }
        ringLock = IOSimpleLockAlloc();
        wl = IOWorkLoop::workLoop();
        if (!ringLock || !wl) return false;
        inbox = IOInterruptEventSource::interruptEventSource(this, onInbox);
        reqTimer = IOTimerEventSource::timerEventSource(this, onReqTimeout);
        refreshTimer = IOTimerEventSource::timerEventSource(this, onRefresh);
        suspTimer = IOTimerEventSource::timerEventSource(this, onSuspTimeout);
        if (!inbox || !reqTimer || !refreshTimer || !suspTimer) return false;
        IOEventSource *sources[] = {inbox, reqTimer, refreshTimer, suspTimer};
        for (unsigned i = 0; i < sizeof(sources) / sizeof(sources[0]); ++i) {
            const IOReturn rc = wl->addEventSource(sources[i]);
            if (rc != kIOReturnSuccess) {
                __atomic_fetch_add(&timerAddErr, 1u, __ATOMIC_RELAXED);
                sm8845_usbcon_printf("[bat] addEventSource[%u] failed rc=0x%x\r\n", i, static_cast<unsigned>(rc));
                while (i) wl->removeEventSource(sources[--i]);
                OSSafeReleaseNULL(inbox);
                OSSafeReleaseNULL(reqTimer);
                OSSafeReleaseNULL(refreshTimer);
                OSSafeReleaseNULL(suspTimer);
                OSSafeReleaseNULL(wl);
                IOSimpleLockFree(ringLock);
                ringLock = nullptr;
                return false;
            }
        }

        if (!IOPMPowerSource::init() || !attach(getPlatform()) || !start(getPlatform())) return false;
        // Stock sysfs only reports the generic "oplus battery" model and no vendor.
        setStr("DeviceName", "OPD2515");
        setStr(kIOPMPSManufacturerKey, "OPPO");

        const OpdGlinkClient cb = { onState, onReceive };
        chan = opd2515_glink_register(OPD_EDGE_SOCCP, "PMIC_RTR_SOCCP_APPS", 560u, 8u, 1, &cb, this);
        return chan != nullptr;
    }

    void triggerScan() {
        __atomic_store_n(&scanReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    void requestRefresh() {
        __atomic_store_n(&refreshReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    void requestPlugLook() {
        __atomic_store_n(&plugLookReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    void requestProbeSuspRo() {
        __atomic_store_n(&probeSuspReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    int requestChgSuspend(uint32_t sec) {
        if (!wasUp) return -19;
        Opd2515BatteryTelemetry t = {};
        getTelemetry(&t);
        uint32_t clamped = 0u;
        const int vrc = opd2515_power::chgSuspendValidate(t.valid, t.socPct, sec, &clamped);
        if (vrc != 0) {
            sm8845_usbcon_printf("\r\n[bat] INPUT_SUSPEND REFUSED (rc=%d valid=%u soc=%u%% min=20%%)\r\n",
                                 vrc, t.valid, t.socPct);
            return vrc;
        }
        __atomic_store_n(&chgSuspReqSec, clamped, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
        return 0;
    }

    void requestProbeOutSuspRo() {
        __atomic_store_n(&probeOutSuspReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    void requestChgResume() {
        __atomic_store_n(&chgResumeReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    void requestBypass(bool on) {
        chgLimit.bypass = on;   // read with the next values, on the driver's own work loop
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    void requestGap(uint32_t percent) { chgLimit.gapPct = static_cast<uint8_t>(percent); }

    void requestChargeLimit(bool enable, uint32_t limitPct) {
        __atomic_store_n(&chgLimitReqEn, enable ? 1u : 0u, __ATOMIC_RELEASE);
        if (limitPct > 0u) __atomic_store_n(&chgLimitReqPct, limitPct, __ATOMIC_RELEASE);
        __atomic_store_n(&chgLimitSetReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    void getChargeLimitState(uint8_t *outOn, uint8_t *outPct, uint8_t *outPaused) const {
        const uint32_t pending = __atomic_load_n(&chgLimitSetReq, __ATOMIC_ACQUIRE);
        if (pending) {
            if (outOn) *outOn = __atomic_load_n(&chgLimitReqEn, __ATOMIC_ACQUIRE) ? 1u : 0u;
            uint32_t rp = __atomic_load_n(&chgLimitReqPct, __ATOMIC_ACQUIRE);
            if (outPct) *outPct = static_cast<uint8_t>(rp ? rp : chgLimit.limitPct);
        } else {
            if (outOn) *outOn = chgLimit.enabled ? 1u : 0u;
            if (outPct) *outPct = chgLimit.limitPct;
        }
        if (outPaused) *outPaused = __atomic_load_n(&chgLimitPaused, __ATOMIC_ACQUIRE) ? 1u : 0u;
    }

    void dumpChargeLimit() {
        Opd2515BatteryTelemetry t = {};
        getTelemetry(&t);
        sm8845_usbcon_printf(
            "\r\n[bat] limit: en=%u bypass=%u cap=%u%% hyst=%u%% paused=%u pauses=%u resumes=%u | soc=%u%% usb=%u bat_ma=%d\r\n",
            chgLimit.enabled ? 1u : 0u, chgLimit.bypass ? 1u : 0u, chgLimit.limitPct, chgLimit.gapPct != 0u ? chgLimit.gapPct : opd2515_aux::kChgLimitHystPct,
            __atomic_load_n(&chgLimitPaused, __ATOMIC_ACQUIRE),
            chgLimit.pauseCount, chgLimit.resumeCount,
            t.socPct, t.usbOnline, t.ibatMa);
    }

    void emergencyRestoreSync() {
        if (!wasUp || !chan) return;
        if (guard.k[opd2515_guard::kInput].want == 0 && guard.k[opd2515_guard::kInput].used) sendSetting(opd2515_power::kSoccpPropInputSuspend, -1);
        if (guard.k[opd2515_guard::kOutput].want == 0 && guard.k[opd2515_guard::kOutput].used) sendSetting(opd2515_aux::kSoccpPropOutputSuspend, 1);
    }

    /// kOpdCharging...: at the charge limit; running from the battery on request; nobody knows the battery's temperature; not yet back at 5 V.
    /// The pumps go past both switches of the charger, so their sessions must end by themselves.
    uint32_t chargingPaused() const {
        return (__atomic_load_n(&chgLimitPaused, __ATOMIC_ACQUIRE) != 0u ? kOpdChargingAtLimit : 0u) |
               (__atomic_load_n(&chgSuspActive, __ATOMIC_ACQUIRE) != 0u ? kOpdChargingSuspended : 0u) |
               (guard.noTemp ? kOpdChargingNoTemp : 0u) | (guard.back.due ? kOpdChargingGiveBack : 0u);
    }

    void requestGuard() {
        __atomic_store_n(&guardReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    bool waits() const { return __atomic_load_n(&guardReq, __ATOMIC_ACQUIRE) != 0u; }

    // From the charging thread. The channel takes messages from anybody; whether they arrive nobody sees, the answers come to this loop.
    void doByHand(int step) {
        if (!chan || !isChannelUp()) return;
        const auto send = [this](uint32_t prop, int32_t val) { sendSetting(prop, val); };
        __atomic_store_n(&byHand, 1u, __ATOMIC_RELEASE);
        if (step == 0) {
            opd2515_guard::sayPumpsOver(send);
        } else {
            const uint64_t w = __atomic_load_n(&plugWord, __ATOMIC_ACQUIRE);
            opd2515_guard::inputByHand(((w >> 40) & 5u) != 0u || __atomic_load_n(&chgSuspActive, __ATOMIC_ACQUIRE) != 0u, send);   // tripped or off
        }
        __atomic_store_n(&byHand, 1u, __ATOMIC_RELEASE);   // the loop may have come back in between: once more after these
        requestGuard();
    }

    void holdInput(uint32_t on) {
        if (__atomic_exchange_n(&inputHeld, on, __ATOMIC_ACQ_REL) != on) requestGuard();
    }

    void setIcl(int32_t ua, uint32_t when) {
        const int32_t was = __atomic_load_n(&supply.iclUa, __ATOMIC_ACQUIRE);
        if (!opd2515_guard::supplyAgree(supply, ua, when) || was != ua) requestGuard();
    }

    uint32_t supplyCount() const { return __atomic_load_n(&supply.count, __ATOMIC_ACQUIRE); }

    bool inputIsOff() const {
        const opd2515_guard::Keep &k = guard.k[opd2515_guard::kInput];
        return k.used && k.want == 0 && opd2515_guard::keepDone(k);
    }

    // Before a sleep, from the power management's thread: all values once more, then until everything set is confirmed or refused; 3 s at most.
    int beforeSleep() {
        if (!wasUp) return wasOnline ? 1 : 0;
        __atomic_store_n(&goingToSleep, 1u, __ATOMIC_RELEASE);
        const uint32_t ask = __atomic_add_fetch(&wholeAsked, 1u, __ATOMIC_ACQ_REL);
        requestRefresh();
        bool read = false, done = false;
        for (unsigned i = 0u; i < 150u && !done; ++i) {
            IOSleep(20);
            read = static_cast<int32_t>(__atomic_load_n(&wholeDone, __ATOMIC_ACQUIRE) - ask) >= 0;
            done = read && opd2515_guard::guardSettled(guard);
        }
        if (!done) sm8845_usbcon_printf("\r\n[bat] before the sleep: %s\r\n", read ? "not every setting is confirmed" : "not everything was read in 3 s");
        return wasOnline || kept ? 1 : 0;
    }

    void afterSleep() {
        __atomic_store_n(&goingToSleep, 0u, __ATOMIC_RELEASE);
        requestRefresh();
    }

    int guardLine(char *out, uint32_t size) const {
        using namespace opd2515_guard;
        const Keep *k = guard.k;
        return snprintf(out, size, "fv=%d%s fcc=%d%s out=%d%s in=%d%s capped=%u notemp=%u held=%u odd=%u",
                        k[kVolt].used ? k[kVolt].want : -1, keepDone(k[kVolt]) ? "" : "?", k[kCurr].used ? k[kCurr].want : -1, keepDone(k[kCurr]) ? "" : "?",
                        k[kOutput].used ? k[kOutput].want : 1, keepDone(k[kOutput]) ? "" : "?", k[kInput].used ? k[kInput].want : -1,
                        keepDone(k[kInput]) ? "" : "?", guard.capped ? 1u : 0u, guard.noTemp ? 1u : 0u, inputHeld, oddSets);
    }

    // Not older than two rounds on battery.
    int getSoccpTemp(int32_t *outCentiC) const {
        const int32_t val = vals[kIdxOemTemp];
        if (sampleAge(kIdxOemTemp) > 2u * kRestRefreshMs + kReqTimeoutMs || !opd2515_watch::tempInRange(val)) return -1;
        if (outCentiC) *outCentiC = val;
        return 0;
    }

    int requestSoccpGetRo(uint32_t prop) {
        if (!wasUp) return -19;
        __atomic_store_n(&oemGetPendingProp, prop, __ATOMIC_RELEASE);
        __atomic_store_n(&oemGetProp, prop, __ATOMIC_RELEASE);
        __atomic_store_n(&oemGetReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
        return 0;
    }

    int requestSoccpSet(uint32_t prop, int32_t val) {
        if (!wasUp || !ringLock) return -19;
        bool queued = false;
        IOSimpleLockLock(ringLock);
        for (uint32_t i = 0u; i < oemSetCount; ++i) {
            uint32_t slot = (oemSetHead + i) % kOemSetQCap;
            if (oemSetQ[slot].prop == prop) {
                oemSetQ[slot].val = val;
                queued = true;
                break;
            }
        }
        if (!queued && oemSetCount < kOemSetQCap) {
            uint32_t slot = (oemSetHead + oemSetCount) % kOemSetQCap;
            oemSetQ[slot].prop = prop;
            oemSetQ[slot].val  = val;
            oemSetCount++;
            queued = true;
        }
        IOSimpleLockUnlock(ringLock);
        if (!queued) return -16; // EBUSY
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
        return 0;
    }

    uint32_t expectSet(uint32_t prop) {
        const uint32_t seq = __atomic_load_n(&oemSetSeq, __ATOMIC_ACQUIRE);
        __atomic_store_n(&oemSetWant, prop, __ATOMIC_RELEASE);
        return seq;
    }

    int requestPdoRo() {
        if (!wasUp) return -19;
        __atomic_store_n(&pdoValid, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&pdoReq, 1u, __ATOMIC_RELEASE);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
        return 0;
    }

    int getSoccpLast(uint32_t prop, int32_t *outVal, int32_t *outRes) const {
        if (__atomic_load_n(&lastSoccpProp, __ATOMIC_ACQUIRE) != prop) return -1;
        if (outVal) *outVal = __atomic_load_n(&lastSoccpVal, __ATOMIC_ACQUIRE);
        if (outRes) *outRes = __atomic_load_n(&lastSoccpRes, __ATOMIC_ACQUIRE);
        return 0;
    }

    void getSoccpSeqs(uint32_t *outGetSeq, uint32_t *outSetSeq,
                      int32_t *outSetRes, uint32_t *outSetLen,
                      uint32_t *outPdoSeq) const {
        if (outGetSeq) *outGetSeq = __atomic_load_n(&oemGetSeq, __ATOMIC_ACQUIRE);
        if (outSetSeq) *outSetSeq = __atomic_load_n(&oemSetSeq, __ATOMIC_ACQUIRE);
        if (outSetRes) *outSetRes = __atomic_load_n(&lastSoccpSetRes, __ATOMIC_ACQUIRE);
        if (outSetLen) *outSetLen = __atomic_load_n(&lastSoccpSetLen, __ATOMIC_ACQUIRE);
        if (outPdoSeq) *outPdoSeq = __atomic_load_n(&pdoSeq, __ATOMIC_ACQUIRE);
    }

    void getRawStatus(int32_t *outBatStatus, int32_t *outRawUsbType,
                      uint32_t *outValidMask) const {
        if (outBatStatus) *outBatStatus = vals[0];
        if (outRawUsbType) *outRawUsbType = vals[13];
        if (outValidMask) *outValidMask = validMask;
    }

    int getPdoCache(uint32_t outPdos[7], uint32_t *outCount, uint32_t *outVmax, uint32_t *outImax) const {
        if (!__atomic_load_n(&pdoValid, __ATOMIC_ACQUIRE)) return -1;
        if (outPdos) memcpy(outPdos, pdoCache, sizeof(pdoCache));
        if (outCount) *outCount = pdoCount;
        if (outVmax) *outVmax = pdoVmax;
        if (outImax) *outImax = pdoImax;
        return 0;
    }

    void setFastChgInfo(uint32_t active, uint32_t vbusMv, uint32_t ibusMa) {
        __atomic_store_n(&fcVbusMv, vbusMv, __ATOMIC_RELEASE);
        __atomic_store_n(&fcIbusMa, ibusMa, __ATOMIC_RELEASE);
        if (__atomic_exchange_n(&fcActive, active, __ATOMIC_ACQ_REL) != active) requestRefresh();   // another pace
    }

    void setPumps(uint32_t on) { __atomic_store_n(&pumpsOn, on, __ATOMIC_RELEASE); }

    void setFastWatch(uint32_t on) {
        if (__atomic_exchange_n(&fcWatch, on, __ATOMIC_ACQ_REL) != on) requestRefresh();
    }

    void dump() {
        Opd2515BatteryTelemetry t = {};
        getTelemetry(&t);
        int bcAbs = (t.batCentiC < 0) ? -t.batCentiC : t.batCentiC;
        sm8845_usbcon_printf("\r\n[bat] up=%u pub=%u cyc=%u rx(tot=%u ok=%u err=%u notif=%u to=%u) valid=0x%x\r\n",
                             wasUp ? 1u : 0u, published ? 1u : 0u, cycles, rxTotal, rxOk, rxErr, rxNotif, timeouts, validMask);
        sm8845_usbcon_printf("[bat] power: battery_mv=%d battery_ma=%d dischg=%u power_mw=%d soc=%u%% bat_c=%d.%02d usb=%u(%dmV/%dmA)\r\n",
                             t.vbatMv, t.ibatMa, t.dischg, t.powerMw, t.socPct,
                             t.batCentiC / 100, bcAbs % 100, t.usbOnline, t.vbusMv, t.ibusMa);
        for (unsigned i = 0; i < kPollCount; ++i) {
            if ((validMask >> i) & 1u) {
                sm8845_usbcon_printf("[bat]   [%2u] op=0x%02x prop=%2u val=%d\r\n",
                                     i, kPollList[i].op, kPollList[i].prop, vals[i]);
            }
        }
    }
};

OSDefineMetaClassAndStructors(Opd2515Battery, IOPMPowerSource)

namespace {
bool gClassRegistered = false;
Opd2515Battery *gBattery = nullptr;
bool gResetHookRegistered = false;

void batteryResetHook(void) {
    if (gBattery) gBattery->emergencyRestoreSync();
}
}

extern "C" void opd2515_battery_init(void) {
    // Wait until explicitly started (`opd2515_battery_start_live`), keeping boot strictly zero-risk
}

extern "C" void opd2515_smc_publish(void);

extern "C" void opd2515_battery_start_live(void) {
    if (gBattery) return;
    opd2515_smc_publish();
    if (!gClassRegistered) {
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!handle) {
            sm8845_usbcon_printf("[bat] preModLoad failed\r\n");
            return;
        }
        opd2515_battery_static_init();
        if (OSMetaClass::postModLoad(handle)) {
            sm8845_usbcon_printf("[bat] postModLoad failed\r\n");
            return;
        }
        gClassRegistered = true;
    }
    gBattery = new Opd2515Battery;
    if (!gBattery || !gBattery->startBattery()) {
        sm8845_usbcon_printf("[bat] Opd2515Battery start failed\r\n");
        OSSafeReleaseNULL(gBattery);
        return;
    }
    if (!gResetHookRegistered) {
        sm8845_usbcon_register_reset_hook(batteryResetHook);
        gResetHookRegistered = true;
    }
    sm8845_usbcon_printf("[bat] Opd2515Battery registered on PMIC_RTR_SOCCP_APPS\r\n");
}

extern "C" void opd2515_battery_dump(void) {
    if (!gBattery) {
        sm8845_usbcon_printf("\r\n[bat] not started; run `rproc soccp` first\r\n");
        return;
    }
    gBattery->dump();
}

extern "C" void opd2515_battery_scan(void) {
    if (!gBattery) {
        sm8845_usbcon_printf("\r\n[bat] not started; run `rproc soccp` first\r\n");
        return;
    }
    gBattery->triggerScan();
}

extern "C" void opd2515_battery_get_telemetry(Opd2515BatteryTelemetry *out) {
    if (!out) return;
    if (!gBattery) {
        memset(out, 0, sizeof(*out));
        return;
    }
    gBattery->getTelemetry(out);
}

extern "C" void opd2515_battery_get_plug(Opd2515PlugState *out) {
    if (!out) return;
    *out = {};
    if (!gBattery) return;
    gBattery->plugState(out);
}

extern "C" void opd2515_battery_refresh_now(void) {
    if (gBattery) gBattery->requestRefresh();
}

extern "C" void opd2515_battery_look_for_plug(void) {
    if (gBattery) gBattery->requestPlugLook();
}

extern "C" void opd2515_battery_probe_susp_ro(void) {
    if (!gBattery) {
        sm8845_usbcon_printf("\r\n[bat] not started\r\n");
        return;
    }
    gBattery->requestProbeSuspRo();
}

extern "C" void opd2515_battery_probe_out_susp_ro(void) {
    if (!gBattery) {
        sm8845_usbcon_printf("\r\n[bat] not started\r\n");
        return;
    }
    gBattery->requestProbeOutSuspRo();
}

extern "C" int opd2515_battery_chg_suspend(uint32_t sec) {
    if (!gBattery) {
        sm8845_usbcon_printf("\r\n[bat] not started\r\n");
        return -19;
    }
    return gBattery->requestChgSuspend(sec);
}

// Tests with the cable in: macOS is told that there is none.
extern "C" void opd2515_battery_pretend(int on) {
    __atomic_store_n(&gPretendBattery, on ? 1u : 0u, __ATOMIC_RELEASE);
    if (!on && gBattery) gBattery->requestChgResume();
    sm8845_usbcon_printf("\r\n[bat] pretending to run on battery: %d\r\n", on);
}

extern "C" void opd2515_battery_chg_resume(void) {
    if (gBattery) gBattery->requestChgResume();
}

extern "C" void opd2515_battery_set_charge_limit(int enable, uint32_t limitPct) {
    if (!gBattery) {
        sm8845_usbcon_printf("\r\n[bat] not started\r\n");
        return;
    }
    gBattery->requestChargeLimit(enable != 0, limitPct);
}

extern "C" void opd2515_battery_set_bypass(uint32_t on) {
    if (gBattery) gBattery->requestBypass(on != 0u);
}

extern "C" void opd2515_battery_set_charge_gap(uint32_t percent) {
    if (gBattery) gBattery->requestGap(percent);
}

extern "C" void opd2515_battery_dump_charge_limit(void) {
    if (!gBattery) {
        sm8845_usbcon_printf("\r\n[bat] not started\r\n");
        return;
    }
    gBattery->dumpChargeLimit();
}

extern "C" int opd2515_battery_soccp_get_ro(uint32_t prop) {
    return gBattery ? gBattery->requestSoccpGetRo(prop) : -19;
}

extern "C" int opd2515_battery_soccp_set(uint32_t prop, int32_t val) {
    return gBattery ? gBattery->requestSoccpSet(prop, val) : -19;
}

extern "C" int opd2515_battery_req_pdo_ro(void) {
    return gBattery ? gBattery->requestPdoRo() : -19;
}

extern "C" int opd2515_battery_get_soccp_last(uint32_t prop, int32_t *outVal, int32_t *outRes) {
    return gBattery ? gBattery->getSoccpLast(prop, outVal, outRes) : -19;
}

extern "C" uint32_t opd2515_battery_expect_set(uint32_t prop) { return gBattery ? gBattery->expectSet(prop) : 0u; }

extern "C" void opd2515_battery_get_soccp_seqs(uint32_t *outGetSeq, uint32_t *outSetSeq,
                                               int32_t *outSetRes, uint32_t *outSetLen,
                                               uint32_t *outPdoSeq) {
    if (!gBattery) {
        if (outGetSeq) *outGetSeq = 0u;
        if (outSetSeq) *outSetSeq = 0u;
        if (outSetRes) *outSetRes = -19;
        if (outSetLen) *outSetLen = 0u;
        if (outPdoSeq) *outPdoSeq = 0u;
        return;
    }
    gBattery->getSoccpSeqs(outGetSeq, outSetSeq, outSetRes, outSetLen, outPdoSeq);
}

extern "C" void opd2515_battery_get_raw_status(int32_t *outBatStatus, int32_t *outRawUsbType,
                                               uint32_t *outValidMask) {
    if (!gBattery) {
        if (outBatStatus) *outBatStatus = -1;
        if (outRawUsbType) *outRawUsbType = -1;
        if (outValidMask) *outValidMask = 0u;
        return;
    }
    gBattery->getRawStatus(outBatStatus, outRawUsbType, outValidMask);
}

extern "C" int opd2515_battery_get_pdo_cache(uint32_t outPdos[7], uint32_t *outCount,
                                             uint32_t *outVmax, uint32_t *outImax) {
    return gBattery ? gBattery->getPdoCache(outPdos, outCount, outVmax, outImax) : -19;
}

extern "C" void opd2515_battery_set_fastchg_info(uint32_t active, uint32_t vbusMv, uint32_t ibusMa) {
    if (gBattery) gBattery->setFastChgInfo(active, vbusMv, ibusMa);
}

extern "C" void opd2515_battery_watch(uint32_t on, uint32_t when) {
    if (gBattery && (on == 0u || gBattery->supplyCount() == when)) gBattery->setFastWatch(on != 0u ? 1u : 0u);
}
extern "C" uint32_t opd2515_battery_supply(void) { return gBattery ? gBattery->supplyCount() : 0u; }

extern "C" void opd2515_battery_set_pumps(uint32_t on) {
    if (gBattery) gBattery->setPumps(on != 0u ? 1u : 0u);
}

extern "C" void opd2515_battery_hold_input(uint32_t on) {
    if (gBattery) gBattery->holdInput(on != 0u ? 1u : 0u);
}
extern "C" int opd2515_battery_waits(void) { return gBattery && gBattery->waits() ? 1 : 0; }
extern "C" void opd2515_battery_by_hand(int step) {
    if (gBattery) gBattery->doByHand(step);
}
extern "C" int opd2515_battery_input_is_off(void) { return gBattery && gBattery->inputIsOff() ? 1 : 0; }
extern "C" void opd2515_battery_set_icl(int32_t ua, uint32_t when) {
    if (gBattery) gBattery->setIcl(ua, when);
}
extern "C" int opd2515_battery_before_sleep(void) { return gBattery ? gBattery->beforeSleep() : 0; }
extern "C" void opd2515_battery_after_sleep(void) {
    if (gBattery) gBattery->afterSleep();
}
extern "C" int opd2515_battery_guard_line(char *out, uint32_t size) { return gBattery ? gBattery->guardLine(out, size) : 0; }

extern "C" uint32_t opd2515_battery_charging_paused(void) {
    return gBattery ? gBattery->chargingPaused() : 0u;
}

extern "C" int opd2515_battery_get_soccp_temp(int32_t *outCentiC) {
    return gBattery ? gBattery->getSoccpTemp(outCentiC) : -1;
}

extern "C" void opd2515_battery_get_charge_limit(uint8_t *outOn, uint8_t *outPct, uint8_t *outPaused) {
    if (!gBattery) {
        if (outOn) *outOn = 0u;
        if (outPct) *outPct = 80u;
        if (outPaused) *outPaused = 0u;
        return;
    }
    gBattery->getChargeLimitState(outOn, outPct, outPaused);
}

extern "C" int opd2515_pmic_glink_register_owner(uint32_t owner, OpdPmicGlinkStateCb onState,
                                                 OpdPmicGlinkRxCb onRx, void *ctx) {
    if (owner == 0u || owner == kBattmgrOwner) return -22;
    int slot = -1;
    glinkOwnerLock();
    for (uint32_t i = 0; i < kMaxGlinkOwners; ++i) {
        if (gGlinkOwners[i].owner == owner) { slot = static_cast<int>(i); break; }
        if (slot < 0 && gGlinkOwners[i].owner == 0u) slot = static_cast<int>(i);
    }
    if (slot >= 0) {
        gGlinkOwners[slot].owner   = owner;
        gGlinkOwners[slot].onState = onState;
        gGlinkOwners[slot].onRx    = onRx;
        gGlinkOwners[slot].ctx     = ctx;
    }
    glinkOwnerUnlock();
    if (slot < 0) return -28;
    return (gBattery && gBattery->isChannelUp()) ? 1 : 0;
}

extern "C" int opd2515_pmic_glink_send(const void *data, uint32_t len) {
    return gBattery ? gBattery->sendRaw(data, len) : -19;
}

extern "C" int opd2515_pmic_glink_is_up(void) {
    return (gBattery && gBattery->isChannelUp()) ? 1 : 0;
}

extern "C" void opd2515_battery_format_diag(char *buf, uint32_t bufSize) {
    if (!buf || !bufSize) return;
    glinkOwnerLock();
    const PollSnapshot s = gPollSnapshot;
    glinkOwnerUnlock();
    uint32_t depth, peak, full;
    opd2515_rproc_pmic_tx_stats(&depth, &peak, &full);
    const uint64_t now = nowMs();
    // No matching reply / finished cycle yet is distinct from a fresh one.
    const auto age = [now](uint64_t when) { return when ? static_cast<long long>(now - when) : -1LL; };
    snprintf(buf, bufSize,
             "up=%u cyc=%u cur=%u/%u infl=%u retry=%u scan=%u ok=%u err=%u to=%u "
             "sendErr=%u sendDrop=%u lastRc=%d lastOp=0x%x lastProp=%u ageMs=%lld finAgeMs=%lld "
             "rFire=%u reqFire=%u rxDrop=%u mis=%u recov=%u down=%u upC=%u tErr=%u "
             "txQ=%u/24 txQMax=%u txFull=%u reqArm=%u",
             s.up, s.cycles, s.cursor, kPollCount, s.inFlight, s.retryPending, s.scanning,
             s.rxOk, s.rxErr, s.timeouts, s.sendErr, s.sendDrop, s.lastSendRc, s.lastSendOp,
             s.lastSendProp, age(s.lastProgressMs), age(s.lastFinishMs), s.refreshFire, s.reqFire,
             __atomic_load_n(&rxDrop, __ATOMIC_RELAXED), s.rxMismatch, s.recoverStall,
             s.chanDownCnt, s.chanUpCnt, __atomic_load_n(&timerAddErr, __ATOMIC_RELAXED),
             depth, peak, full, s.reqArm);
}
#endif // OPD2515_BATTERY_POLL_HOST_TEST
