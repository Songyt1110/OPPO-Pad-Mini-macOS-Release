// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515 / SM8845P): 67W Fast Charging Driver (Phase C0-S1 + C1 + C2 SuperVOOC v5).
//
// Hardware topology (verified live on Boot S1 & from capture/live.dts):
//   - Master SC8547D (0x6A, id=0x49): i2c@1988000 (TLMM GPIO 80 SDA / 81 SCL, IRQ GPIO 61)
//   - Slave  SC8547D (0x6A, id=0x49): i2c@a8c000  (TLMM GPIO 44 SDA / 45 SCL, IRQ GPIO 28; VBAT floating!)
//   - WAS4783 Switch (0x42, id=0x31): i2c@1990000 (TLMM GPIO 52 SDA / 53 SCL, shared w/ TFA9866)
//   - SOCCP PMIC-GLINK:               PMIC_RTR_SOCCP_APPS (owner=0x800a, via Opd2515Battery.cpp)
//
// Safety discipline (AGENTS.md):
//   - Default OFF at boot (enable via `s6 chg svooc on [10..61]`, `sysctl -w kern.opd2515_fastchg=20`,
//     or boot-arg `opd-fastchg=20`).
//   - NEVER switches WAS4783 away from USB(DP1/DN1) when attached to SDP/CDP (USB data host).
//   - Hardware OVP/OCP + 1s SC8547D watchdog (REG 0x09=0x13) armed before CHG_EN=1 on both CPs.
//   - Slave VBAT ADC reads ~7mV (floating pin on OPD2515); closed-loop uses master VBAT + SOCCP VBAT only.
//   - Lockless emergencyRestoreSync() registered on sm8845_usbcon_register_reset_hook().
//   - Gunyah EL2 ISV=1 compliant: explicit noinline ldr/str MMIO helpers.

#ifndef OPD2515_FASTCHG_HOST_TEST   // tests/fastchg_worker_host_test.cpp: the same file with a model in place of the kernel and of the wires
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <stdarg.h>
#include <string.h>

#include "Opd2515PowerProto.h"
#include "Opd2515FastChgProto.h"
#include "Opd2515UfcsProto.h"
#include "Opd2515DpProto.h"
#include "Opd2515ChargeGuard.h"

extern "C" {
#include "Opd2515FastChg.h"
#include "Opd2515Usb.h"
#include "Opd2515Dp.h"
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
void sm8845_usbcon_printf(const char *fmt, ...) __printflike(1, 2);
void sm8845_usbcon_register_reset_hook(void (*fn)(void));
void opd2515_battery_get_telemetry(Opd2515BatteryTelemetry *out);
int  opd2515_buttons_is_screen_off(void);
uint8_t opd2515_thermal_get_charge_pressure(void);
int armcpu_spi_share(uint32_t intid, void (*handler)(void *), void *context);   // UniXNU drivers/ArmCpu
int armcpu_spi_mask(uint32_t intid, bool masked);
}
#endif

namespace {

using namespace opd2515_fastchg;

volatile uint32_t gChargeFast = 0u;   // kern.opd2515.charge_mode

#ifndef OPD2515_FASTCHG_HOST_TEST
// ---- Gunyah EL2 ISV=1 Safe MMIO ----
__attribute__((noinline))
uint32_t mmioRd32(volatile uint8_t *base, uint64_t off) {
    uint32_t v = 0;
    uintptr_t a = reinterpret_cast<uintptr_t>(base) + static_cast<uintptr_t>(off);
    __asm__ volatile("ldr %w0, [%1]\n\tdsb ld" : "=r"(v) : "r"(a) : "memory");
    return v;
}

__attribute__((noinline))
void mmioWr32(volatile uint8_t *base, uint64_t off, uint32_t v) {
    uintptr_t a = reinterpret_cast<uintptr_t>(base) + static_cast<uintptr_t>(off);
    __asm__ volatile("dsb st\n\tstr %w0, [%1]\n\tdsb sy" : : "r"(v), "r"(a) : "memory");
}

struct Window {
    IOMemoryMap *map = nullptr;
    volatile uint8_t *va = nullptr;
    bool open(uint64_t phys, uint64_t size) {
        if (va) return true;
        IODeviceMemory *mem = IODeviceMemory::withRange(phys, size);
        if (!mem) return false;
        map = mem->map(kIOMapAnywhere | kIOMapInhibitCache);
        mem->release();
        va = map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()) : nullptr;
        return va != nullptr;
    }
    void close() {
        if (map) { map->release(); map = nullptr; }
        va = nullptr;
    }
};

// ---- Open-Drain TLMM Bit-Bang I2C (100 kHz default; 400 kHz for VOOCPHY TX window) ----
struct BbI2cBus {
    Window wSda, wScl;
    uint32_t savedSda = 0u, savedScl = 0u;
    uint32_t halfTicks = 1u, msTicks = 1000u;
    bool active = false;

    static constexpr uint32_t kOeBit     = 1u << 9;
    static constexpr uint32_t kEgpioPres = 1u << 11;
    static constexpr uint32_t kEgpioEn   = 1u << 12;

    void waitHalf() const {
        const uint64_t end = mach_absolute_time() + halfTicks;
        while (mach_absolute_time() < end) {}
    }
    void pinInit(volatile uint8_t *va) const {
        uint32_t v = mmioRd32(va, 0x00u) & ~0x3ffu;
        mmioWr32(va, 0x04u, 0u);
        v |= 3u;
        if (v & kEgpioPres) v |= kEgpioEn;
        mmioWr32(va, 0x00u, v);
    }
    void low(volatile uint8_t *va) const { mmioWr32(va, 0x00u, mmioRd32(va, 0x00u) | kOeBit); }
    void rel(volatile uint8_t *va) const { mmioWr32(va, 0x00u, mmioRd32(va, 0x00u) & ~kOeBit); }
    uint32_t lvl(volatile uint8_t *va) const { return mmioRd32(va, 0x04u) & 1u; }

    bool sclHigh() const {
        rel(wScl.va);
        const uint64_t end = mach_absolute_time() + msTicks;
        while (!lvl(wScl.va)) {
            if (mach_absolute_time() > end) return false;
        }
        waitHalf();
        return true;
    }
    void start() const {
        rel(wSda.va); (void)sclHigh();
        low(wSda.va); waitHalf();
        low(wScl.va); waitHalf();
    }
    void stop() const {
        low(wSda.va); waitHalf();
        (void)sclHigh();
        rel(wSda.va); waitHalf();
    }
    void busClear() const {
        rel(wSda.va); waitHalf();
        for (int i = 0; i < 9; ++i) {
            low(wScl.va); waitHalf();
            (void)sclHigh();
        }
        low(wScl.va); waitHalf();
        stop();
    }
    bool outByte(uint8_t b) const {
        for (int i = 7; i >= 0; --i) {
            if ((b >> i) & 1u) rel(wSda.va); else low(wSda.va);
            waitHalf();
            if (!sclHigh()) return false;
            low(wScl.va); waitHalf();
        }
        rel(wSda.va); waitHalf();
        if (!sclHigh()) return false;
        const bool ack = (lvl(wSda.va) == 0u);
        low(wScl.va); waitHalf();
        return ack;
    }
    uint8_t inByte(bool sendAck) const {
        uint8_t b = 0u;
        rel(wSda.va);
        for (int i = 7; i >= 0; --i) {
            waitHalf();
            (void)sclHigh();
            b |= static_cast<uint8_t>(lvl(wSda.va) << i);
            low(wScl.va);
        }
        if (sendAck) low(wSda.va);
        waitHalf();
        (void)sclHigh();
        low(wScl.va);
        rel(wSda.va);
        waitHalf();
        return b;
    }

    __attribute__((noinline))
    bool begin(uint32_t gpioSda, uint32_t gpioScl, uint32_t halfNs = 5000u) {
        uint64_t t = 0ULL;
        nanoseconds_to_absolutetime(halfNs, &t);
        halfTicks = t ? static_cast<uint32_t>(t) : 1u;
        nanoseconds_to_absolutetime(1000000ULL, &t);
        msTicks = t ? static_cast<uint32_t>(t) : 1000u;
        if (!wSda.open(kTlmmPhys + static_cast<uint64_t>(gpioSda) * kTlmmStride, 0x1000ULL) ||
            !wScl.open(kTlmmPhys + static_cast<uint64_t>(gpioScl) * kTlmmStride, 0x1000ULL)) {
            wSda.close(); wScl.close();
            return false;
        }
        savedSda = mmioRd32(wSda.va, 0x00u);
        savedScl = mmioRd32(wScl.va, 0x00u);
        pinInit(wSda.va);
        pinInit(wScl.va);
        waitHalf(); waitHalf();
        active = true;
        if (!lvl(wSda.va) || !lvl(wScl.va)) busClear();
        return lvl(wSda.va) && lvl(wScl.va);
    }

    __attribute__((noinline))
    void end() {
        if (!active) return;
        mmioWr32(wSda.va, 0x00u, savedSda);
        mmioWr32(wScl.va, 0x00u, savedScl);
        wSda.close(); wScl.close();
        active = false;
    }

    __attribute__((noinline))
    int readReg8(uint8_t addr, uint8_t reg, uint8_t *outVal) const {
        for (int tries = 0; tries < 3; ++tries) {
            start();
            if (!outByte(static_cast<uint8_t>(addr << 1)) || !outByte(reg)) {
                stop(); busClear(); continue;
            }
            start();
            if (!outByte(static_cast<uint8_t>((addr << 1) | 1u))) {
                stop(); busClear(); continue;
            }
            *outVal = inByte(false);
            stop();
            return 0;
        }
        return -1;
    }

    __attribute__((noinline))
    int readBlock(uint8_t addr, uint8_t startReg, uint8_t *outBuf, uint32_t len) const {
        if (!outBuf || len == 0u) return -1;
        for (int tries = 0; tries < 3; ++tries) {
            start();
            if (!outByte(static_cast<uint8_t>(addr << 1)) || !outByte(startReg)) {
                stop(); busClear(); continue;
            }
            start();
            if (!outByte(static_cast<uint8_t>((addr << 1) | 1u))) {
                stop(); busClear(); continue;
            }
            for (uint32_t i = 0u; i < len; ++i) {
                outBuf[i] = inByte((i + 1u) < len);
            }
            stop();
            return 0;
        }
        return -1;
    }

    __attribute__((noinline))
    int writeReg8(uint8_t addr, uint8_t reg, uint8_t val) const {
        for (int tries = 0; tries < 3; ++tries) {
            start();
            const bool ok = outByte(static_cast<uint8_t>(addr << 1)) &&
                            outByte(reg) && outByte(val);
            stop();
            if (ok) return 0;
            busClear();
        }
        return -1;
    }

    __attribute__((noinline))
    int writeReg16Pair(uint8_t addr, uint8_t reg, uint8_t b0, uint8_t b1) const {
        for (int tries = 0; tries < 2; ++tries) {
            start();
            const bool ok = outByte(static_cast<uint8_t>(addr << 1)) &&
                            outByte(reg) && outByte(b0) && outByte(b1);
            stop();
            if (ok) return 0;
            busClear();
        }
        return -1;
    }
};
#endif

// ---- The pump's interrupt line ----
// GPIO 61, falling edge, like the stock driver (IRQF_TRIGGER_FALLING). It arrives through the interrupt all pins share: device tree
// "qcom,alor-tlmm", interrupts = <0 0xd0 4>. Bits of the pin's interrupt register (+8) from Linux pinctrl-alor.c: 0 on, 1 polarity,
// 2-3 edge, 4 raw status, 8-10 which processor (3 = this one); +0xc bit 0 = fired, cleared by writing 0.
// The pin needs its pull-up ("charging_inter_active" in the device tree): the pump only pulls it down. The firmware leaves a pull-down
// there, with which the line reads low for ever.
// While the interrupt does not work the pump's registers are read every 150 us, which costs up to half a core.
constexpr uint32_t kPinsIntId = 32u + 0xd0u;
constexpr uint32_t kPinIntrCfg = 0x08u, kPinIntrStatus = 0x0cu;
constexpr uint32_t kPinPullUp = 3u, kPinCtlMask = 0x3ffu;   // +0: pull, function (0 = plain pin), drive strength, output
constexpr uint32_t kPumpStrangersMax = 64u, kPumpMissedMax = 3u;

struct PumpIrq {
    Window pin;                          // mapped once and kept, the handler may run at any time
    volatile uint32_t listening = 0u;    // a session waits
    volatile uint32_t seq = 0u;
    volatile uint64_t at = 0ULL;
    volatile uint32_t strangers = 0u;    // in a row, not from our pin
    volatile uint32_t stormed = 0u;
    // The session's thread only:
    uint32_t seen = 0u;
    bool look = true;                    // read the pump even if nothing has fired
    uint32_t missed = 0u;                // frames in a row that came without an interrupt
    uint32_t cfgWas = 0u;
    int32_t rc = 1;
};
PumpIrq gPumpIrq;

void pumpIrqHandler(void *) {
    if (__atomic_load_n(&gPumpIrq.listening, __ATOMIC_ACQUIRE) != 0u && (mmioRd32(gPumpIrq.pin.va, kPinIntrStatus) & 1u) != 0u) {
        mmioWr32(gPumpIrq.pin.va, kPinIntrStatus, 0u);
        gPumpIrq.strangers = 0u;
        __atomic_store_n(&gPumpIrq.at, mach_absolute_time(), __ATOMIC_RELEASE);
        __atomic_add_fetch(&gPumpIrq.seq, 1u, __ATOMIC_ACQ_REL);
        thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gPumpIrq.seq)));
        return;
    }
    // Another pin whose interrupt nobody answers would keep the shared line up for ever.
    gPumpIrq.strangers = gPumpIrq.strangers + 1u;
    if (gPumpIrq.strangers >= kPumpStrangersMax) {
        (void)armcpu_spi_mask(kPinsIntId, true);
        __atomic_store_n(&gPumpIrq.stormed, 1u, __ATOMIC_RELEASE);
    }
}

void pumpIrqStop() {
    if (__atomic_load_n(&gPumpIrq.listening, __ATOMIC_ACQUIRE) == 0u) return;
    mmioWr32(gPumpIrq.pin.va, kPinIntrCfg, gPumpIrq.cfgWas);
    (void)armcpu_spi_mask(kPinsIntId, true);
    __atomic_store_n(&gPumpIrq.listening, 0u, __ATOMIC_RELEASE);
}

bool pumpLineOpen() {
    if (!gPumpIrq.pin.open(kTlmmPhys + static_cast<uint64_t>(kGpioMasterIrq) * kTlmmStride, 0x1000ULL)) return false;
    mmioWr32(gPumpIrq.pin.va, 0x00u, (mmioRd32(gPumpIrq.pin.va, 0x00u) & ~kPinCtlMask) | kPinPullUp);
    return true;
}

bool pumpLineLow() { return (mmioRd32(gPumpIrq.pin.va, 0x04u) & 1u) == 0u; }

void pumpIrqStart() {
    gPumpIrq.look = true;
    if (gPumpIrq.stormed != 0u) return;
    gPumpIrq.cfgWas = mmioRd32(gPumpIrq.pin.va, kPinIntrCfg);
    const uint32_t cfg = (gPumpIrq.cfgWas & ~((7u << 8) | (3u << 2) | 1u)) | (3u << 8) | (1u << 4) | (2u << 2) | (1u << 1);
    mmioWr32(gPumpIrq.pin.va, kPinIntrCfg, cfg);
    mmioWr32(gPumpIrq.pin.va, kPinIntrStatus, 0u);   // turning the raw status on may count as an edge
    gPumpIrq.missed = 0u;
    gPumpIrq.strangers = 0u;
    gPumpIrq.seen = __atomic_load_n(&gPumpIrq.seq, __ATOMIC_ACQUIRE);
    __atomic_store_n(&gPumpIrq.listening, 1u, __ATOMIC_RELEASE);
    if (gPumpIrq.rc != 0) gPumpIrq.rc = armcpu_spi_share(kPinsIntId, pumpIrqHandler, nullptr);
    if (gPumpIrq.rc == 0) gPumpIrq.rc = armcpu_spi_mask(kPinsIntId, false);
    if (gPumpIrq.rc != 0) {
        pumpIrqStop();
        return;
    }
    mmioWr32(gPumpIrq.pin.va, kPinIntrCfg, cfg | 1u);
}

// Is there something to read? *fired: the pump has said so.
bool pumpDue(bool *fired) {
    const uint32_t seq = __atomic_load_n(&gPumpIrq.seq, __ATOMIC_ACQUIRE);
    *fired = seq != gPumpIrq.seen || pumpLineLow();
    gPumpIrq.seen = seq;
    return *fired || gPumpIrq.look || __atomic_load_n(&gPumpIrq.listening, __ATOMIC_ACQUIRE) == 0u;
}

// Asleep the pump's "adapter inserted" ends the sleep (pin 61 passes through the wake controller, Opd2515PmicIrq.cpp). Awake it stays
// masked like in the stock driver, the audio processor tells of the plug then.
constexpr uint8_t kScIntAdapter = 0x02u;   // the same bit in the flags and in the mask

void pumpNoteFrame(bool fired) {
    if (fired || __atomic_load_n(&gPumpIrq.listening, __ATOMIC_ACQUIRE) == 0u) gPumpIrq.missed = 0u;
    else if (++gPumpIrq.missed >= kPumpMissedMax) pumpIrqStop();   // frames come and no interrupt does
}

// Until the pump pulls its line low. After ms without that its registers are read all the same.
__attribute__((noinline))
void pumpWait(uint32_t ms) {
    gPumpIrq.look = true;
    if (__atomic_load_n(&gPumpIrq.listening, __ATOMIC_ACQUIRE) == 0u || gPumpIrq.stormed != 0u) {
        IODelay(150u);
        return;
    }
    (void)assert_wait_timeout(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gPumpIrq.seq)), THREAD_UNINT, ms, NSEC_PER_MSEC);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (__atomic_load_n(&gPumpIrq.seq, __ATOMIC_ACQUIRE) != gPumpIrq.seen || pumpLineLow()) {
        (void)clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    gPumpIrq.look = thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT;
}

constexpr uint32_t kTraceCap = 8192u;

struct FastChgState {
    IOLock *lock = nullptr;
    IOLock *soccpLock = nullptr;
    IOLock *wasLock = nullptr;
    IOSimpleLock *logLock = nullptr;
    bool inited = false;
    bool resetHooked = false;
    bool sysctlRegistered = false;
    volatile uint32_t workerRunning = 0u;
    volatile uint32_t armedLevel = 0u;    // 0 = OFF, 10..61 = max 100 mA/unit
    volatile uint32_t activeMode = kFcModeIdle;
    volatile uint32_t pdOverrideMv = 0u;
    volatile uint32_t ppsOverrideActive = 0u;
    volatile uint32_t hwTouched = 0u;     // 1 if WAS4783 switched or CP armed/enabled
    volatile uint32_t sessionActive = 0u; // 1 while in SuperVOOC or PPS CP session
    volatile uint32_t busUser = kBusFree;
    DirectOver over = {};
    uint8_t plugCapWas = opd2515_plug::kCapFull;
    uint8_t adapterHot = 0u;
    uint32_t lowFullMs = 0u;
    bool ucpOn = false;
    uint8_t masterId = kScId8547D;
    uint8_t slaveId  = kScId8547D;
    bool masterCpOn = false;
    bool slaveCpOn  = false;
    bool buckSuspended = false;
    uint64_t buckHeldMs = 0ULL;
    volatile uint32_t asleep = 0u;        // the tablet goes to sleep: no session
    volatile uint32_t resting = 0u;       // and the worker has seen it
    bool cpWorkNotified = false;
    bool wasSwitched = false;
    bool pdProbedThisPlug = false;
    uint8_t noHsStreak = 0u;
    uint8_t ppsFailStreak = 0u;
    uint32_t ufcsFails = 0u;               // since the plug was put in, worker only
    uint64_t ufcsNotBeforeMs = 0ULL;
    volatile uint32_t badCable = 0u;       // how often the adapter has called the cable bad since then
    // Since the plug was put in. Written by the worker, taken back when the plug is pulled (opd2515_fastchg_note_vbus).
    SvoocKeep keep = {};                   // battery driver's work loop only
    volatile uint32_t returns = 0u;        // keep.returns for the worker
    volatile uint32_t dealtWith = 0u;      // a session was begun or a voltage may have been agreed: VBUS going away can be our own doing
    volatile uint32_t usbBad = 0u;         // it says the cable is bad: ordinary charging until VBUS goes away
    volatile uint32_t full = 0u;           // charged as far as fast charging goes
    volatile uint32_t txFails = 0u, garbled = 0u, maxGapMs = 0u, maxAnswerUs = 0u;
    volatile int32_t contact = -1;
    volatile uint32_t ufcsAsk = 0u;        // "s6 chg ufcs": the worker asks the adapter once
    volatile uint64_t settleUntilMs = 0ULL;
    uint8_t capHold = 61u;                 // svoocHoldThermalCap
    uint32_t ppsReqMv = 0u;
    uint32_t ppsReqMa = 0u;
    int32_t lastLoggedP12 = -9999;
    int32_t lastLoggedP67 = -9999;
    opd2515_guard::PlugSeen plug = {};     // whose all this is, worker only
    volatile uint32_t unplugs = 0u;        // counted by opd2515_fastchg_note_vbus
    uint64_t pdAgreedMs = 0ULL;
    uint32_t pdStuck = 0u;                 // times in a row 5 V were not confirmed
    PdLow pdLow = {};
    PdSelection pdSel = {};
    PpsHandoffGate ppsHandoff = {};
    DualCpState dualCp = {};
    SvoocFsm fsm = {};
    CgclState cgcl = {};
    SvoocCurveState curve = {};
    SvoocThermalGate gate = {};
    Opd2515BatteryTelemetry tel = {};      // a session's newest look at the battery, worker only
    // Supervision by the battery driver: opd2515_fastchg_hung.
    thread_t worker = THREAD_NULL;
    volatile uint32_t beat = 0u;           // the worker's sign of life
    volatile uint32_t revoked = 0u;        // the charger was taken away from it: nothing begins any more until a restart
    opd2515_guard::Quiet quiet = {};       // battery driver's work loop only
    opd2515_guard::Quiet asked = {};       // the other way round, worker only
    uint32_t byHand = 0u;                  // so often has the worker given the input back itself
    opd2515_watch::SampleRest sampleRest = {};   // after a fault of the battery's readings, worker only
    Sc8547Adc masterAdc = {};
    Sc8547Adc slaveAdc  = {};
    uint8_t dumpBuf[64];
    uint8_t adcBuf[10];
    uint8_t statBuf[10];
    bool statRead;                               // the last look at a pump has filled it
    uint32_t pdoBuf[kPpsMaxPdos];
    uint8_t ufcsBuf[opd2515_ufcs::kMaxMsg];
    char traceBuf[kTraceCap];
    uint32_t traceLen = 0u;
    char traceOut[kTraceCap];
    char diagBuf[2048];
    struct sysctl_oid oidCtrl;
    struct sysctl_oid oidLog;
    struct sysctl_oid oidDiag;
};

FastChgState gFc;

uint64_t nowMs() {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

__attribute__((noinline))
void traceAppendLine(const char *fmt, ...) __printflike(1, 2);

__attribute__((noinline))
void traceAppendLine(const char *fmt, ...) {
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    const uint64_t ms = nowMs();
    int n0 = snprintf(line, sizeof(line), "[%llu.%03llu] ",
                      static_cast<unsigned long long>(ms / 1000ULL),
                      static_cast<unsigned long long>(ms % 1000ULL));
    if (n0 < 0) n0 = 0;
    int n1 = vsnprintf(line + n0, sizeof(line) - static_cast<size_t>(n0), fmt, ap);
    va_end(ap);
    if (n1 < 0) n1 = 0;
    size_t total = static_cast<size_t>(n0 + n1);
    if (total + 2u >= sizeof(line)) total = sizeof(line) - 2u;
    line[total++] = '\n';
    line[total] = '\0';

    // The trace holds about half a minute. What tells why charging changed is also kept in the console log.
    if (strncmp(fmt, "session start", 13) == 0 || strncmp(fmt, "teardown", 8) == 0 || strncmp(fmt, "session end", 11) == 0 ||
        strncmp(fmt, "VBUS", 4) == 0 || strncmp(fmt, "THERM", 5) == 0 || strncmp(fmt, "LOW CURRENT", 11) == 0) {
        sm8845_usbcon_printf("[chg] %s", line);
    }

    if (gFc.logLock) IOSimpleLockLock(gFc.logLock);
    if (gFc.traceLen + total >= kTraceCap) {
        const size_t drop = (kTraceCap / 2u);
        if (gFc.traceLen > drop) {
            memmove(gFc.traceBuf, gFc.traceBuf + drop, gFc.traceLen - drop);
            gFc.traceLen -= static_cast<uint32_t>(drop);
        } else {
            gFc.traceLen = 0u;
        }
    }
    memcpy(gFc.traceBuf + gFc.traceLen, line, total);
    gFc.traceLen += static_cast<uint32_t>(total);
    gFc.traceBuf[gFc.traceLen] = '\0';
    if (gFc.logLock) IOSimpleLockUnlock(gFc.logLock);
}

uint32_t readGpioInputLevel(uint32_t gpio) {
    Window w;
    if (!w.open(kTlmmPhys + static_cast<uint64_t>(gpio) * kTlmmStride, 0x1000ULL)) return 9u;
    const uint32_t lvl = mmioRd32(w.va, 0x04u) & 1u;
    w.close();
    return lvl;
}

uint32_t parseU32(const char *&p) {
    while (*p == ' ') p++;
    uint32_t v = 0u;
    while (*p >= '0' && *p <= '9') {
        v = v * 10u + static_cast<uint32_t>(*p - '0');
        p++;
    }
    return v;
}

// A sign of life, once in every round of whatever may take longer. Only from the worker: the console asks the firmware through the same
// functions, and that says nothing about the worker.
void alive() {
    if (current_thread() == gFc.worker) (void)__atomic_add_fetch(&gFc.beat, 1u, __ATOMIC_RELEASE);
}
bool revoked() { return __atomic_load_n(&gFc.revoked, __ATOMIC_SEQ_CST) != 0u; }
bool workerHangs() { return revoked() && __atomic_load_n(&gFc.workerRunning, __ATOMIC_ACQUIRE) != 0u; }

// One question to the firmware at a time. A worker that hangs may never give this back: then the console gets no answer instead of hanging too.
bool soccpTake() {
    if (workerHangs() && current_thread() != gFc.worker) return false;
    if (gFc.soccpLock) IOLockLock(gFc.soccpLock);
    alive();
    return true;
}

__attribute__((noinline))
bool fetchSoccpPropRoEx(uint32_t prop, int32_t *outVal, int32_t *outRes) {
    if (outRes) *outRes = -16;
    if (!soccpTake()) return false;
    uint32_t seq0 = 0u;
    opd2515_battery_get_soccp_seqs(&seq0, nullptr, nullptr, nullptr, nullptr);
    if (opd2515_battery_soccp_get_ro(prop) != 0) {
        if (gFc.soccpLock) IOLockUnlock(gFc.soccpLock);
        if (outRes) *outRes = -19;
        return false;
    }
    bool ok = false;
    int32_t val = 0, res = -110;
    for (int i = 0; i < 25; ++i) {
        IOSleep(10);
        alive();
        uint32_t seq1 = 0u;
        opd2515_battery_get_soccp_seqs(&seq1, nullptr, nullptr, nullptr, nullptr);
        if (seq1 == seq0) continue;
        int32_t v = 0, r = -1;
        if (opd2515_battery_get_soccp_last(prop, &v, &r) == 0) {
            val = v;
            res = r;
            ok = (r == 0);
            break;
        }
    }
    if (gFc.soccpLock) IOLockUnlock(gFc.soccpLock);
    if (outVal) *outVal = val;
    if (outRes) *outRes = res;
    return ok;
}

__attribute__((noinline))
bool fetchSoccpPropRo(uint32_t prop, int32_t *outVal) {
    return fetchSoccpPropRoEx(prop, outVal, nullptr);
}

uint32_t armedNow() { return revoked() || __atomic_load_n(&gFc.asleep, __ATOMIC_ACQUIRE) != 0u ? 0u : __atomic_load_n(&gFc.armedLevel, __ATOMIC_ACQUIRE); }

// How long the firmware may take for an answer. The stock driver gives it 2.5 s (BC_WAIT_TIME_MS, oplus_hal_adsp.h:128). Not here:
//   - Under running pumps nobody may be away for long: after a second without a look at their registers their own watchdog stops them, and a new
//     PPS voltage is two settings in a round that takes 200 ms anyway.
//   - A sleep waits 5 s for this thread to end its session, with several settings on the way.
//   - With the pumps off and nobody waiting it does no harm, a second then.
// Whoever sends must go on correctly when the answer comes later still: the firmware has taken it all the same.
constexpr uint32_t kSetWaitMs = 300u, kSetWaitQuietMs = 1000u;
uint32_t setWaitMs() { return gFc.masterCpOn || gFc.slaveCpOn || armedNow() == 0u ? kSetWaitMs : kSetWaitQuietMs; }
constexpr int kSetNoAnswer = -110;   // sent, and nobody has answered yet

__attribute__((noinline))
int sendSoccpSetSync(uint32_t prop, int32_t val, int32_t *outRes, uint32_t *outLen) {
    if (!soccpTake()) return -16;
    const uint32_t seq0 = opd2515_battery_expect_set(prop);
    const int rc = opd2515_battery_soccp_set(prop, val);
    if (rc != 0) {
        (void)opd2515_battery_expect_set(kNoSetProp);
        if (gFc.soccpLock) IOLockUnlock(gFc.soccpLock);
        if (outRes) *outRes = rc;
        if (outLen) *outLen = 0u;
        return rc;
    }
    int ret = kSetNoAnswer;
    int32_t res = kSetNoAnswer;
    uint32_t slen = 0u;
    for (uint32_t ms = 0u; ms < setWaitMs(); ms += 10u) {
        IOSleep(10);
        alive();
        uint32_t seq1 = 0u;
        opd2515_battery_get_soccp_seqs(nullptr, &seq1, &res, &slen, nullptr);
        if (seq1 != seq0) {
            ret = 0;
            break;
        }
    }
    if (ret != 0) {
        (void)opd2515_battery_expect_set(kNoSetProp);   // too late: it must not pass for the answer to the next one
        res = kSetNoAnswer;                             // and this is still the one before
    }
    if (gFc.soccpLock) IOLockUnlock(gFc.soccpLock);
    if (outRes) *outRes = res;
    if (outLen) *outLen = slen;
    return ret;
}

__attribute__((noinline))
bool fetchPdosFresh(uint32_t outPdos[kPpsMaxPdos], uint32_t *outCnt,
                    uint32_t *outVmax, uint32_t *outImax) {
    if (!soccpTake()) return false;
    uint32_t seq0 = 0u;
    opd2515_battery_get_soccp_seqs(nullptr, nullptr, nullptr, nullptr, &seq0);
    if (opd2515_battery_req_pdo_ro() != 0) {
        if (gFc.soccpLock) IOLockUnlock(gFc.soccpLock);
        return false;
    }
    bool ok = false;
    for (int i = 0; i < 30; ++i) {
        IOSleep(10);
        alive();
        uint32_t seq1 = 0u;
        opd2515_battery_get_soccp_seqs(nullptr, nullptr, nullptr, nullptr, &seq1);
        if (seq1 != seq0) {
            ok = (opd2515_battery_get_pdo_cache(outPdos, outCnt, outVmax, outImax) == 0);
            break;
        }
    }
    if (gFc.soccpLock) IOLockUnlock(gFc.soccpLock);
    return ok;
}

// Verified live on OPD2515 SOCCP: kPropPpsVoltMv (29) MUST be written BEFORE kPropPpsCurrMa (30)
// because SOCCP triggers the USB-PD PPS Request packet upon receiving kPropPpsCurrMa.
__attribute__((noinline))
bool sendPpsReqSync(uint32_t mv, uint32_t ma) {
    int32_t rV = -1, rI = -1;
    gFc.ppsReqMv = mv;   // counts from now on: the adapter may follow long before the answer is here
    gFc.ppsReqMa = ma;
    const int rcV = sendSoccpSetSync(kPropPpsVoltMv, static_cast<int32_t>(mv), &rV, nullptr);
    const int rcI = sendSoccpSetSync(kPropPpsCurrMa, static_cast<int32_t>(ma), &rI, nullptr);
    return rcV == 0 && rV == 0 && rcI == 0 && rI == 0;
}

// ---- Low-level WAS4783 & SC8547D helpers (aligned with oplus_chg_v2.ko & oplus_typec_switch_i2c.ko) ----
// Shared mutex-protected bit-masked RMW: FastChg exclusively owns 0x04/0x05 mask 0x98,
// preserving DP AUX SBU bits [6:5] (mask 0x60) at all times.
__attribute__((noinline))
bool was4783SetFastChg(bool toFastChg) {
    if (gFc.wasLock) IOLockLock(gFc.wasLock);
    BbI2cBus bus;
    if (!bus.begin(kGpioSwSda, kGpioSwScl, 2500u)) {
        bus.end();
        if (gFc.wasLock) IOLockUnlock(gFc.wasLock);
        return false;
    }
    uint8_t st0 = 0u, cur04 = kWasEnDefault, cur05 = kWasSelUsb;
    if (bus.readReg8(kI2cAddrWas4783, kWasRegSwStatus0, &st0) != 0 ||
        bus.readReg8(kI2cAddrWas4783, kWasRegSwEnable, &cur04) != 0 ||
        bus.readReg8(kI2cAddrWas4783, kWasRegSwSelect, &cur05) != 0) {
        bus.end();
        if (gFc.wasLock) IOLockUnlock(gFc.wasLock);
        return false;
    }
    if (decodeWas4783Route(st0) == kWasRouteAudio) {
        bus.end();
        if (gFc.wasLock) IOLockUnlock(gFc.wasLock);
        return false;
    }
    uint8_t new04 = 0u, new05 = 0u;
    opd2515_dp::planWas4783FastChg(cur04, cur05, toFastChg, &new04, &new05);
    const bool ok = (bus.writeReg8(kI2cAddrWas4783, kWasRegSwSelect, new05) == 0) &&
                    (bus.writeReg8(kI2cAddrWas4783, kWasRegSwEnable, new04) == 0);
    if (ok && toFastChg) IOSleep(10);
    uint8_t rb = 0u;
    if (ok) (void)bus.readReg8(kI2cAddrWas4783, kWasRegSwStatus0, &rb);
    bus.end();
    if (gFc.wasLock) IOLockUnlock(gFc.wasLock);
    const uint8_t want = toFastChg ? 0x0fu : 0x05u;
    if (ok && (rb & 0x0fu) == want) {
        gFc.wasSwitched = toFastChg;
        return true;
    }
    return false;
}

static inline bool isFastChgBlockedByUsbOrDp() {
    return (opd2515_usb_is_host_active() != 0) ||
           (opd2515_usb_is_own_bus() != 0) ||
           (opd2515_usb_is_ufp_or_dp_active() != 0) ||
           (opd2515_dp_is_active() != 0);
}

__attribute__((noinline))
void sc8547InitDevice(BbI2cBus &bus, bool isSlave) {
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegAdcCtrl, 0x00u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVacOvp, 0x01u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVbusOvp, kScDtVbusOvp);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVbatOvp, kScDtVbatOvp);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegIbusOcp, isSlave ? kScDtIbusOcpSlave : kScDtIbusOcpMaster);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVbatOvpAlm, 0xbfu);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocCtrl, 0x00u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocMisc, 0x60u);
    uint8_t r09 = 0u;
    if (bus.readReg8(kI2cAddrSc8547, kScRegCtrl2Wdt, &r09) == 0) {
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegCtrl2Wdt, static_cast<uint8_t>(r09 | 0x10u));
    }
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegIntMask, 0x02u);
    if (!isSlave) {
        uint8_t r3b = 0u;
        if (bus.readReg8(kI2cAddrSc8547, kScRegOtgCtrl, &r3b) == 0) {
            (void)bus.writeReg8(kI2cAddrSc8547, kScRegOtgCtrl, static_cast<uint8_t>(r3b | 0x04u));
        }
    }
}

// The master pump's under-current protection.
__attribute__((noinline))
void setUcp(BbI2cBus &bus, bool on) {
    uint8_t r05 = 0u, r08 = 0u;
    if (bus.readReg8(kI2cAddrSc8547, kScRegIbusOcp, &r05) == 0) {
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegIbusOcp, ucpReg05(r05, on));
    }
    if (bus.readReg8(kI2cAddrSc8547, kScRegSsTimeout, &r08) == 0) {
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegSsTimeout, ucpReg08(r08, on));
    }
    gFc.ucpOn = false;
    if (!on || bus.readReg8(kI2cAddrSc8547, kScRegIbusOcp, &r05) != 0 || (r05 & 0x80u) != 0u) return;
    gFc.ucpOn = true;
    traceAppendLine("under-current protection on (05=%02x)", r05);
}

__attribute__((noinline))
void sc8547SvoocHwSetting(BbI2cBus &bus, bool isSlave) {
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVacOvp, 0x01u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVbusOvp, kScDtVbusOvp);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegIbusOcp, isSlave ? kScDtIbusOcpSlave : kScDtIbusOcpMaster);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegCtrl2Wdt, 0x13u); // 2:1 mode + 1s hardware WDT!
    uint8_t r11 = 0u;
    if (bus.readReg8(kI2cAddrSc8547, kScRegAdcCtrl, &r11) == 0) {
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegAdcCtrl, static_cast<uint8_t>(r11 | 0x80u));
    }
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegPmid2Out1, 0x70u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocCfg, 0xd1u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocMisc, 0x60u);
    if (!isSlave) setUcp(bus, false);
}

__attribute__((noinline))
void sc8547ResetVoocphy(BbI2cBus &bus, uint8_t devId, bool isSlave) {
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, sc8547ChgCtrlVal(devId, isSlave, false));
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVbatOvp, kScDtVbatOvp);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVacOvp, 0x01u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVbusOvp, kScDtVbusOvp);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegIbusOcp, isSlave ? kScDtIbusOcpSlave : kScDtIbusOcpMaster);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegCtrl2Wdt, 0x10u); // 2:1 mode, disable WDT while idle
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegAdcCtrl, 0x00u);
    if (!isSlave) {
        (void)bus.writeReg16Pair(kI2cAddrSc8547, kScRegVoocTxHi, 0x00u, 0x00u);
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocIntMask, 0x7fu);
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegDpdmCtrl, 0xc0u);
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocCtrl, 0x00u);
        (void)bus.writeReg16Pair(kI2cAddrSc8547, kScRegVoocPreHi, 0x00u, 0x00u);
    }
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegIntMask, 0x02u);
}

__attribute__((noinline))
void sc8547PpsHwSetting(BbI2cBus &bus, bool isSlave) {
    sc8547InitDevice(bus, isSlave);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVacOvp, 0x01u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVbusOvp, kScDtVbusOvp);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVbatOvp, kScDtVbatOvp);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegIbusOcp, isSlave ? kScDtIbusOcpSlave : kScDtIbusOcpMaster);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegCtrl2Wdt, 0x13u); // 2:1 mode + 1s hardware WDT!
    uint8_t r11 = 0u;
    if (bus.readReg8(kI2cAddrSc8547, kScRegAdcCtrl, &r11) == 0) {
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegAdcCtrl, static_cast<uint8_t>(r11 | 0x80u));
    }
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegPmid2Out1, 0x70u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocCtrl, 0x00u); // VOOCPHY strictly OFF for PPS
    if (!isSlave) {
        setUcp(bus, false);
    }
}

__attribute__((noinline))
bool sc8547StartVoocphy(BbI2cBus &bus) {
    uint8_t r07 = 0u;
    if (bus.readReg8(kI2cAddrSc8547, kScRegChgCtrl, &r07) != 0) return false;
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, static_cast<uint8_t>(r07 | 0x40u)); // REG_RST
    IOSleep(10);
    sc8547InitDevice(bus, false);
    (void)bus.writeReg16Pair(kI2cAddrSc8547, kScRegVoocPreHi, 0x00u, 0x00u);
    uint8_t r34 = 0u;
    if (bus.readReg8(kI2cAddrSc8547, kScRegVoocMisc, &r34) == 0) {
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocMisc, static_cast<uint8_t>(r34 | 0x40u));
    }
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegDpdmCtrl, 0x21u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocCtrl0, 0x00u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocCfg, 0xd1u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocIntMask, 0x05u);
    // Enable VOOCPHY & trigger handshake pulse
    return bus.writeReg8(kI2cAddrSc8547, kScRegVoocCtrl, 0x81u) == 0;
}

// An agreed voltage back to 5 V. It counts as there until the firmware has confirmed that it is gone, and is asked for again in the next round.
__attribute__((noinline))
bool dropPdVoltage(const char *why) {
    const uint32_t was = __atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE);
    int32_t res = -1;
    const int rc = sendSoccpSetSync(kPropFixedPdMv, 5000, &res, nullptr);
    const bool ok = rc == 0 && res == 0;
    if (ok) __atomic_store_n(&gFc.pdOverrideMv, 0u, __ATOMIC_RELEASE);
    if (ok || (gFc.pdStuck++ & 63u) == 0u) traceAppendLine("PD buck drop %u -> 5000mV: %s%s (rc=%d res=%d)", was, why, ok ? "" : ", NOT CONFIRMED, asking on", rc, res);
    if (ok) gFc.pdStuck = 0u;
    return ok;
}

// The battery's temperature. Of what the gauge reads too little while the pumps run the larger part is added back, not all of it: falls of less
// than 3 C from one reading to the next are not (Opd2515BatteryWatch.h).
bool batTemp(const Opd2515BatteryTelemetry &t, int32_t *outTemp) {
    *outTemp = t.watch.centiC;
    return t.watch.up && t.watch.tempOk;
}

// Both ways into the battery at once is what nobody has planned for: the charger's input goes off, and a session ends if that is not confirmed.
void holdBuck() {
    if (revoked()) return;   // the session ends in its next round
    gFc.buckSuspended = true;
    gFc.buckHeldMs = nowMs();
    opd2515_battery_hold_input(1u);
}
__attribute__((noinline))
bool buckStaysOn() {
    if (!opd2515_watch::inputStaysOn(gFc.sampleRest, gFc.buckSuspended, gFc.buckHeldMs, opd2515_battery_input_is_off() != 0, nowMs())) return false;
    traceAppendLine("the charger's input is not confirmed as off #%u", gFc.sampleRest.times);
    return true;
}

__attribute__((noinline))
void traceBatTemp(const Opd2515BatteryTelemetry &t) {
    if (t.batCentiC == gFc.lastLoggedP12 && t.watch.oemCentiC == gFc.lastLoggedP67) return;
    gFc.lastLoggedP12 = t.batCentiC;
    gFc.lastLoggedP67 = t.watch.oemCentiC;
    traceAppendLine("TEMP p12=%d p67=%d: %d, %d added back, ok %u", t.batCentiC, t.watch.oemCentiC, t.watch.centiC, t.watch.hidden, t.watch.tempOk ? 1u : 0u);
}

// Fresh and plausible values are the condition for every session. False: it is told in the log and there is a pause.
__attribute__((noinline))
bool batteryFit(const Opd2515BatteryTelemetry &t, const char *what) {
    const opd2515_watch::Fault fault = opd2515_watch::judge(t.watch);
    if (fault == opd2515_watch::kFine) return true;
    opd2515_watch::restAfterFault(gFc.sampleRest, nowMs());
    traceAppendLine("THERM/battery %s: %s (soc %u%%/%ums %dmV/%ums %dmA/%ums t=%d/%u/%ums raw %d/%d) #%u", what, opd2515_watch::faultName(fault), t.watch.socPct,
                    t.watch.ageMs[opd2515_watch::kSoc], t.watch.vbatMv, t.watch.ageMs[opd2515_watch::kVolt], t.watch.ibatMa,
                    t.watch.ageMs[opd2515_watch::kCurr], t.watch.centiC, t.watch.ageMs[opd2515_watch::kTemp], t.watch.ageMs[opd2515_watch::kOemTemp],
                    t.batCentiC, t.watch.oemCentiC, gFc.sampleRest.times);
    return false;
}

// The firmware was told that the pumps work: it hears of their end, twice if need be, before the charger gets its input back.
__attribute__((noinline))
void pumpsAreOver() {
    int32_t res = -1;
    int rc = sendSoccpSetSync(kPropCpWorkStart, 0, &res, nullptr);
    if (rc != 0 || res != 0) rc = sendSoccpSetSync(kPropCpWorkStart, 0, &res, nullptr);
    if (rc != 0 || res != 0) traceAppendLine("teardown: 'the pumps are over' NOT CONFIRMED (rc=%d res=%d)", rc, res);
    gFc.cpWorkNotified = false;
}

__attribute__((noinline))
void safeTeardownSession(const char *reason) {
    traceAppendLine("teardown: %s (mOn=%u sOn=%u sw=%u buck=%u)",
                    reason, gFc.masterCpOn ? 1u : 0u, gFc.slaveCpOn ? 1u : 0u,
                    gFc.wasSwitched ? 1u : 0u, gFc.buckSuspended ? 1u : 0u);
    alive();
    {
        BbI2cBus sb;
        if (sb.begin(kGpioSlaveSda, kGpioSlaveScl, 2500u)) {
            sc8547ResetVoocphy(sb, gFc.slaveId, true);
        }
        sb.end();
        gFc.slaveCpOn = false;
    }
    {
        BbI2cBus mb;
        if (mb.begin(kGpioMasterSda, kGpioMasterScl, 2500u)) {
            sc8547ResetVoocphy(mb, gFc.masterId, false);
        }
        mb.end();
        gFc.masterCpOn = false;
    }
    opd2515_battery_set_pumps(0u);
    if (gFc.wasSwitched) {
        (void)was4783SetFastChg(false);
    }
    if (__atomic_exchange_n(&gFc.ppsOverrideActive, 0u, __ATOMIC_ACQ_REL) != 0u) {
        // What the adapter was at counts as agreed until it is back at 5 V: applyFixedPdBuck asks on.
        if (gFc.ppsReqMv > 5000u) {
            __atomic_store_n(&gFc.pdOverrideMv, gFc.ppsReqMv, __ATOMIC_RELEASE);
            gFc.pdAgreedMs = nowMs();
        }
        (void)dropPdVoltage("PPS is over");
        gFc.ppsReqMv = 0u;
        gFc.ppsReqMa = 0u;
        IOSleep(120); // let PD source return to 5V before re-enabling main PMIC buck
    }
    if (gFc.cpWorkNotified) pumpsAreOver();
    if (gFc.buckSuspended) {
        gFc.buckSuspended = false;
        opd2515_battery_set_icl(-1, 0u);
        opd2515_battery_hold_input(0u);   // the battery driver gives it back, with the limits for this temperature first
    }
    opd2515_battery_set_fastchg_info(0u, 0u, 0u);
    gFc.dualCp = {};
    gFc.masterAdc = {};
    gFc.slaveAdc = {};
    __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.sessionActive, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.hwTouched, 0u, __ATOMIC_RELEASE);
}

// A pump begins to charge. Not any more once the charger was taken away from this thread, also when that happens at this very moment.
__attribute__((noinline))
bool pumpStart(BbI2cBus &bus, uint8_t devId, bool isSlave) {
    if (revoked()) return false;
    const bool ok = bus.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, sc8547ChgCtrlVal(devId, isSlave, true)) == 0;
    if (!revoked()) return ok;
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, sc8547ChgCtrlVal(devId, isSlave, false));
    traceAppendLine("%s pump: off again, the charger was taken back", isSlave ? "slave" : "master");
    return false;
}

__attribute__((noinline))
uint32_t readCpStatusAndAdc(BbI2cBus &bus, Sc8547Adc &outAdc, bool readAdc) {
    uint32_t faults = 0u;
    gFc.statRead = bus.readBlock(kI2cAddrSc8547, kScRegConvStat, gFc.statBuf, 10u) == 0;
    if (gFc.statRead) {
        // Block read 0x06..0x0f also reads 0x07 (resets 1s WDT!)
        faults = decodeSc8547Faults(gFc.statBuf[0], gFc.statBuf[3], gFc.statBuf[7], gFc.statBuf[9]);
    }
    if (readAdc) {
        uint8_t r11 = 0u;
        if (bus.readReg8(kI2cAddrSc8547, kScRegAdcCtrl, &r11) == 0 && (r11 & 0x80u)) {
            (void)bus.writeReg8(kI2cAddrSc8547, kScRegAdcCtrl, static_cast<uint8_t>(r11 | 0x20u));
            if (bus.readBlock(kI2cAddrSc8547, kScRegAdcIbusHi, gFc.adcBuf, 10u) == 0) {
                outAdc = decodeSc8547Adc10(gFc.adcBuf);
            }
            (void)bus.writeReg8(kI2cAddrSc8547, kScRegAdcCtrl, static_cast<uint8_t>(r11 & ~0x20u));
        }
    }
    return faults;
}

// Limit for a warm case (100 mA): the stock table for its temperature, and this driver's own pressure levels.
uint8_t caseCap(uint8_t cgcl, uint8_t press, int32_t batCentiC) {
    if (gChargeFast != 0u && batCentiC < kFastCaseFromCentiC) return 61u;
    const uint8_t p = thermalPressureMaxLevel(press);
    return (cgcl < p) ? cgcl : p;
}

CurveKind curveKind(uint32_t mode) { return mode == kFcModeUfcs ? kCurveUfcs : mode == kFcModePps ? kCurvePps : kCurveOwn; }

// The charging curve's level for now (100 mA), 0 = full.
__attribute__((noinline))
uint8_t curveNow(uint32_t socPct, int32_t batCentiC, uint32_t vbatMv, uint32_t ibusMa, uint32_t dtMs) {
    const uint8_t was = gFc.curve.band;
    const uint32_t mode = __atomic_load_n(&gFc.activeMode, __ATOMIC_ACQUIRE);
    bool again = false;
    const uint8_t level = svoocCurveFollow(gFc.curve, socPct, batCentiC, vbatMv, ibusMa, dtMs, gChargeFast != 0u, curveKind(mode), &again);
    if (again) traceAppendLine("BAND %u->%u at t=%d: %u00mA (soc=%u%% vb=%u fast=%u)", was, gFc.curve.band, batCentiC, level, socPct, vbatMv, gFc.curve.fast ? 1u : 0u);
    return level;
}

// Full by little current at a high voltage?
__attribute__((noinline))
bool lowCurrentNow(const Opd2515BatteryTelemetry &t, int32_t batCentiC, uint32_t vbatMv, uint32_t dtMs) {
    if (t.watch.ageMs[opd2515_watch::kCurr] > 3000u || !lowCurrentFull(gFc.lowFullMs, batCentiC, vbatMv, t.ibatMa, dtMs)) return false;
    traceAppendLine("FULL: only %dmA at %umV (t=%d soc=%u)", t.ibatMa, vbatMv, batCentiC, t.socPct);
    __atomic_store_n(&gFc.full, 1u, __ATOMIC_RELEASE);
    return true;
}

// The USB socket's temperature: the most current it allows (100 mA), 0 = not through the pumps and not above 5 V.
__attribute__((noinline))
uint8_t plugCap(bool *fine = nullptr) {
    Opd2515PlugState p = {};
    opd2515_battery_get_plug(&p);
    if (fine) *fine = p.fine != 0u;
    if (p.cap != gFc.plugCapWas) {
        traceAppendLine("USB PLUG %u->%u00mA (%d/%d C/10, read %u)", gFc.plugCapWas, p.cap, p.deciC[0], p.deciC[1], p.ok);
        gFc.plugCapWas = p.cap;
    }
    return p.cap;
}

__attribute__((noinline))
void runSvoocSession(uint8_t initLevel) {
    __atomic_store_n(&gFc.activeMode, kFcModeSvooc, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.sessionActive, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.hwTouched, 1u, __ATOMIC_RELEASE);
    Opd2515BatteryTelemetry &t0 = gFc.tel;
    opd2515_battery_get_telemetry(&t0);
    int32_t initTemp = 0;
    const bool fit = batteryFit(t0, "at the start") && batTemp(t0, &initTemp);
    const uint32_t initVbat = opd2515_watch::cellMv(t0.watch, 0u);
    uint8_t sessionCap = fit ? svoocCurveSelect(gFc.curve, t0.socPct, initTemp, initVbat, gChargeFast != 0u) : 0u;
    if (sessionCap == 0u) {
        __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.sessionActive, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.hwTouched, 0u, __ATOMIC_RELEASE);
        return;
    }
    gFc.cgcl.idx = 0u;
    gFc.lowFullMs = 0u;
    gFc.lastLoggedP12 = -9999;
    gFc.lastLoggedP67 = -9999;
    const uint8_t initCgcl = evalSvoocCgcl(gFc.cgcl, estimateShellDeciC(initTemp));
    gFc.capHold = 61u;
    uint8_t thermalCap = svoocHoldThermalCap(gFc.capHold, caseCap(initCgcl, opd2515_thermal_get_charge_pressure(), initTemp), t0.socPct);
    const uint32_t returns = __atomic_load_n(&gFc.returns, __ATOMIC_ACQUIRE);
    uint8_t effInit = (initLevel < sessionCap) ? initLevel : sessionCap;
    if (thermalCap < effInit) effInit = thermalCap;
    effInit = svoocKeepLimit(returns, effInit);
    uint8_t lastEffTarget = effInit;
    svoocFsmInit(gFc.fsm, effInit);
    gFc.dualCp = {};
    gFc.masterAdc = {};
    gFc.slaveAdc = {};
    traceAppendLine("session start: arm=%u00mA curve=%u00mA cgcl=%u00mA returns=%u eff=%u00mA soc=%u%% %umV t=%d",
                    initLevel, sessionCap, initCgcl, returns, effInit, t0.socPct, initVbat, initTemp);

    if (!was4783SetFastChg(true)) {
        safeTeardownSession("was4783-switch-fail");
        return;
    }

    BbI2cBus mb;
    if (!mb.begin(kGpioMasterSda, kGpioMasterScl, 1250u) || // ~400 kHz for <0.2ms TX
        !pumpLineOpen()) {
        mb.end();
        safeTeardownSession("master-bus-open-fail");
        return;
    }
    if (!sc8547StartVoocphy(mb)) {
        mb.end();
        safeTeardownSession("voocphy-init-fail");
        return;
    }
    pumpIrqStart();
    traceAppendLine("voocphy armed (0x2b=0x81, irq=%u rc=%d storm=%u), waiting 0xa8...", gPumpIrq.listening, gPumpIrq.rc, gPumpIrq.stormed);

    uint64_t lastRxMs = nowMs();
    uint64_t lastSlowMs = lastRxMs;
    uint32_t txFailCnt = 0u, garbledCnt = 0u;
    uint32_t gapStartMs = 0u, gapRunMs = 0u;   // longest silence before and after the pumps started
    uint32_t answerUs = 0u;                    // longest from the interrupt to the answer
    uint8_t oddCurrCnt = 0u;
    PumpLook look = {};
    uint32_t shiftedLogCnt = 0u;
    uint32_t lastSig = 0xffffffffu;
    uint32_t repCnt = 0u;
    uint64_t chargingSinceMs = 0ULL;
    const char *exitReason = "stopped";

    while (true) {
        alive();
        const uint32_t arm = armedNow();
        if (arm == 0u) { exitReason = "user-off"; break; }
        uint8_t effTarget = (arm < sessionCap) ? static_cast<uint8_t>(arm) : sessionCap;
        if (thermalCap < effTarget) effTarget = thermalCap;
        if (gFc.plugCapWas < effTarget) effTarget = gFc.plugCapWas;
        effTarget = svoocKeepLimit(returns, effTarget);
        if (effTarget != lastEffTarget) {
            traceAppendLine("TARGET %u->%u (arm=%u curve=%u therm=%u)",
                            lastEffTarget, effTarget, arm, sessionCap, thermalCap);
            lastEffTarget = effTarget;
        }
        svoocFsmSetTargetCurr(gFc.fsm, effTarget);

        bool justAnsweredRx = false;
        bool fired = false;
        const bool due = pumpDue(&fired);
        if (due) {
            uint8_t pair[2] = { 0u, 0u };
            if (mb.readBlock(kI2cAddrSc8547, kScRegVoocRxData, pair, 2u) == 0) {
                const uint8_t rx = pair[0];
                const uint8_t flag = pair[1];
                if (flag & kVoocFlagTxFail) {
                    const SvoocTxFail what = svoocFsmOnTxFail(gFc.fsm, flag);
                    txFailCnt++;
                    (void)__atomic_add_fetch(&gFc.txFails, 1u, __ATOMIC_ACQ_REL);
                    traceAppendLine("TX_FAIL rx=%02x fl=%02x last=%02x cnt=%u act=%u", rx, flag, gFc.fsm.lastCmdHandled, txFailCnt, what);
                    if (what == kTxFailRestart) { exitReason = "answer lost in the handshake"; break; }
                }
                if ((flag & kVoocFlagRxDone) && flag != 0x0fu) {
                    pumpNoteFrame(fired);
                    const uint64_t rxMs = nowMs();
                    if (gFc.fsm.firstFrameOk) {
                        const uint32_t gap = static_cast<uint32_t>(rxMs - lastRxMs);
                        uint32_t &most = gFc.masterCpOn ? gapRunMs : gapStartMs;
                        if (gap > most) most = gap;
                        if (gap > gFc.maxGapMs) gFc.maxGapMs = gap;
                    }
                    lastRxMs = rxMs;
                    Opd2515BatteryTelemetry &t = gFc.tel;
                    opd2515_battery_get_telemetry(&t);
                    const uint32_t totalIbus = gFc.masterAdc.ibusMa + (gFc.slaveCpOn ? gFc.slaveAdc.ibusMa : 0u);
                    const bool limPaused = (opd2515_battery_charging_paused() != 0u);
                    const bool safeOk = opd2515_watch::judge(t.watch) == opd2515_watch::kFine &&
                                        (checkFastChgSafety(true, 2u, t.watch.centiC, opd2515_watch::cellMv(t.watch, gFc.masterAdc.vbatMv),
                                                            t.socPct, 0u, limPaused, true, gChargeFast != 0u) == kSafeOk);
                    gFc.fsm.pumpsOn = gFc.masterCpOn;
                    const uint16_t rng = static_cast<uint16_t>(mach_absolute_time() ^ 0x5a3cu);
                    const SvoocStepOut step = svoocFsmOnRx(
                        gFc.fsm, rx, rng,
                        gFc.masterAdc.vbusMv, gFc.masterAdc.vsysMv,
                        t.vbatMv, totalIbus, safeOk || gFc.fsm.fastchgAllowedTx);
                    int txRc = 0;
                    if (step.sendTx) {
                        txRc = mb.writeReg16Pair(kI2cAddrSc8547, kScRegVoocTxHi, step.reg2c, step.reg2d);
                        if (gPumpIrq.listening != 0u) {
                            uint64_t ns = 0ULL;
                            absolutetime_to_nanoseconds(mach_absolute_time() - __atomic_load_n(&gPumpIrq.at, __ATOMIC_ACQUIRE), &ns);
                            const uint32_t us = static_cast<uint32_t>(ns / 1000ULL);
                            if (us < 40000u && us > answerUs) answerUs = us;
                            if (us < 40000u && us > gFc.maxAnswerUs) gFc.maxAnswerUs = us;
                        }
                        if (step.writePredataSame) {
                            (void)mb.writeReg16Pair(kI2cAddrSc8547, kScRegVoocPreHi, step.reg2c, step.reg2d);
                        }
                    }
                    justAnsweredRx = true;
                    if (step.garbled) {
                        garbledCnt++;
                        (void)__atomic_add_fetch(&gFc.garbled, 1u, __ATOMIC_ACQ_REL);
                        traceAppendLine("GARBLED rx=%02x fl=%02x cnt=%u%s", rx, flag, garbledCnt, step.abortSession ? " -> again" : "");
                    }
                    if (step.apAllowFastchg) {
                        traceAppendLine("ALLOW_FASTCHG! model=0x%02x suspBuck+cpStart+hwSet", gFc.fsm.adapterModel);
                        holdBuck();
                        (void)opd2515_battery_soccp_set(kPropCpWorkStart, 1);
                        gFc.cpWorkNotified = true;
                        (void)mb.writeReg16Pair(kI2cAddrSc8547, kScRegVoocPreHi, 0x02u, 0x20u); // 0x2002 LE
                        __atomic_store_n(&gFc.settleUntilMs, nowMs() + kSvoocSettleMs, __ATOMIC_RELEASE);
                        sc8547SvoocHwSetting(mb, false);
                        BbI2cBus sb;
                        if (sb.begin(kGpioSlaveSda, kGpioSlaveScl, 2500u)) {
                            sc8547SvoocHwSetting(sb, true);
                        }
                        sb.end();
                        IOSleep(15); // let ADC settle before first cmd 0x02
                    }
                    if (step.enableMasterCp && !gFc.masterCpOn) {
                        traceAppendLine("VBUS_OK! master CHG_EN=1 (vbus=%u vbat=%u)",
                                        gFc.masterAdc.vbusMv, gFc.masterAdc.vbatMv);
                        opd2515_battery_set_pumps(1u);
                        if (pumpStart(mb, gFc.masterId, false)) {
                            gFc.masterCpOn = true;
                            chargingSinceMs = nowMs();
                        }
                    }
                    // Refresh status (resets 1s WDT) + ADC after TX window is satisfied
                    const uint32_t mf = readCpStatusAndAdc(mb, gFc.masterAdc, gFc.fsm.fastchgAllowedTx);
                    if (mf != 0u && gFc.masterCpOn) {
                        traceAppendLine("MASTER FAULT=0x%x", mf);
                        exitReason = "master-fault";
                        break;
                    }
                    if (step.abortSession) {
                        traceAppendLine("FSM abort rx=%02x c=%02x loc=%04x far=%04x",
                                        rx, step.cmdHandled, gFc.fsm.codeIdLocal, gFc.fsm.codeIdFar);
                        exitReason = (step.cmdHandled == 0x09u) ? "usb-bad" : step.garbled ? "garbled" : "fsm-abort";
                        if (step.cmdHandled == 0x09u) {
                            __atomic_store_n(&gFc.usbBad, 1u, __ATOMIC_RELEASE);
                            __atomic_add_fetch(&gFc.badCable, 1u, __ATOMIC_ACQ_REL);
                        }
                        break;
                    }
                    const bool shiftedRx = ((rx >> 5) != 4u && (rx >> 5) != 5u && (rx >> 5) != 3u);
                    const uint32_t sig = (static_cast<uint32_t>(rx) << 24) |
                                         (static_cast<uint32_t>(step.cmdHandled) << 16) |
                                         (static_cast<uint32_t>(step.reg2c) << 8) | step.reg2d;
                    if (sig == lastSig && txRc == 0 && step.cmdHandled != 0x01u) {
                        repCnt++;
                        if (repCnt == 1u || (repCnt % 20u) == 0u) {
                            traceAppendLine("  ...repeat rx=%02x tx=%02x%02x x%u", rx, step.reg2c, step.reg2d, repCnt);
                        }
                    } else {
                        if (repCnt > 1u) {
                            traceAppendLine("  ...repeated x%u total", repCnt);
                        }
                        lastSig = sig;
                        repCnt = 0u;
                        if (gFc.fsm.rxFrames <= 30u || (gFc.fsm.rxFrames % 10u) == 0u ||
                            step.cmdHandled != 0x01u || (shiftedRx && shiftedLogCnt < 5u) || txRc != 0) {
                            if (shiftedRx) shiftedLogCnt++;
                            traceAppendLine("rx=%02x fl=%02x c=%02x p=%u h=%u tx=%02x%02x(%d) vb=%u vs=%u ib=%u+%u",
                                            rx, flag, step.cmdHandled,
                                            static_cast<unsigned>(gFc.fsm.protoType),
                                            static_cast<unsigned>(gFc.fsm.replyHead),
                                            step.reg2c, step.reg2d, txRc,
                                            gFc.masterAdc.vbusMv, gFc.masterAdc.vbatMv,
                                            gFc.masterAdc.ibusMa, gFc.slaveCpOn ? gFc.slaveAdc.ibusMa : 0u);
                        }
                    }
                } else {
                    (void)readCpStatusAndAdc(mb, gFc.masterAdc, false);
                }
            }
        }

        const uint64_t tNow = nowMs();
        const uint64_t idleMs = tNow - lastRxMs;
        if (!gFc.fsm.firstFrameOk && idleMs > 2500ULL) { exitReason = "no-handshake"; break; }
        // Before the pumps run silence does no harm. Only right after a look: this thread may have been held up.
        if (gFc.fsm.firstFrameOk && idleMs > (gFc.masterCpOn ? static_cast<uint64_t>(kSvoocSilenceMs) : 1000ULL) &&
            due) { exitReason = "silence"; break; }

        // Phase-lock slow-path I2C (slave CP reads/toggles) right after answering an RX frame
        // so it lands in the ~40 ms quiet window between heartbeats instead of colliding with
        // the 1.536 ms TX window. Fall back if idle >= 400 ms so WDT stays fed.
        const bool slowDue = ((tNow - lastSlowMs) >= kSvoocCurveTickMs) &&
                             (justAnsweredRx || !gFc.fsm.firstFrameOk || idleMs >= 400ULL);
        if (slowDue) {
            const uint32_t dtMs = (tNow > lastSlowMs) ? static_cast<uint32_t>(tNow - lastSlowMs) : kSvoocCurveTickMs;
            lastSlowMs = tNow;
            // Feed master WDT even between heartbeats
            (void)readCpStatusAndAdc(mb, gFc.masterAdc, gFc.masterCpOn);
            if (pumpStopped(look, gFc.ucpOn && gFc.masterCpOn, gFc.statRead, gFc.statBuf[0])) { exitReason = "pump-stopped"; break; }
            Opd2515BatteryTelemetry &t = gFc.tel;
            opd2515_battery_get_telemetry(&t);
            // First of all: does anybody know how the battery is? The adapter goes on by itself, also when the gauge has fallen silent.
            if (!batteryFit(t, "while charging")) { exitReason = "battery-unknown"; break; }
            if (gFc.masterCpOn && !t.watch.plug) { exitReason = "unplugged"; break; }
            if (buckStaysOn()) { exitReason = "buck-stays-on"; break; }
            if (plugCap() == 0u) { exitReason = "usb-plug-hot"; break; }
            int32_t effTemp = 0;
            const bool tOk = batTemp(t, &effTemp);
            if (gFc.masterCpOn) traceBatTemp(t);
            const uint32_t refVbat = opd2515_watch::cellMv(t.watch, gFc.masterAdc.vbatMv);
            const uint32_t ibNow = gFc.masterAdc.ibusMa + (gFc.slaveCpOn ? gFc.slaveAdc.ibusMa : 0u);
            if (gFc.masterCpOn && ucpDue(gFc.ucpOn, ibNow)) setUcp(mb, true);
            const bool limPaused = (opd2515_battery_charging_paused() != 0u);
            if (gFc.masterCpOn && (limPaused || !tOk || effTemp > kSafeMaxTempCentiC ||
                                   effTemp < kSafeMinTempCentiC || gFc.masterAdc.vbatMv > kSafeMaxPumpVbatMv)) {
                if (tOk) thermalGateOnTrip(gFc.gate, effTemp);
                traceAppendLine("SAFETY TRIP temp=%d(v=%u) vbat=%d/%u soc=%u lim=%u",
                                effTemp, tOk ? 1u : 0u, t.vbatMv, gFc.masterAdc.vbatMv, t.socPct, limPaused ? 1u : 0u);
                exitReason = limPaused ? "paused" : "safety-trip";
                break;
            }
            if (gFc.masterCpOn && (t.ibatMa > kSvoocMaxIbatMa || t.ibatMa < kSvoocMinIbatMa)) {
                if (++oddCurrCnt > kSvoocOddCurrTicks) {   // the stock driver calls this a bad connection
                    traceAppendLine("BATTERY CURRENT %dmA", t.ibatMa);
                    __atomic_store_n(&gFc.usbBad, 1u, __ATOMIC_RELEASE);
                    exitReason = "battery-current";
                    break;
                }
            } else {
                oddCurrCnt = 0u;
            }
            // 1. Charging curve
            const uint8_t curve = gFc.masterCpOn ? curveNow(t.socPct, effTemp, refVbat, ibNow, dtMs) : sessionCap;
            if (curve == 0u) {
                if (gFc.curve.band == kBandWarm) thermalGateOnTrip(gFc.gate, kSafeMaxTempCentiC);   // again when it is cooler
                else __atomic_store_n(&gFc.full, 1u, __ATOMIC_RELEASE);
                traceAppendLine("FULL temp=%d vbat=%d/%u soc=%u", effTemp, t.vbatMv, gFc.masterAdc.vbatMv, t.socPct);
                exitReason = "full";
                break;
            }
            if (gFc.masterCpOn && lowCurrentNow(t, effTemp, refVbat, dtMs)) { exitReason = "full"; break; }
            if (curve != sessionCap) {
                traceAppendLine("CURVE %u->%u (band=%u row=%u soc=%u%% t=%d vb=%d/%u)",
                                sessionCap, curve, gFc.curve.band, gFc.curve.row, t.socPct, effTemp, t.vbatMv, gFc.masterAdc.vbatMv);
                sessionCap = curve;
            }
            // 2. Hysteresis thermal cap: stock cgcl shell-temp table (38..44 C) x Stage 7 thermal pressure
            if (tOk) {
                const int32_t shellDeci = estimateShellDeciC(effTemp);
                const uint8_t newCgcl = evalSvoocCgcl(gFc.cgcl, shellDeci);
                const uint8_t press = opd2515_thermal_get_charge_pressure();
                const uint8_t newTherm = svoocHoldThermalCap(gFc.capHold, caseCap(newCgcl, press, effTemp), t.socPct);
                if (newTherm != thermalCap) {
                    traceAppendLine("THERM cap %u->%u (cgcl[%u]=%u p=%u shell=%d.%dC)",
                                    thermalCap, newTherm, gFc.cgcl.idx, newCgcl, press,
                                    shellDeci / 10, (shellDeci < 0 ? -shellDeci : shellDeci) % 10);
                    thermalCap = newTherm;
                }
            }
            if (gFc.masterCpOn) {
                const uint32_t totIbPre = ibNow;
                bool taperStuck = false;
                if (svoocFsmLowCurrent(gFc.fsm, totIbPre)) {
                    traceAppendLine("LOW CURRENT %umA for half a minute, wanted %u00mA, told %u00mA (fail=%u)",
                                    totIbPre, gFc.fsm.targetCurrLevel, gFc.fsm.sentCurrLevel, gFc.fsm.adjustFailCnt);
                }
                if (svoocFsmPollCurrWatchdog(gFc.fsm, totIbPre, &taperStuck)) {
                    traceAppendLine("CURR WDOG rearm 0x7f (sent=%u tgt=%u ib=%umA fail=%u)",
                                    gFc.fsm.sentCurrLevel, gFc.fsm.targetCurrLevel, totIbPre, gFc.fsm.adjustFailCnt);
                } else if (taperStuck) {
                    if (tOk && effTemp >= 4100) thermalGateOnTrip(gFc.gate, kSafeMaxTempCentiC);
                    traceAppendLine("TAPER STUCK abort (sent=%u tgt=%u ib=%umA)",
                                    gFc.fsm.sentCurrLevel, gFc.fsm.targetCurrLevel, totIbPre);
                    exitReason = "taper-stuck";
                    break;
                }
                BbI2cBus sb;
                if (sb.begin(kGpioSlaveSda, kGpioSlaveScl, 1250u)) {
                    const uint32_t sf = readCpStatusAndAdc(sb, gFc.slaveAdc, gFc.slaveCpOn);
                    if (sf != 0u && gFc.slaveCpOn) {
                        traceAppendLine("SLAVE FAULT=0x%x -> disable slave", sf);
                        (void)sb.writeReg8(kI2cAddrSc8547, kScRegChgCtrl,
                                           sc8547ChgCtrlVal(gFc.slaveId, true, false));
                        gFc.slaveCpOn = false;
                    } else {
                        const uint32_t totIb = gFc.masterAdc.ibusMa + (gFc.slaveCpOn ? gFc.slaveAdc.ibusMa : 0u);
                        const bool wantSlave = evalSlaveCpHyst(gFc.dualCp, totIb, 1400u, 1100u, 3u);
                        if (wantSlave && !gFc.slaveCpOn) {
                            sc8547SvoocHwSetting(sb, true);
                            if (pumpStart(sb, gFc.slaveId, true)) {
                                gFc.slaveCpOn = true;
                                traceAppendLine("SLAVE CP ON (totIb=%umA)", totIb);
                            }
                        } else if (!wantSlave && gFc.slaveCpOn) {
                            (void)sb.writeReg8(kI2cAddrSc8547, kScRegChgCtrl,
                                               sc8547ChgCtrlVal(gFc.slaveId, true, false));
                            gFc.slaveCpOn = false;
                            traceAppendLine("SLAVE CP OFF (totIb=%umA)", totIb);
                        }
                    }
                }
                sb.end();
                const uint32_t totIb = gFc.masterAdc.ibusMa + (gFc.slaveCpOn ? gFc.slaveAdc.ibusMa : 0u);
                opd2515_battery_set_fastchg_info(1u, gFc.masterAdc.vbusMv, totIb);
            }
        }

        // A frame comes every 44..48 ms and its answer is due within 1.5 ms.
        const uint64_t afterMs = nowMs();
        const uint64_t sinceRx = (afterMs >= lastRxMs) ? (afterMs - lastRxMs) : 0ULL;
        if (gPumpIrq.listening != 0u && !(due && !justAnsweredRx && pumpLineLow())) {
            pumpWait(50u);
        } else if (justAnsweredRx && gFc.masterCpOn && gFc.fsm.rxFrames > 20u &&
            gFc.fsm.currChangeReq == 0u && gFc.fsm.adjustState == 0u &&
            sinceRx < 28ULL) {
            IOSleep(static_cast<uint32_t>(28ULL - sinceRx));
        } else {
            IODelay(150u);
        }
    }

    // Snapshot master/slave fault status before tearing down for post-mortem diagnostics
    if (gFc.masterCpOn || gFc.slaveCpOn) {
        const uint32_t mf = readCpStatusAndAdc(mb, gFc.masterAdc, false);
        const uint8_t m06 = gFc.statBuf[0], m09 = gFc.statBuf[3], m0d = gFc.statBuf[7], m0f = gFc.statBuf[9];
        uint32_t sf = 0u;
        uint8_t s06 = 0u, s0f = 0u;
        BbI2cBus sb;
        if (sb.begin(kGpioSlaveSda, kGpioSlaveScl, 1250u)) {
            sf = readCpStatusAndAdc(sb, gFc.slaveAdc, false);
            s06 = gFc.statBuf[0]; s0f = gFc.statBuf[9];
        }
        sb.end();
        traceAppendLine("pre-td n=%u m(06=%02x 09=%02x 0d=%02x 0f=%02x f=%x) s(06=%02x 0f=%02x f=%x)",
                        gFc.fsm.rxFrames, m06, m09, m0d, m0f, mf, s06, s0f, sf);
    }

    if (gFc.fsm.firstFrameOk) {
        gFc.noHsStreak = 0u;
    } else if (strcmp(exitReason, "no-handshake") == 0 && gFc.noHsStreak < 255u) {
        gFc.noHsStreak++;
        if (gFc.noHsStreak >= kMaxNoHandshakeRetries) {
            traceAppendLine("no-handshake limit (%u) reached; pausing until unplug", gFc.noHsStreak);
        }
    }
    const uint32_t byIrq = gPumpIrq.listening;
    pumpIrqStop();
    mb.end();
    traceAppendLine("session end: %s after %u s of charging, frames=%u lost=%u garbled=%u silence=%u/%u ms irq=%u answer<=%uus",
                    exitReason, chargingSinceMs ? static_cast<uint32_t>((nowMs() - chargingSinceMs) / 1000ULL) : 0u,
                    gFc.fsm.rxFrames, txFailCnt, garbledCnt, gapStartMs, gapRunMs, byIrq, answerUs);
    __atomic_store_n(&gFc.settleUntilMs, 0ULL, __ATOMIC_RELEASE);
    safeTeardownSession(exitReason);
}

// ---- UFCS ----
// Like the stock driver (oplus_hal_sc8547d.c, ufcs_policy_engine.c): the pump's line driver sends, checks and acknowledges.
struct UfcsLink {
    BbI2cBus &bus;
    uint8_t number = 0u;
    uint32_t flags = 0u;       // seen and not used yet; reading the registers clears them
    uint32_t errors = 0u;      // every flag of the session, for the log
    bool quiet = false;        // a charging session: only what is unusual goes into the log
    opd2515_ufcs::Mode mode = {};
    opd2515_ufcs::SourceInfo src = {};
    opd2515_ufcs::Impedance way = {};
};

__attribute__((noinline))
bool ufcsWaitFlags(UfcsLink &l, uint32_t want, uint32_t ms) {
    alive();
    const uint64_t end = nowMs() + ms;
    for (uint32_t round = 1u;; ++round) {
        uint8_t f[3] = {}, kick = 0u;
        if ((round & 63u) == 0u) (void)l.bus.readReg8(kI2cAddrSc8547, kScRegChgCtrl, &kick);   // the pump's 1 s watchdog
        if (l.bus.readBlock(kI2cAddrSc8547, opd2515_ufcs::kRegFlag1, f, 3u) != 0) return false;
        const uint32_t now = opd2515_ufcs::flagWord(f[0], f[1], f[2]);
        l.flags |= now;
        l.errors |= now;
        if ((l.flags & want) != 0u) return true;
        if (nowMs() >= end) return false;
        IOSleep(1);
    }
}

__attribute__((noinline))
bool ufcsCtrl1(UfcsLink &l, uint8_t mask, uint8_t value) {
    uint8_t v = 0u;
    if (l.bus.readReg8(kI2cAddrSc8547, opd2515_ufcs::kRegCtrl1, &v) != 0) return false;
    return l.bus.writeReg8(kI2cAddrSc8547, opd2515_ufcs::kRegCtrl1, static_cast<uint8_t>((v & ~mask) | value)) == 0;
}

// True when the adapter has acknowledged it.
__attribute__((noinline))
bool ufcsSend(UfcsLink &l, uint32_t len) {
    using namespace opd2515_ufcs;
    IOSleep(kBetweenMs);
    (void)ufcsWaitFlags(l, 0u, 0u);                       // old flags away
    l.flags &= kFlagDataReady;
    if (l.bus.writeReg8(kI2cAddrSc8547, kRegTxLen, static_cast<uint8_t>(len)) != 0) return false;
    for (uint32_t i = 0u; i < len; ++i) {
        if (l.bus.writeReg8(kI2cAddrSc8547, static_cast<uint8_t>(kRegTxBuf + i), gFc.ufcsBuf[i]) != 0) return false;
    }
    if (!ufcsCtrl1(l, kCtrl1Send, kCtrl1Send)) return false;
    l.number = static_cast<uint8_t>((l.number + 1u) & 15u);
    const bool heard = ufcsWaitFlags(l, kFlagSent | kFlagAckTimeout | kFlagSendFail | kFlagHardReset | kFlagConflict, kAnswerMs);
    const bool ok = heard && (l.flags & kFlagSent) != 0u && (l.flags & (kFlagAckTimeout | kFlagSendFail | kFlagHardReset | kFlagConflict)) == 0u;
    if (!ok) traceAppendLine("UFCS send %02x failed: flags=0x%x", gFc.ufcsBuf[2], l.flags);
    return ok;
}

// The next message into ufcsBuf.
__attribute__((noinline))
bool ufcsReceive(UfcsLink &l, opd2515_ufcs::Msg &m, uint32_t ms) {
    using namespace opd2515_ufcs;
    if (!ufcsWaitFlags(l, kFlagDataReady | kFlagHardReset, ms) || (l.flags & kFlagHardReset) != 0u) return false;
    l.flags &= ~kFlagDataReady;
    uint8_t len = 0u;
    if (l.bus.readReg8(kI2cAddrSc8547, kRegRxLen, &len) != 0) return false;
    if (len > kMaxMsg) len = static_cast<uint8_t>(kMaxMsg);
    if (len == 0u || l.bus.readBlock(kI2cAddrSc8547, kRegRxBuf, gFc.ufcsBuf, len) != 0) return false;
    const bool ok = parse(gFc.ufcsBuf, len, m);
    const uint8_t *b = gFc.ufcsBuf;
    if (!l.quiet || !ok) traceAppendLine("UFCS got %u: %02x%02x %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%s", len, b[0], b[1], b[2], b[3], b[4], b[5],
                    b[6], b[7], b[8], b[9], b[10], b[11], ok ? "" : " (not understood)");
    return ok;
}

__attribute__((noinline))
bool ufcsAsk(UfcsLink &l, uint8_t command, uint8_t answer, opd2515_ufcs::Msg &m) {
    if (!ufcsSend(l, opd2515_ufcs::buildCtrl(gFc.ufcsBuf, l.number, command))) return false;
    for (int i = 0; i < 3; ++i) {
        if (!ufcsReceive(l, m, opd2515_ufcs::kAnswerMs)) break;
        if (m.type == opd2515_ufcs::kTypeData && m.command == answer) return true;
    }
    traceAppendLine("UFCS question %02x without an answer: flags=0x%x", command, l.errors);
    return false;
}

// D+/D- to the pump, handshake, and the fastest speed at which a ping is acknowledged.
__attribute__((noinline))
bool ufcsConnect(UfcsLink &l) {
    using namespace opd2515_ufcs;
    uint8_t r07 = 0u;
    if (l.bus.readReg8(kI2cAddrSc8547, kScRegChgCtrl, &r07) != 0) return false;
    (void)l.bus.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, static_cast<uint8_t>(r07 | 0x40u));
    IOSleep(10);
    sc8547InitDevice(l.bus, false);
    // Both lines down for a moment: the adapter forgets what it was doing.
    (void)l.bus.writeReg8(kI2cAddrSc8547, kRegDpdm, 0x31u);
    IOSleep(30);
    (void)l.bus.writeReg8(kI2cAddrSc8547, kRegDpdm, 0x01u);
    (void)l.bus.writeReg8(kI2cAddrSc8547, kRegCtrl1, kCtrl1On);
    (void)l.bus.writeReg8(kI2cAddrSc8547, kRegCtrl2, kCtrl2Clear);
    (void)l.bus.writeReg8(kI2cAddrSc8547, kRegMask1, 0x01u);
    (void)l.bus.writeReg8(kI2cAddrSc8547, kRegMask2, 0x40u);
    (void)l.bus.writeReg8(kI2cAddrSc8547, kRegTiming, 0x80u);
    (void)ufcsWaitFlags(l, 0u, 0u);
    for (int tries = 0; tries < 2; ++tries) {
        l.flags = 0u;
        if (!ufcsCtrl1(l, kCtrl1Handshake, kCtrl1Handshake)) return false;
        (void)ufcsWaitFlags(l, kFlagHandshakeOk | kFlagHandshakeFail, kHandshakeMs);
        if ((l.flags & (kFlagHandshakeOk | kFlagHandshakeFail)) == kFlagHandshakeOk) break;
        traceAppendLine("UFCS no handshake: flags=0x%x", l.flags);
        if (tries == 1) return false;
    }
    for (uint32_t baud = 0u; baud < kBauds; ++baud) {
        l.flags = 0u;
        if (!ufcsCtrl1(l, kCtrl1BaudMask, static_cast<uint8_t>(baud << kBaudShift))) return false;
        if (ufcsSend(l, buildCtrl(gFc.ufcsBuf, l.number, kPing))) {
            traceAppendLine("UFCS handshake ok, speed %u", baud == 0u ? 115200u : 115200u / (baud == 3u ? 6u : baud + 1u));
            l.errors = 0u;
            return true;
        }
    }
    return false;
}

// A ready adapter answers a request with ACCEPT and, once the voltage is there, POWER_READY.
__attribute__((noinline))
bool ufcsRequest(UfcsLink &l, uint32_t mv, uint32_t ma) {
    using namespace opd2515_ufcs;
    mv -= mv % l.mode.stepMv;
    ma -= ma % l.mode.stepMa;
    if (!ufcsSend(l, buildRequest(gFc.ufcsBuf, l.number, l.mode.index, mv, ma))) return false;
    bool accepted = false;
    for (int i = 0; i < 4; ++i) {
        Msg m;
        if (!ufcsReceive(l, m, accepted ? kPowerReadyMs : kAnswerMs)) break;
        if (m.type == kTypeCtrl && m.command == kAccept) accepted = true;
        if (m.type == kTypeCtrl && m.command == kPowerReady) return true;
        Refusal r;
        if (parseRefusal(m, r)) {
            traceAppendLine("UFCS refused %u mV %u mA: reason %u", mv, ma, r.reason);
            return false;
        }
    }
    traceAppendLine("UFCS request %u mV %u mA: no %s", mv, ma, accepted ? "power" : "answer");
    return false;
}

// What the adapter measures at its end; also keeps its watchdog content.
__attribute__((noinline))
bool ufcsSource(UfcsLink &l) {
    using namespace opd2515_ufcs;
    Msg m;
    return ufcsAsk(l, kGetSourceInfo, kSourceInfo, m) && parseSourceInfo(m, l.src);
}

// Pumps off, 5 V, good bye; an adapter that does not listen any more gets a hard reset.
__attribute__((noinline))
void ufcsLeave(UfcsLink &l) {
    using namespace opd2515_ufcs;
    (void)l.bus.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, sc8547ChgCtrlVal(gFc.masterId, false, false));
    gFc.masterCpOn = false;
    if (gFc.slaveCpOn) {
        BbI2cBus sb;
        if (sb.begin(kGpioSlaveSda, kGpioSlaveScl, 2500u) &&
            sb.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, sc8547ChgCtrlVal(gFc.slaveId, true, false)) == 0) gFc.slaveCpOn = false;
        sb.end();
    }
    const bool volts = l.mode.stepMv == 0u || l.mode.minMv > 5000u || ufcsRequest(l, 5000u, 1000u);
    if (!ufcsSend(l, buildCtrl(gFc.ufcsBuf, l.number, kExit)) || !volts) {
        (void)ufcsCtrl1(l, kCtrl1HardReset, kCtrl1HardReset);
        IOSleep(100);
    }
    const uint64_t since = nowMs();
    bool again = false;
    Back back = kBackThere;
    while (gFc.buckSuspended) {
        alive();
        gFc.masterAdc.vbusMv = kBackUnread;  // only what is measured now
        (void)readCpStatusAndAdc(l.bus, gFc.masterAdc, true);
        back = backStep(gFc.masterAdc.vbusMv, static_cast<uint32_t>(nowMs() - since), again);
        if (back == kBackThere || back == kBackGiveUp) break;
        if (back == kBackReset) {
            (void)ufcsCtrl1(l, kCtrl1HardReset, kCtrl1HardReset);
            again = true;
        }
        IOSleep(50);
    }
    (void)l.bus.writeReg8(kI2cAddrSc8547, kRegCtrl1, 0x00u);
    traceAppendLine("UFCS end: vbus=%dmV after %u ms%s%s, flags of all=0x%x", static_cast<int>(gFc.masterAdc.vbusMv), static_cast<uint32_t>(nowMs() - since),
                    again ? ", reset" : "", back == kBackGiveUp ? ", NOT 5 V" : "", l.errors);
}

// ---- USB-PD PPS Direct Charge (Dual SC8547D 2:1 CP) & Fixed PD Buck Control ----

__attribute__((noinline))
bool ppsInitMasterAndSlave(BbI2cBus &mb, bool reset) {
    uint8_t id = 0u, r07 = 0u;
    if (mb.readReg8(kI2cAddrSc8547, kScRegDeviceId, &id) != 0) return false;
    if (id == kScId8547D || id == kScId8547G) gFc.masterId = id;
    if (reset && mb.readReg8(kI2cAddrSc8547, kScRegChgCtrl, &r07) == 0) {
        (void)mb.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, static_cast<uint8_t>(r07 | 0x40u));
        IOSleep(10);
    }
    sc8547PpsHwSetting(mb, false);

    BbI2cBus sb;
    if (sb.begin(kGpioSlaveSda, kGpioSlaveScl, 2500u)) {
        uint8_t sid = 0u;
        if (sb.readReg8(kI2cAddrSc8547, kScRegDeviceId, &sid) == 0 &&
            (sid == kScId8547D || sid == kScId8547G)) {
            gFc.slaveId = sid;
        }
        sc8547PpsHwSetting(sb, true);
    }
    sb.end();
    IOSleep(40); // allow SC8547D ADC first conversion
    return true;
}

__attribute__((noinline))
void ppsUpdateSlaveCp(uint32_t masterIbusMa) {
    BbI2cBus sb;
    if (sb.begin(kGpioSlaveSda, kGpioSlaveScl, 2500u)) {
        const uint32_t sf = readCpStatusAndAdc(sb, gFc.slaveAdc, gFc.slaveCpOn);
        if (sf != 0u && gFc.slaveCpOn) {
            traceAppendLine("PPS SLAVE FAULT=0x%x -> disable slave", sf);
            (void)sb.writeReg8(kI2cAddrSc8547, kScRegChgCtrl,
                               sc8547ChgCtrlVal(gFc.slaveId, true, false));
            gFc.slaveCpOn = false;
        } else {
            const uint32_t totIb = masterIbusMa + (gFc.slaveCpOn ? gFc.slaveAdc.ibusMa : 0u);
            const bool wantSlave = evalSlaveCpHyst(gFc.dualCp, totIb, 1400u, 1100u, 3u);
            if (wantSlave && !gFc.slaveCpOn) {
                sc8547PpsHwSetting(sb, true);
                if (pumpStart(sb, gFc.slaveId, true)) {
                    gFc.slaveCpOn = true;
                    traceAppendLine("PPS SLAVE CP ON (totIb=%umA)", totIb);
                }
            } else if (!wantSlave && gFc.slaveCpOn) {
                (void)sb.writeReg8(kI2cAddrSc8547, kScRegChgCtrl,
                                   sc8547ChgCtrlVal(gFc.slaveId, true, false));
                gFc.slaveCpOn = false;
                traceAppendLine("PPS SLAVE CP OFF (totIb=%umA)", totIb);
            }
        }
    }
    sb.end();
}

__attribute__((noinline))
bool directAsk(UfcsLink *ufcs, uint32_t mv, uint32_t ma) {
    if (revoked()) return false;   // the charger's input may be on again
    return ufcs != nullptr ? ufcsRequest(*ufcs, mv, ma) : sendPpsReqSync(mv, ma);
}

__attribute__((noinline))
void directEnd(BbI2cBus &mb, UfcsLink *ufcs, const char *reason) {
    if (ufcs != nullptr) ufcsLeave(*ufcs);
    mb.end();
    safeTeardownSession(reason);
}

// Direct charging through the pumps with an adapter that sets its voltage as told: over USB-PD (PPS, the SOCCP asks) or, with a link,
// over UFCS. The link's bus is mb and already open.
__attribute__((noinline))
void runPpsSession(uint8_t initLevel, const PdSelection &sel, BbI2cBus &mb, UfcsLink *ufcs) {
    if (!sel.hasPps || isFastChgBlockedByUsbOrDp()) return;
    __atomic_store_n(&gFc.activeMode, ufcs != nullptr ? kFcModeUfcs : kFcModePps, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.sessionActive, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.hwTouched, 1u, __ATOMIC_RELEASE);

    Opd2515BatteryTelemetry &t0 = gFc.tel;
    opd2515_battery_get_telemetry(&t0);
    int32_t initTemp = 0;
    const bool fit = batteryFit(t0, "at the start") && batTemp(t0, &initTemp);
    const uint32_t initVbat = opd2515_watch::cellMv(t0.watch, 0u);
    const bool startFast = gChargeFast != 0u;
    uint8_t sessionCap = fit && directMayStart(t0.socPct, startFast) ?
        svoocCurveSelect(gFc.curve, t0.socPct, initTemp, initVbat, startFast, ufcs != nullptr ? kCurveUfcs : kCurvePps) : 0u;
    if (sessionCap == 0u || initVbat >= kPpsExitVbatMv) {
        __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.sessionActive, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.hwTouched, 0u, __ATOMIC_RELEASE);
        return;
    }

    gFc.cgcl.idx = 0u;
    gFc.lowFullMs = 0u;
    gFc.lastLoggedP12 = -9999;
    gFc.lastLoggedP67 = -9999;
    const uint8_t initCgcl = evalSvoocCgcl(gFc.cgcl, estimateShellDeciC(initTemp));
    uint8_t thermalCap = caseCap(initCgcl, opd2515_thermal_get_charge_pressure(), initTemp);
    const uint32_t pdoMaxMa = (sel.ppsMaxMa < kPpsHardMaxMa) ? sel.ppsMaxMa : kPpsHardMaxMa;
    uint32_t targetMa = static_cast<uint32_t>(initLevel) * 100u;
    if (static_cast<uint32_t>(sessionCap) * 100u < targetMa) targetMa = static_cast<uint32_t>(sessionCap) * 100u;
    if (static_cast<uint32_t>(thermalCap) * 100u < targetMa) targetMa = static_cast<uint32_t>(thermalCap) * 100u;
    if (pdoMaxMa < targetMa) targetMa = pdoMaxMa;
    if (targetMa < kPpsMinTargetMa) {
        __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.sessionActive, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.hwTouched, 0u, __ATOMIC_RELEASE);
        return;
    }

    gFc.dualCp = {};
    gFc.masterAdc = {};
    gFc.slaveAdc = {};
    traceAppendLine("PPS start: pdo[%u]=%u..%umV/%umA arm=%u00 curve=%u00 cgcl=%u00 tgt=%umA soc=%u%% t=%d",
                    sel.ppsIdx, sel.ppsMinMv, sel.ppsMaxMv, sel.ppsMaxMa,
                    initLevel, sessionCap, initCgcl, targetMa, t0.socPct, initTemp);

    if ((ufcs == nullptr && !mb.begin(kGpioMasterSda, kGpioMasterScl, 2500u)) || !ppsInitMasterAndSlave(mb, ufcs == nullptr)) {
        gFc.ppsFailStreak++;
        directEnd(mb, ufcs, "pps-cp-init-fail");
        return;
    }

    const uint32_t f0 = readCpStatusAndAdc(mb, gFc.masterAdc, true);
    uint32_t refVbat = opd2515_watch::cellMv(t0.watch, gFc.masterAdc.vbatMv);
    if (f0 != 0u || refVbat < kSafeMinVbatMv || refVbat >= kPpsExitVbatMv) {
        gFc.ppsFailStreak++;
        traceAppendLine("PPS pre-check fail f=0x%x vbat=%u", f0, refVbat);
        directEnd(mb, ufcs, "pps-precheck-fail");
        return;
    }

    // Suspend PMIC buck + notify SOCCP CP start, then pre-position PPS voltage to 2*VBAT+200mV
    holdBuck();
    (void)opd2515_battery_soccp_set(kPropCpWorkStart, 1);
    gFc.cpWorkNotified = true;
    if (ufcs == nullptr) __atomic_store_n(&gFc.ppsOverrideActive, 1u, __ATOMIC_RELEASE);

    uint32_t reqMv = ppsComputePrePosMv(refVbat, sel.ppsMinMv, sel.ppsMaxMv);
    uint32_t reqMa = ppsAlignMa((targetMa + 300u > pdoMaxMa) ? pdoMaxMa : (targetMa + 300u));
    if (reqMa < 1500u) reqMa = 1500u;
    if (!directAsk(ufcs, reqMv, reqMa)) {
        gFc.ppsFailStreak++;
        directEnd(mb, ufcs, "pps-req-fail");
        return;
    }

    bool preReady = false;
    for (int step = 0; step < 12; ++step) {
        IOSleep(150);
        alive();
        if (armedNow() == 0u) break;
        const uint32_t mf = readCpStatusAndAdc(mb, gFc.masterAdc, true);
        if (mf != 0u) {
            traceAppendLine("PPS pre-pos fault=0x%x", mf);
            break;
        }
        opd2515_battery_get_telemetry(&t0);
        if (opd2515_watch::judge(t0.watch) != opd2515_watch::kFine) break;
        refVbat = opd2515_watch::cellMv(t0.watch, gFc.masterAdc.vbatMv);
        if (ppsIsPrePosReady(gFc.masterAdc.vbusMv, refVbat)) {
            preReady = true;
            break;
        }
        if (step == 2 || step == 5 || step == 8) {
            const uint32_t adjMv = ppsAdjustPrePosMv(reqMv, gFc.masterAdc.vbusMv, refVbat,
                                                     sel.ppsMinMv, sel.ppsMaxMv);
            if (adjMv != reqMv) {
                reqMv = adjMv;
                (void)directAsk(ufcs, reqMv, reqMa);
            }
        }
    }
    if (!preReady) {
        traceAppendLine("PPS pre-pos timeout: req=%umV vbus=%umV vbat=%umV",
                        reqMv, gFc.masterAdc.vbusMv, refVbat);
        gFc.ppsFailStreak++;
        directEnd(mb, ufcs, "pps-prepos-timeout");
        return;
    }

    // Enable Master SC8547D 2:1 charge pump
    traceAppendLine("PPS VBUS_OK! master CHG_EN=1 (req=%umV/%umA vbus=%umV vbat=%umV)",
                    reqMv, reqMa, gFc.masterAdc.vbusMv, refVbat);
    opd2515_battery_set_pumps(1u);
    if (!pumpStart(mb, gFc.masterId, false)) {
        gFc.ppsFailStreak++;
        directEnd(mb, ufcs, "pps-master-en-fail");
        return;
    }
    gFc.masterCpOn = true;

    const char *exitReason = "stopped";
    uint64_t lastTickMs = nowMs();
    uint64_t lastPpsTxMs = lastTickMs;
    uint64_t lastLogMs = lastTickMs;
    const uint64_t cpStartMs = lastTickMs;
    uint32_t lastLoggedTgt = targetMa;
    PumpLook look = {};
    uint8_t lowIbusStreak = 0u;
    bool everCharged = false;
    uint32_t wayMa = kPpsHardMaxMa;          // what cable and plugs allow, UFCS only
    uint8_t deaf = 0u;
    gFc.over = {};
    gFc.adapterHot = 0u;

    while (true) {
        IOSleep(200);
        alive();
        const uint64_t tNow = nowMs();
        const uint32_t dtMs = (tNow > lastTickMs) ? static_cast<uint32_t>(tNow - lastTickMs) : 200u;
        lastTickMs = tNow;

        const uint32_t arm = armedNow();
        if (arm == 0u) { exitReason = "user-off"; break; }

        const uint32_t mf = readCpStatusAndAdc(mb, gFc.masterAdc, true);
        if (mf != 0u) {
            traceAppendLine("PPS MASTER FAULT=0x%x (06=%02x 09=%02x 0d=%02x 0f=%02x)",
                            mf, gFc.statBuf[0], gFc.statBuf[3], gFc.statBuf[7], gFc.statBuf[9]);
            exitReason = "pps-master-fault";
            break;
        }
        if (pumpStopped(look, true, gFc.statRead, gFc.statBuf[0])) {
            traceAppendLine("PPS master not switching (vbus=%u vbat=%u%s)",
                            gFc.masterAdc.vbusMv, gFc.masterAdc.vbatMv, gFc.statRead ? "" : ", it does not answer");
            exitReason = "pps-not-switching";
            break;
        }
        if (gFc.masterAdc.vbusMv > 11200u) {
            traceAppendLine("PPS SW VBUS OVP (%umV)", gFc.masterAdc.vbusMv);
            exitReason = "pps-vbus-ovp";
            break;
        }

        ppsUpdateSlaveCp(gFc.masterAdc.ibusMa);
        const uint32_t totIb = gFc.masterAdc.ibusMa + (gFc.slaveCpOn ? gFc.slaveAdc.ibusMa : 0u);
        if (totIb >= 800u) everCharged = true;
        if (ucpDue(gFc.ucpOn, totIb)) setUcp(mb, true);
        opd2515_battery_set_fastchg_info(1u, gFc.masterAdc.vbusMv, totIb);

        Opd2515BatteryTelemetry &t = gFc.tel;
        opd2515_battery_get_telemetry(&t);
        if (!t.watch.plug) { exitReason = "unplugged"; break; }
        if (!batteryFit(t, "while charging")) { exitReason = "battery-unknown"; break; }
        if (buckStaysOn()) { exitReason = "buck-stays-on"; break; }
        bool plugFine = false;
        const uint32_t plugMa = plugCap(&plugFine) * 100u;
        if (plugMa == 0u) { exitReason = "usb-plug-hot"; break; }
        int32_t effTemp = 0;
        const bool tOk = batTemp(t, &effTemp);
        traceBatTemp(t);
        refVbat = opd2515_watch::cellMv(t.watch, gFc.masterAdc.vbatMv);
        const bool limPaused = (opd2515_battery_charging_paused() != 0u);

        if (limPaused || !tOk || effTemp > kSafeMaxTempCentiC ||
            effTemp < kSafeMinTempCentiC || refVbat >= kPpsExitVbatMv ||
            t.socPct >= chargeMaxSoc(gChargeFast != 0u)) {
            if (tOk) thermalGateOnTrip(gFc.gate, effTemp);
            traceAppendLine("PPS EXIT safety/handoff temp=%d(v=%u) vbat=%u soc=%u lim=%u",
                            effTemp, tOk ? 1u : 0u, refVbat, t.socPct, limPaused ? 1u : 0u);
            exitReason = limPaused ? "paused" : (refVbat >= kPpsExitVbatMv ? "cv-handoff" : "safety-trip");
            break;
        }

        if (ufcs != nullptr) {
            // Every round, as the stock driver: is the adapter still there, and how much is lost on the way?
            if (ufcsSource(*ufcs)) {
                deaf = 0u;
                (void)ufcs->way.add(ufcs->src.mv, gFc.masterAdc.vbusMv, totIb);
                const uint32_t lim = ufcs->way.limitMa(plugFine);
                if (lim != wayMa && (lim < kPpsHardMaxMa || wayMa < kPpsHardMaxMa)) {
                    traceAppendLine("UFCS way %u mOhm (first %u), plug %s: %u mA", ufcs->way.mohm, ufcs->way.first, plugFine ? "fine" : "unknown or warm", lim);
                }
                wayMa = lim;
                if (wayMa == 0u) { exitReason = "ufcs-way"; break; }
                if (opd2515_plug::adapterHot(gFc.adapterHot, ufcs->src.plugC, t.ibatMa)) {
                    traceAppendLine("UFCS adapter's plug %dC", ufcs->src.plugC);
                    exitReason = "adapter-plug-hot";
                    break;
                }
            } else if ((ufcs->errors & opd2515_ufcs::kFlagHardReset) != 0u || ++deaf >= 3u) {
                exitReason = "ufcs-lost";
                break;
            }
        }

        // Low-current stall detection (after 3s startup grace)
        if ((tNow - cpStartMs) > 3000ULL) {
            if (totIb < 250u) {
                if (++lowIbusStreak >= 10u) {
                    exitReason = "pps-low-ibus";
                    break;
                }
            } else {
                lowIbusStreak = 0u;
            }
        }

        // Compute monotonic cell curve + CGCL shell temp + Stage 7 thermal pressure target
        const uint8_t curve = curveNow(t.socPct, effTemp, refVbat, totIb, dtMs);
        if (curve == 0u) {
            if (gFc.curve.band == kBandWarm) thermalGateOnTrip(gFc.gate, kSafeMaxTempCentiC);
            exitReason = "curve-handoff";
            break;
        }
        if (lowCurrentNow(t, effTemp, refVbat, dtMs)) { exitReason = "full"; break; }
        if (curve != sessionCap) {
            traceAppendLine("PPS CURVE %u->%u (row=%u soc=%u%% t=%d vb=%u)",
                            sessionCap, curve, gFc.curve.row, t.socPct, effTemp, refVbat);
            sessionCap = curve;
        }
        const int32_t shellDeci = estimateShellDeciC(effTemp);
        const uint8_t newCgcl = evalSvoocCgcl(gFc.cgcl, shellDeci);
        const uint8_t press = opd2515_thermal_get_charge_pressure();
        const uint8_t newTherm = caseCap(newCgcl, press, effTemp);
        if (newTherm != thermalCap) {
            traceAppendLine("PPS THERM cap %u->%u (cgcl[%u]=%u p=%u shell=%d.%dC)",
                            thermalCap, newTherm, gFc.cgcl.idx, newCgcl, press,
                            shellDeci / 10, (shellDeci < 0 ? -shellDeci : shellDeci) % 10);
            thermalCap = newTherm;
        }

        uint32_t curTgt = arm * 100u;
        if (static_cast<uint32_t>(sessionCap) * 100u < curTgt) curTgt = static_cast<uint32_t>(sessionCap) * 100u;
        if (static_cast<uint32_t>(thermalCap) * 100u < curTgt) curTgt = static_cast<uint32_t>(thermalCap) * 100u;
        if (pdoMaxMa < curTgt) curTgt = pdoMaxMa;
        if (wayMa < curTgt) curTgt = wayMa;
        if (plugMa < curTgt) curTgt = plugMa;
        if (curTgt < kPpsMinTargetMa) { exitReason = "target-handoff"; break; }
        if (curTgt != lastLoggedTgt) {
            traceAppendLine("PPS TARGET %u->%umA (arm=%u curve=%u therm=%u)",
                            lastLoggedTgt, curTgt, arm, sessionCap, thermalCap);
            lastLoggedTgt = curTgt;
        }
        // Without a fresh reading the battery gets at most what comes out of the pumps.
        const int32_t ibat = t.watch.ageMs[opd2515_watch::kCurr] <= 3000u ? t.ibatMa : static_cast<int32_t>(2u * totIb);
        const DirectOverWhat over = directOverStep(gFc.over, totIb, curTgt, ibat, directMaxIbatMa(ufcs != nullptr, gChargeFast != 0u), dtMs);
        if (over != kOverNone) {
            traceAppendLine("PPS over: ib=%umA told %umA, battery %dmA", totIb, curTgt, ibat);
            exitReason = over == kOverBus ? "adapter-does-not-follow" : "battery-current";
            break;
        }

        uint32_t newMv = reqMv, newMa = reqMa;
        ppsRegStep(reqMv, totIb, curTgt, refVbat, kPpsExitVbatMv,
                   sel.ppsMinMv, sel.ppsMaxMv, sel.ppsMaxMa, &newMv, &newMa);
        if (newMv != reqMv || newMa != reqMa || (ufcs == nullptr && (tNow - lastPpsTxMs) >= 4000ULL)) {
            if (directAsk(ufcs, newMv, newMa)) {
                reqMv = newMv;
                reqMa = newMa;
                lastPpsTxMs = tNow;
            }
        }
        if ((tNow - lastLogMs) >= 4000ULL) {
            lastLogMs = tNow;
            traceAppendLine("PPS run: req=%umV/%umA vbus=%umV vbat=%umV ib=%u+%u/%umA soc=%u%% t=%d",
                            reqMv, reqMa, gFc.masterAdc.vbusMv, refVbat,
                            gFc.masterAdc.ibusMa, gFc.slaveCpOn ? gFc.slaveAdc.ibusMa : 0u,
                            curTgt, t.socPct, effTemp);
            if (ufcs != nullptr) {
                traceAppendLine("UFCS run: adapter %umV %umA %dC plug %dC, way %u mOhm", ufcs->src.mv, ufcs->src.ma, ufcs->src.devC,
                                ufcs->src.plugC, ufcs->way.mohm);
            }
        }
    }

    if (strcmp(exitReason, "cv-handoff") == 0 || strcmp(exitReason, "full") == 0 ||
        strcmp(exitReason, "curve-handoff") == 0 ||
        strcmp(exitReason, "target-handoff") == 0) {
        ppsHandoffOnExit(gFc.ppsHandoff);
    }
    if (everCharged) {
        gFc.ppsFailStreak = 0u;
    } else if (strcmp(exitReason, "user-off") != 0 && strcmp(exitReason, "unplugged") != 0 &&
               strcmp(exitReason, "paused") != 0 && strcmp(exitReason, "battery-unknown") != 0 && gFc.ppsFailStreak < 255u) {
        gFc.ppsFailStreak++;
    }
    directEnd(mb, ufcs, exitReason);
}

// UFCS from the handshake to the end. False when it never came to charging.
__attribute__((noinline))
bool runUfcsSession(uint8_t initLevel) {
    using namespace opd2515_ufcs;
    __atomic_store_n(&gFc.sessionActive, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.hwTouched, 1u, __ATOMIC_RELEASE);
    gFc.adapterHot = 0u;
    BbI2cBus mb;
    PdSelection sel = {};
    UfcsLink l{mb};
    if (mb.begin(kGpioMasterSda, kGpioMasterScl, 2500u) && was4783SetFastChg(true) && ufcsConnect(l)) {
        Msg m;
        Mode modes[kMaxModes];
        const uint32_t n = ufcsAsk(l, kGetOutputCaps, kOutputCaps, m) ? parseCaps(m, modes, kMaxModes) : 0u;
        const Mode *best = pickMode(modes, n, 6600u, 9400u);
        int guarded = 0;
        if (best != nullptr && ufcsSend(l, buildWatchdog(gFc.ufcsBuf, l.number, 3000u))) {
            for (int i = 0; i < 3 && guarded == 0 && ufcsReceive(l, m, kAnswerMs); ++i) guarded = watchdogAnswer(m);
        }
        if (best != nullptr && guarded <= 0) traceAppendLine("UFCS: %s to the watchdog, not used", guarded < 0 ? "no" : "no answer");
        if (guarded > 0) {
            l.mode = *best;
            sel.hasPps = true;
            sel.ppsIdx = best->index;
            sel.ppsMinMv = best->minMv;
            sel.ppsMaxMv = best->maxMv;
            sel.ppsMaxMa = best->maxMa;
        }
    }
    if (!sel.hasPps) {
        directEnd(mb, mb.active ? &l : nullptr, "ufcs-none");
        return false;
    }
    l.quiet = true;
    gFc.ppsFailStreak = 0u;
    runPpsSession(initLevel, sel, mb, &l);
    bool plugFine = false;
    (void)plugCap(&plugFine);
    const bool bad = (l.way.mohm != 0u && l.way.limitMa(plugFine) == 0u) || gFc.adapterHot >= opd2515_plug::kLooks;
    const bool ok = gFc.ppsFailStreak == 0u && !bad;
    gFc.ppsFailStreak = 0u;
    if (bad) __atomic_store_n(&gFc.usbBad, 1u, __ATOMIC_RELEASE);          // no SuperVOOC through this cable either
    if (gFc.adapterHot >= opd2515_plug::kLooks) gFc.ufcsFails = kUfcsMaxFails;
    if (mb.active) {                                                       // too warm or nearly full at this moment
        directEnd(mb, &l, "ufcs-not-started");
        gFc.ufcsNotBeforeMs = nowMs() + 30000ULL;
    }
    return ok;
}


// "s6 chg ufcs": what does the adapter offer? The pumps stay off, the voltage stays at 5 V.
__attribute__((noinline))
void runUfcsProbe() {
    using namespace opd2515_ufcs;
    __atomic_store_n(&gFc.hwTouched, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.sessionActive, 1u, __ATOMIC_RELEASE);
    BbI2cBus mb;
    const bool bus = mb.begin(kGpioMasterSda, kGpioMasterScl, 2500u);
    if (bus && was4783SetFastChg(true)) {
        UfcsLink l{mb};
        if (ufcsConnect(l)) {
            Msg m;
            if (ufcsAsk(l, kGetOutputCaps, kOutputCaps, m)) {
                Mode modes[kMaxModes];
                const uint32_t n = parseCaps(m, modes, kMaxModes);
                for (uint32_t i = 0u; i < n; ++i) {
                    traceAppendLine("UFCS mode %u: %u..%u mV step %u, %u..%u mA step %u", modes[i].index, modes[i].minMv, modes[i].maxMv,
                                    modes[i].stepMv, modes[i].minMa, modes[i].maxMa, modes[i].stepMa);
                }
            }
            if (ufcsAsk(l, kGetDeviceInfo, kDeviceInfo, m) && m.len == 8u) {
                traceAppendLine("UFCS adapter: maker %04x chip %04x hw %04x sw %04x", get16(m.data), get16(m.data + 2), get16(m.data + 4), get16(m.data + 6));
            }
            SourceInfo s;
            if (ufcsAsk(l, kGetSourceInfo, kSourceInfo, m) && parseSourceInfo(m, s)) {
                traceAppendLine("UFCS adapter: %u mV %u mA, %d C, plug %d C", s.mv, s.ma, s.devC, s.plugC);
            }
            (void)ufcsAsk(l, kGetCableInfo, kCableInfo, m);
            (void)ufcsSend(l, buildCtrl(gFc.ufcsBuf, l.number, kExit));
        }
        (void)mb.writeReg8(kI2cAddrSc8547, kRegCtrl1, 0x00u);
        traceAppendLine("UFCS end, flags of all=0x%x", l.errors);
    } else {
        traceAppendLine("UFCS: no way to the pump (bus %u)", bus ? 1u : 0u);
    }
    mb.end();
    safeTeardownSession("ufcs-probe");
}

// What was agreed with a charger.
__attribute__((noinline))
void forgetSupply() {
    opd2515_battery_set_icl(-1, 0u);
    gFc.pdProbedThisPlug = false;
    gFc.pdSel = {};
    gFc.pdLow.looks = 0u;
    if (__atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE) != 0u && gFc.pdLow.times < 255u) gFc.pdLow.times++;
    gFc.ppsReqMv = 0u;
    gFc.ppsReqMa = 0u;
    __atomic_store_n(&gFc.pdOverrideMv, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.ppsOverrideActive, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
    opd2515_battery_set_fastchg_info(0u, 0u, 0u);
}

__attribute__((noinline))
void resetPerPlugState() {
    forgetSupply();
    gFc.noHsStreak = 0u;
    gFc.ppsFailStreak = 0u;
    gFc.ufcsFails = 0u;
    gFc.ufcsNotBeforeMs = 0ULL;
    gFc.ppsHandoff = {};
    gFc.sampleRest = {};
    gFc.pdLow = {};
    opd2515_battery_watch(0u, 0u);
}

opd2515_guard::PlugSeen plugNow() { return { opd2515_battery_supply(), __atomic_load_n(&gFc.unplugs, __ATOMIC_ACQUIRE) }; }
bool plugChanged() { return opd2515_guard::plugNews(gFc.plug, plugNow()) != opd2515_guard::kPlugSame; }

__attribute__((noinline))
void followPlug() {
    const opd2515_guard::PlugSeen now = plugNow();
    const opd2515_guard::PlugNews news = opd2515_guard::plugNews(gFc.plug, now);
    if (news == opd2515_guard::kPlugSame) return;
    gFc.plug = now;
    const uint32_t agreed = __atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE);
    if (news == opd2515_guard::kPlugOther) resetPerPlugState();
    else forgetSupply();
    if (news == opd2515_guard::kPlugOther || agreed != 0u) {
        traceAppendLine("the charger was away (#%u, %s, %umV agreed): begin anew", now.supply,
                        news == opd2515_guard::kPlugOther ? "unplugged" : "the plug is still in", agreed);
    }
}

// The battery driver gives the charger its input back. When its loop hangs that is why the session has ended, its values got too old; and
// nobody gives anything back. After ten seconds this thread does it, past that loop, and again every ten seconds, for nobody hears the answers.
// Nobody reads VBUS either: two seconds in any case.
__attribute__((noinline))
void helpWithInput() {
    if (!opd2515_guard::quietTooLong(gFc.asked, opd2515_battery_waits() != 0, 0u, nowMs())) return;
    if (gFc.byHand++ == 0u) {
        sm8845_usbcon_printf("[chg] THE BATTERY DRIVER HANGS: the charger's input comes back without it, nothing for the battery\r\n");
        traceAppendLine("THE BATTERY DRIVER HANGS: input by hand");
    }
    opd2515_battery_by_hand(0);
    IOSleep(2000);
    if (opd2515_battery_waits() != 0) opd2515_battery_by_hand(1);
}

// After a session. Not longer than the plug stays in: what comes next is somebody else.
__attribute__((noinline))
void pauseAfterSession() {
    const int steps = (gFc.gate.overTempLocked || gFc.gate.underTempLocked) ? 150 : 30;
    for (int i = 0; i < steps && armedNow() != 0u && !plugChanged(); ++i) {
        IOSleep(100);
        helpWithInput();
    }
}

__attribute__((noinline))
void applyFixedPdBuck(const Opd2515BatteryTelemetry &t, bool limPaused, uint32_t armedLevel) {
    int32_t tempUse = 0;
    (void)batTemp(t, &tempUse);
    // Nobody knows how the battery is: 5 V. The battery driver looks after the limits and the switches of ordinary charging.
    if (opd2515_watch::judge(t.watch) != opd2515_watch::kFine) {
        if (__atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE) != 0u && dropPdVoltage(opd2515_watch::faultName(opd2515_watch::judge(t.watch)))) {
            __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
            opd2515_battery_set_fastchg_info(0u, 0u, 0u);
        }
        return;
    }
    if (pdVoltageGone(gFc.pdLow, __atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE), gFc.pdAgreedMs, t.vbusMv, t.vbusAtMs)) {
        traceAppendLine("PD: %dmV instead of the %umV agreed, the charger has started anew", t.vbusMv, gFc.pdOverrideMv);
        forgetSupply();
        return;                                     // its profiles are read again first
    }
    const PdBuckPlan plan = computePdBuckPlan(gFc.pdSel, tempUse, plugCap() != 0u ? armedLevel : 0u, limPaused);
    if (!plan.enableCharging) {
        if (__atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE) != 0u && !dropPdVoltage(limPaused ? "charging is paused" : "too cold or too hot")) return;
        __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
        opd2515_battery_set_fastchg_info(0u, 0u, 0u);
        return;
    }

    const uint32_t curPdMv = __atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE);
    const uint32_t wantPdOvr = (plan.fixedPdMv > 5000u && gFc.pdLow.times < kPdLowTimes) ? plan.fixedPdMv : 0u;
    if (wantPdOvr != curPdMv) {
        int32_t sres = -1;
        const int rc = sendSoccpSetSync(kPropFixedPdMv, wantPdOvr != 0u ? static_cast<int32_t>(wantPdOvr) : 5000, &sres, nullptr);
        if (rc == 0 && sres == 0) {
            __atomic_store_n(&gFc.pdOverrideMv, wantPdOvr, __ATOMIC_RELEASE);
            gFc.pdAgreedMs = nowMs();
            traceAppendLine("PD fixed: %umV -> OK (vbus=%dmV ibus=%dmA ibat=%dmA)",
                            wantPdOvr != 0u ? wantPdOvr : 5000u, t.vbusMv, t.ibusMa, t.ibatMa);
        } else if (rc == kSetNoAnswer && wantPdOvr != 0u) {
            // On its way, and the charger may follow: it counts as agreed, so that 5 V are asked for when it has to end. If the voltage never
            // comes, pdVoltageGone finds that out.
            __atomic_store_n(&gFc.pdOverrideMv, wantPdOvr, __ATOMIC_RELEASE);
            gFc.pdAgreedMs = nowMs();
            traceAppendLine("PD fixed: %umV asked for, no answer yet", wantPdOvr);
        }
    }
    opd2515_battery_set_icl(plan.iclUa, gFc.plug.supply);
    if (__atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE) > 5000u) {
        __atomic_store_n(&gFc.activeMode, kFcModeFixedPd, __ATOMIC_RELEASE);
        opd2515_battery_set_fastchg_info(1u, 0u, 0u);
    } else {
        __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
        opd2515_battery_set_fastchg_info(0u, 0u, 0u);
    }
}

// Every use of the pumps by the worker. False: UFCS did not come to charging.
__attribute__((noinline))
bool startSession(uint32_t mode, uint32_t arm) {
    bool have = false;
    for (int i = 0; i < 100 && !(have = busTake(gFc.busUser, kBusSession)); ++i) IOSleep(20);   // a console command is reading
    if (!have) return true;
    if (armedNow() == 0u) {   // switched off, or a sleep begins, since the loop has looked
        busGive(gFc.busUser);
        return true;
    }
    __atomic_store_n(&gFc.dealtWith, 1u, __ATOMIC_RELEASE);
    bool ok = true;
    if (mode == kFcModeSvooc) {
        runSvoocSession(static_cast<uint8_t>(arm));
    } else if (mode == kFcModePps) {
        BbI2cBus pumpBus;
        runPpsSession(static_cast<uint8_t>(arm), gFc.pdSel, pumpBus, nullptr);
    } else if (mode == kFcModeUfcs) {
        ok = runUfcsSession(static_cast<uint8_t>(arm));
    } else {
        runUfcsProbe();
    }
    busGive(gFc.busUser);
    return ok;
}

// A kernel that died in a session over D+/D- has left them at the pump, and the chip that switches them keeps that through a restart: no data
// over USB, no recognition of a charger, and nobody in this kernel knows of it.
__attribute__((noinline))
void routeAtStart() {
    uint8_t st0 = 0u;
    if (opd2515_was4783_read_regs(nullptr, nullptr, nullptr, &st0, nullptr) != 0) {
        traceAppendLine("D+/D- switch: no answer");
        return;
    }
    const WasRoute route = decodeWas4783Route(st0);
    if (route != kWasRouteFastChg) return;
    const bool ok = was4783SetFastChg(false);
    sm8845_usbcon_printf("[chg] D+/D- were still at the pump, left there by a session that nobody ended: %s\r\n", ok ? "back to USB" : "NOT BACK");
    traceAppendLine("D+/D- were still at the pump: %s", ok ? "back to USB" : "NOT BACK");
}

void svoocWorker() {
    traceAppendLine("worker started");
    routeAtStart();
    while (__atomic_load_n(&gFc.armedLevel, __ATOMIC_ACQUIRE) != 0u && !revoked()) {
        alive();
        helpWithInput();
        const uint32_t arm = armedNow();
        if (arm == 0u) {   // switched off (the loop ends) or about to sleep
            __atomic_store_n(&gFc.resting, 1u, __ATOMIC_RELEASE);
            IOSleep(100);
            continue;
        }
        __atomic_store_n(&gFc.resting, 0u, __ATOMIC_RELEASE);
        if (armedNow() == 0u) continue;       // it saw the rest and goes on: nothing may begin
        followPlug();

        Opd2515BatteryTelemetry t = {};
        opd2515_battery_get_telemetry(&t);
        if (t.up && t.usbOnline && !isFastChgBlockedByUsbOrDp()) {
            if (__atomic_exchange_n(&gFc.ufcsAsk, 0u, __ATOMIC_ACQ_REL) != 0u) {
                (void)startSession(kFcModeIdle, arm);
                IOSleep(1000);
                continue;
            }
            int32_t effTemp = 0;
            const bool tOk = batTemp(t, &effTemp);
            const uint32_t vbat = opd2515_watch::cellMv(t.watch, 0u);
            // Until the first quick round is in the values may be older than a session allows.
            const bool fit = opd2515_watch::judge(t.watch) == opd2515_watch::kFine && opd2515_watch::restOver(gFc.sampleRest, nowMs());
            const bool limPaused = (opd2515_battery_charging_paused() != 0u);
            const bool gateOk = thermalGateAllows(gFc.gate, tOk, effTemp) && plugCap() != 0u;
            SvoocCurveState curveTry;
            const bool fast = gChargeFast != 0u;
            const bool curveOk = fit && gateOk && svoocCurveSelect(curveTry, t.socPct, effTemp, vbat, fast) > 0u;
            const auto directOk = [&](CurveKind kind) {
                return fit && gateOk && directMayStart(t.socPct, fast) && svoocCurveSelect(curveTry, t.socPct, effTemp, vbat, fast, kind) > 0u;
            };
            const bool svoocOk = __atomic_load_n(&gFc.usbBad, __ATOMIC_ACQUIRE) == 0u && __atomic_load_n(&gFc.full, __ATOMIC_ACQUIRE) == 0u &&
                                 __atomic_load_n(&gFc.returns, __ATOMIC_ACQUIRE) < kSvoocKeepOff;

            int32_t p7 = 0, p8 = 0, p121 = 0;
            const bool ok7 = fetchSoccpPropRo(kPropChgType, &p7);
            const bool ok8 = fetchSoccpPropRo(kPropChgSubType, &p8);
            const uint32_t ctype = mapChargerType(ok7 ? static_cast<uint32_t>(p7) : 0u,
                                                  ok8 ? static_cast<uint32_t>(p8) : 0u);
            const bool wallOk = isConfirmedWallCharger(ok7, ctype);
            if (ok7) opd2515_battery_watch(wallOk ? 1u : 0u, gFc.plug.supply);
            // No PD charger any more, and nobody has seen the other one go.
            if (ok7 && !isPdChargerType(ctype) && (gFc.pdProbedThisPlug || __atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE) != 0u)) {
                traceAppendLine("charger type %u instead of PD: begin anew", ctype);
                forgetSupply();
            }

            if (wallOk && isPdChargerType(ctype)) {
                const bool ok121 = fetchSoccpPropRo(kPropPdSvooc, &p121);
                if (!gFc.pdProbedThisPlug) {
                    uint32_t cnt = 0u, vmax = 0u, imax = 0u;
                    if (fetchPdosFresh(gFc.pdoBuf, &cnt, &vmax, &imax) && cnt > 0u) {
                        gFc.pdSel = selectBestPdProfile(gFc.pdoBuf, cnt);
                        gFc.pdProbedThisPlug = true;
                        traceAppendLine("PD probed: p7=%d ctype=%u pdSv=%d cnt=%u pps=%u(%u..%umV/%umA) fix=%umV/%umA",
                                        p7, ctype, ok121 ? p121 : -1, cnt,
                                        gFc.pdSel.hasPps ? 1u : 0u, gFc.pdSel.ppsMinMv,
                                        gFc.pdSel.ppsMaxMv, gFc.pdSel.ppsMaxMa,
                                        gFc.pdSel.fixedMv, gFc.pdSel.fixedMaxMa);
                    }
                }

                if (plugChanged()) continue;          // all this has been read from the last one
                if (gFc.pdProbedThisPlug) __atomic_store_n(&gFc.dealtWith, 1u, __ATOMIC_RELEASE);
                // 1) OPPO PD+SuperVOOC combo charger: try SuperVOOC first
                if (ok121 && p121 != 0 && gateOk && curveOk && !limPaused && svoocOk &&
                    gFc.noHsStreak < kMaxNoHandshakeRetries) {
                    (void)startSession(kFcModeSvooc, arm);
                    pauseAfterSession();
                    continue;
                }

                // 2) Standard USB-PD PPS Direct Charge (dual SC8547D 2:1 CP, up to 55W)
                if (gFc.pdSel.hasPps && gFc.ppsFailStreak < 2u && __atomic_load_n(&gFc.full, __ATOMIC_ACQUIRE) == 0u && directOk(kCurvePps) &&
                    !limPaused && vbat >= kSafeMinVbatMv && vbat < kPpsExitVbatMv &&
                    ppsHandoffAllows(gFc.ppsHandoff, vbat, t.socPct)) {
                    (void)startSession(kFcModePps, arm);
                    // After PPS exits (handoff/temp/limit/fault), immediately apply Fixed PD buck
                    opd2515_battery_get_telemetry(&t);
                    if (t.up && t.usbOnline && !isFastChgBlockedByUsbOrDp() && !plugChanged()) {
                        applyFixedPdBuck(t, opd2515_battery_charging_paused() != 0u, armedNow());
                    }
                    pauseAfterSession();
                    continue;
                }

                // 3) Fixed USB-PD (9V/12V PMIC Buck, 18W+) or CV/thermal handoff
                applyFixedPdBuck(t, limPaused, arm);
            } else {
                if (plugChanged()) continue;
                // Non-PD path: SuperVOOC on DCP/wall chargers
                const bool ufcsDue = gFc.ufcsFails < kUfcsMaxFails && __atomic_load_n(&gFc.full, __ATOMIC_ACQUIRE) == 0u &&
                                     (__atomic_load_n(&gFc.badCable, __ATOMIC_ACQUIRE) >= kUfcsAfterBadCable || gFc.noHsStreak > 0u);
                if (wallOk && ufcsDue && directOk(kCurveUfcs) && !limPaused && vbat >= kSafeMinVbatMv && vbat < kPpsExitVbatMv &&
                    nowMs() >= gFc.ufcsNotBeforeMs) {
                    if (ppsHandoffAllows(gFc.ppsHandoff, vbat, t.socPct)) {
                        if (!startSession(kFcModeUfcs, arm) && ++gFc.ufcsFails >= kUfcsMaxFails) traceAppendLine("UFCS: given up until unplugged");
                        pauseAfterSession();
                        continue;
                    }
                } else if (ufcsDue) {
                    // hot, full enough or paused: wait for UFCS, SuperVOOC does not work here
                } else if (wallOk && gateOk && curveOk && svoocOk && gFc.noHsStreak < kMaxNoHandshakeRetries) {
                    const SafetyReject rej = checkFastChgSafety(true, ctype, effTemp, vbat, t.socPct, 0u, limPaused, true, gChargeFast != 0u);
                    if (rej == kSafeOk) {
                        (void)startSession(kFcModeSvooc, arm);
                        pauseAfterSession();
                        continue;
                    }
                }
            }
        }                                         // no VBUS is no unplugging: that one is counted by opd2515_fastchg_note_vbus, see followPlug
        IOSleep(500);
    }
    if (__atomic_load_n(&gFc.hwTouched, __ATOMIC_ACQUIRE)) {
        safeTeardownSession("worker-exit");
    }
    if (__atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE) != 0u || __atomic_exchange_n(&gFc.ppsOverrideActive, 0u, __ATOMIC_ACQ_REL) != 0u) {
        for (int i = 0; i < 3 && !dropPdVoltage("the thread ends"); ++i) IOSleep(200);
    }
    opd2515_battery_set_icl(-1, 0u);   // also what was agreed at 5 V: nobody is there any more to change it
    __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
    opd2515_battery_set_fastchg_info(0u, 0u, 0u);
    opd2515_battery_watch(0u, 0u);
    for (int i = 0; i < 130 && opd2515_battery_waits() != 0; ++i) {
        IOSleep(100);
        helpWithInput();
    }
    traceAppendLine("worker exited");
}

bool armedAgain() { return __atomic_load_n(&gFc.armedLevel, __ATOMIC_ACQUIRE) != 0u && !revoked(); }

void svoocWorkerEntry(void *, wait_result_t) {
    gFc.worker = current_thread();
    do {
        svoocWorker();
        __atomic_store_n(&gFc.workerRunning, 0u, __ATOMIC_RELEASE);
        // Switched on again after the loop had seen the zero and before the line above: whoever did it believes this thread is still at work.
    } while (armedAgain() && __atomic_exchange_n(&gFc.workerRunning, 1u, __ATOMIC_ACQ_REL) == 0u);
    thread_terminate(current_thread());
}

__attribute__((noinline))
void setArmedLevel(uint32_t level) {
    if (level > 0u) {
        if (level < 10u) level = 10u;
        if (level > 61u) level = 61u;
    }
    __atomic_store_n(&gFc.armedLevel, level, __ATOMIC_RELEASE);
    gFc.noHsStreak = 0u;
    gFc.ppsFailStreak = 0u;
    gFc.ufcsFails = 0u;
    gFc.ufcsNotBeforeMs = 0ULL;
    gFc.sampleRest = {};
    gFc.pdProbedThisPlug = false;
    gFc.ppsHandoff = {};
    traceAppendLine("armedLevel=%u%s", level, revoked() ? ", nothing until a restart: the thread was found hanging" : "");
    if (level > 0u && !revoked() && __atomic_exchange_n(&gFc.workerRunning, 1u, __ATOMIC_ACQ_REL) == 0u) {
        thread_t th = THREAD_NULL;
        if (kernel_thread_start(svoocWorkerEntry, nullptr, &th) == KERN_SUCCESS && th != THREAD_NULL) {
            thread_deallocate(th);
        } else {
            __atomic_store_n(&gFc.workerRunning, 0u, __ATOMIC_RELEASE);
        }
    }
}

// ---- Sysctl handlers (Wi-Fi SSH remote observability & control without USB serial) ----
int sysctlFastChgCtrl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    int32_t val = static_cast<int32_t>(__atomic_load_n(&gFc.armedLevel, __ATOMIC_ACQUIRE));
    int err = sysctl_io_number(req, val, sizeof(val), &val, nullptr);
    if (err == 0 && req->newptr != USER_ADDR_NULL) {
        setArmedLevel((val <= 0) ? 0u : static_cast<uint32_t>(val));
    }
    return err;
}

int sysctlFastChgLog(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    uint32_t n = 0u;
    if (gFc.logLock) IOSimpleLockLock(gFc.logLock);
    n = gFc.traceLen;
    if (n >= kTraceCap) n = kTraceCap - 1u;
    memcpy(gFc.traceOut, gFc.traceBuf, n);
    gFc.traceOut[n] = '\0';
    if (gFc.logLock) IOSimpleLockUnlock(gFc.logLock);
    return SYSCTL_OUT(req, gFc.traceOut, n + 1u);
}

__attribute__((noinline))
void diagAppend(uint32_t *pos, const char *fmt, ...) __printflike(2, 3);

__attribute__((noinline))
void diagAppend(uint32_t *pos, const char *fmt, ...) {
    if (!pos || *pos + 1u >= sizeof(gFc.diagBuf)) return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(gFc.diagBuf + *pos, sizeof(gFc.diagBuf) - *pos, fmt, ap);
    va_end(ap);
    if (n > 0) {
        const size_t rem = sizeof(gFc.diagBuf) - 1u - *pos;
        *pos += static_cast<uint32_t>((static_cast<size_t>(n) < rem) ? static_cast<size_t>(n) : rem);
        gFc.diagBuf[*pos] = '\0';
    }
}

__attribute__((noinline))
void diagAppendWasAndCp(uint32_t *pos) {
    {
        BbI2cBus bus;
        if (bus.begin(kGpioSwSda, kGpioSwScl)) {
            uint8_t id = 0u, r04 = 0u, r05 = 0u, r06 = 0u;
            if (bus.readReg8(kI2cAddrWas4783, kWasRegDeviceId, &id) == 0) {
                (void)bus.readReg8(kI2cAddrWas4783, kWasRegSwEnable, &r04);
                (void)bus.readReg8(kI2cAddrWas4783, kWasRegSwSelect, &r05);
                (void)bus.readReg8(kI2cAddrWas4783, kWasRegSwStatus0, &r06);
                diagAppend(pos, "was4783: id=0x%02x en=0x%02x sel=0x%02x st0=0x%02x route=%s\n",
                           id, r04, r05, r06, wasRouteStr(decodeWas4783Route(r06)));
            } else {
                diagAppend(pos, "was4783: NO_ACK\n");
            }
        } else {
            diagAppend(pos, "was4783: BUS_BUSY\n");
        }
        bus.end();
    }
    struct CpBusSpec { const char *name; uint32_t sda, scl, irq; };
    static constexpr CpBusSpec kCps[2] = {
        { "master_cp", kGpioMasterSda, kGpioMasterScl, kGpioMasterIrq },
        { "slave_cp",  kGpioSlaveSda,  kGpioSlaveScl,  kGpioSlaveIrq  },
    };
    for (unsigned i = 0u; i < 2u; ++i) {
        BbI2cBus bus;
        const uint32_t irqLvl = readGpioInputLevel(kCps[i].irq);
        if (bus.begin(kCps[i].sda, kCps[i].scl)) {
            uint8_t id = 0u, r06 = 0u, r07 = 0u, r09 = 0u, r0d = 0u, r0f = 0u, r2b = 0u;
            if (bus.readReg8(kI2cAddrSc8547, kScRegDeviceId, &id) == 0) {
                (void)bus.readReg8(kI2cAddrSc8547, kScRegConvStat, &r06);
                (void)bus.readReg8(kI2cAddrSc8547, kScRegChgCtrl, &r07);
                (void)bus.readReg8(kI2cAddrSc8547, kScRegCtrl2Wdt, &r09);
                (void)bus.readReg8(kI2cAddrSc8547, kScRegPmid2Out1, &r0d);
                (void)bus.readReg8(kI2cAddrSc8547, kScRegIntFlag, &r0f);
                (void)bus.readReg8(kI2cAddrSc8547, kScRegVoocCtrl, &r2b);
                const uint32_t f = decodeSc8547Faults(r06, r09, r0d, r0f);
                diagAppend(pos, "%s: id=0x%02x en=%u sw=%u mode=%s wdt=%u vooc=0x%02x f=0x%x irq=%u\n",
                           kCps[i].name, id, (r07 >> 7) & 1u, (r06 >> 2) & 1u,
                           (r09 & 0x80u) ? "1:1" : "2:1", r09 & 7u, r2b, f, irqLvl);
            } else {
                diagAppend(pos, "%s: NO_ACK irq=%u\n", kCps[i].name, irqLvl);
            }
        } else {
            diagAppend(pos, "%s: BUS_BUSY irq=%u\n", kCps[i].name, irqLvl);
        }
        bus.end();
    }
}

__attribute__((noinline))
void diagAppendBuck(uint32_t *pos) {
    char line[128] = {};
    (void)opd2515_battery_guard_line(line, sizeof(line));
    diagAppend(pos, "buck: %s\n", line);   // a question mark: not confirmed yet
    Opd2515PlugState p = {};
    opd2515_battery_get_plug(&p);
    diagAppend(pos, "usb plug: %d/%d C/10 read=%u fine=%u cap=%u off=%u\n", p.deciC[0], p.deciC[1], p.ok, p.fine, p.cap, p.off);
}

__attribute__((noinline))
void buildDiagBuf() {
    uint32_t pos = 0u;
    gFc.diagBuf[0] = '\0';
    Opd2515BatteryTelemetry t = {};
    opd2515_battery_get_telemetry(&t);
    int32_t batSt = -1, rawUsbT = -1;
    uint32_t vm = 0u;
    opd2515_battery_get_raw_status(&batSt, &rawUsbT, &vm);
    diagAppend(&pos, "bat: up=%u valid=%u st=%d soc=%u%% vbat=%dmV ibat=%dmA dischg=%u p12=%d(%u) p67=%d(%u) usb=%u(%dmV/%dmA rawT=%d) limP=%u vm=0x%x\n",
               t.up, t.valid, batSt, t.socPct, t.vbatMv, t.ibatMa, t.dischg,
               t.batCentiC, t.tempValid, t.watch.oemCentiC, t.watch.ageMs[opd2515_watch::kOemTemp] != opd2515_watch::kNever ? 1u : 0u,
               t.usbOnline, t.vbusMv, t.ibusMa, rawUsbT,
               opd2515_battery_charging_paused(), vm);
    diagAppend(&pos, "watch: %s age soc=%d volt=%d curr=%d temp=%d/%d ms, %d C/100 (%d added back, ok %u), rest #%u\n",
               opd2515_watch::faultName(opd2515_watch::judge(t.watch)), static_cast<int>(t.watch.ageMs[0]), static_cast<int>(t.watch.ageMs[1]),
               static_cast<int>(t.watch.ageMs[2]), static_cast<int>(t.watch.ageMs[3]), static_cast<int>(t.watch.ageMs[4]),
               t.watch.centiC, t.watch.hidden, t.watch.tempOk ? 1u : 0u, gFc.sampleRest.times);
    diagAppendBuck(&pos);
    diagAppend(&pos, "fc: armed=%u mode=%u act=%u pdOvr=%umV ppsReq=%umV/%umA mCp=%u(%umV/%umA) sCp=%u(%umA) noHs=%u ppsFail=%u\n",
               __atomic_load_n(&gFc.armedLevel, __ATOMIC_ACQUIRE),
               __atomic_load_n(&gFc.activeMode, __ATOMIC_ACQUIRE),
               __atomic_load_n(&gFc.sessionActive, __ATOMIC_ACQUIRE),
               __atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE),
               gFc.ppsReqMv, gFc.ppsReqMa,
               gFc.masterCpOn ? 1u : 0u, gFc.masterAdc.vbusMv, gFc.masterAdc.ibusMa,
               gFc.slaveCpOn ? 1u : 0u, gFc.slaveAdc.ibusMa,
               gFc.noHsStreak, gFc.ppsFailStreak);
    diagAppend(&pos, "thread: runs=%u revoked=%u silent<=%ums byHand=%u\n", __atomic_load_n(&gFc.workerRunning, __ATOMIC_ACQUIRE), revoked() ? 1u : 0u, gFc.quiet.most, gFc.byHand);
    diagAppend(&pos, "plug: contact=%d returns=%u usbBad=%u badCable=%u ufcsFails=%u full=%u | lost=%u garbled=%u silence=%ums irq=%u/%d answer<=%uus | curve: band=%u row=%u | level: want=%u told=%u adj=%u fail=%u\n",
               __atomic_load_n(&gFc.contact, __ATOMIC_ACQUIRE), gFc.returns, gFc.usbBad, gFc.badCable, gFc.ufcsFails, gFc.full, gFc.txFails, gFc.garbled, gFc.maxGapMs,
               gPumpIrq.listening, gPumpIrq.rc, gFc.maxAnswerUs,
               gFc.curve.band, gFc.curve.row,
               gFc.fsm.targetCurrLevel, gFc.fsm.sentCurrLevel, gFc.fsm.adjustState, gFc.fsm.adjustFailCnt);
    if (workerHangs()) return;   // the firmware and the pumps cannot be asked: the thread may hold both

    struct PropSpec { uint32_t id; const char *name; };
    static constexpr PropSpec kProps[] = {
        { kPropIclOrSusp,    "icl" },
        { kPropChgType,      "type" },
        { kPropChgSubType,   "sub" },
        { kPropVbusCollapse, "vcoll" },
        { kPropCcOrient,     "cc" },
        { kPropTypecMode,    "tcm" },
        { kPropPpsStatus,    "ppsSt" },
        { kPropPpsVoltMv,    "ppsV" },
        { kPropPpsCurrMa,    "ppsI" },
        { kPropCpWorkStart,  "cpWrk" },
        { kPropPpsAuth,      "ppsAuth" },
        { kPropInputPresent, "inPres" },
        { kPropFcc,          "fcc" },
        { kPropOutputSusp,   "outSusp" },
        { kPropFixedPdMv,    "fixPd" },
        { kPropQcMv,         "qc" },
        { kPropFvMv,         "fv" },
        { kPropPdSvooc,      "pdSvooc" },
        { kPropPowerRole,    "pRole" },
    };
    int32_t p7 = 0, p8 = 0;
    bool ok7 = false, ok8 = false;
    diagAppend(&pos, "soccp:");
    for (unsigned i = 0u; i < sizeof(kProps) / sizeof(kProps[0]); ++i) {
        int32_t v = 0, r = -1;
        const bool ok = fetchSoccpPropRoEx(kProps[i].id, &v, &r);
        if (kProps[i].id == kPropChgType) { p7 = v; ok7 = ok; }
        if (kProps[i].id == kPropChgSubType) { p8 = v; ok8 = ok; }
        if (ok) diagAppend(&pos, " %s(%u)=%d", kProps[i].name, kProps[i].id, v);
        else    diagAppend(&pos, " %s(%u)=ERR(%d)", kProps[i].name, kProps[i].id, r);
        if ((i % 6u) == 5u && i + 1u < sizeof(kProps) / sizeof(kProps[0])) diagAppend(&pos, "\n      ");
    }
    const uint32_t mapped = mapChargerType(ok7 ? static_cast<uint32_t>(p7) : 0u,
                                           ok8 ? static_cast<uint32_t>(p8) : 0u);
    diagAppend(&pos, "\nmappedType=%u wall=%u host=%u\n",
               mapped, isConfirmedWallCharger(ok7, mapped) ? 1u : 0u,
               isUsbDataHostType(mapped) ? 1u : 0u);

    uint32_t cnt = 0u, vmax = 0u, imax = 0u;
    if (fetchPdosFresh(gFc.pdoBuf, &cnt, &vmax, &imax)) {
        diagAppend(&pos, "pdo: cnt=%u vmax=%u imax=%u\n", cnt, vmax, imax);
        for (uint32_t i = 0u; i < kPpsMaxPdos; ++i) {
            if (gFc.pdoBuf[i] == 0u) continue;
            const PdoInfo p = decodePdo(gFc.pdoBuf[i]);
            diagAppend(&pos, "  PDO[%u]=0x%08x %s %u..%umV max=%umA\n",
                       i, p.raw, (p.type == 0u) ? "FIXED" : (p.type == 3u) ? "PPS" : "OTHER",
                       p.minMv, p.maxMv, p.maxMa);
        }
    } else {
        diagAppend(&pos, "pdo: TIMEOUT_OR_ERR\n");
    }
    if (busTake(gFc.busUser, kBusConsole)) {
        diagAppendWasAndCp(&pos);
        busGive(gFc.busUser);
    }
}

int sysctlFastChgDiag(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->oldptr == USER_ADDR_NULL) {
        return SYSCTL_OUT(req, nullptr, sizeof(gFc.diagBuf));
    }
    if (gFc.lock) IOLockLock(gFc.lock);
    buildDiagBuf();
    const size_t len = strlen(gFc.diagBuf) + 1u;
    const int err = SYSCTL_OUT(req, gFc.diagBuf, len);
    if (gFc.lock) IOLockUnlock(gFc.lock);
    return err;
}

// ---- Phase C0-S1 Read-Only Probes & Phase C1 Fixed PD ----
__attribute__((noinline))
void probeSc8547Ro(const char *tag, uint32_t sda, uint32_t scl, uint32_t irqGpio, uint8_t *outId) {
    BbI2cBus bus;
    const uint32_t irqLvl = readGpioInputLevel(irqGpio);
    if (!bus.begin(sda, scl)) {
        sm8845_usbcon_printf("[chg] %s (GPIO %u/%u @0x%02x): bus NOT idle (irqG%u=%u)\r\n",
                             tag, sda, scl, kI2cAddrSc8547, irqGpio, irqLvl);
        bus.end();
        return;
    }
    uint8_t id = 0u, r00 = 0u, r04 = 0u, r05 = 0u, r06 = 0u, r07 = 0u, r09 = 0u, r0d = 0u, r0f = 0u, r11 = 0u, r2b = 0u;
    if (bus.readReg8(kI2cAddrSc8547, kScRegDeviceId, &id) != 0) {
        sm8845_usbcon_printf("[chg] %s (GPIO %u/%u @0x%02x): NO ACK (irqG%u=%u)\r\n",
                             tag, sda, scl, kI2cAddrSc8547, irqGpio, irqLvl);
        bus.end();
        return;
    }
    if (outId && (id == kScId8547D || id == kScId8547G)) *outId = id;
    (void)bus.readReg8(kI2cAddrSc8547, kScRegVbatOvp, &r00);
    (void)bus.readReg8(kI2cAddrSc8547, kScRegVbusOvp, &r04);
    (void)bus.readReg8(kI2cAddrSc8547, kScRegIbusOcp, &r05);
    (void)bus.readReg8(kI2cAddrSc8547, kScRegConvStat, &r06);
    (void)bus.readReg8(kI2cAddrSc8547, kScRegChgCtrl, &r07);
    (void)bus.readReg8(kI2cAddrSc8547, kScRegCtrl2Wdt, &r09);
    (void)bus.readReg8(kI2cAddrSc8547, kScRegPmid2Out1, &r0d);
    (void)bus.readReg8(kI2cAddrSc8547, kScRegIntFlag, &r0f);
    (void)bus.readReg8(kI2cAddrSc8547, kScRegAdcCtrl, &r11);
    (void)bus.readReg8(kI2cAddrSc8547, kScRegVoocCtrl, &r2b);
    bus.end();

    const uint32_t faults = decodeSc8547Faults(r06, r09, r0d, r0f);
    const char *chipName = (id == kScId8547D) ? "SC8547D" : (id == kScId8547G) ? "SC8547G" : "UNKNOWN";
    sm8845_usbcon_printf(
        "[chg] %s: id=0x%02x(%s) chgEn=%u sw=%u mode=%s wdt=%u adcEn=%u voocCtrl=0x%02x irqG%u=%u\r\n"
        "[chg]   prot: vbatOvp=0x%02x vbusOvp=0x%02x ibusOcp=0x%02x | stat(06=%02x 09=%02x 0d=%02x 0f=%02x) faults=0x%x\r\n",
        tag, id, chipName, (r07 >> 7) & 1u, (r06 >> 2) & 1u,
        (r09 & 0x80u) ? "1:1" : "2:1", r09 & 7u, (r11 >> 7) & 1u, r2b, irqGpio, irqLvl,
        r00, r04, r05, r06, r09, r0d, r0f, faults);
}

__attribute__((noinline))
void probeWas4783Ro() {
    BbI2cBus bus;
    if (!bus.begin(kGpioSwSda, kGpioSwScl)) {
        sm8845_usbcon_printf("[chg] was4783 (GPIO 52/53 @0x42): bus NOT idle\r\n");
        bus.end();
        return;
    }
    uint8_t id = 0u, r04 = 0u, r05 = 0u, r06 = 0u;
    if (bus.readReg8(kI2cAddrWas4783, kWasRegDeviceId, &id) != 0) {
        sm8845_usbcon_printf("[chg] was4783 (GPIO 52/53 @0x42): NO ACK\r\n");
        bus.end();
        return;
    }
    (void)bus.readReg8(kI2cAddrWas4783, kWasRegSwEnable, &r04);
    (void)bus.readReg8(kI2cAddrWas4783, kWasRegSwSelect, &r05);
    (void)bus.readReg8(kI2cAddrWas4783, kWasRegSwStatus0, &r06);
    bus.end();
    sm8845_usbcon_printf("[chg] was4783: id=0x%02x(%s) en(04)=0x%02x sel(05)=0x%02x st0(06)=0x%02x route=%s\r\n",
                         id, (id == kWasIdWas4783) ? "WAS4783" : "OTHER",
                         r04, r05, r06, wasRouteStr(decodeWas4783Route(r06)));
}

__attribute__((noinline))
void readSc8547AdcSafe(const char *tag, uint32_t sda, uint32_t scl) {
    BbI2cBus bus;
    if (!bus.begin(sda, scl)) { sm8845_usbcon_printf("[chg] %s adc: bus NOT idle\r\n", tag); bus.end(); return; }
    uint8_t orig11 = 0u;
    if (bus.readReg8(kI2cAddrSc8547, kScRegAdcCtrl, &orig11) != 0) {
        sm8845_usbcon_printf("[chg] %s adc: NO ACK\r\n", tag); bus.end(); return;
    }
    if ((orig11 & 0x80u) == 0u) {
        (void)bus.writeReg8(kI2cAddrSc8547, kScRegAdcCtrl, static_cast<uint8_t>(orig11 | 0x80u));
        IOSleep(40);
    }
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegAdcCtrl, static_cast<uint8_t>(orig11 | 0xa0u));
    const int rc = bus.readBlock(kI2cAddrSc8547, kScRegAdcIbusHi, gFc.adcBuf, 10u);
    (void)bus.writeReg8(kI2cAddrSc8547, kScRegAdcCtrl, orig11);
    bus.end();
    if (rc != 0) { sm8845_usbcon_printf("[chg] %s adc: readBlock failed\r\n", tag); return; }
    const Sc8547Adc a = decodeSc8547Adc10(gFc.adcBuf);
    sm8845_usbcon_printf("[chg] %s adc (orig11=0x%02x): vbus=%umV ibus=%umA vac=%umV vsys=%umV vbat=%umV\r\n",
                         tag, orig11, a.vbusMv, a.ibusMa, a.vacMv, a.vsysMv, a.vbatMv);
}

__attribute__((noinline))
void dumpSc8547RegsRo(const char *tag, uint32_t sda, uint32_t scl, uint32_t count) {
    if (count > sizeof(gFc.dumpBuf)) count = sizeof(gFc.dumpBuf);
    BbI2cBus bus;
    if (!bus.begin(sda, scl)) { sm8845_usbcon_printf("[chg] %s dump: bus NOT idle\r\n", tag); bus.end(); return; }
    const int rc = bus.readBlock(kI2cAddrSc8547, 0x00u, gFc.dumpBuf, count);
    bus.end();
    if (rc != 0) { sm8845_usbcon_printf("[chg] %s dump: readBlock failed\r\n", tag); return; }
    sm8845_usbcon_printf("[chg] %s regs 0x00..0x%02x:\r\n", tag, count - 1u);
    for (uint32_t i = 0u; i < count; i += 16u) {
        sm8845_usbcon_printf("[chg]   %02x:", i);
        for (uint32_t j = 0u; j < 16u && (i + j) < count; ++j) {
            sm8845_usbcon_printf(" %02x", gFc.dumpBuf[i + j]);
        }
        sm8845_usbcon_printf("\r\n");
    }
}

__attribute__((noinline))
void querySoccpSummaryRo() {
    Opd2515BatteryTelemetry t = {};
    opd2515_battery_get_telemetry(&t);
    sm8845_usbcon_printf("[chg] soccp: up=%u valid=%u tValid=%u soc=%u%% vbat=%dmV ibat=%dmA temp=%d.%02dC usb=%u(%dmV/%dmA) pdOvr=%umV armed=%u act=%u\r\n",
                         t.up, t.valid, t.tempValid, t.socPct, t.vbatMv, t.ibatMa,
                         t.batCentiC / 100, (t.batCentiC < 0 ? -t.batCentiC : t.batCentiC) % 100,
                         t.usbOnline, t.vbusMv, t.ibusMa,
                         __atomic_load_n(&gFc.pdOverrideMv, __ATOMIC_ACQUIRE),
                         __atomic_load_n(&gFc.armedLevel, __ATOMIC_ACQUIRE),
                         __atomic_load_n(&gFc.sessionActive, __ATOMIC_ACQUIRE));
    char line[128] = {};
    (void)opd2515_battery_guard_line(line, sizeof(line));
    sm8845_usbcon_printf("[chg] therm: cgcl=%u gate(hi=%u lo=%u) buck(%s) press=%u scr=%u\r\n",
                         gFc.cgcl.idx, gFc.gate.overTempLocked ? 1u : 0u, gFc.gate.underTempLocked ? 1u : 0u, line,
                         opd2515_thermal_get_charge_pressure(), (opd2515_buttons_is_screen_off() == 0) ? 1u : 0u);
    int32_t icl = 0, p7 = 0, p8 = 0, pres = 0, pdsv = 0, cc = 0, tcm = 0;
    const bool okIcl  = fetchSoccpPropRo(kPropIclOrSusp, &icl);
    const bool ok7    = fetchSoccpPropRo(kPropChgType, &p7);
    const bool ok8    = fetchSoccpPropRo(kPropChgSubType, &p8);
    const bool okPres = fetchSoccpPropRo(kPropInputPresent, &pres);
    const bool okPdsv = fetchSoccpPropRo(kPropPdSvooc, &pdsv);
    const bool okCc   = fetchSoccpPropRo(kPropCcOrient, &cc);
    const bool okTcm  = fetchSoccpPropRo(kPropTypecMode, &tcm);
    const uint32_t mapped = mapChargerType(ok7 ? static_cast<uint32_t>(p7) : 0u,
                                           ok8 ? static_cast<uint32_t>(p8) : 0u);
    sm8845_usbcon_printf("[chg] soccp_ro: icl=%duA(%u) p7=%d p8=%d mappedType=%u(host=%u) present=%d(%u) pd_svooc=%d(%u) cc=%d(%u) mode=%d(%u)\r\n",
                         icl, okIcl ? 1u : 0u, p7, p8, mapped, isUsbDataHostType(mapped) ? 1u : 0u,
                         pres, okPres ? 1u : 0u, pdsv, okPdsv ? 1u : 0u, cc, okCc ? 1u : 0u, tcm, okTcm ? 1u : 0u);
}

__attribute__((noinline))
void queryPdoRo() {
    const int rc = opd2515_battery_req_pdo_ro();
    sm8845_usbcon_printf("[chg] pdo: req 0x10004 send_rc=%d\r\n", rc);
    if (rc != 0) return;
    IOSleep(200);
    uint32_t cnt = 0u, vmax = 0u, imax = 0u;
    if (opd2515_battery_get_pdo_cache(gFc.pdoBuf, &cnt, &vmax, &imax) != 0) {
        sm8845_usbcon_printf("[chg] pdo: no cached response yet\r\n");
        return;
    }
    sm8845_usbcon_printf("[chg] pdo: cnt=%u vmax=%u imax=%u\r\n", cnt, vmax, imax);
    for (uint32_t i = 0u; i < kPpsMaxPdos; ++i) {
        if (gFc.pdoBuf[i] == 0u) continue;
        const PdoInfo p = decodePdo(gFc.pdoBuf[i]);
        sm8845_usbcon_printf("[chg]   PDO[%u]=0x%08x type=%u(%s) %u..%umV max=%umA\r\n",
                             i, p.raw, p.type,
                             (p.type == 0u) ? "FIXED" : (p.type == 3u) ? "PPS" : "OTHER",
                             p.minMv, p.maxMv, p.maxMa);
    }
}

__attribute__((noinline))
void setFixedPdSafe(uint32_t mv) {
    if (!isValidFixedPdMv(mv)) {
        sm8845_usbcon_printf("[chg] pd: REFUSED invalid voltage %umV (allowed: 5000|9000|12000)\r\n", mv);
        return;
    }
    Opd2515BatteryTelemetry t = {};
    opd2515_battery_get_telemetry(&t);
    if (!t.up || !t.usbOnline) {
        sm8845_usbcon_printf("[chg] pd: REFUSED soccp_up=%u usbOnline=%u\r\n", t.up, t.usbOnline);
        return;
    }
    int32_t p7 = 0, p8 = 0;
    const bool ok7 = fetchSoccpPropRo(kPropChgType, &p7);
    const bool ok8 = fetchSoccpPropRo(kPropChgSubType, &p8);
    const uint32_t ctype = mapChargerType(ok7 ? static_cast<uint32_t>(p7) : 0u,
                                          ok8 ? static_cast<uint32_t>(p8) : 0u);
    if (isFastChgBlockedByUsbOrDp()) {
        sm8845_usbcon_printf("[chg] pd: REFUSED while USB host/own-bus/UFP/DP active\r\n");
        return;
    }
    if (mv > 5000u && !isConfirmedWallCharger(ok7, ctype)) {
        sm8845_usbcon_printf("[chg] pd: REFUSED >5V on USB data host (ok7=%u type=%u)\r\n",
                             ok7 ? 1u : 0u, ctype);
        return;
    }
    const int rc = opd2515_battery_soccp_set(kPropFixedPdMv, static_cast<int32_t>(mv));
    gFc.pdAgreedMs = nowMs();
    if (rc == 0) __atomic_store_n(&gFc.pdOverrideMv, (mv == 5000u) ? 0u : mv, __ATOMIC_RELEASE);
    sm8845_usbcon_printf("[chg] pd: SET prop=0x47 val=%umV send_rc=%d (ctype=%u)\r\n", mv, rc, ctype);
}

__attribute__((noinline))
void dumpTraceLog() {
    if (gFc.logLock) IOSimpleLockLock(gFc.logLock);
    const uint32_t n = gFc.traceLen;
    memcpy(gFc.traceOut, gFc.traceBuf, n);
    gFc.traceOut[n] = '\0';
    if (gFc.logLock) IOSimpleLockUnlock(gFc.logLock);
    sm8845_usbcon_printf("\r\n[chg] === FastChg Trace (%u B) ===\r\n", n);
    // Print line-by-line to stay well below sm8845_usbcon_printf's single-call buffer (~512 B)
    uint32_t pos = 0u;
    while (pos < n) {
        uint32_t end = pos;
        while (end < n && gFc.traceOut[end] != '\n' && (end - pos) < 160u) end++;
        const char saved = gFc.traceOut[end];
        gFc.traceOut[end] = '\0';
        sm8845_usbcon_printf("%s\r\n", gFc.traceOut + pos);
        gFc.traceOut[end] = saved;
        pos = (saved == '\n') ? (end + 1u) : end;
    }
    sm8845_usbcon_printf("[chg] === End ===\r\n");
}

void fastChgResetHook(void) {
    opd2515_fastchg_emergency_restore();
}

} // namespace

extern "C" void opd2515_fastchg_get_hwmon(uint32_t *outArmed, uint8_t *outActive,
                                          uint8_t *outMasterOn, uint8_t *outSlaveOn,
                                          int32_t *outVbusMv, int32_t *outIbusMa) {
    const uint32_t mode = __atomic_load_n(&gFc.activeMode, __ATOMIC_ACQUIRE);
    if (outArmed) *outArmed = __atomic_load_n(&gFc.armedLevel, __ATOMIC_ACQUIRE);
    if (outActive) *outActive = static_cast<uint8_t>(mode);
    if (outMasterOn) *outMasterOn = gFc.masterCpOn ? 1u : 0u;
    if (outSlaveOn) *outSlaveOn = gFc.slaveCpOn ? 1u : 0u;
    if (mode == kFcModeSvooc || mode == kFcModePps || mode == kFcModeUfcs) {
        if (outVbusMv) *outVbusMv = static_cast<int32_t>(gFc.masterAdc.vbusMv);
        if (outIbusMa) *outIbusMa = static_cast<int32_t>(gFc.masterAdc.ibusMa + (gFc.slaveCpOn ? gFc.slaveAdc.ibusMa : 0u));
    } else {
        if (outVbusMv) *outVbusMv = 0;
        if (outIbusMa) *outIbusMa = 0;
    }
}

extern "C" uint32_t opd2515_fastchg_get_mode(void) { return gChargeFast; }

extern "C" int opd2515_fastchg_set_mode(uint32_t mode) {
    if (mode > 1u) return -1;
    if (gChargeFast != mode) { gChargeFast = mode; traceAppendLine("charging: %s", mode != 0u ? "fast" : "as the stock system does"); }
    return 0;
}

// 1: the pump pulls its line low once a charger is plugged in; 0: not (a charger is there already, or the pump does not answer).
// Off: 1 when that has happened meanwhile.
extern "C" int opd2515_fastchg_plug_watch(int on) {
    static bool watching = false;
    if (on != 0 && (watching || gFc.keep.lostMs == 0ULL || gFc.keep.kept || __atomic_load_n(&gFc.activeMode, __ATOMIC_ACQUIRE) != 0u)) return watching ? 1 : 0;
    if (on == 0 && !watching) return 0;
    BbI2cBus bus;
    uint8_t flags = 0u, mask = 0u;
    int rc = -1;
    if (bus.begin(kGpioMasterSda, kGpioMasterScl)) {
        rc = bus.writeReg8(kI2cAddrSc8547, kScRegIntMask, on != 0 ? 0x00u : kScIntAdapter);
        if (rc == 0) rc = bus.readReg8(kI2cAddrSc8547, kScRegIntMask, &mask);
        if (rc == 0) rc = bus.readReg8(kI2cAddrSc8547, kScRegIntFlag, &flags);   // reading clears them
    }
    bus.end();
    if (on == 0) {
        watching = false;
        return rc == 0 && (flags & kScIntAdapter) != 0u ? 1 : 0;
    }
    if (rc != 0 || (mask & kScIntAdapter) != 0u || !pumpLineOpen()) return 0;
    IODelay(20);
    watching = !pumpLineLow();
    return watching ? 1 : 0;
}

extern "C" uint32_t opd2515_fastchg_note_vbus(int online, int contact) {
    const uint64_t now = nowMs();
    const uint64_t lostMs = gFc.keep.lostMs;
    const SvoocKeepEvent ev = svoocKeepStep(gFc.keep, online != 0, contact, __atomic_load_n(&gFc.dealtWith, __ATOMIC_ACQUIRE) != 0u, now);
    __atomic_store_n(&gFc.contact, contact, __ATOMIC_RELEASE);
    __atomic_store_n(&gFc.returns, gFc.keep.returns, __ATOMIC_RELEASE);
    if (ev == kKeepLost || ev == kKeepUnplugged) __atomic_store_n(&gFc.usbBad, 0u, __ATOMIC_RELEASE);
    if (ev == kKeepLost) {
        traceAppendLine("VBUS away, plug contact %d", contact);
    } else if (ev == kKeepBack) {
        __atomic_store_n(&gFc.settleUntilMs, now + kSvoocSettleMs, __ATOMIC_RELEASE);
        traceAppendLine("VBUS back after %u ms, #%u: up to %u00mA%s", static_cast<uint32_t>(now - lostMs), gFc.keep.returns,
                        svoocKeepLimit(gFc.keep.returns, 61u), gFc.keep.returns < kSvoocKeepOff ? "" : ", fast charging off");
    } else if (ev == kKeepUnplugged) {
        traceAppendLine("VBUS gone: unplugged (contact %d)", contact);
        (void)__atomic_add_fetch(&gFc.unplugs, 1u, __ATOMIC_ACQ_REL);
        __atomic_store_n(&gFc.settleUntilMs, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.dealtWith, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.badCable, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.full, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.txFails, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.garbled, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.maxGapMs, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gFc.maxAnswerUs, 0u, __ATOMIC_RELEASE);
    }
    // Android shows "charging" with the plug, not only when the gauge has seen the current.
    if (ev == kKeepPlugged || (ev == kKeepUnplugged && online != 0)) {
        traceAppendLine("VBUS there: plugged in");
        __atomic_store_n(&gFc.settleUntilMs, now + kSvoocSettleMs, __ATOMIC_RELEASE);
    }
    return (gFc.keep.kept ? kOpdFastChgHold : 0u) |
           (online && now < __atomic_load_n(&gFc.settleUntilMs, __ATOMIC_ACQUIRE) ? kOpdFastChgSettle : 0u);
}

// Longest honest silence with the input off: about 5 s, when this thread waits for its turn to ask the firmware while somebody reads
// kern.opd2515_fastchg_diag (19 questions, 0.25 s each when the firmware does not answer, and the profiles, 0.3 s). Otherwise well below one.
extern "C" int opd2515_fastchg_hung(int held) {
    if (!opd2515_guard::quietTooLong(gFc.quiet, held != 0, __atomic_load_n(&gFc.beat, __ATOMIC_ACQUIRE), nowMs())) return 0;
    __atomic_store_n(&gFc.revoked, 1u, __ATOMIC_SEQ_CST);
    __atomic_store_n(&gFc.activeMode, kFcModeIdle, __ATOMIC_RELEASE);
    traceAppendLine("THE CHARGING THREAD HANGS: the charger is taken back, nothing begins any more until a restart");
    return 1;
}

extern "C" void opd2515_fastchg_init(void) {
    if (gFc.inited) return;
    gFc.inited = true;
    gFc.lock = IOLockAlloc();
    gFc.soccpLock = IOLockAlloc();
    gFc.wasLock = IOLockAlloc();
    gFc.logLock = IOSimpleLockAlloc();
    if (!gFc.resetHooked) {
        sm8845_usbcon_register_reset_hook(fastChgResetHook);
        gFc.resetHooked = true;
    }
    if (!gFc.sysctlRegistered) {
        memset(&gFc.oidCtrl, 0, sizeof(gFc.oidCtrl));
        gFc.oidCtrl.oid_parent  = &sysctl__kern_children;
        gFc.oidCtrl.oid_number  = OID_AUTO;
        gFc.oidCtrl.oid_kind    = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);   // written by root's opd-tuned only
        gFc.oidCtrl.oid_name    = "opd2515_fastchg";
        gFc.oidCtrl.oid_handler = sysctlFastChgCtrl;
        gFc.oidCtrl.oid_fmt     = "I";
        gFc.oidCtrl.oid_descr   = "OPD2515 SuperVOOC/PD max current (0=OFF, 10..61 x100mA)";
        gFc.oidCtrl.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gFc.oidCtrl);

        memset(&gFc.oidLog, 0, sizeof(gFc.oidLog));
        gFc.oidLog.oid_parent  = &sysctl__kern_children;
        gFc.oidLog.oid_number  = OID_AUTO;
        gFc.oidLog.oid_kind    = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_ANYBODY | CTLFLAG_LOCKED | CTLFLAG_OID2);
        gFc.oidLog.oid_name    = "opd2515_fastchg_log";
        gFc.oidLog.oid_handler = sysctlFastChgLog;
        gFc.oidLog.oid_fmt     = "A";
        gFc.oidLog.oid_descr   = "OPD2515 SuperVOOC/PD trace ring buffer";
        gFc.oidLog.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gFc.oidLog);

        memset(&gFc.oidDiag, 0, sizeof(gFc.oidDiag));
        gFc.oidDiag.oid_parent  = &sysctl__kern_children;
        gFc.oidDiag.oid_number  = OID_AUTO;
        gFc.oidDiag.oid_kind    = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_ANYBODY | CTLFLAG_LOCKED | CTLFLAG_OID2);
        gFc.oidDiag.oid_name    = "opd2515_fastchg_diag";
        gFc.oidDiag.oid_handler = sysctlFastChgDiag;
        gFc.oidDiag.oid_fmt     = "A";
        gFc.oidDiag.oid_descr   = "OPD2515 FastChg read-only SOCCP/PDO/CP diagnostics";
        gFc.oidDiag.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gFc.oidDiag);
        gFc.sysctlRegistered = true;
    }
    uint32_t bootLvl = 0u;
    if (PE_parse_boot_argn("opd-fastchg", &bootLvl, sizeof(bootLvl)) && bootLvl > 0u) {
        setArmedLevel(bootLvl);
    }
}

extern "C" void opd2515_fastchg_emergency_restore(void) {
    // Panic/reset-safe (lockless): stop worker, disable both CPs FIRST, then drop PD->5V,
    // restore WAS4783 to USB, clear cpWorkStart, and resume main buck.
    __atomic_store_n(&gFc.armedLevel, 0u, __ATOMIC_RELEASE);
    const uint32_t hadMode = __atomic_exchange_n(&gFc.activeMode, static_cast<uint32_t>(kFcModeIdle), __ATOMIC_ACQ_REL);
    const uint32_t hadHw  = __atomic_exchange_n(&gFc.hwTouched, 0u, __ATOMIC_ACQ_REL);
    const uint32_t hadPd  = __atomic_exchange_n(&gFc.pdOverrideMv, 0u, __ATOMIC_ACQ_REL);
    const uint32_t hadPps = __atomic_exchange_n(&gFc.ppsOverrideActive, 0u, __ATOMIC_ACQ_REL);
    if (hadHw != 0u) {
        BbI2cBus bus;
        if (bus.begin(kGpioSlaveSda, kGpioSlaveScl, 2500u)) {
            (void)bus.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, 0x01u);
        }
        bus.end();
        if (bus.begin(kGpioMasterSda, kGpioMasterScl, 2500u)) {
            (void)bus.writeReg8(kI2cAddrSc8547, kScRegChgCtrl, 0x00u);
            (void)bus.writeReg8(kI2cAddrSc8547, kScRegVoocCtrl, 0x00u);
            if (hadMode == kFcModeUfcs) {        // back to 5 V at once; otherwise the adapter's watchdog does it in 3 s
                (void)bus.writeReg8(kI2cAddrSc8547, opd2515_ufcs::kRegCtrl1, opd2515_ufcs::kCtrl1On | opd2515_ufcs::kCtrl1HardReset);
                IODelay(3000);
                (void)bus.writeReg8(kI2cAddrSc8547, opd2515_ufcs::kRegCtrl1, 0x00u);
            }
        }
        bus.end();
        if (bus.begin(kGpioSwSda, kGpioSwScl, 2500u)) {
            uint8_t c04 = kWasEnDefault, c05 = kWasSelUsb, n04 = kWasEnDefault, n05 = kWasSelUsb;
            if (bus.readReg8(kI2cAddrWas4783, kWasRegSwEnable, &c04) == 0 &&
                bus.readReg8(kI2cAddrWas4783, kWasRegSwSelect, &c05) == 0) {
                opd2515_dp::planWas4783FastChg(c04, c05, false, &n04, &n05);
            }
            (void)bus.writeReg8(kI2cAddrWas4783, kWasRegSwSelect, n05);
            (void)bus.writeReg8(kI2cAddrWas4783, kWasRegSwEnable, n04);
        }
        bus.end();
    }
    if (hadPd != 0u || hadPps != 0u) {
        (void)opd2515_battery_soccp_set(kPropFixedPdMv, 5000);
    }
    if (hadHw != 0u || hadPps != 0u) {
        (void)opd2515_battery_soccp_set(kPropCpWorkStart, 0);
        opd2515_battery_set_icl(-1, 0u);
        opd2515_battery_hold_input(0u);
    }
}

// Before the real sleep: the pumps' watchdog would switch them off, but the charger's input would stay off for hours.
extern "C" int opd2515_fastchg_sleep(int on) {
    __atomic_store_n(&gFc.asleep, on != 0 ? 1u : 0u, __ATOMIC_SEQ_CST);
    if (on == 0) return 0;
    const auto busy = [] { return !revoked() && __atomic_load_n(&gFc.workerRunning, __ATOMIC_ACQUIRE) != 0u && __atomic_load_n(&gFc.resting, __ATOMIC_ACQUIRE) == 0u; };
    for (unsigned i = 0u; i < 250u && busy(); ++i) IOSleep(20);
    return busy() ? -1 : 0;
}

extern "C" __attribute__((noinline))
int opd2515_was4783_read_regs(uint8_t *r00, uint8_t *r04, uint8_t *r05,
                              uint8_t *r06, uint8_t *r07) {
    opd2515_fastchg_init();
    if (gFc.wasLock) IOLockLock(gFc.wasLock);
    BbI2cBus bus;
    int rc = -1;
    if (bus.begin(kGpioSwSda, kGpioSwScl, 2500u)) {
        uint8_t v00 = 0, v04 = 0, v05 = 0, v06 = 0, v07 = 0;
        rc = bus.readReg8(kI2cAddrWas4783, 0x00u, &v00) |
             bus.readReg8(kI2cAddrWas4783, kWasRegSwEnable, &v04) |
             bus.readReg8(kI2cAddrWas4783, kWasRegSwSelect, &v05) |
             bus.readReg8(kI2cAddrWas4783, kWasRegSwStatus0, &v06) |
             bus.readReg8(kI2cAddrWas4783, 0x07u, &v07);
        if (r00) *r00 = v00;
        if (r04) *r04 = v04;
        if (r05) *r05 = v05;
        if (r06) *r06 = v06;
        if (r07) *r07 = v07;
    }
    bus.end();
    if (gFc.wasLock) IOLockUnlock(gFc.wasLock);
    return rc;
}

extern "C" __attribute__((noinline))
int opd2515_was4783_set_dp_aux(int enable, int reverseOrient, uint8_t *outSt1) {
    opd2515_fastchg_init();
    if (gFc.wasLock) IOLockLock(gFc.wasLock);
    BbI2cBus bus;
    int rc = -1;
    uint8_t st1 = 0u;
    if (bus.begin(kGpioSwSda, kGpioSwScl, 2500u)) {
        uint8_t c04 = 0u, c05 = 0u;
        if (bus.readReg8(kI2cAddrWas4783, kWasRegSwEnable, &c04) == 0 &&
            bus.readReg8(kI2cAddrWas4783, kWasRegSwSelect, &c05) == 0) {
            const opd2515_dp::Was4783Plan plan =
                opd2515_dp::planWas4783DpAux(c04, c05, enable != 0, reverseOrient != 0);
            rc = 0;
            if (plan.changed) {
                // Break-before-make ONLY on SBU bits [6:5] — NEVER drops USB 2.0 D+/D- bits [4:3]!
                rc |= bus.writeReg8(kI2cAddrWas4783, kWasRegSwEnable, plan.breakEn);
                rc |= bus.writeReg8(kI2cAddrWas4783, kWasRegSwSelect, plan.targetSel);
                IODelay(55);
                rc |= bus.writeReg8(kI2cAddrWas4783, kWasRegSwEnable, plan.targetEn);
                IOSleep(2);
            }
            if (rc == 0) {
                rc = bus.readReg8(kI2cAddrWas4783, 0x07u, &st1);
                if (rc == 0 && enable != 0 && !opd2515_dp::isWas4783AuxStatusValid(st1)) {
                    rc = -5; // -EIO: SBU switch did not close onto AUX1/2
                }
            }
        }
    }
    bus.end();
    if (gFc.wasLock) IOLockUnlock(gFc.wasLock);
    if (outSt1) *outSt1 = st1;
    return rc;
}

extern "C" void opd2515_cmd_refuse(void);   // Opd2515HwMon.cpp

extern "C" int opd2515_fastchg_handle_s6_cmd(const char *arg) {
    if (!arg) return 0;
    if (strcmp(arg, "chg") != 0 && strncmp(arg, "chg ", 4) != 0) return 0;

    opd2515_fastchg_init();
    if (gFc.lock) IOLockLock(gFc.lock);

    const char *sub = (arg[3] == ' ') ? (arg + 4) : "status";
    while (*sub == ' ') sub++;
    const bool probe = *sub == '\0' || strcmp(sub, "status") == 0 || strcmp(sub, "probe") == 0;
    const bool onBus = probe || strcmp(sub, "adc") == 0 || strcmp(sub, "dump") == 0;
    const bool volts = strncmp(sub, "pd ", 3) == 0;      // the voltage under the pumps
    const bool mine = (onBus || volts) && busTake(gFc.busUser, kBusConsole);

    if ((onBus || volts) && !mine) {
        sm8845_usbcon_printf("\r\n[chg] %s: REFUSED while charging through the pumps, see kern.opd2515_fastchg_diag and _log\r\n", *sub != '\0' ? sub : "status");
        opd2515_cmd_refuse();
    } else if (probe) {
        sm8845_usbcon_printf("\r\n[chg] === OPD2515 FastChg Hardware Probe ===\r\n");
        probeWas4783Ro();
        probeSc8547Ro("master_cp", kGpioMasterSda, kGpioMasterScl, kGpioMasterIrq, &gFc.masterId);
        probeSc8547Ro("slave_cp",  kGpioSlaveSda,  kGpioSlaveScl,  kGpioSlaveIrq,  &gFc.slaveId);
        querySoccpSummaryRo();
    } else if (strcmp(sub, "adc") == 0) {
        sm8845_usbcon_printf("\r\n[chg] === SC8547D ADC Read ===\r\n");
        readSc8547AdcSafe("master_cp", kGpioMasterSda, kGpioMasterScl);
        readSc8547AdcSafe("slave_cp",  kGpioSlaveSda,  kGpioSlaveScl);
    } else if (strcmp(sub, "dump") == 0) {
        sm8845_usbcon_printf("\r\n[chg] === SC8547D Full RO Register Dump ===\r\n");
        dumpSc8547RegsRo("master_cp", kGpioMasterSda, kGpioMasterScl, 0x3du);
        dumpSc8547RegsRo("slave_cp",  kGpioSlaveSda,  kGpioSlaveScl,  0x3du);
    } else if (strcmp(sub, "pdo") == 0) {
        sm8845_usbcon_printf("\r\n[chg] === SOCCP USB-PD / PPS PDO Read (0x10004) ===\r\n");
        queryPdoRo();
    } else if (strcmp(sub, "log") == 0) {
        dumpTraceLog();
    } else if (strcmp(sub, "ufcs") == 0) {
        const bool runs = __atomic_load_n(&gFc.workerRunning, __ATOMIC_ACQUIRE) != 0u;
        if (runs) __atomic_store_n(&gFc.ufcsAsk, 1u, __ATOMIC_RELEASE);
        sm8845_usbcon_printf("\r\n[chg] ufcs: %s\r\n", runs ? "asked, see kern.opd2515_fastchg_log" : "fast charging is off (kern.opd2515_fastchg)");
    } else if (strcmp(sub, "svooc off") == 0) {
        setArmedLevel(0u);
        sm8845_usbcon_printf("\r\n[chg] svooc: OFF (disarmed)\r\n");
    } else if (strcmp(sub, "svooc on") == 0 || strncmp(sub, "svooc on ", 9) == 0) {
        uint32_t lvl = 20u; // Safe default: 2.0A (~20W)
        if (sub[8] == ' ') {
            const char *p = sub + 9;
            const uint32_t v = parseU32(p);
            if (v > 0u) lvl = v;
        }
        setArmedLevel(lvl);
        sm8845_usbcon_printf("\r\n[chg] svooc: ARMED max=%u00mA (will activate only on non-host charger)\r\n",
                             __atomic_load_n(&gFc.armedLevel, __ATOMIC_ACQUIRE));
    } else if (strncmp(sub, "soccp ", 6) == 0) {
        const char *p = sub + 6;
        const uint32_t prop = parseU32(p);
        int32_t val = 0;
        const bool ok = fetchSoccpPropRo(prop, &val);
        sm8845_usbcon_printf("\r\n[chg] soccp RO GET prop=%u (0x%x) -> %s %d (0x%x)\r\n", prop, prop, ok ? "val" : "no answer", val, static_cast<uint32_t>(val));
    } else if (strncmp(sub, "pd ", 3) == 0) {
        const char *p = sub + 3;
        setFixedPdSafe(parseU32(p));
    } else {
        sm8845_usbcon_printf(
            "\r\n[chg] usage: s6 chg <probe|adc|dump|pdo|log|ufcs|svooc on [10..61]|svooc off|soccp <prop>|pd <5000|9000|12000>>\r\n");
    }

    if (mine) busGive(gFc.busUser);
    if (gFc.lock) IOLockUnlock(gFc.lock);
    return 1;
}
