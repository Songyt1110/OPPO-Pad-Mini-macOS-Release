// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): Stage 5C Wave P3 Native Physical Buttons Driver (SPMI PMIC Arbiter v8.0).
//
// Hardware facts strictly verified from live capture/live.dts & Boot #48 hw keys:
//   - Controller: qcom,canoe-spmi-pmic-arb (SPMI PMIC Arbiter v8.0, VER=0x80000001, 2048 APIDs)
//       core=0x0c400000 (0x3000), chnl_map=0x0c403000 (0x8000), chnl_owner=0x0c42a000 (0x8000),
//       obsrvr=0x0c4c0000 (0x400000, v8 offset = 0x40000*ee + 0x20*apid; ee=0 for APPS).
//   - Buttons (capture/live.dts):
//       * Power Key  : PMK8550 SID 0, pon_hlos@1300 (PPID 0x013), INT_RT_STS(0x10) bit 7 (active HIGH)
//       * Volume Up  : PMK8550 SID 0, pon_hlos@1300 (PPID 0x013), INT_RT_STS(0x10) bit 6 (active HIGH)
//       * Volume Down: PM8550  SID 1, pinctrl@8800 gpio6 (PPID 0x18d), INT_RT_STS(0x10) bit 0 (active LOW)
//
// Read-Only Bus Architecture:
//   - Never writes to the PMICs itself; the keys' interrupts are set up in Opd2515PmicIrq.cpp.
//   - Uses ONLY the hardware read-only SPMI Observer channel (`obsrvr@0x0c4c0000`, OP_EXT_READL).
//   - All MMIO accesses use noinline non-writeback ldr/str (Gunyah EL2 ISV=1 compliant).
//   - Delivers native macOS Volume Up (0x00E9) / Volume Down (0x00EA) / Wake / Brightness combos
//     via existing Opd2515TouchHid Consumer Control HID Report ID 4.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include "Opd2515IdleDisplay.h"
#include "Opd2515Dp.h"
#include "Opd2515Sensors.h"
#include "Opd2515Camera.h"
extern "C" void opd2515_cmd_note(int (*fn)(const char *line));   // Opd2515HwMon.cpp: also reachable through kern.opd2515.cmd

extern "C" {
void sm8845_usbcon_register_cmd(int (*fn)(const char *line));
void sm8845_usbcon_printf(const char *fmt, ...) __printflike(1, 2);
void opd2515_hid_consumer_set(uint16_t usage);
void opd2515_hid_key_tap(uint8_t mods, uint8_t usage);
void opd2515_kbd_send_wake(void);
void opd2515_kbd_set_keepalive(uint32_t sec);
uint32_t opd2515_kbd_get_keepalive(void);
void opd2515_dpu_step_backlight(int deltaPct);
void opd2515_touch_set_sleep(int sleep);
void opd2515_touch_post_lock_action(void);
int  opd2515_touch_ctrl_active(void);
int  opd2515_sensors_get_telemetry(int32_t accel[3], int8_t *orient, uint8_t *alsOn,
                                   int32_t *lux, uint8_t *hallOn, uint8_t *hallClosed);
}

extern "C" void opd2515_penchg_set_screen_on(int on);
extern "C" void opd2515_flash_set_screen_off(int off);
extern "C" int  opd2515_lpm_is_sleeping(void);
extern "C" volatile uint64_t opd2515_ui_touch_abs;
extern "C" void opd2515_pmic_irq_init(uint32_t volDownPpid, void (*keyDown)(void));
extern "C" int opd2515_pmic_keys_armed(void);
extern "C" uint32_t opd2515_dark_idle_delay_ms(uint32_t mult);

namespace {

constexpr uint64_t kSpmiCorePhys   = 0x0c400000ULL;
constexpr uint64_t kSpmiMapPhys    = 0x0c403000ULL;
constexpr uint64_t kSpmiOwnerPhys  = 0x0c42a000ULL;
constexpr uint64_t kSpmiObsPhys    = 0x0c4c0000ULL;

constexpr uint32_t kPonPpid        = 0x013u; // SID 0, PMK8550 pon_hlos@1300
constexpr uint32_t kVolDownPpid    = 0x18du; // SID 1, PM8550 pinctrl@8800 gpio6
constexpr uint32_t kObsStrideV8    = 0x20u;  // EE 0 base + 0x20 * apid
constexpr uint32_t kObsCmdOff      = 0x00u;
constexpr uint32_t kObsStatusOff   = 0x08u;
constexpr uint32_t kObsRdata0Off   = 0x18u;
constexpr uint32_t kOpExtReadl     = 1u;
constexpr uint32_t kStatusDone     = 1u << 0;
constexpr uint32_t kStatusErrMask  = 0x0eu;

constexpr uint8_t  kRegType        = 0x04u;
constexpr uint8_t  kRegSubtype     = 0x05u;
constexpr uint8_t  kRegIntRtSts    = 0x10u;

constexpr uint8_t  kBitPower       = 1u << 7; // PON bit 7 (active HIGH)
constexpr uint8_t  kBitResin       = 1u << 6; // PON bit 6 (active HIGH -> VolUp on OPD2515)
constexpr uint8_t  kBitGpio        = 1u << 0; // PM8550 GPIO6 bit 0 (active LOW -> VolDown)

constexpr uint16_t kHidVolUp       = 0x00e9u;
constexpr uint16_t kHidVolDown     = 0x00eau;
constexpr uint16_t kHidPower       = 0x0030u;

enum PwrMode : uint32_t {
    kPwrToggle = 0, // Tablet-style toggle: ON -> Lock+OLED off; OFF -> OLED on+full wake
    kPwrWake   = 1, // Wake pulse + refresh backlight
    kPwrLock   = 2, // Ctrl+Cmd+Q lock screen
    kPwrHid    = 3, // Consumer Power (0x0030)
    kPwrBl     = 4, // Cycle OLED brightness
};
volatile uint32_t gScreenOff = 0;
volatile uint64_t gScreenOffSinceAbs = 0ULL;
IOLock *gScreenLock = nullptr;
IOLock *gScreenEventLock = nullptr;   // only for whoever waits for the screen to change
volatile uint32_t gScreenSeq = 0;
void screenChanged() {
    if (!gScreenEventLock) return;
    IOLockLock(gScreenEventLock);
    gScreenSeq = gScreenSeq + 1u;
    IOLockWakeup(gScreenEventLock, const_cast<uint32_t *>(&gScreenSeq), false);
    IOLockUnlock(gScreenEventLock);
}
volatile uint32_t gSavedKeepalive = 45u;

// Low two bits are the mode. Off -> on invalidates old work, including
// a lock intent in flight when the mode changes twice between polls.
uint64_t gModeToken = opd_idle::kDefaultMode;
uint64_t gScreenEpoch = 0, gLastWakeAbs = 0, gLastButtonAbs = 0;
uint32_t gInputBusy = 0, gIdleBusy = 0, gManualTransitions = 0;
uint32_t gEnqueued = 0, gApplied = 0, gFailed = 0, gRejected = 0, gLastReject = 0;
opd_idle::Request gIdleRequest = {}; // one owner from reservation through worker exit

uint64_t idleMs(uint64_t abs) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(abs, &ns);
    return ns / NSEC_PER_MSEC;
}

void recordInput() {
    __atomic_store_n(&gLastButtonAbs, mach_absolute_time(), __ATOMIC_RELEASE);
}

// Gunyah EL2 ISV=1 compliant non-writeback 32-bit MMIO primitives.
__attribute__((noinline))
uint32_t mmioRd32(volatile uint8_t *base, uint32_t off) {
    uint32_t val = 0;
    volatile uint8_t *addr = base + off;
    __asm__ volatile("ldr %w0, [%1]\n\tdsb ld" : "=r"(val) : "r"(addr) : "memory");
    return val;
}

__attribute__((noinline))
void mmioWr32(volatile uint8_t *base, uint32_t off, uint32_t val) {
    volatile uint8_t *addr = base + off;
    __asm__ volatile("dsb st\n\tstr %w0, [%1]\n\tdsb sy" :: "r"(val), "r"(addr) : "memory");
}

IOMemoryMap *mapMmio(uint64_t phys, uint64_t size, volatile uint8_t **outVa, bool readOnly) {
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, size);
    if (!mem) return nullptr;
    IOOptionBits opts = kIOMapAnywhere | kIOMapInhibitCache;
    if (readOnly) opts |= kIOMapReadOnly;
    IOMemoryMap *m = mem->map(opts);
    mem->release();
    if (!m || !m->getVirtualAddress()) {
        OSSafeReleaseNULL(m);
        return nullptr;
    }
    *outVa = reinterpret_cast<volatile uint8_t *>(m->getVirtualAddress());
    return m;
}

struct ButtonState {
    bool discovered;
    uint32_t spmiVer;
    uint32_t spmiFeat;
    uint32_t maxApids;
    uint32_t validApids;
    int32_t ponApid;
    int32_t volDownApid;
    uint32_t ponMap;
    uint32_t volDownMap;
    uint32_t ponOwner;
    uint32_t volDownOwner;

    IOMemoryMap *obsMap;
    volatile uint8_t *obsVa;

    volatile uint32_t running;
    volatile uint32_t stopReq;
    volatile uint32_t swapVol;
    volatile uint32_t dynamicVol;
    volatile uint32_t displayRot;
    volatile uint32_t pwrMode;
    volatile uint32_t logEdges;

    uint8_t lastPonSts;
    uint8_t lastGpioSts;
    uint32_t polls;
    uint32_t readErrs;
    uint32_t pressMask; // bit0=Power, bit1=VolUp, bit2=VolDown
    uint32_t pwrCount;
    uint32_t volUpCount;
    uint32_t volDownCount;
};

static ButtonState gBtn = {
    false, 0, 0, 0, 0, -1, -1, 0, 0, 0, 0,
    nullptr, nullptr, 0, 0, 0, 1, 0, kPwrToggle, 1,
    0, 0xff, 0, 0, 0, 0, 0, 0
};

// Pure read-only discovery (0 MMIO writes). Safe to run automatically at boot.
void discoverButtonsReadOnly() {
    if (gBtn.discovered) return;
    gBtn.discovered = true;

    volatile uint8_t *core = nullptr, *cmap = nullptr, *own = nullptr;
    IOMemoryMap *mCore = mapMmio(kSpmiCorePhys,  0x1000, &core, true);
    IOMemoryMap *mMap  = mapMmio(kSpmiMapPhys,   0x8000, &cmap, true);
    IOMemoryMap *mOwn  = mapMmio(kSpmiOwnerPhys, 0x8000, &own,  true);
    if (!mCore || !mMap || !mOwn) {
        OSSafeReleaseNULL(mCore); OSSafeReleaseNULL(mMap); OSSafeReleaseNULL(mOwn);
        return;
    }

    gBtn.spmiVer  = mmioRd32(core, 0x0000u);
    gBtn.spmiFeat = mmioRd32(core, 0x0004u);
    const bool v8 = ((gBtn.spmiVer >> 28) & 0xfu) >= 8u;
    gBtn.maxApids = v8 ? (gBtn.spmiFeat & 0x1fffu) : (gBtn.spmiFeat & 0x7ffu);
    if (gBtn.maxApids == 0u || gBtn.maxApids > 4096u) gBtn.maxApids = 2048u;

    for (uint32_t apid = 0; apid < gBtn.maxApids; ++apid) {
        uint32_t m = mmioRd32(cmap, apid * 4u);
        if (m == 0u || m == 0xffffffffu) continue;
        gBtn.validApids++;
        uint32_t ppid = v8 ? (m & 0xfffu) : ((m >> 8) & 0xfffu);
        uint32_t o = mmioRd32(own, apid * 4u);
        uint32_t ee = o & 7u;
        bool irqOwn = v8 ? ((m >> 31) != 0u) : (((m >> 24) & 1u) != 0u);
        if (ppid == kPonPpid) {
            if (gBtn.ponApid < 0 || ee == 0u || irqOwn) {
                gBtn.ponApid = static_cast<int32_t>(apid);
                gBtn.ponMap = m;
                gBtn.ponOwner = o;
            }
        } else if (ppid == kVolDownPpid) {
            if (gBtn.volDownApid < 0 || ee == 0u || irqOwn) {
                gBtn.volDownApid = static_cast<int32_t>(apid);
                gBtn.volDownMap = m;
                gBtn.volDownOwner = o;
            }
        }
    }

    OSSafeReleaseNULL(mCore);
    OSSafeReleaseNULL(mMap);
    OSSafeReleaseNULL(mOwn);
}

bool ensureObsMapped() {
    if (gBtn.obsVa) return true;
    gBtn.obsMap = mapMmio(kSpmiObsPhys, 0x40000u, &gBtn.obsVa, false); // EE=0 window (256 KiB = 8192 APIDs)
    return gBtn.obsVa != nullptr;
}

// Read 1 byte from PMIC peripheral via SPMI v8.0 Observer (EE=0, read-only bus op).
int spmiObsRead8(int32_t apid, uint8_t regAddr, uint8_t &outVal, uint32_t *outSts = nullptr) {
    if (apid < 0 || static_cast<uint32_t>(apid) >= 4096u) return -1;
    if (!ensureObsMapped()) return -2;
    const uint32_t base = static_cast<uint32_t>(apid) * kObsStrideV8;
    const uint32_t cmd = (kOpExtReadl << 27) | (static_cast<uint32_t>(regAddr) << 4) | 0u;
    mmioWr32(gBtn.obsVa, base + kObsCmdOff, cmd);
    for (uint32_t i = 0; i < 20000u; ++i) {
        uint32_t st = mmioRd32(gBtn.obsVa, base + kObsStatusOff);
        if (st & kStatusDone) {
            if (outSts) *outSts = st;
            if (st & kStatusErrMask) return -3;
            outVal = static_cast<uint8_t>(mmioRd32(gBtn.obsVa, base + kObsRdata0Off) & 0xffu);
            return 0;
        }
    }
    return -4;
}

uint32_t readLiveMask(uint8_t &ponSts, uint8_t &gpioSts, int &rcPon, int &rcGpio) {
    ponSts = 0;
    gpioSts = 0xff;
    rcPon = (gBtn.ponApid >= 0) ? spmiObsRead8(gBtn.ponApid, kRegIntRtSts, ponSts) : -1;
    rcGpio = (gBtn.volDownApid >= 0) ? spmiObsRead8(gBtn.volDownApid, kRegIntRtSts, gpioSts) : -1;
    uint32_t mask = 0;
    if (rcPon == 0) {
        if (ponSts & kBitPower) mask |= (1u << 0);
        if (ponSts & kBitResin) mask |= (1u << 1);
    }
    if (rcGpio == 0) {
        if ((gpioSts & kBitGpio) == 0u) mask |= (1u << 2); // active LOW
    }
    if (gBtn.swapVol) {
        uint32_t u = (mask >> 1) & 1u;
        uint32_t d = (mask >> 2) & 1u;
        mask = (mask & 1u) | (d << 1) | (u << 2);
    }
    return mask;
}

extern "C" void opd2515_buttons_set_screen_off(int off, const char *reason);
extern "C" int opd2515_sleep_screen_later(void);   // Opd2515Sleep.cpp
extern "C" int  opd2515_buttons_is_screen_off(void);
extern "C" int  opd2515_buttons_is_sleep_paced(void);

// Caller owns gScreenLock for the entire transition. Only the idle worker
// has already confirmed a locked session in the daemon.
bool applyScreenOffHardwareLocked(bool wantOff, const char *reason, bool skipLock) {
    const bool wasOff = (__atomic_load_n(&gScreenOff, __ATOMIC_ACQUIRE) != 0u);
    if (wantOff == wasOff) return false;
    const uint64_t epoch = __atomic_add_fetch(&gScreenEpoch, 1ull, __ATOMIC_RELEASE);
    bool panelOk;
    const char *src = reason ? reason : "btn";
    if (wantOff) {
        uint32_t ka = opd2515_kbd_get_keepalive();
        if (ka > 0) __atomic_store_n(&gSavedKeepalive, ka, __ATOMIC_RELEASE);
        __atomic_store_n(&gScreenOffSinceAbs, mach_absolute_time(), __ATOMIC_RELEASE);
        __atomic_store_n(&gScreenOff, 1u, __ATOMIC_RELEASE);
        opd2515_kbd_set_keepalive(0u);
        bool usedUnlockAction = !skipLock && (opd2515_touch_ctrl_active() != 0);
        if (usedUnlockAction) {
            // Path 2B: let OPDTouchControl invoke SACSwitchToLoginWindow() (when OPDUnlock ON)
            // or SACLockScreenImmediate() (when OFF) — avoids Ctrl+Cmd+Q double-lock!
            opd2515_touch_post_lock_action();
            IOSleep(150);
        } else if (!skipLock) {
            opd2515_hid_key_tap(0x09u, 0x14u); // Fallback Ctrl+Cmd+Q lock screen
        }
        opd2515_touch_set_sleep(1);
        panelOk = opd2515_dpu_panel_transition(true, epoch);
        opd2515_sensors_set_sleep(1);      // Pause continuous IMU/ALS streams while screen is off (Hall stays active)
        opd2515_penchg_set_screen_on(0);   // Switch MT5806 to slow scan while screen is off
        opd2515_flash_set_screen_off(1);   // Force rear torch OFF on display sleep
        opd2515_camera_set_screen_off(1);  // Power down camera rails on display sleep
        opd2515_dp_set_screen_off(1);      // Pause external DP stream & audio cleanly on sleep
        screenChanged();
        if (gBtn.logEdges) {
            sm8845_usbcon_printf("\r\n[%s] SCREEN OFF (%s + panel sleep requested + touch/IMU paused)\r\n",
                                 src, skipLock ? "lock confirmed" : usedUnlockAction ? "OPDUnlock Path2B" : "Ctrl+Cmd+Q");
        }
    } else {
        if (opd2515_sleep_screen_later() != 0) return true;   // its parts are being switched off right now
        uint32_t ka = __atomic_load_n(&gSavedKeepalive, __ATOMIC_ACQUIRE);
        panelOk = opd2515_dpu_panel_transition(false, epoch);
        __atomic_store_n(&gLastWakeAbs, mach_absolute_time(), __ATOMIC_RELEASE);
        __atomic_store_n(&gScreenOff, 0u, __ATOMIC_RELEASE);
        opd2515_kbd_set_keepalive(ka ? ka : 45u);
        opd2515_touch_set_sleep(0);
        opd2515_sensors_set_sleep(0);      // Resume IMU/ALS streams on screen wake
        opd2515_penchg_set_screen_on(1);   // Switch MT5806 back to fast scan while screen is on
        opd2515_flash_set_screen_off(0);   // Re-allow rear torch when screen is on
        opd2515_dp_set_screen_off(0);      // Resume external DP display if still connected
        opd2515_kbd_send_wake();           // Full macOS display wake
        screenChanged();
        if (gBtn.logEdges) {
            sm8845_usbcon_printf("\r\n[%s] SCREEN ON (panelOk=%u + IMU resumed + full wake)\r\n", src, panelOk);
        }
    }
    return panelOk;
}

void applyScreenOffState(bool wantOff, const char *reason) {
    if (!gScreenLock) return;
    __atomic_fetch_add(&gManualTransitions, 1u, __ATOMIC_ACQ_REL);
    recordInput(); // invalidate any stale request, including a redundant Hall wake
    IOLockLock(gScreenLock);
    applyScreenOffHardwareLocked(wantOff, reason, false);
    IOLockUnlock(gScreenLock);
    __atomic_fetch_sub(&gManualTransitions, 1u, __ATOMIC_RELEASE);
}

// Poll without allocating the capture ring (get_caps would allocate it).
// A zero frame timeout still takes the camera mutex, so sample before
// acquiring the screen lock and check TTL and input after sampling.
bool cameraActive() {
    if (opd2515_buttons_is_screen_off()) return false;
    uint64_t frame[4]{};
    return opd_idle::cameraBusy(opd2515_camera_uc_wait_frame(0, 0, frame));
}

opd_idle::Hardware idleHardware(bool camera) {
    // The debounced Hall state is published before its worker is dispatched.
    // Catch an edge even if the worker hasn't reached applyScreenOffState yet.
    uint8_t enabled = 0, closed = 0;
    opd2515_sensors_get_telemetry(nullptr, nullptr, nullptr, nullptr, &enabled, &closed);
    const uint64_t wake = __atomic_load_n(&gLastWakeAbs, __ATOMIC_ACQUIRE);
    const uint64_t button = __atomic_load_n(&gLastButtonAbs, __ATOMIC_ACQUIRE);
    const uint64_t touch = __atomic_load_n(&opd2515_ui_touch_abs, __ATOMIC_ACQUIRE);
    const uint64_t input = button > touch ? button : touch;
    const uint64_t now = mach_absolute_time();
    const uint64_t wakeMs = now > wake ? idleMs(now - wake) : 0;
    const uint64_t inputMs = now > input ? idleMs(now - input) : 0;
    const bool busy = !gScreenLock || !__atomic_load_n(&gBtn.running, __ATOMIC_ACQUIRE) ||
                      __atomic_load_n(&gInputBusy, __ATOMIC_ACQUIRE) ||
                      (input && inputMs < 2000) || __atomic_load_n(&gManualTransitions, __ATOMIC_ACQUIRE);
    return {__atomic_load_n(&gScreenEpoch, __ATOMIC_ACQUIRE),
            opd_idle::activityToken(input, enabled != 0, closed != 0),
            __atomic_load_n(&gModeToken, __ATOMIC_ACQUIRE), wakeMs / 1000,
            opd2515_buttons_is_screen_off() != 0, opd2515_dp_has_active_display() != 0,
            camera, opd2515_lpm_is_sleeping() != 0, busy,
            inputMs / 1000};
}

int rejectIdle(opd_idle::Reject why) {
    __atomic_store_n(&gLastReject, static_cast<uint32_t>(why), __ATOMIC_RELEASE);
    __atomic_fetch_add(&gRejected, 1u, __ATOMIC_RELAXED);
    // Use EBUSY because XNU's userland_sysctl() retries EAGAIN indefinitely without checking signals.
    return why == opd_idle::Reject::Invalid ? EINVAL : EBUSY;
}

opd_idle::Reject checkIdle(const opd_idle::Request &r, bool camera) {
    const auto h = idleHardware(camera);
    return opd_idle::validate(h, r, idleMs(mach_absolute_time()));
}

void idleWorker(void *, wait_result_t) {
    const bool camera = cameraActive();
    // Defer to a racing physical transition instead of waiting with a stale sample.
    if (!IOLockTryLock(gScreenLock)) {
        rejectIdle(opd_idle::Reject::Busy);
    } else {
        const auto why = checkIdle(gIdleRequest, camera);
        if (why == opd_idle::Reject::None) {
            const bool ok = applyScreenOffHardwareLocked(true, "idle", true);
            __atomic_fetch_add(ok ? &gApplied : &gFailed, 1u, __ATOMIC_RELAXED);
        } else {
            rejectIdle(why);
        }
        IOLockUnlock(gScreenLock);
    }
    __atomic_store_n(&gIdleBusy, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

// Platform sleep (Opd2515Sleep.cpp). sleep_begin and sleep_poll run on the boot core with interrupts masked while every other core is off:
// one observer read each, no lock, no print. Only a press that begins while asleep wakes; a key that cannot be read for 5 s does too.
volatile uint32_t gWakeByPower = 0;
bool gSleepSeenReleased = false;
uint32_t gSleepReadErrs = 0;

void handleButtonTransition(uint32_t prev, uint32_t now, bool &comboUsed) {
    recordInput();
    const uint32_t pressed  = now & ~prev;
    const uint32_t released = prev & ~now;
    const bool pwrHeld = (now & 1u) != 0u;

    if (pressed & (1u << 0)) {
        comboUsed = false;
        gBtn.pwrCount++;
    }
    if (pressed & (1u << 1)) {
        gBtn.volUpCount++;
        if (pwrHeld) {
            comboUsed = true;
            opd2515_dpu_step_backlight(+15);
            if (gBtn.logEdges) sm8845_usbcon_printf("\r\n[btn] COMBO Power+VolUp -> OLED brightness +15%%\r\n");
        } else {
            opd2515_hid_consumer_set(kHidVolUp);
            if (gBtn.logEdges) sm8845_usbcon_printf("\r\n[btn] VolUp DOWN (HID 0x00e9)\r\n");
        }
    }
    if (released & (1u << 1)) {
        opd2515_hid_consumer_set(0);
        if (gBtn.logEdges) sm8845_usbcon_printf("[btn] VolUp UP\r\n");
    }
    if (pressed & (1u << 2)) {
        gBtn.volDownCount++;
        if (pwrHeld) {
            comboUsed = true;
            opd2515_dpu_step_backlight(-15);
            if (gBtn.logEdges) sm8845_usbcon_printf("\r\n[btn] COMBO Power+VolDown -> OLED brightness -15%%\r\n");
        } else {
            opd2515_hid_consumer_set(kHidVolDown);
            if (gBtn.logEdges) sm8845_usbcon_printf("\r\n[btn] VolDown DOWN (HID 0x00ea)\r\n");
        }
    }
    if (released & (1u << 2)) {
        opd2515_hid_consumer_set(0);
        if (gBtn.logEdges) sm8845_usbcon_printf("[btn] VolDown UP\r\n");
    }
    if (released & (1u << 0)) {
        if (!comboUsed) {
            uint32_t pm = __atomic_load_n(&gBtn.pwrMode, __ATOMIC_ACQUIRE);
            if (pm == kPwrToggle) {
                bool wasOff = (__atomic_load_n(&gScreenOff, __ATOMIC_ACQUIRE) != 0);
                applyScreenOffState(!wasOff, "btn");
            } else if (pm == kPwrWake) {
                if (opd2515_buttons_is_screen_off()) applyScreenOffState(false, "btn");
                else opd2515_kbd_send_wake();
                if (gBtn.logEdges) sm8845_usbcon_printf("\r\n[btn] Power tap -> full display wake (PM+F19+nudge+BL)\r\n");
            } else if (pm == kPwrLock) {
                opd2515_hid_key_tap(0x09u, 0x14u); // Ctrl+Cmd+Q
                if (gBtn.logEdges) sm8845_usbcon_printf("\r\n[btn] Power tap -> Lock Screen (Ctrl+Cmd+Q)\r\n");
            } else if (pm == kPwrHid) {
                opd2515_hid_consumer_set(kHidPower);
                IOSleep(25);
                opd2515_hid_consumer_set(0);
                if (gBtn.logEdges) sm8845_usbcon_printf("\r\n[btn] Power tap -> HID Power (0x0030)\r\n");
            } else if (pm == kPwrBl) {
                static int32_t stepDir = 25;
                if (opd2515_buttons_is_screen_off()) applyScreenOffState(false, "btn");
                opd2515_dpu_step_backlight(stepDir);
                stepDir = (stepDir > 0) ? -25 : 25;
                if (gBtn.logEdges) sm8845_usbcon_printf("\r\n[btn] Power tap -> toggle OLED brightness\r\n");
            }
        }
    }
}

// The charger was plugged in with the screen off: the screen shows it for some seconds, unless somebody uses the tablet by then.
constexpr uint32_t kShowPlugMs = 8000u;
volatile uint64_t gShowPlugAt = 0ULL;
void showPlugEnd(void) {
    const uint64_t at = __atomic_load_n(&gShowPlugAt, __ATOMIC_ACQUIRE);
    if (at == 0ULL) return;
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - at, &ns);
    const bool used = __atomic_load_n(&opd2515_ui_touch_abs, __ATOMIC_ACQUIRE) > at;
    if (!used && ns < kShowPlugMs * NSEC_PER_MSEC) return;
    __atomic_store_n(&gShowPlugAt, 0ULL, __ATOMIC_RELEASE);
    if (!used) applyScreenOffState(true, "charger shown");
}
// A key's interrupt (Opd2515PmicIrq.cpp) wakes the thread below, which then reads the keys until they are all up again.
volatile uint32_t gKeySeq = 0, gKeyDone = 0;   // interrupts seen; the last one whose keys were read until all were up
constexpr uint32_t kKeyFallbackMs = 1000u;   // looks this often anyway, should an interrupt ever get lost
void keyDown(void) {
    __atomic_add_fetch(&gKeySeq, 1u, __ATOMIC_ACQ_REL);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gKeySeq)));
}
void waitForKey(uint32_t seen) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(kKeyFallbackMs, NSEC_PER_MSEC, &deadline);
    (void)assert_wait_deadline(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gKeySeq)), THREAD_UNINT, deadline);
    if (__atomic_load_n(&gKeySeq, __ATOMIC_ACQUIRE) != seen) (void)clear_wait(current_thread(), THREAD_AWAKENED);
    (void)thread_block(THREAD_CONTINUE_NULL);
}

void buttonPollThread(void *, wait_result_t) {
    discoverButtonsReadOnly();
    uint32_t stableMask = 0, candMask = 0, candCnt = 0;
    bool comboUsed = false;
    sm8845_usbcon_printf("\r\n[btn] 40Hz SPMI v8 observer poll STARTED (PON=APID%d VOLDOWN=APID%d)\r\n",
                         gBtn.ponApid, gBtn.volDownApid);
    while (!__atomic_load_n(&gBtn.stopReq, __ATOMIC_ACQUIRE)) {
        uint8_t pon = 0, gpio = 0xff;
        int rcP = 0, rcG = 0;
        const uint32_t keySeq = __atomic_load_n(&gKeySeq, __ATOMIC_ACQUIRE);
        uint32_t raw = readLiveMask(pon, gpio, rcP, rcG);
        if (__atomic_exchange_n(&gWakeByPower, 0u, __ATOMIC_ACQ_REL) != 0u) {
            // The press that ended a system sleep turns the screen on; its release must not turn it off again.
            candMask = stableMask = raw;
            candCnt = 2u;
            comboUsed = true;
            gBtn.pressMask = stableMask;
            applyScreenOffState(false, "wake");
        }
        showPlugEnd();
        gBtn.polls++;
        gBtn.lastPonSts = pon;
        gBtn.lastGpioSts = gpio;
        if (rcP != 0 || rcG != 0) {
            gBtn.readErrs++;
            if (gBtn.readErrs >= 20u && gBtn.polls <= 25u) {
                sm8845_usbcon_printf("\r\n[btn] observer read errors (%d/%d), stopping poll safely\r\n", rcP, rcG);
                break;
            }
        }
        __atomic_store_n(&gInputBusy, (raw || stableMask || rcP || rcG) ? 1u : 0u, __ATOMIC_RELEASE);
        if (raw != candMask) recordInput();
        if (raw == candMask) {
            if (candCnt < 2u) candCnt++;
        } else {
            candMask = raw;
            candCnt = 1u;
        }
        if (candCnt >= 2u && candMask != stableMask) {
            uint32_t prev = stableMask;
            stableMask = candMask;
            __atomic_store_n(&gShowPlugAt, 0ULL, __ATOMIC_RELEASE);   // somebody is there
            gBtn.pressMask = stableMask;
            handleButtonTransition(prev, stableMask, comboUsed);
        }
        const bool lpmSleep = (opd2515_lpm_is_sleeping() != 0);
        const bool screenOff = (__atomic_load_n(&gScreenOff, __ATOMIC_ACQUIRE) != 0u);
        uint32_t pollMs = 25u;
        if (candMask != stableMask) {
            pollMs = 15u; // Fast debounce confirmation once any edge is seen
        } else if (lpmSleep) {
            pollMs = 150u; // B5 LPM sleep benchmark backoff
        } else if (screenOff) {
            // Responsive enough to catch short ~50-120ms power taps while screen is off
            const uint32_t darkMs = opd2515_dark_idle_delay_ms(1u);
            pollMs = darkMs != 0u ? darkMs : 30u;
        }
        const bool allUp = raw == 0u && candMask == 0u && stableMask == 0u && rcP == 0 && rcG == 0;
        if (allUp) __atomic_store_n(&gKeyDone, keySeq, __ATOMIC_RELEASE);
        if (allUp && opd2515_pmic_keys_armed()) waitForKey(keySeq);
        else IOSleep(pollMs);
    }
    opd2515_hid_consumer_set(0);
    __atomic_store_n(&gBtn.running, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gBtn.stopReq, 0u, __ATOMIC_RELEASE);
    sm8845_usbcon_printf("\r\n[btn] poll STOPPED\r\n");
    thread_terminate(current_thread());
}

enum BtnCmdMode : uint32_t {
    kCmdStatus = 1,
    kCmdProbe  = 2,
    kCmdWatch  = 3,
    kCmdScan   = 4,
    kCmdTapPwr = 5,
    kCmdRtcRo  = 6,
    kCmdIdleStatus = 7,
};

volatile uint32_t gCmdBusy = 0;
volatile uint32_t gCmdMode = 0;

void btnCmdWorker(void *, wait_result_t) {
    uint32_t mode = __atomic_load_n(&gCmdMode, __ATOMIC_ACQUIRE);
    discoverButtonsReadOnly();

    if (mode == kCmdIdleStatus) {
        static char status[768]; // serialized by gCmdBusy
        opd2515_idle_status(status, sizeof(status));
        sm8845_usbcon_printf("\r\n[btn] idle %s\r\n", status);
    } else if (mode == kCmdStatus) {
        static const char *const kPmNames[] = { "toggle", "wake", "lock", "power", "bl" };
        uint32_t pm = gBtn.pwrMode < 5u ? gBtn.pwrMode : 0u;
        sm8845_usbcon_printf(
            "\r\n[btn] SPMI ver=0x%08x feat=0x%08x maxApids=%u valid=%u | PON=APID%d(map=0x%08x own=0x%x) VOLDOWN=APID%d(map=0x%08x own=0x%x)\r\n"
            "[btn] poll=%u polls=%u errs=%u raw=(pon=0x%02x gpio=0x%02x) mask=0x%x cnt=(pwr=%u up=%u dn=%u) pwrMode=%s screenOff=%u swap=%u dynVol=%u rot=%u\r\n",
            gBtn.spmiVer, gBtn.spmiFeat, gBtn.maxApids, gBtn.validApids,
            gBtn.ponApid, gBtn.ponMap, gBtn.ponOwner,
            gBtn.volDownApid, gBtn.volDownMap, gBtn.volDownOwner,
            gBtn.running, gBtn.polls, gBtn.readErrs, gBtn.lastPonSts, gBtn.lastGpioSts, gBtn.pressMask,
            gBtn.pwrCount, gBtn.volUpCount, gBtn.volDownCount, kPmNames[pm],
            __atomic_load_n(&gScreenOff, __ATOMIC_ACQUIRE), gBtn.swapVol, gBtn.dynamicVol, gBtn.displayRot * 90u);
    } else if (mode == kCmdScan) {
        // Dump all SID 0 and SID 1 APIDs matching PON/GPIO ranges purely read-only
        volatile uint8_t *cmap = nullptr, *own = nullptr;
        IOMemoryMap *mMap = mapMmio(kSpmiMapPhys, 0x8000, &cmap, true);
        IOMemoryMap *mOwn = mapMmio(kSpmiOwnerPhys, 0x8000, &own, true);
        if (mMap && mOwn) {
            sm8845_usbcon_printf("\r\n[btn] === Full SPMI v8 SID0/SID1 PON & GPIO APID Scan (0..%u) ===\r\n", gBtn.maxApids);
            uint32_t shown = 0;
            for (uint32_t a = 0; a < gBtn.maxApids; ++a) {
                uint32_t m = mmioRd32(cmap, a * 4u);
                if (m == 0u || m == 0xffffffffu) continue;
                uint32_t ppid = m & 0xfffu;
                uint32_t sid = (ppid >> 8) & 0xfu;
                uint32_t pid = ppid & 0xffu;
                if ((sid == 0u && (pid <= 0x20u || (pid >= 0xb8u && pid <= 0xc0u))) ||
                    (sid == 1u && (pid >= 0x88u && pid <= 0x95u))) {
                    uint32_t o = mmioRd32(own, a * 4u);
                    sm8845_usbcon_printf("[btn]   APID=%-4u PPID=0x%03x (sid=%u pid=0x%02x) map=0x%08x own=0x%x\r\n",
                                         a, ppid, sid, pid, m, o);
                    if (++shown >= 32u) break;
                }
            }
            sm8845_usbcon_printf("[btn] scan done (shown=%u)\r\n", shown);
        }
        OSSafeReleaseNULL(mMap); OSSafeReleaseNULL(mOwn);
    } else if (mode == kCmdProbe) {
        sm8845_usbcon_printf("\r\n[btn] === SPMI v8 Observer Single-Shot Probe ===\r\n");
        auto probeOne = [](const char *tag, int32_t apid) {
            if (apid < 0) {
                sm8845_usbcon_printf("[btn]   %-7s: APID not found\r\n", tag);
                return;
            }
            uint8_t ty = 0, sub = 0, rt = 0;
            uint32_t st0 = 0, st1 = 0, st2 = 0;
            int r0 = spmiObsRead8(apid, kRegType, ty, &st0);
            int r1 = spmiObsRead8(apid, kRegSubtype, sub, &st1);
            int r2 = spmiObsRead8(apid, kRegIntRtSts, rt, &st2);
            sm8845_usbcon_printf("[btn]   %-7s APID=%d: TYPE=0x%02x(rc=%d st=0x%x) SUB=0x%02x(rc=%d) RT_STS=0x%02x(rc=%d st=0x%x)\r\n",
                                 tag, apid, ty, r0, st0, sub, r1, rt, r2, st2);
        };
        probeOne("PON", gBtn.ponApid);
        probeOne("VOLDOWN", gBtn.volDownApid);
    } else if (mode == kCmdWatch) {
        sm8845_usbcon_printf("\r\n[btn] Watching Power/Vol+/Vol- for 8s (press physical keys now!)...\r\n");
        uint32_t prev = 0xffffffffu;
        for (uint32_t i = 0; i < 160u; ++i) {
            uint8_t pon = 0, gpio = 0xff;
            int rP = 0, rG = 0;
            uint32_t m = readLiveMask(pon, gpio, rP, rG);
            if (m != prev || i == 0u) {
                sm8845_usbcon_printf("[btn]   t=%4ums pon=0x%02x(rc=%d) gpio=0x%02x(rc=%d) -> PWR=%u VOL+=%u VOL-=%u\r\n",
                                     i * 50u, pon, rP, gpio, rG, m & 1u, (m >> 1) & 1u, (m >> 2) & 1u);
                prev = m;
            }
            IOSleep(50);
        }
        sm8845_usbcon_printf("[btn] Watch finished.\r\n");
    } else if (mode == kCmdTapPwr) {
        bool combo = false;
        handleButtonTransition(0u, 1u, combo);
        IOSleep(40);
        handleButtonTransition(1u, 0u, combo);
    } else if (mode == kCmdRtcRo) {
        // Pure read-only SPMI v8 probe of pmk8550@0/rtc@6100 (PPID 0x061) & sdam@7100 (PPID 0x071)
        volatile uint8_t *cmap = nullptr, *own = nullptr;
        IOMemoryMap *mMap = mapMmio(kSpmiMapPhys, 0x8000, &cmap, true);
        IOMemoryMap *mOwn = mapMmio(kSpmiOwnerPhys, 0x8000, &own, true);
        int32_t rtcApid = -1, sdamApid = -1;
        uint32_t rtcOwn = 0, sdamOwn = 0;
        if (mMap && mOwn) {
            for (uint32_t a = 0; a < gBtn.maxApids; ++a) {
                uint32_t m = mmioRd32(cmap, a * 4u);
                if (m == 0u || m == 0xffffffffu) continue;
                uint32_t ppid = m & 0xfffu;
                uint32_t o = mmioRd32(own, a * 4u);
                uint32_t ee = o & 7u;
                if (ppid == 0x061u && (rtcApid < 0 || ee == 0u)) { rtcApid = static_cast<int32_t>(a); rtcOwn = o; }
                if (ppid == 0x071u && (sdamApid < 0 || ee == 0u)) { sdamApid = static_cast<int32_t>(a); sdamOwn = o; }
            }
        }
        OSSafeReleaseNULL(mMap); OSSafeReleaseNULL(mOwn);
        uint8_t ctrl = 0, r0[4] = {}, r1[4] = {}, s0[4] = {};
        int rcCtrl = -9, rcR0 = -9, rcR1 = -9, rcS = -9;
        if (rtcApid >= 0) {
            rcCtrl = spmiObsRead8(rtcApid, 0x46u, ctrl);
            rcR0 = 0;
            for (unsigned i = 0; i < 4u; ++i) rcR0 |= spmiObsRead8(rtcApid, static_cast<uint8_t>(0x48u + i), r0[i]);
            IOSleep(1100);
            rcR1 = 0;
            for (unsigned i = 0; i < 4u; ++i) rcR1 |= spmiObsRead8(rtcApid, static_cast<uint8_t>(0x48u + i), r1[i]);
        }
        if (sdamApid >= 0) {
            rcS = 0;
            for (unsigned i = 0; i < 4u; ++i) rcS |= spmiObsRead8(sdamApid, static_cast<uint8_t>(0xbcu + i), s0[i]);
        }
        uint32_t sec0 = static_cast<uint32_t>(r0[0]) | (static_cast<uint32_t>(r0[1]) << 8) |
                        (static_cast<uint32_t>(r0[2]) << 16) | (static_cast<uint32_t>(r0[3]) << 24);
        uint32_t sec1 = static_cast<uint32_t>(r1[0]) | (static_cast<uint32_t>(r1[1]) << 8) |
                        (static_cast<uint32_t>(r1[2]) << 16) | (static_cast<uint32_t>(r1[3]) << 24);
        uint32_t cell = static_cast<uint32_t>(s0[0]) | (static_cast<uint32_t>(s0[1]) << 8) |
                        (static_cast<uint32_t>(s0[2]) << 16) | (static_cast<uint32_t>(s0[3]) << 24);
        sm8845_usbcon_printf(
            "\r\n[rtc-ro] rtc(0x061): apid=%d own=0x%x ctrl=0x%02x(rc=%d) sec0=%u(rc=%d) sec1=%u(rc=%d) dt=%d | sdam(0x071): apid=%d own=0x%x cell@bc=0x%08x(rc=%d)\r\n",
            rtcApid, rtcOwn, ctrl, rcCtrl, sec0, rcR0, sec1, rcR1, (int)(sec1 - sec0), sdamApid, sdamOwn, cell, rcS);
    }

    __atomic_store_n(&gCmdBusy, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

void launchCmd(uint32_t mode) {
    if (__atomic_exchange_n(&gCmdBusy, 1u, __ATOMIC_ACQ_REL) != 0) {
        sm8845_usbcon_printf("\r\n[btn] cmd worker busy\r\n");
        return;
    }
    __atomic_store_n(&gCmdMode, mode, __ATOMIC_RELEASE);
    thread_t th = nullptr;
    if (kernel_thread_start(btnCmdWorker, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&gCmdBusy, 0u, __ATOMIC_RELEASE);
    }
}

void startPolling() {
    if (__atomic_exchange_n(&gBtn.running, 1u, __ATOMIC_ACQ_REL) != 0) {
        sm8845_usbcon_printf("\r\n[btn] already running\r\n");
        return;
    }
    __atomic_store_n(&gBtn.stopReq, 0u, __ATOMIC_RELEASE);
    thread_t th = nullptr;
    if (kernel_thread_start(buttonPollThread, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&gBtn.running, 0u, __ATOMIC_RELEASE);
    }
}

int opd2515BtnUsbconCmd(const char *line) {
    if (strncmp(line, "btn", 3) != 0 || (line[3] != '\0' && line[3] != ' ')) return 0;
    const char *arg = line + 3;
    while (*arg == ' ') ++arg;

    if (*arg == '\0' || strcmp(arg, "status") == 0) { launchCmd(kCmdStatus); return 1; }
    if (strncmp(arg, "idle ", 5) == 0) {
        if (strcmp(arg + 5, "off") == 0) opd2515_idle_set_mode(0);
        else if (strcmp(arg + 5, "observe") == 0) opd2515_idle_set_mode(1);
        else if (strcmp(arg + 5, "on") == 0) opd2515_idle_set_mode(2);
        else if (strcmp(arg + 5, "status") != 0) {
            sm8845_usbcon_printf("\r\n[btn] usage: btn idle off|observe|on|status\r\n");
            return 1;
        }
        launchCmd(kCmdIdleStatus);
        return 1;
    }
    if (strcmp(arg, "help") == 0) {
        sm8845_usbcon_printf(
            "\r\n[btn] SPMI v8.0 physical button commands (Power / Vol+ / Vol-):\r\n"
            "  btn idle off|observe|on|status - idle display policy (default off)\r\n"
            "  btn status       - show discovered APIDs & press counters (0 writes)\r\n"
            "  btn scan         - list SID0/SID1 PON & GPIO APIDs in chnl_map (0 writes)\r\n"
            "  btn probe        - read TYPE/SUBTYPE/RT_STS via SPMI v8 Observer\r\n"
            "  btn watch        - live-print physical key presses for 8 seconds\r\n"
            "  btn start | stop - start/stop 40Hz native HID Volume/Power/Brightness polling\r\n"
            "  btn pwr <toggle|wake|lock|power|bl> - set Power short-press action (default: toggle)\r\n"
            "  btn tap          - simulate a physical Power short-press\r\n"
            "  btn swap <0|1>   - swap VolUp/VolDown mapping\r\n");
        return 1;
    }
    if (strcmp(arg, "scan") == 0)  { launchCmd(kCmdScan);  return 1; }
    if (strcmp(arg, "probe") == 0) { launchCmd(kCmdProbe); return 1; }
    if (strcmp(arg, "watch") == 0) { launchCmd(kCmdWatch); return 1; }
    if (strcmp(arg, "tap") == 0)   { launchCmd(kCmdTapPwr); return 1; }
    if (strcmp(arg, "rtc_ro") == 0){ launchCmd(kCmdRtcRo);  return 1; }
    if (strcmp(arg, "start") == 0) { startPolling();       return 1; }
    if (strcmp(arg, "stop") == 0)  {
        __atomic_store_n(&gBtn.stopReq, 1u, __ATOMIC_RELEASE);
        sm8845_usbcon_printf("\r\n[btn] stop requested\r\n");
        return 1;
    }
    if (strcmp(arg, "swap 1") == 0) { gBtn.swapVol = 1u; sm8845_usbcon_printf("\r\n[btn] swap=1\r\n"); return 1; }
    if (strcmp(arg, "swap 0") == 0) { gBtn.swapVol = 0u; sm8845_usbcon_printf("\r\n[btn] swap=0\r\n"); return 1; }
    if (strcmp(arg, "dynvol 1") == 0) {
        gBtn.dynamicVol = 1u;
        gBtn.swapVol = (gBtn.displayRot == 2u || gBtn.displayRot == 3u) ? 1u : 0u;
        sm8845_usbcon_printf("\r\n[btn] dynVol=1 rot=%u swap=%u\r\n", gBtn.displayRot * 90u, gBtn.swapVol);
        return 1;
    }
    if (strcmp(arg, "dynvol 0") == 0) {
        gBtn.dynamicVol = 0u;
        gBtn.swapVol = 0u;
        sm8845_usbcon_printf("\r\n[btn] dynVol=0 swap=0\r\n");
        return 1;
    }
    if (strncmp(arg, "pwr ", 4) == 0) {
        const char *m = arg + 4;
        while (*m == ' ') ++m;
        if (strcmp(m, "toggle") == 0)     gBtn.pwrMode = kPwrToggle;
        else if (strcmp(m, "wake") == 0)  gBtn.pwrMode = kPwrWake;
        else if (strcmp(m, "lock") == 0)  gBtn.pwrMode = kPwrLock;
        else if (strcmp(m, "power") == 0) gBtn.pwrMode = kPwrHid;
        else if (strcmp(m, "bl") == 0)    gBtn.pwrMode = kPwrBl;
        else { sm8845_usbcon_printf("\r\n[btn] usage: btn pwr <toggle|wake|lock|power|bl>\r\n"); return 1; }
        sm8845_usbcon_printf("\r\n[btn] pwrMode=%s\r\n", m);
        return 1;
    }
    sm8845_usbcon_printf("\r\n[btn] unknown subcommand; try 'btn help'\r\n");
    return 1;
}

void btnAutoInitThread(void *, wait_result_t) {
    IOSleep(500);
    discoverButtonsReadOnly();
    IOLog("OPD2515-BTN: SPMI v8.0 RO scan: ver=0x%08x maxApids=%u valid=%u PON=APID%d VOLDOWN=APID%d\n",
          gBtn.spmiVer, gBtn.maxApids, gBtn.validApids, gBtn.ponApid, gBtn.volDownApid);
    unsigned autoStart = 0;
    if (gBtn.ponApid >= 0) opd2515_pmic_irq_init(gBtn.volDownApid >= 0 ? gBtn.volDownMap : 0u, keyDown);
    if (PE_parse_boot_argn("buttons", &autoStart, sizeof(autoStart)) && autoStart != 0 &&
        (gBtn.ponApid >= 0 || gBtn.volDownApid >= 0)) {
        startPolling();
    }
    thread_terminate(current_thread());
}

}  // namespace

extern "C" void opd2515_buttons_set_screen_off(int off, const char *reason) {
    applyScreenOffState(off != 0, reason);
}

extern "C" void opd2515_buttons_sleep_begin(void) {
    gSleepSeenReleased = false;
    gSleepReadErrs = 0;
}

// The last core asks before it waits: a key whose interrupt came, but whose thread did not get to run any more.
extern "C" int opd2515_buttons_sleep_pending(void) {
    return opd2515_pmic_keys_armed() && __atomic_load_n(&gKeySeq, __ATOMIC_ACQUIRE) != __atomic_load_n(&gKeyDone, __ATOMIC_ACQUIRE) ? 1 : 0;
}

extern "C" int opd2515_buttons_sleep_poll(void) {
    if (gBtn.ponApid < 0 || !gBtn.obsVa) return 0;
    uint8_t sts = 0;
    if (spmiObsRead8(gBtn.ponApid, kRegIntRtSts, sts) != 0) return ++gSleepReadErrs >= 50u ? 2 : 0;
    gSleepReadErrs = 0;
    if ((sts & kBitPower) == 0u) { gSleepSeenReleased = true; return 0; }
    return gSleepSeenReleased ? 1 : 0;
}

extern "C" void opd2515_buttons_wake_by_power(void) {
    __atomic_store_n(&gWakeByPower, 1u, __ATOMIC_RELEASE);
    keyDown();
}

extern "C" void opd2515_buttons_show_plug(void) {
    if (__atomic_load_n(&gScreenOff, __ATOMIC_ACQUIRE) == 0u) return;
    __atomic_store_n(&gShowPlugAt, mach_absolute_time(), __ATOMIC_RELEASE);
    opd2515_buttons_wake_by_power();
}

// Bit 0: the screen is off; above it a count of the changes. Waits while that is still what the caller saw last, up to timeoutMs (0 = no limit).
extern "C" int opd2515_buttons_screen_wait(uint32_t seen, uint32_t timeoutMs, uint32_t *now) {
    if (!gScreenEventLock) return ENXIO;
    int err = 0;
    AbsoluteTime deadline = 0;
    if (timeoutMs != 0u) clock_interval_to_deadline(timeoutMs, NSEC_PER_MSEC, &deadline);
    IOLockLock(gScreenEventLock);
    while (((gScreenSeq & 0x7fffffffu) << 1 | (gScreenOff ? 1u : 0u)) == seen) {
        void *event = const_cast<uint32_t *>(&gScreenSeq);
        const int rc = timeoutMs != 0u ? IOLockSleepDeadline(gScreenEventLock, event, deadline, THREAD_ABORTSAFE) : IOLockSleep(gScreenEventLock, event, THREAD_ABORTSAFE);
        if (rc == THREAD_TIMED_OUT) break;
        if (rc != THREAD_AWAKENED) { err = EINTR; break; }
    }
    *now = (gScreenSeq & 0x7fffffffu) << 1 | (gScreenOff ? 1u : 0u);
    IOLockUnlock(gScreenEventLock);
    return err;
}

extern "C" int opd2515_buttons_is_screen_off(void) {
    return __atomic_load_n(&gScreenOff, __ATOMIC_ACQUIRE) ? 1 : 0;
}

// Delay aggressive 2 fps lock-screen pacing & 1.2 GHz CPU ceiling for 3 s after
// power-button screen-off so SACSwitchToLoginWindow() + OPDUnlockPlugin finish
// rendering the lock UI into the framebuffer while the OLED is dark (prevents
// flashing the pre-lock desktop on quick wake). Active `pm sleep` paces immediately.
extern "C" int opd2515_buttons_is_sleep_paced(void) {
    if (__atomic_load_n(&gScreenOff, __ATOMIC_ACQUIRE) == 0u) return 0;
    if (opd2515_lpm_is_sleeping() != 0) return 1;
    const uint64_t since = __atomic_load_n(&gScreenOffSinceAbs, __ATOMIC_ACQUIRE);
    const uint64_t now = mach_absolute_time();
    if (since == 0ULL || now <= since) return 0;
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(now - since, &ns);
    return (ns >= 3000ULL * NSEC_PER_MSEC) ? 1 : 0;
}

extern "C" void opd2515_buttons_set_display_rotation(uint32_t rot, int dynamicVol) {
    uint32_t r = rot & 3u;
    __atomic_store_n(&gBtn.displayRot, r, __ATOMIC_RELEASE);
    if (dynamicVol >= 0) {
        __atomic_store_n(&gBtn.dynamicVol, dynamicVol ? 1u : 0u, __ATOMIC_RELEASE);
    }
    uint32_t dyn = __atomic_load_n(&gBtn.dynamicVol, __ATOMIC_ACQUIRE);
    // R0/R2.3 hardware-proven OPD2515 volume key geometry:
    //   0°   (Vol+ up, Vol- down)     -> swap=0
    //   90°  (Vol+ right, Vol- left)  -> swap=0
    //   180° (Vol+ down, Vol- up)     -> swap=1
    //   270° (Vol+ left, Vol- right)  -> swap=1
    uint32_t sw = (dyn && (r == 2u || r == 3u)) ? 1u : 0u;
    __atomic_store_n(&gBtn.swapVol, sw, __ATOMIC_RELEASE);
}

extern "C" void opd2515_buttons_init(void) {
    if (!gScreenLock) gScreenLock = IOLockAlloc();
    if (!gScreenEventLock) gScreenEventLock = IOLockAlloc();
    __atomic_store_n(&gLastWakeAbs, mach_absolute_time(), __ATOMIC_RELEASE);
    sm8845_usbcon_register_cmd(opd2515BtnUsbconCmd);
    opd2515_cmd_note(opd2515BtnUsbconCmd);
    thread_t th = nullptr;
    if (kernel_thread_start(btnAutoInitThread, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}

extern "C" uint32_t opd2515_idle_mode(void) {
    return __atomic_load_n(&gModeToken, __ATOMIC_ACQUIRE) & 3u;
}

extern "C" void opd2515_idle_set_mode(uint32_t mode) {
    if (mode > 2) return;
    uint64_t prev = __atomic_load_n(&gModeToken, __ATOMIC_ACQUIRE);
    while ((prev & 3u) != mode) {
        const uint64_t next = opd_idle::nextModeToken(prev, mode);
        if (__atomic_compare_exchange_n(&gModeToken, &prev, next, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) break;
    }
}

extern "C" int opd2515_idle_enqueue(const opd_idle::Request *request) {
    using opd_idle::Reject;
    if (__atomic_exchange_n(&gIdleBusy, 1u, __ATOMIC_ACQ_REL)) return rejectIdle(Reject::Busy);
    Reject why = checkIdle(*request, cameraActive());
    if (why == Reject::None && request->seq <= gIdleRequest.seq) why = Reject::Replay;
    if (why == Reject::None) {
        gIdleRequest = *request;
        thread_t th = nullptr;
        if (kernel_thread_start(idleWorker, nullptr, &th) == KERN_SUCCESS) {
            __atomic_fetch_add(&gEnqueued, 1u, __ATOMIC_RELAXED);
            thread_deallocate(th);
            return 0;
        }
        why = Reject::Worker;
    }
    __atomic_store_n(&gIdleBusy, 0u, __ATOMIC_RELEASE);
    return rejectIdle(why);
}

extern "C" void opd2515_idle_status(char *buf, uint32_t size) {
    static const char *const reasons[] = {"none", "invalid", "disabled", "off", "epoch",
        "expired", "input", "dp", "camera", "lpm", "replay", "busy", "worker"};
    const auto h = idleHardware(cameraActive());
    const int n = snprintf(buf, size,
        "enable=%u screenOff=%u epoch=%llu lastWakeAge=%llu dpActive=%u camActive=%u "
        "lpm=%u inputBusy=%u activity=%llu modeToken=%llu inputAge=%llu ",
        h.mode(), h.screenOff, h.epoch, h.wakeAge, h.dp, h.camera, h.lpm, h.inputBusy,
        h.activity, h.modeToken, h.inputAge);
    if (n < 0 || static_cast<uint32_t>(n) >= size) return;
    const uint32_t offset = static_cast<uint32_t>(n);
    OpdPanelResult p{};
    opd2515_dpu_panel_result(&p);
    const bool dcsOk = p.valid && p.dcsMask == 7u;
    const bool ulpsOk = p.valid && p.sleepIn && h.screenOff && h.epoch == p.epoch &&
                        opd_idle::panelSleepComplete(p.dcsMask, p.enterMask, p.activeMask);
    const uint32_t last = __atomic_load_n(&gLastReject, __ATOMIC_ACQUIRE);
    const char *reason = last < sizeof(reasons) / sizeof(reasons[0]) ? reasons[last] : "unknown";
    snprintf(buf + offset, size - offset,
        "dcsOk=%u dcsMask=0x%x sleepIn=%u ulpsMask=0x%x enterMask=0x%x ulpsOk=%u "
        "ulpsEnters=%u ulpsExits=%u lastFailure=%s panelEpoch=%llu "
        "idleEnqueued=%u idleApplied=%u idleFailed=%u idleRejected=%u lastReject=%s",
        dcsOk, p.dcsMask, p.sleepIn, p.activeMask, p.enterMask, ulpsOk,
        p.enterCount, p.exitCount, p.lastFailure, p.epoch, __atomic_load_n(&gEnqueued, __ATOMIC_RELAXED),
        __atomic_load_n(&gApplied, __ATOMIC_RELAXED), __atomic_load_n(&gFailed, __ATOMIC_RELAXED),
        __atomic_load_n(&gRejected, __ATOMIC_RELAXED), reason);
}
