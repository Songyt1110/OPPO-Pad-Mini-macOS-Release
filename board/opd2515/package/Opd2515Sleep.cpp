// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): macOS platform sleep (boot-arg platform-sleep=1).
//
// XNU's own sleep path ends in ArmCpu's platform sleep (drivers/ArmCpu, patches/xnu/0046): the secondary cores go off through PSCI, the
// boot core waits with interrupts masked. This file gives it the board's side:
//   - every 100 ms the power key is read (Opd2515Buttons.cpp); a press that began while asleep wakes the system;
//   - kern.opd2515.sleep_wake_after=<s> (or boot-arg platform-sleep-wake-after) wakes it after a fixed time, for unattended tests;
//   - how deep the boot core waits (kern.opd2515.sleep_depth, boot-arg opd-sleep-depth): 0 WFI, 1 C4, 2 CL5, 3 SS3 through PSCI
//     CPU_SUSPEND in OS-initiated mode, the states and numbers of the live device tree; all of them keep the core's context;
//   - with depth 3 the RPMh sleep and wake votes of the console command `slp vote` go out with SS3 (Opd2515Rproc.cpp);
//   - a guard for tests (kern.opd2515.sleep_guard): a watchdog of 30 s, pinged every 10 s by the sleeping boot core and turned off once
//     the system is up again, so a sleep that hangs ends in a restart. 1 = the hypervisor's (Gunyah), 2 = the SoC's own;
//   - `slp` shows what the AOP counted: SoC low power modes, the subsystems' own sleep, and which processor keeps the SoC up;
//   - a sleep/wake interest turns the panel off before the sleep and, after a wake by the key, on again; it makes the wake a full one.
// Modelled on UniXNU-sheng's ShengSleep.cpp (BSD-2-Clause-Patent).
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <string.h>
#include <pexpert/pexpert.h>
#include "Opd2515Sleep.h"
#include "Opd2515SleepPlan.h"
#include "Opd2515PmicIrq.h"
#include "Opd2515UfsPark.h"
#include "Opd2515ChargeGuard.h"
extern "C" int sm8845_ufs_reset_now(void);
extern "C" void sm8845_ufs_link_lost(void);
extern "C" void opd2515_dpu_set_panel_sleep(int sleep);
extern "C" int sm8845_ufs_gone(void);   // the storage was given up; nothing but a restart brings it back
// slp trim: supplies that are given back for a deep sleep, one bit per step, off until each is measured and shown to come back. Android's board holds
// none of them asleep: 1 = Bluetooth's, 2 = the microphone's (BOB1, after a recording), 4 = Bluetooth rests before the votes are written.
extern "C" volatile uint32_t opd2515_sleep_trim;
volatile uint32_t opd2515_sleep_trim;
extern "C" void opd2515_cmd_note(int (*fn)(const char *line));   // Opd2515HwMon.cpp: also reachable through kern.opd2515.cmd

// drivers/ArmCpu/ArmCpuSleep.h's layout, declared here: the board does not build against the driver's headers.
struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
struct armcpu_sleep_stats {
    uint32_t phase, entries, spurious, last_intid, last_reason, cpu_off_failures;
    uint64_t asleep_ticks;
    uint32_t masked, ticks, unarmed;
};
static_assert(sizeof(armcpu_sleep_board) == 56, "armcpu_sleep_board differs from ArmCpuSleep.h");
static_assert(sizeof(armcpu_sleep_stats) == 48, "armcpu_sleep_stats differs from ArmCpuSleep.h");

extern "C" {
int armcpu_sleep_register(const struct armcpu_sleep_board *);
int armcpu_sleep_register_poll(int (*poll)(void), uint32_t ms);
int armcpu_sleep_register_wait(int (*wait)(void));
uint32_t armcpu_sleep_wake_after(int set, uint32_t seconds);
extern volatile struct armcpu_sleep_stats armcpu_sleep_stats;
extern volatile uint32_t armcpu_sleep_polls;
extern volatile int32_t armcpu_sleep_last_cpu_off_rc;

void opd2515_buttons_show_plug(void);
void opd2515_battery_look_for_plug(void);
int  opd2515_battery_before_sleep(void);
void opd2515_battery_after_sleep(void);
int  opd2515_fastchg_sleep(int on);
void sm8845_usbcon_printf(const char *fmt, ...) __printflike(1, 2);
// Is the memory of patch 0071 really ours? Fills it with numbers, or looks whether they are still there. Never while the kernel owns it.
static void memTry(bool check) {
    uint32_t outside = 0u;
    (void)PE_parse_boot_argn("memory-outside", &outside, sizeof(outside));
    if (outside >= 2u) return;
    static constexpr struct { uint32_t base, size; } kRuns[] = {{0x8aa00000u, 0x0eb00000u}, {0xf3800000u, 0x09000000u}};
    constexpr uint32_t kStep = 0x100000u;
    uint32_t mib = 0u, bad = 0u, first = 0u;
    for (const auto &run : kRuns) {
        sm8845_usbcon_printf("[slp] memtry %s 0x%08x +0x%x\r\n", check ? "check" : "fill", run.base, run.size);
        for (uint32_t at = 0u; at < run.size; at += kStep, ++mib) {
            IODeviceMemory *mem = IODeviceMemory::withRange(run.base + at, kStep);
            IOMemoryMap *map = mem ? mem->map(static_cast<IOOptionBits>(kIOMapAnywhere) | kIOMapWriteCombineCache) : nullptr;
            if (map) {
                volatile uint64_t *va = reinterpret_cast<volatile uint64_t *>(map->getVirtualAddress());
                for (uint32_t i = 0u; i < kStep / 8u; ++i) {
                    const uint64_t v = (static_cast<uint64_t>(run.base + at + i * 8u) * 0x9e3779b97f4a7c15ULL) ^ 0x5a5a5a5aULL;
                    if (!check) {
                        va[i] = v;
                    } else if (va[i] != v) {
                        if (bad++ == 0u) first = run.base + at + i * 8u;
                    }
                }
                __asm__ volatile("dsb sy");
                map->release();
            }
            if (mem) mem->release();
            if ((mib & 7u) == 7u) IOSleep(1);
        }
    }
    sm8845_usbcon_printf("[slp] memtry %s: %u MiB, wrong words %u, first at 0x%08x\r\n", check ? "check" : "fill", mib, bad, first);
}

void sm8845_usbcon_register_cmd(int (*fn)(const char *line));
int  opd2515_qmp_send(const char *msg);
int  opd2515_qmp_send_asleep(const char *msg, uint32_t us);
void opd2515_wifi_net_sleep(int sleeping);
int opd2515_audio_sleep(int sleeping);
int opd2515_bt_sleep(int sleeping);
int opd2515_usb_console_sleep(int rest);
void opd2515_bt_get_hwmon(uint8_t *up, uint8_t *open, uint8_t *failed, uint8_t *ibsOn, uint32_t *ibsPct, uint32_t *cmds, uint32_t *evts, uint32_t *drops,
                          uint32_t *scoTx, uint32_t *scoRx);
int opd2515_dpu_power_save(void);
void opd2515_wall_apply(void);
int opd2515_dpu_power_back(void);
uint32_t opd2515_dpu_rest_state(void);        // bit 0 the panel sleeps, bit 1 the display is stored and off
int reboot_kernel(int howto, char *message);   // bsd/kern/kern_shutdown.c: files written, volumes unmounted, then the restart
int opd2515_dispcold_line(char *out, size_t cap);
int opd2515_gpu_sleep_vote(void);
int opd2515_gpu_park(int on, uint32_t ms);
void opd2515_gpu_park_line(char *out, uint32_t size);
void opd2515_gpu_park_slow(uint32_t on);
void opd2515_crash_plan(uint32_t out[3]);
int  opd2515_smem_peek(uint16_t remote, uint16_t item, uint32_t *words, uint32_t count);
int  opd2515_rpmh_sleep_vote_add(const char *name, uint32_t off, uint32_t sleep, uint32_t wake);
void opd2515_rpmh_sleep_votes_clear(void);
uint32_t opd2515_rpmh_sleep_vote_get(uint32_t i, uint32_t *addr, uint32_t *sleep, uint32_t *wake);
uint32_t opd2515_rpmh_sleep_vote_seen(uint32_t i);
uint32_t opd2515_rpmh_sleep_votes_wake_as_before(void);
uint32_t opd2515_rpmh_last_vote(uint32_t i, uint32_t *addr, uint32_t *val, uint32_t *boot);
int  opd2515_rpmh_sleep_votes_write(void);
void opd2515_rpmh_sleep_votes_drop(void);
void opd2515_clocks_stop(int ufs);
void opd2515_clocks_start(void);
void opd2515_rpmh_next_wake(uint64_t ticks);
uint64_t opd2515_rpmh_next_wake_get(void);
int  opd2515_rpmh_read(const char *name, uint32_t off, uint32_t *out);
void opd2515_buttons_set_screen_off(int off, const char *reason);
int  opd2515_buttons_is_screen_off(void);
void opd2515_buttons_sleep_begin(void);
int  opd2515_buttons_sleep_poll(void);
int  opd2515_buttons_sleep_pending(void);
void opd2515_buttons_wake_by_power(void);
}

namespace {

constexpr uint32_t kPollMs = 100u;       // the key is polled this often while its interrupt is not there,
constexpr uint32_t kPollLazyMs = 10000u; // and this often when it is: then only a key that is held down for long (together with the watchdog's ping)
constexpr uint32_t kReasonSource = 1u, kReasonTimer = 2u;   // enum armcpu_wake_reason
constexpr IOOptionBits kWakeEventSource = 0x1;              // kIOPMWakeEventSource (IOPMPrivate.h)

volatile int32_t  gStage;        // 1 waiting for ArmCpu, 2 ready, negative: the step that failed
volatile uint32_t gWillSleep;    // notifications seen
volatile uint32_t gPoweredOn;
volatile uint32_t gSleeping;     // between will-sleep and has-powered-on
volatile uint32_t gEntriesBefore;
volatile int32_t  gPollSays;     // what ended the wait: 1 key, 2 the key could not be read, 3 the clock alarm, kSaysAgain
constexpr int32_t kSaysAgain = 6;      // nobody: this sleep saves little, the system goes down once more
volatile uint32_t gDown;               // the parts are put to rest: from the system's message to its end
int gDispRc[2] = {1, 1};               // the display: stored before the last sleep, rebuilt after it
volatile uint32_t gWaking;             // comeUp() is at work
int gParkRc = 1;                       // the GPU's switch-off
volatile uint32_t gScreenWanted;       // the power key, the cover or a charger asked for the screen meanwhile
volatile uint32_t gCut;                // enum Cut of Opd2515SleepPlan.h: what is left of the plan when the cores go off
volatile uint32_t gCutRow;             // so many shallow sleeps one after the other: each lasts longer than the one before
volatile uint32_t gPollMs = kPollMs, gPollFixed;   // now, and set by hand (0 = automatic)
volatile uint32_t gAlarmS;       // wake by the PMIC's clock alarm after so many seconds (tests)
volatile int32_t  gAlarmRc = 1;
volatile uint32_t gLongestS = 7200u;   // no sleep is longer: the tablet looks after its battery level and its mail, then sleeps again (0 = no limit)
volatile uint32_t gLongestOurs, gLongestWas;   // the time was set here; what was planned before

// ---- How deep the boot core waits ----
constexpr uint32_t kStates[4] = {0u, 0x00000004u, 0x01000054u, 0x0200b354u};   // idle-states of the live device tree
constexpr uint32_t kDepthMax = 3u;
volatile uint32_t gDepth = kDepthMax;
volatile uint32_t gDeepWaits, gDeepRefused;
volatile int32_t  gDeepLastErr, gOsiRc = 1, gVotesRc;
bool gOsiOurs = false;
volatile uint32_t gCaps;         // last capability change: from << 16 | to << 8 | flags
volatile uint32_t gUfsGroups = kUfsParkAll & ~kUfsParkPhyAux, gUfsHold;   // what is stopped in the storage controller; hold = no restart when it is lost
volatile int32_t gUfsRc[2] = {1, 1};
volatile uint32_t gUfsLink;
volatile uint32_t gUsbRest = 1u;     // the serial console's USB device is stopped for the sleep
volatile int32_t gUsbRc[2];
volatile int32_t gBtRc;
volatile int32_t gGpuRc = 1;     // the GPU's vote for memory bandwidth: 0 given back, 1 was gone already
volatile int32_t gAudioRc;       // 0 = the audio chain rested before the last sleep

int32_t smcCall(uint32_t fn, uint64_t a1, uint64_t a2, uint64_t *r1, uint64_t *r2) {
    register uint64_t x0 __asm__("x0") = fn;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = a2;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :
                     : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "cc", "memory");
    if (r1) *r1 = x1;
    if (r2) *r2 = x2;
    return static_cast<int32_t>(x0);
}
int32_t psci(uint32_t fn, uint64_t a1) { return smcCall(fn, a1, 0, nullptr, nullptr); }

// ---- Guard: a watchdog around the sleep ----
constexpr uint32_t kVwdtControl = 0x86000005u, kVwdtStatus = 0x86000006u, kVwdtPing = 0x86000007u, kVwdtSetTime = 0x86000008u;   // Linux gh_virt_wdt.c
constexpr uint64_t kWdtPhys = 0x17600000ULL;                       // qcom,wdt@17600000, Linux qcom_soc_wdt.c
constexpr uint32_t kWdtRst = 0x04u, kWdtEn = 0x08u, kWdtSts = 0x0cu, kWdtBark = 0x10u, kWdtBite = 0x14u, kWdtHz = 32765u;
constexpr uint32_t kGuardMs = 30000u, kGuardPingS = 10u;
volatile uint32_t gGuard = 1u, gGuardArmed;
volatile uint32_t gHang;          // slp hang: 1 = the next sleep is never pinged, 2 = it also stands still at its first look at the key (tests of the guard)
volatile int32_t gGuardRc;
uint64_t gGuardAt[6][2];
volatile uint32_t gGuardSeen;
volatile uint8_t *gWdtVa;

void wdtWr(uint32_t off, uint32_t v) {
    __asm__ volatile("str %w0, [%1]\n\tdsb sy" : : "r"(v), "r"(gWdtVa + off) : "memory");
}
void guardPing(void) {
    if (gHang != 0u && gSleeping) return;
    if (gGuardArmed == 1u) (void)smcCall(kVwdtPing, 0, 0, nullptr, nullptr);
    else if (gGuardArmed == 2u) wdtWr(kWdtRst, 1u);
}
// ---- The same watchdog while the tablet is awake ----
// Patch 0076 arms it with the kernel's first instructions, a thread feeds it from here on: a tablet that stands still, at its start or later, restarts
// after a minute instead of waiting for somebody to hold the power key. Boot argument opd-dog=0, `slp dog 0`: off.
constexpr uint32_t kDogMs = 60000u, kDogFeedMs = 10000u;
volatile uint32_t gDog = 1u;       // 2 = nobody feeds it (test: the tablet restarts within a minute)
volatile int32_t gDogRc = 1;
IOSimpleLock *gDogLock;            // the sequences "off, time, on" of both
void dogArmLocked(void) {
    (void)smcCall(kVwdtControl, 2, 0, nullptr, nullptr);
    int32_t rc = gDog == 0u ? 0 : smcCall(kVwdtSetTime, kDogMs, kDogMs, nullptr, nullptr);
    if (rc == 0 && gDog != 0u) rc = smcCall(kVwdtControl, 3, 0, nullptr, nullptr);
    if (rc == 0 && gDog != 0u) (void)smcCall(kVwdtPing, 0, 0, nullptr, nullptr);
    gDogRc = rc;
}
void dogSet(uint32_t mode) {
    IOSimpleLockLock(gDogLock);
    gDog = mode;
    if (gGuardArmed != 1u) dogArmLocked();
    IOSimpleLockUnlock(gDogLock);
}
void dogThread(void *, wait_result_t) {
    for (;;) {
        // While a guard is armed only the sleep's own code feeds it: a wake that hangs must run into it although this thread lives.
        if (gDog == 1u && gGuardArmed == 0u) {
            uint64_t ctl = 0, since = 0;
            const int32_t fed = smcCall(kVwdtPing, 0, 0, nullptr, nullptr), told = smcCall(kVwdtStatus, 0, 0, &ctl, &since);
            if (gGuardArmed == 0u && (fed != 0 || (told == 0 && since > kDogFeedMs / 2u))) {   // or it would restart a healthy tablet every minute
                IOLog("opd2515 watchdog: cannot be fed (%d, %d, %llu ms), switched off\n", fed, told, since);
                dogSet(0u);
            }
        }
        IOSleep(kDogFeedMs);
    }
}
void guardArm(void) {
    IOSimpleLockLock(gDogLock);
    gGuardArmed = 0u;
    if (gGuard != 1u && gDog != 0u) (void)smcCall(kVwdtControl, 2, 0, nullptr, nullptr);   // no thread runs in the sleep, nobody would feed it
    if (gGuard == 1u) {
        (void)smcCall(kVwdtControl, 2, 0, nullptr, nullptr);   // off; refused when it is off already
        int32_t rc = smcCall(kVwdtSetTime, kGuardMs, kGuardMs, nullptr, nullptr);
        if (rc == 0) rc = smcCall(kVwdtControl, 3, 0, nullptr, nullptr);
        gGuardRc = rc;
        if (rc == 0) gGuardArmed = 1u;
    } else if (gGuard == 2u && gWdtVa) {
        const uint32_t ticks = kGuardMs / 1000u * kWdtHz;
        wdtWr(kWdtEn, 0u);
        wdtWr(kWdtBark, ticks);
        wdtWr(kWdtBite, ticks);
        gGuardRc = 0;
        gGuardArmed = 2u;
        guardPing();
        wdtWr(kWdtEn, 1u);
    }
    guardPing();
    IOSimpleLockUnlock(gDogLock);
}
void guardOff(void) {
    IOSimpleLockLock(gDogLock);
    if (gGuardArmed == 2u) wdtWr(kWdtEn, 0u);
    if (gDog != 0u || gGuardArmed == 1u) dogArmLocked();   // back to the longer time, or off
    gGuardArmed = 0u;
    IOSimpleLockUnlock(gDogLock);
}

// ---- What the AOP counted (rpmh-stats, read only) ----
constexpr uint64_t kStatsPhys = 0x0c3f0000ULL, kVxPhys = 0x0c320000ULL;
constexpr uint32_t kWindow = 0x400u;
volatile uint8_t *gStatsVa, *gVxVa;
struct SocMode { uint32_t count; uint64_t accum; };
SocMode gModeBefore[3], gModeAfter[3];

uint32_t rd32(volatile uint8_t *base, uint32_t off) {
    uint32_t v = 0;
    __asm__ volatile("ldr %w0, [%1]\n\tdsb ld" : "=r"(v) : "r"(base + off) : "memory");
    return v;
}
void readModes(SocMode out[3]) {   // 'aosd', 'cxsd', 'ddr ' at +0x48, 0x20 apart: name, count, entered, left, accumulated
    if (!gStatsVa) return;
    for (uint32_t i = 0; i < 3u; ++i) {
        const uint32_t at = 0x48u + 0x20u * i;
        out[i].count = rd32(gStatsVa, at + 4u);
        out[i].accum = static_cast<uint64_t>(rd32(gStatsVa, at + 0x18u)) | (static_cast<uint64_t>(rd32(gStatsVa, at + 0x1cu)) << 32);
    }
}
volatile uint8_t *mapWindow(uint64_t phys, IOOptionBits access = kIOMapReadOnly) {
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, kWindow);
    IOMemoryMap *map = mem ? mem->map(static_cast<IOOptionBits>(kIOMapAnywhere) | access | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    return map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()) : nullptr;   // kept for good
}

// ---- Do the other processors rest? ----
struct SubProcessor { const char *name; uint16_t host, item; };
constexpr SubProcessor kSubs[] = {{"wpss", 13, 605}, {"adsp", 2, 606}, {"soccp", 19, 607}, {"adsp-isl", 2, 613}, {"apss", 0xffff, 631}};
constexpr uint32_t kSubWpss = 1u, kSubAdsp = 2u;
uint32_t subsAwake(uint32_t which) {   // their own sleep statistics (struct sleep_stats: type, count, entered, left, accumulated)
    uint32_t awake = 0u;
    for (uint32_t i = 0; i < 3u; ++i) {
        uint32_t w[6] = {};
        if ((which & (1u << i)) == 0u || opd2515_smem_peek(kSubs[i].host, kSubs[i].item, w, 6u) <= 0) continue;
        const uint64_t in = w[2] | (static_cast<uint64_t>(w[3]) << 32), out = w[4] | (static_cast<uint64_t>(w[5]) << 32);
        if (in <= out) awake |= 1u << i;
    }
    return awake;
}
uint64_t nowTicks(void) {
    uint64_t t = 0;
    __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t));
    return t;
}
// The audio processor hung for good when the bus votes went away under it while it still worked. So they only go away when it rests.
constexpr uint32_t kRestTicks = 19200u * 1500u;
volatile uint32_t gRestMs, gRestAwake;
bool othersRest(void) {
    const uint64_t t0 = nowTicks();
    do { gRestAwake = subsAwake(kSubWpss | kSubAdsp); } while ((gRestAwake & kSubAdsp) != 0u && nowTicks() - t0 < kRestTicks);
    gRestMs = static_cast<uint32_t>((nowTicks() - t0) / 19200u);
    return (gRestAwake & kSubAdsp) == 0u;
}

// ---- Who wants what in the middle of the sleep (`slp sample`) ----
struct Sample { uint32_t poll, awake; int32_t rc[2]; uint32_t ddr[28], cx[12]; };
Sample gSamples[4];
volatile uint32_t gSampleOn, gSampleCount, gPollNo;
constexpr uint32_t kSampleAt[4] = {500u, 2000u, 5000u, 10000u};
uint32_t answerAt(void) {   // the AOP answers behind its table of memory modes
    for (uint32_t off = 0x40u; gStatsVa && off < 0x200u; off += 4u) {
        if (rd32(gStatsVa, off) != 0xa1157a75u) continue;
        const uint32_t modes = rd32(gStatsVa, off + 4u);
        return modes <= 20u ? off + 8u + modes * 16u : 0u;
    }
    return 0u;
}
__attribute__((noinline)) void takeSample(void) {
    Sample &s = gSamples[gSampleCount];
    const uint32_t at = answerAt();
    if (at == 0u) return;
    s.poll = gPollNo * gPollMs;
    s.awake = subsAwake(7u);
    s.rc[0] = opd2515_qmp_send_asleep("{class: ddr, res: drvs_ddr_votes}", 20000u);
    uint64_t t0 = nowTicks();
    while (nowTicks() - t0 < 19200u * 5u) {}
    for (uint32_t i = 0; i < 28u; ++i) s.ddr[i] = rd32(gStatsVa, at + 4u * i);
    s.rc[1] = opd2515_qmp_send_asleep("{class: misc_debug, res: cx_vote}", 20000u);
    t0 = nowTicks();
    while (nowTicks() - t0 < 19200u * 5u) {}
    for (uint32_t i = 0; i < 12u; ++i) s.cx[i] = rd32(gStatsVa, at + 4u * i);
    gSampleCount = gSampleCount + 1u;
}

// The battery's current while asleep, as the gauge measured it by itself. The first seconds still belong to the way down.
struct Drain { int64_t sum[3]; int32_t min[3], max[3], last[3]; uint32_t n, changes, uv; int32_t rc; };
Drain gDrain;
constexpr uint32_t kDrainFromMs = 6000u;
void drainSample(void) {
    if (gPollNo * gPollMs < kDrainFromMs) return;
    int32_t now[3] = {};
    gDrain.rc = opd2515_pmic_battery(now, &gDrain.uv);
    if (gDrain.rc != 0) return;
    if (gDrain.n == 0u || now[0] != gDrain.last[0] || now[1] != gDrain.last[1] || now[2] != gDrain.last[2]) gDrain.changes++;
    for (uint32_t k = 0; k < 3u; ++k) {
        if (gDrain.n == 0u || now[k] < gDrain.min[k]) gDrain.min[k] = now[k];
        if (gDrain.n == 0u || now[k] > gDrain.max[k]) gDrain.max[k] = now[k];
        gDrain.last[k] = now[k];
        gDrain.sum[k] += now[k];
    }
    gDrain.n++;
}
int drainAverage(uint32_t k) { return gDrain.n ? static_cast<int>(gDrain.sum[k] * 100 / static_cast<int64_t>(gDrain.n)) : 0; }   // 1/100 step
// Not from here: the RPMh registers behind these votes (0x0b600000.., 0x0b7f00c0) are protected, reading them restarts the tablet.
constexpr const char *kDrvNames[28] = {"TZ", "L3", "HLOS", "HYP", "WPSS", "AUDIO", "AUDIO-C", "AOP", "DEBUG", "GPU", "DCP", "DISP-C", "CDSP",
    "TME-HW", "TME-SW", "MDM-SW", "MDM-HW", "MDM-C", "WLAN-RF", "WLAN-BB", "CAM0", "CAM1", "CAM2", "PCIE-C", "MM-C", "SOCCP", "DDR-AUX", "ARC-CPRF"};
int poll(void);
void prepare(void) {
    guardArm();
    gPollSays = 0;
    gPollNo = 0u;
    gGuardSeen = 0u;
    gSampleCount = 0u;
    gDrain = Drain();
    gGpuRc = opd2515_gpu_sleep_vote();
    gAlarmRc = gAlarmS ? opd2515_pmic_alarm(gAlarmS) : 1;
    const bool rest = othersRest();
    opd2515_buttons_sleep_begin();
    if (opd2515_buttons_sleep_pending() != 0) gScreenWanted = 1u;
    readModes(gModeBefore);
    gCut = opd2515_sleep::cutOf(gDown != 0u && gWaking == 0u, gScreenWanted != 0u, opd2515_dpu_rest_state(), gDispRc[0]);
    if (gCut == opd2515_sleep::kSomebodyWaits) {   // ArmCpu reads the interval after this
        gPollMs = kPollMs;
        (void)armcpu_sleep_register_poll(poll, kPollMs);
    }
    gUfsRc[0] = gUfsGroups && gCut == 0u ? opd2515_ufs_park(gUfsGroups) : 1;
    gVotesRc = 0;
    gOsiRc = 1;
    if (gDepth >= 2u && gCut == 0u) {
        // OS-initiated mode is refused while another core is on its way out, so it is asked for a few times.
        for (uint32_t i = 0; i < 200u; ++i) {
            gOsiRc = psci(0x8400000fu, 1u);
            if (gOsiRc == 0) break;
            uint64_t t0 = 0, t = 0;
            __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t0));
            do { __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t)); } while (t - t0 < 1920u);   // 100 us
        }
        gOsiOurs = gOsiRc == 0;
        if (gOsiOurs && gDepth == 3u && rest && (gUfsRc[0] == 0 || gUfsGroups == 0u)) {
            opd2515_clocks_stop(gUfsRc[0] == 0);
            gVotesRc = opd2515_rpmh_sleep_votes_write();
        }
        if (gDepth == 3u && (gVotesRc <= 0 || gParkRc < 0 || gDispRc[0] < 0)) gCut = opd2515_sleep::kPartRefused;
    }
}
// The next wake for the power controller: the virtual timer's own deadline, or "not planned" while the timer is off.
volatile uint32_t gNextWake = 1u;   // slp next: 0 = do not tell, 1 = the deadline, 2 = always "not planned"
volatile uint64_t gNextTold, gNextFound;
void tellNextWake(void) {
    if (gNextWake == 0u) return;
    uint64_t ctl = 0, cval = 0;
    __asm__ volatile("isb\n\tmrs %0, cntv_ctl_el0\n\tmrs %1, cntv_cval_el0" : "=r"(ctl), "=r"(cval));
    gNextTold = gNextWake == 1u && (ctl & 3u) == 1u ? cval : ~0ULL;
    opd2515_rpmh_next_wake(gNextTold);
}
// ---- The interrupt controller sleeps too ----
// Its power goes only when every core's redistributor is marked asleep (GICR_WAKER.ProcessorSleep, answered by ChildrenAsleep). ArmCpu marks
// them awake at boot and never again otherwise; Linux does it for each core before each deep wait and takes it back after it.
constexpr uint64_t kGicrPhys = 0x17080000ULL;
constexpr uint32_t kGicrStride = 0x40000u, kGicrCores = 8u, kWaker = 0x14u, kAsleepAsk = 2u, kAsleepDone = 4u;
volatile uint8_t *gGicr;
volatile uint32_t gGicrMode;   // slp gicr: bit 0 = the boot core's, bit 1 = the others'
uint32_t gGicrMarked, gGicrSeen[kGicrCores], gGicrLate, gGicrRuns;
volatile uint32_t *waker(uint32_t core) { return reinterpret_cast<volatile uint32_t *>(gGicr + core * kGicrStride + kWaker); }
bool wakerWait(uint32_t core, uint32_t want) {   // up to 1 ms
    uint64_t t0 = 0, t = 0;
    __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t0));
    do {
        if ((*waker(core) & kAsleepDone) == want) return true;
        __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t));
    } while (t - t0 < 19200u);
    return false;
}
void gicrSleep(void) {
    if (!gGicr || gGicrMode == 0u) return;
    uint64_t zero = 0, mpidr = 0;
    __asm__ volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
    const uint32_t me = static_cast<uint32_t>((mpidr & 0xffffffu) | ((mpidr >> 8) & 0xff000000u));
    __asm__ volatile("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r"(zero) : "memory");
    for (uint32_t c = 0; c < kGicrCores; ++c) {
        const bool own = *reinterpret_cast<volatile uint32_t *>(gGicr + c * kGicrStride + 0xcu) == me;
        if (gGicrMarked & (1u << c)) continue;
        if (!(gGicrMode & (own ? 1u : 2u))) continue;
        gGicrSeen[c] = *waker(c);
        if (gGicrSeen[c] & kAsleepAsk) continue;
        *waker(c) = gGicrSeen[c] | kAsleepAsk;
        __asm__ volatile("dsb sy" ::: "memory");
        gGicrMarked |= 1u << c;
        if (!wakerWait(c, kAsleepDone)) gGicrLate |= 1u << c;
    }
    gGicrRuns++;
}
void gicrWake(bool all) {
    if (!gGicr || gGicrMode == 0u) return;
    uint64_t one = 1, mpidr = 0;
    __asm__ volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
    const uint32_t me = static_cast<uint32_t>((mpidr & 0xffffffu) | ((mpidr >> 8) & 0xff000000u));
    for (uint32_t c = 0; c < kGicrCores; ++c) {
        if (!(gGicrMarked & (1u << c))) continue;
        if (!all && *reinterpret_cast<volatile uint32_t *>(gGicr + c * kGicrStride + 0xcu) != me) continue;
        *waker(c) = *waker(c) & ~kAsleepAsk;
        __asm__ volatile("dsb sy" ::: "memory");
        gGicrMarked &= ~(1u << c);
        if (!wakerWait(c, 0u)) gGicrLate |= 0x100u << c;
    }
    if (!all) __asm__ volatile("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r"(one) : "memory");   // at the end of the sleep ArmCpu does it
}
// Instead of one WFI; 0 = not done, the caller waits with WFI.
int deepWait(void) {
    const uint32_t depth = gDepth;
    if (depth == 0u || depth > kDepthMax || (depth >= 2u && !gOsiOurs) || gDeepRefused >= 64u) return 0;
    if (depth == 3u) { tellNextWake(); gicrSleep(); }
    const int32_t rc = psci(0xc4000001u, kStates[depth]);
    if (depth == 3u) gicrWake(false);
    if (rc == 0) { gDeepWaits = gDeepWaits + 1u; return 1; }
    gDeepLastErr = rc;
    gDeepRefused = gDeepRefused + 1u;
    return 0;
}
bool diskLost(void) { return gUfsRc[1] < 0 || (gUfsLink & 0xbu) != (gUfsLink != 0u || gUfsRc[0] == 0 ? 0xbu : 0u); }   // 0 = nothing to say unless it was parked
void restore(void) {
    gicrWake(true);
    if (gAlarmRc != 1) (void)opd2515_pmic_alarm(0u);
    if (gVotesRc > 0) opd2515_rpmh_sleep_votes_drop();
    opd2515_clocks_start();
    if (gOsiOurs) { (void)psci(0x8400000fu, 0u); gOsiOurs = false; }   // the kernel's own idle code runs platform-coordinated
    gUfsRc[1] = opd2515_ufs_unpark();
    gUfsLink = opd2515_ufs_link();
    if (diskLost() && gUfsHold == 0u) sm8845_ufs_link_lost();   // the first request resets the controller; comeUp() looks at the result
    readModes(gModeAfter);
    guardPing();   // it stays on until the drivers are up again (kIOMessageSystemHasPoweredOn)
}
const uint32_t kWakeLines[] = {OPD_PMIC_INTID, OPD_COVER_INTID, OPD_PLUG_INTID};
int shouldWake(uint32_t intid) {
    const int says = intid == OPD_PMIC_INTID ? opd2515_pmic_irq_should_wake() : (intid == OPD_COVER_INTID ? opd2515_cover_should_wake() :
                     (intid == OPD_PLUG_INTID ? opd2515_plug_should_wake() : 0));
    if (says != 0) gPollSays = says;
    return says;
}
int poll(void) {
    gPollNo = gPollNo + 1u;
    if (gHang != 0u && gGuardSeen < 6u) {   // does the hypervisor's watchdog count while the tablet sleeps?
        (void)smcCall(kVwdtStatus, 0, 0, &gGuardAt[gGuardSeen][0], &gGuardAt[gGuardSeen][1]);
        gGuardSeen = gGuardSeen + 1u;
    }
    const uint64_t t0 = nowTicks();   // awake and stuck; after 60 s this test gives up, nobody may be there to hold the power key
    while (gHang == 2u && gGuardArmed != 0u && nowTicks() - t0 < 19200000ULL * 60u) {}
    drainSample();
    if (gPollNo * gPollMs >= 8000u) opd2515_pmic_snap(1);
    if (gSampleOn && gSampleCount < 4u && gPollNo * gPollMs >= kSampleAt[gSampleCount]) takeSample();
    int says = opd2515_buttons_sleep_poll();
    if (says == 0 && gCut == opd2515_sleep::kSomebodyWaits) says = OpdPmicPowerKey;
    if (says == 0 && opd2515_sleep::again(gCut, gCutRow, gPollNo * gPollMs)) says = kSaysAgain;
    if (says != 0) gPollSays = says;
    return says;
}
const armcpu_sleep_board gBoard = {prepare, shouldWake, restore, kWakeLines, 3u, guardPing, kGuardPingS};

uint64_t counterMs(uint64_t ticks) {   // counter ticks (CNTFRQ), not the Mach timebase
    uint64_t hz = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    return hz >= 1000u ? ticks / (hz / 1000u) : 0u;
}

const char *wokeBy(uint32_t reason) {
    if (reason == kReasonTimer) return "timer";
    if (reason == kReasonSource) return gPollSays == 1 ? "power key" : (gPollSays == 3 ? "clock alarm" : (gPollSays == 4 ? "cover" : (gPollSays == 5 ? "charger" : (gPollSays == kSaysAgain ? "itself, to try again" : "key read errors"))));
    return reason == 3u ? "interrupt storm" : "nothing";
}

// ---- The bus votes of a deep sleep ----
// Everything the main processor asks of the buses is given back while it sleeps, and asked for again by the power controller itself as it
// wakes. Left out, one vote alone keeps the memory running. After the wake: what was asked for before (memory, display and storage paths),
// the smallest vote elsewhere. No vote at all after the wake crashed on SN4/MM1/IP0/CO0.
constexpr uint32_t kVoteNone = 0x40000000u, kVoteLow = 0x60004001u, kVoteHigh = 0x675edd7bu;
struct BusVote { const char *name; uint32_t wake; };
constexpr BusVote kBusVotes[] = {
    {"MC0", 0x63fd4ff5u}, {"SH0", 0x63e80fa0u}, {"SN4", kVoteLow}, {"MM1", kVoteLow}, {"IP0", kVoteLow}, {"CO0", kVoteLow}, {"MM0", kVoteHigh},
    {"QUP0", kVoteLow}, {"QUP1", kVoteLow}, {"QUP2", kVoteLow}, {"QUP3", kVoteLow}, {"SN2", kVoteHigh}, {"SN3", kVoteHigh}, {"SN0", kVoteHigh},
    {"CN1", kVoteLow}, {"CN0", kVoteLow}, {"SH1", kVoteLow}, {"ACV", kVoteNone}};
// Measured 2026-12-23 (GPU off, PCIe state manager off): with the bus nodes alone 43 mA and never in the deepest state; with every rail
// at 0 as well 26 mA and every wait in the deepest state. mmcx.lvl and cx.lvl are the ones that decide, mx/mxc save 9 mA. The values
// after the wake are those from before the sleep where they are known (opd2515_rpmh_sleep_votes_wake_as_before), else these.
struct RailVote { const char *name; uint32_t off, sleep, wake; };
constexpr RailVote kRailVotes[] = {
    {"SN1", 0u, kVoteNone, kVoteLow}, {"SN5", 0u, kVoteNone, kVoteLow}, {"CE0", 0u, kVoteNone, kVoteNone}, {"LP0", 0u, kVoteNone, kVoteNone},
    {"C1A_E0", 4u, 0u, 1u}, {"C8A_E0", 4u, 0u, 1u}, {"C11A_E0", 4u, 0u, 1u},   // clock buffers
    {"xo.lvl", 0u, 0u, 3u}, {"mx.lvl", 0u, 0u, 7u}, {"mxc.lvl", 0u, 0u, 7u}, {"cx.lvl", 0u, 0u, 6u}, {"mmcx.lvl", 0u, 0u, 6u}};
// The display controller, its clocks and the link to the panel are on the mmcx rail: at 0 all their registers are lost, at the retention level
// their clock generators stop, and the picture stays black after the wake either way. So the display is switched off in order before and
// rebuilt after (Opd2515DispCold.cpp); when that is refused the rail keeps its level.
uint32_t gDispOff = 1u;   // slp disp, boot-arg opd-sleep-disp
// C1A_E0 is rfclka1, the reference clock of the Bluetooth and Wi-Fi chip. Without it for a minute the Bluetooth controller never answers
// again and bluetoothd restarts for good, so it stays while that controller is up.
uint32_t gBtClock = 1u;    // slp btclk
bool gBtFirst;             // this sleep: Bluetooth went first
volatile uint32_t gVotesByHand;   // the console changed the table
bool btUp(void) {
    uint8_t up = 0u;
    opd2515_bt_get_hwmon(&up, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
    return up != 0u;
}
// slp extra: regulators that get another mode for the sleep, on top of the table above. For measurements; empty after a start. Only the
// modes (offset 8) of regulators can be named: a level or a switch taken away here could cost a chip its memory.
struct ExtraMode { char name[12]; uint32_t sleep, wake; };
ExtraMode gExtra[2];   // the table has room for 32 in all
uint32_t gExtraCount;
void fillVotes(void) {
    if (gDepth != 3u || gVotesByHand) return;
    opd2515_rpmh_sleep_votes_clear();
    for (const BusVote &v : kBusVotes) {
        if (opd2515_rpmh_sleep_vote_add(v.name, 0u, kVoteNone, v.wake) >= 0) continue;
        opd2515_rpmh_sleep_votes_clear();   // all or nothing
        IOLog("opd2515 sleep: no bus vote for %s, the memory stays on\n", v.name);
        return;
    }
    for (const RailVote &v : kRailVotes) {
        if (strcmp(v.name, "mmcx.lvl") == 0 && gDispRc[0] != 0) continue;
        if (gBtClock != 0u && strcmp(v.name, "C1A_E0") == 0 && btUp()) continue;
        if (opd2515_rpmh_sleep_vote_add(v.name, v.off, v.sleep, v.wake) < 0) IOLog("opd2515 sleep: no vote for %s\n", v.name);
    }
    for (uint32_t i = 0u; i < gExtraCount; ++i) {
        if (opd2515_rpmh_sleep_vote_add(gExtra[i].name, 8u, gExtra[i].sleep, gExtra[i].wake) < 0) IOLog("opd2515 sleep: no mode for %s\n", gExtra[i].name);
    }
}

// ---- slp ps: every thread and what it waits for (kernel patch 0053), for the case that the kernel lives and user space stands still ----
struct PsRow { int32_t pid; uint32_t state, hint, idleMs; uint64_t tid, event, cont, bt[10]; char name[20]; };
extern "C" uint32_t opd_ps_collect(PsRow *rows, uint32_t max);
void psList(void) {
    constexpr uint32_t kMost = 2600u;
    static PsRow *rows;
    if (!rows) rows = static_cast<PsRow *>(IOMallocData(kMost * sizeof(PsRow)));
    if (!rows) return;
    const uint32_t n = opd_ps_collect(rows, kMost);
    if (n == ~0u) { sm8845_usbcon_printf("\r\n[ps] the thread list is locked\r\n"); return; }
    sm8845_usbcon_printf("\r\n[ps] %u threads: pid name tid state hint idle-ms event cont | callers\r\n", n);
    for (uint32_t i = 0; i < n; ++i) {
        const PsRow &r = rows[i];
        char bt[10 * 11 + 1];
        size_t at = 0;
        bt[0] = 0;
        for (uint32_t k = 0; k < 10u && r.bt[k] && at < sizeof(bt); ++k) at += static_cast<size_t>(snprintf(bt + at, sizeof(bt) - at, " %llx", r.bt[k] & 0xffffffffffULL));
        sm8845_usbcon_printf("[ps] %d %s %llx %x %u %u %llx %llx |%s\r\n", r.pid, r.name, r.tid, r.state, r.hint, r.idleMs, r.event, r.cont & 0xffffffffffULL, bt);
        if ((i & 7u) == 7u) IOSleep(6);
    }
    sm8845_usbcon_printf("[ps] end\r\n");
}

// ---- Before and after a sleep ----
// The root domain tells its priority clients about every change of what the system can do. "CPU" goes away for a real sleep and comes
// back with any wake, also with one that leaves the screen dark and sends no "has powered on"; the older messages miss those.
thread_call_t gLateCall;
constexpr uint32_t kLateMs = 60000u;   // writing the disk's cache alone may take 20 s

int gPlugRc[2];   // the pump watched for a charger during the last sleep; it saw one
uint32_t gGpuPark = 1u;   // slp gpu, boot-arg opd-sleep-gpu=0 against it: the GPU is switched off for a deep sleep
uint32_t gEntriesSeen;    // the last sleep whose end comeUp() has dealt with
bool wakingTake(uint32_t ms) {   // one at a time: the messages come from the root domain's thread, the late check from another
    for (uint32_t t = 0u; __atomic_exchange_n(&gWaking, 1u, __ATOMIC_SEQ_CST) != 0u; t += 10u) {
        if (t >= ms) return false;
        guardPing();
        IOSleep(10);
    }
    return true;
}
void wakingGive(void) { __atomic_store_n(&gWaking, 0u, __ATOMIC_SEQ_CST); }
void goDown(void) {
    if (wakingTake(10000u)) wakingGive();   // the end of a late check
    if (__atomic_load_n(&gDown, __ATOMIC_ACQUIRE) != 0u) return;
    __atomic_store_n(&gScreenWanted, 0u, __ATOMIC_SEQ_CST);
    if (__atomic_exchange_n(&gDown, 1u, __ATOMIC_SEQ_CST) != 0u) return;
    __atomic_fetch_add(&gWillSleep, 1u, __ATOMIC_RELAXED);
    gCut = 0u;
    gEntriesBefore = armcpu_sleep_stats.entries;
    gDispRc[0] = gDispOff && gDepth == 3u && !gVotesByHand ? opd2515_dpu_power_save() : 1;
    if (opd2515_buttons_is_screen_off() == 0) __atomic_store_n(&gScreenWanted, 1u, __ATOMIC_SEQ_CST);   // a key press lit it just before this
    // Charging first, while everything still works: the pumps stop, the charger gets its input back with the limits for this temperature. They
    // hold through the sleep, but nobody looks at the battery then: with a charger the sleep is short.
    const int ended = opd2515_fastchg_sleep(1);
    const bool charger = opd2515_battery_before_sleep() != 0;
    const uint32_t was = armcpu_sleep_wake_after(0, 0u), after = opd2515_guard::sleepSeconds(was, gLongestS, charger);
    if (after != was) { gLongestWas = was; gLongestOurs = 1u; (void)armcpu_sleep_wake_after(1, after); }
    if (charger || ended != 0) IOLog("opd2515 sleep: with a charger, awake again after %u s%s\n", after, ended != 0 ? ", a charging session did not end" : "");
    // Bluetooth first, then the table: with its controller off the clock buffer of its chip can rest as well.
    gBtFirst = (opd2515_sleep_trim & 4u) != 0u;
    if (gBtFirst) gBtRc = opd2515_bt_sleep(1);
    fillVotes();
    gPollMs = gPollFixed ? gPollFixed : (opd2515_pmic_irq_armed() ? kPollLazyMs : kPollMs);
    if (gScreenWanted != 0u) gPollMs = kPollMs;
    (void)armcpu_sleep_register_poll(poll, gPollMs);
    gDeepWaits = 0u;
    gDeepRefused = 0u;
    gDeepLastErr = 0;
    __atomic_store_n(&gSleeping, 1u, __ATOMIC_RELEASE);
    opd2515_wifi_net_sleep(1);   // the access point is told, so it accepts a new join at once after the wake
    gAudioRc = opd2515_audio_sleep(1);
    if (!gBtFirst) gBtRc = opd2515_bt_sleep(1);
    IOLog("opd2515 sleep: going to sleep, wake-after %u s\n", armcpu_sleep_wake_after(0, 0u));
    gParkRc = gGpuPark && gDepth >= 3u ? opd2515_gpu_park(1, 600u) : 1;
    if (gDepth == 3u && !gVotesByHand) (void)opd2515_rpmh_sleep_votes_wake_as_before();   // after everybody above has changed its votes
    gUsbRc[0] = gUsbRest ? opd2515_usb_console_sleep(1) : 1;
    gPlugRc[0] = opd2515_plug_wake_set(1);
    (void)opd2515_cover_set(1);
    if (gLateCall) {
        uint64_t when = 0;
        clock_interval_to_deadline(kLateMs, kMillisecondScale, &when);
        thread_call_enter_delayed(gLateCall, when);
    }
}

// The display cannot be brought back. The system runs, but nobody could use or switch it off: files are written, then it restarts.
void displayLost(void *, wait_result_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    const IOPMDriverAssertionID awake = root ? root->createPMAssertion(kIOPMDriverAssertionCPUBit, kIOPMDriverAssertionLevelOn, root, "opd2515 display lost") : 0;
    IOSleep(5000);   // the rest of the wake
    const bool gone = (opd2515_dpu_rest_state() & 2u) != 0u;
    if (opd2515_dpu_power_back() >= 0) {
        if (gone && opd2515_buttons_is_screen_off() == 0) opd2515_dpu_set_panel_sleep(0);   // the key's own try found no display
        if (root) root->releasePMAssertion(awake);
        thread_terminate(current_thread());
        return;
    }
    IOLog("opd2515 sleep: the display did not come back, restarting\n");
    static char why[] = "display lost after a sleep";
    (void)reboot_kernel(0, why);
    thread_terminate(current_thread());
}
void comeUp(const char *how) {
    if (gUfsHold == 0u && diskLost()) {   // the reset of the storage controller usually brings it back; without a disk only a restart helps
        if ((opd2515_ufs_link() & 0xbu) != 0xbu && sm8845_ufs_reset_now() != 0 && (opd2515_ufs_link() & 0xbu) != 0xbu) (void)psci(0x84000009u, 0u);
        gUfsLink = opd2515_ufs_link();
        IOLog("opd2515 sleep: the storage link was lost (%d), now 0x%x\n", gUfsRc[1], gUfsLink);
        gUfsRc[1] = 1;
    }
    if (gUfsHold == 0u && sm8845_ufs_gone() != 0) (void)psci(0x84000009u, 0u);
    if (!wakingTake(20000u)) return;
    if (__atomic_load_n(&gDown, __ATOMIC_ACQUIRE) == 0u) {   // the second message of a wake, or lateCheck() was here before the cores went off
        guardOff();
        const uint32_t entries = armcpu_sleep_stats.entries;
        const bool missed = entries != gEntriesSeen && armcpu_sleep_stats.last_reason == kReasonSource && gPollSays != OpdPmicAlarm && gPollSays != kSaysAgain;
        gEntriesSeen = entries;
        IOPMrootDomain *domain = IOService::getPMRootDomain();
        const bool plug = gPollSays == OpdPmicPlug;
        if (missed && domain) domain->requestUserActive(domain, plug ? "opd2515 charger" : "opd2515 power key");
        if (missed && plug) { opd2515_battery_look_for_plug(); opd2515_buttons_show_plug(); }
        else if (missed) opd2515_buttons_wake_by_power();
        wakingGive();
        return;
    }
    guardPing();   // it watches over the display's return as well
    if (gLateCall) (void)thread_call_cancel(gLateCall);
    __atomic_store_n(&gSleeping, 0u, __ATOMIC_RELEASE);
    __atomic_fetch_add(&gPoweredOn, 1u, __ATOMIC_RELAXED);
    gPlugRc[1] = opd2515_plug_wake_set(0);
    (void)opd2515_cover_set(0);
    const bool ours = gLongestOurs != 0u;
    if (ours) { gLongestOurs = 0u; (void)armcpu_sleep_wake_after(1, gLongestWas); }
    opd2515_battery_after_sleep();
    (void)opd2515_fastchg_sleep(0);
    gDispRc[1] = gDispRc[0] == 0 || gDispRc[0] == -4 ? opd2515_dpu_power_back() : 1;
    gUsbRc[1] = opd2515_usb_console_sleep(0);
    (void)opd2515_gpu_park(0, 0u);   // the first frame brings it back
    guardOff();
    if (gDispRc[1] < 0) {
        thread_t t;
        if (kernel_thread_start(displayLost, nullptr, &t) == KERN_SUCCESS) thread_deallocate(t);
    }
    // From here on a request for the screen is carried out at once again; one that came meanwhile follows below.
    __atomic_store_n(&gDown, 0u, __ATOMIC_SEQ_CST);
    gEntriesSeen = armcpu_sleep_stats.entries;
    const bool wanted = __atomic_exchange_n(&gScreenWanted, 0u, __ATOMIC_SEQ_CST) != 0u;
    if (gDepth >= 3u) opd2515_wall_apply();
    const uint32_t reason = armcpu_sleep_stats.last_reason;
    const bool slept = armcpu_sleep_stats.entries != gEntriesBefore;
    using opd2515_sleep::Reason;
    const Reason who = reason == kReasonTimer ? (ours ? Reason::kTimerLongest : Reason::kTimerTest) : reason != kReasonSource ? Reason::kNone :
                       gPollSays == OpdPmicAlarm ? Reason::kAlarm : gPollSays == kSaysAgain ? Reason::kAgain : Reason::kKey;
    const opd2515_sleep::Wake wake = opd2515_sleep::wakeOf(slept, wanted, who);
    const bool person = who == Reason::kKey;
    if (slept) gCutRow = opd2515_sleep::nextRow(gCutRow, gCut, who);
    IOPMrootDomain *root = IOService::getPMRootDomain();
    // Whoever woke it is a person at the tablet (or a test): ask for a full wake, or the system goes back to sleep in the dark.
    const bool plug = person && gPollSays == OpdPmicPlug;
    if (wake.active && root) root->requestUserActive(root, plug ? "opd2515 charger" : (person ? "opd2515 power key" : "opd2515 wake timer"));
    if (slept && plug) { opd2515_battery_look_for_plug(); opd2515_buttons_show_plug(); }
    else if (wake.screen) opd2515_buttons_wake_by_power();   // the timer wake exists for tests: the panel stays off then
    (void)opd2515_bt_sleep(0);
    (void)opd2515_audio_sleep(0);
    opd2515_wifi_net_sleep(0);
    IOLog("opd2515 sleep: woke by %s after %llu ms (slept=%d, %s)\n", wokeBy(reason), counterMs(armcpu_sleep_stats.asleep_ticks), slept, how);
    sm8845_usbcon_printf("\r\n[slp] woke by %s after %llu ms (slept=%d, %s, charger watched %d seen %d)\r\n", wokeBy(reason),
                         counterMs(armcpu_sleep_stats.asleep_ticks), slept, how, gPlugRc[0], gPlugRc[1]);
    if (gUfsHold == 0u && sm8845_ufs_gone() != 0) (void)psci(0x84000009u, 0u);   // given up since: the first requests came long ago
    wakingGive();
}

// The sleep did not happen, or its end was not announced. Should the system still be on its way down, prepare() sees that the parts are awake.
void lateCheck(thread_call_param_t, thread_call_param_t) { comeUp("late"); }

IOReturn sleepWake(void *, void *, natural_t message, IOService *, void *arg, vm_size_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    switch (message) {
    case kIOMessageSystemCapabilityChange: {
        const IOPMSystemCapabilityChangeParameters *p = static_cast<const IOPMSystemCapabilityChangeParameters *>(arg);
        if (!p) break;
        const bool had = (p->fromCapabilities & kIOPMSystemCapabilityCPU) != 0u, has = (p->toCapabilities & kIOPMSystemCapabilityCPU) != 0u;
        const bool lit = (p->fromCapabilities & kIOPMSystemCapabilityGraphics) != 0u, stays = (p->toCapabilities & kIOPMSystemCapabilityGraphics) != 0u;
        gCaps = (p->fromCapabilities << 16) | (p->toCapabilities << 8) | p->changeFlags;
        if (p->changeFlags & kIOPMSystemCapabilityWillChange) {
            if (lit && !stays && !opd2515_buttons_is_screen_off()) opd2515_buttons_set_screen_off(1, "sleep");
            if (had && !has) goDown();
            if (!had && has && root && armcpu_sleep_stats.entries != gEntriesBefore && armcpu_sleep_stats.last_reason == kReasonSource && gPollSays != OpdPmicAlarm && gPollSays != kSaysAgain)
                root->claimSystemWakeEvent(root, kWakeEventSource, gPollSays == OpdPmicPlug ? "opd2515 charger" : "opd2515 power key");
        } else if ((p->changeFlags & kIOPMSystemCapabilityDidChange) && !had && has) {
            comeUp(stays ? "full wake" : "dark wake");
        }
        break;
    }
    case kIOMessageSystemWillNotSleep:
        comeUp("sleep cancelled");
        break;
    case kIOMessageSystemHasPoweredOn:
        comeUp("powered on");
        break;
    default:
        break;
    }
    return kIOReturnSuccess;
}

}  // namespace
// From the screen's switch (Opd2515Buttons.cpp): 1 = not now, the tablet is going to sleep. It is remembered, the system wakes as soon as it can.
extern "C" int opd2515_sleep_screen_later(void) {
    if (__atomic_load_n(&gDown, __ATOMIC_SEQ_CST) == 0u) return 0;
    __atomic_store_n(&gScreenWanted, 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&gDown, __ATOMIC_SEQ_CST) == 0u) return 0;   // awake again meanwhile (twice "on" does no harm)
    if (gPollFixed == 0u) {   // the sleep looks at once, not after 10 s
        gPollMs = kPollMs;
        (void)armcpu_sleep_register_poll(poll, kPollMs);
    }
    return 1;
}
namespace {
// ArmCpu turns platform sleep on when its boot core starts, which may be after the board's start.
void sleepThread(void *, wait_result_t) {
    int rc = -1;
    for (unsigned tries = 0; tries <= 240u; ++tries) {
        rc = armcpu_sleep_register(&gBoard);
        if (rc == 0) break;
        IOSleep(250);
    }
    if (rc == 0) rc = armcpu_sleep_register_poll(poll, kPollMs);
    gNextFound = opd2515_rpmh_next_wake_get();
    if (rc == 0) rc = armcpu_sleep_register_wait(deepWait);
    if (rc != 0) {
        gStage = -2;
        IOLog("opd2515 sleep: ArmCpu refused (%d)\n", rc);
        thread_terminate(current_thread());
        return;
    }
    gLateCall = thread_call_allocate(lateCheck, nullptr);
    IONotifier *notifier = nullptr;
    for (unsigned tries = 0; tries <= 240u && !notifier; ++tries) {
        if (IOService::getPMRootDomain()) notifier = registerPrioritySleepWakeInterest(sleepWake, nullptr, nullptr);
        if (!notifier) IOSleep(250);
    }
    gStage = notifier ? 2 : -3;
    IOLog("opd2515 sleep: %s\n", notifier ? "ready (power key, timer)" : "no sleep/wake interest");
    thread_terminate(current_thread());
}

// ---- Console: slp ----
char gCmd[96];
volatile uint32_t gCmdBusy;
thread_call_t gCmdCall;

uint64_t ticksMs(uint64_t t) { return t / 19200u; }

void showModes() {
    static const char *const kNames[3] = {"aosd", "cxsd", "ddr"};
    SocMode now[3] = {};
    readModes(now);
    for (uint32_t i = 0; i < 3u; ++i) {
        sm8845_usbcon_printf("[slp] soc %-4s total=%u %llums | last sleep +%u %llums\r\n", kNames[i], now[i].count, ticksMs(now[i].accum),
                             gModeAfter[i].count - gModeBefore[i].count, ticksMs(gModeAfter[i].accum - gModeBefore[i].accum));
    }
    for (const auto &s : kSubs) {
        uint32_t w[8] = {};   // struct sleep_stats: type, count, entered, left, accumulated
        const int n = opd2515_smem_peek(s.host, s.item, w, 8u);
        if (n <= 0) { sm8845_usbcon_printf("[slp] sub %-8s not there (%d)\r\n", s.name, n); continue; }
        const uint64_t in = w[2] | (static_cast<uint64_t>(w[3]) << 32), out = w[4] | (static_cast<uint64_t>(w[5]) << 32);
        const uint64_t acc = w[6] | (static_cast<uint64_t>(w[7]) << 32);
        sm8845_usbcon_printf("[slp] sub %-8s count=%u slept=%llums %s\r\n", s.name, w[1], ticksMs(acc), in > out ? "asleep now" : "awake now");
    }
}

void showBlockers() {   // sys-pm-violators: one line per second, a count per processor that kept the SoC up in it
    if (!gVxVa) { sm8845_usbcon_printf("[slp] no violator window\r\n"); return; }
    const uint32_t h = rd32(gVxVa, 0u), f = rd32(gVxVa, 4u), type = h & 0xffu, lines = (h >> 8) & 0xffu;
    const uint32_t n = 28u;   // both kinds list the 27 requesters (firmware table 0x212ea0; Linux names the deepest state's columns wrongly); TZ, L3 and HYP always count there
    sm8845_usbcon_printf("[slp] blockers: header=0x%08x flags=0x%08x lines=%u\r\n", h, f, lines);
    if ((type != 0xaau && type != 0xccu && type != 0xddu) || lines == 0u) return;
    uint32_t at = 8u;
    for (uint32_t i = 0; i < lines && at + 4u + n <= kWindow; ++i) {
        const uint32_t ts = rd32(gVxVa, at);
        if (ts == 0u) break;
        static char line[220];   // one command at a time (gCmdBusy)
        size_t used = static_cast<size_t>(snprintf(line, sizeof(line), "%x:", ts));
        for (uint32_t j = 0; j < n; ++j) {
            const uint32_t v = (rd32(gVxVa, at + 4u + (j & ~3u)) >> (8u * (j & 3u))) & 0xffu;
            if (v != 0u && used + 16u < sizeof(line)) used += static_cast<size_t>(snprintf(line + used, sizeof(line) - used, " %s=%u", kDrvNames[j], v));
        }
        sm8845_usbcon_printf("[slp] %s\r\n", line);
        at += 4u + n;
    }
}

void showSamples() {
    sm8845_usbcon_printf("\r\n[slp] samples in sleep: on=%u taken=%u | before: rest wait %u ms, still awake 0x%x (1 wpss, 2 adsp)\r\n", gSampleOn, gSampleCount, gRestMs, gRestAwake);
    for (uint32_t k = 0; k < gSampleCount && k < 4u; ++k) {
        const Sample &s = gSamples[k];
        sm8845_usbcon_printf("[slp] sample at %u ms: awake=0x%x rc=%d/%d\r\n", s.poll, s.awake, s.rc[0], s.rc[1]);
        for (uint32_t i = 0; i < 28u; ++i) {
            const uint32_t v = s.ddr[i];
            if (v != 0u && v != 0xdeaddeadu && v != 0xffffdeadu)
                sm8845_usbcon_printf("[slp] sample   ddr %s: ab=%u ib=%u (0x%08x)\r\n", kDrvNames[i], (v >> 14) & 0x3fffu, v & 0x3fffu, v);
        }
        for (uint32_t i = 0; i < 48u; ++i) {
            const uint32_t v = (s.cx[i / 4u] >> (8u * (i & 3u))) & 0xffu;
            if (v == 0u) continue;
            if (i < 28u) sm8845_usbcon_printf("[slp] sample   cx %s: %u\r\n", kDrvNames[i], v);
            else sm8845_usbcon_printf("[slp] sample   cx %s%u: %u\r\n", i < 44u ? "internal " : "final ", i < 44u ? i - 28u : i - 44u, v);
        }
    }
}

// What every processor (DRV) asks of a shared resource right now, as the power controller (AOP) sees it: `slp cx` main rail levels,
// `slp ddr` memory bandwidth. It writes the answer behind its memory frequency table (qcom_stats.c: cx_vote, drvs_ddr_votes).
void showVotes(bool cx) {
    if (!gStatsVa) return;
    const int rc = opd2515_qmp_send(cx ? "{class: misc_debug, res: cx_vote}" : "{class: ddr, res: drvs_ddr_votes}");
    IOSleep(20);
    uint32_t at = 0u;
    for (uint32_t off = 0x40u; off < 0x200u && at == 0u; off += 4u) if (rd32(gStatsVa, off) == 0xa1157a75u) at = off;
    const uint32_t modes = at ? rd32(gStatsVa, at + 4u) : 0u;
    sm8845_usbcon_printf("\r\n[slp] %s votes: rc=%d table=+0x%x modes=%u\r\n", cx ? "cx" : "ddr", rc, at, modes);
    if (at == 0u || modes > 20u) return;
    const uint32_t base = at + 8u + modes * 16u;
    const uint32_t n = cx ? 12u : 28u;
    for (uint32_t i = 0; i < n && base + 4u * i + 4u <= kWindow; ++i) {
        const uint32_t v = rd32(gStatsVa, base + 4u * i);
        if (cx) {
            sm8845_usbcon_printf("[slp] cx %s%u: %u %u %u %u\r\n", i < 7u ? "drv " : (i < 11u ? "internal " : "final "), i < 7u ? 4u * i : (i < 11u ? 4u * (i - 7u) : 0u),
                                 v & 0xffu, (v >> 8) & 0xffu, (v >> 16) & 0xffu, v >> 24);
        } else if (v != 0xdeaddeadu && v != 0xffffdeadu) {
            sm8845_usbcon_printf("[slp] ddr drv %u: ab=%u ib=%u (0x%08x)\r\n", i, (v >> 14) & 0x3fffu, v & 0x3fffu, v);
        }
    }
}

// Time spent at every memory frequency (0x2.. and MHz << 16) and in every memory rest state (0x11, 0xd0, 0xd3, 0xd4), with the change
// since the last call. The AOP brings the table up to date when asked (qcom_stats.c, freqsync).
void showFreq() {
    static uint64_t before[20];
    static uint32_t beforeCount[20];
    if (!gStatsVa) return;
    const int rc = opd2515_qmp_send("{class: ddr, action: freqsync}");
    IOSleep(50);
    uint32_t at = 0u;
    for (uint32_t off = 0x40u; off < 0x200u && at == 0u; off += 4u) if (rd32(gStatsVa, off) == 0xa1157a75u) at = off;
    const uint32_t modes = at ? rd32(gStatsVa, at + 4u) : 0u;
    sm8845_usbcon_printf("\r\n[slp] memory: rc=%d modes=%u\r\n", rc, modes);
    for (uint32_t i = 0; i < modes && i < 20u; ++i) {
        const uint32_t e = at + 8u + 16u * i, name = rd32(gStatsVa, e), count = rd32(gStatsVa, e + 4u);
        const uint64_t t = rd32(gStatsVa, e + 8u) | (static_cast<uint64_t>(rd32(gStatsVa, e + 12u)) << 32);
        if (t != before[i] || count != beforeCount[i])
            sm8845_usbcon_printf("[slp] memory %5u 0x%08x: %u times %llums | +%u +%llums\r\n", name >> 16, name, count, ticksMs(t),
                                 count - beforeCount[i], ticksMs(t - before[i]));
        before[i] = t;
        beforeCount[i] = count;
    }
}

const char *word(const char *s, char *out, size_t cap) {   // next word, the rest returned
    while (*s == ' ') ++s;
    size_t n = 0;
    while (*s && *s != ' ') { if (n + 1u < cap) out[n++] = *s; ++s; }
    out[n] = '\0';
    return s;
}

void runCmd(thread_call_param_t, thread_call_param_t) {
    static char what[12], a[16], b[16], c[16], d[16];   // one command at a time (gCmdBusy)
    const char *r = word(gCmd, what, sizeof(what));
    r = word(r, a, sizeof(a)); r = word(r, b, sizeof(b)); r = word(r, c, sizeof(c)); (void)word(r, d, sizeof(d));
    if (what[0] == '\0') {
        static char s[640];
        opd2515_sleep_format_status(s, sizeof(s));
        sm8845_usbcon_printf("\r\n[slp] %s\r\n", s);
        showModes();
    } else if (strcmp(what, "mon") == 0) {
        static char m[80];   // slp mon <cxpc|aoss|off> [seconds per line, 1..60]; the deepest state's monitor writes one line only
        const uint32_t per = b[0] ? static_cast<uint32_t>(strtoul(b, nullptr, 0)) : 5u;
        const bool on = strcmp(a, "cxpc") == 0 || strcmp(a, "aoss") == 0;
        snprintf(m, sizeof(m), on ? "{class: lpm_mon, type: %s, dur: 1000, flush: %u, ts_adj: 1}" : "{class: lpm_mon, type: cxpc, dur: 1000, flush: 1, log_once: 1}",
                 strcmp(a, "aoss") == 0 ? "rbsc" : "cxpc", per >= 1u && per <= 60u ? per : 5u);
        sm8845_usbcon_printf("\r\n[slp] mon %s rc=%d\r\n", a, opd2515_qmp_send(m));
    } else if (strcmp(what, "wdt") == 0) {   // both watchdogs as they are now, nothing changed
        uint64_t r1 = 0, r2 = 0;
        const int32_t rc = smcCall(kVwdtStatus, 0, 0, &r1, &r2);
        sm8845_usbcon_printf("\r\n[slp] hypervisor watchdog: rc=%d ctl=0x%llx since-ping=%llu ms\r\n", rc, r1, r2);
        if (gWdtVa) sm8845_usbcon_printf("[slp] soc watchdog: en=0x%x sts=0x%x bark=0x%x bite=0x%x\r\n", rd32(gWdtVa, kWdtEn), rd32(gWdtVa, kWdtSts),
                                         rd32(gWdtVa, kWdtBark), rd32(gWdtVa, kWdtBite));
        sm8845_usbcon_printf("[slp] guard=%u armed=%u rc=%d, while awake: dog=%u rc=%d\r\n", gGuard, gGuardArmed, gGuardRc, gDog, gDogRc);
    } else if (strcmp(what, "dog") == 0) {   // slp dog [0|1|2]: the watchdog while awake off | on | on and not fed, a test: the tablet restarts within a minute
        if (a[0] >= '0' && a[0] <= '2') dogSet(static_cast<uint32_t>(a[0] - '0'));
        sm8845_usbcon_printf("\r\n[slp] dog=%u rc=%d%s\r\n", gDog, gDogRc, gDog == 2u ? ", nobody feeds it: restart within 60 s" : "");
    } else if (strcmp(what, "btclk") == 0) {
        if (a[0]) gBtClock = a[0] == '1' ? 1u : 0u;
        sm8845_usbcon_printf("\r\n[slp] bluetooth clock stays in sleep: %u, pins held rc=%d\r\n", gBtClock, gBtRc);
    } else if (strcmp(what, "trim") == 0) {   // slp trim [sum of 1 Bluetooth supplies back, 2 microphone supply back after a recording, 4 Bluetooth before the votes]
        if (a[0]) opd2515_sleep_trim = static_cast<uint32_t>(strtoul(a, nullptr, 0)) & 7u;
        sm8845_usbcon_printf("\r\n[slp] trim=%u, bluetooth first in the last sleep=%u rc=%d\r\n", opd2515_sleep_trim, gBtFirst, gBtRc);
    } else if (strcmp(what, "usb") == 0) {
        if (a[0]) gUsbRest = a[0] == '1' ? 1u : 0u;
        sm8845_usbcon_printf("\r\n[slp] usb console rests in sleep: %u, last stop=%d start=%d\r\n", gUsbRest, gUsbRc[0], gUsbRc[1]);
    } else if (strcmp(what, "ufs") == 0) {   // slp ufs [groups] [hold]
        if (a[0]) { gUfsGroups = static_cast<uint32_t>(strtoul(a, nullptr, 0)) & kUfsParkAll; gUfsHold = strcmp(b, "hold") == 0 ? 1u : 0u; }
        sm8845_usbcon_printf("\r\n[slp] ufs groups=0x%x hold=%u last park=%d unpark=%d link=0x%x now=0x%x\r\n", gUfsGroups, gUfsHold, gUfsRc[0], gUfsRc[1], gUfsLink,
                             opd2515_ufs_link());
    } else if (strcmp(what, "disk") == 0) {   // slp disk reset | lost: the storage controller's error path, tried on purpose
        const uint64_t t0 = mach_absolute_time();
        int rc = 1;
        if (strcmp(a, "reset") == 0) rc = sm8845_ufs_reset_now();
        else if (strcmp(a, "lost") == 0) { sm8845_ufs_link_lost(); rc = 0; }
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        sm8845_usbcon_printf("\r\n[slp] disk %s rc=%d, %llu ms, link=0x%x\r\n", a, rc, ns / 1000000ULL, opd2515_ufs_link());
    } else if (strcmp(what, "crash") == 0) {
        uint32_t p[3] = {};
        opd2515_crash_plan(p);
        sm8845_usbcon_printf("\r\n[slp] crash plan: dload=0x%x sdi rc=%d/%u\r\n", p[0], static_cast<int32_t>(p[1]), p[2]);
        if (strcmp(a, "now") == 0) {   // the hypervisor's watchdog runs out: tests that a crash restarts by itself
            (void)smcCall(kVwdtControl, 2, 0, nullptr, nullptr);
            const int32_t r1 = smcCall(kVwdtSetTime, 3000, 3000, nullptr, nullptr), r2 = smcCall(kVwdtControl, 3, 0, nullptr, nullptr);
            sm8845_usbcon_printf("[slp] watchdog bites in 3 s (rc=%d %d)\r\n", r1, r2);
        }
    } else if (strcmp(what, "hang") == 0) {
        if (a[0]) gHang = static_cast<uint32_t>(strtoul(a, nullptr, 0)) % 3u;
        sm8845_usbcon_printf("\r\n[slp] hang=%u guard=%u: %s\r\n", gHang, gGuard, gHang && gGuard ? "the next sleep ends in a restart" : "normal");
        for (uint32_t i = 0; i < gGuardSeen; ++i) sm8845_usbcon_printf("[slp] hang: watchdog at look %u: ctl=0x%llx since ping %llu ms\r\n", i + 1u, gGuardAt[i][0], gGuardAt[i][1]);
    } else if (strcmp(what, "vx") == 0) {
        showBlockers();
    } else if (strcmp(what, "ps") == 0) {
        psList();
    } else if (strcmp(what, "cx") == 0 || strcmp(what, "ddr") == 0) {
        showVotes(what[0] == 'c');
    } else if (strcmp(what, "poll") == 0) {    // slp poll [ms]: how often the key is looked at while asleep, 0 = automatic
        if (a[0]) gPollFixed = static_cast<uint32_t>(strtoul(a, nullptr, 0));
        if (gPollFixed != 0u && (gPollFixed < 10u || gPollFixed > 10000u)) gPollFixed = 0u;
        sm8845_usbcon_printf("\r\n[slp] poll: last sleep %u ms, fixed %u, key interrupt %s\r\n", gPollMs, gPollFixed, opd2515_pmic_irq_armed() ? "on" : "off");
    } else if (strcmp(what, "drain") == 0) {   // the battery in the last sleep
        sm8845_usbcon_printf("\r\n[slp] drain: %u readings, %u different, %u uV, rc=%d\r\n", gDrain.n, gDrain.changes, gDrain.uv, gDrain.rc);
        for (uint32_t k = 0; k < 3u; ++k) sm8845_usbcon_printf("[slp] drain %u: average %d/100 steps (%d..%d)\r\n", k, drainAverage(k), gDrain.min[k], gDrain.max[k]);
    } else if (strcmp(what, "longest") == 0) {   // slp longest [seconds]: every sleep ends after this time at the latest, 0 = no limit
        if (a[0]) gLongestS = static_cast<uint32_t>(strtoul(a, nullptr, 0));
        sm8845_usbcon_printf("\r\n[slp] longest sleep: %u s\r\n", gLongestS);
    } else if (strcmp(what, "alarm") == 0) {   // slp alarm [seconds]: the PMIC's clock ends the next sleeps, 0 = off
        if (a[0]) gAlarmS = static_cast<uint32_t>(strtoul(a, nullptr, 0));
        sm8845_usbcon_printf("\r\n[slp] alarm: %u s, last rc=%d\r\n", gAlarmS, gAlarmRc);
    } else if (strcmp(what, "sample") == 0) {   // slp sample [0|1]
        if (a[0]) gSampleOn = a[0] == '1' ? 1u : 0u;
        showSamples();
    } else if (strcmp(what, "next") == 0) {   // slp next [0|1|2]
        if (a[0]) gNextWake = static_cast<uint32_t>(a[0] - '0') & 3u;
        sm8845_usbcon_printf("\r\n[slp] next wake: mode=%u told=0x%llx register=0x%llx at boot=0x%llx now=0x%llx\r\n", gNextWake, gNextTold,
                             opd2515_rpmh_next_wake_get(), gNextFound, nowTicks());
    } else if (strcmp(what, "freq") == 0) {
        showFreq();
    } else if (strcmp(what, "sweep") == 0) {   // every bus vote of the command database that is not in the table yet
        uint32_t addr = 0, s = 0, w = 0, added = 0;
        const uint32_t from = a[0] ? static_cast<uint32_t>(strtoul(a, nullptr, 0)) : 0x50000u, to = b[0] ? static_cast<uint32_t>(strtoul(b, nullptr, 0)) : 0x50068u;
        for (uint32_t x = from; x <= to && x <= 0x50100u; x += 4u) {
            const uint32_t n = opd2515_rpmh_sleep_vote_get(~0u, &addr, &s, &w);
            bool have = false;
            for (uint32_t i = 0; i < n && !have; ++i) { (void)opd2515_rpmh_sleep_vote_get(i, &addr, &s, &w); have = addr == x; }
            char name[16];
            snprintf(name, sizeof(name), "@0x%x", x);
            if (!have && opd2515_rpmh_sleep_vote_add(name, 0u, 0x40000000u, 0x60004001u) >= 0) ++added;
        }
        sm8845_usbcon_printf("\r\n[slp] vote sweep: %u added\r\n", added);
    } else if (strcmp(what, "disp") == 0) {   // slp disp [0|1]: the display's rail goes off in a deep sleep and the display is rebuilt after it
        if (a[0]) gDispOff = a[0] == '1' ? 1u : 0u;
        static char line[240];
        (void)opd2515_dispcold_line(line, sizeof(line));
        sm8845_usbcon_printf("\r\n[slp] disp: off in sleep=%u last save=%d back=%d %s\r\n", gDispOff, gDispRc[0], gDispRc[1], line);
    } else if (strcmp(what, "gpu") == 0) {   // slp gpu [0|1|off|on|slow]: 0/1 = with each deep sleep; off/on = now, by hand; slow = off, 4 s per step
        int rc = 0;
        opd2515_gpu_park_slow(strcmp(a, "slow") == 0);
        if (strcmp(a, "slow") == 0) rc = opd2515_gpu_park(1, 90000u);
        else if (strcmp(a, "off") == 0) rc = opd2515_gpu_park(1, 1000u);
        else if (strcmp(a, "on") == 0) rc = opd2515_gpu_park(0, 0u);
        else if (a[0]) gGpuPark = strtoul(a, nullptr, 0) & 1u;
        static char line[180];
        opd2515_gpu_park_line(line, sizeof(line));
        sm8845_usbcon_printf("\r\n[slp] gpu: with sleep=%u last=%d now=%d %s\r\n", gGpuPark, gParkRc, rc, line);
    } else if (strcmp(what, "peek") == 0) {   // slp peek <physical address> [words]; a protected address restarts the tablet
        const uint64_t phys = strtoul(a, nullptr, 0) & ~3ULL;
        const uint32_t n = b[0] ? static_cast<uint32_t>(strtoul(b, nullptr, 0)) : 4u;
        IODeviceMemory *mem = phys && n && n <= 256u ? IODeviceMemory::withRange(phys & ~0xfffULL, 0x2000u) : nullptr;
        IOMemoryMap *map = mem ? mem->map(static_cast<IOOptionBits>(kIOMapAnywhere) | kIOMapReadOnly | kIOMapInhibitCache) : nullptr;
        if (map) {
            volatile uint8_t *va = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()) + (phys & 0xfffu);
            for (uint32_t i = 0; i < n; i += 4u)
                sm8845_usbcon_printf("[slp] %llx: %08x %08x %08x %08x\r\n", phys + 4u * i, rd32(va, 4u * i), rd32(va, 4u * i + 4u), rd32(va, 4u * i + 8u), rd32(va, 4u * i + 12u));
            map->release();
        }
        if (mem) mem->release();
    } else if (strcmp(what, "memtry") == 0) {   // slp memtry fill|check: memory that memory-outside=2 would adopt; only without that argument
        memTry(strcmp(a, "check") == 0);
    } else if (strcmp(what, "raw") == 0) {   // slp raw <offset>: 64 words of the sleep statistics window
        const uint32_t from = static_cast<uint32_t>(strtoul(a, nullptr, 0)) & 0x3f0u;
        for (uint32_t off = from; gStatsVa && off < from + 0x100u && off < kWindow; off += 16u)
            sm8845_usbcon_printf("[slp] +0x%03x: %08x %08x %08x %08x\r\n", off, rd32(gStatsVa, off), rd32(gStatsVa, off + 4u), rd32(gStatsVa, off + 8u), rd32(gStatsVa, off + 12u));
    } else if (strcmp(what, "gicr") == 0) {
        if (a[0]) gGicrMode = static_cast<uint32_t>(strtoul(a, nullptr, 0)) & 3u;
        sm8845_usbcon_printf("\r\n[slp] redistributors: mode %u runs=%u late=0x%x still marked=0x%x, found %x %x %x %x %x %x %x %x\r\n", gGicrMode, gGicrRuns, gGicrLate, gGicrMarked,
                             gGicrSeen[0], gGicrSeen[1], gGicrSeen[2], gGicrSeen[3], gGicrSeen[4], gGicrSeen[5], gGicrSeen[6], gGicrSeen[7]);
    } else if (strcmp(what, "rd") == 0) {
        uint32_t v = 0u;
        const uint32_t off = static_cast<uint32_t>(strtoul(b, nullptr, 0));
        const int rc = opd2515_rpmh_read(a, off, &v);
        sm8845_usbcon_printf("\r\n[slp] rd %s+0x%x = 0x%08x rc=%d\r\n", a, off, v, rc);
    } else if (strcmp(what, "extra") == 0) {   // slp extra [none | <regulator> <mode asleep 3..7> <mode awake 4..7>]
        if (strcmp(a, "none") == 0) gExtraCount = 0u;
        const uint32_t down = static_cast<uint32_t>(strtoul(b, nullptr, 0)), up = static_cast<uint32_t>(strtoul(c, nullptr, 0));
        const bool ldo = (a[0] == 'L' || a[0] == 'S') && strlen(a) < sizeof(gExtra[0].name);
        if (ldo && down >= 3u && down <= 7u && up >= 4u && up <= 7u) {
            uint32_t i = 0u;
            while (i < gExtraCount && strcmp(gExtra[i].name, a) != 0) ++i;
            if (i < sizeof(gExtra) / sizeof(gExtra[0])) {
                strlcpy(gExtra[i].name, a, sizeof(gExtra[i].name));
                gExtra[i].sleep = down;
                gExtra[i].wake = up;
                if (i == gExtraCount) gExtraCount = i + 1u;
            }
        }
        sm8845_usbcon_printf("\r\n[slp] extra: %u\r\n", gExtraCount);
        for (uint32_t i = 0u; i < gExtraCount; ++i) sm8845_usbcon_printf("[slp] extra %s asleep=%u awake=%u\r\n", gExtra[i].name, gExtra[i].sleep, gExtra[i].wake);
    } else if (strcmp(what, "vote") == 0 && strcmp(a, "clear") == 0) {
        opd2515_rpmh_sleep_votes_clear();
        gVotesByHand = strcmp(b, "auto") == 0 ? 0u : 1u;
        sm8845_usbcon_printf("\r\n[slp] votes cleared%s\r\n", gVotesByHand ? "" : ", filled in at the next sleep");
    } else if (strcmp(what, "vote") == 0 && strcmp(a, "fill") == 0) {   // the built-in votes now, to add others by hand
        gVotesByHand = 0u;
        fillVotes();
        sm8845_usbcon_printf("\r\n[slp] %u votes\r\n", opd2515_rpmh_sleep_vote_get(~0u, nullptr, nullptr, nullptr));
    } else if (strcmp(what, "vote") == 0 && a[0] != '\0' && c[0] != '\0') {
        // slp vote <name>[+4|+8] <sleep> <wake>
        uint32_t off = 0u;
        gVotesByHand = 1u;
        for (char *p = a; *p; ++p) if (*p == '+') { *p = '\0'; off = static_cast<uint32_t>(strtoul(p + 1, nullptr, 0)); break; }
        const int rc = opd2515_rpmh_sleep_vote_add(a, off, static_cast<uint32_t>(strtoul(b, nullptr, 0)), static_cast<uint32_t>(strtoul(c, nullptr, 0)));
        sm8845_usbcon_printf("\r\n[slp] vote %s+%u sleep=%s wake=%s slot=%d\r\n", a, off, b, c, rc);
    } else if (strcmp(what, "last") == 0) {   // what this processor asked for last
        uint32_t addr = 0, v = 0, boot = 0;
        const uint32_t n = opd2515_rpmh_last_vote(~0u, &addr, &v, &boot);
        for (uint32_t i = 0; i < n; ++i) {
            (void)opd2515_rpmh_last_vote(i, &addr, &v, nullptr);
            sm8845_usbcon_printf("[slp] last 0x%05x = 0x%08x%s\r\n", addr, v, i < boot ? " (seen at boot)" : "");
        }
        sm8845_usbcon_printf("[slp] %u last votes, %u from the boot firmware\r\n", n, boot);
    } else if (strcmp(what, "votes") == 0) {
        uint32_t addr = 0, s = 0, w = 0;
        const uint32_t n = opd2515_rpmh_sleep_vote_get(~0u, &addr, &s, &w);
        for (uint32_t i = 0; i < n; ++i) {
            (void)opd2515_rpmh_sleep_vote_get(i, &addr, &s, &w);
            sm8845_usbcon_printf("[slp] vote %u: 0x%05x sleep=0x%08x wake=0x%08x seen=0x%02x\r\n", i, addr, s, w, opd2515_rpmh_sleep_vote_seen(i));
        }
        sm8845_usbcon_printf("[slp] %u votes\r\n", n);
    } else {
        sm8845_usbcon_printf("\r\n[slp] usage: slp [mon cxpc|aoss|off | vx | cx | ddr | freq | sample [0|1] | poll [ms] | alarm [s] | drain | sweep [from to] | peek <phys> [words] | raw <off> | wdt | ufs [groups] [hold] | usb [0|1] | btclk [0|1] | crash [now] | rd <res> [off] | vote <res>[+off] <sleep> <wake> | vote clear | votes | last]\r\n");
    }
    __atomic_store_n(&gCmdBusy, 0u, __ATOMIC_RELEASE);
}

int cmdSlp(const char *line) {
    if (!line || strncmp(line, "slp", 3) != 0 || (line[3] != '\0' && line[3] != ' ')) return 0;
    if (!gCmdCall || __atomic_exchange_n(&gCmdBusy, 1u, __ATOMIC_ACQ_REL) != 0u) {
        sm8845_usbcon_printf("\r\n[slp] busy\r\n");
        return 1;
    }
    strlcpy(gCmd, line + 3, sizeof(gCmd));
    thread_call_enter(gCmdCall);
    return 1;
}

} // namespace

extern "C" void opd2515_sleep_init(void) {
    static bool consoleUp = false;
    if (!consoleUp) {
        consoleUp = true;
        gStatsVa = mapWindow(kStatsPhys);
        gVxVa = mapWindow(kVxPhys);
        gWdtVa = mapWindow(kWdtPhys, 0);
        gDogLock = IOSimpleLockAlloc();
        uint32_t dog = 1u;
        (void)PE_parse_boot_argn("opd-dog", &dog, sizeof(dog));
        dogSet(dog != 0u ? 1u : 0u);
        thread_t feeder = nullptr;
        if (kernel_thread_start(dogThread, nullptr, &feeder) == KERN_SUCCESS) thread_deallocate(feeder);
        else dogSet(0u);
        IOLog("opd2515 watchdog: %s, rc=%d, %u ms\n", gDog != 0u && gDogRc == 0 ? "on" : "OFF", gDogRc, kDogMs);
        if (IODeviceMemory *mem = IODeviceMemory::withRange(kGicrPhys, kGicrCores * kGicrStride)) {   // both stay for good
            IOMemoryMap *map = mem->map(static_cast<IOOptionBits>(kIOMapAnywhere) | kIOMapInhibitCache);
            gGicr = map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()) : nullptr;
        }
        uint32_t gicr = 0u;
        if (PE_parse_boot_argn("opd-sleep-gicr", &gicr, sizeof(gicr))) gGicrMode = gicr & 3u;
        uint32_t park = 0u;
        if (PE_parse_boot_argn("opd-sleep-gpu", &park, sizeof(park))) gGpuPark = park & 1u;
        if (PE_parse_boot_argn("opd-sleep-disp", &park, sizeof(park))) gDispOff = park & 1u;
        if (PE_parse_boot_argn("opd-sleep-longest", &park, sizeof(park))) gLongestS = park;
        if (opd2515_ufs_park_init() != 0) gUfsGroups = 0u;
        gCmdCall = thread_call_allocate(runCmd, nullptr);
        if (gCmdCall) { sm8845_usbcon_register_cmd(cmdSlp); opd2515_cmd_note(cmdSlp); }
        uint32_t depth = 0u;
        if (PE_parse_boot_argn("opd-sleep-depth", &depth, sizeof(depth)) && depth <= kDepthMax) gDepth = depth;
    }
    uint32_t enabled = 0u;
    if (gStage != 0 || !PE_parse_boot_argn("platform-sleep", &enabled, sizeof(enabled)) || enabled != 1u) return;
    gStage = 1;
    thread_t th = nullptr;
    if (kernel_thread_start(sleepThread, nullptr, &th) == KERN_SUCCESS) thread_deallocate(th);
    else gStage = -1;
}

extern "C" int opd2515_sleep_wake_after(int set, uint32_t seconds) {
    if (gStage != 2) return -1;
    return static_cast<int>(armcpu_sleep_wake_after(set, seconds));
}

extern "C" int opd2515_sleep_guard(int set, uint32_t which) {
    if (set) {
        if (which > 2u) return -1;
        gGuard = which;
    }
    return static_cast<int>(gGuard);
}

extern "C" int opd2515_sleep_depth(int set, uint32_t depth) {
    if (set) {
        if (depth > kDepthMax) return -1;
        gDepth = depth;
    }
    return static_cast<int>(gDepth);
}

extern "C" void opd2515_sleep_format_status(char *buf, size_t cap) {
    const volatile struct armcpu_sleep_stats &st = armcpu_sleep_stats;
    snprintf(buf, cap,
             "stage=%d sleeping=%u will=%u on=%u sleeps=%u phase=%u woke=%s intid=%u ms=%llu polls=%u spurious=%u masked=%u unarmed=%u "
             "cpu_off_fail=%u rc=%d wake_after=%u depth=%u deep=%u refused=%u err=%d osi=%d votes=%d rest=%ums/0x%x gpu=%d ufs=%d/%d guard=%u/%d audio=%d caps=0x%x aosd=+%u cxsd=+%u ddr=+%u ibat=%d,%d,%d/100x%u cut=%u/%u disp=%d/%d",
             gStage, gSleeping, gWillSleep, gPoweredOn, st.entries, st.phase, st.entries ? wokeBy(st.last_reason) : "-", st.last_intid,
             counterMs(st.asleep_ticks), armcpu_sleep_polls, st.spurious, st.masked, st.unarmed, st.cpu_off_failures,
             armcpu_sleep_last_cpu_off_rc, gStage == 2 ? armcpu_sleep_wake_after(0, 0u) : 0u, gDepth, gDeepWaits, gDeepRefused, gDeepLastErr,
             gOsiRc, gVotesRc, gRestMs, gRestAwake, gGpuRc, gUfsRc[0], gUfsRc[1], gGuard, gGuardRc, gAudioRc, gCaps, gModeAfter[0].count - gModeBefore[0].count, gModeAfter[1].count - gModeBefore[1].count,
             gModeAfter[2].count - gModeBefore[2].count, drainAverage(0), drainAverage(1), drainAverage(2), gDrain.n, gCut, gCutRow, gDispRc[0], gDispRc[1]);
}

extern "C" uint32_t opd2515_adsp_slept_ms(void) {   // the audio processor's own count
    uint32_t w[8] = {};
    if (opd2515_smem_peek(kSubs[1].host, kSubs[1].item, w, 8u) <= 0) return 0u;
    return static_cast<uint32_t>(ticksMs(w[6] | (static_cast<uint64_t>(w[7]) << 32)));
}
