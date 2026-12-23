// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): macOS platform sleep (boot-arg platform-sleep=1).
//
// XNU's own sleep path ends in ArmCpu's platform sleep (drivers/ArmCpu, patches/xnu/0046): the secondary cores go off through PSCI, the
// boot core waits with interrupts masked. This file gives it the board's side:
//   - every 100 ms the power key is read (Opd2515Buttons.cpp); a press that began while asleep wakes the system;
//   - kern.opd2515.sleep_wake_after=<s> (or boot-arg platform-sleep-wake-after) wakes it after a fixed time, for unattended tests;
//   - a sleep/wake interest turns the panel off before the sleep and, after a wake by the key, on again; it makes the wake a full one.
// Modelled on UniXNU-sheng's ShengSleep.cpp (BSD-2-Clause-Patent).
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "Opd2515Sleep.h"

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
uint32_t armcpu_sleep_wake_after(int set, uint32_t seconds);
extern volatile struct armcpu_sleep_stats armcpu_sleep_stats;
extern volatile uint32_t armcpu_sleep_polls;
extern volatile int32_t armcpu_sleep_last_cpu_off_rc;

void sm8845_usbcon_printf(const char *fmt, ...) __printflike(1, 2);
void opd2515_buttons_set_screen_off(int off, const char *reason);
int  opd2515_buttons_is_screen_off(void);
void opd2515_buttons_sleep_begin(void);
int  opd2515_buttons_sleep_poll(void);
void opd2515_buttons_wake_by_power(void);
}

namespace {

constexpr uint32_t kPollMs = 100u;
constexpr uint32_t kReasonSource = 1u, kReasonTimer = 2u;   // enum armcpu_wake_reason
constexpr IOOptionBits kWakeEventSource = 0x1;              // kIOPMWakeEventSource (IOPMPrivate.h)

volatile int32_t  gStage;        // 1 waiting for ArmCpu, 2 ready, negative: the step that failed
volatile uint32_t gWillSleep;    // notifications seen
volatile uint32_t gPoweredOn;
volatile uint32_t gSleeping;     // between will-sleep and has-powered-on
volatile uint32_t gEntriesBefore;
volatile int32_t  gPollSays;     // last nonzero answer of the key poll: 1 key, 2 the key could not be read

void prepare(void) {
    gPollSays = 0;
    opd2515_buttons_sleep_begin();
}
int shouldWake(uint32_t) { return 0; }   // no wake interrupts yet: the key is polled
int poll(void) {
    const int says = opd2515_buttons_sleep_poll();
    if (says != 0) gPollSays = says;
    return says;
}
const armcpu_sleep_board gBoard = {prepare, shouldWake, nullptr, nullptr, 0u, nullptr, 0u};

uint64_t counterMs(uint64_t ticks) {   // counter ticks (CNTFRQ), not the Mach timebase
    uint64_t hz = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    return hz >= 1000u ? ticks / (hz / 1000u) : 0u;
}

const char *wokeBy(uint32_t reason) {
    if (reason == kReasonTimer) return "timer";
    if (reason == kReasonSource) return gPollSays == 1 ? "power key" : "key read errors";
    return reason == 3u ? "interrupt storm" : "nothing";
}

IOReturn sleepWake(void *, void *, natural_t message, IOService *, void *, vm_size_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    switch (message) {
    case kIOMessageSystemWillSleep:
        __atomic_fetch_add(&gWillSleep, 1u, __ATOMIC_RELAXED);
        gEntriesBefore = armcpu_sleep_stats.entries;
        __atomic_store_n(&gSleeping, 1u, __ATOMIC_RELEASE);
        if (!opd2515_buttons_is_screen_off()) opd2515_buttons_set_screen_off(1, "sleep");
        IOLog("opd2515 sleep: going to sleep, wake-after %u s\n", armcpu_sleep_wake_after(0, 0u));
        break;
    case kIOMessageSystemWillNotSleep:
        __atomic_store_n(&gSleeping, 0u, __ATOMIC_RELEASE);
        IOLog("opd2515 sleep: sleep cancelled\n");
        break;
    case kIOMessageSystemWillPowerOn:
        if (root && armcpu_sleep_stats.entries != gEntriesBefore && armcpu_sleep_stats.last_reason == kReasonSource)
            root->claimSystemWakeEvent(root, kWakeEventSource, "opd2515 power key");
        break;
    case kIOMessageSystemHasPoweredOn: {
        __atomic_store_n(&gSleeping, 0u, __ATOMIC_RELEASE);
        __atomic_fetch_add(&gPoweredOn, 1u, __ATOMIC_RELAXED);
        const uint32_t reason = armcpu_sleep_stats.last_reason;
        const bool slept = armcpu_sleep_stats.entries != gEntriesBefore;
        IOLog("opd2515 sleep: woke by %s after %llu ms (slept=%d)\n", wokeBy(reason), counterMs(armcpu_sleep_stats.asleep_ticks), slept);
        sm8845_usbcon_printf("\r\n[slp] woke by %s after %llu ms (slept=%d)\r\n", wokeBy(reason),
                             counterMs(armcpu_sleep_stats.asleep_ticks), slept);
        if (!slept) break;
        // The timer wake exists for tests: a full wake keeps the system up for the checks after it. The panel stays off then.
        if (root) root->requestUserActive(root, reason == kReasonSource ? "opd2515 power key" : "opd2515 wake timer");
        if (reason == kReasonSource) opd2515_buttons_wake_by_power();
        break;
    }
    default:
        break;
    }
    return kIOReturnSuccess;
}

// ArmCpu turns platform sleep on when its boot core starts, which may be after the board's start.
void sleepThread(void *, wait_result_t) {
    int rc = -1;
    for (unsigned tries = 0; tries <= 240u; ++tries) {
        rc = armcpu_sleep_register(&gBoard);
        if (rc == 0) break;
        IOSleep(250);
    }
    if (rc == 0) rc = armcpu_sleep_register_poll(poll, kPollMs);
    if (rc != 0) {
        gStage = -2;
        IOLog("opd2515 sleep: ArmCpu refused (%d)\n", rc);
        thread_terminate(current_thread());
        return;
    }
    IONotifier *notifier = nullptr;
    for (unsigned tries = 0; tries <= 240u && !notifier; ++tries) {
        if (IOService::getPMRootDomain()) notifier = registerSleepWakeInterest(sleepWake, nullptr, nullptr);
        if (!notifier) IOSleep(250);
    }
    gStage = notifier ? 2 : -3;
    IOLog("opd2515 sleep: %s\n", notifier ? "ready (power key, timer)" : "no sleep/wake interest");
    thread_terminate(current_thread());
}

} // namespace

extern "C" void opd2515_sleep_init(void) {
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

extern "C" void opd2515_sleep_format_status(char *buf, size_t cap) {
    const volatile struct armcpu_sleep_stats &st = armcpu_sleep_stats;
    snprintf(buf, cap,
             "stage=%d sleeping=%u will=%u on=%u sleeps=%u phase=%u woke=%s intid=%u ms=%llu polls=%u spurious=%u masked=%u unarmed=%u "
             "cpu_off_fail=%u rc=%d wake_after=%u",
             gStage, gSleeping, gWillSleep, gPoweredOn, st.entries, st.phase, st.entries ? wokeBy(st.last_reason) : "-", st.last_intid,
             counterMs(st.asleep_ticks), armcpu_sleep_polls, st.spurious, st.masked, st.unarmed, st.cpu_off_failures,
             armcpu_sleep_last_cpu_off_rc, gStage == 2 ? armcpu_sleep_wake_after(0, 0u) : 0u);
}
