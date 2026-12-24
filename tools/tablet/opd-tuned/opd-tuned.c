// SPDX-License-Identifier: BSD-2-Clause-Patent
// opd-tuned: keeps the tablet's hardware settings. It waits for notifications and never polls.
//
//  - Energy mode. macOS keeps it (System Settings > Battery: Automatic, Low Power, High Power, for the battery and for the adapter); this passes the
//    one in force on to the driver as kern.opd2515.power_mode: 0 = the stock system's clocks, 1 = saver, 2 = free. The control centre may ask for
//    another mode (OPD_ENERGY_NOTE); that is handed to pmset, so there is only one place that remembers it.
//  - Everything in the table below: read from the settings file, set after a start and whenever the control centre has changed the file. A start of
//    this program sends all of it once, also the stock values: the driver may still have what an earlier run has set.
//
// Build on the tablet: clang -O2 -Wall -o opd-tuned opd-tuned.c -framework CoreFoundation -framework IOKit
#include "opd-settings.h"

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/ps/IOPSKeys.h>
#include <IOKit/ps/IOPowerSources.h>
#include <IOKit/pwr_mgt/IOPMLib.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <notify.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <spawn.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/sysctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

// How a value is set: "name=%d" is a sysctl, anything else a line for the driver's console; several with ';'. `zero`: for the value 0 if that differs.
typedef struct { const char *key; long lo, hi, stock; const char *set, *zero; } Knob;
static const Knob knobs[] = {
    { "charge.mode",     0, 1, 0,    "kern.opd2515.charge_mode=%ld", NULL },
    { "charge.limit",    0, 95, 0,   "kern.opd2515.charge_limit=%ld", NULL },
    { "charge.gap",      0, 30, 0,   "s6 tune charge.gap %ld", NULL },     // percent below the limit where charging starts again, 0 = 5
    { "charge.current",  0, 61, 61,  "kern.opd2515_fastchg=%ld", NULL },   // 100 mA on the cable, 0 = no fast charging
    { "charge.bypass",   0, 1, 0,    "s6 tune charge.bypass %ld", NULL },
    { "gpu.max",         0, 1225, 0, "gpu cap %ld", NULL },
    { "gpu.min",         0, 1225, 0, "s6 tune gpu.min %ld", NULL },
    { "gpu.temp",        0, 98, 0,   "s6 tune gpu.temp %ld", NULL },
    { "gpu.mem",         0, 2, 0,    "s6 tune gpu.mem %ld", NULL },        // memory clock with the GPU: 0 less in the saver mode, 1 less, 2 stock
    { "cpu.max0",        0, 3801, 0, "s6 tune cpu.max0 %ld", NULL },
    { "cpu.max1",        0, 3801, 0, "s6 tune cpu.max1 %ld", NULL },
    { "cpu.min",         0, 2400, 0, "s6 tune cpu.min %ld", NULL },
    { "cpu.hold",        0, 3300, 0, "s6 tune cpu.hold %ld", NULL },
    { "cpu.holdms",      0, 600000, 0, "s6 tune cpu.holdms %ld", NULL },
    { "cpu.wall",        0, 105, 0,  "s6 tune cpu.wall %ld", NULL },       // before cpu.temp: above 93 that one needs it
    { "cpu.temp",        0, 101, 0,  "s6 tune cpu.temp %ld", NULL },
    { "cpu.off",         0, 125, 0,  "s6 tune cpu.off %ld", NULL },        // where the tablet switches itself off, 0 = 120 C
    { "case.more",       0, 5, 0,    "s6 tune case.more %ld", NULL },      // C the case may get hotter before it slows the tablet down
    { "cpu.ahead",       0, 1, 0,    "s6 tune cpu.ahead %ld", NULL },
    { "cpu.ramp",        0, 160, 0,  "s6 tune cpu.ramp %ld", NULL },
    { "cpu.bg",          0, 3322, 0, "s6 tune cpu.bg %ld", NULL },
    { "cpu.busymid",     0, 1, 0,    "s6 tune cpu.busymid %ld", NULL },
    { "memory.high",     0, 1, 0,    "s6 tune mem.high %ld", NULL },
    { "screen.boost",    0, 1, 0,    "s6 tune screen.boost %ld", NULL },
    { "screen.dim",      0, 100, 0,  "s6 tune screen.dim %ld", NULL },
    { "memory.auto",     0, 1, 1,    "kern.opd2515.ddr_auto=%ld", NULL },
    { "screen.still",    0, 1, 1,    "dpu idle rate 60;dpu idle refresh 10", "dpu idle off" },
    { "screen.auto",     0, 1, 0,    "kern.opd2515.als_enable=%ld", NULL },
    { "cover",           0, 1, 1,    "kern.opd2515.hall_enable=%ld", NULL },
    { "sound.rest",      0, 1, 1,    "rproc audio rest %ld", NULL },
    { "wifi.saver",      0, 1, 1,    "s6 wifi ps on", "s6 wifi ps off" },
    { "wifi.band",       0, 1, 0,    "s6 tune wifi.band %ld", NULL },      // 0 rather 5 GHz, 1 rather 2.4 GHz
    { "mic.gain",        0, 30, 0,   "s6 tune mic.gain %ld", NULL },       // dB, 0 = 18
    { "sleep.depth",     1, 3, 3,    "kern.opd2515.sleep_depth=%ld", NULL },
    { "sleep.bluetooth", 0, 1, 1,    "bt rest 2", "bt rest 0" },
};
enum { kKnobs = sizeof(knobs) / sizeof(knobs[0]) };
static long now[kKnobs];
static bool sent[kKnobs];   // the driver has it: it was sent since this program began, and taken

// The driver starts with the stock values and its parts come up during the first minute and a half. After that it may have anything, for example
// what an earlier run of this program has set: then everything is sent, stock or not.
enum { kSettledS = 120 };
static long settlesIn(void) {
    struct timespec up;
    if (clock_gettime(CLOCK_MONOTONIC, &up) != 0) return 0;   // counts since the start of the system, also while it sleeps
    return up.tv_sec >= kSettledS ? 0 : kSettledS - (long)up.tv_sec;
}

static void say(const char *what, long value, const char *result) {
    char at[32];
    const time_t t = time(NULL);
    struct tm tm;
    strftime(at, sizeof(at), "%m-%d %H:%M:%S", localtime_r(&t, &tm));
    printf("%s %s %ld%s\n", at, what, value, result);
    fflush(stdout);
}

static int setOne(const char *what, long value) {
    char line[128];
    snprintf(line, sizeof(line), what, value);
    char *eq = strchr(line, '=');
    if (!eq) return sysctlbyname("kern.opd2515.cmd", NULL, NULL, line, strlen(line));
    *eq = 0;
    int32_t v = (int32_t)strtol(eq + 1, NULL, 10);
    return sysctlbyname(line, NULL, NULL, &v, sizeof(v));
}

static int setAll(const Knob *k, long value) {
    char all[160];
    strlcpy(all, value == 0 && k->zero ? k->zero : k->set, sizeof(all));
    int rc = 0;
    char *rest = all;
    for (char *one; (one = strsep(&rest, ";"));) if (setOne(one, value) != 0) rc = -1;
    return rc;
}

// ---- The screen's colour temperature: the user's own setting or Night Shift, whichever is warmer ----
// WindowServer has no way to this panel's colour matrix, so Night Shift changed nothing on the screen. CoreBrightness still keeps its switch, its
// schedule and its strength; the driver does the rest.
typedef struct { bool active, on, sunSchedule; int mode; struct { int fromH, fromM, toH, toM; } schedule; unsigned long long disable; bool available; } NightShift;
enum { kNeutralK = 6900, kWarmestK = 2600 };
static id night;
static dispatch_source_t nightLook;   // runs only while Night Shift is on: its strength changes without a word
static long ownK;

static long nightShiftK(void) {
    NightShift st = { 0 };
    float k = 0;
    if (!night || !((BOOL (*)(id, SEL, void *))objc_msgSend)(night, sel_registerName("getBlueLightStatus:"), &st) || !st.on) return 0;
    if (!((BOOL (*)(id, SEL, float *))objc_msgSend)(night, sel_registerName("getCCT:"), &k)) return 0;
    return k < kWarmestK ? kWarmestK : k > kNeutralK ? 0 : (long)k;
}

static void colour(void) {
    static long shown = kNeutralK;
    static bool sure = false;   // sent since this program began
    const long other = nightShiftK();
    static bool looking = false;
    if (nightLook && looking != (other != 0)) {
        looking = other != 0;
        if (looking) dispatch_resume(nightLook); else dispatch_suspend(nightLook);
    }
    long want = ownK ? ownK : kNeutralK;
    if (other && other < want) want = other;
    if (!opdMustSend(want, shown, sure, settlesIn() == 0, kNeutralK)) return;
    const long from = shown;
    sure = true;
    for (int i = want == shown ? 25 : 1; i <= 25; ++i) {   // about a second, without a jump
        const long k = from + (want - from) * i / 25;
        if (setOne("s6 tune screen.kelvin %ld", k >= kNeutralK ? 0 : k) != 0) { say("screen.kelvin", want, ": REFUSED, not in force"); shown = want; return; }
        usleep(40000);
    }
    if (want != shown) say(other && want == other ? "Night Shift, screen.kelvin" : "screen.kelvin", want == kNeutralK ? 0 : want, "");
    shown = want;
}

static void followNightShift(dispatch_queue_t q) {
    if (!dlopen("/System/Library/PrivateFrameworks/CoreBrightness.framework/CoreBrightness", RTLD_LAZY)) return;
    const Class c = objc_getClass("CBBlueLightClient");
    if (!c || !class_getInstanceMethod(c, sel_registerName("getBlueLightStatus:")) || !class_getInstanceMethod(c, sel_registerName("getCCT:")) ||
        !class_getInstanceMethod(c, sel_registerName("setStatusNotificationBlock:"))) return;
    night = ((id (*)(Class, SEL))objc_msgSend)(c, sel_registerName("new"));
    if (!night) return;
    nightLook = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, q);
    dispatch_source_set_timer(nightLook, DISPATCH_TIME_NOW, 3 * NSEC_PER_SEC, NSEC_PER_SEC);
    dispatch_source_set_event_handler(nightLook, ^{ colour(); });
    ((void (*)(id, SEL, void (^)(void)))objc_msgSend)(night, sel_registerName("setStatusNotificationBlock:"), ^{ dispatch_async(q, ^{ colour(); }); });
}

static void settings(void) {
    static char text[4096];
    opdSettingsRead(text, sizeof(text));
    ownK = opdSetting(text, "screen.kelvin", 0, kNeutralK, 0);
    if (ownK && ownK < kWarmestK) ownK = kWarmestK;
    colour();
    const bool settled = settlesIn() == 0;
    for (int i = 0; i < kKnobs; ++i) {
        const long want = opdSetting(text, knobs[i].key, knobs[i].lo, knobs[i].hi, knobs[i].stock);
        if (!opdMustSend(want, now[i], sent[i], settled, knobs[i].stock)) continue;
        const bool again = want == now[i];
        const int rc = setAll(&knobs[i], want);
        if (rc != 0 || !again || want != knobs[i].stock) say(knobs[i].key, want, rc == 0 ? "" : ": REFUSED, not in force");
        now[i] = want;
        sent[i] = rc == 0;   // a refused value is tried again at the next change of any setting
    }
    // opd-chime reads this preference, in the user's session and on the login window
    const long sound = opdSetting(text, "charge.sound", 0, 1, 1);
    static long told = -1;
    if (sound != told) {
        CFPreferencesSetValue(CFSTR("off"), sound ? NULL : kCFBooleanTrue, CFSTR("org.unixnu.opd-chime"), kCFPreferencesAnyUser, kCFPreferencesCurrentHost);
        CFPreferencesSynchronize(CFSTR("org.unixnu.opd-chime"), kCFPreferencesAnyUser, kCFPreferencesCurrentHost);
        told = sound;
    }
}

extern CFDictionaryRef IOPMCopyActivePMPreferences(void);
static void energy(void) {
    static int told = -1;
    int mode = 0, ac = 1;
    CFTypeRef info = IOPSCopyPowerSourcesInfo();
    if (info) {
        CFStringRef type = IOPSGetProvidingPowerSourceType(info);
        ac = !type || !CFEqual(type, CFSTR(kIOPMBatteryPowerKey));
        CFRelease(info);
    }
    CFDictionaryRef all = IOPMCopyActivePMPreferences();
    if (!all) return;
    CFDictionaryRef one = CFDictionaryGetValue(all, ac ? CFSTR(kIOPMACPowerKey) : CFSTR(kIOPMBatteryPowerKey));
    CFNumberRef v = one ? CFDictionaryGetValue(one, CFSTR("LowPowerMode")) : NULL;   // 0 automatic, 1 low, 2 high
    if (v) CFNumberGetValue(v, kCFNumberIntType, &mode);
    CFRelease(all);
    if (mode < 0 || mode > 2) mode = 0;
    if (mode == told) return;
    int32_t m = mode;
    const int rc = sysctlbyname("kern.opd2515.power_mode", NULL, NULL, &m, sizeof(m));
    say(ac ? "energy mode, adapter:" : "energy mode, battery:", mode, rc == 0 ? "" : ": this kernel has no modes");
    told = mode;
}

static void ask(uint64_t state) {
    const unsigned mode = state & 15u;
    if ((state & ~0x13fULL) != 0 || (state & 0x100u) == 0 || mode > 2u) return;
    const char digit[2] = { (char)('0' + mode), 0 };
    char *argv[] = { "pmset", (state & 0x20u) ? "-a" : (state & 0x10u) ? "-c" : "-b", "powermode", (char *)(uintptr_t)digit, NULL }, *env[] = { NULL };
    pid_t pid = 0;
    int st = 0;
    if (posix_spawn(&pid, "/usr/bin/pmset", NULL, NULL, argv, env) == 0) while (waitpid(pid, &st, 0) < 0 && errno == EINTR) {}
    say((state & 0x20u) ? "asked for energy mode, both:" : (state & 0x10u) ? "asked for energy mode, adapter:" : "asked for energy mode, battery:", mode, st == 0 ? "" : ": pmset refused");
    energy();
}

int main(void) {
    dispatch_queue_t q = dispatch_queue_create("org.unixnu.opd-tuned", DISPATCH_QUEUE_SERIAL);
    for (int i = 0; i < kKnobs; ++i) now[i] = knobs[i].stock;   // the driver starts with these
    int t[5];
    notify_register_dispatch(OPD_SETTINGS_NOTE, &t[0], q, ^(int x) { (void)x; settings(); });
    notify_register_dispatch(OPD_ENERGY_NOTE, &t[1], q, ^(int x) { uint64_t s = 0; if (notify_get_state(x, &s) == NOTIFY_STATUS_OK) ask(s); });
    static const char *const kEnergy[3] = { "com.apple.system.lowpowermode", "com.apple.system.highpowermode", "com.apple.system.powersources.source" };
    for (int i = 0; i < 3; ++i) notify_register_dispatch(kEnergy[i], &t[2 + i], q, ^(int x) { (void)x; energy(); });
    dispatch_async(q, ^{ followNightShift(q); settings(); energy(); });
    const long wait = settlesIn();
    if (wait > 0) dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (wait + 1) * (int64_t)NSEC_PER_SEC), q, ^{ settings(); });
    dispatch_main();
}
