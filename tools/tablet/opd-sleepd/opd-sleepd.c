// SPDX-License-Identifier: BSD-2-Clause-Patent
// opd-sleepd: puts the OPPO Pad Mini (OPD2515) to sleep some seconds after its screen went off, unless something on it still needs it awake.
//
// The power key and the cover turn the panel off below macOS, which goes on believing that its display is lit and would never sleep by
// itself. This daemon waits inside the kernel (kern.opd2515.screen_wait, no polling) for the screen to change, looks who holds a power
// assertion (music, a download, caffeinate, ...) and otherwise calls IOPMSleepSystem.
//
//   opd-sleepd [-g seconds] [-r seconds] [-a] [-n]
//     -g  grace after the screen went off or after a wake with the screen still off (10)     -r  look again this often while something is busy (30)
//     -a  also on external power (without it only on battery)                                -n  only say what would happen
// Build on the tablet: clang -O2 -Wall -o opd-sleepd opd-sleepd.c -framework IOKit -framework CoreFoundation
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/ps/IOPSKeys.h>
#include <IOKit/ps/IOPowerSources.h>
#include <IOKit/pwr_mgt/IOPMLib.h>
#include <errno.h>
#include <libproc.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

static void say(const char *what, const char *detail) {
    static char last[256];
    char line[256];
    snprintf(line, sizeof(line), "%s%s%s", what, detail[0] ? ": " : "", detail);
    if (strcmp(line, last) == 0) return;   // the log only gets changes
    strlcpy(last, line, sizeof(last));
    char at[32];
    const time_t now = time(NULL);
    struct tm tm;
    strftime(at, sizeof(at), "%m-%d %H:%M:%S", localtime_r(&now, &tm));
    printf("%s %s\n", at, line);
    fflush(stdout);
    if (ftello(stdout) > 512 * 1024) { rewind(stdout); (void)ftruncate(fileno(stdout), 0); }
}

// Returns the screen's state (bit 0 = off), after waiting up to ms for another one than `seen`; 0 on an old kernel.
static int screenWait(uint32_t seen, uint32_t ms, uint32_t *now) {
    uint32_t ask[2] = {seen, ms};
    size_t len = sizeof(*now);
    return sysctlbyname("kern.opd2515.screen_wait", now, &len, ask, sizeof(ask));
}

static int onBattery(void) {
    CFTypeRef info = IOPSCopyPowerSourcesInfo();
    if (!info) return 0;
    CFStringRef type = IOPSGetProvidingPowerSourceType(info);
    const int battery = type && CFEqual(type, CFSTR(kIOPMBatteryPowerKey));
    CFRelease(info);
    return battery;
}

// The first process that needs the system awake, as text; 0 = nobody. powerd's own assertion for the "lit" display does not count.
static int busy(char *who, size_t size) {
    CFDictionaryRef all = NULL;
    if (IOPMCopyAssertionsByProcess(&all) != kIOReturnSuccess) { strlcpy(who, "no answer from powerd", size); return 1; }
    if (!all) return 0;
    int found = 0;
    const CFIndex n = CFDictionaryGetCount(all);
    const void **pids = calloc((size_t)n + 1, sizeof(*pids)), **lists = calloc((size_t)n + 1, sizeof(*lists));
    if (pids && lists) CFDictionaryGetKeysAndValues(all, pids, lists);
    for (CFIndex i = 0; pids && lists && i < n && !found; ++i) {
        int pid = 0;
        CFNumberGetValue(pids[i], kCFNumberIntType, &pid);
        for (CFIndex k = 0; k < CFArrayGetCount(lists[i]) && !found; ++k) {
            CFDictionaryRef a = CFArrayGetValueAtIndex(lists[i], k);
            CFStringRef type = CFDictionaryGetValue(a, kIOPMAssertionTypeKey), name = CFDictionaryGetValue(a, kIOPMAssertionNameKey);
            CFNumberRef level = CFDictionaryGetValue(a, kIOPMAssertionLevelKey);
            int on = 0;
            if (level) CFNumberGetValue(level, kCFNumberIntType, &on);
            if (!type || !on) continue;
            if (!CFEqual(type, CFSTR("PreventUserIdleSystemSleep")) && !CFEqual(type, CFSTR("NoIdleSleepAssertion")) && !CFEqual(type, CFSTR("PreventSystemSleep"))) continue;
            char proc[64] = "?", text[128] = "";
            proc_name(pid, proc, sizeof(proc));
            if (name) CFStringGetCString(name, text, sizeof(text), kCFStringEncodingUTF8);
            if (strcmp(proc, "powerd") == 0 && strstr(text, "display is on")) continue;
            snprintf(who, size, "%s (%d) %s", proc, pid, text);
            found = 1;
        }
    }
    free(pids);
    free(lists);
    CFRelease(all);
    return found;
}

int main(int argc, char **argv) {
    uint32_t grace = 10, again = 30, state = 0;
    int ac = 0, dry = 0, c;
    while ((c = getopt(argc, argv, "g:r:an")) != -1) {
        if (c == 'g') grace = (uint32_t)atoi(optarg);
        else if (c == 'r') again = (uint32_t)atoi(optarg);
        else if (c == 'a') ac = 1;
        else if (c == 'n') dry = 1;
        else return 2;
    }
    if (grace < 3 || grace > 3600) grace = 10;
    if (again < 5 || again > 3600) again = 30;
    if (screenWait(~0u, 1, &state) != 0) { perror("kern.opd2515.screen_wait"); sleep(60); return 1; }
    io_connect_t pm = IOPMFindPowerManagement(MACH_PORT_NULL);
    if (!pm) { fprintf(stderr, "no power management\n"); return 1; }
    say("started", dry ? "dry run" : "");
    for (;;) {
        if (!(state & 1u)) {   // lit: wait for as long as it takes
            if (screenWait(state, 0, &state) != 0 && errno != EINTR) { perror("screen_wait"); return 1; }
            continue;
        }
        const uint32_t dark = state;
        uint32_t wait = grace;
        while (state == dark) {
            if (screenWait(dark, wait * 1000u, &state) != 0 && errno != EINTR) { perror("screen_wait"); return 1; }
            if (state != dark) break;
            char who[224];
            wait = again;
            if (!ac && !onBattery()) { say("stays awake", "external power"); continue; }
            if (busy(who, sizeof(who))) { say("stays awake", who); continue; }
            if (dry) { say("would sleep", ""); continue; }
            say("sleep", "");
            const IOReturn rc = IOPMSleepSystem(pm);
            if (rc != kIOReturnSuccess) { snprintf(who, sizeof(who), "0x%x", rc); say("refused", who); continue; }
            sleep(5);   // the call returns before the system is down; the clock of this wait stands still while it sleeps
            say("awake again", "");
            wait = grace;
        }
    }
}
