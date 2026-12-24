// SPDX-License-Identifier: BSD-2-Clause-Patent
// Read-only checks shared by the daemon and the foreground Aqua agent.
#pragma once
#include "Opd2515IdleDisplayProto.h"
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>

#ifdef __APPLE__
#include <CoreFoundation/CFNumber.h>
#include <IOKit/IOKitLib.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>
#endif

namespace opd_idle {
#ifdef __APPLE__
constexpr const char *kNotification = "org.unixnu.opdunlock.idle-lock";
inline uint64_t uptimeMs() {
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000000;
}

inline bool readIdle(uint64_t &seconds) {
    io_service_t hid = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("IOHIDSystem"));
    if (!hid) return false;
    CFTypeRef value = IORegistryEntryCreateCFProperty(hid, CFSTR("HIDIdleTime"), nullptr, 0);
    IOObjectRelease(hid);
    if (!value) return false;
    int64_t ns = 0;
    const auto number = static_cast<CFNumberRef>(value);
    bool valid = CFGetTypeID(value) == CFNumberGetTypeID() && !CFNumberIsFloatType(number) &&
        CFNumberGetValue(number, kCFNumberSInt64Type, &ns) && ns >= 0;
    CFRelease(value);
    if (valid) seconds = static_cast<uint64_t>(ns) / NSEC_PER_SEC;
    return valid;
}
#endif

// The reader returns zero on success or an errno value on failure.
template <typename Read, typename Delay>
inline bool readHardwareWith(Hardware &out, Read read, Delay delay) {
    char status[768]{};
    size_t len = sizeof(status);
    int err = read(status, &len);
    if (err == EBUSY) {
        // Older kernels reject overlapping daemon and UI reads. Retry once.
        delay();
        memset(status, 0, sizeof(status));
        len = sizeof(status);
        err = read(status, &len);
    }
    if (err || !len || len > sizeof(status) || status[len - 1] != 0) return false;
    unsigned mode, off, dp, cam, lpm, busy;
    Hardware h{};
    if (sscanf(status,
            "enable=%u screenOff=%u epoch=%" SCNu64 " lastWakeAge=%" SCNu64 " dpActive=%u camActive=%u "
            "lpm=%u inputBusy=%u activity=%" SCNu64 " modeToken=%" SCNu64 " inputAge=%" SCNu64,
            &mode, &off, &h.epoch, &h.wakeAge, &dp, &cam, &lpm, &busy,
            &h.activity, &h.modeToken, &h.inputAge) != 11 ||
        mode != h.mode() || mode > 2 || (off | dp | cam | lpm | busy) > 1) return false;
    h.screenOff = off;
    h.dp = dp;
    h.camera = cam;
    h.lpm = lpm;
    h.inputBusy = busy;
    out = h;
    return true;
}

#ifdef __APPLE__
inline bool readHardware(Hardware &out) {
    return readHardwareWith(out, [](char *buf, size_t *len) {
        return sysctlbyname("kern.opd2515.idle_display_status", buf, len, nullptr, 0) ? errno : 0;
    }, [] { usleep(1000); });
}
#endif
} // namespace opd_idle
