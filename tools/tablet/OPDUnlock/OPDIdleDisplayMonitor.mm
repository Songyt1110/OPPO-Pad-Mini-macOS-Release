// SPDX-License-Identifier: BSD-2-Clause-Patent
// Policy I/O runs on one private serial queue, independent of auth and the vault.
#import <Foundation/Foundation.h>
#import <ApplicationServices/ApplicationServices.h>
#import <IOKit/IOKitLib.h>
#import <IOKit/ps/IOPowerSources.h>
#import <IOKit/pwr_mgt/IOPMLib.h>
#import <ServiceManagement/ServiceManagement.h>
#import <SystemConfiguration/SystemConfiguration.h>
#include <dlfcn.h>
#include <libproc.h>
#include <mutex>
#include <notify.h>
#include <os/log.h>

#include "OPDIdleDisplayMonitor.h"
#include "OPDIdleDisplayStatus.h"
#include "OPDIdleDisplayPreferences.h"
#include "OPDUnlockSystem.h"

namespace {
using namespace opd_idle;
constexpr char kUI[] = "/Applications/OPDTouchControl.app/Contents/MacOS/OPDTouchControl";
constexpr char kEnable[] = "kern.opd2515.idle_display_enable";
constexpr char kAwake[] = "/usr/bin/caffeinate";

bool integer(id value) {
    return [value isKindOfClass:NSNumber.class] &&
        CFGetTypeID((__bridge CFTypeRef)value) == CFNumberGetTypeID() &&
        !CFNumberIsFloatType((__bridge CFNumberRef)value);
}

Preference setting(id prefs, NSString *key) {
    NSDictionary *profile = prefs[key];
    if (![profile isKindOfClass:NSDictionary.class]) return {};
    id value = profile[@"Display Sleep Timer"];
    return integer(value) ? Preference{true, [value longLongValue]} : Preference{};
}

uint64_t readTimeout(Supply &supply) {
    supply = Supply::Unknown;
    static auto copyPrefs = reinterpret_cast<CFDictionaryRef (*)()>(
        dlsym(RTLD_DEFAULT, "IOPMCopyActivePMPreferences"));
    if (!copyPrefs) return UINT64_MAX;
    NSDictionary *prefs = CFBridgingRelease(copyPrefs());
    if (![prefs isKindOfClass:NSDictionary.class]) return UINT64_MAX;
    CFTypeRef info = IOPSCopyPowerSourcesInfo();
    if (!info) return UINT64_MAX;
    CFStringRef source = IOPSGetProvidingPowerSourceType(info);
    if (source && CFEqual(source, CFSTR("Battery Power"))) supply = Supply::Battery;
    else if (source && CFEqual(source, CFSTR("AC Power"))) supply = Supply::AC;
    CFRelease(info);
    return timeoutSec(supply, setting(prefs, @"Battery Power"), setting(prefs, @"AC Power"));
}

id property(io_registry_entry_t entry, CFStringRef key) {
    return CFBridgingRelease(IORegistryEntryCreateCFProperty(entry, key, nullptr, 0));
}

Identity process(pid_t pid, uid_t uid, const char *path) {
    proc_bsdinfo info{};
    char actual[PROC_PIDPATHINFO_MAXSIZE]{};
    if (pid <= 0 || proc_pidinfo(pid, PROC_PIDTBSDINFO, 0, &info, sizeof(info)) != sizeof(info) ||
        info.pbi_uid != uid || info.pbi_ruid != uid || info.pbi_status == SZOMB ||
        proc_pidpath(pid, actual, sizeof(actual)) <= 0 || strcmp(path, actual)) return {};
    return {pid, info.pbi_start_tvsec * 1000000 + info.pbi_start_tvusec};
}

AwakeJob awakeJob() {
    // This compatibility API reports the system job's actual running PID.
    // Missing metadata never grants an exemption.
    NSString *label = @"org.unixnu.desktop-awake";
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
    NSDictionary *job = CFBridgingRelease(SMJobCopyDictionary(kSMDomainSystemLaunchd,
                                                            (__bridge CFStringRef)label));
#pragma clang diagnostic pop
    if (!job) return {JobState::Absent, {}};
    if (![job isKindOfClass:NSDictionary.class] || ![label isEqual:job[@"Label"]] ||
        ![@(kAwake) isEqual:job[@"Program"]] ||
        ![(@[@(kAwake), @"-d", @"-i", @"-s"]) isEqual:job[@"ProgramArguments"]]) return {};
    NSNumber *pid = job[@"PID"];
    if (!integer(pid) || pid.longLongValue <= 0 || pid.longLongValue > INT_MAX) return {};
    const Identity identity = process(pid.intValue, 0, kAwake);
    if (!identity.birth) return {};
    return {JobState::Verified, identity};
}

bool assertionsClear(AwakeJob job, NSDictionary *snapshot) {
    if (![snapshot isKindOfClass:NSDictionary.class]) return false;
    DisplayAssertions assertions{job};
    for (NSNumber *pid in snapshot) {
        NSArray *list = snapshot[pid];
        if (!integer(pid) || pid.longLongValue <= 0 || pid.longLongValue > INT_MAX ||
            ![list isKindOfClass:NSArray.class]) return false;
        for (NSDictionary *record in list) {
            if (![record isKindOfClass:NSDictionary.class]) return false;
            NSString *type = record[@"AssertType"], *actual = record[@"AssertionTrueType"];
            NSNumber *level = record[@"AssertLevel"], *owner = record[@"AssertPID"];
            if (!integer(owner) || ![owner isEqual:pid] || !integer(level) ||
                (level.longLongValue != 0 && level.longLongValue != 255) ||
                (type && (![type isKindOfClass:NSString.class] || !type.length || !type.UTF8String)) ||
                (actual && (![actual isKindOfClass:NSString.class] || !actual.length || !actual.UTF8String)))
                return false;
            assertions.add(pid.intValue, level.intValue, type.UTF8String, actual.UTF8String);
            if (assertions.blocked) return false;
        }
    }
    return assertions.clear();
}

bool readAssertions(AwakeJob &job) {
    const AwakeJob current = awakeJob();
    if (current.state == JobState::Unknown ||
        (job.state != JobState::Unknown && !job.matches(current))) return false;
    CFDictionaryRef snapshot = nullptr;
    IOReturn result = IOPMCopyAssertionsByProcess(&snapshot);
    NSDictionary *records = CFBridgingRelease(snapshot);
    if (result != kIOReturnSuccess || !assertionsClear(current, records) ||
        !current.matches(awakeJob())) return false;
    job = current;
    return true;
}

struct Owner {
    uint32_t uid, audit;
};

bool flag(NSNumber *value) {
    return [value isKindOfClass:NSNumber.class] && ([value isEqual:@0] || [value isEqual:@1]);
}

bool validId(NSNumber *value) {
    return integer(value) && value.longLongValue >= 0 && value.unsignedLongLongValue < UINT32_MAX;
}

// Use the console list rather than the daemon's own (system) session.
// Unknown handoff states can never be used as positive lock evidence.
Session readConsole(Owner original, Owner &current) {
    io_registry_entry_t root = IORegistryGetRootEntry(kIOMainPortDefault);
    if (!root) return Session::Unknown;
    NSNumber *locked = property(root, CFSTR("IOConsoleLocked"));
    NSArray *users = property(root, CFSTR("IOConsoleUsers"));
    IOObjectRelease(root);
    if (!flag(locked) || ![users isKindOfClass:NSArray.class])
        return Session::Unknown;
    uid_t uid = UINT32_MAX;
    NSString *name = CFBridgingRelease(SCDynamicStoreCopyConsoleUser(nullptr, &uid, nullptr));
    bool login = [name isEqual:@"loginwindow"];
    if (name && !login && original.uid && uid != original.uid) return Session::Other;

    NSDictionary *match = nil, *background = nil;
    bool ambiguous = false;
    unsigned foreground = 0;
    for (NSDictionary *u in users) {
        if (![u isKindOfClass:NSDictionary.class]) return Session::Unknown;
        NSNumber *on = u[@"kCGSSessionOnConsoleKey"], *user = u[@"kCGSSessionUserIDKey"];
        NSNumber *audit = u[@"kCGSSessionAuditIDKey"];
        if (!flag(on) || !validId(user) || (user.unsignedIntValue && !validId(audit)) ||
            (u[@"kCGSessionLoginDoneKey"] && !flag(u[@"kCGSessionLoginDoneKey"])) ||
            (u[@"CGSSessionScreenIsLocked"] && !flag(u[@"CGSSessionScreenIsLocked"])))
            return Session::Unknown;
        if (on.boolValue) {
            if (++foreground > 1) return Session::Other;
            if (!user.unsignedIntValue && ![u[@"kCGSessionLoginDoneKey"] boolValue]) {
                login = true;
                continue;
            }
            if (original.uid && (user.unsignedIntValue != original.uid ||
                                 audit.unsignedIntValue != original.audit)) return Session::Other;
        }
        // At loginwindow there may be no foreground user to match. A fresh
        // poll can infer the locked owner only from a single logged-in session.
        if (!original.uid && !on.boolValue && user.unsignedIntValue &&
            [u[@"kCGSessionLoginDoneKey"] boolValue]) {
            if (background) ambiguous = true;
            background = u;
        }
        if (original.uid ? (user.unsignedIntValue == original.uid &&
                            audit.unsignedIntValue == original.audit) : on.boolValue) {
            if (match || !validId(audit)) return Session::Unknown;
            match = u;
        }
    }
    if (!match && login && !ambiguous) match = background;
    if (!match) return Session::Unknown;
    current = {[match[@"kCGSSessionUserIDKey"] unsignedIntValue],
               [match[@"kCGSSessionAuditIDKey"] unsignedIntValue]};
    const bool on = [match[@"kCGSSessionOnConsoleKey"] boolValue];
    if ((on && (!name || uid != current.uid || login)) ||
        (!on && name && ![name isEqual:@"loginwindow"])) return Session::Transition;
    Console c{current.uid, current.audit, [match[@"kCGSessionLoginDoneKey"] boolValue], on,
              [match[@"CGSSessionScreenIsLocked"] boolValue], locked.boolValue, login, false};
    return classify(c, original.uid, original.audit);
}

struct Intent {
    Owner owner;
    Request request;
    Identity claimant;
};
// No PM calls, sleeps, or authentication operations under this mutex.
std::mutex gIntentLock;
Intent gIntent{};

void publish(Intent intent) {
    std::lock_guard<std::mutex> guard(gIntentLock);
    gIntent = intent;
}

Identity claimant() {
    std::lock_guard<std::mutex> guard(gIntentLock);
    return gIntent.claimant;
}

void report(const char *reason, const Sample &s) {
    static uint64_t last = 0;
    if (last && s.nowMs - last < 60000) return;
    last = s.nowMs;
    os_log_error(OS_LOG_DEFAULT, "[idle] %{public}s mode=%u epoch=%llu session=%d",
                 reason, s.hw.mode(), s.hw.epoch, static_cast<int>(s.session));
}

// Serialize settings changes with poll() so it never acts on an uncommitted
// enable. Status readers only wait for the short file/sysctl transaction.
dispatch_queue_t gQueue;
std::mutex gModeLock;
int gSavedMode = kDefaultMode;
int gRestoreMode = -1;

int readMode() {
    int mode = -1;
    size_t size = sizeof(mode);
    if (sysctlbyname(kEnable, &mode, &size, nullptr, 0) || size != sizeof(mode) ||
        mode < 0 || mode > 2) return -1;
    return mode;
}

bool writeMode(int mode) {
    return sysctlbyname(kEnable, nullptr, nullptr, &mode, sizeof(mode)) == 0;
}

// Retry only a failed startup write (e.g. late sysctl registration) or
// rollback. After success, keep manual sysctl / btn debug changes intact.
bool restoreMode() {
    std::lock_guard<std::mutex> guard(gModeLock);
    if (gRestoreMode < 0) return true;
    if (!writeMode(gRestoreMode)) return false;
    gRestoreMode = -1;
    return true;
}

const char *commitMode(int mode) {
    using namespace opd_unlock_sys;
    std::lock_guard<std::mutex> guard(gModeLock);
    const int previous = readMode();
    if (previous < 0 || !writeMode(mode)) return "idle_display_write_failed";
    if (!writeTextFileAtomic(kIdleDisplayPath, encodePreference(mode), 0600)) {
        if (!writeMode(previous)) {
            gRestoreMode = previous;
            os_log_error(OS_LOG_DEFAULT, "[idle] rollback failed, suspending monitor until restored");
            return "idle_display_restore_pending";
        }
        return "idle_display_save_failed";
    }
    gSavedMode = mode;
    gRestoreMode = -1;
    return nullptr;
}

struct Monitor {
    Policy policy;
    Owner owner{};
    AwakeJob job{};

    // One fresh sample per timer fire, including the final post-confirmation pass.
    PollInterval poll() {
        Sample s{};
        const int mode = restoreMode() ? readMode() : -1;
        if (mode <= 0) {
            if (policy.confirming()) publish({});
            policy.stop(State::DISABLED);
            if (mode < 0) return {5000, 500};
            return nextPoll(false, s);
        }
        const bool pending = policy.confirming();
        if (!pending) job = {};
        s.nowMs = uptimeMs();
        if (!readHardware(s.hw) || s.hw.mode() != static_cast<unsigned>(mode)) {
            if (pending) publish({});
            policy.stop(State::BLOCKED);
            report("status unavailable", s);
            return {2000, 200};
        }
        Owner current{};
        if (!s.hw.screenOff) {
            s.timeout = readTimeout(s.supply);
            s.clear = readIdle(s.hidIdle);
            if (s.clear && s.timeout && s.timeout != UINT64_MAX && s.idleSeconds() >= s.timeout &&
                guardHardware(s.hw) == Reject::None) {
                s.clear = readAssertions(job);
            }
            s.session = readConsole(pending ? owner : Owner{}, current);
            if (pending) {
                Identity ui = claimant();
                s.uiClaimed = ui.birth != 0;
                if (s.uiClaimed && !sameJob(ui, process(ui.pid, owner.uid, kUI))) s.clear = false;
            }
        }
        const uint64_t now = uptimeMs();
        // Bound sample staleness independently of the kernel queue TTL.
        if (now - s.nowMs >= 500) s.clear = false;
        s.nowMs = now;
        const Action action = policy.step(s);
        if (pending && !policy.confirming()) publish({});
        if (action == Action::WouldOff) {
            os_log(OS_LOG_DEFAULT, "[idle] WOULD_OFF epoch=%llu idle=%llu wake=%llu timeout=%llu supply=%d",
                   s.hw.epoch, s.hidIdle, s.hw.wakeAge, s.timeout, static_cast<int>(s.supply));
        } else if (action == Action::Lock) {
            owner = current;
            publish({owner, policy.pending, {}});
            notify_post(kNotification);
        } else if (action == Action::Submit) {
            if (sysctlbyname("kern.opd2515.idle_display_request", nullptr, nullptr,
                             &policy.pending, sizeof(policy.pending)))
                report("kernel rejected request", s);
            else os_log(OS_LOG_DEFAULT, "[idle] enqueued seq=%llu epoch=%llu",
                        policy.pending.seq, policy.pending.epoch);
        } else if (pending && !policy.confirming()) {
            report("lock not confirmed or policy changed, cancelled", s);
        } else if (!s.hw.screenOff && (!s.clear || s.timeout == UINT64_MAX)) {
            report("display assertion or unavailable sample", s);
        }
        return nextPoll(policy.confirming(), s);
    }
};

dispatch_source_t gTimer;
void schedule(PollInterval interval = {0, 0}) {
    dispatch_source_set_timer(gTimer, dispatch_time(DISPATCH_TIME_NOW, interval.delayMs * NSEC_PER_MSEC),
                              DISPATCH_TIME_FOREVER, interval.leewayMs * NSEC_PER_MSEC);
}

void tick() {
    static Monitor monitor;
    @autoreleasepool {
        schedule(monitor.poll());
    }
}

void settingsChanged(SCDynamicStoreRef, CFArrayRef, void *) {
    schedule();
}
} // namespace

void startIdleDisplayMonitor() {
    using namespace opd_unlock_sys;
    std::string json;
    // Without a preference, leave early btn idle / sysctl overrides intact.
    struct stat st{};
    if (readTextFile(kIdleDisplayPath, json)) {
        gSavedMode = opd_idle::preferenceMode(json);
        gRestoreMode = gSavedMode;
    } else if (stat(kIdleDisplayPath, &st) == 0) {
        gRestoreMode = kDefaultMode; // existing but unreadable or oversized
    }
    if (!restoreMode()) os_log_error(OS_LOG_DEFAULT, "[idle] cannot restore mode %d, retrying", gSavedMode);
    gQueue = dispatch_queue_create("org.unixnu.opdunlock.idle-display", DISPATCH_QUEUE_SERIAL);
    gTimer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, gQueue);
    dispatch_source_set_event_handler(gTimer, ^{ tick(); });
    schedule();
    dispatch_activate(gTimer);
    // Coalesce dynamic setting and supply changes on the same one-shot timer.
    // A periodic fresh read remains authoritative even if configd is unavailable.
    dispatch_async(gQueue, ^{
        static int powerToken;
        notify_register_dispatch(kIOPSNotifyPowerSource, &powerToken, gQueue, ^(int) { schedule(); });
        static SCDynamicStoreRef store = SCDynamicStoreCreate(nullptr, CFSTR("opd-unlockd.idle"),
                                                               settingsChanged, nullptr);
        NSArray *keys = @[@"State:/IOKit/PowerManagement/CurrentSettings"];
        if (store && SCDynamicStoreSetNotificationKeys(store, (__bridge CFArrayRef)keys, nullptr))
            SCDynamicStoreSetDispatchQueue(store, gQueue);
    });
}

bool idleDisplayPeerAllowed(uid_t uid, pid_t pid, uint32_t audit, const std::string &path) {
    if (!uid || !audit || path != kUI || !process(pid, uid, path.c_str()).birth)
        return false;
    Owner active{};
    return readConsole({}, active) == opd_idle::Session::Desktop &&
           uid == active.uid && audit == active.audit;
}

int idleDisplayMode(bool &available) {
    std::lock_guard<std::mutex> guard(gModeLock);
    const int mode = readMode();
    available = mode >= 0 && gRestoreMode < 0;
    return available ? mode : gSavedMode;
}

const char *setIdleDisplayMode(int mode) {
    if (mode < 0 || mode > 2) return "bad_request";
    __block const char *error;
    dispatch_sync(gQueue, ^{
        error = commitMode(mode);
        schedule();
    });
    return error;
}

// A Darwin notification is only a hint. The socket offers no command to
// create an intent, acknowledge a lock, or request a hardware operation.
std::string claimIdleLock(uid_t uid, pid_t pid, uint32_t audit, const std::string &path) {
    using namespace opd_idle;
    constexpr char denied[] = "{\"ok\":false}";
    if (!uid || !audit || path != kUI) return denied;
    Identity ui = process(pid, uid, kUI);
    std::lock_guard<std::mutex> guard(gIntentLock);
    const auto &r = gIntent.request;
    if (!ui.birth || uid != gIntent.owner.uid || audit != gIntent.owner.audit ||
        gIntent.claimant.pid || !r.seq || uptimeMs() - r.seq >= kIntentMs) return denied;
    gIntent.claimant = ui;
    return "{\"ok\":true,\"audit\":" + std::to_string(audit) +
           ",\"epoch\":" + std::to_string(r.epoch) + ",\"seq\":" + std::to_string(r.seq) +
           ",\"activity\":" + std::to_string(r.activity) + ",\"modeToken\":" +
           std::to_string(r.modeToken) + "}";
}
