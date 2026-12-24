// SPDX-License-Identifier: BSD-2-Clause-Patent
// Idle display policy and the fixed-width, one-way root request ABI.
#pragma once

#include <stdint.h>
#include <string.h>

namespace opd_idle {

constexpr uint32_t kDefaultMode = 0; // opt in via btn idle, sysctl or OPDTouchControl
inline uint64_t nextModeToken(uint64_t previous, uint32_t mode) {
    if (mode > 2 || (previous & 3u) == mode) return previous;
    return ((previous + 4ull) & ~3ull) | mode;
}

struct DisplayPort {
    uint32_t orient, pin;
    bool hpd, link, s2, dpu, audio, training;
};
inline bool activeDisplay(DisplayPort dp) {
    // A USB dock can advertise orientation and pin assignment indefinitely.
    return dp.hpd || dp.link || dp.s2 || dp.dpu ||
           dp.audio || dp.training;
}
// The camera frame poll returns -2 only for an inactive stream. A frame,
// timeout before the first frame, interruption or missing device all veto.
inline bool cameraBusy(int frameResult) { return frameResult != -2; }
// Opaque equality token. Keep the raw timestamp for age calculations.
// The debounced cover bit invalidates in-flight work before the Hall worker runs.
inline uint64_t activityToken(uint64_t input, bool hallEnabled, bool closed) {
    return (input << 1) | static_cast<uint64_t>(hallEnabled && closed);
}

inline bool fiveLanes(uint32_t mask) { return mask == 0x1fu; }
inline bool panelSleepComplete(uint32_t dcsMask, uint32_t enterMask, uint32_t activeMask) {
    return dcsMask == 7u && fiveLanes(enterMask) && fiveLanes(activeMask);
}

struct Identity {
    int pid;
    uint64_t birth;
};
inline bool sameJob(Identity a, Identity b) {
    return a.pid > 0 && a.birth && a.pid == b.pid && a.birth == b.birth;
}

inline bool displayType(const char *type) {
    return type && (!strcmp(type, "PreventUserIdleDisplaySleep") ||
                    !strcmp(type, "NoDisplaySleepAssertion") ||
                    !strcmp(type, "InternalPreventDisplaySleep"));
}

inline bool assertionBlocks(Identity job, int pid, int level,
                            const char *type, const char *trueType = nullptr) {
    if (pid <= 0 || (level != 0 && level != 255) || (!type && !trueType)) return true;
    if (!level) return false;
    if (!displayType(type) && !displayType(trueType)) return false;
    if (type && trueType && strcmp(type, trueType)) return true;
    return !job.birth || job.pid != pid;
}

// Unknown includes a loaded job whose metadata or process cannot be verified.
// Only an absent job may proceed without finding its own display assertion.
enum class JobState { Unknown, Absent, Verified };
struct AwakeJob {
    JobState state;
    Identity identity;

    bool matches(AwakeJob other) const {
        return state == other.state && (state == JobState::Absent ||
            (state == JobState::Verified && sameJob(identity, other.identity)));
    }
};
struct DisplayAssertions {
    AwakeJob job;
    bool found = false;
    bool blocked = false;

    void add(int pid, int level, const char *type, const char *trueType = nullptr) {
        const Identity exempt = job.state == JobState::Verified ? job.identity : Identity{};
        if (assertionBlocks(exempt, pid, level, type, trueType)) blocked = true;
        else if (level && pid == exempt.pid && displayType(trueType ? trueType : type)) found = true;
    }

    bool clear() const {
        return !blocked && (job.state == JobState::Absent ||
            (job.state == JobState::Verified && found));
    }
};

enum class Supply { Unknown, Battery, AC };
struct Preference {
    bool integer;
    int64_t minutes;
};
// UINT64_MAX denotes a missing or malformed setting. Zero is a valid "never".
inline uint64_t timeoutSec(Supply supply, Preference battery, Preference ac) {
    const Preference p = supply == Supply::Battery ? battery : ac;
    if (supply == Supply::Unknown || !p.integer || p.minutes < 0 ||
        static_cast<uint64_t>(p.minutes) > UINT64_MAX / 60) return UINT64_MAX;
    return static_cast<uint64_t>(p.minutes) * 60;
}

struct Hardware {
    uint64_t epoch, activity, modeToken, wakeAge;
    bool screenOff, dp, camera, lpm, inputBusy;
    uint64_t inputAge = UINT64_MAX;
    uint32_t mode() const { return modeToken & 3u; }
};
struct Request {
    uint64_t epoch, activity, modeToken, seq, issuedMs;
    uint32_t ttlMs, version;
};
static_assert(sizeof(Request) == 48, "idle_display_request v1");
enum class Reject { None, Invalid, Disabled, Off, Epoch, Expired, Input, DP, Camera, LPM, Replay, Busy, Worker };
inline Reject guardHardware(const Hardware &h) {
    if (h.screenOff) return Reject::Off;
    if (h.dp) return Reject::DP;
    if (h.camera) return Reject::Camera;
    if (h.lpm) return Reject::LPM;
    if (h.inputBusy) return Reject::Input;
    return Reject::None;
}

inline Reject validate(const Hardware &h, const Request &r, uint64_t nowMs) {
    if (r.version != 1 || !r.seq || !r.ttlMs || r.ttlMs > 1000) return Reject::Invalid;
    if (h.mode() != 2 || h.modeToken != r.modeToken) return Reject::Disabled;
    if (h.screenOff) return Reject::Off;
    if (h.epoch != r.epoch) return Reject::Epoch;
    if (nowMs < r.issuedMs || nowMs - r.issuedMs >= r.ttlMs) return Reject::Expired;
    if (h.activity != r.activity) return Reject::Input;
    return guardHardware(h);
}

enum class Session { Unknown, Desktop, Transition, Locked, Other };
struct Console {
    uint32_t uid, audit;
    bool loggedIn, onConsole, cgLocked, ioLocked, loginWindow, otherUser;
};
inline Session classify(const Console &c, uint32_t originalUid, uint32_t originalAudit) {
    if (c.otherUser) return Session::Other;
    if (!c.loggedIn || !c.uid || !c.audit) return Session::Unknown;
    if (originalUid && (c.uid != originalUid || c.audit != originalAudit)) return Session::Other;
    if (c.onConsole && !c.loginWindow && !c.cgLocked && !c.ioLocked) return Session::Desktop;
    // Native shield vs Path 2B fast user switching. IOConsoleLocked alone
    // can also describe startup or an incomplete console handoff.
    if (c.ioLocked && ((c.onConsole && !c.loginWindow && c.cgLocked) || (!c.onConsole && c.loginWindow)))
        return Session::Locked;
    return Session::Transition;
}

enum class State { DISABLED, MONITORING, LOCK_PENDING, OFF_PENDING, SCREEN_OFF, WAKING, BLOCKED };
enum class Action { None, WouldOff, Lock, Submit };
struct Sample {
    Hardware hw;
    Supply supply;
    uint64_t timeout, hidIdle, nowMs;
    Session session;
    bool clear, uiClaimed;

    uint64_t idleSeconds() const {
        const uint64_t idle = hidIdle < hw.wakeAge ? hidIdle : hw.wakeAge;
        return hw.inputAge < idle ? hw.inputAge : idle;
    }
};

struct PollInterval {
    uint32_t delayMs, leewayMs;
};
inline PollInterval nextPoll(bool confirming, const Sample &s) {
    if (confirming) return {200, 10};
    if (s.hw.screenOff) return {30000, 2000};
    if (!s.hw.mode() || !s.timeout) return {60000, 5000};
    const uint64_t idle = s.idleSeconds();
    if (idle >= s.timeout) return {2000, 200}; // retry a blocked or rejected request
    const uint64_t left = s.timeout - idle;
    // Clamp in seconds before converting, including the unavailable timeout sentinel.
    const uint32_t ms = left >= 30 ? 15000 : left <= 2 ? 1000 : static_cast<uint32_t>(left * 500);
    return {ms, ms / 10};
}

constexpr uint64_t kIntentMs = 2000;
constexpr uint64_t kLockMs = 8000;

struct Policy {
    State state = State::DISABLED;
    Request pending{};
    Supply supply = Supply::Unknown;
    uint64_t timeout = UINT64_MAX;
    uint64_t changedMs = 0;
    uint64_t attemptedMs = 0;
    uint64_t observedToken = 0;

    bool confirming() const {
        return state == State::LOCK_PENDING || state == State::OFF_PENDING;
    }

    Action stop(State next) {
        state = next;
        pending = {};
        return Action::None;
    }

    Action step(const Sample &s) {
        const Hardware &h = s.hw;
        if (!h.mode()) return stop(State::DISABLED);
        if (h.screenOff) {
            observedToken = 0;
            return stop(State::SCREEN_OFF);
        }
        if (state == State::SCREEN_OFF) return stop(State::WAKING);

        if (s.supply != supply || s.timeout != timeout) {
            if (supply != Supply::Unknown || confirming()) changedMs = s.nowMs;
            supply = s.supply;
            timeout = s.timeout;
            observedToken = 0;
        }
        const uint64_t idle = s.idleSeconds();
        if (s.clear && idle < timeout) observedToken = 0;
        if (supply == Supply::Unknown || timeout == UINT64_MAX || !s.clear ||
            guardHardware(h) != Reject::None || s.session == Session::Other ||
            s.session == Session::Unknown) return stop(State::BLOCKED);

        if (!timeout || idle < timeout || (changedMs && s.nowMs - changedMs < 10000)) {
            if (idle < timeout) attemptedMs = 0;
            return stop(State::MONITORING);
        }
        if (confirming()) {
            const uint64_t elapsed = s.nowMs - attemptedMs;
            if (h.mode() != 2 || h.modeToken != pending.modeToken ||
                h.epoch != pending.epoch || h.activity != pending.activity ||
                elapsed >= kLockMs || (!s.uiClaimed && elapsed >= kIntentMs))
                return stop(State::BLOCKED);
            if (s.session != Session::Locked) {
                if (state == State::OFF_PENDING) return stop(State::BLOCKED);
                return Action::None;
            }
            if (!s.uiClaimed) return stop(State::BLOCKED);
            if (state == State::LOCK_PENDING) {
                state = State::OFF_PENDING;
                return Action::None; // require a fresh, independent final snapshot
            }
            pending.issuedMs = s.nowMs;
            const uint64_t left = kLockMs - elapsed;
            pending.ttlMs = static_cast<uint32_t>(left < 500 ? left : 500);
            state = State::BLOCKED; // one submission, wait for kernel status
            return Action::Submit;
        }
        if (s.session != Session::Desktop && s.session != Session::Locked)
            return stop(State::BLOCKED);
        if (h.mode() == 1) {
            state = State::MONITORING;
            if (observedToken == h.modeToken) return Action::None;
            observedToken = h.modeToken;
            return Action::WouldOff;
        }
        if (h.mode() != 2) return stop(State::BLOCKED);
        if (s.session == Session::Locked) {
            // A screen saver or a previous lock may already have secured this
            // session. Never repeat a live request or reuse an expired sequence.
            if (pending.issuedMs && s.nowMs - pending.issuedMs < pending.ttlMs)
                return Action::None;
            pending = {h.epoch, h.activity, h.modeToken, s.nowMs, s.nowMs, 500, 1};
            state = State::BLOCKED;
            return Action::Submit;
        }
        if (attemptedMs && s.nowMs - attemptedMs < 60000) return stop(State::BLOCKED);
        attemptedMs = s.nowMs;
        pending = {h.epoch, h.activity, h.modeToken, s.nowMs, 0, 0, 1};
        state = State::LOCK_PENDING;
        return Action::Lock;
    }
};

} // namespace opd_idle
