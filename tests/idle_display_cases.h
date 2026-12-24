// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

// Values from the OPD2515 PM / launchd / PAN captures and DSI PHY 0x148.
// These tests drive the same transitions as the daemon and the kernel worker.
#include "Opd2515IdleDisplayProto.h"
#include "Opd2515DisplayProto.h"
#include "OPDIdleDisplayPreferences.h"
#include "OPDIdleDisplayStatus.h"
#include <stdio.h>
#include <initializer_list>
#include <assert.h>

namespace idle_display_tests {
using namespace opd_idle;

inline void testTransitions(Sample v) {
    Policy p;
    v.hw.modeToken = 0;
    assert(p.step(v) == Action::None && p.state == State::DISABLED);
    v.hw.modeToken = 5;
    assert(p.step(v) == Action::WouldOff);
    v.nowMs += 61000;
    assert(p.step(v) == Action::None); // only once per idle interval
    v.hw.modeToken = 10;
    assert(p.step(v) == Action::Lock);
    v.nowMs += 200;
    v.uiClaimed = true;
    v.session = Session::Transition;
    assert(p.step(v) == Action::None && p.state == State::LOCK_PENDING);
    v.nowMs += 4000;
    v.session = Session::Locked;
    assert(p.step(v) == Action::None && p.state == State::OFF_PENDING);

    // A second, independent sample is mandatory after lock confirmation.
    v.nowMs += 200;
    auto veto = [&](Sample updated) {
        Policy copy = p;
        assert(copy.step(updated) == Action::None && !copy.confirming());
    };
    for (auto signal : {&Hardware::dp, &Hardware::camera, &Hardware::inputBusy, &Hardware::lpm}) {
        Sample busy = v;
        busy.hw.*signal = true;
        veto(busy);
    }
    Sample changed = v;
    changed.hw.activity++;
    veto(changed);
    changed = v;
    changed.hw.modeToken += 8; // disabled and re-enabled between polls
    veto(changed);
    changed = v;
    changed.supply = Supply::Battery;
    veto(changed);
    changed = v;
    changed.timeout = 0;
    veto(changed);
    changed = v;
    changed.session = Session::Desktop;
    veto(changed);
    changed = v;
    changed.clear = false;
    veto(changed);
    changed = v;
    changed.hidIdle = 0;
    veto(changed);
    assert(p.step(v) == Action::Submit);
    const Request r = p.pending;
    assert(validate(v.hw, r, v.nowMs) == Reject::None);
    assert(validate(v.hw, r, v.nowMs - 1) == Reject::Expired);
    assert(validate(v.hw, r, v.nowMs + r.ttlMs) == Reject::Expired);
    Hardware hw = v.hw;
    hw.activity++;
    assert(validate(hw, r, v.nowMs) == Reject::Input);
    hw = v.hw;
    hw.lpm = true;
    assert(validate(hw, r, v.nowMs) == Reject::LPM);
    hw.lpm = false;
    hw.dp = true;
    assert(validate(hw, r, v.nowMs) == Reject::DP);
    hw.dp = false;
    hw.camera = true;
    assert(validate(hw, r, v.nowMs) == Reject::Camera);
    assert(p.step(v) == Action::None);
    v.hw.screenOff = true;
    v.hw.epoch++;
    assert(p.step(v) == Action::None && p.state == State::SCREEN_OFF);
    v.hw.screenOff = false;
    v.hw.epoch++;
    v.hw.wakeAge = 0;
    assert(p.step(v) == Action::None && p.state == State::WAKING);
    v.session = Session::Desktop;
    assert(p.step(v) == Action::None && p.state == State::MONITORING);
    v.hw.wakeAge = 900;
    v.timeout = 60;
    assert(p.step(v) == Action::None);
    v.nowMs += 9999;
    assert(p.step(v) == Action::None);
    v.nowMs++;
    assert(p.step(v) == Action::Lock);
    v.nowMs += kIntentMs;
    v.uiClaimed = false;
    assert(p.step(v) == Action::None && p.state == State::BLOCKED);
    assert(p.step(v) == Action::None); // no lock retry storm
}

inline int run() {
    int failures = 0;
    auto check = [&](int n, bool ok, const char *name) {
        if (!ok) {
            printf("T%02d FAIL %s\n", n, name);
            ++failures;
        }
    };
    const Preference battery{true, 5}, ac{true, 10};
    const Hardware hw{7, 123, 6, 900, false, false, false, false, false};
    const Request request{7, 123, 6, 91, 900000, 500, 1};
    auto sample = [&](Supply supply, uint64_t idle) {
        return Sample{hw, supply, timeoutSec(supply, battery, ac), idle, 900000,
                      Session::Desktop, true, false};
    };
    auto due = [&](Supply supply, uint64_t idle) {
        return Policy{}.step(sample(supply, idle)) == Action::Lock;
    };
    check(1, !due(Supply::Battery, 299), "battery before 5 min");
    check(2, due(Supply::Battery, 300), "battery due");
    check(3, !due(Supply::AC, 599), "AC before 10 min");
    check(4, due(Supply::AC, 600), "AC due");
    Sample s = sample(Supply::AC, 86400);
    s.hw.wakeAge = 86400;
    s.timeout = timeoutSec(Supply::AC, battery, {true, 0});
    check(5, s.timeout == 0 && Policy{}.step(s) == Action::None, "never");
    Policy trace;
    int locks = 0;
    // Silent PM activity at 45s intervals leaves HIDIdleTime increasing.
    for (unsigned sec : {488u, 533u, 578u, 599u, 600u, 614u}) {
        s = sample(Supply::AC, sec);
        s.nowMs += (sec - 488) * 1000;
        if (trace.step(s) == Action::Lock) ++locks;
    }
    check(6, locks == 1, "PM refresh must not reset idle or reissue lock");
    constexpr Identity awake{310, 12345};
    constexpr auto display = "PreventUserIdleDisplaySleep";
    const bool own = assertionBlocks(awake, 310, 255, display);
    check(7, !own, "verified desktop-awake");
    check(8, !own && assertionBlocks(awake, 747, 255, display) &&
             assertionBlocks(awake, 747, 255, nullptr, display) &&
             assertionBlocks(awake, 310, 255, "UserIsActive", display), "310 + UU 747");
    check(9, assertionBlocks(awake, 901, 255, display), "manual caffeinate -d");
    check(10, assertionBlocks(awake, 902, 255, display), "other root job same argv");
    check(11, assertionBlocks(awake, 903, 255, "NoDisplaySleepAssertion"), "old alias");
    check(12, !assertionBlocks(awake, 903, 0, display), "level off");
    check(13, !assertionBlocks(awake, 119, 255, "NetworkClientActive") &&
              !assertionBlocks(awake, 119, 255, "PreventUserIdleSystemSleep") &&
              !assertionBlocks(awake, 119, 255, "PreventSystemSleep"), "non-display assertions");
    check(14, !sameJob(awake, {304, 12345}) && !sameJob(awake, {310, 999}) &&
              !sameJob({}, {}) && assertionBlocks({}, 310, 255, display), "job changed or unverified");
    check(15, assertionBlocks(awake, 119, 255, "InternalPreventDisplaySleep"), "powerd delay");
    const DisplayPort dock{2, 4, false, false, false, false, false, false};
    check(16, !activeDisplay(dock), "o=2 pin=4 HPD low without output");
    bool all = true;
    for (auto signal : {&DisplayPort::hpd, &DisplayPort::link, &DisplayPort::s2,
                        &DisplayPort::dpu, &DisplayPort::audio, &DisplayPort::training}) {
        auto dp = dock;
        dp.*signal = true;
        all &= activeDisplay(dp);
    }
    check(17, all, "HPD, link, S2, DPU, audio or training");
    Hardware changed = hw;
    changed.screenOff = true;
    check(18, validate(changed, request, 900001) == Reject::Off, "already off");
    changed.screenOff = false;
    changed.epoch += 2;
    check(19, validate(changed, request, 900001) == Reject::Epoch, "epoch after physical wake");
    s = sample(Supply::Battery, 900);
    s.hw.wakeAge = 1;
    check(20, Policy{}.step(s) == Action::None, "wake age caps stale HID idle");
    auto canceled = [&](bool claimed, bool clear, unsigned elapsed) {
        Policy p;
        Sample v = sample(Supply::Battery, 301);
        if (p.step(v) != Action::Lock) return false;
        v.session = Session::Locked;
        v.uiClaimed = claimed;
        v.clear = clear;
        v.nowMs += elapsed;
        return p.step(v) == Action::None && p.state == State::BLOCKED;
    };
    check(21, canceled(false, true, 100) && canceled(true, true, 9000), "missing UI or expired lock");
    check(22, canceled(true, false, 200), "new assertion during lock");
    changed = hw;
    changed.modeToken = 8;
    check(23, validate(changed, request, 900001) == Reject::Disabled, "hot disable");
    check(24, !fiveLanes(opd2515_disp::dsiPhyLanesInUlps(0x10)) &&
              fiveLanes(opd2515_disp::dsiPhyLanesInUlps(0)) && !fiveLanes(0xff) &&
              !panelSleepComplete(3, 31, 31) && !panelSleepComplete(7, 15, 31) &&
              !panelSleepComplete(7, 31, 15) && panelSleepComplete(7, 31, 31), "0x0f vs 0x1f");
    check(25, timeoutSec(Supply::Battery, {false, 5}, ac) == UINT64_MAX &&
              timeoutSec(Supply::AC, battery, {true, -1}) == UINT64_MAX &&
              timeoutSec(Supply::AC, battery, {true, INT64_MAX}) == UINT64_MAX &&
              timeoutSec(Supply::Unknown, battery, ac) == UINT64_MAX, "bad preference or supply");
    Console cold{0, 0, false, true, false, true, true, false};
    Console takeover{501, 18, true, false, true, true, false, true};
    Console shield{501, 18, true, true, true, true, false, false};
    Console switched{501, 18, true, false, false, true, true, false};
    check(26, classify(cold, 0, 0) != Session::Desktop &&
              classify(shield, 501, 18) == Session::Locked &&
              classify(shield, 0, 0) == Session::Locked &&
              classify(switched, 0, 0) == Session::Locked &&
              classify(switched, 501, 18) == Session::Locked &&
              classify(switched, 501, 19) == Session::Other &&
              classify(takeover, 501, 18) == Session::Other, "loginwindow or takeover");
    testTransitions(sample(Supply::AC, 600));
    s = sample(Supply::AC, 86400);
    s.hw.modeToken = kDefaultMode;
    check(27, s.hw.mode() == 0 && Policy{}.step(s) == Action::None, "disabled on first boot");
    s.hw.modeToken = nextModeToken(s.hw.modeToken, modeForEnabled(true));
    bool never = true;
    for (auto source : {Supply::AC, Supply::Battery}) {
        Policy p;
        s.supply = source;
        s.timeout = timeoutSec(source, {true, 0}, {true, 0});
        for (unsigned i = 0; i < 3; ++i) {
            s.nowMs += 86400000;
            never &= p.step(s) == Action::None && p.state == State::MONITORING && !p.pending.seq;
        }
    }
    check(28, never, "never sleep on either source when enabled");
    s = sample(Supply::Battery, 900);
    s.hw.modeToken = nextModeToken(kDefaultMode, modeForEnabled(true));
    Policy toggle;
    const bool started = toggle.step(s) == Action::Lock;
    const auto stale = toggle.pending;
    s.hw.modeToken = nextModeToken(s.hw.modeToken, modeForEnabled(false));
    check(29, started && s.hw.mode() == 0 && toggle.step(s) == Action::None &&
              toggle.state == State::DISABLED && !toggle.pending.seq, "UI off cancels pending lock");
    s.hw.modeToken = nextModeToken(s.hw.modeToken, modeForEnabled(true));
    s.nowMs += 61000;
    check(30, s.hw.mode() == 2 && stale.modeToken != s.hw.modeToken &&
              toggle.step(s) == Action::Lock, "UI on starts a fresh generation");
    check(31, preferenceMode({}) == 0 && preferenceMode("{}") == 0 &&
              preferenceMode(R"({"other":0})") == 0, "missing file or field");
    check(32, preferenceMode(R"({"mode":0})") == 0 && preferenceMode(" { \"mode\" : 1 }\n") == 1 &&
              preferenceMode(R"({"mode":2})") == 2 && preferenceMode(encodePreference(0)) == 0 &&
              preferenceMode(encodePreference(1)) == 1 && preferenceMode(encodePreference(2)) == 2,
              "persisted off, observe and enforce");
    bool rejected = true;
    for (auto bad : {"{", "{\"mode\":0", "null", R"({"mode":-1})", R"({"mode":3})",
                     R"({"mode":0.5})", R"({"mode":"0"})", R"({"mode":false})",
                     R"({"mode":0,"mode":1})", R"({"mode":0}x)", R"({"mode":01})"})
        rejected &= preferenceMode(bad) == 0;
    check(33, rejected, "corrupt preference falls back to off");
    Policy saver;
    s = sample(Supply::Battery, 299);
    s.session = Session::Locked;
    bool waited = saver.step(s) == Action::None;
    s.hidIdle++;
    s.nowMs += 1000;
    check(34, waited && saver.step(s) == Action::Submit &&
              validate(s.hw, saver.pending, s.nowMs) == Reject::None, "screen saver locked first");

    s.hw.screenOff = true;
    ++s.hw.epoch;
    bool slept = saver.step(s) == Action::None && saver.state == State::SCREEN_OFF;
    s.hw.screenOff = false;
    ++s.hw.epoch;
    s.hw.wakeAge = 0;
    bool woke = saver.step(s) == Action::None && saver.state == State::WAKING;
    s.hw.wakeAge = 299;
    s.nowMs += 299000;
    waited = saver.step(s) == Action::None;
    ++s.hw.wakeAge;
    s.nowMs += 1000;
    check(35, slept && woke && waited && saver.step(s) == Action::Submit &&
              validate(s.hw, saver.pending, s.nowMs) == Reject::None, "locked power-key wake, idle again");

    Policy retry;
    s = sample(Supply::Battery, 300);
    bool claimed = retry.step(s) == Action::Lock;
    s.session = Session::Locked;
    s.uiClaimed = true;
    s.nowMs += 200;
    bool confirmed = retry.step(s) == Action::None && retry.state == State::OFF_PENDING;
    s.nowMs += 200;
    bool submitted = retry.step(s) == Action::Submit;
    const Request first = retry.pending;
    s.uiClaimed = false;
    s.nowMs += 2000;
    bool expired = validate(s.hw, first, s.nowMs) == Reject::Expired;
    s.hw.dp = true;
    bool blocked = retry.step(s) == Action::None;
    s.hw.dp = false;
    s.nowMs += 2000;
    check(36, claimed && confirmed && submitted && expired && blocked &&
              retry.step(s) == Action::Submit && retry.pending.seq > first.seq &&
              validate(s.hw, retry.pending, s.nowMs) == Reject::None, "fresh retry after expired submit and DP busy");
    bool guarded = true;
    for (auto session : {Session::Unknown, Session::Other, Session::Transition}) {
        s.session = session;
        guarded &= Policy{}.step(s) == Action::None;
    }
    s.session = Session::Locked;
    s.clear = false;
    guarded &= Policy{}.step(s) == Action::None;
    s.clear = true;
    s.hw.camera = true;
    guarded &= Policy{}.step(s) == Action::None;
    s.hw.camera = false;
    s.hw.modeToken = 1;
    check(37, guarded && Policy{}.step(s) == Action::WouldOff, "locked and ambiguous session guards");
    s = sample(Supply::Battery, 300);
    auto interval = [&](bool confirming, uint32_t delay, uint32_t leeway) {
        const auto poll = nextPoll(confirming, s);
        return poll.delayMs == delay && poll.leewayMs == leeway;
    };
    check(38, interval(true, 200, 10) && interval(false, 2000, 200), "confirm vs due retry");
    s.hw.screenOff = true;
    s.timeout = 0; // monitor skips PM queries when the panel is off
    check(39, interval(false, 30000, 2000), "deep sleep");
    s.hw.screenOff = false;
    bool backoff = interval(false, 60000, 5000);
    s = sample(Supply::Battery, 299);
    s.hw.modeToken = 0;
    check(40, backoff && interval(false, 60000, 5000), "never and disabled");
    s = sample(Supply::Battery, 299);
    bool adaptive = interval(false, 1000, 100);
    s.hw.wakeAge = 297;
    adaptive &= interval(false, 1500, 150);
    s.hw.inputAge = 284;
    adaptive &= interval(false, 8000, 800);
    s.hidIdle = 120;
    adaptive &= interval(false, 15000, 1500);
    s.timeout = UINT64_MAX;
    check(41, adaptive && interval(false, 15000, 1500), "half remaining including wake and input ages");

    const AwakeJob absent{JobState::Absent, {}}, verified{JobState::Verified, awake};
    DisplayAssertions unloaded{absent};
    check(42, absent.matches(absent) && unloaded.clear(), "unloaded, no assertions");
    unloaded.add(310, 255, display);
    check(43, !unloaded.clear(), "unloaded, no exemption even for former job PID");
    DisplayAssertions loaded{verified};
    bool required = !loaded.clear();
    loaded.add(310, 255, display);
    bool exempted = loaded.clear();
    loaded.add(747, 255, display);
    check(44, required && exempted && !loaded.clear() && verified.matches(verified) &&
              !verified.matches(absent) && !absent.matches(verified) &&
              !verified.matches({JobState::Verified, {310, 999}}) &&
              !DisplayAssertions{}.clear(), "verified -d required, stable job, no other blockers");
    check(45, !cameraBusy(-2) && cameraBusy(0) && cameraBusy(1) &&
              cameraBusy(-1) && cameraBusy(-3), "only a stopped camera permits idle sleep");
    Hardware cover = hw;
    cover.activity = activityToken(123, true, false);
    Request beforeCover = request;
    beforeCover.activity = cover.activity;
    const bool open = validate(cover, beforeCover, 900001) == Reject::None;
    cover.activity = activityToken(123, true, true);
    check(46, open && validate(cover, beforeCover, 900001) == Reject::Input &&
              activityToken(123, false, true) == activityToken(123, false, false) &&
              activityToken(124, true, true) != cover.activity,
              "Hall edges and input invalidate requests, disabled cover does not");

    // A failed sysctl may leave partial data and a shortened length.
    constexpr char status[] = "enable=2 screenOff=0 epoch=7 lastWakeAge=900 dpActive=0 camActive=0 "
                              "lpm=0 inputBusy=0 activity=123 modeToken=6 inputAge=900";
    auto readStatus = [&](int first, int second, bool malformed, int expectedCalls) {
        int calls = 0, delays = 0;
        Hardware result{};
        result.epoch = 99;
        auto read = [&](char *buf, size_t *len) {
            int err = ++calls == 1 ? first : second;
            if (*len < sizeof(status) || buf[0] != 0) return ENOMEM;
            if (err) {
                buf[0] = 'x';
                *len = 1;
                return err;
            }
            memcpy(buf, status, sizeof(status));
            *len = sizeof(status) - (malformed ? 1 : 0);
            return 0;
        };
        bool ok = readHardwareWith(result, read, [&] { ++delays; });
        const bool expected = !(first == EBUSY ? second : first) && !malformed;
        if (calls != expectedCalls || delays != expectedCalls - 1 || ok != expected) return false;
        if (!ok) return result.epoch == 99;
        Policy pending;
        auto v = sample(Supply::Battery, 300);
        if (pending.step(v) != Action::Lock) return false;
        v.nowMs += 200;
        v.hw = result;
        return pending.step(v) == Action::None && pending.state == State::LOCK_PENDING;
    };
    check(47, readStatus(0, 0, false, 1), "no delay on first success");
    check(48, readStatus(EBUSY, 0, false, 2), "fresh retry preserves pending lock");
    check(49, readStatus(EBUSY, EBUSY, false, 2), "persistent busy stops after one retry");
    check(50, readStatus(EIO, 0, false, 1), "no retry on other errors");
    check(51, readStatus(EBUSY, 0, true, 2), "reject unterminated retry without publishing it");
    printf("idle_display_host_test: %d/51 passed\n", 51 - failures);
    return failures ? 1 : 0;
}

} // namespace idle_display_tests
