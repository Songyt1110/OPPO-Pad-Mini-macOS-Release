// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// Left and right follow the screen: which of the two channels each speaker plays when the tablet is turned, and the change
// from one to the other without a click. Free of the kernel: Opd2515AudioDevice.cpp and tests/tfa9866_host_test.cpp build this file.
//
// What the stock system does (ColorOS 16.0.8.310, /odm/etc/resourcemanager.xml, speaker_swap_channel_support and
// smartpa_rotation_cmd_mapping): one order of the channels for Android's rotations 0 and 90, the other one for 180 and 270.
// It asks its speaker protection on the audio processor for it. We do not load that program, so the samples change places here;
// the amplifiers and the stream do not notice.
//
// The idea to route by the rotation that is on the screen: yzddmr6_onepluspad-2pro-macos, 4c2fb1b5d and f99b26727 (BSD-2-Clause-Patent). No code taken.
#pragma once

#include <stdint.h>

namespace opd2515_spk {

enum : uint32_t {
    kFixed       = 0u,          // as before: amplifier 0x34 plays left, 0x35 right, however the tablet lies
    kFollow      = 1u,          // follow the screen
    kFollowOther = 2u,          // the same the other way round, should 0x34 turn out to sit at the bottom
    kModes       = 3u,

    kSettleFrames = 14400u,     // 300 ms at 48 kHz: the rotation has to stay for so long
    kMixShift     = 11u,
    kMixFrames    = 1u << kMixShift, // 43 ms from one side to the other
};

// rot: the rotation on the screen in quarters, macOS's CGDisplayRotation / 90. Android counts the other way round, its 90 is
// macOS's 270 (Opd2515OrientProto.h): stock's first group is 0 and 270 here.
static inline bool changed(uint32_t mode, uint32_t rot) {
    if (mode != kFollow && mode != kFollowOther) return false;
    const uint32_t q = rot & 3u;
    return (q == 1u || q == 2u) != (mode == kFollowOther);
}

struct Turn {
    bool     asked;     // what the screen asks for now
    bool     side;      // what has settled
    uint32_t steady;    // frames since the last change of asked
    uint32_t mix;       // 0: own channel, kMixFrames: the other one
    uint32_t turns;     // counter
};

// A stream that starts takes the side at once: there is nothing playing that could click.
static inline void reset(Turn &t, bool want) {
    t.asked = t.side = want;
    t.steady = 0u;
    t.mix = want ? static_cast<uint32_t>(kMixFrames) : 0u;
}

static inline int16_t mixed(int32_t own, int32_t other, uint32_t mix) {
    const int32_t m = static_cast<int32_t>(mix);
    return static_cast<int16_t>((own * (static_cast<int32_t>(kMixFrames) - m) + other * m + (1 << (kMixShift - 1u))) >> kMixShift);
}

// One period of stereo in place.
static inline void apply(int16_t *f, uint32_t frames, Turn &t, bool want) {
    if (want != t.asked) {
        t.asked = want;
        t.steady = 0u;
    } else if (t.asked != t.side) {
        t.steady += frames;
        if (t.steady >= kSettleFrames) {
            t.side = t.asked;
            ++t.turns;
        }
    }
    const uint32_t end = t.side ? static_cast<uint32_t>(kMixFrames) : 0u;
    if (t.mix == 0u && end == 0u) return;
    for (uint32_t i = 0; i < frames; ++i) {
        if (t.mix < end) ++t.mix;
        else if (t.mix > end) --t.mix;
        const int32_t l = f[2u * i], r = f[2u * i + 1u];
        f[2u * i]      = mixed(l, r, t.mix);
        f[2u * i + 1u] = mixed(r, l, t.mix);
    }
}

} // namespace opd2515_spk
