// SPDX-License-Identifier: BSD-2-Clause-Patent
// The supply rails several blocks share: mmcx.lvl (display, video, camera logic), mxc.lvl and mx.lvl (their memories). RPMh keeps one vote of
// this processor per rail, so the last writer used to win: the video driver asked for NOM at boot and nobody ever asked for less.
// Now every block says what it needs and the highest is voted (opd2515_rail_need, Opd2515Rproc.cpp).
#pragma once
#include <stdint.h>

namespace opd2515_rails {

enum Client : uint32_t { kDisplay = 0, kVideo, kCamera, kExtDisplay, kClients };
enum Rail : uint32_t { kMx = 0, kMxc, kMmcx, kRails };   // the order in which they are raised: a memory rail never below its logic rail

// RPMh levels (vdd-level.h of the published kernel)
constexpr uint32_t kLowSvsD1 = 56u, kLowSvs = 64u, kSvs = 128u, kSvsL1 = 192u, kNom = 256u, kTurbo = 320u;

// The display clocks stay as the boot firmware left them: MDP 337 MHz from PLL0 at 1011 MHz (read 2026-12-24: L=0x34 alpha=0xa800, RCG 0x105),
// byte and pixel clocks below 312/480 MHz. dispcc-canoe.c ("qcom,alor-dispcc") allows all of them at SVS.
constexpr uint32_t kDisplayLevel = kSvs;

struct State { uint32_t need[kClients][kRails]; };

inline uint32_t highest(const State &s, uint32_t rail) {
    uint32_t top = 0u;
    for (uint32_t c = 0; c < kClients; ++c) if (s.need[c][rail] > top) top = s.need[c][rail];
    // the memories at least as high as the logic they serve
    if (rail == kMxc) {
        const uint32_t logic = highest(s, kMmcx);
        if (logic > top) top = logic;
    }
    return top;
}

} // namespace opd2515_rails
