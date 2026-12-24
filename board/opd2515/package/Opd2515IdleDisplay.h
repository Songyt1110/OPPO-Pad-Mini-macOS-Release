// SPDX-License-Identifier: BSD-2-Clause-Patent
// Internal driver hooks. No userspace wake/toggle operation.
#pragma once
#include "Opd2515IdleDisplayProto.h"

struct OpdPanelResult {
    uint32_t dcsMask, activeMask, enterMask, enterCount, exitCount;
    bool sleepIn, valid;
    const char *lastFailure;
    uint64_t epoch;
};

extern "C" {
bool opd2515_dpu_panel_transition(bool sleep, uint64_t epoch);
void opd2515_dpu_panel_result(OpdPanelResult *out);
uint32_t opd2515_idle_mode(void);
void opd2515_idle_set_mode(uint32_t mode);
int opd2515_idle_enqueue(const opd_idle::Request *request);
void opd2515_idle_status(char *buf, uint32_t size);
}
