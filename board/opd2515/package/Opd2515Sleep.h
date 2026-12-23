// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): macOS platform sleep, see Opd2515Sleep.cpp.
#pragma once
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void opd2515_sleep_init(void);
// Seconds after which a sleep ends by itself (0 = only by a wake source); -1 when platform sleep is not on.
int  opd2515_sleep_wake_after(int set, uint32_t seconds);
// How deep the boot core waits: 0 WFI, 1 C4, 2 CL5, 3 SS3. Returns the value in force, -1 for a bad one.
int  opd2515_sleep_depth(int set, uint32_t depth);
// Watchdog around the sleep, for tests: 0 off, 1 the hypervisor's, 2 the SoC's. Returns the value in force, -1 for a bad one.
int  opd2515_sleep_guard(int set, uint32_t which);
void opd2515_sleep_format_status(char *buf, size_t cap);
#ifdef __cplusplus
}
#endif
