// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515 / SM8845P): Public C hooks for B5 Deep Sleep (LPM) telemetry & coordination.
#ifndef OPD2515_LPM_H
#define OPD2515_LPM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Register `lpm` serial console commands (zero boot-time MMIO reads or writes).
void opd2515_lpm_init(void);

// Global sleep-window hint used to back off periodic kernel timers (govThread, Buttons).
void opd2515_lpm_set_sleeping(int sleeping);
int  opd2515_lpm_is_sleeping(void);

// Dark idle (display off for >= 3 s). Level: 0=off, 1=shared wakeup grid, 2=grid+CL5, 3=grid+SS3.
// Default 0; boot-arg `opd-dark=<level>` or console `lpm dark <off|grid|cl5|ss3>`.
// Returns 0 when dark idle is not in effect, else the delay to the next `mult` x 30 ms grid point.
uint32_t opd2515_dark_idle_delay_ms(uint32_t mult);
// Applies entry/exit side effects. Called only from the governor thread.
void opd2515_dark_idle_tick(void);

// Extended PSCI idle counters exported by 0014-opd2515-psci-cpu-idle.patch (ABI-additive).
void opd2515_psci_idle_get_ext(uint64_t *cl5_denied, uint64_t *ss3_denied,
                               uint64_t *c4_fallback, uint32_t *idle_mask,
                               uint32_t *cl0_mask, uint32_t *cl1_mask);

#ifdef __cplusplus
}
#endif

#endif // OPD2515_LPM_H
