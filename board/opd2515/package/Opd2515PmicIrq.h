// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef OPD2515_PMIC_IRQ_H
#define OPD2515_PMIC_IRQ_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define OPD_PMIC_INTID (32u + 746u)   // PDC pin 1 of the live device tree (qcom,pdc-ranges 0 -> SPI 745)
#define OPD_COVER_INTID (32u + 723u)  // PDC pin 136 (qcom,pdc-ranges 130 -> SPI 717) = TLMM GPIO 88
#define OPD_PLUG_INTID (32u + 726u)   // PDC pin 139 of the same range = TLMM GPIO 61, the charge pump's interrupt
enum {OpdPmicNone = 0, OpdPmicPowerKey = 1, OpdPmicAlarm = 3, OpdPmicCover = 4, OpdPmicPlug = 5};
void opd2515_pmic_irq_init(uint32_t volDownPpid, void (*keyDown)(void));   // keyDown: primary interrupt context
int  opd2515_pmic_keys_armed(void);             // every one of the three keys raises an interrupt when it goes down
int  opd2515_pmic_irq_armed(void);              // the power key raises an interrupt
int  opd2515_pmic_irq_should_wake(void);        // asleep, boot core alone: OpdPmic...
int  opd2515_cover_set(int on);                  // opening the cover ends a sleep; 1 = that works now
int  opd2515_cover_should_wake(void);           // asleep, boot core alone: OpdPmicCover when the cover is open
int  opd2515_plug_wake_set(int on);              // a charger being plugged in ends a sleep; 1 = that works now
int  opd2515_plug_should_wake(void);            // asleep, boot core alone: OpdPmicPlug
int  opd2515_pmic_battery(int32_t raw[3], uint32_t *microvolts);   // the gauge's last currents, about 1 mA each, > 0 out of the battery; also asleep
void opd2515_pmic_snap(int asleep);              // state of every supply, once awake and once asleep, for "pirq rails"
int  opd2515_pmic_alarm(uint32_t seconds);      // the PMIC's clock alarm in so many seconds, 0 = off
#ifdef __cplusplus
}
#endif
#endif
