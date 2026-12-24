// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515 / SM8845P): Public C hooks for Fast Charging driver
// (Phase C0-S1 read-only probe + Phase C1 Fixed PD + future S2 SuperVOOC 67W / PPS 55W).
#ifndef OPD2515_FASTCHG_H
#define OPD2515_FASTCHG_H

#include <stdint.h>

#include "Opd2515PlugTemp.h"

#ifdef __cplusplus
extern "C" {
#endif

// Register reset hook and initialize static state (strictly zero boot-time MMIO/I2C writes).
void opd2515_fastchg_init(void);

// Handle `s6 chg ...` subcommands. Returns 1 if handled, 0 otherwise.
int opd2515_fastchg_handle_s6_cmd(const char *arg);

// Synchronous emergency restore called on reboot/shutdown/panic.
void opd2515_fastchg_emergency_restore(void);

// Shared mutex-protected WAS4783@0x42 I2C arbiter (TLMM GPIO 52/53).
// FastChg exclusively owns 0x04/0x05 mask 0x98 (USB/VOOC D+/D-);
// DisplayPort AUX exclusively owns 0x04/0x05 mask 0x60 (SBU1/SBU2, OPD2515 0x6548 flipped).
int opd2515_was4783_read_regs(uint8_t *r00, uint8_t *r04, uint8_t *r05,
                              uint8_t *r06, uint8_t *r07);
int opd2515_was4783_set_dp_aux(int enable, int reverseOrient, uint8_t *outSt1);

// Bridge hooks exposed by Opd2515Battery.cpp (SOCCP PMIC_RTR_SOCCP_APPS).
int  opd2515_battery_soccp_get_ro(uint32_t prop);
int  opd2515_battery_soccp_set(uint32_t prop, int32_t val);
uint32_t opd2515_battery_expect_set(uint32_t prop);   // the next answer for this property counts (outSetSeq); returns the count before it
int  opd2515_battery_req_pdo_ro(void);
int  opd2515_battery_get_soccp_last(uint32_t prop, int32_t *outVal, int32_t *outRes);
void opd2515_battery_get_soccp_seqs(uint32_t *outGetSeq, uint32_t *outSetSeq,
                                    int32_t *outSetRes, uint32_t *outSetLen,
                                    uint32_t *outPdoSeq);
void opd2515_battery_get_raw_status(int32_t *outBatStatus, int32_t *outRawUsbType,
                                    uint32_t *outValidMask);
int  opd2515_battery_get_pdo_cache(uint32_t outPdos[7], uint32_t *outCount,
                                   uint32_t *outVmax, uint32_t *outImax);
// The battery driver tells every VBUS reading, with the plug's contact (1 = plugged in, 0 = not, -1 = not known); the answer says what macOS
// should be shown meanwhile.
enum { kOpdFastChgHold = 1u,      // the adapter restarts between two sessions: still plugged in and charging
       kOpdFastChgSettle = 2u };  // a session is beginning: charging, whatever the gauge still says
uint32_t opd2515_fastchg_note_vbus(int online, int contact);
int opd2515_fastchg_plug_watch(int on);   // before and after a sleep: the pump tells of a charger being plugged in
void opd2515_battery_set_fastchg_info(uint32_t active, uint32_t vbusMv, uint32_t ibusMa);
enum { kOpdChargingAtLimit = 1u, kOpdChargingSuspended = 2u, kOpdChargingNoTemp = 4u,
       kOpdChargingGiveBack = 8u };   // the charger is being brought back to 5 V, nothing may be agreed with it
uint32_t opd2515_battery_charging_paused(void);
int  opd2515_battery_get_soccp_temp(int32_t *outCentiC);
// So often have VBUS or the charger's type gone away. What is agreed with a charger names the count it began with ("when") and is refused
// when that charger is gone.
uint32_t opd2515_battery_supply(void);
void opd2515_battery_watch(uint32_t on, uint32_t when);   // 1: every 500 ms what charging decides by, because a session may begin
void opd2515_battery_set_pumps(uint32_t on);   // told before the pumps start and after they have stopped
// The switches and limits of ordinary charging (properties 5, 66, 70, 104) belong to the battery driver, which sends them until the firmware
// has confirmed them (Opd2515ChargeGuard.h).
void opd2515_battery_hold_input(uint32_t on);  // 1: direct charging, the charger's input stays off whoever wants it back
int  opd2515_battery_input_is_off(void);       // confirmed
void opd2515_battery_set_icl(int32_t ua, uint32_t when);   // agreed with a PD charger, -1 = none
int  opd2515_battery_before_sleep(void);       // a last look and everything confirmed; 1 = there is a charger
void opd2515_battery_after_sleep(void);
// The battery driver asks at every look whether the charging thread hangs (held: it has the charger's input off). Not 0: for ten seconds there
// was no sign of life. The thread starts nothing any more, should it come back, and the battery driver takes the charger back.
int  opd2515_fastchg_hung(int held);
// And the other way round. 1: the battery driver's loop has not done yet what it was asked for last (the input off or back, a current).
int  opd2515_battery_waits(void);
// Past that loop, straight to the firmware. 0: the pumps are over, 5 V; 1: the input, with nothing for the battery. The loop sets everything
// anew should it come back.
void opd2515_battery_by_hand(int step);
int  opd2515_battery_guard_line(char *out, uint32_t size);
void opd2515_battery_get_plug(Opd2515PlugState *out);   // the USB socket's temperature: Opd2515PlugTemp.h
int  opd2515_fastchg_sleep(int on);            // 1: ends a session and waits for its end (0 = ended), none begins until 0
void opd2515_thermal_battery_off(int32_t batCentiC);   // the tablet goes off: the battery is too hot

#ifdef __cplusplus
}
#endif

#endif // OPD2515_FASTCHG_H
