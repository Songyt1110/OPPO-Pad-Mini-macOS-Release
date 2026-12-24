// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): ADSP SSC Sensor Hub (IPCRTR QRTR + FastRPC + QMI SNS_CLIENT_SVC 0x190).
#ifndef OPD2515_SENSORS_H
#define OPD2515_SENSORS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void opd2515_sensors_init(void);
int  opd2515_sensors_handle_s6_cmd(const char *arg);

// Orientation & telemetry hooks for TouchHid (Phase R2) and Stage 7D sleep (Phase R3.3)
void     opd2515_sensors_set_orient_cb(void (*cb)(int32_t orient, uint32_t seq));
int32_t  opd2515_sensors_get_orient(uint32_t *out_seq);
void     opd2515_sensors_set_sleep(int sleeping);
uint32_t opd2515_sensors_get_cb_fsr(void);
void     opd2515_sensors_get_health(uint8_t *out_ipcrtr_up, uint8_t *out_accel_active,
                                    uint8_t *out_sleeping, uint32_t *out_accel_samples,
                                    uint64_t *out_last_sample_ms, uint32_t *out_resume_drops);

// Non-blocking ADSP QMI SSCTL (svc 0x002b) lifecycle notification hooks for Opd2515Rproc
// (allows rprocThread to notify ADSP of peer SSR without blocking its own event loop).
int      opd2515_sensors_ssctl_begin(const char *subsys_name, uint32_t event, uint32_t driven,
                                     uint16_t *out_txn_id);
int      opd2515_sensors_ssctl_poll(uint16_t txn_id, uint16_t *out_result, uint16_t *out_err);

#ifdef __cplusplus
}
#endif

#endif // OPD2515_SENSORS_H
