/* SPDX-License-Identifier: BSD-2-Clause-Patent */
// OPPO Pad Mini (OPD2515): the storage controller during a platform sleep, see Opd2515UfsPark.cpp.
#ifndef OPD2515_UFS_PARK_H
#define OPD2515_UFS_PARK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum {   // what is stopped once the link hibernates
    kUfsParkUnipro = 1, kUfsParkLanes = 2, kUfsParkIce = 4, kUfsParkAxi = 8, kUfsParkAggre = 16, kUfsParkAhb = 32, kUfsParkPhyAux = 64, kUfsParkRefClk = 128,
    kUfsParkAll = 255,
};
int opd2515_ufs_park_init(void);
int opd2515_ufs_park(uint32_t groups);   // 0 = parked, otherwise nothing has changed and the bus votes have to stay
int opd2515_ufs_unpark(void);            // 0 = the link is back, 1 = was not parked, negative = the storage is gone
uint32_t opd2515_ufs_link(void);         // host controller status, 0 while parked
#ifdef __cplusplus
}
#endif
#endif
