/* SPDX-License-Identifier: BSD-2-Clause-Patent */
// OPPO Pad Mini (OPD2515): the storage controller during a platform sleep.
//
// In a deep sleep the bus votes go and the main rail (CX) sinks. The UFS clocks kept running at full speed then, and in one of the
// sleeps the controller lost its link: no disk any more, the whole system stood still after the wake. Linux (ufs-qcom.c, clock gating)
// puts the link into hibernate, stops the reference clock of the memory chip and then every clock of the controller; the way back is the
// reverse. The link, its gear and the registers stay as the boot firmware made them, the power domain is not touched.
//
// park and unpark run on the boot core with interrupts masked and every other core off: polling only, no locks, no prints.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include "Opd2515UfsPark.h"

extern "C" void sm8845_ufs_coherent_check(void);   // kernel patch 0054
extern "C" void sm8845_ufs_link_lost(void);        // kernel patch 0066: the next request resets the controller first

namespace {

constexpr uint64_t kHcPhys = 0x01d84000ULL, kGccPhys = 0x00177000ULL;
constexpr uint32_t kAhit = 0x18u, kIs = 0x20u, kIe = 0x24u, kHcs = 0x30u, kDbr = 0x58u, kUicCmd = 0x90u, kArg1 = 0x94u, kArg2 = 0x98u, kArg3 = 0x9cu;
constexpr uint32_t kCfg1 = 0xdcu, kDevRefClk = 1u << 26, kH8Enter = 0x2700u, kH8Exit = 0x270cu;
constexpr uint32_t kIsHibernateExit = 1u << 5, kIsHibernateEnter = 1u << 6, kIsUicDone = 1u << 10;
constexpr uint32_t kDmeHibernateEnter = 0x17u, kDmeHibernateExit = 0x18u;

// The clock branches (gcc-alor.c), in the order they are stopped.
struct Branch { uint16_t off; uint16_t mux; uint32_t group; };
constexpr Branch kBranches[] = {
    {0x06c, 0, kUfsParkUnipro},
    {0x030, 0x068, kUfsParkLanes}, {0x0d8, 0x0ec, kUfsParkLanes}, {0x02c, 0x058, kUfsParkLanes},   // symbol clocks: moved to the crystal first
    {0x07c, 0, kUfsParkIce},
    {0x0bc, 0, kUfsParkPhyAux},
    {0x018, 0, kUfsParkAxi}, {0x0f0, 0, kUfsParkAggre},
    {0x028, 0, kUfsParkAhb},   // last off, first on: no register of the controller answers without it
};
constexpr uint32_t kCount = sizeof(kBranches) / sizeof(kBranches[0]);

volatile uint8_t *gHc, *gGcc;
uint32_t gIe, gAhit, gCbcr[kCount], gMux[kCount], gGroups;
bool gParked;

uint32_t rd(volatile uint8_t *b, uint32_t off) {
    uint32_t v = 0;
    __asm__ volatile("ldr %w0, [%1]\n\tdsb ld" : "=r"(v) : "r"(b + off) : "memory");
    return v;
}
void wr(volatile uint8_t *b, uint32_t off, uint32_t v) {
    __asm__ volatile("str %w0, [%1]\n\tdsb sy" : : "r"(v), "r"(b + off) : "memory");
}
uint64_t ticks(void) {
    uint64_t t = 0;
    __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t));
    return t;
}
constexpr uint64_t us(uint32_t n) { return n * 192ULL / 10u; }   // the counter runs at 19.2 MHz
void waitUs(uint32_t n) { const uint64_t t0 = ticks(); while (ticks() - t0 < us(n)) {} }
bool waitBits(volatile uint8_t *b, uint32_t off, uint32_t mask, uint32_t want, uint32_t limitUs) {
    const uint64_t t0 = ticks();
    while ((rd(b, off) & mask) != want) if (ticks() - t0 > us(limitUs)) return (rd(b, off) & mask) == want;
    return true;
}
volatile uint8_t *mapDevice(uint64_t phys, uint32_t size) {
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, size);
    IOMemoryMap *map = mem ? mem->map(static_cast<IOOptionBits>(kIOMapAnywhere) | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    return map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()) : nullptr;   // kept for good
}

int hibernate(uint32_t cmd, uint32_t doneBit) {   // one UIC command, then the end of the power mode change
    if (!(rd(gHc, kHcs) & 8u)) return -1;
    wr(gHc, kIs, kIsUicDone | kIsHibernateEnter | kIsHibernateExit);
    wr(gHc, kArg1, 0u);
    wr(gHc, kArg2, 0u);
    wr(gHc, kArg3, 0u);
    wr(gHc, kUicCmd, cmd);
    if (!waitBits(gHc, kIs, kIsUicDone, kIsUicDone, 100000u)) return -2;
    if ((rd(gHc, kArg2) & 0xffu) != 0u) return -3;
    if (!waitBits(gHc, kIs, doneBit, doneBit, 100000u)) return -4;
    const uint32_t mode = (rd(gHc, kHcs) >> 8) & 7u;
    wr(gHc, kIs, kIsUicDone | doneBit);
    return mode <= 1u ? 0 : -5;   // 0 = nothing to do, 1 = done; anything else is an error of the link
}

} // namespace

extern "C" int opd2515_ufs_park_init(void) {
    if (!gHc) gHc = mapDevice(kHcPhys, 0x3000u);
    if (!gGcc) gGcc = mapDevice(kGccPhys, 0x1000u);
    return gHc && gGcc ? 0 : -1;
}

extern "C" uint32_t opd2515_ufs_link(void) { return gHc && !gParked ? rd(gHc, kHcs) : 0u; }

extern "C" int opd2515_ufs_park(uint32_t groups) {
    if (!gHc || !gGcc || gParked) return -10;
    if (rd(gHc, kDbr) != 0u) return -11;                              // a request is still under way
    if ((rd(gHc, kHcs) & 0xbu) != 0xbu) return -12;                   // no healthy link to begin with
    gIe = rd(gHc, kIe);
    gAhit = rd(gHc, kAhit);
    wr(gHc, kIe, 0u);
    if (gAhit != 0u) {                                                // the controller's own hibernate off: it brings the link back
        wr(gHc, kAhit, 0u);
        const uint64_t t0 = ticks();
        while (rd(gHc, kH8Enter) != rd(gHc, kH8Exit) && ticks() - t0 < us(20000u)) {}
        waitUs(50u);
    }
    const int rc = hibernate(kDmeHibernateEnter, kIsHibernateEnter);
    if (rc != 0) {
        wr(gHc, kAhit, gAhit);
        wr(gHc, kIe, gIe);
        return rc;
    }
    gGroups = groups;
    if (groups & kUfsParkRefClk) {
        waitUs(110u);                                                 // the memory chip wants its clock a little longer (bRefClkGatingWaitTime)
        wr(gHc, kCfg1, rd(gHc, kCfg1) & ~kDevRefClk);
        (void)rd(gHc, kCfg1);
    }
    for (uint32_t i = 0; i < kCount; ++i) {
        const Branch &b = kBranches[i];
        if (!(groups & b.group)) continue;
        gCbcr[i] = rd(gGcc, b.off);
        if (b.mux) {
            gMux[i] = rd(gGcc, b.mux);
            wr(gGcc, b.mux, (gMux[i] & ~3u) | 2u);
        }
        wr(gGcc, b.off, gCbcr[i] & ~1u);
    }
    (void)rd(gGcc, 0x028u);
    gParked = true;
    return 0;
}

extern "C" int opd2515_ufs_unpark(void) {
    if (!gParked) return 1;
    int bad = 0;
    for (uint32_t i = kCount; i-- > 0u;) {
        const Branch &b = kBranches[i];
        if (!(gGroups & b.group)) continue;
        wr(gGcc, b.off, gCbcr[i]);
        if (b.mux) wr(gGcc, b.mux, gMux[i]);
        else if ((gCbcr[i] & 1u) && !waitBits(gGcc, b.off, 1u << 31, 0u, 500u)) bad = -20 - static_cast<int>(i);
    }
    waitUs(5u);
    gParked = false;
    sm8845_ufs_coherent_check();                                      // the link still sleeps: no transfer can come before this
    if (gGroups & kUfsParkRefClk) {
        wr(gHc, kCfg1, rd(gHc, kCfg1) | kDevRefClk);
        (void)rd(gHc, kCfg1);
        waitUs(60u);
    }
    int rc = hibernate(kDmeHibernateExit, kIsHibernateExit);
    for (uint32_t again = 0; rc != 0 && again < 2u; ++again) {
        waitUs(1000u);
        rc = hibernate(kDmeHibernateExit, kIsHibernateExit);
    }
    if ((rd(gHc, kHcs) & 0xbu) != 0xbu) rc = rc ? rc : -6;
    wr(gHc, kAhit, gAhit);
    wr(gHc, kIe, gIe);
    if (rc) sm8845_ufs_link_lost();
    return rc ? rc : bad;
}
