// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): the boot loader leaves the PCIe controller powered and clocked. This tablet has nothing on PCIe (the live device
// tree disables it, Wi-Fi sits on the system bus), and Android switches it off as unused. Same here: our votes for its clocks go, then its
// two power domains (gcc-alor.c: shared vote registers 0x52000.., collapse votes 0x5214c). Off by default until measured: boot-arg opd-pcie-off=1, or "tidy pcie off".
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <pexpert/pexpert.h>
#include <string.h>
extern "C" void opd2515_cmd_note(int (*fn)(const char *line));   // Opd2515HwMon.cpp: also reachable through kern.opd2515.cmd

extern "C" {
void sm8845_usbcon_register_cmd(int (*fn)(const char *line));
void sm8845_usbcon_printf(const char *fmt, ...) __printflike(1, 2);
void opd2515_clk_tidy_init(void);
}

namespace {
constexpr uint64_t kGccVotes = 0x00152000ULL, kGccPcie = 0x0016b000ULL;
struct Vote { uint32_t off, mask; };
constexpr Vote kPcieClocks[] = {
    {0x000u, (1u << 12) | (1u << 19) | (1u << 20) | (1u << 22)},   // aggre_noc_pcie_axi, ddrss_pcie_sf_qtb, cfg_noc_pcie_anoc_ahb, pcie_0_phy_rchng
    {0x008u, 0x7fu},                                                // pcie_0 slv_axi mstr_axi cfg_ahb aux pipe slv_q2a_axi, cnoc_pcie_sf_axi
    {0x018u, 1u << 31},                                             // pcie_0_phy_aux
    {0x028u, 1u << 4},                                              // pcie_0_pipe_div2
};
constexpr uint32_t kCollapse = 0x14cu, kCollapsePcie = (1u << 0) | (1u << 2);
volatile uint8_t *gVotes, *gPcie;
uint32_t gWas[5];
int gState;   // 1 off

uint32_t rd(volatile uint8_t *base, uint32_t off) {
    uint32_t v = 0;
    __asm__ volatile("ldr %w0, [%1]\n\tdsb ld" : "=r"(v) : "r"(base + off) : "memory");
    return v;
}
void wr(volatile uint8_t *base, uint32_t off, uint32_t v) {
    __asm__ volatile("dsb st\n\tstr %w0, [%1]\n\tdsb sy" : : "r"(v), "r"(base + off) : "memory");
}
volatile uint8_t *map(uint64_t phys, uint64_t size) {
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, size);
    IOMemoryMap *m = mem ? mem->map(static_cast<IOOptionBits>(kIOMapAnywhere) | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    return m ? reinterpret_cast<volatile uint8_t *>(m->getVirtualAddress()) : nullptr;
}
void pcieOff() {
    if (!gVotes || !gPcie || gState == 1) return;
    gWas[4] = rd(gVotes, kCollapse);
    for (uint32_t i = 0; i < 4u; ++i) {
        gWas[i] = rd(gVotes, kPcieClocks[i].off);
        wr(gVotes, kPcieClocks[i].off, gWas[i] & ~kPcieClocks[i].mask);
    }
    wr(gVotes, kCollapse, gWas[4] | kCollapsePcie);
    gState = 1;
}
void pcieBack() {
    if (gState != 1) return;
    wr(gVotes, kCollapse, gWas[4]);
    IODelay(500);
    for (uint32_t i = 0; i < 4u; ++i) wr(gVotes, kPcieClocks[i].off, rd(gVotes, kPcieClocks[i].off) | (gWas[i] & kPcieClocks[i].mask));
    gState = 0;
}

// ---- What else runs on in a sleep ----
// Every reference clock, clock branch and PLL left on keeps the crystal busy, and with it the whole chip out of its deepest state. Android
// leaves none on. Here they stop as the last step before the sleep votes, on the boot core with interrupts masked, and come back first.
constexpr uint64_t kTcsrRef = 0x01fd5000ULL, kGccAll = 0x00100000ULL;
enum : uint32_t { kRefPcie = 1u, kRefUsb3 = 2u, kRefUfs = 4u, kRefUsb2 = 8u, kUsbClocks = 16u, kPlls = 32u, kSerial = 64u, kAxi = 128u };
struct Stop { uint32_t group; bool tcsr; uint32_t off, mask; };
constexpr Stop kStops[] = {   // in this order; the way back is the reverse
    {kUsbClocks, false, 0x39070u, 1u}, {kUsbClocks, false, 0x39068u, 1u}, {kUsbClocks, false, 0x3906cu, 1u}, {kUsbClocks, false, 0x3902cu, 1u},
    {kUsbClocks, false, 0x39028u, 1u}, {kUsbClocks, false, 0x39094u, 1u}, {kUsbClocks, false, 0x39090u, 1u}, {kUsbClocks, false, 0x39018u, 1u},
    {kAxi, false, 0x27008u, 1u}, {kAxi, false, 0x2701cu, 1u}, {kAxi, false, 0x71010u, 1u},
    {kSerial, false, 0x52008u, (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 26)},
    {kSerial, false, 0x52010u, 0xfu | (1u << 10) | (1u << 16)},
    {kRefPcie, true, 0x44u, 1u}, {kRefUsb3, true, 0x4cu, 1u}, {kRefUsb2, true, 0x5cu, 1u}, {kRefUfs, true, 0x54u, 1u},
    {kPlls, false, 0x52020u, (1u << 0) | (1u << 4)},   // gpll0, gpll4
};
constexpr uint32_t kStopCount = sizeof(kStops) / sizeof(kStops[0]);
volatile uint8_t *gTcsr, *gGccAll;
volatile uint32_t gStopMask;   // tidy sleep <mask>
uint32_t gStopped, gStopWas[kStopCount], gStopRuns, gLockWait;
int cmdStop(const char *line) {
    if (strncmp(line, "tidy sleep", 10) != 0) return 0;
    if (line[10] == ' ') gStopMask = static_cast<uint32_t>(strtoul(line + 11, nullptr, 0)) & 0xffu;
    sm8845_usbcon_printf("\r\n[tidy] stopped in sleep: mask 0x%x runs=%u lock wait=%u ticks | refs %u %u %u %u plls 0x%x 0x%x votes 0x%x\r\n", gStopMask, gStopRuns, gLockWait,
                         gTcsr ? rd(gTcsr, 0x44u) : 9u, gTcsr ? rd(gTcsr, 0x4cu) : 9u, gTcsr ? rd(gTcsr, 0x54u) : 9u, gTcsr ? rd(gTcsr, 0x5cu) : 9u,
                         gGccAll ? rd(gGccAll, 0u) : 0u, gGccAll ? rd(gGccAll, 0x4000u) : 0u, gGccAll ? rd(gGccAll, 0x52020u) : 0u);
    return 1;
}
// The PCIe power state manager (0x1d07000). Until its power control override is set, the PCIe voter never tells the always-on processor that it needs
// nothing, and the chip's main supply (CX) never goes off in a sleep. Qualcomm's driver writes these two words when it loads, with or without a PCIe
// device: pci-msm.c, "If the override is not done then CX Power Collapse won't happen", pci-msm-drv.pcie_sm_regs=0x1D07000,0x1040,0x1048,0x3000,0x1.
constexpr uint64_t kPcieSm = 0x01d08000ULL;
constexpr uint32_t kSmPwrCtrl = 0x40u, kSmPwrMask = 0x48u;
volatile uint8_t *gPcieSm;
void pcieIdle(uint32_t on) {
    if (!gPcieSm) return;
    wr(gPcieSm, kSmPwrCtrl, on);
    wr(gPcieSm, kSmPwrMask, on);
}
int cmdTidy(const char *line) {   // tidy [pcie on|off]
    if (!line || strncmp(line, "tidy", 4) != 0 || (line[4] != '\0' && line[4] != ' ')) return 0;
    if (cmdStop(line)) return 1;
    if (strncmp(line, "tidy sm", 7) == 0) {   // tidy sm [0|1]
        if (line[7] == ' ') pcieIdle(line[8] == '1' ? 1u : 0u);
        sm8845_usbcon_printf("\r\n[tidy] pcie state manager: ctrl=0x%x mask=0x%x\r\n", gPcieSm ? rd(gPcieSm, kSmPwrCtrl) : 9u, gPcieSm ? rd(gPcieSm, kSmPwrMask) : 9u);
        return 1;
    }
    if (strcmp(line, "tidy pcie off") == 0) pcieOff();
    if (strcmp(line, "tidy pcie on") == 0) pcieBack();
    if (!gVotes || !gPcie) { sm8845_usbcon_printf("\r\n[tidy] not mapped\r\n"); return 1; }
    sm8845_usbcon_printf("\r\n[tidy] pcie %s: votes 0x%08x 0x%08x 0x%08x 0x%08x collapse 0x%x (were 0x%08x 0x%08x 0x%08x 0x%08x 0x%x) gdsc 0x%08x 0x%08x aux 0x%08x\r\n",
                         gState == 1 ? "off" : "as found", rd(gVotes, 0u), rd(gVotes, 8u), rd(gVotes, 0x18u), rd(gVotes, 0x28u), rd(gVotes, kCollapse), gWas[0], gWas[1], gWas[2],
                         gWas[3], gWas[4], rd(gPcie, 4u), rd(gPcie, 0x1000u), rd(gPcie, 0x44u));
    return 1;
}
}  // namespace

// Boot core, interrupts masked, the other cores off. ufs = the storage controller is parked, so its clocks may go too.
extern "C" void opd2515_clocks_stop(int ufs) {
    gStopped = 0u;
    if (!gTcsr || !gGccAll) return;
    const uint32_t want = ufs ? gStopMask : gStopMask & ~(static_cast<uint32_t>(kRefUfs) | static_cast<uint32_t>(kPlls));
    for (uint32_t i = 0; i < kStopCount; ++i) {
        if (!(want & kStops[i].group)) continue;
        volatile uint8_t *base = kStops[i].tcsr ? gTcsr : gGccAll;
        gStopWas[i] = rd(base, kStops[i].off);
        wr(base, kStops[i].off, gStopWas[i] & ~kStops[i].mask);
    }
    gStopped = want;
    if (want) gStopRuns++;
}
extern "C" void opd2515_clocks_start(void) {
    if (gStopped == 0u) return;
    for (uint32_t i = kStopCount; i-- > 0u;) {
        if (!(gStopped & kStops[i].group)) continue;
        volatile uint8_t *base = kStops[i].tcsr ? gTcsr : gGccAll;
        wr(base, kStops[i].off, rd(base, kStops[i].off) | (gStopWas[i] & kStops[i].mask));
        if (kStops[i].group != kPlls) continue;
        uint64_t t0 = 0, t = 0;   // both PLLs locked again (bit 31) before anything runs from them
        __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t0));
        do { __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t)); } while (t - t0 < 19200u && !(rd(gGccAll, 0u) & rd(gGccAll, 0x4000u) & 0x80000000u));
        gLockWait = static_cast<uint32_t>(t - t0);
    }
    gStopped = 0u;
}

extern "C" void opd2515_clk_tidy_init(void) {
    static bool once = false;
    if (once) return;
    once = true;
    gVotes = map(kGccVotes, 0x1000u);
    gPcie = map(kGccPcie, 0x2000u);
    gTcsr = map(kTcsrRef, 0x1000u);
    gGccAll = map(kGccAll, 0x80000u);
    gPcieSm = map(kPcieSm, 0x1000u);
    uint32_t stop = 0u;
    if (PE_parse_boot_argn("opd-sleep-clocks", &stop, sizeof(stop))) gStopMask = stop & 0xffu;
    sm8845_usbcon_register_cmd(cmdTidy);
    opd2515_cmd_note(cmdTidy);
    uint32_t sm = 1u;
    PE_parse_boot_argn("opd-pcie-sm", &sm, sizeof(sm));
    if (sm != 0u) pcieIdle(1u);
    uint32_t off = 0u;
    if (PE_parse_boot_argn("opd-pcie-off", &off, sizeof(off)) && off == 1u) pcieOff();
}
