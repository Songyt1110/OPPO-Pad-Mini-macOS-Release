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
int cmdTidy(const char *line) {   // tidy [pcie on|off]
    if (!line || strncmp(line, "tidy", 4) != 0 || (line[4] != '\0' && line[4] != ' ')) return 0;
    if (strcmp(line, "tidy pcie off") == 0) pcieOff();
    if (strcmp(line, "tidy pcie on") == 0) pcieBack();
    if (!gVotes || !gPcie) { sm8845_usbcon_printf("\r\n[tidy] not mapped\r\n"); return 1; }
    sm8845_usbcon_printf("\r\n[tidy] pcie %s: votes 0x%08x 0x%08x 0x%08x 0x%08x collapse 0x%x (were 0x%08x 0x%08x 0x%08x 0x%08x 0x%x) gdsc 0x%08x 0x%08x aux 0x%08x\r\n",
                         gState == 1 ? "off" : "as found", rd(gVotes, 0u), rd(gVotes, 8u), rd(gVotes, 0x18u), rd(gVotes, 0x28u), rd(gVotes, kCollapse), gWas[0], gWas[1], gWas[2],
                         gWas[3], gWas[4], rd(gPcie, 4u), rd(gPcie, 0x1000u), rd(gPcie, 0x44u));
    return 1;
}
}  // namespace

extern "C" void opd2515_clk_tidy_init(void) {
    static bool once = false;
    if (once) return;
    once = true;
    gVotes = map(kGccVotes, 0x1000u);
    gPcie = map(kGccPcie, 0x2000u);
    sm8845_usbcon_register_cmd(cmdTidy);
    opd2515_cmd_note(cmdTidy);
    uint32_t off = 0u;
    if (PE_parse_boot_argn("opd-pcie-off", &off, sizeof(off)) && off == 1u) pcieOff();
}
