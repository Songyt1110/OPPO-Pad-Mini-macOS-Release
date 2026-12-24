// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// The Wi-Fi chip's interrupts, the portable part (tests/wifi_host_test.cpp). Off by default: `s6 wifi irq` in Opd2515Wifi.cpp.
//
// The chip sits on the SoC's own bus here (qcom,wcn7750, "icnss2"), not behind PCIe: pcie@1c00000 is disabled in this tablet's device
// tree. Each ring announces its entries by writing a number to an address of our choice. That address is the interrupt controller's
// GICA_SETSPI_NSR (0x17010040, the node's "msi_addr"; Opd2515Stage6.cpp maps it for the chip at 0xb0000040), and the number is the
// line's own INTID (Arm IHI 0069, 12.10). The node's `interrupts` are the 32 lines set apart for it, all edge-triggered: SPI 0x380 to
// 0x399 and 0x39b to 0x3a0, which are INTID 928 to 953 and 955 to 960 (SPI n is INTID 32 + n). The stock system uses the first ones
// for the copy engine, line n for pipe n ("WLAN_CE_n" in its /proc/interrupts), and lines from 938 on for the data path.
//
// The sleep with its watch over lost interrupts is after yzddmr6's OnePlus Pad 2 Pro port (Sm8750Wifi/WifiIrq.h, f5787f23a,
// BSD-2-Clause-Patent); the thresholds are the ones Linux ath11k and ath12k give the same rings.
#pragma once

#include <stdint.h>

namespace opd2515_wifi_irq {

constexpr uint32_t kSpiBase = 32u;       // INTID of SPI 0
constexpr uint32_t kFirst = 928u;        // INTID of the node's first line
constexpr uint32_t kGicWord = kFirst / 32u;   // the word of the controller's bit registers that begins with it

// The lines the device tree gives the chip, as bits of the two words from kGicWord on.
constexpr uint32_t kDtWord0 = 0xffffffffu & ~(1u << 26), kDtWord1 = 1u;
constexpr bool inDeviceTree(uint32_t intid) {
    return intid >= kFirst && intid <= kFirst + 32u && (((intid < kFirst + 32u ? kDtWord0 : kDtWord1) >> (intid % 32u)) & 1u) != 0u;
}

enum Mode : uint32_t {
    kOff,     // the rings announce nothing; the worker looks at them every few milliseconds
    kMark,    // they do, but no line is taken: only the controller's pending bits tell which one it was
    kCount,   // the lines are taken and counted; the worker goes on as if they were not there
    kUse,     // the worker sleeps until one fires
};

struct Line {
    uint32_t ringId, intid;
    uint32_t entries, timerUs;   // announce after so many entries, or when one has waited so long
    const char *name;
};
// The rings the chip writes and the worker reads. Which data path ring gets which line is our choice.
constexpr uint32_t kLines = 7u;
constexpr Line kTable[kLines] = {
    {101u, 929u,   1u, 4096u, "ce1 htt"},      {102u, 930u,   1u, 4096u, "ce2 wmi"},      {107u, 935u,   1u, 4096u, "ce7 log"},
    {1u,   938u, 128u,  500u, "reo rx"},       {0u,   939u,   1u,  256u, "reo exc"},
    {131u, 940u,   1u,  256u, "wbm rx err"},   {128u, 941u, 256u, 1000u, "wbm tx done"},
};
inline const Line &line(uint32_t i) { return kTable[i < kLines ? i : 0u]; }
inline int lineOfRing(uint32_t ringId) {
    for (uint32_t i = 0; i < kLines; ++i) if (line(i).ringId == ringId) return static_cast<int>(i);
    return -1;
}

// Ring registers, from the ring's base: threshold +0x24 (31:16 time in units of 8 us, 14:0 words), address +0x48 and +0x4c (bit 8 of the
// second switches the announcement on), number +0x50.
constexpr uint32_t kRegThreshold = 0x24u, kRegAddrLo = 0x48u, kRegAddrHi = 0x4cu, kRegData = 0x50u, kAddrHiEnable = 1u << 8;
constexpr uint32_t threshold(uint32_t entries, uint32_t entryWords, uint32_t timerUs) {
    return ((timerUs >> 3) << 16) | ((entries * entryWords) & 0x7fffu);
}

// The longest sleep when the rings announce their entries. Nothing should need it; what does (a request nobody announced, the firmware's
// health) waits no longer than this.
constexpr uint32_t kSleepMaxMs = 100u;
constexpr uint32_t kSleepLostMs = 8u;     // after a lost interrupt, until one comes again: as without interrupts
constexpr uint32_t kTurnsMax = 64u;       // turns in a row without a sleep, in case something in a ring cannot be taken yet
constexpr uint32_t kSleepJudgedMs = 5u;   // a ring announces an entry after 4 ms at most: a shorter sleep says nothing about a lost one

enum class Slept : uint8_t { no, interrupt, kick, clock, lost };

struct Watch {
    uint32_t lost = 0, inARow = 0;   // since the start, and since the last interrupt that came
    uint32_t turns = 0;              // in a row without a sleep
    uint64_t taken = 0;
    uint32_t longest() const { return inARow != 0u ? kSleepLostMs : kSleepMaxMs; }
};

// The worker's sleep after a turn, `ms` at most (0: as long as it may). `port`:
//   kicked()      an interrupt or another thread came since the turn began
//   entries()     a ring has something for the next turn
//   arm()         the lines may fire again
//   wait(ms)      sleeps until kicked() or until the time is up; true when kicked
//   pause()       gives the other threads a millisecond
//   interrupts()  how many have come
template <class Port>
inline Slept sleepForWork(Watch &watch, Port &port, uint32_t ms) {
    bool more = port.kicked() || port.entries();
    if (!more) {
        port.arm();
        more = port.entries();   // written while the lines were off
    }
    if (more) {
        if (++watch.turns >= kTurnsMax) { watch.turns = 0u; port.pause(); }
        return Slept::no;
    }
    watch.turns = 0u;
    const uint32_t longest = watch.longest();
    if (ms == 0u || ms > longest) ms = longest;
    const bool kicked = port.wait(ms);
    const uint64_t taken = port.interrupts();
    const bool interrupted = taken != watch.taken;
    watch.taken = taken;
    if (interrupted) { watch.inARow = 0u; return Slept::interrupt; }
    if (kicked) return Slept::kick;
    if (ms < kSleepJudgedMs || !port.entries()) return Slept::clock;
    if (port.interrupts() != taken) return Slept::clock;   // it came just now, with its interrupt
    ++watch.lost;
    ++watch.inARow;
    return Slept::lost;
}

}  // namespace opd2515_wifi_irq
