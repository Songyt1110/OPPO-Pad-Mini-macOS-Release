// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515): interrupts of the power management chips (SPMI arbiter v8), so that a sleep ends by itself when the power key is
// pressed or the PMIC's clock alarm fires, instead of the boot core waking ten times a second to look at the key.
//
// Path (live device tree, Linux spmi-pmic-arb.c v8 and qcom-pdc.c): the peripheral latches the edge -> arbiter -> "periph_irq", PDC pin 1
// -> SPI 746. Registers per arbiter channel ("chnls" + 0x200 * apid): 0x100 enable, 0x104 status, 0x108 clear; the pending channels of our
// EE as a bit field at "intr". In the peripheral: 0x11 edge/level, 0x12 rising, 0x13 falling, 0x14 clear, 0x15 enable.
// Only the two peripherals below are configured, nothing here outlasts a restart.
#include "Opd2515PmicIrq.h"
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
extern "C" void opd2515_cmd_note(int (*fn)(const char *line));   // Opd2515HwMon.cpp: also reachable through kern.opd2515.cmd

extern "C" {
void sm8845_usbcon_register_cmd(int (*fn)(const char *line));
void sm8845_usbcon_printf(const char *fmt, ...) __printflike(1, 2);
int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context, uint32_t *readback, uint64_t *router);
int opd2515_fastchg_plug_watch(int on);
int armcpu_spi_mask(uint32_t intid, bool masked);
}

namespace {

constexpr uint64_t kChnMap = 0x0c403000ULL, kOwner = 0x0c42a000ULL, kObs = 0x0c4c0000ULL, kChn = 0x0c900000ULL;
constexpr uint64_t kPending = 0x0c8c0000ULL, kPdc = 0x0b220000ULL;
constexpr uint32_t kObsStride = 0x20u, kChnStride = 0x200u, kApids = 2048u;
constexpr uint32_t kAccEnable = 0x100u, kIrqStatus = 0x104u, kIrqClear = 0x108u;
constexpr uint8_t  kRtSts = 0x10, kSetType = 0x11, kPolHigh = 0x12, kPolLow = 0x13, kLatchedClr = 0x14, kEnSet = 0x15;
constexpr uint32_t kPdcVersion = 0x1000u, kPdcCfg1 = 0x114u, kPdcBank0 = 0x10u;
constexpr uint32_t kStormLimit = 1000u;

// bit: what the source is about; edges: every bit that raises an interrupt, on the falling edge if low
struct Source { const char *name; uint32_t ppid; uint8_t bit, edges; bool low; int32_t apid; uint32_t owner; volatile uint8_t *obs, *chn; int32_t rc; volatile uint32_t hits; };
Source gKey = {"power key", 0x013u, 0x80u, 0xc0u, false, -1, 0u, nullptr, nullptr, 1, 0u};
Source gVol = {"volume down", 0u, 0x01u, 0x01u, true, -1, 0u, nullptr, nullptr, 1, 0u};   // a PMIC GPIO, low while pressed
Source gAlarm = {"clock alarm", 0x062u, 0x02u, 0x02u, false, -1, 0u, nullptr, nullptr, 1, 0u};
Source gClock = {"clock", 0x061u, 0u, 0u, false, -1, 0u, nullptr, nullptr, 1, 0u};   // only read
// The battery gauge (QBG) in the charger PMIC, SID 7. It measures by itself, also while the chip sleeps, and keeps the average of its last
// bursts (Linux qti-qbg.c has an older version of it). Found by comparing with what SOCCP reports: voltage at 0xc0 with its current at 0xc4,
// voltage at 0xb0 with currents at 0xb4 and 0xb6; 0.19463 mV and roughly 0.98 mA (+-15 %) a step. Only read, SOCCP owns it.
Source gGauge = {"gauge", 0x74fu, 0u, 0u, false, -1, 0u, nullptr, nullptr, 1, 0u};
volatile uint8_t *gPendVa, *gPdcVa, *gChnAll;
volatile uint32_t gArmed, gIrqs, gForeign, gForeignLast, gIdle, gStorm;
volatile int32_t gAttachRc = 1;
void (*gKeyDown)(void);
uint32_t gPdcVer, gPdcCfgWas;

// Gunyah EL2 (ISV=1): plain non-writeback 32-bit accesses.
uint32_t rd(volatile uint8_t *base, uint32_t off) {
    uint32_t v = 0;
    __asm__ volatile("ldr %w0, [%1]\n\tdsb ld" : "=r"(v) : "r"(base + off) : "memory");
    return v;
}
void wr(volatile uint8_t *base, uint32_t off, uint32_t v) {
    __asm__ volatile("dsb st\n\tstr %w0, [%1]\n\tdsb sy" : : "r"(v), "r"(base + off) : "memory");
}
volatile uint8_t *map(uint64_t phys, uint64_t size, bool write) {   // kept for good
    const uint64_t page = phys & ~0xfffULL;
    IODeviceMemory *mem = IODeviceMemory::withRange(page, ((phys - page) + size + 0xfffULL) & ~0xfffULL);
    IOMemoryMap *m = mem ? mem->map(static_cast<IOOptionBits>(kIOMapAnywhere) | kIOMapInhibitCache | (write ? 0u : static_cast<IOOptionBits>(kIOMapReadOnly))) : nullptr;
    if (mem) mem->release();
    return m && m->getVirtualAddress() ? reinterpret_cast<volatile uint8_t *>(m->getVirtualAddress()) + (phys - page) : nullptr;
}
int waitDone(volatile uint8_t *base) {
    for (uint32_t i = 0; i < 20000u; ++i) {
        const uint32_t st = rd(base, 0x08u);
        if (st & 1u) return st == 1u ? 0 : -3;
    }
    return -4;
}
int write8(volatile uint8_t *chn, uint8_t reg, uint8_t value) {
    if (!chn) return -1;
    wr(chn, 0x10u, value);
    wr(chn, 0x00u, static_cast<uint32_t>(reg) << 4);   // EXT_WRITEL, one byte
    return waitDone(chn);
}
int read8(volatile uint8_t *obs, uint8_t reg, uint8_t *value) {
    if (!obs) return -1;
    wr(obs, 0x00u, (1u << 27) | (static_cast<uint32_t>(reg) << 4));   // EXT_READL, one byte
    const int rc = waitDone(obs);
    if (rc == 0) *value = static_cast<uint8_t>(rd(obs, 0x18u));
    return rc;
}

int readBytes(volatile uint8_t *obs, uint8_t reg, uint32_t n, uint8_t *out) {   // up to 8 at once
    if (!obs || n == 0u || n > 8u) return -1;
    wr(obs, 0x00u, (1u << 27) | (static_cast<uint32_t>(reg) << 4) | (n - 1u));
    const int rc = waitDone(obs);
    if (rc != 0) return rc;
    const uint32_t v[2] = {rd(obs, 0x18u), n > 4u ? rd(obs, 0x1cu) : 0u};
    for (uint32_t i = 0; i < n; ++i) out[i] = static_cast<uint8_t>(v[i / 4u] >> (8u * (i % 4u)));
    return 0;
}

// The arbiter's rule: the interrupts of a peripheral go to the owner of the highest channel that is marked as interrupt owner.
void find(Source *const *list, uint32_t count) {
    static volatile uint8_t *m, *o;
    if (!m) m = map(kChnMap, 0x8000u, false);
    if (!o) o = map(kOwner, 0x8000u, false);
    if (!m || !o) return;
    for (uint32_t apid = 0; apid < kApids; ++apid) {
        const uint32_t v = rd(m, apid * 4u);
        if (v == 0u || v == 0xffffffffu) continue;
        for (uint32_t i = 0; i < count; ++i) {
            Source &s = *list[i];
            if ((v & 0xfffu) != s.ppid || (s.bit != 0u && (v >> 31) == 0u)) continue;
            s.apid = static_cast<int32_t>(apid);
            s.owner = rd(o, apid * 4u) & 7u;
        }
    }
}
void arm(Source &s) {
    if (s.apid < 0) { s.rc = -2; return; }
    if (s.owner != 0u) { s.rc = -13; return; }   // another processor's
    s.obs = map(kObs + kObsStride * static_cast<uint32_t>(s.apid), kObsStride, true);
    s.chn = map(kChn + kChnStride * static_cast<uint32_t>(s.apid), kChnStride, true);
    for (unsigned attempt = 0; attempt < 4u; ++attempt) {
        uint8_t type = 0, high = 0, low = 0;
        int rc = read8(s.obs, kSetType, &type);
        if (!rc) rc = read8(s.obs, kPolHigh, &high);
        if (!rc) rc = read8(s.obs, kPolLow, &low);
        const uint8_t e = s.edges, up = static_cast<uint8_t>(high | e), down = static_cast<uint8_t>(low | e);
        if (!rc) rc = write8(s.chn, kSetType, type | e);
        if (!rc) rc = write8(s.chn, kPolHigh, s.low ? static_cast<uint8_t>(high & ~e) : up);
        if (!rc) rc = write8(s.chn, kPolLow, s.low ? down : static_cast<uint8_t>(low & ~e));
        if (!rc) rc = write8(s.chn, kLatchedClr, e);
        if (!rc) rc = write8(s.chn, kEnSet, e);
        s.rc = rc;
        if (!rc) { wr(s.chn, kIrqClear, e); wr(s.chn, kAccEnable, 1u); return; }
        IOSleep(25);
    }
}

uint32_t take(Source &s) {   // what fired, cleared
    if (s.rc != 0 || !s.chn) return 0u;
    const uint32_t st = rd(s.chn, kIrqStatus);
    if (st == 0u) return 0u;
    wr(s.chn, kIrqClear, st);
    (void)write8(s.chn, kLatchedClr, static_cast<uint8_t>(st));
    if (st & s.bit) s.hits = s.hits + 1u;
    return st;
}
void alarmOff() {
    if (gAlarm.rc != 0) return;
    (void)write8(gAlarm.chn, 0x46u, 0u);   // ALARM_CTRL1: off
    (void)write8(gAlarm.chn, 0x48u, 1u);   // ALARM_CTRL2: cleared
}
// Interrupts the boot loader left enabled for us and nobody serves: only the arbiter's status is cleared (Linux cleanup_irq).
void dropForeign() {
    for (uint32_t w = 0; w < kApids / 32u; ++w) {
        uint32_t pending = rd(gPendVa, 4u * w);
        while (pending) {
            const uint32_t apid = w * 32u + static_cast<uint32_t>(__builtin_ctz(pending));
            pending &= pending - 1u;
            if (static_cast<int32_t>(apid) == gKey.apid || static_cast<int32_t>(apid) == gVol.apid || static_cast<int32_t>(apid) == gAlarm.apid) continue;
            wr(gChnAll, kChnStride * apid + kIrqClear, 0xffu);
            gForeign = gForeign + 1u;
            gForeignLast = apid;
        }
    }
}
void onIrq(void *) {
    gIrqs = gIrqs + 1u;
    const uint32_t key = take(gKey) | take(gVol), alarm = take(gAlarm);
    if (alarm & gAlarm.bit) alarmOff();
    if (key && gKeyDown) gKeyDown();
    if (key || alarm) { gIdle = 0u; return; }
    dropForeign();
    gIdle = gIdle + 1u;
    if (gIdle >= kStormLimit) {   // a line nobody can clear would keep this core busy for good
        (void)armcpu_spi_mask(OPD_PMIC_INTID, true);
        gStorm = 1u;
        gArmed = 0u;
    }
}

// Every peripheral of every PMIC on the bus, for finding what stays powered in a sleep. PMIC5 regulators: 0x04 type, 0x05 subtype,
// 0x08 status (bit 7 ready), 0x40/0x41 voltage, 0x45 mode, 0x46 enable (bit 7). Only read.
struct Rail { uint16_t ppid, apid; uint8_t type, sub, seen, st[2], ctl[2][8]; };
constexpr uint32_t kRails = 1200u;
Rail *gRails;
volatile uint32_t gRailCount, gSnapSleep, gSnapErrs;
volatile uint8_t *gObsAll;
bool railsFind() {
    if (gRailCount) return true;
    if (!gObsAll) gObsAll = map(kObs, static_cast<uint64_t>(kObsStride) * kApids, true);
    volatile uint8_t *m = map(kChnMap, 0x8000u, false);
    if (!gRails) gRails = static_cast<Rail *>(IOMallocData(sizeof(Rail) * kRails));
    if (!m || !gObsAll || !gRails) return false;
    bzero(gRails, sizeof(Rail) * kRails);
    uint32_t n = 0;
    for (uint32_t apid = 0; apid < kApids && n < kRails; ++apid) {
        const uint32_t v = rd(m, apid * 4u);
        if (v == 0u || v == 0xffffffffu) continue;
        const uint16_t ppid = static_cast<uint16_t>(v & 0xfffu);
        bool twice = false;
        for (uint32_t i = 0; i < n && !twice; ++i) twice = gRails[i].ppid == ppid;
        uint8_t b[8] = {};
        if (twice || readBytes(gObsAll + kObsStride * apid, 0x00u, 8u, b) != 0) continue;
        gRails[n].ppid = ppid;
        gRails[n].apid = static_cast<uint16_t>(apid);
        gRails[n].type = b[4];
        gRails[n].sub = b[5];
        ++n;
    }
    gRailCount = n;
    return n != 0u;
}
bool isSupply(const Rail &r) { return r.type == 0x03u || r.type == 0x04u || r.type == 0x1cu || r.type == 0x1bu || r.type == 0x1du || r.type == 0x22u || r.type == 0x24u; }

void attachThread(void *, wait_result_t) {
    for (unsigned tries = 0; tries < 240u; ++tries) {   // the interrupt controller's driver may start later
        gAttachRc = armcpu_spi_attach(OPD_PMIC_INTID, false, onIrq, nullptr, nullptr, nullptr);
        if (gAttachRc != kIOReturnNotReady) break;
        IOSleep(250);
    }
    if (gAttachRc == 0 && gKey.rc == 0) gArmed = 1u;
    IOLog("OPD2515-PMIC: interrupts %s: line %d, power key apid %d rc %d, alarm apid %d (owner %u) rc %d, pdc 0x%x cfg 0x%x\n", gArmed ? "on" : "OFF", gAttachRc,
          gKey.apid, gKey.rc, gAlarm.apid, gAlarm.owner, gAlarm.rc, gPdcVer, gPdcCfgWas);
    thread_terminate(current_thread());
}

// ---- Pins that end a sleep ----
// Linux pinctrl-alor.c maps some pins of the main chip to inputs of the wake controller. A pin's registers: +0 config, +4 level (bit 0),
// +8 interrupt (bit 6 wake line present, bit 7 on).
struct WakePin {
    uint32_t gpio, pdcPin, intid, edge;   // edge as the wake controller has it: 2 falling, 7 both
    volatile uint8_t *va;
    volatile uint32_t on, hits;
    volatile int32_t rc;
    uint32_t pdcWas, intrWas;
};
// The Hall sensor of the cover (BU52053NVX, output low near the magnet): the tablet's own sensor registry has "dri_irq_num 88,
// irq_is_chip_pin 1". The audio processor reads it while awake. Both edges arrive, only an open cover wakes.
WakePin gCover = {88u, 136u, OPD_COVER_INTID, 7u, nullptr, 0u, 0u, 1, 0u, 0u};
// The charge pump, which pulls the line low for a moment when a charger is plugged in (Opd2515FastChg.cpp). In use only for a sleep.
WakePin gPlug = {61u, 139u, OPD_PLUG_INTID, 2u, nullptr, 0u, 0u, 1, 0u, 0u};
void onWakePin(void *pin) { WakePin *w = static_cast<WakePin *>(pin); w->hits = w->hits + 1u; }

int wakePinSet(WakePin &w, bool on) {
    const uint32_t cfg = 0x110u + 4u * w.pdcPin;
    if (!gPdcVa || gPdcVer < 0x30200u) return -1;
    if (!w.va) w.va = map(0x0f000000ULL + 0x100000ULL + w.gpio * 0x1000ULL, 0x10u, true);
    if (!w.va) return -2;
    if (!on) {
        if (w.on) wr(gPdcVa, cfg, w.pdcWas);
        w.on = 0u;
        return 0;
    }
    if (w.on) return 0;
    w.intrWas = rd(w.va, 8u);
    if ((w.intrWas & (1u << 6)) != 0u && (w.intrWas & (1u << 7)) == 0u) wr(w.va, 8u, w.intrWas | (1u << 7));
    w.pdcWas = rd(gPdcVa, cfg);
    wr(gPdcVa, cfg, (w.pdcWas & ~0xfu) | (1u << 3) | w.edge);
    if (w.rc != 0) w.rc = armcpu_spi_attach(w.intid, true, onWakePin, &w, nullptr, nullptr);
    if (w.rc == 0) w.on = 1u;
    return w.rc;
}
void wakePinShow(const char *name, const WakePin &w) {
    sm8845_usbcon_printf("\r\n[pirq] %s on=%u rc=%d edges=%u level=%u pin=0x%x intr=0x%x was 0x%x pdc=0x%x was 0x%x\r\n", name, w.on, w.rc, w.hits, w.va ? rd(w.va, 4u) & 1u : 9u,
                         w.va ? rd(w.va, 0u) : 0u, w.va ? rd(w.va, 8u) : 0u, w.intrWas, gPdcVa ? rd(gPdcVa, 0x110u + 4u * w.pdcPin) : 0u, w.pdcWas);
}
int plugSet(bool on) {
    if (!on) {
        (void)wakePinSet(gPlug, false);
        return opd2515_fastchg_plug_watch(0);
    }
    if (opd2515_fastchg_plug_watch(1) == 0) return 0;
    if (wakePinSet(gPlug, true) == 0) return 1;
    (void)opd2515_fastchg_plug_watch(0);
    return 0;
}

int clockNow(uint32_t *seconds) {
    uint32_t v = 0;
    for (uint32_t i = 0; i < 4u; ++i) {
        uint8_t b = 0;
        const int rc = read8(gClock.obs, static_cast<uint8_t>(0x48u + i), &b);
        if (rc != 0) return rc;
        v |= static_cast<uint32_t>(b) << (8u * i);
    }
    *seconds = v;
    return 0;
}

// Power meter without anything running beside it: 20 readings a second for the given time, then one line on the console.
constexpr uint32_t kMeterBins = 1600u, kMeterStepMw = 10u, kMeterMs = 50u;
uint16_t gMeterBin[kMeterBins];
uint32_t gMeterLeft = 0u, gMeterN = 0u, gMeterErr = 0u, gMeterIn = 0u;
uint64_t gMeterSum = 0u;
thread_call_t gMeterCall = nullptr;

uint32_t meterAt(uint32_t rank) {
    uint32_t seen = 0u;
    for (uint32_t k = 0; k < kMeterBins; ++k) { seen += gMeterBin[k]; if (seen > rank) return k * kMeterStepMw; }
    return kMeterBins * kMeterStepMw;
}

void meterTick(thread_call_param_t, thread_call_param_t) {
    int32_t i[3] = {};
    uint32_t uv = 0;
    if (opd2515_pmic_battery(i, &uv) != 0) ++gMeterErr;
    else for (int32_t v : i) {
        if (v <= 0) { ++gMeterIn; continue; }   // into the battery
        const uint32_t mw = static_cast<uint32_t>(static_cast<uint64_t>(v) * 98u * (uv / 1000u) / 100000u);
        const uint32_t k = mw / kMeterStepMw;
        ++gMeterBin[k < kMeterBins ? k : kMeterBins - 1u];
        ++gMeterN;
        gMeterSum += mw;
    }
    if (--gMeterLeft != 0u) {
        uint64_t at = 0ULL;
        clock_interval_to_deadline(kMeterMs, NSEC_PER_MSEC, &at);
        thread_call_enter_delayed(gMeterCall, at);
        return;
    }
    const uint32_t n = gMeterN != 0u ? gMeterN : 1u;
    uint64_t mid = 0ULL;   // mean of the middle 80 %
    uint32_t seen = 0u, used = 0u;
    for (uint32_t k = 0; k < kMeterBins; ++k) {
        for (uint32_t j = 0; j < gMeterBin[k]; ++j, ++seen) if (seen >= n / 10u && seen < n - n / 10u) { mid += k * kMeterStepMw; ++used; }
    }
    sm8845_usbcon_printf("\r\n[meter] done: median %u middle80 %u mean %u mW (10%% %u, 90%% %u) n=%u charging=%u err=%u\r\n", meterAt(n / 2u),
                         used != 0u ? static_cast<uint32_t>(mid / used) : 0u, static_cast<uint32_t>(gMeterSum / n), meterAt(n / 10u), meterAt(n - n / 10u - 1u), gMeterN, gMeterIn, gMeterErr);
}

int cmdPirq(const char *line) {   // pirq | pirq alarm <seconds>
    if (!line || strncmp(line, "pirq", 4) != 0 || (line[4] != '\0' && line[4] != ' ')) return 0;
    if (strncmp(line, "pirq alarm ", 11) == 0)
        sm8845_usbcon_printf("\r\n[pirq] alarm rc=%d\r\n", opd2515_pmic_alarm(static_cast<uint32_t>(strtoul(line + 11, nullptr, 0))));
    if (strncmp(line, "pirq rd ", 8) == 0) {   // pirq rd <sid * 256 + peripheral> <register>: 8 bytes, read only
        char *end = nullptr;
        static Source any = {"any", 0u, 0u, 0u, false, -1, 0u, nullptr, nullptr, 1, 0u};
        static volatile uint8_t *obsAll;
        Source *const one[1] = {&any};
        any.ppid = static_cast<uint32_t>(strtoul(line + 8, &end, 0)) & 0xfffu;
        any.apid = -1;
        const uint8_t reg = static_cast<uint8_t>(strtoul(end, nullptr, 0));
        find(one, 1u);
        if (!obsAll) obsAll = map(kObs, static_cast<uint64_t>(kObsStride) * kApids, true);
        uint8_t b[8] = {};
        const int r = any.apid >= 0 && obsAll ? readBytes(obsAll + kObsStride * static_cast<uint32_t>(any.apid), reg, 8u, b) : -2;
        sm8845_usbcon_printf("\r\n[pirq] ppid 0x%03x apid %d owner %u reg 0x%02x rc=%d: %02x %02x %02x %02x %02x %02x %02x %02x\r\n", any.ppid, any.apid, any.owner, reg, r,
                             b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
        return 1;
    }
    if (strncmp(line, "pirq rails", 10) == 0) {   // pirq rails [all]: the list, or every peripheral with its type; "sleep" = also in the next sleep
        if (!railsFind()) { sm8845_usbcon_printf("\r\n[pirq] no rails\r\n"); return 1; }
        if (strcmp(line + 10, " all") == 0) {
            for (uint32_t i = 0; i < gRailCount; ++i) sm8845_usbcon_printf("%s%03x:%02x.%02x", i % 10u ? " " : "\r\n[all] ", gRails[i].ppid, gRails[i].type, gRails[i].sub);
            sm8845_usbcon_printf("\r\n[pirq] %u peripherals\r\n", gRailCount);
            return 1;
        }
        if (strcmp(line + 10, " sleep") == 0) { gSnapSleep = 1u; sm8845_usbcon_printf("\r\n[pirq] rails: next sleep\r\n"); return 1; }
        if (strcmp(line + 10, " show") != 0) opd2515_pmic_snap(0);
        for (uint32_t i = 0; i < gRailCount; ++i) {
            const Rail &r = gRails[i];
            if (!isSupply(r) || r.seen == 0u) continue;
            sm8845_usbcon_printf("[rail] %03x %02x.%02x awake st=%02x v=%02x%02x mode=%02x en=%02x | asleep st=%02x v=%02x%02x mode=%02x en=%02x%s\r\n", r.ppid, r.type, r.sub, r.st[0], r.ctl[0][1],
                                 r.ctl[0][0], r.ctl[0][5], r.ctl[0][6], r.st[1], r.ctl[1][1], r.ctl[1][0], r.ctl[1][5], r.ctl[1][6], r.seen & 2u ? "" : " (not taken)");
        }
        sm8845_usbcon_printf("[pirq] rails done, errors %u\r\n", gSnapErrs);
        return 1;
    }
    if (strncmp(line, "pirq cover", 10) == 0) {   // pirq cover [0|1]
        if (line[10] == ' ') sm8845_usbcon_printf("\r\n[pirq] cover set: %d\r\n", wakePinSet(gCover, line[11] == '1'));
        wakePinShow("cover", gCover);
        return 1;
    }
    if (strncmp(line, "pirq plug", 9) == 0) {   // pirq plug [0|1]: on by itself in every sleep on battery
        if (line[9] == ' ') sm8845_usbcon_printf("\r\n[pirq] plug set: %d\r\n", plugSet(line[10] == '1'));
        wakePinShow("plug", gPlug);
        return 1;
    }
    if (strncmp(line, "pirq meter ", 11) == 0) {   // pirq meter <seconds>
        const uint32_t sec = static_cast<uint32_t>(strtoul(line + 11, nullptr, 0));
        if (!gMeterCall) gMeterCall = thread_call_allocate(meterTick, nullptr);
        if (sec == 0u || sec > 600u || gMeterLeft != 0u || !gMeterCall) { sm8845_usbcon_printf("\r\n[meter] busy or bad time\r\n"); return 1; }
        bzero(gMeterBin, sizeof(gMeterBin));
        gMeterN = gMeterErr = gMeterIn = 0u;
        gMeterSum = 0u;
        gMeterLeft = sec * 1000u / kMeterMs;
        sm8845_usbcon_printf("\r\n[meter] %u s\r\n", sec);
        thread_call_enter(gMeterCall);
        return 1;
    }
    if (strcmp(line, "pirq batt") == 0) {
        int32_t i[3] = {};
        uint32_t uv = 0;
        const int r = opd2515_pmic_battery(i, &uv);
        sm8845_usbcon_printf("\r\n[pirq] gauge apid=%d owner=%u rc=%d: out of the battery %d %d %d steps, %u uV\r\n", gGauge.apid, gGauge.owner, r, i[0], i[1], i[2], uv);
        return 1;
    }
    uint8_t rt = 0;
    const int rc = read8(gKey.obs, kRtSts, &rt);
    sm8845_usbcon_printf("\r\n[pirq] armed=%u line rc=%d storm=%u irqs=%u foreign=%u (last apid %u) pdc=0x%x cfg=0x%x was 0x%x\r\n", gArmed, gAttachRc, gStorm, gIrqs,
                         gForeign, gForeignLast, gPdcVer, gPdcVa ? rd(gPdcVa, kPdcCfg1) : 0u, gPdcCfgWas);
    const Source *const all[3] = {&gKey, &gVol, &gAlarm};
    for (const Source *s : all)
        sm8845_usbcon_printf("[pirq] %s: apid=%d owner=%u rc=%d hits=%u status=0x%x\r\n", s->name, s->apid, s->owner, s->rc, s->hits, s->rc == 0 ? rd(s->chn, kIrqStatus) : 0u);
    uint32_t t = 0;
    const int rcT = clockNow(&t);
    sm8845_usbcon_printf("[pirq] key level=0x%x rc=%d clock=%u rc=%d\r\n", rt, rc, t, rcT);
    return 1;
}

}  // namespace

extern "C" void opd2515_pmic_irq_init(uint32_t volDownPpid, void (*keyDown)(void)) {   // before anybody polls the key: the arbiter's observer channel has one user at a time
    static bool once = false;
    if (once) return;
    once = true;
    gKeyDown = keyDown;
    gVol.ppid = volDownPpid & 0xfffu;
    Source *const list[5] = {&gKey, &gAlarm, &gClock, &gGauge, &gVol};
    find(list, gVol.ppid ? 5u : 4u);
    if (gGauge.apid >= 0) gGauge.obs = map(kObs + kObsStride * static_cast<uint32_t>(gGauge.apid), kObsStride, true);
    if (gClock.apid >= 0) gClock.obs = map(kObs + kObsStride * static_cast<uint32_t>(gClock.apid), kObsStride, true);
    gPendVa = map(kPending, 0x1000u, false);
    gPdcVa = map(kPdc, 0x2000u, true);
    gChnAll = map(kChn, static_cast<uint64_t>(kChnStride) * kApids, true);
    sm8845_usbcon_register_cmd(cmdPirq);
    opd2515_cmd_note(cmdPirq);
    if (!gPendVa || !gPdcVa || !gChnAll) return;
    arm(gKey);
    arm(gAlarm);
    if (gVol.ppid) arm(gVol);
    gPdcVer = rd(gPdcVa, kPdcVersion);
    gPdcCfgWas = rd(gPdcVa, kPdcCfg1);
    if (gPdcVer >= 0x30200u) {
        wr(gPdcVa, kPdcCfg1, (gPdcCfgWas & ~0xfu) | (1u << 3) | 4u);   // level high, on
    } else {
        wr(gPdcVa, kPdcCfg1, 4u);
        wr(gPdcVa, kPdcBank0, rd(gPdcVa, kPdcBank0) | (1u << 1));
    }
    thread_t th = nullptr;
    if (kernel_thread_start(attachThread, nullptr, &th) == KERN_SUCCESS) thread_deallocate(th);
}

extern "C" int opd2515_pmic_irq_armed(void) { return gArmed ? 1 : 0; }

extern "C" int opd2515_pmic_keys_armed(void) { return gArmed && gVol.rc == 0 ? 1 : 0; }

extern "C" int opd2515_pmic_irq_should_wake(void) {
    if (!gArmed) return OpdPmicNone;
    if (rd(gKey.chn, kIrqStatus) & gKey.bit) return OpdPmicPowerKey;   // it stays latched, the handler takes it after the wake
    (void)take(gKey);   // volume keys do not end a sleep
    (void)take(gVol);
    if (take(gAlarm) & gAlarm.bit) { alarmOff(); return OpdPmicAlarm; }
    dropForeign();
    return OpdPmicNone;
}

extern "C" int opd2515_cover_set(int on) { return wakePinSet(gCover, on != 0) == 0 && on ? 1 : 0; }

extern "C" int opd2515_cover_should_wake(void) { return gCover.on && gCover.va && (rd(gCover.va, 4u) & 1u) != 0u ? OpdPmicCover : OpdPmicNone; }

extern "C" int opd2515_plug_wake_set(int on) { return plugSet(on != 0); }

extern "C" int opd2515_plug_should_wake(void) { return gPlug.on ? OpdPmicPlug : OpdPmicNone; }

extern "C" int opd2515_pmic_battery(int32_t raw[3], uint32_t *microvolts) {
    uint8_t b[6] = {}, c[4] = {};
    int rc = gGauge.apid >= 0 ? readBytes(gGauge.obs, 0xc0u, 6u, b) : -2;
    if (rc == 0) rc = readBytes(gGauge.obs, 0xb4u, 4u, c);
    if (rc != 0) return rc;
    *microvolts = static_cast<uint32_t>((static_cast<uint64_t>(b[0] | (b[1] << 8)) * 19463u) / 100u);
    raw[0] = static_cast<int16_t>(b[4] | (b[5] << 8));
    raw[1] = static_cast<int16_t>(c[0] | (c[1] << 8));
    raw[2] = static_cast<int16_t>(c[2] | (c[3] << 8));
    return 0;
}

extern "C" void opd2515_pmic_snap(int asleep) {
    const uint32_t k = asleep ? 1u : 0u;
    if (asleep) { if (!gSnapSleep) return; gSnapSleep = 0u; }
    for (uint32_t i = 0; i < gRailCount; ++i) {
        Rail &r = gRails[i];
        if (!isSupply(r)) continue;
        volatile uint8_t *obs = gObsAll + kObsStride * r.apid;
        if (read8(obs, 0x08u, &r.st[k]) != 0 || readBytes(obs, 0x40u, 8u, r.ctl[k]) != 0) { gSnapErrs = gSnapErrs + 1u; continue; }
        r.seen |= static_cast<uint8_t>(1u << k);
    }
}

extern "C" int opd2515_pmic_alarm(uint32_t seconds) {
    if (gAlarm.rc != 0) return gAlarm.rc;
    alarmOff();
    if (seconds == 0u) return 0;
    uint32_t now = 0;
    int rc = clockNow(&now);
    const uint32_t at = now + seconds;
    for (uint32_t i = 0; i < 4u && rc == 0; ++i) rc = write8(gAlarm.chn, static_cast<uint8_t>(0x40u + i), static_cast<uint8_t>(at >> (8u * i)));
    if (rc == 0) rc = write8(gAlarm.chn, 0x46u, 0x80u);
    return rc;
}
