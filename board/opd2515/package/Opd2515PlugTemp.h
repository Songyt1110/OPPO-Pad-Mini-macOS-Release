// SPDX-License-Identifier: BSD-2-Clause-Patent
// The temperature of the tablet's own USB socket. Two thermistors sit at its contacts; a dirty or loose plug gets hot there long before
// anybody else notices. The limits are the stock ones: "oplus_spec,usbtemp_*" of this tablet's device tree (live.dts:38053-38077), used as in
// oplus_mms_wired.c (oplus_usbtemp_monitor_common_new_method, 3625 ff.). The stock driver looks every 50 ms and reads a suspicious value
// again at once; this one looks every 500 ms and asks for several looks in a row. It switches everything off at once, this one goes back to
// ordinary charging at 5 V first, with a small part of the heat, and switches off when that does not help.
// Kernel-free: tests/plug_temp_host_test.cpp compiles the same code.
#ifndef OPD2515_PLUG_TEMP_H
#define OPD2515_PLUG_TEMP_H

#include <stdint.h>

namespace opd2515_plug {

struct Limits { uint8_t hotC, hotGap, riseGap, coolC, coolGap, backC, backGap; };
constexpr Limits kLow  = { 57u,  7u, 12u, 54u, 12u, 48u,  6u };   // up to 5 A into the battery
constexpr Limits kHigh = { 69u, 12u, 24u, 65u, 20u, 60u, 15u };   // above
constexpr int32_t  kHighMa        = 5000;
constexpr uint32_t kStillHighMs   = 30000u;   // a plug that was heated by more current gets this long to cool (OPLUS_USBTEMP_CHANGE_RANGE_TIME)
constexpr int32_t  kRiseDeciC     = 30;       // usbtemp_rise_fast_temp_low/_high
constexpr uint32_t kRiseMs        = 2000u;    // 30 looks of 50 ms there
constexpr int32_t  kNoDeciC       = 10000;    // not read
constexpr int32_t  kBattWarmDeciC = 500;      // usbtemp_batt_temp_low/_high: above it the distance to the battery counts
constexpr uint8_t  kLooks         = 3u;       // RETRY_COUNT
constexpr uint32_t kRestMs        = 300000u;  // USBTEMP_CC_RECOVER_INTERVAL
constexpr uint32_t kCoolingMs     = 60000u;   // so long the plug may stay hot at 5 V
constexpr uint32_t kOneCoolMs     = 60000u;   // so long cool where only one contact can be read
constexpr uint32_t kBoilingMs     = 10000u;   // and so long above kHigh.hotC, or when nobody can tell how hot
constexpr int32_t  kHotIclUa      = 1000000;  // and with this current at most
constexpr uint32_t kSeenMs        = 3000u;
constexpr uint8_t  kCapFull       = 61u;      // 100 mA
constexpr uint8_t  kCapWarm       = 30u;      // USBTEMP_CHARGING_CURRENT_LIMIT; also while nobody knows the temperature

struct Look {
    uint64_t now;
    bool     there;        // a charger is plugged in
    bool     battKnown;
    int32_t  battDeciC, ibatMa;
    bool     ok[2];        // read
    int32_t  deciC[2];
};

struct Plug {
    uint64_t seenAt;       // both read, 0 = never
    uint64_t highAt, tripAt;   // tripAt 0 while tripped: that was an earlier plug
    uint64_t oneAt;        // since then one contact is cool and the other not read
    int32_t  deciC[2], dropFrom[2];
    uint64_t wasAt[4];     // the last looks, newest first
    int32_t  was[4][2];
    bool     ok[2];
    bool     there, high, cooled, tripped, off;
    uint8_t  hot, rise, cool, back, boil;
};

enum Event : uint32_t { kEvCool = 1u, kEvCoolEnd = 2u, kEvTrip = 4u, kEvOff = 8u, kEvBack = 16u, kEvBackOne = 32u };

// The stock driver takes nothing from 100 C on: a short circuit reads like that. It looks every 50 ms and has switched off long before; here a
// contact that gets there may just have been hot, so it counts as too hot and not as unread. An open one reads -40 C.
constexpr int32_t kOverDeciC = 1000;
static inline bool plausible(int32_t deciC) { return deciC > -100 && deciC < kOverDeciC; }

static inline bool seen(const Plug &p, uint64_t now) { return p.seenAt != 0u && now - p.seenAt <= kSeenMs; }

// Most current for the pumps now, 0 = none at all and not more than 5 V.
static inline uint8_t cap(const Plug &p, uint64_t now) { return p.tripped ? 0u : (p.cooled || !seen(p, now)) ? kCapWarm : kCapFull; }
// Read, and nothing unusual about it.
static inline bool fine(const Plug &p, uint64_t now) { return cap(p, now) == kCapFull; }

// Look every 500 ms, whatever charges.
static inline bool nearHot(const Plug &p) { return (p.there && p.tripped) || p.cooled || p.deciC[0] >= kBattWarmDeciC || p.deciC[1] >= kBattWarmDeciC; }

static inline bool count(uint8_t &n, bool yes) {
    if (!yes) { n = 0u; return false; }
    if (n < 255u) n++;
    return n >= kLooks;
}

static inline uint32_t step(Plug &p, const Look &l) {
    if (l.there != p.there || !l.there) {
        const bool hot = p.tripped;             // a new plug has to be seen cold too
        p = {};
        p.there = l.there;
        p.tripped = hot;
        if (!l.there) return 0u;
    }
    bool all = true, any = false, over[2] = {};
    for (unsigned i = 0u; i < 2u; ++i) {
        const bool before = p.ok[i];
        p.ok[i] = l.ok[i] && plausible(l.deciC[i]);
        over[i] = l.ok[i] && l.deciC[i] >= kOverDeciC;
        p.deciC[i] = (p.ok[i] || over[i]) ? l.deciC[i] : 0;
        if (p.ok[i] && !before) p.dropFrom[i] = p.deciC[i];
        all = all && p.ok[i];
        any = any || p.ok[i] || over[i];
    }
    if (all) p.seenAt = l.now != 0u ? l.now : 1u;
    if (!any && !p.tripped) return 0u;          // nothing new; cap() gets lower by itself

    if (l.ibatMa > kHighMa) {
        p.high = true;
        p.highAt = l.now;
        for (unsigned i = 0u; i < 2u; ++i) p.dropFrom[i] = p.deciC[i];
    } else if (p.high) {
        const bool more = (p.ok[0] && p.deciC[0] - p.dropFrom[0] >= kRiseDeciC) || (p.ok[1] && p.deciC[1] - p.dropFrom[1] >= kRiseDeciC);
        if (more || l.now - p.highAt >= kStillHighMs) p.high = false;
    }
    const Limits &m = p.high ? kHigh : kLow;

    bool hot = false, worse = false, warm = false, cold = true, coldLow = true;
    for (unsigned i = 0u; i < 2u; ++i) {
        if (!p.ok[i] && !over[i]) continue;
        int32_t from = kNoDeciC;                // the lowest of the last two seconds
        for (unsigned k = 0u; k < 4u; ++k) {
            if (p.wasAt[k] != 0u && l.now - p.wasAt[k] <= kRiseMs && p.was[k][i] < from) from = p.was[k][i];
        }
        const int32_t t = p.deciC[i], gap = l.battKnown ? t - l.battDeciC : 0;
        if (over[i]) hot = true;
        else if (l.battKnown && l.battDeciC > kBattWarmDeciC) hot = hot || gap >= m.hotGap * 10;
        else hot = hot || t >= m.hotC * 10;
        worse = worse || (t > 300 && gap >= m.riseGap * 10 && t - from >= kRiseDeciC);
        warm = warm || (t >= 300 && (t >= m.coolC * 10 || gap >= m.coolGap * 10));
        cold = cold && t <= m.backC * 10 && gap <= m.backGap * 10;
        coldLow = coldLow && t <= kLow.backC * 10 && gap <= kLow.backGap * 10;
    }
    for (unsigned k = 3u; k > 0u; --k) {
        p.wasAt[k] = p.wasAt[k - 1u];
        for (unsigned i = 0u; i < 2u; ++i) p.was[k][i] = p.was[k - 1u][i];
    }
    p.wasAt[0] = l.now;
    for (unsigned i = 0u; i < 2u; ++i) p.was[0][i] = (p.ok[i] || over[i]) ? p.deciC[i] : kNoDeciC;
    p.rise = worse ? static_cast<uint8_t>(p.rise + (p.rise < 255u)) : 0u;

    uint32_t ev = 0u;
    if (p.tripped) {
        // It has been too hot: a contact that cannot be read now, or not any more, is taken for the hottest.
        const bool boiling = !all || p.deciC[0] >= kHigh.hotC * 10 || p.deciC[1] >= kHigh.hotC * 10;
        const bool stillHot = count(p.hot, hot || worse || boiling) && l.now - p.tripAt >= kCoolingMs;
        const bool stillBoiling = count(p.boil, boiling) && l.now - p.tripAt >= kBoilingMs;
        if (!p.off && (stillHot || stillBoiling)) { p.off = true; ev |= kEvOff; }
        if (count(p.back, coldLow && all) && (p.tripAt == 0u || l.now - p.tripAt >= kRestMs)) {
            p.tripped = p.off = p.cooled = p.high = false;
            p.hot = p.cool = p.back = p.boil = 0u;
            ev |= kEvBack;
        }
        // A thermistor that is broken for good would keep every later plug from charging after one hot one. The contact that can be read decides
        // for them, after a minute; more than kCapWarm they do not get, as before the trip. Not for the plug that got hot, and not when neither
        // can be read.
        const bool one = p.tripped && p.tripAt == 0u && p.ok[0] != p.ok[1] && coldLow;
        if (!one || p.oneAt == 0u || l.now - p.wasAt[1] > kSeenMs) p.oneAt = one ? (l.now != 0u ? l.now : 1u) : 0u;
        else if (l.now - p.oneAt >= kOneCoolMs) {
            p.tripped = p.off = p.cooled = p.high = false;
            p.hot = p.cool = p.back = p.boil = 0u;
            p.oneAt = 0u;
            ev |= kEvBackOne;
        }
        return ev;
    }
    if (count(p.hot, hot) || p.rise >= 2u) {
        p.tripped = true;
        p.tripAt = l.now != 0u ? l.now : 1u;
        p.hot = p.cool = p.back = p.boil = 0u;
        return kEvTrip;
    }
    if (!p.cooled && count(p.cool, warm)) {
        p.cooled = true;
        p.cool = p.back = 0u;
        ev |= kEvCool;
    } else if (p.cooled && count(p.back, cold && all)) {
        p.cooled = false;
        p.cool = p.back = 0u;
        ev |= kEvCoolEnd;
    }
    return ev;
}

// The adapter's own plug, as it tells it over UFCS (-50 = it does not know). Three answers in a row.
static inline bool adapterHot(uint8_t &n, int32_t plugC, int32_t ibatMa) {
    return count(n, plugC > -50 && plugC >= (ibatMa > kHighMa ? kHigh.hotC : kLow.hotC));
}

} // namespace opd2515_plug

// For the charging thread.
struct Opd2515PlugState {
    uint8_t cap;           // 100 mA, 0 = no direct charging and 5 V
    uint8_t fine;          // both thermistors read and nothing unusual
    uint8_t ok;            // bit 0 left, bit 1 right
    uint8_t off;           // hot at 5 V too: the input is off
    int16_t deciC[2];
};

#endif // OPD2515_PLUG_TEMP_H
