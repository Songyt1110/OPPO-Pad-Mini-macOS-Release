// SPDX-License-Identifier: BSD-2-Clause-Patent
// Mac host Gate C test for OPD2515 67W Fast Charging protocol & safety core.
// Directly #includes production header Opd2515FastChgProto.h (zero copy!).

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <initializer_list>

#include "../board/opd2515/package/Opd2515FastChgProto.h"

using namespace opd2515_fastchg;

static void testSoccpFramingAndPdo(void) {
    uint8_t getPkt[24] = {};
    buildSoccpPropGetPkt(getPkt, kPropChgType);
    assert(getLe32(getPkt + 0) == 0x800au);
    assert(getLe32(getPkt + 4) == 1u);
    assert(getLe32(getPkt + 8) == 0x301u);
    assert(getLe32(getPkt + 12) == 0u);
    assert(getLe32(getPkt + 16) == 7u);
    assert(getLe32(getPkt + 20) == 0u);

    uint8_t setPkt[24] = {};
    buildSoccpPropSetPkt(setPkt, kPropFixedPdMv, 9000);
    assert(getLe32(setPkt + 8) == 0x300u);
    assert(getLe32(setPkt + 16) == 0x47u);
    assert(getLe32(setPkt + 20) == 9000u);
    assert(isValidFixedPdMv(5000u));
    assert(isValidFixedPdMv(9000u));
    assert(isValidFixedPdMv(12000u));
    assert(!isValidFixedPdMv(15000u));
    assert(!isValidFixedPdMv(0u));

    uint8_t req[16] = {};
    buildPpsReadBufReqPkt(req);
    assert(getLe32(req + 8) == 0x10004u);
    assert(getLe32(req + 12) == 0x200u);

    // Synthesize a 528B 0x10004 RX packet with 1 Fixed PDO (9V/2A) + 1 PPS APDO (3.3-11V/5A)
    uint8_t rx[528] = {};
    putLe32(rx + 0, kBattmgrOwner);
    putLe32(rx + 4, kMsgTypeReqResp);
    putLe32(rx + 8, kOpPpsReadBuf);
    putLe32(rx + 12, 5000u);  // imax
    putLe32(rx + 16, 11000u); // vmax
    // Fixed 9V/2A: type=0, v=180 (0xb4)<<10, i=200 (0xc8)
    const uint32_t fixed9v2a = (180u << 10) | 200u;
    // PPS 3.3V..11.0V @ 5.0A: type=3<<30, max=110<<17, min=33<<8, cur=100 (5000/50)
    const uint32_t pps11v5a = (3u << 30) | (110u << 17) | (33u << 8) | 100u;
    putLe32(rx + 20, fixed9v2a);
    putLe32(rx + 24, pps11v5a);
    putLe32(rx + 12 + 512, 36u); // declared size

    uint32_t pdos[kPpsMaxPdos] = {};
    uint32_t cnt = 0u, vmax = 0u, imax = 0u;
    assert(parsePpsReadBufResp(rx, sizeof(rx), pdos, &cnt, &vmax, &imax));
    assert(cnt == 2u && vmax == 11000u && imax == 5000u);

    const PdoInfo p0 = decodePdo(pdos[0]);
    assert(p0.type == 0u && p0.minMv == 9000u && p0.maxMv == 9000u && p0.maxMa == 2000u);
    const PdoInfo p1 = decodePdo(pdos[1]);
    assert(p1.type == 3u && p1.minMv == 3300u && p1.maxMv == 11000u && p1.maxMa == 5000u);

    // Charger type mapping
    bool need8 = false;
    assert(mapChargerType(6u, 1u, &need8) == 6u && !need8); // PD skips prop8
    assert(mapChargerType(2u, 1u, &need8) == 13u && need8); // subtype override
    assert(mapChargerType(9u, 0u, &need8) == 2u && need8);
    assert(mapChargerType(17u, 0u, &need8) == 9u && need8);
    assert(isUsbDataHostType(0u));
    assert(isUsbDataHostType(1u));
    assert(isUsbDataHostType(3u));
    assert(!isUsbDataHostType(2u));
    assert(!isUsbDataHostType(6u));
    assert(!isConfirmedWallCharger(false, 2u)); // fail-closed when prop7 missing!
    assert(!isConfirmedWallCharger(true, 0u));
    assert(!isConfirmedWallCharger(true, 1u));
    assert(!isConfirmedWallCharger(true, 3u));
    assert(isConfirmedWallCharger(true, 2u));
    assert(isConfirmedWallCharger(true, 6u));
}

static void testWas4783AndSc8547(void) {
    assert(decodeWas4783Route(0x05u) == kWasRouteUsb);
    assert(decodeWas4783Route(0x0fu) == kWasRouteFastChg);
    assert(decodeWas4783Route(0x0au) == kWasRouteAudio);
    assert(decodeWas4783Route(0x00u) == kWasRouteOpen);

    // Watchdog encoding
    assert(encodeSc8547Wdt(0u) == 0);
    assert(encodeSc8547Wdt(200u) == 1);
    assert(encodeSc8547Wdt(500u) == 2);
    assert(encodeSc8547Wdt(1000u) == 3);
    assert(encodeSc8547Wdt(3000u) == 4);
    assert(encodeSc8547Wdt(30000u) == 5);
    assert(encodeSc8547Wdt(30001u) == -1);

    // ChgCtrl master/slave D vs G
    assert(sc8547ChgCtrlVal(kScId8547D, false, true)  == 0x80u);
    assert(sc8547ChgCtrlVal(kScId8547D, false, false) == 0x00u);
    assert(sc8547ChgCtrlVal(kScId8547D, true,  true)  == 0x81u);
    assert(sc8547ChgCtrlVal(kScId8547D, true,  false) == 0x01u);
    assert(sc8547ChgCtrlVal(kScId8547G, true,  true)  == 0x84u);

    // 10-byte BE 12-bit ADC decode:
    //   IBUS=1600 -> 3000 mA, VBUS=2933 -> 10998 mV, VAC=2200 -> 11000 mV,
    //   VSYS=3200 -> 4000 mV, VBAT=3400 -> 4250 mV
    const uint8_t adc[10] = {
        0xf6, 0x40, // top 4 bits masked -> 0x640 = 1600 -> 3000 mA
        0x0b, 0x75, // 2933 -> 10998 mV
        0x08, 0x98, // 2200 -> 11000 mV
        0x0c, 0x80, // 3200 -> 4000 mV
        0x0d, 0x48, // 3400 -> 4250 mV
    };
    const Sc8547Adc a = decodeSc8547Adc10(adc);
    assert(a.ibusMa == 3000u);
    assert(a.vbusMv == 10998u);
    assert(a.vacMv  == 11000u);
    assert(a.vsysMv == 4000u);
    assert(a.vbatMv == 4250u);

    // Fault decoding
    assert(decodeSc8547Faults(0x04u, 0x00u, 0x00u, 0x00u) == 0u); // bit2 is running stat, NOT fault!
    const uint32_t f = decodeSc8547Faults(0x80u, 0x08u, 0x04u, 0x50u);
    assert((f & kScFaultTsd) && (f & kScFaultWdt) && (f & kScFaultPmidOvp) &&
           (f & kScFaultVbatOvp) && (f & kScFaultVbusOvp));
}

static void testSuperVoocCodecAndIdent(void) {
    // RX head decoding: SVOOC ask_fastchg (head=4, mesg=4 -> (4<<5)|(4<<1) = 0x88)
    const VoocRxFrame f1 = decodeVoocRx(0x88u);
    assert(f1.valid && f1.type == kVoocSvooc && f1.replyHead == 0x1u && f1.mesg == 0x04u && !f1.moveHead);
    // Moved SVOOC frame (mhead=4, mesg=0x0c -> (4<<4)|0x0c = 0x4c)
    const VoocRxFrame f2 = decodeVoocRx(0x4cu);
    assert(f2.valid && f2.type == kVoocSvooc && f2.replyHead == 0x1u && f2.mesg == 0x0cu && f2.moveHead);
    // VOOC20/VOOC30 ambiguity 0xb0..0xbf resolves to VOOC20
    const VoocRxFrame f3 = decodeVoocRx(0xb4u);
    assert(f3.valid && f3.type == kVooc20 && f3.replyHead == 0x5u && !f3.moveHead);

    // TX 10-bit rbit10 encoding round-trip
    uint8_t r2c = 0u, r2d = 0u;
    encodeVoocTx(0x1u, 0x2au, false, &r2c, &r2d);
    const uint16_t raw10 = static_cast<uint16_t>((static_cast<uint16_t>(r2c) << 8) | r2d);
    const uint16_t unrev = rbit10(raw10);
    assert((unrev & 0x7u) == 0x1u);
    assert(((unrev >> 3) & 0x7fu) == 0x2au);

    // SuperVOOC cmd 0x0c 14-bit permutation: verify bijective coverage across all 14 single-bit vectors!
    uint16_t seenMask = 0u;
    for (unsigned b = 0u; b < 14u; ++b) {
        const uint8_t rl = (b < 7u) ? static_cast<uint8_t>(1u << b) : 0u;
        const uint8_t rh = (b >= 7u) ? static_cast<uint8_t>(1u << (b - 7u)) : 0u;
        uint8_t p1 = 0u, p2 = 0u;
        uint16_t local = 0u;
        svoocEncodeIdent(rl, rh, &p1, &p2, &local);
        const uint16_t combined = static_cast<uint16_t>(p1 | (static_cast<uint16_t>(p2) << 7));
        // Exactly 1 bit set in output and never collides with previous bits
        assert(combined != 0u && (combined & (combined - 1u)) == 0u);
        assert((seenMask & combined) == 0u);
        seenMask |= combined;
        assert(svoocVerifyIdent(local, local));
        assert(svoocVerifyIdent(static_cast<uint16_t>(local | 0x0101u), local)); // masked by 0xfefe
        assert(!svoocVerifyIdent(static_cast<uint16_t>(local ^ 0x0002u), local));
    }
    assert(seenMask == 0x3fffu);

    // VBAT & current payload encoding
    assert(svoocEncodeVbatPayload(3404) == rbitN(0u, 7u));
    assert(svoocEncodeVbatPayload(4004) == rbitN(60u, 7u));
    assert(svoocEncodeVbatPayload(5000) == rbitN(125u, 7u)); // clamped
    assert(svoocEncodeCurrPayload(61u) == rbitN(61u, 7u));
    assert(svoocEncodeCurrPayload(99u) == rbitN(61u, 7u));   // clamped at 6.1A (67W)

    // Full virtual OPPO 67W SuperVOOC adapter loopback simulation
    SvoocFsm fsm;
    svoocFsmInit(fsm, 61u);
    auto mkSvooc = [](uint8_t m) -> uint8_t { return static_cast<uint8_t>((4u << 5) | ((m & 0xfu) << 1)); };

    // Invalid noise ignored until 0xa8/0x54/0x88/0x44 first frame
    assert(!svoocFsmOnRx(fsm, 0x12u, 0, 5000, 4000, 4000, 0, true).sendTx);
    assert(!fsm.firstFrameOk);
    // Initial 0xa8 (head=5, mesg=4) MUST be answered with SVOOC replyHead=0x1, payload=0x06 -> 0x02, 0x30
    // so the adapter upgrades to SuperVOOC!
    auto o = svoocFsmOnRx(fsm, 0xa8u, 0, 5000, 4000, 4000, 0, true);
    assert(fsm.firstFrameOk && o.sendTx && !o.apAllowFastchg);
    assert(fsm.protoType == kVoocSvooc && fsm.replyHead == 0x1u && fsm.headRetry == 2u);
    assert(o.reg2c == 0x02u && o.reg2d == 0x30u);

    // Verify 3-frame SVOOC -> 3-frame VOOC30 -> VOOC20 fallback when adapter never upgrades
    {
        SvoocFsm fb;
        svoocFsmInit(fb, 20u);
        for (int i = 0; i < 3; ++i) {
            auto r = svoocFsmOnRx(fb, 0xa8u, 0, 5000, 4000, 4000, 0, true);
            assert(fb.protoType == kVoocSvooc && fb.replyHead == 0x1u && r.reg2c == 0x02u && r.reg2d == 0x30u);
        }
        // Frame 4 switches to VOOC30 (replyHead=0x6, payload=0x0c -> txL=0x66, rbit8=0x66, <<2=0x0198)
        for (int i = 0; i < 4; ++i) {
            auto r = svoocFsmOnRx(fb, 0xa8u, 0, 5000, 4000, 4000, 0, true);
            assert(fb.protoType == kVooc30 && fb.replyHead == 0x6u && r.reg2c == 0x01u && r.reg2d == 0x98u);
        }
        // Frame 8 switches to VOOC20 (replyHead=0x5, payload=0x04 -> txL=0x25, rbit8=0xa4, <<2=0x0290)
        auto r = svoocFsmOnRx(fb, 0xa8u, 0, 5000, 4000, 4000, 0, true);
        assert(fb.protoType == kVooc20 && fb.replyHead == 0x5u && r.reg2c == 0x02u && r.reg2d == 0x90u);
        // Shifted 0x54 (RX moveHead=true) is decoded as 0xa8, TX stays unshifted (SC8547D wire truth)
        auto rs = svoocFsmOnRx(fb, 0x54u, 0, 5000, 4000, 4000, 0, true);
        assert(rs.sendTx && rs.reg2c == 0x02u && rs.reg2d == 0x90u);
    }

    // cmd 0x0c identification (6 frames)
    const uint16_t rng = 0x532au;
    o = svoocFsmOnRx(fsm, mkSvooc(0x0cu), rng, 5000, 4000, 4000, 0, true);
    assert(o.sendTx && fsm.identStep == 5u);
    o = svoocFsmOnRx(fsm, mkSvooc(0x00u), 0, 5000, 4000, 4000, 0, true);
    assert(o.sendTx && fsm.identStep == 4u);
    const uint16_t loc = fsm.codeIdLocal;
    for (int sh = 12; sh >= 0; sh -= 4) {
        o = svoocFsmOnRx(fsm, mkSvooc(static_cast<uint8_t>((loc >> sh) & 0xfu)), 0, 5000, 4000, 4000, 0, true);
        assert(o.sendTx && o.reg2c == 0x02u && o.reg2d == 0x10u);
    }
    assert(fsm.idOk && !o.abortSession && fsm.askCmd == 0xffu);

    // cmd 0x05 model ID = 0x37
    o = svoocFsmOnRx(fsm, mkSvooc(0x05u), 0, 5000, 4000, 4000, 0, true);
    assert(o.sendTx && o.reg2c == 0x02u && o.reg2d == 0x28u);
    o = svoocFsmOnRx(fsm, mkSvooc(0x03u), 0, 5000, 4000, 4000, 0, true);
    o = svoocFsmOnRx(fsm, mkSvooc(0x07u), 0, 5000, 4000, 4000, 0, true);
    assert(fsm.adapterModel == 0x37u && fsm.askCmd == 0xffu);

    // cmd 0x0d battery curve (6 frames, exact OPD2515 reg[0x2d] bytes)
    const uint8_t exp2d[6] = { 0x7eu, 0x05u, 0x7eu, 0x1au, 0x01u, 0x3du };
    o = svoocFsmOnRx(fsm, mkSvooc(0x0du), 0, 5000, 4000, 4000, 0, true);
    assert(o.sendTx && o.reg2c == 0x02u && o.reg2d == 0x18u);
    for (int i = 0; i < 6; ++i) {
        o = svoocFsmOnRx(fsm, mkSvooc(static_cast<uint8_t>((i / 2) + 1)), 0, 5000, 4000, 4000, 0, true);
        assert(o.sendTx && o.reg2c == 0x02u && o.reg2d == exp2d[i]);
    }
    assert(fsm.fastchgAllow && fsm.askCmd == 0xffu);

    // cmd 0x04 allow fastchg -> [0x2c]=0x02, [0x2d]=0x70
    o = svoocFsmOnRx(fsm, mkSvooc(0x04u), 0, 5000, 4000, 4000, 0, true);
    assert(o.sendTx && o.reg2c == 0x02u && o.reg2d == 0x70u && o.apAllowFastchg);

    // cmd 0x02 IS_VBUS_OK (LOW / HIGH / OK)
    o = svoocFsmOnRx(fsm, mkSvooc(0x02u), 0, 8050, 4000, 4000, 0, true); // delta=50 < 100 -> LOW (0x10)
    assert(o.reg2d == 0x10u && !o.enableMasterCp);
    o = svoocFsmOnRx(fsm, mkSvooc(0x02u), 0, 8250, 4000, 4000, 0, true); // delta=250 > 200 -> HIGH (0x20)
    assert(o.reg2d == 0x20u && !o.enableMasterCp);
    o = svoocFsmOnRx(fsm, mkSvooc(0x02u), 0, 8150, 4000, 4000, 0, true); // delta=150 -> OK (0x30)
    assert(o.reg2d == 0x30u && o.enableMasterCp);

    // cmd 0x03 ASK_CURRENT_LEVEL -> 61 (0x3d)
    o = svoocFsmOnRx(fsm, mkSvooc(0x03u), 0, 8150, 4000, 4000, 0, true);
    assert(o.reg2c == 0x02u && o.reg2d == 0x3du);

    // Dynamic current change triggers 0x7f on cmd 0x01 (5 retries, stock @ 0x201e18)
    svoocFsmSetTargetCurr(fsm, 35u);
    assert(fsm.currChangeReq == 5u);
    o = svoocFsmOnRx(fsm, mkSvooc(0x01u), 0, 8150, 4000, 4000, 0, true);
    assert(o.reg2c == 0x02u && o.reg2d == 0x7fu && o.writePredataSame && fsm.adjustState == 1u);
    o = svoocFsmOnRx(fsm, mkSvooc(0x03u), 0, 8150, 4000, 4000, 0, true);
    assert(o.reg2c == 0x02u && o.reg2d == 35u && fsm.adjustState == 2u);
    // TX_FAIL on cmd 0x03 re-arms 0x7f with 5 retries and increments adjustFailCnt
    assert(svoocFsmOnTxFail(fsm, 0x0au) == kTxFailLevelAgain);
    assert(fsm.currChangeReq == 5u && fsm.adjustFailCnt == 1u && fsm.adjustState == 0u);
    o = svoocFsmOnRx(fsm, mkSvooc(0x01u), 0, 8150, 4000, 4000, 0, true);
    assert(o.reg2d == 0x7fu);
    o = svoocFsmOnRx(fsm, mkSvooc(0x03u), 0, 8150, 4000, 4000, 0, true);
    assert(o.reg2d == 35u && fsm.adjustState == 2u);

    // Normal cmd 0x01 heartbeat with compensated vbat clears adjustState & adjustFailCnt
    o = svoocFsmOnRx(fsm, mkSvooc(0x01u), 0, 8150, 4020, 4000, 2000, true);
    assert(o.reg2c == 0x02u && o.writePredataSame && o.reg2d < 126u);
    assert(fsm.adjustState == 0u && fsm.adjustFailCnt == 0u);

    // Watchdog re-arms when adapter ignores all 5 0x7f replies, and flags stuck when exhausted
    svoocFsmSetTargetCurr(fsm, 20u);
    for (int i = 0; i < 5; ++i) {
        o = svoocFsmOnRx(fsm, mkSvooc(0x01u), 0, 8150, 4020, 4000, 3500, true);
        assert(o.reg2d == 0x7fu);
    }
    assert(fsm.currChangeReq == 0u && fsm.sentCurrLevel == 35u);
    bool stuck = false;
    assert(!svoocFsmPollCurrWatchdog(fsm, 3500u, &stuck) && !stuck); // 1/3
    assert(!svoocFsmPollCurrWatchdog(fsm, 3500u, &stuck) && !stuck); // 2/3
    assert(svoocFsmPollCurrWatchdog(fsm, 3500u, &stuck) && !stuck);  // 3/3 -> re-arm
    assert(fsm.currChangeReq == 5u && fsm.adjustFailCnt == 1u);
    // Exhaust remaining retry cycles while adapter ignores 0x7f -> stuck=true
    for (int cyc = 0; cyc < 3; ++cyc) {
        fsm.currChangeReq = 0u;
        fsm.adjustState = 1u;
        for (int t = 0; t < 3; ++t) (void)svoocFsmPollCurrWatchdog(fsm, 3500u, &stuck);
    }
    assert(stuck);

    // Far less than wanted for half a minute: noted once, the level is not told again.
    svoocFsmInit(fsm, 61u);
    fsm.sentCurrLevel = 61u;
    uint32_t noted = 0u;
    for (int t = 0; t < 400; ++t) {
        if (svoocFsmLowCurrent(fsm, 1530u)) noted++;
        assert(!svoocFsmPollCurrWatchdog(fsm, 1530u, &stuck) && !stuck);
    }
    assert(noted == 1u && fsm.currChangeReq == 0u);
    assert(!svoocFsmLowCurrent(fsm, 5800u) && fsm.lowTicks == 0u);
}

static void testDualCpAndSafety(void) {
    DualCpState cp = { false, 0u };
    assert(!evalSlaveCpHyst(cp, 1300u, 1400u, 1100u, 3u));
    assert(evalSlaveCpHyst(cp, 1400u, 1400u, 1100u, 3u));  // turn on slave immediately
    assert(evalSlaveCpHyst(cp, 1000u, 1400u, 1100u, 3u));  // debounce 1/3
    assert(evalSlaveCpHyst(cp, 1000u, 1400u, 1100u, 3u));  // debounce 2/3
    assert(!evalSlaveCpHyst(cp, 1000u, 1400u, 1100u, 3u)); // debounce 3/3 -> turn off slave

    // Safety guardrails
    assert(checkFastChgSafety(true, 2u, 3000, 3950u, 50u, 0u, false, true) == kSafeOk);
    assert(checkFastChgSafety(false, 2u, 3000, 3950u, 50u, 0u, false, true) == kSafeRejectUnplugged);
    assert(checkFastChgSafety(true, 1u, 3000, 3950u, 50u, 0u, false, true) == kSafeRejectUsbHost);
    assert(checkFastChgSafety(true, 1u, 3000, 3950u, 50u, 0u, false, false) == kSafeOk);
    assert(checkFastChgSafety(true, 2u, 4600, 3950u, 50u, 0u, false, true) == kSafeRejectTemp);
    assert(checkFastChgSafety(true, 2u, 400,  3950u, 50u, 0u, false, true) == kSafeRejectTemp);
    assert(checkFastChgSafety(true, 2u, 3000, 4600u, 50u, 0u, false, true) == kSafeRejectVbat);
    assert(checkFastChgSafety(true, 2u, 3000, 3950u, 90u, 0u, false, true) == kSafeOk);
    assert(checkFastChgSafety(true, 2u, 3000, 3950u, 91u, 0u, false, true) == kSafeRejectSoc);
    assert(checkFastChgSafety(true, 2u, 3000, 3950u, 80u, 0u, true, true) == kSafeRejectLimitPaused);

    // The row a session begins with (device tree, svooc_charge_strategy)
    SvoocCurveState c;
    struct { uint32_t soc; int32_t t; uint32_t mv; uint8_t level; } kStart[] = {
        { 20u, 2800, 3900u, 61u }, { 40u, 3600, 4200u, 56u }, { 40u, 3600, 4350u, 45u }, { 40u, 3600, 4520u, 29u },
        { 40u, 3600, 4545u, 15u }, { 40u, 3000, 4545u, 10u }, { 40u, 3000, 4555u, 0u },
        { 55u, 3600, 4100u, 61u }, { 56u, 3600, 4100u, 35u }, { 70u, 3000, 4050u, 30u }, { 80u, 3000, 4100u, 30u }, { 80u, 3600, 4100u, 30u },
        { 88u, 3000, 4100u, 20u }, { 88u, 3600, 4100u, 25u }, { 90u, 3000, 4000u, 20u }, { 91u, 3000, 4000u, 0u },
        { 30u, 4200, 4000u, 61u }, { 30u, 4450, 4000u, 20u }, { 55u, 4450, 4000u, 20u },
        { 56u, 4450, 4000u, 0u }, { 30u, 4450, 4001u, 0u },   // "oplus_spec,vooc_warm_soc_thr" = 55, "..._vol_thr" = 4000 (live.dts:24414-24415)
        { 30u,  800, 3900u, 29u }, { 45u,  800, 3900u, 25u }, { 60u,  800, 3900u, 15u }, { 30u, 1400, 3900u, 37u }, { 70u, 1400, 3900u, 25u },
        { 30u, 1800, 3900u, 61u }, { 45u, 1800, 3900u, 40u }, { 80u, 1800, 3900u, 25u }, { 30u, 400, 3900u, 0u }, { 30u, 4600, 3900u, 0u },
    };
    for (const auto &k : kStart) assert(svoocCurveSelect(c, k.soc, k.t, k.mv) == k.level);
    for (uint8_t b = 0u; b < kSvoocBands; ++b) {
        const SvoocCurveBand &d = kSvoocCurves[b];
        assert(d.first <= d.last && d.last < sizeof(kSvoocRows) / sizeof(kSvoocRows[0]));
        for (uint8_t i : d.start) assert(d.first + i <= d.last);
        for (uint8_t r = d.first; r < d.last; ++r) {
            assert(kSvoocRows[r].ibusLevel > kSvoocRows[r + 1u].ibusLevel && kSvoocRows[r].vbatMv <= kSvoocRows[r + 1u].vbatMv);
        }
        assert(b == 0u || d.fromCentiC > kSvoocCurves[b - 1u].fromCentiC);
    }
    assert(checkFastChgSafety(true, 2u, 3000, 3950u, 50u, kScFaultWdt, false, true) == kSafeRejectCpFault);
    assert(checkFastChgSafety(true, 2u, 3000, 3950u, 50u, 0u, true, true) == kSafeRejectLimitPaused);
}

static void testThermalCgclTimeCurveAndBuck(void) {
    // Stock cgcl shell-temp table (live.dts:38368) with 1 C hysteresis
    CgclState cg = {};
    assert(evalSvoocCgcl(cg, 380) == 61u && cg.idx == 0u); // <=38.0 C stays 61
    assert(evalSvoocCgcl(cg, 381) == 35u && cg.idx == 1u); // >38.0 C -> 35
    assert(evalSvoocCgcl(cg, 375) == 35u && cg.idx == 1u); // 37.5 C holds inside 37..40 hyst
    assert(evalSvoocCgcl(cg, 401) == 25u && cg.idx == 2u); // >40.0 C -> 25
    assert(evalSvoocCgcl(cg, 421) == 20u && cg.idx == 3u); // >42.0 C -> 20
    assert(evalSvoocCgcl(cg, 431) == 15u && cg.idx == 4u); // >43.0 C -> 15
    assert(evalSvoocCgcl(cg, 420) == 15u && cg.idx == 4u); // holds at 42.0 C
    assert(evalSvoocCgcl(cg, 419) == 20u && cg.idx == 3u); // <42.0 C -> 20
    assert(evalSvoocCgcl(cg, 369) == 61u && cg.idx == 0u); // <37.0 C -> 61
    // Direct jump on hot start
    cg.idx = 0u;
    assert(evalSvoocCgcl(cg, estimateShellDeciC(4200)) == 15u && cg.idx == 4u); // 42C bat -> 44C shell

    assert(thermalPressureMaxLevel(0u) == 61u);
    assert(thermalPressureMaxLevel(1u) == 30u);
    assert(thermalPressureMaxLevel(2u) == 20u);
    assert(thermalPressureMaxLevel(3u) == 15u);

    // The time rows (60 readings of 500 ms, then four that agree), whatever the state of charge does meanwhile
    SvoocCurveState cs;
    assert(svoocCurveSelect(cs, 20u, 3600, 3900u) == 61u);
    int n = 0;
    while (svoocCurveStep(cs, 3900u, 6000u, 500u) == 61u) n++;
    assert(n == 62 && svoocCurveLevel(cs) == 60u);
    n = 0;
    while (svoocCurveStep(cs, 3900u, 5900u, 500u) != 50u) n++;
    assert(n > 400 && n < 440);
    for (int i = 0; i < 5000; ++i) assert(svoocCurveStep(cs, 4200u, 5000u, 500u) == 50u);
    // Above the voltage: one row further every four readings; shorter calls add up
    int k = 0;
    while (svoocCurveStep(cs, 4515u, 4900u, 250u) == 50u) k++;
    assert(k >= 6 && k <= 7 && svoocCurveLevel(cs) == 45u);
    for (uint8_t want : { 40u, 35u, 30u, 29u }) {
        for (int i = 0; i < 4; ++i) (void)svoocCurveStep(cs, 4515u, 3000u, 500u);
        assert(svoocCurveLevel(cs) == want);
    }
    for (int i = 0; i < 100; ++i) assert(svoocCurveStep(cs, 4515u, 2900u, 500u) == 29u);
    // More current than told: the voltage says nothing yet
    for (int i = 0; i < 100; ++i) assert(svoocCurveStep(cs, 4545u, 4000u, 500u) == 29u);
    // Full: one reading above 4560 mV or six above 4550 mV
    SvoocCurveState cf = cs;
    assert(svoocCurveStep(cf, 4561u, 2900u, 500u) == 0u);
    cf = cs;
    for (int i = 0; i < 5; ++i) assert(svoocCurveStep(cf, 4555u, 4000u, 500u) != 0u);
    assert(svoocCurveStep(cf, 4555u, 4000u, 500u) == 0u);
    // The last row of normal_high is 1.5 A and stays
    assert(svoocCurveSelect(cs, 88u, 3600, 4545u) == 15u);
    for (int i = 0; i < 50; ++i) assert(svoocCurveStep(cs, 4545u, 1500u, 500u) == 15u);
    // Leaving the band
    assert(svoocCurveSelect(cs, 40u, 3000, 4000u) == 61u);
    assert(!svoocCurveBandLeft(cs, 3700) && svoocCurveBandLeft(cs, 4400) && !svoocCurveBandLeft(cs, 2050) && svoocCurveBandLeft(cs, 1990));
    assert(svoocCurveSelect(cs, 40u, 1800, 4000u) == 40u);
    assert(svoocCurveBandLeft(cs, 2100) && !svoocCurveBandLeft(cs, 1550) && svoocCurveBandLeft(cs, 1499));

    // "Fast": by the cell voltage alone, no time limits, on up to 97 %; never more at a voltage than the stock curve of that temperature allows
    {
        SvoocCurveState stock = {}, fast = {};
        assert(svoocCurveSelect(stock, 60u, 2500, 4100u) == 30u && svoocCurveSelect(fast, 60u, 2500, 4100u, true) == 61u);
        assert(svoocCurveSelect(fast, 60u, 2500, 4200u, true) == 56u && svoocCurveSelect(fast, 60u, 2500, 4300u, true) == 45u);
        assert(svoocCurveSelect(stock, 94u, 2500, 4400u) == 0u && svoocCurveSelect(fast, 94u, 2500, 4520u, true) == 29u);
        assert(svoocCurveSelect(fast, 98u, 2500, 4400u, true) == 0u && svoocCurveSelect(fast, 50u, 4501, 4000u, true) == 0u);
        assert(svoocCurveSelect(fast, 50u, 499, 4000u, true) == 0u && svoocCurveSelect(fast, 50u, 2500, 4551u, true) == 0u);
        for (int32_t t = 500; t <= 4500; t += 100)
            for (uint32_t mv = 3300u; mv <= 4560u; mv += 5u) {
                const uint8_t f = svoocCurveSelect(fast, 50u, t, mv, true), s0 = svoocCurveSelect(stock, 10u, t, mv);
                if (t >= 4400 && mv > 4000u) { assert(s0 == 0u && f <= 20u); continue; }   // the stock driver does not begin there
                assert(f == s0);   // what the stock driver gives an empty battery at this voltage
            }
        assert(svoocCurveSelect(fast, 40u, 2500, 4000u, true) == 61u);
        for (uint32_t i = 0; i < 1000u; ++i) assert(svoocCurveStep(fast, 4100u, 6000u, 500u, true) == 61u);
        assert(checkFastChgSafety(true, 2u, 3000, 4400u, 94u, 0u, false, true, true) == kSafeOk);
        assert(checkFastChgSafety(true, 2u, 4501, 4400u, 94u, 0u, false, true, true) == kSafeRejectTemp);
        assert(checkFastChgSafety(true, 2u, 3000, 4561u, 94u, 0u, false, true, true) == kSafeRejectVbat);
    }
    // Above 75 / 85 % the heat limit rises again only up to 3.0 / 2.0 A
    uint8_t hold = 61u;
    assert(svoocHoldThermalCap(hold, 35u, 60u) == 35u && svoocHoldThermalCap(hold, 61u, 60u) == 61u);
    assert(svoocHoldThermalCap(hold, 35u, 78u) == 35u && svoocHoldThermalCap(hold, 61u, 78u) == 35u);
    assert(svoocHoldThermalCap(hold, 25u, 78u) == 25u && svoocHoldThermalCap(hold, 61u, 78u) == 30u);
    assert(svoocHoldThermalCap(hold, 15u, 88u) == 15u && svoocHoldThermalCap(hold, 61u, 88u) == 20u);

    // Re-entry hysteresis gate
    SvoocThermalGate g = {};
    assert(!thermalGateAllows(g, false, 3000)); // invalid temp fail-closed
    assert(thermalGateAllows(g, true, 3000));
    thermalGateOnTrip(g, 4550);
    assert(g.overTempLocked);
    assert(!thermalGateAllows(g, true, 4100)); // still locked above 40.0 C
    assert(thermalGateAllows(g, true, 4000) && !g.overTempLocked); // unlocked at 40.0 C

    // Main buck thermal cap
    auto b0 = computeBuckThermalLimit(3500, true, false);
    assert(!b0.apply && !b0.capped); // cool untouched
    auto b1 = computeBuckThermalLimit(4600, true, false);
    assert(b1.apply && b1.capped && b1.fvMv == 4130 && b1.fccUa == 1000000);
    auto b2 = computeBuckThermalLimit(4600, false, true);
    assert(b2.apply && b2.capped && b2.fvMv == 4130 && b2.fccUa == 2000000);
    auto b3 = computeBuckThermalLimit(4000, true, true);
    assert(!b3.apply && b3.capped); // 39..41 C hold hysteresis
    auto b4 = computeBuckThermalLimit(3900, true, true);
    assert(b4.apply && !b4.capped && b4.fvMv == 4470 && b4.fccUa == 3300000);
    // "batt-them-thr" ... 350 450 530, "fv-mv" ... 4490 4470 4130 4130 (live.dts:38283-38288); 2 C back
    assert(computeBuckThermalLimit(3499, true, false).fvMv == 4490 && computeBuckThermalLimit(3500, true, false).fvMv == 4470);
    assert(computeBuckThermalLimit(3300, true, false, true).fvMv == 4470 && computeBuckThermalLimit(3299, true, false, true).fvMv == 4490);
    assert(!computeBuckThermalLimit(3600, true, false).apply && computeBuckThermalLimit(3600, true, false).fvLow);
    auto b5 = computeBuckThermalLimit(5300, true, true);
    assert(b5.apply && b5.capped && b5.fccUa == 0 && b5.fvMv == 4130);
}

static void testUsbPdAndPpsPolicy(void) {
    assert(isPdChargerType(6u) && isPdChargerType(7u) && isPdChargerType(8u));
    assert(!isPdChargerType(0u) && !isPdChargerType(1u) && !isPdChargerType(2u) &&
           !isPdChargerType(3u) && !isPdChargerType(9u) && !isPdChargerType(13u));

    // 1. Live-captured 100W USB-PD charger (7 PDOs: Fixed 5/9/12/15/20V + PPS 5-11V/5A + PPS 5-20V/5A)
    const uint32_t live100w[kPpsMaxPdos] = {
        0x0a01912cu, // 5V 3A
        0x0002d12cu, // 9V 3A
        0x0003c12cu, // 12V 3A
        0x0004b12cu, // 15V 3A
        0x000641f4u, // 20V 5A
        0xc8dc3264u, // PPS 5..11V 5A
        0xc9903264u, // PPS 5..20V 5A
    };
    const PdSelection s1 = selectBestPdProfile(live100w, 7u);
    assert(s1.hasPps && s1.ppsIdx == 5u); // prefers 11V-class APDO over 20V-class APDO!
    assert(s1.ppsMinMv == 5000u && s1.ppsMaxMv == 11000u && s1.ppsMaxMa == 5000u);
    assert(s1.hasFixedHv && s1.fixedMv == 9000u && s1.fixedMaxMa == 3000u); // prefers 9V over 12V

    // 2. Fixed-only PD charger (no PPS; 5V/3A, 9V/3A, 15V/3A, 20V/3.25A)
    const uint32_t fixedOnly[kPpsMaxPdos] = {
        (100u << 10) | 300u,
        (180u << 10) | 300u,
        (300u << 10) | 300u,
        (400u << 10) | 325u,
        0u, 0u, 0u
    };
    const PdSelection s2 = selectBestPdProfile(fixedOnly, 4u);
    assert(!s2.hasPps && s2.hasFixedHv && s2.fixedMv == 9000u && s2.fixedMaxMa == 3000u);

    // 3. 12V-only Fixed PD + underspec PPS (max 9V < 10V) -> Fixed 12V, PPS rejected
    const uint32_t fixed12v[kPpsMaxPdos] = {
        (100u << 10) | 300u,
        (240u << 10) | 200u,                                     // 12V 2A
        (3u << 30) | (90u << 17) | (33u << 8) | 60u,             // PPS 3.3..9V 3A (too low for 2:1 CP!)
        0u, 0u, 0u, 0u
    };
    const PdSelection s3 = selectBestPdProfile(fixed12v, 3u);
    assert(!s3.hasPps && s3.hasFixedHv && s3.fixedMv == 12000u && s3.fixedMaxMa == 2000u);

    // 4. Empty PDOs -> safe 5V fallback
    const PdSelection s0 = selectBestPdProfile(nullptr, 0u);
    assert(!s0.hasPps && !s0.hasFixedHv && s0.fixedMv == 5000u);

    // 5. Buck plan policy (cool / user-capped / warm / hot / 80% limit paused / disarmed)
    const PdBuckPlan pCool = computePdBuckPlan(s1, 2300, 61u, false);
    assert(pCool.enableCharging && pCool.fixedPdMv == 9000u &&
           pCool.iclUa == 3000000);
    const PdBuckPlan pArmCap = computePdBuckPlan(s1, 2300, 15u, false);
    assert(pArmCap.enableCharging && pArmCap.fixedPdMv == 9000u && pArmCap.iclUa == 1500000);
    const PdBuckPlan pWarm = computePdBuckPlan(s1, 4200, 61u, false);
    assert(pWarm.enableCharging && pWarm.fixedPdMv == 9000u);
    const PdBuckPlan pHot = computePdBuckPlan(s1, 4600, 61u, false);
    assert(pHot.enableCharging && pHot.fixedPdMv == 5000u && pHot.iclUa == 2000000);
    const PdBuckPlan pLim = computePdBuckPlan(s1, 2300, 61u, true);
    assert(!pLim.enableCharging && pLim.fixedPdMv == 5000u);
    const PdBuckPlan pOff = computePdBuckPlan(s1, 2300, 0u, false);
    assert(pOff.enableCharging && pOff.fixedPdMv == 5000u);

    // Which answer is the thread's. It waits for "5 V" while the battery driver's own settings are answered, in every order. The one that
    // counts is refused, the others are fine: refused is what the thread must hear.
    const uint32_t props[4] = { kPropFixedPdMv, kPropIclOrSusp, kPropFcc, kPropFvMv };
    for (unsigned first = 0u; first < 4u; ++first) {
        uint32_t waiting = kPropFixedPdMv, heard = 0u;
        int32_t res = -110;
        for (unsigned i = 0u; i < 4u; ++i) {
            const uint32_t prop = props[(first + i) % 4u];
            if (!setAnswerFor(waiting, prop, prop != kPropFixedPdMv)) continue;
            res = prop == kPropFixedPdMv ? 5 : 0;
            waiting = kNoSetProp;
            heard++;
        }
        assert(heard == 1u && res == 5);
    }
    assert(!setAnswerFor(kNoSetProp, kPropFixedPdMv, false));                                         // too late, nobody waits
    assert(setAnswerFor(kPropFixedPdMv, 0u, false) && !setAnswerFor(kPropFixedPdMv, 0u, true));       // a short answer names nothing

    // The charger is at 5 V again and nobody has told: two readings, taken later than the agreement and not the same one twice.
    PdLow low = {};
    assert(!pdVoltageGone(low, 9000u, 10000u, 5010, 11000u));          // from before it was up
    assert(!pdVoltageGone(low, 9000u, 10000u, 5010, 15000u) && !pdVoltageGone(low, 9000u, 10000u, 5010, 15000u));
    assert(pdVoltageGone(low, 9000u, 10000u, 5010, 20000u));
    low = {};
    for (uint64_t at = 15000u; at < 900000u; at += 5000u) {
        assert(!pdVoltageGone(low, 9000u, 10000u, at % 10000u == 0u ? 5010 : 8600, at));   // one odd reading, and a charger that sags
        PdLow none = {};
        assert(!pdVoltageGone(none, 0u, 10000u, 5010, at) && !pdVoltageGone(none, 5000u, 10000u, 5010, at + 1u));   // nothing agreed
    }
    low = {};
    assert(!pdVoltageGone(low, 12000u, 10000u, 0, 15000u) && !pdVoltageGone(low, 12000u, 10000u, 0, 20000u));   // no VBUS: the plug's edge tells it

    // 6. PPS pre-positioning & closed-loop voltage-step regulation
    assert(ppsComputePrePosMv(4000u, 5000u, 11000u) == 8200u);
    assert(ppsComputePrePosMv(4450u, 5000u, 20000u) == 9100u);
    assert(ppsComputePrePosMv(5500u, 5000u, 20000u) == kPpsHardMaxMv - (kPpsHardMaxMv % kPpsStepMv)); // hard <= 10.5V
    assert(!ppsIsPrePosReady(8050u, 4000u)); // too close to 2*VBAT (reverse current risk)
    assert(ppsIsPrePosReady(8200u, 4000u));  // clean window [8080..8450]
    assert(!ppsIsPrePosReady(8500u, 4000u)); // too high (inrush risk)
    assert(ppsAdjustPrePosMv(8200u, 7900u, 4000u, 5000u, 11000u) == 8400u);
    assert(ppsAdjustPrePosMv(8800u, 8600u, 4000u, 5000u, 11000u) == 8600u);

    uint32_t outMv = 0u, outMa = 0u;
    // Far below target -> +60mV smooth ramp
    ppsRegStep(8200u, 1500u, 3000u, 4050u, kPpsExitVbatMv, 5000u, 11000u, 5000u, &outMv, &outMa);
    assert(outMv == 8260u && outMa == 3300u);
    // Inside +/-120mA deadband -> hold steady
    ppsRegStep(8800u, 2950u, 3000u, 4100u, kPpsExitVbatMv, 5000u, 11000u, 5000u, &outMv, &outMa);
    assert(outMv == 8800u && outMa == 3300u);
    // Over-current (> +350mA) -> fast -80mV pullback
    ppsRegStep(9000u, 3450u, 3000u, 4100u, kPpsExitVbatMv, 5000u, 11000u, 5000u, &outMv, &outMa);
    assert(outMv == 8920u && outMa == 3300u);
    // Approaching CV cutoff (vbat >= 4520mV) -> step down -40mV
    ppsRegStep(9300u, 1800u, 3000u, 4525u, kPpsExitVbatMv, 5000u, 11000u, 5000u, &outMv, &outMa);
    assert(outMv == 9260u);
    // Hard ceiling clamp <= 10500mV and <= 5000mA even with 20V/5A APDO
    ppsRegStep(10480u, 2000u, 5000u, 4200u, kPpsExitVbatMv, 5000u, 20000u, 5000u, &outMv, &outMa);
    assert(outMv <= kPpsHardMaxMv && (outMv % kPpsStepMv) == 0u && outMa == 5000u);

    // 7. CV-handoff hysteresis latch prevents PPS <-> Fixed-PD bounce after OCV relaxation
    PpsHandoffGate hg = {};
    assert(ppsHandoffAllows(hg, 4450u, 85u));
    ppsHandoffOnExit(hg);
    assert(hg.latched);
    assert(!ppsHandoffAllows(hg, 4420u, 85u)); // OCV relaxed after CP off -> stays in Fixed PD buck
    assert(!ppsHandoffAllows(hg, 4280u, 82u)); // SOC still >= 80% -> stays latched
    assert(!ppsHandoffAllows(hg, 4350u, 75u)); // VBAT still > 4300mV -> stays latched
    assert(ppsHandoffAllows(hg, 4300u, 79u) && !hg.latched); // real discharge -> re-allows PPS
}

// oplus_chg_ufcs.c:4512-4570 with this tablet's device tree: over the limit eight times in a row, once a second, ends it.
static void testDirectOver(void) {
    assert(directMaxIbatMa(true, false) == 0x24b8);    // live.dts "oplus,ufcs_ibat_over_third"
    assert(directMaxIbatMa(false, false) == 0x2c88);   // "oplus,pps_ibat_over_third"
    assert(directMaxIbatMa(true, true) == 13600 && directMaxIbatMa(false, true) == 13600);   // "..._over_oplus"

    // An adapter that keeps 4 A although told 2.
    DirectOver o = {};
    unsigned n = 0u;
    while (directOverStep(o, 4000u, 2000u, 7000, 9400, 250u) == kOverNone) assert(++n < 100u);
    assert(n == 31u);                                  // the 32nd quarter of a second
    // The current comes down after a lower target: no reason to end.
    o = {};
    for (unsigned i = 0u; i < 400u; ++i) assert(directOverStep(o, i < 20u ? 4800u - i * 200u : 1100u, 1000u, 2000, 9400, 250u) == kOverNone);
    // Battery current.
    o = {};
    for (n = 0u; n < 7u; ++n) assert(directOverStep(o, 4000u, 4000u, 9401, 9400, 1000u) == kOverNone);
    assert(directOverStep(o, 4000u, 4000u, 9401, 9400, 1000u) == kOverBattery);
    o = {};
    for (n = 0u; n < 100u; ++n) assert(directOverStep(o, 4000u, 4000u, n % 8u == 7u ? 9400 : 9500, 9400, 1000u) == kOverNone);
    // It empties while it should charge (UFCS_IBAT_LOW_MIN_SINGLE).
    o = {};
    for (n = 0u; n < 7u; ++n) assert(directOverStep(o, 1000u, 4000u, -3100, 9400, 5000u) == kOverNone);
    assert(directOverStep(o, 1000u, 4000u, -3100, 9400, 5000u) == kOverBattery);
}

static void testBusUser(void) {
    volatile uint32_t who = kBusFree;
    assert(busTake(who, kBusSession) && !busTake(who, kBusConsole));
    busGive(who);
    assert(busTake(who, kBusConsole) && !busTake(who, kBusSession) && !busTake(who, kBusConsole));
    busGive(who);
    assert(busTake(who, kBusSession));
}

static void testSvoocKeep(void) {
    // Unplugged by hand: the contact says so at once.
    SvoocKeep k = {};
    assert(svoocKeepStep(k, true, 1, true, 1000u) == kKeepNone);
    assert(svoocKeepStep(k, false, 0, true, 2000u) == kKeepUnplugged && !k.kept);
    assert(svoocKeepStep(k, false, 0, false, 2200u) == kKeepNone);
    assert(svoocKeepStep(k, true, 1, false, 9000u) == kKeepPlugged && k.returns == 0u);
    // Without a fast session it is told at once too, whatever the contact says.
    assert(svoocKeepStep(k, false, 1, false, 10000u) == kKeepUnplugged);
    assert(svoocKeepStep(k, true, 1, false, 11000u) == kKeepPlugged);
    assert(svoocKeepStep(k, true, 1, false, 11200u) == kKeepNone);   // told once
    // The adapter begins anew: kept, counted; the table goes down two returns at a time.
    uint64_t t = 20000u;
    const uint8_t want[14] = { 61u, 61u, 61u, 60u, 60u, 50u, 50u, 40u, 40u, 30u, 30u, 20u, 20u, 20u };
    assert(svoocKeepLimit(0u, 61u) == 61u);
    for (uint32_t i = 0u; i < 14u; ++i, t += 10000u) {
        assert(svoocKeepStep(k, false, 1, true, t) == kKeepLost && k.kept);
        assert(svoocKeepStep(k, false, (i & 1u) ? -1 : 1, true, t + 200u) == kKeepNone && k.kept);
        assert(svoocKeepStep(k, true, 1, true, t + 1800u) == kKeepBack && !k.kept && k.returns == i + 1u);
        assert(svoocKeepLimit(k.returns, 61u) == want[i]);
        assert(svoocKeepLimit(k.returns, 15u) == 15u);
    }
    assert(k.returns >= kSvoocKeepOff);
    // Pulled while kept, or away for more than 3 s: everything begins again.
    assert(svoocKeepStep(k, false, 1, true, t) == kKeepLost);
    assert(svoocKeepStep(k, false, 0, true, t + 300u) == kKeepUnplugged && !k.kept && k.returns == 0u);
    assert(svoocKeepStep(k, true, 1, true, t + 5000u) == kKeepPlugged);
    assert(svoocKeepStep(k, false, 1, true, t + 6000u) == kKeepLost);
    assert(svoocKeepStep(k, true, 1, true, t + 9500u) == kKeepUnplugged && k.lostMs == 0u);
    assert(svoocKeepStep(k, true, 1, true, t + 9700u) == kKeepNone);
    // Six quiet minutes: counted from the beginning.
    k.returns = 5u;
    k.backMs = t + 10000u;
    assert(svoocKeepStep(k, false, 1, true, t + 380000u) == kKeepLost);
    assert(svoocKeepStep(k, true, 1, true, t + 381000u) == kKeepBack && k.returns == 1u);
}

static void testSvoocDamagedFrames(void) {
    const auto running = [](SvoocFsm &f) {
        svoocFsmInit(f, 61u);
        f.firstFrameOk = f.idOk = f.fastchgAllow = f.fastchgAllowedTx = f.modelDone = f.volAsked = f.pumpsOn = true;
        f.lastCmdHandled = 0x01u;
    };
    const auto rx = [](SvoocFsm &f, uint8_t b) { return svoocFsmOnRx(f, b, 0u, 8400u, 3970u, 3970, 4000u, true); };
    // One damaged frame between good ones is not answered and does no harm, two in a row end the session.
    for (const uint8_t bad : { 0x80u, 0x9cu, 0x9eu, 0xe2u, 0x02u }) {
        SvoocFsm f;
        running(f);
        for (int i = 0; i < 20; ++i) {
            const SvoocStepOut o = rx(f, bad);
            assert(o.garbled && !o.sendTx && !o.writePredataSame && !o.abortSession);
            assert(rx(f, 0x82u).sendTx);
        }
        assert(!rx(f, bad).abortSession);
        assert(rx(f, bad).abortSession);
    }
    // Not between two questions for the voltage, or the pumps off, or a level change on its way: at once.
    SvoocFsm f;
    running(f);
    f.lastCmdHandled = 0x03u;
    assert(rx(f, 0x80u).abortSession);
    running(f);
    f.pumpsOn = false;
    assert(rx(f, 0x80u).abortSession);
    running(f);
    f.adjustState = 1u;
    assert(rx(f, 0x80u).abortSession);
    // Lost answers: counted; before the curve is told the handshake starts again; a lost first level, too.
    running(f);
    for (int i = 0; i < 50; ++i) assert(svoocFsmOnTxFail(f, 0x0fu) == kTxFailCounted && svoocFsmOnTxFail(f, 0x08u) == kTxFailCounted);
    f.modelDone = false;
    assert(svoocFsmOnTxFail(f, 0x0fu) == kTxFailRestart && svoocFsmOnTxFail(f, 0x08u) == kTxFailCounted);
    f.volAsked = false;
    assert(svoocFsmOnTxFail(f, 0x08u) == kTxFailRestart && svoocFsmOnTxFail(f, 0x0au) == kTxFailCounted);
    running(f);
    f.volAsked = false;
    assert(!rx(f, 0x86u).abortSession);                        // cmd 0x03
    assert(svoocFsmOnTxFail(f, 0x0au) == kTxFailCounted && f.levelLost);
    assert(rx(f, 0x82u).abortSession);
}

// Adapters of other makers: "ufcs_charge_third_strategy" (live.dts:38515-38580), "pps_charge_third_strategy" (38750-38815).
static void testThirdPartyCurves(void) {
    SvoocCurveState c;
    struct { uint32_t soc; int32_t t; uint32_t mv; uint8_t ufcs, pps; } kStart[] = {
        { 20u,  800, 3900u, 29u, 29u }, { 50u,  800, 3900u, 25u, 25u }, { 60u,  800, 4000u, 15u, 15u },
        { 50u, 1400, 3900u, 37u, 37u }, { 70u, 1400, 3900u, 25u, 25u }, { 80u, 1400, 4200u, 20u, 20u },
        { 20u, 1800, 3900u, 40u, 50u }, { 50u, 1800, 3900u, 40u, 40u }, { 60u, 1800, 3900u, 30u, 30u }, { 80u, 1800, 3900u, 25u, 25u },
        { 20u, 3000, 3900u, 40u, 50u }, { 50u, 3000, 4231u, 40u, 45u }, { 60u, 3000, 3900u, 30u, 30u }, { 80u, 3000, 4481u, 10u, 10u },
        { 20u, 4000, 3900u, 40u, 50u }, { 50u, 4000, 4231u, 40u, 45u }, { 60u, 4000, 3900u, 35u, 35u }, { 80u, 4000, 4461u, 10u, 10u },
        { 20u, 4450, 4000u, 20u, 20u }, { 55u, 4450, 4000u, 20u, 20u }, { 56u, 4450, 4000u, 0u, 0u }, { 20u, 4450, 4001u, 0u, 0u },
        { 20u, 3000, 4501u, 0u, 0u },
        { 20u,  800, 4081u, 0u, 29u },      // "oplus,ufcs_full_cool_sw_vbat_third" = 4080; PPS has 4490 there
    };
    for (const auto &k : kStart) {
        assert(svoocCurveSelect(c, k.soc, k.t, k.mv, false, kCurveUfcs) == k.ufcs);
        assert(svoocCurveSelect(c, k.soc, k.t, k.mv, false, kCurvePps) == k.pps);
    }
    for (uint8_t b = 0u; b < kSvoocBands; ++b) {
        for (const SvoocCurveBand *t : { &kUfcsCurves[b], &kPpsCurves[b] }) {
            assert(t->fromCentiC == kSvoocCurves[b].fromCentiC && t->last < sizeof(kThirdRows) / sizeof(kThirdRows[0]));
            for (uint8_t i : t->start) assert(t->first + i <= t->last);
            for (uint8_t r = t->first; r < t->last; ++r) assert(kThirdRows[r].ibusLevel > kThirdRows[r + 1u].ibusLevel && kThirdRows[r].vbatMv <= kThirdRows[r + 1u].vbatMv);
            assert(t->fullMv <= 4500u);     // "oplus,ufcs_full_normal_hw_vbat_third"
        }
    }
    // A session that gets into the warm band goes on only with an empty battery
    bool again = false;
    assert(svoocCurveSelect(c, 50u, 4300, 3950u, false, kCurveUfcs) == 40u);
    assert(svoocCurveFollow(c, 50u, 4410, 3950u, 3000u, 500u, false, kCurveUfcs, &again) == 20u && again);
    assert(svoocCurveSelect(c, 50u, 4300, 4050u, false, kCurveUfcs) == 40u);
    assert(svoocCurveFollow(c, 50u, 4410, 4050u, 3000u, 500u, false, kCurveUfcs, &again) == 0u && again);
    // Never above 4 A over UFCS, whatever happens to the battery
    for (uint32_t soc = 0u; soc <= 90u; ++soc)
        for (int32_t t = 500; t <= 4500; t += 50)
            for (uint32_t mv = 3400u; mv <= 4500u; mv += 20u) assert(svoocCurveSelect(c, soc, t, mv, false, kCurveUfcs) <= 40u);
    // The last row's voltage passed for more than 2.5 s ends it; six above 4500 mV and one above 4520 mV do so in any row
    assert(svoocCurveSelect(c, 80u, 4000, 4465u, false, kCurveUfcs) == 10u);
    for (int i = 0; i < 50; ++i) assert(svoocCurveStep(c, 4470u, 1000u, 500u) == 10u);
    int n = 0;
    while (svoocCurveStep(c, 4471u, 1000u, 500u) != 0u) n++;
    assert(n == 3);
    assert(svoocCurveSelect(c, 30u, 3000, 4000u, false, kCurveUfcs) == 40u);
    n = 0;
    while (svoocCurveStep(c, 4501u, 5500u, 500u) != 0u) n++;
    assert(n == 5);
    assert(svoocCurveSelect(c, 30u, 3000, 4000u, false, kCurvePps) == 50u && svoocCurveStep(c, 4521u, 5500u, 500u) == 0u);
    // A cool battery over UFCS: six times above 4080 mV (oplus_chg_ufcs.c:4266)
    assert(svoocCurveSelect(c, 20u, 800, 4000u, false, kCurveUfcs) == 29u);
    n = 0;
    while (svoocCurveStep(c, 4090u, 2900u, 500u) != 0u) n++;
    assert(n == 5);
    // "Fast" keeps its currents, not other end voltages
    assert(svoocCurveSelect(c, 60u, 2500, 4000u, true, kCurveUfcs) == 61u);
    n = 0;
    while (svoocCurveStep(c, 4501u, 5500u, 500u, true) != 0u) n++;
    assert(n == 5 && svoocCurveSelect(c, 60u, 800, 4081u, true, kCurveUfcs) == 0u);
    // The start: "oplus_spec,ufcs_high_soc_third" = 85
    assert(directMayStart(85u, false) && !directMayStart(86u, false) && directMayStart(97u, true) && !directMayStart(98u, true));
}

// A battery that has left its band or a user who has changed the mode counts above 90 %, too.
static void testCurveFollows(void) {
    SvoocCurveState c;
    bool again = false;
    // 60 % when it began, 92 % now, and it gets warm: 4130 mV is the end above 44 C ("oplus_spec,vooc_warm_full_vol", live.dts)
    assert(svoocCurveSelect(c, 60u, 4000, 4300u) == 35u);
    assert(svoocCurveFollow(c, 92u, 4300, 4400u, 3000u, 500u, false, kCurveOwn, &again) == 35u && !again);
    assert(svoocCurveFollow(c, 92u, 4410, 4400u, 3000u, 500u, false, kCurveOwn, &again) == 0u && again);
    // From "fast" to stock at 95 %: the rows of a nearly full battery at once
    assert(svoocCurveSelect(c, 95u, 3000, 4400u, true) == 45u);
    assert(svoocCurveFollow(c, 95u, 3000, 4400u, 4000u, 500u, true, kCurveOwn, &again) == 45u && !again);
    assert(svoocCurveFollow(c, 95u, 3000, 4400u, 4000u, 500u, false, kCurveOwn, &again) == 20u && again);
    assert(svoocCurveFollow(c, 95u, 3000, 4400u, 2000u, 500u, false, kCurveOwn, &again) == 20u && !again);
    // Out of the cool band above 90 %: chosen again, but not more than now
    assert(svoocCurveSelect(c, 88u, 800, 4300u) == 10u);
    assert(svoocCurveFollow(c, 92u, 1250, 4300u, 1000u, 500u, false, kCurveOwn, &again) == 10u && again && c.band == kBandLittleCool);
    assert(svoocCurveSelect(c, 80u, 800, 4300u) == 15u);
    assert(svoocCurveFollow(c, 85u, 1250, 4300u, 1000u, 500u, false, kCurveOwn, &again) == 17u && again);
    // Every other adapter keeps its own table
    assert(svoocCurveSelect(c, 50u, 1800, 4000u, false, kCurveUfcs) == 40u);
    assert(svoocCurveFollow(c, 50u, 1400, 4100u, 3000u, 500u, false, kCurveUfcs, &again) == 37u && again && c.kind == kCurveUfcs);
}

// "strategy_temp_range_t1..t5" (live.dts:24431-24443), more than six looks of one second (oplus_strategy_low_curr_full.c:584-600).
static void testLowCurrentFull(void) {
    const auto full = [](int32_t t, uint32_t mv, int32_t ma) {
        uint32_t ms = 0u;
        int n = 1;
        while (!lowCurrentFull(ms, t, mv, ma, 500u)) if (++n > 100) return 0;
        return n;
    };
    assert(full(3000, 4550u, 1926) == 14 && full(3000, 4550u, 1927) == 0);
    assert(full(3000, 4510u, 1526) == 14 && full(3000, 4509u, 1526) == 0 && full(3000, 4519u, 1600) == 0);
    assert(full(4000, 4471u, 1000) == 14 && full(4000, 4471u, 1001) == 0 && full(4000, 4488u, 1454) == 14 && full(4000, 4546u, 2554) == 14);
    assert(full(1400, 4510u, 609) == 14 && full(1400, 4510u, 610) == 0);
    assert(full(800, 4470u, 260) == 14 && full(800, 4470u, 261) == 0);
    assert(full(499, 4600u, 0) == 0 && full(4400, 4600u, 0) == 0);     // no table there
    uint32_t ms = 0u;                                                   // one look that says otherwise begins the count again
    for (int i = 0; i < 13; ++i) assert(!lowCurrentFull(ms, 3000, 4550u, 1500, 500u));
    assert(!lowCurrentFull(ms, 3000, 4550u, 3000, 500u) && ms == 0u);
    for (int i = 0; i < 6; ++i) assert(!lowCurrentFull(ms, 3000, 4550u, 1500, 60000u));   // a long gap counts as one look
    assert(lowCurrentFull(ms, 3000, 4550u, 1500, 60000u));
}

// The master pump's under-current protection: register bits of the stock driver's header (oplus_sc8547.h: 0x05 bit 7 = off, 0x08 bits 7..5 = start
// time, 7 = 81.92 s), values of this device tree in the others.
static void testUnderCurrent(void) {
    assert(ucpReg05(kScDtIbusOcpMaster, false) == 0xafu && ucpReg05(0xafu, true) == kScDtIbusOcpMaster);
    assert(ucpReg08(0xe5u, false) == 0x05u && ucpReg08(0x05u, true) == 0xe5u);
    assert(!ucpDue(false, 600u) && ucpDue(false, 601u) && !ucpDue(true, 3000u));
}

// Register 0x06 bit 2 = the converter switches (oplus_sc8547.h:126, oplus_hal_sc8547d.c:3342). A read that fails leaves the buffer as it was.
static void testPumpStopped(void) {
    const uint8_t runs = 0x04u, stands = 0x00u;
    PumpLook p = {};
    assert(!pumpStopped(p, true, true, stands) && !pumpStopped(p, true, true, stands) && pumpStopped(p, true, true, stands));
    // One look at a pump that has just paused, then the bus fails: the old answer must not count again.
    p = {};
    assert(!pumpStopped(p, true, true, stands));
    for (int i = 0; i < 4; ++i) assert(!pumpStopped(p, true, false, stands));
    assert(!pumpStopped(p, true, true, runs) && p.still == 0u && p.unread == 0u);
    // Failed looks do not hide one that has stopped.
    assert(!pumpStopped(p, true, true, stands) && !pumpStopped(p, true, false, stands) && !pumpStopped(p, true, true, stands) &&
           !pumpStopped(p, true, false, stands) && pumpStopped(p, true, true, stands));
    // It ran when it answered last and does not answer any more.
    p = {};
    assert(!pumpStopped(p, true, true, runs));
    for (int i = 0; i < 4; ++i) assert(!pumpStopped(p, true, false, runs));
    assert(pumpStopped(p, true, false, runs));
    // Before it runs nothing is counted.
    p = {};
    for (int i = 0; i < 20; ++i) assert(!pumpStopped(p, false, (i & 1) != 0, stands));
    assert(p.still == 0u && p.unread == 0u);
}

int main(void) {
    testUnderCurrent();
    testPumpStopped();
    testThirdPartyCurves();
    testCurveFollows();
    testLowCurrentFull();
    testDirectOver();
    testBusUser();
    testSoccpFramingAndPdo();
    testSvoocKeep();
    testSvoocDamagedFrames();
    testWas4783AndSc8547();
    testSuperVoocCodecAndIdent();
    testDualCpAndSafety();
    testThermalCgclTimeCurveAndBuck();
    testUsbPdAndPpsPolicy();
    printf("fastchg_host_test: ALL PASSED\n");
    return 0;
}
