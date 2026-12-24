// Gate C real shared-source host unit test for BOE XN254 OLED / DPU 13.0 / DSI0 protocol codec.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../board/opd2515/package/Opd2515DisplayProto.h"

#include "../board/opd2515/package/Opd2515Backlight.h"
#include "../board/opd2515/package/Opd2515DpuFault.h"
#include "idle_display_cases.h"
using namespace opd2515_disp;

static void test_fps_modes_and_batches() {
    assert(findModeByHz(144u) && findModeByHz(144u)->timingId == kTimingId144Hz && findModeByHz(144u)->dcs2fVal == 0x00u);
    assert(findModeByHz(120u) && findModeByHz(120u)->timingId == kTimingId120Hz && findModeByHz(120u)->dcs2fVal == 0x01u);
    assert(findModeByHz(90u)  && findModeByHz(90u)->timingId  == kTimingId90Hz  && findModeByHz(90u)->dcs2fVal  == 0x02u);
    assert(findModeByHz(60u)  && findModeByHz(60u)->timingId  == kTimingId60Hz  && findModeByHz(60u)->dcs2fVal  == 0x03u);
    assert(findModeByHz(75u) == nullptr);
    assert(findModeByTimingId(1000u)->hz == 120u);
    assert(findModeByTimingId(1001u)->hz == 144u);
    assert(findModeByTimingId(1002u)->hz == 90u);
    assert(findModeByTimingId(1003u)->hz == 60u);
    assert(findModeByTimingId(999u) == nullptr);

    // 144 Hz batch exact live.dts verification
    DsiCmdBatch b144 = {};
    assert(buildFpsSwitchBatch(144u, &b144));
    assert(b144.count == 9u);
    assert(b144.cmds[0].words[0] == 0x8015002fu); // DCS 2F 00
    assert(b144.cmds[1].words[0] == 0xc0390006u); // Page 0 unlock (6 bytes)
    assert(b144.cmds[1].words[1] == 0x52aa55f0u);
    assert(b144.cmds[1].words[2] == 0x00000008u);
    assert(b144.cmds[2].words[0] == 0x8015416fu); // 6F 41
    assert(b144.cmds[3].words[0] == 0x80154bbeu); // BE 4B
    assert(b144.cmds[4].words[2] == 0x00000808u); // Page 8 unlock (08 08)
    assert(b144.cmds[5].words[0] == 0x8015106fu); // 6F 10
    assert(b144.cmds[6].words[0] == 0xc0390011u); // B7 17 bytes
    assert(b144.cmds[6].nWords == 6u);
    assert((b144.cmds[6].words[4] >> 8) == 0x08ca08u); // bytes 13..15 = 08 ca 08
    assert((b144.cmds[6].words[5] & 0xffu) == 0xcau);  // byte 16 = ca
    assert(b144.cmds[7].words[0] == 0x8015206fu); // 6F 20
    assert(b144.cmds[8].words[0] == 0xc039000fu); // B7 15 bytes
    assert(b144.cmds[8].words[1] == 0x093809b7u); // b7 09 38 09

    // 120 / 90 / 60 Hz specific values
    DsiCmdBatch b120 = {}, b90 = {}, b60 = {};
    assert(buildFpsSwitchBatch(120u, &b120));
    assert(b120.cmds[0].words[0] == 0x8015012fu);
    assert(b120.cmds[3].words[0] == 0x80154bbeu);
    assert(b120.cmds[8].words[1] == 0x06fe06b7u); // b7 06 fe 06

    assert(buildFpsSwitchBatch(90u, &b90));
    assert(b90.cmds[0].words[0] == 0x8015022fu);
    assert(b90.cmds[3].words[0] == 0x801540beu); // BE 40

    assert(buildFpsSwitchBatch(60u, &b60));
    assert(b60.cmds[0].words[0] == 0x8015032fu);
    assert(b60.cmds[3].words[0] == 0x80155fbeu); // BE 5F

    DsiCmdBatch bad = {};
    assert(!buildFpsSwitchBatch(48u, &bad));
}

static void testScreenOffPacing() {
    assert(screenOffDelayUs(false, 100, 101) == 0);
    assert(screenOffDelayUs(true, 0, 101) == 0);
    assert(screenOffDelayUs(true, 101, 100) == 0);
    assert(screenOffDelayUs(true, 100, 50100) == 450000);
    assert(screenOffDelayUs(true, 100, 500099) == 1);
    assert(screenOffDelayUs(true, 100, 500100) == 0);
    assert(screenOffDelayUs(true, 100, UINT64_MAX) == 0);
    assert(screenOffTimerUs(0) == 0);
    assert(screenOffTimerUs(123) == 123);
    assert(screenOffTimerUs(500000) == 100000);
}

static void test_ulps_helpers() {
    // Active-low bits [12:8] in DSI_LANE_STATUS (+0x0a8)
    assert(dsiLanesInUlps(0x00001f00u) == 0x00u); // all 5 active (none in ULPS)
    assert(dsiLanesInUlps(0x00000000u) == 0x1fu); // all 5 in ULPS
    assert(dsiLanesInUlps(0x00001000u) == 0x0fu); // 4 data lanes in ULPS, clk active
    assert(dsiLanesInUlps(0x00000f00u) == 0x10u); // clk lane in ULPS only

    // DSI PHY v7.2 (+0x148 active-LOW ULPS status, +0x14c active-HIGH idle status)
    assert(dsiPhyLanesInUlps(0x1fu) == 0x00u);
    assert(dsiPhyLanesInUlps(0x00u) == 0x1fu);
    assert(dsiPhyLanesInUlps(0x10u) == 0x0fu);
    assert(dsiPhyLanesIdle(0x1fu, kDsiLanesAll5));
    assert(!dsiPhyLanesIdle(0x1eu, kDsiLanesAll5));

    // Preserve bit 24 on exit/clear/idle per msm_drm.ko dsi_ctrl_hw_cmn_ulps_exit
    const uint32_t cur = 0x0100001fu;
    assert(dsiUlpsReqWord(0x01000000u, kDsiLanesAll5) == 0x0100001fu);
    assert(dsiUlpsExitWord(cur, kDsiLanesAll5) == 0x01001f00u);
    assert(dsiUlpsClearWord(cur, kDsiLanesAll5) == 0x011f0000u);
    assert(dsiUlpsIdleWord(cur) == 0x01000000u);
}

static void test_dci_p3_edid_chromaticity() {
    // Verify sRGB round-trip matches standard EDID bytes
    uint8_t srgb[10] = {};
    encodeEdidChromaticityQ16(41943u, 21627u, 19661u, 39322u, 9830u, 3932u, 20493u, 21561u, srgb);
    // Red (0.64, 0.33) -> 655/1024 (0x28f -> hi=0xa3, lo=3), 338/1024 (0x152 -> hi=0x54, lo=2)
    assert(srgb[2] == 0xa3u);
    assert(srgb[3] == 0x54u);

    // Verify BOE XN254 DCI-P3 D65 (R: 0.680,0.320 G: 0.265,0.690 B: 0.150,0.060 W: 0.3127,0.3290)
    uint8_t p3[10] = {};
    encodeEdidChromaticityQ16(kP3RedX_Q16, kP3RedY_Q16, kP3GreenX_Q16, kP3GreenY_Q16,
                              kP3BlueX_Q16, kP3BlueY_Q16, kD65WhiteX_Q16, kD65WhiteY_Q16, p3);
    // Reconstruct 10-bit values and verify within 0.002 of DCI-P3 spec
    uint32_t rx = (uint32_t(p3[2]) << 2) | ((p3[0] >> 6) & 3u);
    uint32_t ry = (uint32_t(p3[3]) << 2) | ((p3[0] >> 4) & 3u);
    uint32_t gx = (uint32_t(p3[4]) << 2) | ((p3[0] >> 2) & 3u);
    uint32_t gy = (uint32_t(p3[5]) << 2) | (p3[0] & 3u);
    uint32_t bx = (uint32_t(p3[6]) << 2) | ((p3[1] >> 6) & 3u);
    uint32_t by = (uint32_t(p3[7]) << 2) | ((p3[1] >> 4) & 3u);
    uint32_t wx = (uint32_t(p3[8]) << 2) | ((p3[1] >> 2) & 3u);
    uint32_t wy = (uint32_t(p3[9]) << 2) | (p3[1] & 3u);
    assert(rx == 696u && ry == 328u);   // 0.6797, 0.3203
    assert(gx == 271u && gy == 707u);   // 0.2646, 0.6904
    assert(bx == 154u && by == 61u);    // 0.1504, 0.0596
    assert(wx == 320u && wy == 337u);   // 0.3125, 0.3291
}

static void testNativeBrightness() {
    using namespace opd2515_bl;
    assert(pctFromFixedNits(-1) == 5 && pctFromFixedNits(0) == 5);
    assert(pctFromFixedNits(300 << 16) == 50 && pctFromFixedNits(INT32_MAX) == 100);
    assert(pctFromSlider(0) == 5 && pctFromSlider(65536) == 100);
    assert(pctFromSlider(UINT32_MAX) == 100 && dbv(100) == kDsiBlNormalMax);
    for (int p = 5; p <= 100; ++p) {
        assert(pctFromSlider(slider(p)) == static_cast<unsigned>(p));
        assert(pctFromFixedNits((6 * p) << 16) == static_cast<unsigned>(p));
        assert(dbv(p) > 0 && dbv(p) <= kDsiBlNormalMax);
        if (p > 5) assert(dbv(p) > dbv(p-1));
    }
}

static void test_dpu_vblank_irq_state_machine() {
    // Independent hardware truth assertions from alor-sde-common.dtsi & DPU 13.0 INTF_1 map:
    static_assert(kMdssGicSpi == 83u && kMdssGicIntId == 115u, "MDSS GIC SPI 83 -> INTID 115");
    static_assert(kMdssHwIntrStatusOff == 0x00010u && kMdssIntrMdpBit == 0x1u, "MDSS HW_INTR_STATUS");
    static_assert(kIntf1TearIntrEnOff == 0x18f800u && kIntf1TearIntrStatOff == 0x18f804u &&
                  kIntf1TearIntrClrOff == 0x18f808u, "SM8845P INTF_1 TEAR IRQ offsets");
    static_assert(kIntf1TearIrqRdPtr == (1u << 2), "INTF_TEAR RD_PTR = BIT(2)");

    struct MockHw {
        uint32_t hwIntrStatus = 0u;
        uint32_t tearEn = 0x09u; // pre-existing unrelated bits (BIT(0) | BIT(3)) must be preserved
        uint32_t tearStat = 0u;
        uint32_t tearClrWrites = 0u;
        uint32_t lastTearClr = 0u;
        bool gicMasked = true;
        uint32_t maskCalls = 0u;
        uint32_t barriers = 0u;
        uint64_t clock = 1000000ULL;
        uint32_t cbCount = 0u;
        // L-09 lock discipline instrumentation
        bool irqsDisabled = false;
        uint32_t threadLockDepth = 0u;
        uint32_t isrLockDepth = 0u;
        uint32_t threadLockCalls = 0u;
        uint32_t isrLockCalls = 0u;
        uint32_t cbSawLockDepth = 99u;
        uint32_t cbSawInFlight = 0u;
        // L-20 teardown drain instrumentation
        DpuVblankState *drainState = nullptr;
        uint32_t drainClearAtPause = 0u;
        uint32_t pauseCalls = 0u;
        bool pauseVerifiedPhase1 = false;
    } hw;

    DpuVblankIo io = {
        &hw,
        [](void *c, uint32_t off) -> uint32_t {
            auto *m = static_cast<MockHw *>(c);
            if (off == kMdssHwIntrStatusOff) return m->hwIntrStatus;
            if (off == kIntf1TearIntrEnOff) return m->tearEn;
            if (off == kIntf1TearIntrStatOff) return m->tearStat;
            return 0u;
        },
        [](void *c, uint32_t off, uint32_t val) {
            auto *m = static_cast<MockHw *>(c);
            if (off == kIntf1TearIntrEnOff) {
                // L-09: every RMW write to TEAR_INTR_EN must hold either thread IRQ-disabled lock or ISR lock.
                assert((m->threadLockDepth == 1u && m->irqsDisabled) || m->isrLockDepth == 1u);
                m->tearEn = val;
            } else if (off == kIntf1TearIntrClrOff) {
                assert((m->threadLockDepth == 1u && m->irqsDisabled) || m->isrLockDepth == 1u);
                m->tearClrWrites++;
                m->lastTearClr = val;
                m->tearStat &= ~val;
            }
        },
        [](void *c, bool masked) {
            auto *m = static_cast<MockHw *>(c);
            assert((m->threadLockDepth == 1u && m->irqsDisabled) || m->isrLockDepth == 1u);
            m->gicMasked = masked;
            m->maskCalls++;
        },
        [](void *c) -> uint64_t {
            return static_cast<MockHw *>(c)->clock;
        },
        [](void *c) {
            static_cast<MockHw *>(c)->barriers++;
        },
        [](void *c) -> uintptr_t {
            auto *m = static_cast<MockHw *>(c);
            assert(m->threadLockDepth == 0u && m->isrLockDepth == 0u);
            const uintptr_t prev = m->irqsDisabled ? 0u : 1u;
            m->irqsDisabled = true;
            m->threadLockDepth++;
            m->threadLockCalls++;
            return prev;
        },
        [](void *c, uintptr_t flags) {
            auto *m = static_cast<MockHw *>(c);
            assert(m->threadLockDepth == 1u && m->irqsDisabled);
            m->threadLockDepth--;
            m->irqsDisabled = (flags == 0u);
        },
        [](void *c) {
            auto *m = static_cast<MockHw *>(c);
            assert(m->isrLockDepth == 0u && m->threadLockDepth == 0u);
            m->isrLockDepth++;
            m->isrLockCalls++;
        },
        [](void *c) {
            auto *m = static_cast<MockHw *>(c);
            assert(m->isrLockDepth == 1u);
            m->isrLockDepth--;
        },
        [](void *c) {
            auto *m = static_cast<MockHw *>(c);
            m->pauseCalls++;
            // Phase 2 drain must run outside the spinlock with IRQs enabled and HW already masked.
            assert(m->threadLockDepth == 0u && m->isrLockDepth == 0u && !m->irqsDisabled);
            assert(m->tearEn == 0x09u && m->gicMasked);
            if (m->drainState) {
                assert(m->drainState->cb == nullptr || m->drainState->suspended == 1u);
                m->pauseVerifiedPhase1 = true;
                if (m->drainClearAtPause > 0u && m->pauseCalls >= m->drainClearAtPause) {
                    __atomic_store_n(&m->drainState->inFlightIsr, 0u, __ATOMIC_RELEASE);
                }
            }
        },
    };

    DpuVblankState st = {};
    struct CbCtx { MockHw *hw; DpuVblankState *st; } cbCtx = { &hw, &st };
    auto onVblank = [](void *ctx) {
        auto *c = static_cast<CbCtx *>(ctx);
        c->hw->cbCount++;
        // Callback must run outside the spinlock while still tracked by inFlightIsr (L-20).
        c->hw->cbSawLockDepth = c->hw->threadLockDepth + c->hw->isrLockDepth;
        c->hw->cbSawInFlight = __atomic_load_n(&c->st->inFlightIsr, __ATOMIC_ACQUIRE);
    };

    vblankInit(&st, io);

    // 1. Before attach: register must fail, arm must not touch hardware registers.
    assert(vblankRegister(&st, onVblank, &cbCtx) == -1);
    vblankArm(&st, true);
    assert(hw.tearEn == 0x09u && hw.gicMasked && hw.maskCalls == 0u);

    // 2. Attach & register: arm(true) sets only BIT(2) via locked RMW and unmasks GIC.
    st.attached = 1u;
    assert(vblankRegister(&st, onVblank, &cbCtx) == 0);
    vblankArm(&st, true);
    assert(hw.tearEn == (0x09u | kIntf1TearIrqRdPtr));
    assert(!hw.gicMasked && hw.lastTearClr == kIntf1TearIrqRdPtr && hw.barriers >= 2u);
    assert(hw.threadLockCalls >= 2u && hw.threadLockDepth == 0u && !hw.irqsDisabled);

    // 3. Valid INTF_1 TEAR RD_PTR interrupt: clears only BIT(2), timestamps, invokes callback outside lock.
    hw.hwIntrStatus = kMdssIntrMdpBit | (1u << 4);
    hw.tearStat = kIntf1TearIrqRdPtr | kIntf1TearIrqWrPtr;
    hw.clock = 2500000ULL;
    vblankHandleIrq(&st);
    assert(hw.cbCount == 1u && hw.cbSawLockDepth == 0u && hw.cbSawInFlight == 1u);
    assert(st.inFlightIsr == 0u && hw.isrLockCalls == 1u && hw.isrLockDepth == 0u);
    assert(st.irqCount == 1ULL && vblankLastAbs(&st) == 2500000ULL);
    assert(hw.lastTearClr == kIntf1TearIrqRdPtr);
    assert(hw.tearStat == kIntf1TearIrqWrPtr); // unrelated WR_PTR bit untouched
    assert(st.spuriousStreak == 0u && st.nonMdpStreak == 0u && st.emptyIrqs == 0u);

    // 4. Benign empty IRQ (hwIntrStatus == 0 after race with disarm/CLR): counted in emptyIrqs only.
    const uint32_t clrBeforeEmpty = hw.tearClrWrites;
    hw.hwIntrStatus = 0u;
    hw.tearStat = 0u;
    for (uint32_t i = 0; i < 10u; ++i) vblankHandleIrq(&st);
    assert(hw.cbCount == 1u && hw.tearClrWrites == clrBeforeEmpty);
    assert(st.emptyIrqs == 10u && st.nonMdpIrqs == 0u && st.spuriousTotal == 0u && st.faulted == 0u);
    assert(!hw.gicMasked);

    // 5. Non-MDP shared MDSS IRQ (e.g. DP hwirq 12 / DSI0 hwirq 4): decoupled from MDP spurious counter.
    // Firing more than kVblankMaxSpurious (4096) must NOT pollute spuriousTotal or trip faulted=1.
    const uint32_t clrBeforeNonMdp = hw.tearClrWrites;
    hw.hwIntrStatus = (1u << 12) | (1u << 4);
    hw.tearStat = kIntf1TearIrqRdPtr;
    for (uint32_t i = 0; i < kVblankMaxSpurious + 50u; ++i) vblankHandleIrq(&st);
    assert(hw.cbCount == 1u && hw.tearClrWrites == clrBeforeNonMdp);
    assert(st.nonMdpIrqs == kVblankMaxSpurious + 50u);
    assert(st.nonMdpSeenMask == ((1u << 12) | (1u << 4)) && st.nonMdpLastMask == ((1u << 12) | (1u << 4)));
    assert(st.spuriousTotal == 0u && st.spuriousStreak == 0u && st.faulted == 0u && !hw.gicMasked);

    // 6. Next valid RD_PTR resets both spuriousStreak and nonMdpStreak.
    hw.hwIntrStatus = kMdssIntrMdpBit;
    hw.tearStat = kIntf1TearIrqRdPtr;
    hw.clock = 3333333ULL;
    vblankHandleIrq(&st);
    assert(hw.cbCount == 2u && st.spuriousStreak == 0u && st.nonMdpStreak == 0u && st.spuriousTotal == 0u);
    assert(vblankLastAbs(&st) == 3333333ULL);

    // 7. Suspend / Resume (DSI ULPS / panel sleep): two-phase drain + deferred arm + clean restore.
    hw.drainState = &st;
    hw.pauseCalls = 0u;
    hw.pauseVerifiedPhase1 = false;
    hw.drainClearAtPause = 2u;
    st.inFlightIsr = 1u;
    assert(vblankSuspendAndDrain(&st));
    assert(hw.pauseVerifiedPhase1 && hw.pauseCalls == 2u && st.inFlightIsr == 0u);
    assert(hw.tearEn == 0x09u && hw.gicMasked && st.suspended == 1u);
    vblankArm(&st, true); // armed intent recorded, HW stays masked while suspended
    assert(hw.tearEn == 0x09u && hw.gicMasked);
    vblankResume(&st);
    assert(hw.tearEn == (0x09u | kIntf1TearIrqRdPtr) && !hw.gicMasked);

    // 8. Soft hot-toggle off/on (dpu vblank off / on) for A/B testing without reboot.
    vblankSetSoftEnable(&st, false);
    assert(hw.tearEn == 0x09u && hw.gicMasked);
    vblankSetSoftEnable(&st, true);
    assert(hw.tearEn == (0x09u | kIntf1TearIrqRdPtr) && !hw.gicMasked);

    // 9. L-20 two-phase teardown barrier: masks HW + clears callback before draining inFlightIsr == 0.
    hw.pauseCalls = 0u;
    hw.pauseVerifiedPhase1 = false;
    hw.drainClearAtPause = 3u;
    st.inFlightIsr = 1u;
    assert(vblankUnregisterAndDrain(&st));
    assert(hw.pauseVerifiedPhase1 && hw.pauseCalls == 3u && st.inFlightIsr == 0u);
    assert(st.cb == nullptr && st.cbCtx == nullptr && st.armed == 0u);
    assert(hw.tearEn == 0x09u && hw.gicMasked && st.drainLoops == 5u);

    // Bounded timeout check if inFlightIsr never clears within maxSpins.
    hw.pauseCalls = 0u;
    hw.drainClearAtPause = 0u;
    st.inFlightIsr = 1u;
    assert(!vblankUnregisterAndDrain(&st, 4u));
    assert(hw.pauseCalls == 4u);
    st.inFlightIsr = 0u;
    hw.drainState = nullptr;

    // 10. Late RD_PTR and empty IRQ received while disarmed: clears pending, stays masked, no callback.
    assert(vblankRegister(&st, onVblank, &cbCtx) == 0);
    vblankArm(&st, false);
    assert(hw.tearEn == 0x09u && hw.gicMasked);
    hw.hwIntrStatus = kMdssIntrMdpBit;
    hw.tearStat = kIntf1TearIrqRdPtr;
    vblankHandleIrq(&st);
    assert(hw.cbCount == 2u && st.disarmedIrqs == 1u && hw.tearEn == 0x09u && hw.gicMasked);
    hw.hwIntrStatus = 0u;
    vblankHandleIrq(&st);
    assert(st.emptyIrqs == 11u && hw.tearEn == 0x09u && hw.gicMasked);

    // 11. Independent non-MDP level-high storm guard trips at > kVblankMaxNonMdpStorm.
    vblankArm(&st, true);
    assert(!hw.gicMasked);
    hw.hwIntrStatus = 1u << 4;
    for (uint32_t i = 0; i <= kVblankMaxNonMdpStorm; ++i) {
        vblankHandleIrq(&st);
    }
    assert(st.nonMdpStorm == 1u && st.faulted == 1u && st.spuriousTotal == 0u);
    assert(hw.tearEn == 0x09u && hw.gicMasked);
    vblankArm(&st, true);
    vblankResume(&st);
    assert(hw.tearEn == 0x09u && hw.gicMasked); // latched fault stays off

    // 12. Genuine MDP spurious storm guard trips at > kVblankMaxSpurious on fresh state.
    DpuVblankState st2 = {};
    vblankInit(&st2, io);
    st2.attached = 1u;
    vblankArm(&st2, true);
    assert(!hw.gicMasked);
    hw.hwIntrStatus = kMdssIntrMdpBit;
    hw.tearStat = kIntf1TearIrqWrPtr; // MDP set, but no RD_PTR
    for (uint32_t i = 0; i <= kVblankMaxSpurious; ++i) {
        vblankHandleIrq(&st2);
    }
    assert(st2.faulted == 1u && st2.nonMdpStorm == 0u && st2.spuriousTotal == kVblankMaxSpurious + 1u);
    assert(hw.tearEn == 0x09u && hw.gicMasked);
    vblankArm(&st2, true);
    vblankResume(&st2);
    assert(hw.tearEn == 0x09u && hw.gicMasked);
    assert(hw.threadLockDepth == 0u && hw.isrLockDepth == 0u && !hw.irqsDisabled);

    // 13. Wedge recovery predicate (retireSwap failure must clear transferred iff retirement is enabled).
    assert(!shouldReleaseWedgedSwap(false, false));
    assert(!shouldReleaseWedgedSwap(true, true));
    assert(shouldReleaseWedgedSwap(true, false));
}

// ---- SMMU faults of the display (Opd2515DpuFault.h) ----
// A context bank as Arm IHI 0062 describes it: a fault sets FSR.TF and FAR, another one before the status is cleared sets FSR.MULTI and leaves
// FAR alone; with SCTLR.HUPCF = 0 every access ends while a fault is outstanding; the status is cleared by writing ones.
struct ModelBank {
    uint32_t sctlr = 0u, fsr = 0u, writesElsewhere = 0u;
    uint64_t far = 0u, missing = 0u;   // the one page that is not mapped
    uint32_t rd(uint32_t off) const {
        return off == 0x00u ? sctlr : off == 0x58u ? fsr : off == 0x60u ? static_cast<uint32_t>(far) : off == 0x64u ? static_cast<uint32_t>(far >> 32) : 0u;
    }
    void wr(uint32_t off, uint32_t v) {
        if (off == 0x58u) fsr &= ~v;
        else ++writesElsewhere;
    }
    bool fetch(uint64_t address) {
        assert(sctlr & 1u);   // never past the translation
        if (fsr != 0u && (sctlr & (1u << 8)) == 0u) return false;
        if (missing == 0u || (address & ~0xfffULL) != missing) return true;
        if (fsr != 0u) fsr |= 1u << 31;
        else { fsr = 1u << 1; far = address; }
        return false;
    }
};

static void test_dpu_fault_rule() {
    using namespace opd2515_dpufault;
    // Arm IHI 0062: M 0, TRE 1, AFE 2, CFRE 5, CFCFG 7, HUPCF 8, ASIDPNE 12. Linux ARM_SMMU_FSR_FAULT is the same set of status bits.
    assert(kSctlrOn == 0x1127u && (kSctlrOn & (1u << 7)) == 0u && kFsrFaults == 0xc00001feu);

    // One page is missing for one picture. The rest of that picture and the next refreshes of a still picture must be fetched: nobody flips, so
    // nobody clears the status.
    ModelBank b;
    b.sctlr = kSctlrOn;
    b.missing = 0x82001000u;
    assert(!b.fetch(0x82001040u) && b.fetch(0x82002000u));
    b.missing = 0u;
    for (uint32_t i = 0; i < 100u; ++i) assert(b.fetch(0x82000000u + i * 4096u));

    // The next flip reads it, with its address, and clears it; a second fault is then a new one.
    Fault f = take(b);
    assert(f.fsr == 2u && f.address == 0x82001040u && b.fsr == 0u && b.writesElsewhere == 0u);
    assert(take(b).fsr == 0u);
    b.missing = 0x88005000u;
    assert(!b.fetch(0x88005000u) && !b.fetch(0x88005fc0u));
    f = take(b);
    assert(f.fsr == (2u | 1u << 31) && f.address == 0x88005000u && b.fsr == 0u);

    // A fault now and then, for an hour: counted, and direct scan-out goes on.
    State s = {};
    uint32_t t = 0xffff0000u;   // across the wrap of the millisecond clock
    for (uint32_t i = 0; i < 1200u; ++i, t += 3000u) assert(!note(s, t) && mayShow(s, t + 8u));
    assert(s.seen == 1200u && s.pauses == 0u);
    // Three at once, as three pipes would report them, are not a run either.
    for (uint32_t i = 0; i < 300u; ++i, t += 3000u) { (void)note(s, t); (void)note(s, t + 1u); assert(!note(s, t + 2u)); }
    assert(s.pauses == 0u);

    // A fault with every picture (a surface that is mapped wrong) at 120 Hz: soon copies, a pause, a try, and an end to the tries.
    s = {};
    uint32_t direct = 0u, copied = 0u, back = 0u, longest = 0u, inDirect = 0u;
    bool was = true;
    for (uint32_t ms = 0u; ms < 120000u; ms += 8u, t += 8u) {
        const bool now = mayShow(s, t);
        if (now) { ++direct; ++inDirect; (void)note(s, t); }
        else { ++copied; inDirect = 0u; }
        if (inDirect > longest) longest = inDirect;
        if (now && !was) ++back;
        was = now;
    }
    assert(back == 3u && s.mode == kOff && s.pauses == 4u && longest <= 10u && direct < 50u && copied > 14900u);
    for (uint32_t ms = 0u; ms < 3600000u; ms += 1000u) assert(!mayShow(s, t + ms));

    // The cause goes away during a pause (the app closes): direct again after 5 s, and for good.
    s = {};
    for (uint32_t i = 0; i < 9u; ++i) (void)note(s, t + i * 8u);
    assert(s.mode == kPaused && !mayShow(s, t + 72u) && !mayShow(s, t + 4900u) && mayShow(s, t + 5100u));
    t += 5100u;
    for (uint32_t ms = 0u; ms < 600000u; ms += 8u) assert(mayShow(s, t + ms));
    // Such a success gives the tries back: a run an hour later starts from the first one.
    t += 3600000u;
    for (uint32_t run = 0u; run < 3u; ++run) {
        for (uint32_t i = 0; i < 9u; ++i) (void)note(s, t + i * 8u);
        assert(s.mode == kPaused && mayShow(s, t + 6000u));
        t += 6000u;
    }

    // The log: the first ones, then one in a thousand.
    uint32_t lines = 0u;
    for (uint32_t i = 1u; i <= 5000u; ++i) lines += tell(i) ? 1u : 0u;
    assert(lines == 13u);
}

int main() {
    test_dpu_fault_rule();
    testNativeBrightness();
    test_fps_modes_and_batches();
    test_ulps_helpers();
    testScreenOffPacing();
    test_dci_p3_edid_chromaticity();
    test_dpu_vblank_irq_state_machine();
    if (idle_display_tests::run() != 0) return 1;
    printf("display_host_test: ALL PASS (fps batches, DSI0 ULPS, DCI-P3 EDID, DPU13 VBlank IRQ, SMMU fault rule)\n");
    return 0;
}
