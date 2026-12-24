// Real-source Mac host C++ unit test for OPD2515 Iris4 (vpu40_1v) VideoProto
// Compiled with -fsanitize=address,undefined against production Opd2515VideoProto.h.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../board/opd2515/package/Opd2515VideoProto.h"
#include "../board/opd2515/package/qcom_iris/kernel/VtRoom.h"
#include "../board/opd2515/package/qcom_iris/kernel/VtSurface.h"
#include "../board/opd2515/package/qcom_iris/kernel/VtWire.h"

using namespace opd2515_video;

static void testHardwareConstants() {
    assert(kVpuBase == 0x02000000ULL);
    assert(kVideoCcBase == 0x020f0000ULL);
    assert(kCarveoutPhys == 0x9c800000ULL);
    assert(kCarveoutSize == 0x00800000ULL);
    assert(kVpuPasId == 9u);
    assert(kVpuIntId == 206u);
    assert(kVpuNumPipes == 1u);
    assert(kVpuSmmuActlr == 0x103u);
    assert(kAlorProtectRegions[0].cpId == 1u && kAlorProtectRegions[0].start == 0x01000000u && kAlorProtectRegions[0].size == 0x24800000u);
    assert(kAlorProtectRegions[1].cpId == 5u && kAlorProtectRegions[1].start == 0x25800000u && kAlorProtectRegions[1].size == 0xda400000u);
    assert(kAlorPresetRegs[0].offset == 0xb0088u && kAlorPresetRegs[0].value == 0u);
    assert(kAlorPresetRegs[7].offset == 0xa013cu && kAlorPresetRegs[7].value == 0x99u);
}

static void testUcRegionAndQueueWrap() {
    std::vector<uint8_t> uc(kHfiUcRegionBytes, 0x5au);
    initUcRegion(uc.data(), kVpuIovaBase);

    auto *qt = reinterpret_cast<HfiQueueTable *>(uc.data());
    assert(qt->tbl.size == 456u);
    assert(qt->tbl.qhdr0_offset == 0x120u);
    assert(qt->tbl.qhdr_size == 56u);
    assert(qt->tbl.num_q == 3u && qt->tbl.num_active_q == 3u);
    assert(qt->q[0].start_addr == kVpuIovaBase + kHfiQ0Offset);
    assert(qt->q[1].start_addr == kVpuIovaBase + kHfiQ1Offset);
    assert(qt->q[2].start_addr == kVpuIovaBase + kHfiQ2Offset);
    assert(qt->q[0].q_size == kHfiQueueDwords);
    assert(qt->q[0].rx_req == 1u && qt->q[1].rx_req == 1u && qt->q[2].rx_req == 0u);

    uint32_t sfr0 = 0, mmap0 = 0;
    memcpy(&sfr0, uc.data() + kHfiSfrOffset, 4);
    memcpy(&mmap0, uc.data() + kHfiMmapOffset, 4);
    assert(sfr0 == 4096u);
    assert(mmap0 == 1u);

    // Build SYS_INIT & IMAGE_VERSION and verify round-trip through ring including wrap-around
    uint8_t pkt[512];
    uint32_t initLen = buildSysInitPacket(pkt, sizeof(pkt), 1u, 10u);
    assert(initLen == 32u + 8u * 36u);
    assert(hfiQueueWrite(&qt->q[0], uc.data() + kHfiQ0Offset, pkt, initLen));
    assert(qt->q[0].write_idx == initLen / 4u);

    uint8_t rx[512];
    int got = hfiQueueRead(&qt->q[0], uc.data() + kHfiQ0Offset, rx, sizeof(rx));
    assert(got == static_cast<int>(initLen));
    assert(memcmp(pkt, rx, initLen) == 0);
    assert(qt->q[0].read_idx == qt->q[0].write_idx);
    assert(hfiQueueRead(&qt->q[0], uc.data() + kHfiQ0Offset, rx, sizeof(rx)) == 0);

    // Force wrap-around near end of queue
    qt->q[1].read_idx = kHfiQueueDwords - 10u;
    qt->q[1].write_idx = kHfiQueueDwords - 10u;
    uint32_t verLen = buildImageVersionPacket(pkt, sizeof(pkt), 2u, 20u);
    assert(verLen == 64u);
    assert(hfiQueueWrite(&qt->q[1], uc.data() + kHfiQ1Offset, pkt, verLen));
    assert(qt->q[1].write_idx == 6u); // wrapped: (N-10 + 16) % N = 6
    int gotWrap = hfiQueueRead(&qt->q[1], uc.data() + kHfiQ1Offset, rx, sizeof(rx));
    assert(gotWrap == static_cast<int>(verLen));
    assert(memcmp(pkt, rx, verLen) == 0);
    assert(qt->q[1].read_idx == 6u);
}

static void testParseSysResponse() {
    // Construct a mock firmware response with HFI_CMD_INIT + HFI_PROP_IMAGE_VERSION string
    uint8_t resp[256] = {};
    auto *hdr = reinterpret_cast<HfiHeader *>(resp);
    hdr->size = sizeof(HfiHeader);
    hdr->num_packets = 0;

    appendHfiPktU32(resp, sizeof(resp), kHfiCmdInit, kHfiFlagIsResponse, kHfiPayloadU32, 1u, 0u, true);

    const char *verStr = "vfw-4.0:rel0050-PROD_IRIS4_1P";
    const uint32_t slen = static_cast<uint32_t>(strlen(verStr) + 1u);
    const uint32_t aligned = (slen + 3u) & ~3u;
    HfiPacket vp = {};
    vp.size = static_cast<uint32_t>(sizeof(HfiPacket)) + aligned;
    vp.type = kHfiPropImageVersion;
    vp.flags = kHfiFlagIsResponse;
    vp.payload_info = kHfiPayloadString;
    memcpy(resp + hdr->size, &vp, sizeof(vp));
    memcpy(resp + hdr->size + sizeof(vp), verStr, slen);
    hdr->size += vp.size;
    hdr->num_packets += 1u;

    SysRespSummary sum = {};
    parseSysResponse(resp, hdr->size, sum);
    assert(sum.gotInitResp);
    assert(sum.gotImgVer);
    assert(sum.sysErrType == 0u);
    assert(sum.totalPackets == 2u);
    assert(strstr(sum.imgVersion, "vfw-4.0:rel0050-PROD_IRIS4_1P") != nullptr);
}

static void testVtWireBplistAndEncoderProps() {
    using namespace vtwire;
    // Independent authoritative Apple bplist00 vectors (NSPropertyListBinaryFormat_v1_0 / plistlib.FMT_BINARY).
    static const uint8_t kBpBitrate8M[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0x12, 0x00, 0x7a, 0x12, 0x00, 0x08, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0d
    };
    static const uint8_t kBpFps2997[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0x23, 0x40, 0x3d, 0xf8, 0x51, 0xeb, 0x85, 0x1e,
        0xb8, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x11
    };
    static const uint8_t kBpDataRateLimits[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xa2, 0x01, 0x02, 0x12, 0x00, 0x13, 0x12, 0xd0,
        0x23, 0x3f, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x0b, 0x10, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x19
    };
    static const uint8_t kBpDataRateHalfSec[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xa2, 0x01, 0x02, 0x12, 0x00, 0x07, 0xa1, 0x20,
        0x23, 0x3f, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x0b, 0x10, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x19
    };
    static const uint8_t kBpEmulDict[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xd6, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x5f, 0x10, 0x14, 0x41, 0x6c, 0x6c, 0x6f, 0x77, 0x46, 0x72, 0x61,
        0x6d, 0x65, 0x52, 0x65, 0x6f, 0x72, 0x64, 0x65, 0x72, 0x69, 0x6e, 0x67, 0x5e, 0x41, 0x76, 0x65,
        0x72, 0x61, 0x67, 0x65, 0x42, 0x69, 0x74, 0x52, 0x61, 0x74, 0x65, 0x5f, 0x10, 0x11, 0x45, 0x78,
        0x70, 0x65, 0x63, 0x74, 0x65, 0x64, 0x46, 0x72, 0x61, 0x6d, 0x65, 0x52, 0x61, 0x74, 0x65, 0x5f,
        0x10, 0x13, 0x4d, 0x61, 0x78, 0x4b, 0x65, 0x79, 0x46, 0x72, 0x61, 0x6d, 0x65, 0x49, 0x6e, 0x74,
        0x65, 0x72, 0x76, 0x61, 0x6c, 0x5f, 0x10, 0x1b, 0x4d, 0x61, 0x78, 0x4b, 0x65, 0x79, 0x46, 0x72,
        0x61, 0x6d, 0x65, 0x49, 0x6e, 0x74, 0x65, 0x72, 0x76, 0x61, 0x6c, 0x44, 0x75, 0x72, 0x61, 0x74,
        0x69, 0x6f, 0x6e, 0x58, 0x52, 0x65, 0x61, 0x6c, 0x54, 0x69, 0x6d, 0x65, 0x08, 0x12, 0x00, 0x5b,
        0x8d, 0x80, 0x23, 0x40, 0x4e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x78, 0x23, 0x40, 0x04,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x09, 0x08, 0x15, 0x2c, 0x3b, 0x4f, 0x65, 0x83, 0x8c, 0x8d,
        0x92, 0x9b, 0x9d, 0xa6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xa7
    };
    static const uint8_t kBpForceKeyFrameDict[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xd1, 0x01, 0x02, 0x5f, 0x10, 0x14, 0x45, 0x6e,
        0x63, 0x6f, 0x64, 0x65, 0x72, 0x46, 0x6f, 0x72, 0x63, 0x65, 0x4b, 0x65, 0x79, 0x66, 0x72, 0x61,
        0x6d, 0x65, 0x09, 0x08, 0x0b, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x23
    };
    static const uint8_t kBpForceKeyFrameFalse[] = {
        0x62, 0x70, 0x6c, 0x69, 0x73, 0x74, 0x30, 0x30, 0xd1, 0x01, 0x02, 0x5f, 0x10, 0x14, 0x45, 0x6e,
        0x63, 0x6f, 0x64, 0x65, 0x72, 0x46, 0x6f, 0x72, 0x63, 0x65, 0x4b, 0x65, 0x79, 0x66, 0x72, 0x61,
        0x6d, 0x65, 0x08, 0x08, 0x0b, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x23
    };

    // 1. Integer & IEEE-754 float64/float32 decoding without FP instructions
    {
        BplistView bp;
        assert(bp.init(kBpBitrate8M, sizeof(kBpBitrate8M)));
        int64_t v = 0;
        assert(bp.readInt64(bp.top, v) && v == 8000000);
    }
    {
        BplistView bp;
        assert(bp.init(kBpFps2997, sizeof(kBpFps2997)));
        int64_t v = 0, ms = 0;
        assert(bp.readInt64(bp.top, v) && v == 30);
        assert(bp.readScaledNumber(bp.top, 1000, ms) && ms == 29970);
    }
    {
        // IEEE-754 float32 1.5f (0x3fc00000) and NaN/Inf rejection
        int64_t ms = 0;
        assert(BplistView::ieee32ToScaledInt(0x3fc00000u, 1000, ms) && ms == 1500);
        assert(!BplistView::ieee32ToScaledInt(0x7fc00000u, 1000, ms));
        assert(!BplistView::ieee32ToScaledInt(0x7f800000u, 1000, ms));
        assert(!BplistView::ieee64ToScaledInt(0x7ff8000000000000ull, 1, ms));
        assert(!BplistView::ieee64ToScaledInt(0x7ff0000000000000ull, 1, ms));
        assert(BplistView::ieee64ToScaledInt(0x0000000000000000ull, 1000, ms) && ms == 0);
    }

    // 2. DataRateLimits [bytes, seconds] -> bits/s
    {
        BplistView bp;
        assert(bp.init(kBpDataRateLimits, sizeof(kBpDataRateLimits)));
        int64_t bytes = 0, ms = 0;
        assert(bp.readRateLimitPair(bp.top, bytes, ms) && bytes == 1250000 && ms == 1000);
        assert((bytes * 8000) / ms == 10000000);
    }
    {
        BplistView bp;
        assert(bp.init(kBpDataRateHalfSec, sizeof(kBpDataRateHalfSec)));
        int64_t bytes = 0, ms = 0;
        assert(bp.readRateLimitPair(bp.top, bytes, ms) && bytes == 500000 && ms == 500);
        assert((bytes * 8000) / ms == 8000000);
    }

    // 3. emul dictionary (VTSessionSetProperties)
    {
        BplistView bp;
        assert(bp.init(kBpEmulDict, sizeof(kBpEmulDict)));
        int matched = 0;
        assert(bp.forEachDict(bp.top, [&](const char *k, uint64_t vi) {
            if (!strcmp(k, "AverageBitRate")) { int64_t v = 0; assert(bp.readInt64(vi, v) && v == 6000000); matched++; }
            else if (!strcmp(k, "ExpectedFrameRate")) { int64_t v = 0; assert(bp.readInt64(vi, v) && v == 60); matched++; }
            else if (!strcmp(k, "MaxKeyFrameInterval")) { int64_t v = 0; assert(bp.readInt64(vi, v) && v == 120); matched++; }
            else if (!strcmp(k, "MaxKeyFrameIntervalDuration")) { int64_t v = 0; assert(bp.readScaledNumber(vi, 1000, v) && v == 2500); matched++; }
            else if (!strcmp(k, "AllowFrameReordering")) { bool b = true; assert(bp.readBool(vi, b) && !b); matched++; }
            else if (!strcmp(k, "RealTime")) { bool b = false; assert(bp.readBool(vi, b) && b); matched++; }
        }));
        assert(matched == 6);
    }

    // 4. efrm ,fpr EncoderForceKeyframe (true & false)
    {
        BplistView bp;
        assert(bp.init(kBpForceKeyFrameDict, sizeof(kBpForceKeyFrameDict)));
        bool forced = false;
        assert(bp.forEachDict(bp.top, [&](const char *k, uint64_t vi) {
            if (!strcmp(k, "EncoderForceKeyframe")) { bool b = false; if (bp.readBool(vi, b) && b) forced = true; }
        }));
        assert(forced);
    }
    {
        BplistView bp;
        assert(bp.init(kBpForceKeyFrameFalse, sizeof(kBpForceKeyFrameFalse)));
        bool forced = false;
        assert(bp.forEachDict(bp.top, [&](const char *k, uint64_t vi) {
            if (!strcmp(k, "EncoderForceKeyframe")) { bool b = false; if (bp.readBool(vi, b) && b) forced = true; }
        }));
        assert(!forced);
    }

    // 5. Boundary & malformed/0xFF corruption inputs must fail cleanly without OOB reads
    {
        BplistView bp;
        assert(!bp.init(nullptr, 0));
        assert(!bp.init(kBpBitrate8M, 39));
        uint8_t allFF[64];
        memset(allFF, 0xff, sizeof(allFF));
        assert(!bp.init(allFF, sizeof(allFF)));
        memcpy(allFF, "bplist00", 8);
        assert(!bp.init(allFF, sizeof(allFF)));
        // Truncate valid dict by 1 byte -> trailer offset table becomes invalid
        assert(!bp.init(kBpEmulDict, sizeof(kBpEmulDict) - 1));
    }

    // 6. ProfileLevel parser, AutoLevel calculation, and esup wire round-trip (avc1 & hvc1)
    {
        ProfileLevelSpec spec = {};
        assert(parseProfileLevel("H264_High_AutoLevel", false, spec) && spec.profile == 4 && spec.level == -1);
        assert(parseProfileLevel("H264_Main_AutoLevel", false, spec) && spec.profile == 2 && spec.level == -1);
        assert(parseProfileLevel("H264_Baseline_3_1", false, spec) && spec.profile == 0 && spec.level == 9);
        assert(parseProfileLevel("H264_ConstrainedBaseline_AutoLevel", false, spec) && spec.profile == 1 && spec.level == -1);
        assert(parseProfileLevel("H264_ConstrainedHigh_AutoLevel", false, spec) && spec.profile == 17 && spec.level == -1);
        assert(parseProfileLevel("H264_High_5_2", false, spec) && spec.profile == 4 && spec.level == 16);
        assert(parseProfileLevel("HEVC_Main_AutoLevel", true, spec) && spec.profile == 0 && spec.level == -1);
        assert(parseProfileLevel("HEVC_Main10_AutoLevel", true, spec) && spec.profile == 2 && spec.level == -1);
        assert(!parseProfileLevel("HEVC_Main_AutoLevel", false, spec));
        assert(!parseProfileLevel("H264_High_AutoLevel", true, spec));
        assert(!parseProfileLevel("", false, spec));
        assert(!parseProfileLevel(nullptr, false, spec));
        assert(!parseProfileLevel("H264_Bogus_9_9", false, spec));

        // AutoLevel sizing (including OPD2515 native 2520x1680 @ 60fps screen recording)
        assert(autoH264Level(1920, 1080, 30) == 14u);
        assert(autoH264Level(2520, 1680, 30) == 14u);
        assert(autoH264Level(2520, 1680, 60) == 16u);
        assert(autoH264Level(3840, 2160, 60) == 16u);
        assert(autoH264Level(7680, 4320, 60) == 17u);
        assert(autoHevcLevel(2520, 1680, 60) == 7u);
        assert(autoHevcLevel(3840, 2160, 60) == 8u);
        assert(autoHevcLevel(7680, 4320, 60) == 11u);

        auto verifyEsup = [](bool hevc) {
            Plist p;
            const int sup = buildEncoderSupportedProperties(p, hevc);
            assert(p.ok() && sup >= 0);
            uint8_t msg[4096] = {};
            uint8_t uuid[16] = {1, 2, 3, 4};
            Writer w(msg, sizeof(msg));
            w.header(cc("esup"), FlagReply, uuid, 42);
            w.s32(cc(",err"), 0);
            w.plist(cc(",sup"), p, sup);
            assert(w.ok() && w.size() > 64 && w.size() < sizeof(msg));

            Param supParam;
            assert(param(msg, w.size(), cc(",sup"), supParam) && supParam.type == cc("=pls"));
            BplistView bp;
            assert(bp.init(supParam.value, supParam.size));

            bool sawProfile = false, sawVbv = false, sawPrimaries = false, sawEntropy = false, sawHw = false;
            bool sawTargetProfile = false, sawHdr = false;
            const char *wantProfile = hevc ? "HEVC_Main_AutoLevel" : "H264_High_AutoLevel";
            assert(bp.forEachDict(bp.top, [&](const char *k, uint64_t vi) {
                if (!strcmp(k, "UsingHardwareAcceleratedVideoEncoder")) sawHw = true;
                else if (!strcmp(k, "VBVMaxBitRate")) sawVbv = true;
                else if (!strcmp(k, "ColorPrimaries")) sawPrimaries = true;
                else if (!strcmp(k, "H264EntropyMode")) sawEntropy = true;
                else if (!strcmp(k, "MasteringDisplayColorVolume")) sawHdr = true;
                else if (!strcmp(k, "ProfileLevel")) {
                    sawProfile = true;
                    bool sawEnum = false, sawRw = false, sawList = false;
                    assert(bp.forEachDict(vi, [&](const char *pk, uint64_t pvi) {
                        char sval[64] = "";
                        if (!strcmp(pk, "PropertyType")) {
                            assert(bp.readString(pvi, sval, sizeof sval) && !strcmp(sval, "Enumeration"));
                            sawEnum = true;
                        } else if (!strcmp(pk, "ReadWriteStatus")) {
                            assert(bp.readString(pvi, sval, sizeof sval) && !strcmp(sval, "ReadWrite"));
                            sawRw = true;
                        } else if (!strcmp(pk, "SupportedValueList")) {
                            sawList = true;
                            uint64_t off = 0, cnt = 0, at = 0;
                            assert(bp.objectOffset(pvi, off) && (bp.p[off] & 0xf0u) == 0xa0u);
                            assert(bp.readCount(off, cnt, at));
                            assert(cnt == (hevc ? 2u : 33u));
                            for (uint64_t i = 0; i < cnt; ++i) {
                                uint64_t ref = 0;
                                assert(bp.readBe(at + i * bp.refSize, bp.refSize, ref));
                                char item[64] = "";
                                assert(bp.readString(ref, item, sizeof item));
                                if (!strcmp(item, wantProfile)) sawTargetProfile = true;
                            }
                        }
                    }));
                    assert(sawEnum && sawRw && sawList);
                }
            }));
            assert(sawHw && sawProfile && sawVbv && sawPrimaries && sawTargetProfile);
            assert(sawEntropy == !hevc && sawHdr == hevc);
        };
        verifyEsup(false);
        verifyEsup(true);
    }
}

static std::vector<uint8_t> hex(const char *h) {
    std::vector<uint8_t> out;
    for (; *h; h += 2) {
        unsigned v = 0;
        assert(std::sscanf(h, "%2x", &v) == 1);
        out.push_back(uint8_t(v));
    }
    return out;
}

// The hvcC made of an encoder's parameter sets, against the one ffmpeg 9.1 writes into an mp4 for the same stream of x265's: Main 10
// (HDR10, 1920x1080p60), Main, and Main 10 in the high tier with three temporal layers. ffmpeg leaves array_completeness 0, because
// x265 repeats the sets in the stream, and adds an array for the SEI: both apart from what is compared.
static void testHvcC() {
    using namespace vtwire;
    const struct { const char *record; uint8_t profile, depth, level; } cases[] = {
        {"0102200000009000000000007bf000fcfdfafa00000f04a00001001840010c01ffff02200000030090000003000003007b959809a10001002f"
         "42010102200000030090000003000003007ba003c08010e4d96566924caf016a12201208000003000800000301e040a2000100074401c172b46240"
         "27000200094e01900403e8019080001e4e01891833c286c41d4c0bb884d03e803d13404200989680000003000180", 2, 10, 123},
        {"0101600000009000000000007bf000fcfdf8f800000f03a00001001840010c01ffff01600000030090000003000003007b959809a10001002d"
         "42010101600000030090000003000003007ba003c08010e596566924caf016a020202080000003008000001e04a2000100074401c172b46240", 1, 8, 123},
        {"01222000000090000000000096f000fcfdfafa00001b03a00001001e40010c04ffff22200000030090000003000003009600009594aca5650240"
         "a1000100314201042220000003009000000300000300960000a00280802d13659594aca565924caf016808000003000800000300f040"
         "a2000100074401c172b46240", 0x22, 10, 150},
    };
    for (const auto &c : cases) {
        const std::vector<uint8_t> want = hex(c.record);
        std::vector<uint8_t> nal[3];
        size_t at = 23;
        for (auto &n : nal) {
            const size_t size = size_t(want[at + 3]) << 8 | want[at + 4];
            n.assign(want.begin() + long(at + 5), want.begin() + long(at + 5 + size));
            at += 5 + size;
        }
        uint8_t got[512];
        const uint32_t size = hevcConfigurationRecord(nal[0].data(), uint32_t(nal[0].size()), nal[1].data(), uint32_t(nal[1].size()),
                                                      nal[2].data(), uint32_t(nal[2].size()), got, sizeof got);
        assert(size == at);
        assert(got[1] == c.profile && got[12] == c.level && (got[17] & 7) + 8 == c.depth && (got[18] & 7) + 8 == c.depth);
        for (size_t i = 0, array = 23; i < at; ++i) {
            if (i == 22) { assert(got[i] == 3); continue; }   // VPS, SPS and PPS
            if (i == array) {
                assert(got[i] == (want[i] | 0x80));
                array += 5 + (size_t(want[i + 3]) << 8 | want[i + 4]);
            } else assert(got[i] == want[i]);
        }
        assert(!hevcConfigurationRecord(nal[0].data(), uint32_t(nal[0].size()), nal[1].data(), uint32_t(nal[1].size()), nal[2].data(),
                                        uint32_t(nal[2].size()), got, size - 1));
        for (size_t n = 0; n < 30; ++n) {   // cut off: no read outside, no record
            const std::vector<uint8_t> part(nal[1].begin(), nal[1].begin() + long(n));
            HevcFormat f;
            assert(!hevcFormat(part.data(), uint32_t(n), f) || n > 20);
        }
    }

    // The SEI messages, against the NAL units x265 writes for --master-display
    // G(13250,34500)B(7500,3000)R(34000,16000)WP(15635,16450)L(10000000,1) and --max-cll 1000,400 (the numbers of the payload are H.265
    // D.2.28's and D.2.35's); the least luminance needs an emulation prevention byte.
    const std::vector<uint8_t> display = hex("33c286c41d4c0bb884d03e803d1340420098968000000001"), light = hex("03e80190");
    const std::vector<uint8_t> displayNal = hex("4e01891833c286c41d4c0bb884d03e803d13404200989680000003000180"), lightNal = hex("4e01900403e8019080");
    assert(display.size() == MasteringDisplayBytes && light.size() == ContentLightBytes);
    uint8_t out[64];
    uint32_t n = hevcSei(SeiMasteringDisplay, display.data(), MasteringDisplayBytes, out, sizeof out);
    assert(n == displayNal.size() && !memcmp(out, displayNal.data(), n));
    assert(!hevcSei(SeiMasteringDisplay, display.data(), MasteringDisplayBytes, out, n - 1));
    n = hevcSei(SeiContentLight, light.data(), ContentLightBytes, out, sizeof out);
    assert(n == lightNal.size() && !memcmp(out, lightNal.data(), n));
    // The worst payload, all zeros, stays within the room VtHost has for one (60 bytes).
    const std::vector<uint8_t> zeros(24, 0);
    n = hevcSei(SeiMasteringDisplay, zeros.data(), 24, out, sizeof out);
    assert(n && n <= 60);

    // The property as an app's CFData arrives: plistlib.dumps(bytes, fmt=FMT_BINARY) of the light level.
    const std::vector<uint8_t> plist = hex("62706c69737430304403e80190080000000000000101000000000000000100000000000000000000"
                                           "00000000000d");
    BplistView bp;
    uint8_t value[4] = {};
    assert(bp.init(plist.data(), uint32_t(plist.size())) && bp.readData(bp.top, value, 4) && !memcmp(value, light.data(), 4));
    assert(!bp.readData(bp.top, value, 3));
}

// The frame rate an encoder's rate control is told. The times are CMTimes as CoreMedia defines them (value / timescale seconds);
// the rates expected are the clips' own.
static void testEncoderFrameRate() {
    using namespace vtwire;
    auto time = [](int64_t value, int32_t scale, uint32_t flags, uint8_t *big) {
        put64(big, uint64_t(value));
        put32(big + 8, uint32_t(scale));
        put32(big + 12, flags);
        put64(big + 16, 0);
    };
    uint8_t t[24];
    int64_t us = 0;
    time(1001, 30000, 1, t);
    assert(cmTimeUs(t, us) && us == 33366);
    time(123456789012345678ll, 1000000000, 1, t);   // a host time in nanoseconds
    assert(cmTimeUs(t, us) && us == 123456789012345ll);
    time(-3, 600, 3, t);
    assert(cmTimeUs(t, us) && us == -5000);
    time(1, 60, 0, t);              assert(!cmTimeUs(t, us));   // invalid
    time(0, 0, 1, t);               assert(!cmTimeUs(t, us));
    time(0, 0, 0x11, t);            assert(!cmTimeUs(t, us));   // indefinite
    time(0, 0, 5, t);               assert(!cmTimeUs(t, us));   // plus infinity
    time(INT64_MAX, 1, 1, t);       assert(!cmTimeUs(t, us));

    const struct { int64_t numerator; int32_t scale; double fps; } clips[] = {
        {1, 60, 60}, {1001, 60000, 60000.0 / 1001}, {1001, 24000, 24000.0 / 1001}, {20, 600, 30}, {1, 120, 120}, {1, 240, 240}, {1, 1, 1}};
    for (const auto &c : clips) {
        FrameRateMeter m;
        for (int i = 0; i < 300; ++i) {
            time(i * c.numerator, c.scale, 1, t);
            assert(cmTimeUs(t, us));
            m.add(us);
            if (i < 2) assert(!m.q16);
            else assert(m.q16 > c.fps * 65536 * 0.999 && m.q16 < c.fps * 65536 * 1.001);
        }
    }
    // Milliseconds: 60 a second as 0 17 33 50 67 ...; near enough to 60 not to be told again.
    FrameRateMeter m;
    for (int i = 0; i < 100; ++i) {
        m.add((i * 1000 + 30) / 60 * 1000);
        if (i > 8) assert(!frameRateMoved(60u << 16, m.q16));
    }
    // A pause, then a jump back: neither is a rate, and the steady rate before is kept until the new one is known.
    const uint32_t before = m.q16;
    m.add(1000000000);             assert(m.q16 == before);
    m.add(1000033333);             assert(m.q16 == before);
    m.add(1000066667);             assert(m.q16 > 29u << 16 && m.q16 < 31u << 16);
    m.add(5);                      assert(m.q16 > 29u << 16 && m.q16 < 31u << 16);

    // 60 expected, before the first pictures; a clip of 60 in an app that said 30, or nothing; a screen that stands still.
    assert(encoderFrameRate(60u << 16, 0, false) == 60u << 16);
    assert(encoderFrameRate(0, 0, false) == 30u << 16);
    assert(encoderFrameRate(30u << 16, 60u << 16, false) == 60u << 16);
    assert(encoderFrameRate(0, 60u << 16, true) == 60u << 16);
    assert(encoderFrameRate(60u << 16, 24u << 16, false) == 24u << 16);
    assert(encoderFrameRate(60u << 16, 1u << 16, true) == 60u << 16);
    assert(frameRateMoved(0, 30u << 16) && frameRateMoved(30u << 16, 60u << 16) && frameRateMoved(60u << 16, 50u << 16));
    assert(!frameRateMoved(60u << 16, 3928228u));   // 59.94
}

// Interlaced H.264 is not the hardware's: the avcC tells. The parameter sets are x264's and ffmpeg's bit stream filter's; the
// values expected are the encoder's own settings (--tff, --bff, progressive).
static void testAvcInterlaced() {
    using namespace vtwire;
    struct { const char *sps; bool interlaced; } cases[] = {
        {"6764002aacd940780227e59a808080a0000003002000000f01e30632c0", false},      // High 1080p60
        {"6742c02ad900780227e59a808080a0000003002000000f01e30649", false},          // Constrained Baseline 1080p60
        {"67641034acb80f0044fcb350101014000003000400000300f010", false},            // High Intra 1080p30
        {"6764000cacd9452e9a808080a0000003002000000781e28532c0", false},            // 80x80
        {"67640029ac720440d83de6e6a0202028000003000800000301e078c18c23", false},    // 854x480, 16 reference frames
        {"67640029acd94078044fdcd4040405000003000100000300321f162d96", true},       // 1080i50, MBAFF
        {"67640029acd940780447dcd4040405000003000100000300320f183196", true},       // progressive pictures in an interlaced stream
    };
    for (const auto &c : cases) {
        std::vector<uint8_t> sps;
        for (const char *h = c.sps; *h; h += 2) {
            unsigned v = 0;
            assert(std::sscanf(h, "%2x", &v) == 1);
            sps.push_back(uint8_t(v));
        }
        bool known = false;
        assert(avcFrameMbsOnly(sps.data(), uint32_t(sps.size()), known) == !c.interlaced && known);
        std::vector<uint8_t> avcC = {1, sps[1], sps[2], sps[3], 0xff, 0xe1, uint8_t(sps.size() >> 8), uint8_t(sps.size())};
        avcC.insert(avcC.end(), sps.begin(), sps.end());
        assert(avcInterlaced(avcC.data(), uint32_t(avcC.size())) == c.interlaced);
        // Cut off anywhere: no read outside, and never taken for interlaced.
        for (size_t n = 0; n < avcC.size(); ++n) {
            const std::vector<uint8_t> part(avcC.begin(), avcC.begin() + long(n));
            assert(!avcInterlaced(part.data(), uint32_t(n)));
        }
    }
    const std::vector<uint8_t> zeros(64, 0);
    assert(!avcInterlaced(zeros.data(), uint32_t(zeros.size())));
    std::vector<uint8_t> bad = {0x67, 100, 0, 40};
    bad.resize(40, 0);
    bool known = true;
    avcFrameMbsOnly(bad.data(), uint32_t(bad.size()), known);
    assert(!known);
}

static void testStreamSize() {
    using vtwire::takeStreamSize;
    uint32_t w = 854, h = 480;
    assert(!takeStreamSize(856, 480, false, w, h) && w == 854 && h == 480);     // the coded size rounded up: the same picture
    assert(!takeStreamSize(854, 480, false, w, h) && !takeStreamSize(0, 0, true, w, h) && w == 854);
    assert(takeStreamSize(1920, 1080, true, w, h) && w == 1920 && h == 1080);   // a change inside the stream
    assert(!takeStreamSize(1920, 1088, false, w, h) && h == 1080);
    assert(!takeStreamSize(1920, 1080, true, w, h));                            // a change of something else
    assert(takeStreamSize(1918, 1080, true, w, h) && w == 1918);                // there nothing else says the size
    w = 1920;
    assert(takeStreamSize(640, 360, false, w, h) && w == 640 && h == 360);      // started again after a change, from the old description
}

static void testDeviceRoom() {
    using namespace vtwire;
    const uint64_t hd = pictureBlocks(1920, 1080), uhd = pictureBlocks(3840, 2160), k8 = pictureBlocks(7680, 4320);
    assert(hd == 120u * 68u && uhd == 240u * 135u);
    // The lock screen's 4K clips: as before, idle ones go from the third on, any that owes nothing from the fourth on.
    assert(deviceRoom(0, 0, uhd) == DeviceRoom::Enough);
    assert(deviceRoom(1, uhd, uhd) == DeviceRoom::Enough);
    assert(deviceRoom(2, 2 * uhd, uhd) == DeviceRoom::Tight);
    assert(deviceRoom(3, 3 * uhd, uhd) == DeviceRoom::None);
    // Four 1080p videos at once: nobody has to go.
    assert(deviceRoom(3, 3 * hd, hd) == DeviceRoom::Enough);
    assert(deviceRoom(4, 4 * hd, hd) == DeviceRoom::Enough);
    assert(deviceRoom(5, 5 * hd, hd) == DeviceRoom::Tight);
    // The device's places: never more than seven decoders.
    assert(deviceRoom(7, 7, 1) == DeviceRoom::None);
    // One 8K picture alone is allowed, whatever its size.
    assert(deviceRoom(0, 0, k8) == DeviceRoom::Enough);
    assert(deviceRoom(1, hd, k8) == DeviceRoom::None);
}

// The pixel buffers the guest is asked for must hold the device's whole buffer, or every picture is copied. 645120 and 647168 bytes for
// 854x480: measured on a tablet with the same video unit (OnePlus Pad 2 Pro port, d49f153ec, 116 of 116 pictures copied).
static void testSurfaceAllocation() {
    using namespace vtwire;
    assert(pictureAllocation(854, 480, false) == 647168u);
    assert(pictureAllocation(1920, 1080, false) == 1920u * 1088u * 3u / 2u);        // whole pages as it is
    assert(pictureAllocation(3840, 2160, true) == 7680u * 2176u * 3u / 2u);
    assert(pictureAllocation(854, 480, true) == 1792u * 480u * 3u / 2u);
    for (uint32_t w = 96; w <= 4096; w += 2) {
        const uint64_t bytes = pictureAllocation(w, 480, false);
        assert(bytes % 4096u == 0u && bytes >= uint64_t(w) * 480u * 3u / 2u && bytes < uint64_t(w + 127u) * 480u * 3u / 2u + 4096u);
    }

    // What goes to the guest names that size; CoreVideo takes the larger of it and the end of the planes.
    Plist *p = new Plist();
    const int top = surfaceProperties(*p, "ITU_R_709_2", nullptr, "ITU_R_709_2", pictureAllocation(854, 480, false));
    uint8_t out[512] = {};
    const uint32_t n = p->write(top, out, sizeof out);
    assert(top >= 0 && n > 8 && memcmp(out, "bplist00", 8) == 0);
    const std::vector<uint8_t> plist(out, out + n);
    const auto has = [&plist](const void *what, size_t size) {
        for (size_t i = 0; i + size <= plist.size(); ++i) if (memcmp(plist.data() + i, what, size) == 0) return true;
        return false;
    };
    const uint8_t size[4] = {0x00, 0x09, 0xe0, 0x00};   // 647168, big-endian as in every bplist00
    assert(has("IOSurfaceAllocSize", 18) && has(size, 4));
    assert(has("IOSurfaceYCbCrMatrix", 20) && has("IOSurfaceTransferFunction", 25) && !has("IOSurfaceColorPrimaries", 23));
    delete p;
}

int main() {
    testSurfaceAllocation();
    testHardwareConstants();
    testUcRegionAndQueueWrap();
    testParseSysResponse();
    testVtWireBplistAndEncoderProps();
    testEncoderFrameRate();
    testHvcC();
    testAvcInterlaced();
    testDeviceRoom();
    testStreamSize();
    std::printf("PASS: video_host_test (Iris4 alor regs + HFI Gen2 queues/wrap + SysInit/ImgVer + VtWire bplist00 ASan+UBSan 100%% OK)\n");
    return 0;
}
