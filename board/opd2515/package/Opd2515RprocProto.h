// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515 / SM8845P): Zero-kernel-dependency Remoteproc, SMEM GLINK
// descriptor, QRTR RESUME_TX retry queue, and ADSP audio/sensor stall rules.
//
// Shared verbatim between kernel drivers (`Opd2515Rproc.cpp`, `Opd2515Sensors.cpp`,
// `Opd2515HwMon.cpp`) and host ASan+UBSan unit tests (`tests/telemetry_host_test.cpp`).
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace opd2515_rproc {

// Qualcomm SMP2P `slave-kernel` canonical status bits (matches Opd2515Rproc.cpp).
static constexpr uint32_t kSmp2pFatal    = 1u << 0;
static constexpr uint32_t kSmp2pReady    = 1u << 1;
static constexpr uint32_t kSmp2pHandover = 1u << 2;
static constexpr uint32_t kSmp2pStopAck  = 1u << 3;
static constexpr uint32_t kSmp2pBootMask = kSmp2pFatal | kSmp2pReady | kSmp2pHandover;

// Skip waiting 1000 ms for `stop-ack` when WPSS is already in FATAL crash state or
// has already acknowledged stop; prevents starving ADSP on the shared rprocThread.
static inline bool shouldWaitWpssStopAck(uint32_t slaveBits) {
    return (slaveBits & (kSmp2pFatal | kSmp2pStopAck)) == 0u;
}

// Guard handover proxy-rail/BCM release (cx/mx/CE0/LP0) so stale pre-reset SMEM
// `slave-kernel` bits (e.g. 0x107 after WPSS crash or 0x10e after warm stop) cannot
// prematurely drop power rails BEFORE PAS_AUTH_AND_RESET or BEFORE WPSS clears SMP2P.
static inline bool shouldReleaseHandover(uint32_t slaveBits,
                                         bool handedOver,
                                         bool booting,
                                         bool sawResetClear) {
    if (handedOver) return false;
    if ((slaveBits & kSmp2pHandover) == 0u) return false;
    if (booting && !sawResetClear) return false;
    return true;
}

// Guard fatal crash-reason / SMEM-611 dump so pre-reset stale `kSmp2pFatal` bits
// read during cold restart setup do not re-dump 4 KiB over serial and starve ADSP.
static inline bool shouldLogFatalDump(uint32_t changed,
                                      uint32_t slaveBits,
                                      bool booting,
                                      bool sawResetClear) {
    if ((changed & slaveBits & kSmp2pFatal) == 0u) return false;
    if (booting && !sawResetClear) return false;
    return true;
}

// Reset SMEM GLINK descriptor + TX FIFO on cold bring-up (never when attaching to an
// already-running healthy subsystem).
static inline bool shouldResetGlinkSmemOnBringup(bool forceColdBoot, uint32_t preResetSlave) {
    if (forceColdBoot) return true;
    const bool alreadyHealthy = ((preResetSlave & kSmp2pReady) != 0u) &&
                                ((preResetSlave & kSmp2pFatal) == 0u);
    return !alreadyHealthy;
}

// Canonical Qualcomm SMEM item 478 GLINK descriptor layout:
//   d[0] = tx.tail (written by remote), d[1] = tx.head (written by APPS)
//   d[2] = rx.tail (written by APPS),   d[3] = rx.head (written by remote)
struct GlinkDescDecoded {
    uint32_t txTail;
    uint32_t txHead;
    uint32_t txPending;
    uint32_t rxTail;
    uint32_t rxHead;
    uint32_t rxPending;
    bool     txValid;
    bool     rxValid;
};

static inline void decodeGlinkDesc(uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3,
                                   uint32_t txLen, uint32_t rxLen,
                                   GlinkDescDecoded *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->txTail = d0;
    out->txHead = d1;
    out->rxTail = d2;
    out->rxHead = d3;
    if (txLen > 0u && d0 < txLen && d1 < txLen) {
        out->txValid = true;
        out->txPending = (d1 >= d0) ? (d1 - d0) : (txLen - d0 + d1);
    }
    if (rxLen > 0u && d2 < rxLen && d3 < rxLen) {
        out->rxValid = true;
        out->rxPending = (d3 >= d2) ? (d3 - d2) : (rxLen - d2 + d3);
    }
}

// Bounded zero-allocation QRTR RESUME_TX retry ring (deduplicated, zero silent drops).
static constexpr uint32_t kQrtrResumeQueueCap = 4u;

struct QrtrResumeEntry {
    uint32_t srcNode;
    uint32_t srcPort;
    uint32_t dstPort;
};

struct QrtrResumeQueue {
    QrtrResumeEntry slots[kQrtrResumeQueueCap];
    uint8_t  head;
    uint8_t  count;
    uint32_t retries;
    uint32_t drops;
};

static inline void qrtrResumeQueueReset(QrtrResumeQueue *q) {
    if (!q) return;
    memset(q, 0, sizeof(*q));
}

// Enqueues a failed RESUME_TX for deferred retry. Deduplicates identical endpoints.
// Returns true if queued (or already queued), false if full (increments `drops`).
static inline bool qrtrResumeQueuePush(QrtrResumeQueue *q,
                                       uint32_t srcNode,
                                       uint32_t srcPort,
                                       uint32_t dstPort) {
    if (!q) return false;
    q->retries++;
    for (uint8_t i = 0u; i < q->count && i < kQrtrResumeQueueCap; ++i) {
        const uint32_t idx = (static_cast<uint32_t>(q->head) + i) % kQrtrResumeQueueCap;
        if (q->slots[idx].srcNode == srcNode &&
            q->slots[idx].srcPort == srcPort &&
            q->slots[idx].dstPort == dstPort) {
            return true;
        }
    }
    if (q->count >= kQrtrResumeQueueCap) {
        q->drops++;
        return false;
    }
    const uint32_t tail = (static_cast<uint32_t>(q->head) + q->count) % kQrtrResumeQueueCap;
    q->slots[tail].srcNode = srcNode;
    q->slots[tail].srcPort = srcPort;
    q->slots[tail].dstPort = dstPort;
    q->count++;
    return true;
}

static inline bool qrtrResumeQueuePeek(const QrtrResumeQueue *q, QrtrResumeEntry *out) {
    if (!q || !out || q->count == 0u) return false;
    *out = q->slots[q->head % kQrtrResumeQueueCap];
    return true;
}

static inline void qrtrResumeQueuePop(QrtrResumeQueue *q) {
    if (!q || q->count == 0u) return;
    q->head = static_cast<uint8_t>((static_cast<uint32_t>(q->head) + 1u) % kQrtrResumeQueueCap);
    q->count--;
}

// HwMon stall detection helpers (zero false positives on idle/sleeping systems).
static constexpr uint64_t kAudioStallThreshMs  = 3000ULL;
static constexpr uint64_t kSensorStallThreshMs = 5000ULL;

static inline bool isAudioStalled(bool running,
                                  uint32_t inFlight,
                                  uint32_t minInFlight,
                                  uint64_t lastDoneMs,
                                  uint64_t nowMs,
                                  uint64_t threshMs = kAudioStallThreshMs,
                                  uint64_t *outStallMs = nullptr) {
    if (outStallMs) *outStallMs = 0ULL;
    if (!running || inFlight < minInFlight || lastDoneMs == 0ULL || nowMs <= lastDoneMs) {
        return false;
    }
    const uint64_t age = nowMs - lastDoneMs;
    if (outStallMs) *outStallMs = age;
    return age >= threshMs;
}

static inline bool isSensorStalled(bool accelActive,
                                   bool sleeping,
                                   uint32_t accelSamples,
                                   uint64_t lastSampleMs,
                                   uint64_t nowMs,
                                   uint64_t threshMs = kSensorStallThreshMs,
                                   uint64_t *outStaleMs = nullptr) {
    if (outStaleMs) *outStaleMs = 0ULL;
    if (!accelActive || sleeping || accelSamples == 0u || lastSampleMs == 0ULL || nowMs <= lastSampleMs) {
        return false;
    }
    const uint64_t age = nowMs - lastSampleMs;
    if (outStaleMs) *outStaleMs = age;
    return age >= threshMs;
}

// ---- Sound guard ----
// Sound goes to the audio DSP in blocks of 10 ms, four of them at a time, and each one comes back when it has been played. When
// blocks are out and none comes back for two seconds, the sound has stopped for good: nothing else in the driver would notice.
// Whether the DSP as a whole is gone or only the sound path is asked with one message that it answers in any state.
static constexpr uint32_t kSoundQuietMs = 2000u;    // 50 times the length of the four blocks
static constexpr uint32_t kSoundGapMs   = 500u;     // nobody looked for longer than this (system sleep, a long command): not counted
static constexpr uint32_t kSoundAskMs   = 30000u;   // a DSP that did not answer is asked again
static constexpr uint32_t kSoundProofMs = 60000u;   // sound for this long after a rebuild: it helped, a later stop may have another

enum class SoundState : uint8_t { Ok = 0, Asking = 1, PathDead = 2, DspDead = 3 };
enum class SoundEvent : uint8_t { None, Stopped, AskAgain, Rebuild, Back };

struct SoundSample {
    uint64_t nowMs;
    uint64_t done;        // blocks that came back, ever
    uint32_t out;         // blocks at the DSP now
    uint32_t dspRead;     // where the DSP reads in our message queue
    uint32_t dspSent;     // messages from the DSP, all services
    bool     running;     // the sound path is up
    bool     mayRebuild;  // allowed, nobody records, no memory fault, the system stays awake
};

struct SoundGuard {
    uint64_t lastMs = 0u, done = 0u;
    uint32_t quietMs = 0u, sinceAskMs = 0u, flowMs = 0u;
    uint32_t readThen = 0u, sentThen = 0u;
    uint32_t stops = 0u, dspStops = 0u, rebuilds = 0u, backs = 0u;
    SoundState state = SoundState::Ok, before = SoundState::Ok;
    bool rebuilt = false, dspReads = false, dspSends = false;

    SoundEvent step(const SoundSample &s) {
        const uint64_t past = s.nowMs > lastMs ? s.nowMs - lastMs : 0u;
        const uint32_t gap = (lastMs == 0u || past > kSoundGapMs) ? 0u : static_cast<uint32_t>(past);
        lastMs = s.nowMs;
        if (rebuilt && state == SoundState::Ok && s.running && (flowMs += gap) >= kSoundProofMs) rebuilt = false;
        if (s.done != done) {
            done = s.done;
            const bool back = state != SoundState::Ok;
            if (back) { backs++; flowMs = 0u; }
            state = SoundState::Ok;
            restart(s);
            return back ? SoundEvent::Back : SoundEvent::None;
        }
        if (!s.running || s.out == 0u) {
            restart(s);
            return SoundEvent::None;
        }
        quietMs += gap;
        if (quietMs < kSoundQuietMs / 2u) { readThen = s.dspRead; sentThen = s.dspSent; }
        if (quietMs < kSoundQuietMs) return SoundEvent::None;
        dspReads = s.dspRead != readThen;
        dspSends = s.dspSent != sentThen;
        switch (state) {
        case SoundState::Ok:
            stops++;
            ask();
            return SoundEvent::Stopped;
        case SoundState::PathDead:
            if (rebuilt || !s.mayRebuild) break;
            rebuilt = true;
            rebuilds++;
            restart(s);
            return SoundEvent::Rebuild;
        case SoundState::DspDead:
            if ((sinceAskMs += gap) < kSoundAskMs) break;
            ask();
            return SoundEvent::AskAgain;
        case SoundState::Asking: break;
        }
        return SoundEvent::None;
    }

    // The sound path rested and does not start any more: the DSP may have died in the meantime, with no block out.
    SoundEvent startFailed() {
        if (state == SoundState::Asking || state == SoundState::DspDead) return SoundEvent::None;
        const bool first = state == SoundState::Ok;
        if (first) stops++;
        quietMs = 0u;
        dspReads = dspSends = false;
        ask();
        return first ? SoundEvent::Stopped : SoundEvent::AskAgain;
    }

    // The answer to Stopped and AskAgain. True: this is news, worth a line in the log.
    bool answered(bool yes) {
        if (state != SoundState::Asking) return false;
        state = yes ? SoundState::PathDead : SoundState::DspDead;
        if (!yes && before != SoundState::DspDead) dspStops++;
        sinceAskMs = 0u;
        return state != before;
    }

    // The DSP answered some other request.
    void heard() {
        if (state == SoundState::DspDead) state = SoundState::PathDead;
    }

private:
    void ask() { before = state; state = SoundState::Asking; }
    void restart(const SoundSample &s) { quietMs = 0u; readThen = s.dspRead; sentThen = s.dspSent; }
};

// The memory of the sound blocks may be taken away from the DSP only when it has confirmed the end of everything that uses it. A
// DSP that touches it later faults, and that brings the whole SoC down (L-19). No answer, or a no, counts as "still in use".
static inline bool maySoundMemoryGo(uint32_t unconfirmed, bool linkUp, bool mapped) {
    return unconfirmed == 0u && (linkUp || !mapped);
}

// ---- Qualcomm GLINK SSR ("glink_ssr") wire protocol ----
// Standard 48-byte DO_CLEANUP request and 12-byte CLEANUP_DONE reply exchanged with
// peer DSPs (e.g. ADSP over pt[01]) so peers tear down direct SMEM GLINK partitions
// (e.g. pt[15] WPSS<->ADSP) cleanly after PAS_SHUTDOWN and before remoteproc restart.
static constexpr uint32_t kGlinkSsrVersion          = 0u;
static constexpr uint32_t kGlinkSsrDoCleanup        = 0u;
static constexpr uint32_t kGlinkSsrCleanupDone      = 1u;
static constexpr uint32_t kGlinkSsrNameCap          = 32u;
static constexpr uint32_t kGlinkSsrDoCleanupBytes   = 16u + kGlinkSsrNameCap; // 48 B
static constexpr uint32_t kGlinkSsrCleanupDoneBytes = 12u;

static inline void wrLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
}

static inline void wrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

static inline uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

static inline uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline uint32_t encodeGlinkSsrDoCleanup(uint32_t seqNum,
                                               const char *subsysName,
                                               uint8_t out[kGlinkSsrDoCleanupBytes]) {
    if (!subsysName || !subsysName[0] || !out) return 0u;
    uint32_t nameLen = 0u;
    while (subsysName[nameLen] != '\0' && nameLen < (kGlinkSsrNameCap - 1u)) nameLen++;
    memset(out, 0, kGlinkSsrDoCleanupBytes);
    wrLe32(out + 0u,  kGlinkSsrVersion);
    wrLe32(out + 4u,  kGlinkSsrDoCleanup);
    wrLe32(out + 8u,  seqNum);
    wrLe32(out + 12u, nameLen);
    memcpy(out + 16u, subsysName, nameLen);
    return kGlinkSsrDoCleanupBytes;
}

static inline bool decodeGlinkSsrCleanupDone(const uint8_t *data,
                                             uint32_t len,
                                             uint32_t *outSeqNum) {
    if (!data || len < kGlinkSsrCleanupDoneBytes) return false;
    if (rdLe32(data + 0u) != kGlinkSsrVersion) return false;
    if (rdLe32(data + 4u) != kGlinkSsrCleanupDone) return false;
    if (outSeqNum) *outSeqNum = rdLe32(data + 8u);
    return true;
}

// ---- Qualcomm QMI SSCTL (svc 0x002b, msg 0x0023 SUBSYS_EVENT_REQ) wire protocol ----
static constexpr uint32_t kQmiSvcSsctl             = 0x002bu;
static constexpr uint16_t kQmiSsctlSubsysEventReq  = 0x0023u;
static constexpr uint32_t kSsctlSubsysNameMax      = 15u;
static constexpr uint8_t  kQmiCtrlReq              = 0x00u;
static constexpr uint8_t  kQmiCtrlResp             = 0x02u;

enum SsctlSsrEvent : uint32_t {
    kSsctlBeforePowerup  = 0u,
    kSsctlAfterPowerup   = 1u,
    kSsctlBeforeShutdown = 2u,
    kSsctlAfterShutdown  = 3u,
};

enum SsctlEventDriven : uint32_t {
    kSsctlDrivenForced   = 0u,
    kSsctlDrivenGraceful = 1u,
};

// Encodes QMI SSCTL_SUBSYS_EVENT_REQ (0x0023):
//   TLV 0x01: u8 name_len + ASCII name (QMI_DATA_LEN + VAR_LEN_ARRAY, max 15 B)
//   TLV 0x02: u32 event (0=BEFORE_POWERUP, 1=AFTER_POWERUP, 2=BEFORE_SHUTDOWN, 3=AFTER_SHUTDOWN)
//   TLV 0x10: u32 evt_driven (0=FORCED, 1=GRACEFUL)
// Returns total encoded byte length, or 0 on invalid arguments / insufficient buffer.
static inline uint32_t encodeQmiSsctlSubsysEventReq(uint16_t txnId,
                                                    const char *subsysName,
                                                    uint32_t event,
                                                    uint32_t driven,
                                                    uint8_t *out,
                                                    uint32_t outCap) {
    if (!txnId || !subsysName || !subsysName[0] || !out) return 0u;
    if (event > kSsctlAfterShutdown || driven > kSsctlDrivenGraceful) return 0u;
    uint32_t nameLen = 0u;
    while (subsysName[nameLen] != '\0' && nameLen < kSsctlSubsysNameMax) nameLen++;
    const uint32_t tlv1Payload = 1u + nameLen;
    const uint32_t bodyLen = (3u + tlv1Payload) + (3u + 4u) + (3u + 4u);
    const uint32_t totalLen = 7u + bodyLen;
    if (totalLen > outCap) return 0u;

    out[0] = kQmiCtrlReq;
    wrLe16(out + 1u, txnId);
    wrLe16(out + 3u, kQmiSsctlSubsysEventReq);
    wrLe16(out + 5u, static_cast<uint16_t>(bodyLen));

    uint32_t pos = 7u;
    out[pos++] = 0x01u;
    wrLe16(out + pos, static_cast<uint16_t>(tlv1Payload)); pos += 2u;
    out[pos++] = static_cast<uint8_t>(nameLen);
    memcpy(out + pos, subsysName, nameLen); pos += nameLen;

    out[pos++] = 0x02u;
    wrLe16(out + pos, 4u); pos += 2u;
    wrLe32(out + pos, event); pos += 4u;

    out[pos++] = 0x10u;
    wrLe16(out + pos, 4u); pos += 2u;
    wrLe32(out + pos, driven); pos += 4u;
    return pos;
}

// Decodes standard QMI response TLV 0x02 (`qmi_response_type_v01`: u16 result, u16 error).
static inline bool decodeQmiRespResult(const uint8_t *data,
                                       uint32_t len,
                                       uint16_t expectedMsgId,
                                       uint16_t *outTxnId,
                                       uint16_t *outResult,
                                       uint16_t *outErr) {
    if (!data || len < 7u) return false;
    if (data[0] != kQmiCtrlResp) return false;
    const uint16_t txnId = rdLe16(data + 1u);
    const uint16_t msgId = rdLe16(data + 3u);
    const uint16_t bodyLen = rdLe16(data + 5u);
    if (msgId != expectedMsgId || 7u + static_cast<uint32_t>(bodyLen) > len) return false;
    uint32_t pos = 7u;
    const uint32_t end = 7u + static_cast<uint32_t>(bodyLen);
    while (pos + 3u <= end) {
        const uint8_t t = data[pos];
        const uint16_t tl = rdLe16(data + pos + 1u);
        pos += 3u;
        if (pos + tl > end) return false;
        if (t == 0x02u && tl == 4u) {
            if (outTxnId)  *outTxnId  = txnId;
            if (outResult) *outResult = rdLe16(data + pos);
            if (outErr)    *outErr    = rdLe16(data + pos + 2u);
            return true;
        }
        pos += tl;
    }
    return false;
}

} // namespace opd2515_rproc
