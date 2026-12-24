// SPDX-License-Identifier: BSD-2-Clause-Patent
// Shared-source Gate C host unit tests (ASan + UBSan) for QcomGlink.c and Opd2515RprocProto.h.
// Included by tests/telemetry_host_test.cpp so Linux & macOS Gate C execute it automatically.
#pragma once

#include <cstdio>
#include <cstdint>
#include <cstring>

#include "Opd2515RprocProto.h"

extern "C" {
#include "qcom/QcomGlink.h"
#include "qcom/QcomGlink.c"
}

namespace opd_glink_rproc_test {

struct MockLink {
    uint32_t d[4]; // d[0]=tx.tail, d[1]=tx.head, d[2]=rx.tail, d[3]=rx.head
    uint8_t  tx_buf[256];
    uint8_t  rx_buf[256];
    uint32_t kicks;
    uint32_t state_ups;
    uint32_t state_downs;
    uint32_t rx_count;
    uint32_t last_rx_len;
    uint8_t  last_rx[128];
};

static void mock_kick(void *ctx) { static_cast<MockLink *>(ctx)->kicks++; }
static void mock_state(void *ctx, QcomGlinkChannel *, int up) {
    auto *m = static_cast<MockLink *>(ctx);
    if (up) m->state_ups++;
    else m->state_downs++;
}
static void mock_recv(void *ctx, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
    auto *m = static_cast<MockLink *>(ctx);
    m->rx_count++;
    m->last_rx_len = len;
    if (len <= sizeof(m->last_rx)) std::memcpy(m->last_rx, data, len);
}

static uint32_t rd32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
static void wr32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

static void remote_push_rx(MockLink *m, const uint8_t *hdr, uint32_t hlen, const uint8_t *pay, uint32_t plen) {
    uint32_t head = m->d[3];
    for (uint32_t i = 0; i < hlen; ++i) { m->rx_buf[head] = hdr[i]; if (++head == sizeof(m->rx_buf)) head = 0; }
    for (uint32_t i = 0; i < plen; ++i) { m->rx_buf[head] = pay[i]; if (++head == sizeof(m->rx_buf)) head = 0; }
    head = (head + 7u) & ~7u;
    if (head >= sizeof(m->rx_buf)) head -= static_cast<uint32_t>(sizeof(m->rx_buf));
    m->d[3] = head;
}

static void remote_push_cmd(MockLink *m, uint16_t cmd, uint16_t p1, uint32_t p2) {
    uint8_t b[8] = {
        static_cast<uint8_t>(cmd), static_cast<uint8_t>(cmd >> 8),
        static_cast<uint8_t>(p1),  static_cast<uint8_t>(p1 >> 8),
        0, 0, 0, 0
    };
    wr32(b + 4, p2);
    remote_push_rx(m, b, 8u, nullptr, 0u);
}

static void remote_push_open(MockLink *m, uint16_t rcid, const char *name) {
    uint32_t n = static_cast<uint32_t>(std::strlen(name)) + 1u;
    uint8_t b[8] = { QCOM_GLINK_OPEN, 0, static_cast<uint8_t>(rcid), static_cast<uint8_t>(rcid >> 8), 0, 0, 0, 0 };
    wr32(b + 4, n);
    remote_push_rx(m, b, 8u, reinterpret_cast<const uint8_t *>(name), n);
}

static void remote_push_intent(MockLink *m, uint16_t rcid, uint32_t sz, uint32_t id) {
    uint8_t b[16] = { QCOM_GLINK_INTENT, 0, static_cast<uint8_t>(rcid), static_cast<uint8_t>(rcid >> 8), 0, 0, 0, 0 };
    wr32(b + 4, 1u);
    wr32(b + 8, sz);
    wr32(b + 12, id);
    remote_push_rx(m, b, 16u, nullptr, 0u);
}

static void remote_push_data(MockLink *m, uint16_t rcid, uint32_t liid, const uint8_t *pay, uint32_t len) {
    uint8_t b[16] = { QCOM_GLINK_TX_DATA, 0, static_cast<uint8_t>(rcid), static_cast<uint8_t>(rcid >> 8), 0, 0, 0, 0 };
    wr32(b + 4, liid);
    wr32(b + 8, len);
    wr32(b + 12, 0u);
    remote_push_rx(m, b, 16u, pay, len);
}

struct TxRec {
    uint16_t cmd;
    uint16_t p1;
    uint32_t p2;
    uint32_t p3;
    uint32_t p4;
};

static uint32_t remote_drain_tx(MockLink *m, TxRec *recs, uint32_t max_recs) {
    uint32_t cnt = 0;
    while (m->d[0] != m->d[1]) {
        uint8_t h[8];
        uint32_t t = m->d[0];
        for (uint32_t i = 0; i < 8u; ++i) h[i] = m->tx_buf[(t + i) % sizeof(m->tx_buf)];
        uint16_t cmd = static_cast<uint16_t>(h[0] | (h[1] << 8));
        uint16_t p1  = static_cast<uint16_t>(h[2] | (h[3] << 8));
        uint32_t p2  = rd32(h + 4);
        uint32_t adv = 8u, p3 = 0u, p4 = 0u;
        if (cmd == QCOM_GLINK_OPEN) {
            adv = (8u + (p2 & 0xffffu) + 7u) & ~7u;
        } else if (cmd == QCOM_GLINK_INTENT) {
            uint8_t extra[8];
            for (uint32_t i = 0; i < 8u; ++i) extra[i] = m->tx_buf[(t + 8u + i) % sizeof(m->tx_buf)];
            p3 = rd32(extra);
            p4 = rd32(extra + 4);
            adv = 8u + 8u * p2;
        } else if (cmd == QCOM_GLINK_TX_DATA || cmd == QCOM_GLINK_TX_DATA_CONT) {
            uint8_t extra[8];
            for (uint32_t i = 0; i < 8u; ++i) extra[i] = m->tx_buf[(t + 8u + i) % sizeof(m->tx_buf)];
            p3 = rd32(extra);
            p4 = rd32(extra + 4);
            adv = (16u + p3 + 7u) & ~7u;
        }
        if (recs && cnt < max_recs) {
            recs[cnt] = { cmd, p1, p2, p3, p4 };
        }
        cnt++;
        m->d[0] = (m->d[0] + adv) % static_cast<uint32_t>(sizeof(m->tx_buf));
    }
    return cnt;
}

static QcomGlinkChannel *setup_open_channel(MockLink *m, QcomGlink *g, uint8_t *storage,
                                            uint32_t features, uint32_t intent_cnt, int &fails) {
    std::memset(m, 0, sizeof(*m));
    QcomGlinkFifo tx = { &m->d[1], &m->d[0], m->tx_buf, static_cast<uint32_t>(sizeof(m->tx_buf)) };
    QcomGlinkFifo rx = { &m->d[3], &m->d[2], m->rx_buf, static_cast<uint32_t>(sizeof(m->rx_buf)) };
    qcom_glink_init(g, tx, rx, mock_kick, m);
    QcomGlinkClient cli = { mock_state, mock_recv };
    QcomGlinkChannel *ch = qcom_glink_channel(g, "IPCRTR", 64u, intent_cnt, storage, &cli, m, 1);
    if (!ch) { fails++; return nullptr; }
    qcom_glink_poll(g);
    remote_drain_tx(m, nullptr, 0);
    remote_push_cmd(m, QCOM_GLINK_VERSION, 1u, features);
    remote_push_cmd(m, QCOM_GLINK_VERSION_ACK, 1u, features);
    qcom_glink_poll(g);
    remote_drain_tx(m, nullptr, 0);
    remote_push_open(m, 10u, "IPCRTR");
    remote_push_cmd(m, QCOM_GLINK_OPEN_ACK, ch->lcid, 0u);
    qcom_glink_poll(g);
    remote_drain_tx(m, nullptr, 0);
    if (!ch->up) fails++;
    return ch;
}

static int run_all() {
    int fails = 0;
    auto check = [&](bool cond, const char *msg) {
        if (!cond) {
            std::fprintf(stderr, "FAIL [glink_rproc_tests]: %s\n", msg);
            fails++;
        }
    };

    // ---- 1. QcomGlink RX_DONE / RX_DONE_W_REUSE retry when TX FIFO full ----
    {
        MockLink m;
        QcomGlink g;
        uint8_t storage[2 * 64];
        QcomGlinkChannel *ch = setup_open_channel(&m, &g, storage, QCOM_GLINK_FEATURE_INTENT_REUSE, 2u, fails);
        check(ch != nullptr, "reuse channel up");

        m.d[0] = 0u;
        m.d[1] = static_cast<uint32_t>(sizeof(m.tx_buf)) - 24u;
        check(qcom_glink_tx_avail(&g.tx) == 0u, "tx_avail == 0");

        const uint8_t msg[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
        remote_push_data(&m, 10u, 1u, msg, sizeof(msg));
        check(qcom_glink_poll(&g) == 1, "polled TX_DATA while TX full");
        check(m.rx_count == 1u && m.last_rx_len == 8u, "data delivered");
        check(g.rx_done_retries >= 1u && ch->local[0].done_pending == 1u, "done_pending recorded");
        check(g.notify_sent == 1u, "READ_NOTIF sent when RX_DONE blocked");

        // Remote drains TX FIFO -> next poll MUST flush RX_DONE_W_REUSE!
        m.d[0] = m.d[1];
        qcom_glink_poll(&g);
        TxRec recs[16];
        uint32_t n = remote_drain_tx(&m, recs, 16);
        bool sawDoneReuse = false;
        for (uint32_t i = 0; i < n; ++i) {
            if (recs[i].cmd == QCOM_GLINK_RX_DONE_W_REUSE && recs[i].p1 == ch->lcid && recs[i].p2 == 1u) {
                sawDoneReuse = true;
            }
        }
        check(sawDoneReuse && ch->local[0].done_pending == 0u, "RX_DONE_W_REUSE retried & cleared");

        // Non-reuse mode: must retry BOTH RX_DONE and INTENT re-advertise
        ch = setup_open_channel(&m, &g, storage, 0u, 2u, fails);
        m.d[0] = 0u;
        m.d[1] = static_cast<uint32_t>(sizeof(m.tx_buf)) - 24u;
        remote_push_data(&m, 10u, 1u, msg, sizeof(msg));
        check(qcom_glink_poll(&g) == 1, "polled TX_DATA non-reuse");
        m.d[0] = m.d[1];
        qcom_glink_poll(&g);
        n = remote_drain_tx(&m, recs, 16);
        bool sawDone = false, sawIntent = false;
        for (uint32_t i = 0; i < n; ++i) {
            if (recs[i].cmd == QCOM_GLINK_RX_DONE && recs[i].p1 == ch->lcid && recs[i].p2 == 1u) sawDone = true;
            if (recs[i].cmd == QCOM_GLINK_INTENT && recs[i].p1 == ch->lcid && recs[i].p4 == 1u) sawIntent = true;
        }
        check(sawDone && sawIntent, "non-reuse RX_DONE + INTENT re-advertise retried");
    }

    // ---- 2. QcomGlink remote intent dedup + RX_INTENT_REQ size escalation ----
    {
        MockLink m;
        QcomGlink g;
        uint8_t storage[2 * 64];
        QcomGlinkChannel *ch = setup_open_channel(&m, &g, storage, QCOM_GLINK_FEATURE_INTENT_REUSE, 2u, fails);

        remote_push_intent(&m, 10u, 32u, 7u);
        remote_push_intent(&m, 10u, 64u, 7u); // same ID updated in-place!
        qcom_glink_poll(&g);
        uint32_t cnt7 = 0u, sz7 = 0u;
        for (unsigned k = 0; k < QCOM_GLINK_MAX_REMOTE_INTENTS; ++k) {
            if (ch->remote[k].valid && ch->remote[k].id == 7u) { cnt7++; sz7 = ch->remote[k].size; }
        }
        check(cnt7 == 1u && sz7 == 64u, "duplicate remote intent id=7 deduplicated & updated");

        uint8_t buf[96];
        std::memset(buf, 0x5a, sizeof(buf));
        check(qcom_glink_send(&g, ch, buf, 72u) == QcomGlinkAgain, "72B asks for intent");
        TxRec recs[16];
        uint32_t n = remote_drain_tx(&m, recs, 16);
        check(n == 1u && recs[0].cmd == QCOM_GLINK_RX_INTENT_REQ && recs[0].p2 == 72u, "asked 72B");

        // Escalate to 96B before 72B intent arrives -> must send fresh RX_INTENT_REQ(96)!
        check(qcom_glink_send(&g, ch, buf, 96u) == QcomGlinkAgain, "96B escalates intent ask");
        n = remote_drain_tx(&m, recs, 16);
        check(n == 1u && recs[0].cmd == QCOM_GLINK_RX_INTENT_REQ && recs[0].p2 == 96u, "escalated to 96B");

        // Same/smaller size does not spam duplicate requests
        check(qcom_glink_send(&g, ch, buf, 80u) == QcomGlinkAgain, "80B suppressed while 96B pending");
        check(remote_drain_tx(&m, recs, 16) == 0u, "no spam for <= intent_asked_size");
    }

    // ---- 3. QcomGlink atomic TX space check on CLOSE and RX_INTENT_REQ ----
    {
        MockLink m;
        QcomGlink g;
        uint8_t storage[2 * 64];
        (void)setup_open_channel(&m, &g, storage, QCOM_GLINK_FEATURE_INTENT_REUSE, 2u, fails);

        // Leave 8 B of tx_avail (enough for CLOSE_ACK, NOT CLOSE_ACK+CLOSE = 16 B)
        m.d[0] = 0u;
        m.d[1] = static_cast<uint32_t>(sizeof(m.tx_buf)) - 32u;
        check(qcom_glink_tx_avail(&g.tx) == 8u, "tx_avail == 8B");

        remote_push_cmd(&m, QCOM_GLINK_CLOSE, 10u, 0u);
        uint32_t headBefore = m.d[1];
        qcom_glink_poll(&g);

        uint32_t closeAcks = 0u, closes = 0u;
        m.d[0] = headBefore;
        TxRec recs[16];
        uint32_t n1 = remote_drain_tx(&m, recs, 16);
        for (uint32_t i = 0; i < n1; ++i) {
            if (recs[i].cmd == QCOM_GLINK_CLOSE_ACK) closeAcks++;
            if (recs[i].cmd == QCOM_GLINK_CLOSE) closes++;
        }
        check(closeAcks == 0u && closes == 0u, "CLOSE deferred cleanly when <16B TX room");

        qcom_glink_poll(&g);
        uint32_t n2 = remote_drain_tx(&m, recs, 16);
        for (uint32_t i = 0; i < n2; ++i) {
            if (recs[i].cmd == QCOM_GLINK_CLOSE_ACK) closeAcks++;
            if (recs[i].cmd == QCOM_GLINK_CLOSE) closes++;
        }
        check(closeAcks == 1u && closes == 1u && m.state_downs == 1u,
              "CLOSE emitted exactly 1 CLOSE_ACK + 1 CLOSE after TX drained");
    }

    // ---- 4. Opd2515RprocProto SMP2P restart, handover & SMEM GLINK descriptor guards ----
    {
        using namespace opd2515_rproc;
        // Stop-ack wait skip on fatal (0x107) / already-acked (0x10e)
        check(!shouldWaitWpssStopAck(0x107u), "skip 1000ms stop-ack wait on fatal 0x107");
        check(!shouldWaitWpssStopAck(0x10eu), "skip stop-ack wait when stop-ack already set");
        check(shouldWaitWpssStopAck(0x006u),  "wait stop-ack on healthy running 0x6");

        // Handover proxy-rail/CE0 release guard against stale pre-reset 0x107
        check(!shouldReleaseHandover(0x107u, false, true, false), "block premature handover on stale 0x107 before reset clear");
        check(!shouldLogFatalDump(0x107u, 0x107u, true, false),   "block redundant 4KiB fatal dump on stale pre-reset 0x107");
        check(shouldReleaseHandover(0x006u, false, true, true),   "release handover once after WPSS reset clear & ready");
        check(!shouldReleaseHandover(0x006u, true, true, true),   "never release handover twice");
        check(shouldLogFatalDump(0x001u, 0x107u, false, true),    "log fatal dump on real runtime crash");

        // Cold boot SMEM GLINK reset check
        check(shouldResetGlinkSmemOnBringup(true, 0x006u),  "force cold boot resets SMEM GLINK");
        check(shouldResetGlinkSmemOnBringup(false, 0x107u), "fatal pre-state resets SMEM GLINK");
        check(!shouldResetGlinkSmemOnBringup(false, 0x006u),"healthy attach preserves SMEM GLINK");

        // SMEM descriptor decoding: live ADSP freeze truth (d0=txTail=13856, d1=txHead=14680 -> 824B unread)
        GlinkDescDecoded gd = {};
        decodeGlinkDesc(13856u, 14680u, 4944u, 4944u, 16384u, 16384u, &gd);
        check(gd.txValid && gd.rxValid && gd.txTail == 13856u && gd.txHead == 14680u &&
              gd.txPending == 824u && gd.rxPending == 0u,
              "decodeGlinkDesc matches exact live ADSP 824B unread");
        // Wraparound case
        decodeGlinkDesc(16000u, 384u, 16200u, 100u, 16384u, 16384u, &gd);
        check(gd.txPending == 768u && gd.rxPending == 284u, "decodeGlinkDesc wraparound");

        // QRTR RESUME_TX retry queue (dedup + drop accounting)
        QrtrResumeQueue q = {};
        qrtrResumeQueueReset(&q);
        check(qrtrResumeQueuePush(&q, 5u, 0x10u, 0x4201u), "push #1");
        check(qrtrResumeQueuePush(&q, 5u, 0x10u, 0x4201u), "dedup same endpoint");
        check(q.count == 1u && q.retries == 2u && q.drops == 0u, "dedup kept count=1");
        check(qrtrResumeQueuePush(&q, 5u, 0x11u, 0x4201u), "push #2");
        check(qrtrResumeQueuePush(&q, 5u, 0x12u, 0x4201u), "push #3");
        check(qrtrResumeQueuePush(&q, 5u, 0x13u, 0x4201u), "push #4");
        check(!qrtrResumeQueuePush(&q, 5u, 0x14u, 0x4201u) && q.drops == 1u, "overflow increments drops (zero silence)");
        QrtrResumeEntry e = {};
        check(qrtrResumeQueuePeek(&q, &e) && e.srcPort == 0x10u, "FIFO peek #1");
        qrtrResumeQueuePop(&q);
        check(qrtrResumeQueuePeek(&q, &e) && e.srcPort == 0x11u && q.count == 3u, "FIFO pop -> #2");

        // HwMon audio & sensor stall detectors (zero false positives when idle/sleeping)
        uint64_t age = 0ULL;
        check(!isAudioStalled(false, 4u, 4u, 1000ULL, 99999ULL, 3000ULL, &age), "idle audio never stalled");
        check(!isAudioStalled(true, 3u, 4u, 1000ULL, 99999ULL, 3000ULL, &age),  "partial inflight not stalled");
        check(!isAudioStalled(true, 4u, 4u, 5000ULL, 7500ULL, 3000ULL, &age),   "2.5s < 3s not stalled");
        check(isAudioStalled(true, 4u, 4u, 5000ULL, 8000ULL, 3000ULL, &age) && age == 3000ULL,
              "active audio inFlight=4 stuck >= 3s flagged as stalled");

        check(!isSensorStalled(true, true, 16646u, 1000ULL, 99999ULL, 5000ULL, &age), "sleeping sensor never stalled");
        check(!isSensorStalled(false, false, 16646u, 1000ULL, 99999ULL, 5000ULL, &age), "inactive sensor never stalled");
        check(!isSensorStalled(true, false, 0u, 1000ULL, 99999ULL, 5000ULL, &age), "zero-sample startup never stalled");
        check(!isSensorStalled(true, false, 16646u, 5000ULL, 9999ULL, 5000ULL, &age), "4.999s < 5s not stalled");
        check(isSensorStalled(true, false, 16646u, 5000ULL, 10000ULL, 5000ULL, &age) && age == 5000ULL,
              "awake active accel frozen >= 5s flagged as stalled");

        // ---- 5. GLINK SSR ("glink_ssr") DO_CLEANUP / CLEANUP_DONE wire vectors ----
        uint8_t ssrBuf[kGlinkSsrDoCleanupBytes];
        std::memset(ssrBuf, 0xaa, sizeof(ssrBuf));
        check(encodeGlinkSsrDoCleanup(1u, "", ssrBuf) == 0u, "empty subsys rejected");
        check(encodeGlinkSsrDoCleanup(7u, "wpss", ssrBuf) == 48u, "DO_CLEANUP('wpss') == 48 B");
        check(rdLe32(ssrBuf + 0u) == 0u && rdLe32(ssrBuf + 4u) == 0u &&
              rdLe32(ssrBuf + 8u) == 7u && rdLe32(ssrBuf + 12u) == 4u &&
              std::memcmp(ssrBuf + 16u, "wpss\0\0\0\0", 8u) == 0,
              "DO_CLEANUP('wpss') exact wire layout");

        uint32_t doneSeq = 0u;
        const uint8_t doneOk[12] = { 0,0,0,0, 1,0,0,0, 7,0,0,0 };
        const uint8_t doneBadVer[12] = { 1,0,0,0, 1,0,0,0, 7,0,0,0 };
        const uint8_t doneBadResp[12] = { 0,0,0,0, 0,0,0,0, 7,0,0,0 };
        check(decodeGlinkSsrCleanupDone(doneOk, 12u, &doneSeq) && doneSeq == 7u, "CLEANUP_DONE valid");
        check(!decodeGlinkSsrCleanupDone(doneOk, 11u, &doneSeq), "CLEANUP_DONE truncated rejected");
        check(!decodeGlinkSsrCleanupDone(doneBadVer, 12u, &doneSeq), "CLEANUP_DONE bad version rejected");
        check(!decodeGlinkSsrCleanupDone(doneBadResp, 12u, &doneSeq), "CLEANUP_DONE bad response rejected");

        // ---- 6. QMI SSCTL (0x002b / 0x0023) SUBSYS_EVENT_REQ + RESP wire vectors ----
        uint8_t qmiBuf[48];
        const uint32_t qlen = encodeQmiSsctlSubsysEventReq(0x0012u, "wpss",
                                                           kSsctlBeforeShutdown, kSsctlDrivenForced,
                                                           qmiBuf, sizeof(qmiBuf));
        // Expected 29 B: 7B hdr + 8B TLV01(01 05 00 04 "wpss") + 7B TLV02(02 04 00 02 00 00 00) + 7B TLV10(10 04 00 00 00 00 00)
        const uint8_t expectSsctl[29] = {
            0x00, 0x12, 0x00, 0x23, 0x00, 0x16, 0x00,
            0x01, 0x05, 0x00, 0x04, 'w', 'p', 's', 's',
            0x02, 0x04, 0x00, 0x02, 0x00, 0x00, 0x00,
            0x10, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00,
        };
        check(qlen == 29u && std::memcmp(qmiBuf, expectSsctl, 29u) == 0,
              "QMI SSCTL BEFORE_SHUTDOWN('wpss') exact 29 B wire vector");
        check(encodeQmiSsctlSubsysEventReq(0u, "wpss", kSsctlAfterShutdown, kSsctlDrivenForced, qmiBuf, sizeof(qmiBuf)) == 0u,
              "txnId=0 rejected");
        check(encodeQmiSsctlSubsysEventReq(1u, "wpss", 99u, kSsctlDrivenForced, qmiBuf, sizeof(qmiBuf)) == 0u,
              "invalid event rejected");
        check(encodeQmiSsctlSubsysEventReq(1u, "wpss", kSsctlAfterPowerup, kSsctlDrivenForced, qmiBuf, 28u) == 0u,
              "small buffer rejected");

        const uint8_t ssctlRespOk[14] = {
            0x02, 0x12, 0x00, 0x23, 0x00, 0x07, 0x00,
            0x02, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00
        };
        const uint8_t ssctlRespErr[14] = {
            0x02, 0x13, 0x00, 0x23, 0x00, 0x07, 0x00,
            0x02, 0x04, 0x00, 0x01, 0x00, 0x30, 0x00
        };
        uint16_t rTxn = 0u, rRes = 99u, rErr = 99u;
        check(decodeQmiRespResult(ssctlRespOk, sizeof(ssctlRespOk), kQmiSsctlSubsysEventReq, &rTxn, &rRes, &rErr) &&
              rTxn == 0x0012u && rRes == 0u && rErr == 0u,
              "QMI SSCTL RESP OK decoded");
        check(decodeQmiRespResult(ssctlRespErr, sizeof(ssctlRespErr), kQmiSsctlSubsysEventReq, &rTxn, &rRes, &rErr) &&
              rTxn == 0x0013u && rRes == 1u && rErr == 0x30u,
              "QMI SSCTL RESP error code decoded");
        check(!decodeQmiRespResult(ssctlRespOk, sizeof(ssctlRespOk), 0x0021u, &rTxn, &rRes, &rErr),
              "QMI RESP wrong msgId rejected");
    }

    // ---- 7. Sound guard ----
    {
        using namespace opd2515_rproc;
        // A DSP that plays a block every 10 ms and gives it back, seen every 10 ms.
        struct Dsp {
            SoundGuard g;
            SoundSample s = {1000u, 0u, 4u, 0u, 0u, true, true};
            uint32_t stopped = 0u, asked = 0u, rebuilt = 0u, back = 0u;
            uint64_t stoppedAt = 0u, rebuiltAt = 0u;
            bool answers = true, tellNews = false;
            void run(uint32_t ms, bool alive) {
                for (uint32_t t = 0; t < ms; t += 10u) {
                    s.nowMs += 10u;
                    if (alive && s.running && s.out) { s.done++; s.dspRead = (s.dspRead + 72u) % 16384u; s.dspSent++; }
                    const SoundEvent e = g.step(s);
                    if (e == SoundEvent::Stopped) { stopped++; stoppedAt = s.nowMs; }
                    if (e == SoundEvent::AskAgain) asked++;
                    if (e == SoundEvent::Rebuild) { rebuilt++; rebuiltAt = s.nowMs; }
                    if (e == SoundEvent::Back) back++;
                    if (e == SoundEvent::Stopped || e == SoundEvent::AskAgain) tellNews = g.answered(answers);
                }
            }
        };
        {   // Ten minutes of sound, a pause with nothing out, a rest: nothing to report.
            Dsp d;
            d.run(600000u, true);
            d.s.out = 0u; d.run(60000u, false);
            d.s.out = 4u; d.s.running = false; d.run(60000u, false);
            d.s.running = true; d.run(1500u, false);   // the DSP takes 1.5 s: late, not dead
            d.run(1000u, true);
            check(d.stopped == 0u && d.g.stops == 0u && d.g.state == SoundState::Ok, "sound guard: quiet in normal use");
        }
        {   // Issue #103: sent=99547 done=99543, four blocks out, the DSP answers nothing.
            Dsp d;
            d.answers = false;
            d.s.done = 99543u - 100u;
            d.run(1000u, true);
            check(d.s.done == 99543u, "sound guard: test counts as in the issue");
            const uint64_t last = d.s.nowMs;
            d.run(29000u, false);
            check(d.stopped == 1u && d.stoppedAt - last >= 2000u && d.stoppedAt - last <= 2020u, "sound guard: noticed after 2 s, once");
            check(d.g.state == SoundState::DspDead && d.g.dspStops == 1u && d.tellNews, "sound guard: DSP dead, told");
            check(!d.g.dspReads && !d.g.dspSends, "sound guard: the DSP neither reads nor sends");
            check(d.rebuilt == 0u, "sound guard: no rebuild with a dead DSP");
            d.run(60000u, false);
            check(d.asked >= 2u && d.asked <= 3u && d.stopped == 1u && !d.tellNews && d.g.dspStops == 1u,
                  "sound guard: asked again every 30 s, without a new line");
            d.run(100u, true);
            check(d.back == 1u && d.g.state == SoundState::Ok, "sound guard: a DSP that comes back is noticed");
        }
        {   // Only the sound path is dead, the DSP serves the sensors on.
            Dsp d;
            d.run(1000u, true);
            for (uint32_t i = 0; i < 300u; ++i) { d.s.dspSent++; d.s.dspRead += 24u; d.run(10u, false); }
            check(d.stopped == 1u && d.rebuilt == 1u && d.g.dspReads && d.g.dspSends, "sound guard: living DSP, one rebuild");
            d.run(20000u, false);
            check(d.rebuilt == 1u, "sound guard: a rebuild that does not help is not repeated");
            d.run(50000u, true);
            d.run(3000u, false);
            check(d.back == 1u && d.stopped == 2u && d.rebuilt == 1u, "sound guard: stops again within a minute: told, not rebuilt");
            d.run(61000u, true);
            d.run(3000u, false);
            check(d.stopped == 3u && d.rebuilt == 2u, "sound guard: a minute of sound allows the next rebuild");
        }
        {   // Somebody records (or it is not allowed): the rebuild waits for the end.
            Dsp d;
            d.s.mayRebuild = false;
            d.run(1000u, true);
            d.run(10000u, false);
            check(d.stopped == 1u && d.rebuilt == 0u, "sound guard: no rebuild under a recording");
            d.s.mayRebuild = true;
            const uint64_t from = d.s.nowMs;
            d.run(100u, false);
            check(d.rebuilt == 1u && d.rebuiltAt - from == 10u, "sound guard: rebuilt when the recording ends");
        }
        {   // Nobody looked for eight hours (system sleep): that is not two seconds of silence.
            Dsp d;
            d.run(1000u, true);
            d.s.nowMs += 8ull * 3600u * 1000u;
            d.run(1000u, false);
            check(d.stopped == 0u, "sound guard: a gap in looking does not count");
            d.run(1100u, false);
            check(d.stopped == 1u, "sound guard: but the silence after it does");
        }
        {   // The DSP died while the sound rested: the next start fails, with no block out.
            SoundGuard g;
            check(g.startFailed() == SoundEvent::Stopped && g.answered(false) && g.state == SoundState::DspDead && g.stops == 1u,
                  "sound guard: failed start, dead DSP");
            check(g.startFailed() == SoundEvent::None, "sound guard: the next failed starts are no news");
            g.heard();
            check(g.state == SoundState::PathDead, "sound guard: an answer to anything means the DSP lives");
            check(g.startFailed() == SoundEvent::AskAgain && !g.answered(true), "sound guard: still only the path, no new line");
            check(g.startFailed() == SoundEvent::AskAgain && g.answered(false) && g.dspStops == 2u, "sound guard: now the DSP too, told");
        }
        // The memory goes only when every request was answered.
        check(maySoundMemoryGo(0u, true, true) && maySoundMemoryGo(0u, true, false) && maySoundMemoryGo(0u, false, false),
              "sound memory: all confirmed, or never mapped");
        check(!maySoundMemoryGo(1u, true, true) && !maySoundMemoryGo(1u, true, false) && !maySoundMemoryGo(0u, false, true),
              "sound memory: stays after a lost answer or without a link");
    }

    return fails;
}

} // namespace opd_glink_rproc_test
