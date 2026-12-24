// SPDX-License-Identifier: BSD-2-Clause-Patent
// Zero-XNU-dependency shared helpers for OPD2515 Wi-Fi / RPMh diagnostics & concurrency.
// Included directly by kernel drivers (Opd2515Rproc, Opd2515Stage6, Opd2515Wifi, Opd2515WifiNet)
// and Gate C Mac host unit tests (tests/wifi_host_test.cpp).
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---- 1. Multi-client RPMh VRM max-aggregator (prevents BT/Wi-Fi shared rail downgrade) ----
#define OPD_VRM_AGG_MAX_RAILS   16u
#define OPD_VRM_AGG_MAX_CLIENTS 6u

typedef struct {
    uint32_t mv;
    uint32_t mode;
    uint8_t  enable;
} OpdVrmClientVote;

typedef struct {
    uint32_t         base;
    uint8_t          committed;
    uint8_t          lastEnable;
    uint32_t         lastMv;
    uint32_t         lastMode;
    OpdVrmClientVote clients[OPD_VRM_AGG_MAX_CLIENTS];
} OpdVrmRailSlot;

typedef struct {
    OpdVrmRailSlot rails[OPD_VRM_AGG_MAX_RAILS];
    uint32_t       count;
} OpdVrmAggregator;

static inline OpdVrmRailSlot *opd_vrm_agg_find_or_add(OpdVrmAggregator *agg, uint32_t base) {
    if (!agg || base == 0u) return NULL;
    for (uint32_t i = 0u; i < agg->count; ++i) {
        if (agg->rails[i].base == base) return &agg->rails[i];
    }
    if (agg->count >= OPD_VRM_AGG_MAX_RAILS) return NULL;
    OpdVrmRailSlot *slot = &agg->rails[agg->count++];
    memset(slot, 0, sizeof(*slot));
    slot->base = base;
    return slot;
}

static inline void opd_vrm_agg_compute(const OpdVrmRailSlot *slot,
                                       uint32_t *outMv, uint32_t *outMode, uint8_t *outEn) {
    uint32_t maxMv = 0u, maxMode = 0u;
    uint8_t anyEn = 0u;
    if (slot) {
        for (uint32_t c = 0u; c < OPD_VRM_AGG_MAX_CLIENTS; ++c) {
            if (!slot->clients[c].enable) continue;
            anyEn = 1u;
            if (slot->clients[c].mv > maxMv) maxMv = slot->clients[c].mv;
            if (slot->clients[c].mode > maxMode) maxMode = slot->clients[c].mode;
        }
    }
    if (outMv) *outMv = maxMv;
    if (outMode) *outMode = maxMode;
    if (outEn) *outEn = anyEn;
}

// Applies a client's vote and computes effective aggregated (mv, mode, enable).
// Returns true if the effective HW vote changed (or was never committed yet).
static inline bool opd_vrm_agg_stage(OpdVrmRailSlot *slot, uint32_t clientId,
                                     uint32_t mv, uint32_t mode, int enable,
                                     OpdVrmClientVote *outPrev,
                                     uint32_t *outEffMv, uint32_t *outEffMode, uint8_t *outEffEn) {
    if (!slot) return false;
    if (clientId >= OPD_VRM_AGG_MAX_CLIENTS) clientId = OPD_VRM_AGG_MAX_CLIENTS - 1u;
    if (outPrev) *outPrev = slot->clients[clientId];
    slot->clients[clientId].mv = mv;
    slot->clients[clientId].mode = mode;
    slot->clients[clientId].enable = enable ? 1u : 0u;

    uint32_t effMv = 0u, effMode = 0u;
    uint8_t effEn = 0u;
    opd_vrm_agg_compute(slot, &effMv, &effMode, &effEn);
    if (outEffMv) *outEffMv = effMv;
    if (outEffMode) *outEffMode = effMode;
    if (outEffEn) *outEffEn = effEn;

    if (!slot->committed) return true;
    return (effEn != slot->lastEnable) || (effMv != slot->lastMv) || (effMode != slot->lastMode);
}

static inline void opd_vrm_agg_commit(OpdVrmRailSlot *slot, uint32_t effMv, uint32_t effMode, uint8_t effEn) {
    if (!slot) return;
    slot->committed = 1u;
    slot->lastMv = effMv;
    slot->lastMode = effMode;
    slot->lastEnable = effEn;
}

static inline void opd_vrm_agg_rollback(OpdVrmRailSlot *slot, uint32_t clientId, const OpdVrmClientVote *prev) {
    if (!slot || !prev) return;
    if (clientId >= OPD_VRM_AGG_MAX_CLIENTS) clientId = OPD_VRM_AGG_MAX_CLIENTS - 1u;
    slot->clients[clientId] = *prev;
}

// ---- 2. Boot health bitmask (exported via sysctl kern.opd2515.wifi_diag) ----
enum OpdWifiHealthBit {
    OPD_WHEALTH_FW_INIT_DONE = (1u << 0),
    OPD_WHEALTH_CAL_OK       = (1u << 1),
    OPD_WHEALTH_REGDB_OK     = (1u << 2),
    OPD_WHEALTH_MAC_QMI_OK   = (1u << 3),
    OPD_WHEALTH_QMP_OK       = (1u << 4),
    OPD_WHEALTH_SOC_WAKE_OK  = (1u << 5),
    OPD_WHEALTH_HTC_OK       = (1u << 6),
    OPD_WHEALTH_HTT_OK       = (1u << 7),
    OPD_WHEALTH_WMI_OK       = (1u << 8),
    OPD_WHEALTH_MAC_MATCH    = (1u << 9),
    OPD_WHEALTH_DP_OK        = (1u << 10),
    OPD_WHEALTH_MGMT_SRNG_OK = (1u << 11),
    OPD_WHEALTH_CHANLIST_OK  = (1u << 12),
    OPD_WHEALTH_VDEV_OK      = (1u << 13),
    OPD_WHEALTH_ATTACHED     = (1u << 14),
    OPD_WHEALTH_AWDL_OK      = (1u << 15),
};

// ---- 3. Join failure stage & black-box ring buffer ----
enum OpdWifiJoinStage {
    OPD_JSTG_NONE        = 0,
    OPD_JSTG_OK          = 1,
    OPD_JSTG_INIT        = 2,
    OPD_JSTG_NOT_FOUND   = 3,
    OPD_JSTG_NO_PASS     = 4,
    OPD_JSTG_PMK         = 5,
    OPD_JSTG_PEER_CREATE = 6,
    OPD_JSTG_VDEV_START  = 7,
    OPD_JSTG_SAE         = 8,
    OPD_JSTG_AUTH        = 9,
    OPD_JSTG_ASSOC       = 10,
    OPD_JSTG_PEER_ASSOC  = 11,
    OPD_JSTG_VDEV_UP     = 12,
    OPD_JSTG_EAPOL_TO    = 13,
    OPD_JSTG_MIC_FAIL    = 14,
    OPD_JSTG_KEY_INSTALL = 15,
    OPD_JSTG_KICKOUT     = 16,
    OPD_JSTG_DEAUTH      = 17,
};

#define OPD_WIFI_DIAG_HIST_CAP 8u

typedef struct {
    uint32_t seq;
    uint16_t freqMhz;
    uint16_t status;
    uint8_t  stage;
    uint8_t  akm;
    uint8_t  eapolRx;
    uint8_t  eapolTx;
    uint8_t  ssidLen;
    char     ssid[17];
} OpdWifiJoinEvent;

typedef struct {
    OpdWifiJoinEvent entries[OPD_WIFI_DIAG_HIST_CAP];
    uint32_t         nextSeq;
} OpdWifiDiagRing;

static inline const char *opd_wifi_diag_stage_name(uint8_t stage) {
    switch (stage) {
    case OPD_JSTG_NONE:        return "NONE";
    case OPD_JSTG_OK:          return "OK";
    case OPD_JSTG_INIT:        return "INIT";
    case OPD_JSTG_NOT_FOUND:   return "NO_AP";
    case OPD_JSTG_NO_PASS:     return "NO_PASS";
    case OPD_JSTG_PMK:         return "PMK";
    case OPD_JSTG_PEER_CREATE: return "PEER_CR";
    case OPD_JSTG_VDEV_START:  return "VDEV_ST";
    case OPD_JSTG_SAE:         return "SAE";
    case OPD_JSTG_AUTH:        return "AUTH";
    case OPD_JSTG_ASSOC:       return "ASSOC";
    case OPD_JSTG_PEER_ASSOC:  return "PEER_AS";
    case OPD_JSTG_VDEV_UP:     return "VDEV_UP";
    case OPD_JSTG_EAPOL_TO:    return "EAPOL_TO";
    case OPD_JSTG_MIC_FAIL:    return "MIC_FAIL";
    case OPD_JSTG_KEY_INSTALL: return "KEY_INST";
    case OPD_JSTG_KICKOUT:     return "KICKOUT";
    case OPD_JSTG_DEAUTH:      return "DEAUTH";
    default:                   return "UNK";
    }
}

static inline void opd_wifi_diag_push(OpdWifiDiagRing *ring, uint8_t stage, uint16_t status,
                                      uint16_t freqMhz, uint8_t akm, uint8_t eapolRx, uint8_t eapolTx,
                                      const uint8_t *ssid, uint8_t ssidLen) {
    if (!ring) return;
    uint32_t seq = ++ring->nextSeq;
    if (seq == 0u) seq = ++ring->nextSeq;
    OpdWifiJoinEvent *ev = &ring->entries[(seq - 1u) % OPD_WIFI_DIAG_HIST_CAP];
    memset(ev, 0, sizeof(*ev));
    ev->seq = seq;
    ev->stage = stage;
    ev->status = status;
    ev->freqMhz = freqMhz;
    ev->akm = akm;
    ev->eapolRx = eapolRx;
    ev->eapolTx = eapolTx;
    uint8_t n = ssidLen < 16u ? ssidLen : 16u;
    if (ssid && n > 0u) {
        for (uint8_t i = 0u; i < n; ++i) {
            uint8_t c = ssid[i];
            ev->ssid[i] = (c >= 32u && c < 127u && c != '\'' && c != '"' && c != '\\')
                              ? (char)c : '?';
        }
        ev->ssid[n] = '\0';
        ev->ssidLen = n;
    }
}

// ---- 4. Scan-guard timeout & join generation helpers ----
static inline bool opd_scan_guard_expired(uint32_t scanning, uint64_t startMs, uint64_t nowMs, uint64_t maxMs) {
    if (!scanning) return false;
    if (nowMs < startMs) return false;
    return (nowMs - startMs) >= maxMs;
}

typedef struct {
    uint32_t activeGen;
    bool     pending;
} OpdJoinGenTracker;

static inline uint32_t opd_join_gen_begin(OpdJoinGenTracker *t) {
    if (!t) return 0u;
    if (++t->activeGen == 0u) t->activeGen = 1u;
    t->pending = true;
    return t->activeGen;
}

static inline bool opd_join_gen_cancel(OpdJoinGenTracker *t) {
    if (!t) return false;
    bool was = t->pending;
    if (++t->activeGen == 0u) t->activeGen = 1u;
    t->pending = false;
    return was;
}

// Returns true iff this completion matches the currently pending join generation.
static inline bool opd_join_gen_complete(OpdJoinGenTracker *t, uint32_t gen) {
    if (!t || !t->pending || gen == 0u || gen != t->activeGen) return false;
    t->pending = false;
    return true;
}

// SMEM 626 is a single C string. Other remoteprocs may use multi-string items.
static inline size_t opd_crash_text(char *dst, size_t cap, const uint8_t *src, size_t len, bool single) {
    if (!dst || !cap) return 0;
    size_t n = 0, last = 0;
    for (size_t i = 0; src && i < len && n < cap - 1; ++i) {
        const uint8_t b = src[i];
        if (!b && single) break;
        if (b >= 32 && b < 127) {
            dst[n++] = (char)b;
            last = n;
        } else if (n && dst[n - 1] != ' ') {
            dst[n++] = ' ';
        }
    }
    dst[last] = 0;
    return last;
}

// Numeric metadata only. One slot per milestone: a burst of e.g. foreign-channel
// or GET_POWER events cannot evict the last successful scan or the first GET.
enum OpdFaultEvent {
    WF_REQUEST, WF_CACHE_HIT, WF_COALESCED, WF_JOIN_GUARD, WF_FRESH_LINK_GUARD,
    WF_COVERAGE_HIT, WF_AWDL_DATA_GUARD, WF_WMI_SUBMIT, WF_WMI_STARTED,
    WF_FOREIGN_CHANNEL, WF_HOME_CHANNEL, WF_COMPLETED, WF_ABORTED, WF_START_FAILED,
    WF_TIMEOUT, WF_ADDBA, WF_REO, WF_WMI_REO, WF_MGMT, WF_ADDBA_DONE,
    WF_SLAVE, WF_WLAN, WF_FAULT, WF_FATAL, WF_RESET, WF_LINK_LOST, WF_RESTART, WF_QMI, WF_QMI_DONE,
    WF_QMI_FAILED, WF_WMI_READY, WF_DP_READY, WF_GET_POWER, WF_GET_OFF,
    WF_SET_POWER, WF_DISCONNECT, WF_AVAILABLE_OPEN, WF_AVAILABLE_READY,
    WF_POWER_CHANGED, WF_ASSOC_REQUEST, WF_ASSOC_DONE, WF_RESULT, WF_COUNT
};

static inline OpdFaultEvent opd_scan_milestone(uint32_t type, uint32_t reason) {
    switch (type) {
    case 1: return WF_WMI_STARTED;
    case 2: return reason == 0 ? WF_COMPLETED : WF_ABORTED;
    case 4: return WF_HOME_CHANNEL;
    case 8: return WF_FOREIGN_CHANNEL;
    case 0x10: return WF_START_FAILED;
    default: return WF_COUNT;
    }
}

// a..d: scan milestones = request, scan ID, vdev, flags/frequency/reason;
// ADDBA = TID, window, submission bits (REO/WMI/response), descriptor;
// MGMT = descriptor, completion status; REO = cmd, execution status;
// QMI = message, transaction, result, error; GET = returned, raw, visible, errno.
struct OpdFaultMark {
    uint64_t ms, awdlDataMs;
    uint32_t order, a, b, c, d;
    uint32_t staMhz, awdlMhz, awdlUp, ps;
};

enum OpdRingKind : uint32_t { WF_NONE, WF_CE_TX, WF_CE_RX, WF_REO_RING, WF_WBM, WF_TCL, WF_MGMT_RX };

struct OpdRingSample {
    uint32_t kind, index, source, failure, dma, reg, sw, words, stride;
};

struct OpdWifiFault {
    uint64_t ms, ringMs, rxMs, txMs;
    uint32_t epoch, rings;
    OpdRingSample ring;
    OpdFaultMark marks[WF_COUNT];
};

struct OpdWifiRecorder {
    OpdWifiFault live, saved;
    uint32_t order;
    bool active;

    void freeze(uint64_t now) {
        if (active) return;
        live.ms = now;
        live.epoch = saved.epoch + 1u;
        saved = live;
        memset(&saved.marks[WF_FAULT], 0, (WF_COUNT - WF_FAULT) * sizeof(OpdFaultMark));
        memset(&live, 0, sizeof(live));
        active = true;
    }

    void invalid(uint64_t now, const OpdRingSample &sample) {
        freeze(now);
        if (!saved.rings) {
            saved.ring = sample;
            saved.ringMs = now;
        }
        if (saved.rings != UINT32_MAX) ++saved.rings;
    }

    void note(OpdFaultEvent ev, OpdFaultMark m) {
        if (ev >= WF_COUNT) return;
        m.order = ++order;
        if (ev == WF_FAULT || ev == WF_FATAL || ev == WF_RESET) freeze(m.ms);
        if (!active) {
            if (ev == WF_ADDBA) live.marks[WF_ADDBA_DONE] = {};
            if (ev == WF_MGMT && live.marks[WF_ADDBA].order && live.marks[WF_ADDBA].d == m.a)
                live.marks[WF_ADDBA_DONE] = m;
            live.marks[ev] = m;
            // Keep the first association after notification alongside the fault.
            if (saved.epoch && (ev == WF_ASSOC_REQUEST || ev == WF_ASSOC_DONE) &&
                !saved.marks[ev].order) saved.marks[ev] = m;
            return;
        }
        // The first ring may go bad before SMP2P signals 0x106 then 0x107.
        if ((ev == WF_SLAVE || ev == WF_WLAN) && !saved.marks[WF_FATAL].order &&
            !saved.marks[WF_RESTART].order) saved.marks[ev] = m;
        if (ev < WF_FAULT) return; // do not overwrite pre-fault scan/BA/SMP2P
        if (ev == WF_GET_POWER && !m.a && !saved.marks[WF_GET_OFF].order)
            saved.marks[WF_GET_OFF] = m;
        if ((ev == WF_FAULT || ev == WF_FATAL || ev == WF_GET_POWER || ev == WF_QMI_FAILED ||
             ev == WF_AVAILABLE_OPEN) && saved.marks[ev].order) return;
        saved.marks[ev] = m;
        if (ev == WF_RESULT) active = false;
    }
};

void opd_wifi_fault_init(void);
void opd_wifi_fault_note(OpdFaultEvent ev, uint32_t a = 0, uint32_t b = 0, uint32_t c = 0, uint32_t d = 0);
int opd_wifi_format_fault(char *buf, uint32_t cap);

static inline const char *opd_fault_label(const char *const *labels, size_t count, uint32_t index) {
    return index < count ? labels[index] : "unknown";
}

// snprintf can fail or report more bytes than fit. Reserve the terminator.
static inline uint32_t opd_fault_advance(uint32_t pos, uint32_t cap, int n) {
    if (!cap) return 0;
    if (pos >= cap) return cap - 1u;
    if (n <= 0) return pos;
    uint32_t room = cap - 1u - pos;
    return pos + ((uint32_t)n < room ? (uint32_t)n : room);
}

// ---- 5. Stage-6 Wi-Fi diag summary (Stage6 -> Wifi) ----
typedef struct {
    uint32_t healthBits;   // subset of OPD_WHEALTH_*
    uint32_t qmiDropCnt;
    uint32_t qmiTruncCnt;
    uint32_t qmiStaleTxnCnt;
    int32_t  qmpRc;
    uint8_t  fwInitDone;
    uint8_t  calDone;
    uint8_t  fwReadyInd;
    uint8_t  dlBound;
} OpdStage6WifiDiag;

#ifdef __cplusplus
}
#endif
