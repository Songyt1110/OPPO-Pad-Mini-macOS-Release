// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, NativeKeyStoreEvents contributors. All rights reserved.
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// What the software key store calls share: the DER of libaks, HMAC-SHA256 and PBKDF2-HMAC-SHA512. No kernel headers, so that
// tests/keystore_token_host_test.cpp and tests/keystore_refkey_host_test.cpp compile the same code.
// Adapted from drivers/common/platform/KeyStoreStandIn.cpp of the OnePlus Pad 2 Pro port (yzddmr6/onepluspad-2pro-macos), with the
// working buffers moved off the stack: a driver function has 512 bytes here.
#pragma once

#include <stddef.h>
#include <stdint.h>

// A function of its own stack frame: a driver function has 512 bytes.
#define OPD_AKS_CALL __attribute__((noinline))

namespace opd2515_aks {

// Answers, as IOReturn numbers. libaks and opendirectoryd tell them apart.
constexpr int32_t kOk = 0;
constexpr int32_t kFailed = static_cast<int32_t>(0xe00002bc);
constexpr int32_t kNoMemory = static_cast<int32_t>(0xe00002bd);
constexpr int32_t kNotEntitled = static_cast<int32_t>(0xe00002c1);
constexpr int32_t kBadArgument = static_cast<int32_t>(0xe00002c2);
constexpr int32_t kUnsupported = static_cast<int32_t>(0xe00002c7);     // what the driver says to every call it does not know
constexpr int32_t kWrongPassword = static_cast<int32_t>(0xe00002ce);   // opendirectoryd: invalid credentials
constexpr int32_t kNoSpace = static_cast<int32_t>(0xe00002db);
constexpr int32_t kNotPermitted = static_cast<int32_t>(0xe00002e2);
constexpr int32_t kNoSuchMode = static_cast<int32_t>(0xe00002e6);      // what a Secure Enclave refuses with (_err_sks_to_aks)

struct Slice {
    const uint8_t *data;
    size_t len;
};

static inline void wipe(void *buf, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(buf);
    for (size_t i = 0; i < n; ++i) p[i] = 0;
}

// Constant time in the contents.
static inline bool sameBytes(const uint8_t *a, const uint8_t *b, size_t n) {
    uint8_t diff = 0;
    for (size_t i = 0; i < n; ++i) diff = static_cast<uint8_t>(diff | (a[i] ^ b[i]));
    return diff == 0;
}

static inline void putLe32(uint8_t *out, uint32_t v) {
    for (unsigned i = 0; i < 4; ++i) out[i] = static_cast<uint8_t>(v >> (8 * i));
}

static inline void putLe64(uint8_t *out, uint64_t v) {
    for (unsigned i = 0; i < 8; ++i) out[i] = static_cast<uint8_t>(v >> (8 * i));
}

static inline uint32_t getLe32(const uint8_t *in) {
    return static_cast<uint32_t>(in[0]) | static_cast<uint32_t>(in[1]) << 8 | static_cast<uint32_t>(in[2]) << 16 |
           static_cast<uint32_t>(in[3]) << 24;
}

static inline size_t textLength(const char *s) {
    size_t n = 0;
    while (s[n]) ++n;
    return n;
}

// ---- reading DER -----------------------------------------------------------------------------------------------------------------

// One tag and its length at p[at], in the shortest form only, up to two length bytes. `at` moves to the contents, which are known to
// fit before `end`.
static inline bool derHeader(const uint8_t *p, size_t end, size_t &at, uint8_t &tag, size_t &len) {
    if (at > end || end - at < 2) return false;
    tag = p[at++];
    const uint8_t first = p[at++];
    if (first < 0x80) {
        len = first;
    } else if (first == 0x81 && end - at >= 1) {
        len = p[at++];
        if (len < 0x80) return false;
    } else if (first == 0x82 && end - at >= 2) {
        len = static_cast<size_t>(p[at]) << 8 | p[at + 1];
        at += 2;
        if (len < 0x100) return false;
    } else {
        return false;
    }
    return len <= end - at;
}

// SEQUENCE { OCTET STRING * count }, nothing before, between or after.
static inline bool derOctets(Slice der, Slice *items, size_t count) {
    size_t at = 0, len = 0;
    uint8_t tag = 0;
    if (!der.data || !derHeader(der.data, der.len, at, tag, len) || tag != 0x30 || at + len != der.len) return false;
    for (size_t i = 0; i < count; ++i) {
        if (!derHeader(der.data, der.len, at, tag, len) || tag != 0x04) return false;
        items[i] = Slice{der.data + at, len};
        at += len;
    }
    return at == der.len;
}

static inline bool derTextIs(Slice text, const char *name) {
    const size_t n = textLength(name);
    if (text.len != n) return false;
    for (size_t i = 0; i < n; ++i)
        if (text.data[i] != static_cast<uint8_t>(name[i])) return false;
    return true;
}

static inline bool derInteger(Slice body, int64_t &out) {
    if (!body.len || body.len > 8) return false;
    const uint8_t *p = body.data;
    if (body.len > 1 && ((p[0] == 0x00 && !(p[1] & 0x80)) || (p[0] == 0xff && (p[1] & 0x80)))) return false;
    uint64_t v = (p[0] & 0x80) ? ~0ull : 0ull;
    for (size_t i = 0; i < body.len; ++i) v = v << 8 | p[i];
    out = static_cast<int64_t>(v);
    return true;
}

// One entry of a libaks dictionary, SET { SEQUENCE { UTF8String key, value } ... }.
struct DerEntry {
    Slice key;
    uint8_t tag;   // of the value
    Slice body;    // contents of the value
    Slice whole;   // the value with its header
};

// Walks a dictionary: begin() checks the outer SET, next() gives one entry after the other. Any malformed byte sets `bad`.
struct DerDict {
    const uint8_t *p = nullptr;
    size_t at = 0, end = 0;
    bool bad = false;

    bool begin(Slice der) {
        size_t len = 0;
        uint8_t tag = 0;
        at = 0;
        p = der.data;
        end = der.len;
        bad = !p || !derHeader(p, end, at, tag, len) || tag != 0x31 || at + len != end;
        return !bad;
    }

    bool next(DerEntry &e) {
        if (bad || at >= end) return false;
        bad = true;
        size_t len = 0;
        uint8_t tag = 0;
        if (!derHeader(p, end, at, tag, len) || tag != 0x30) return false;
        const size_t stop = at + len;
        if (!derHeader(p, stop, at, tag, len) || tag != 0x0c || !len) return false;
        e.key = Slice{p + at, len};
        at += len;
        const size_t start = at;
        if (!derHeader(p, stop, at, e.tag, len) || at + len != stop) return false;
        e.body = Slice{p + at, len};
        e.whole = Slice{p + start, stop - start};
        at = stop;
        bad = false;
        return true;
    }
};

// False when the dictionary is malformed or has the key twice. `e` is only set when found.
static inline bool derLookup(Slice der, const char *key, bool &found, DerEntry &e) {
    DerDict d;
    DerEntry one{};
    found = false;
    if (!d.begin(der)) return false;
    while (d.next(one)) {
        if (!derTextIs(one.key, key)) continue;
        if (found) return false;
        found = true;
        e = one;
    }
    return !d.bad;
}

// ---- writing DER -----------------------------------------------------------------------------------------------------------------

struct DerWriter {
    uint8_t *p;
    size_t cap;
    size_t n = 0;
    bool ok = true;

    void put(uint8_t b) {
        if (n < cap) p[n++] = b;
        else ok = false;
    }
    void put(Slice s) {
        for (size_t i = 0; i < s.len; ++i) put(s.data[i]);
    }
    void len(size_t l) {
        if (l >= 0x10000) { ok = false; return; }
        if (l >= 0x100) { put(static_cast<uint8_t>(0x82)); put(static_cast<uint8_t>(l >> 8)); }
        else if (l >= 0x80) put(static_cast<uint8_t>(0x81));
        put(static_cast<uint8_t>(l));
    }
    static size_t lenWidth(size_t l) { return l < 0x80 ? 1 : l < 0x100 ? 2 : 3; }
};

// Contents of the shortest INTEGER, two's complement, big endian.
static inline size_t derIntegerBytes(int64_t v, uint8_t out[8 + 1]) {
    const uint64_t u = static_cast<uint64_t>(v);
    unsigned skip = 0;
    const uint8_t fill = v < 0 ? 0xff : 0x00;
    while (skip < 7 && static_cast<uint8_t>(u >> (56 - 8 * skip)) == fill &&
           ((u >> (48 - 8 * skip) & 0x80) != 0) == (v < 0)) ++skip;
    size_t n = 0;
    for (unsigned i = skip; i < 8; ++i) out[n++] = static_cast<uint8_t>(u >> (56 - 8 * i));
    return n;
}

struct DerField {
    enum Kind : uint8_t { kInteger, kOctets, kRaw };   // kRaw: `bytes` is a finished value with its header
    const char *key;
    Kind kind;
    int64_t number;
    Slice bytes;
};

static inline size_t derFieldBody(const DerField &f) {
    uint8_t c[9];
    const size_t kl = textLength(f.key);
    const size_t vl = f.kind == DerField::kInteger ? derIntegerBytes(f.number, c) : f.bytes.len;
    return 1 + DerWriter::lenWidth(kl) + kl + (f.kind == DerField::kRaw ? vl : 1 + DerWriter::lenWidth(vl) + vl);
}

// True when a comes before b in DER's order of a SET. The keys differ, so the bytes up to the end of the key decide.
OPD_AKS_CALL static inline bool derFieldBefore(const DerField &a, const DerField &b) {
    uint8_t x[24], y[24];
    DerWriter w[2] = {{x, sizeof(x)}, {y, sizeof(y)}};
    const DerField *f[2] = {&a, &b};
    for (unsigned i = 0; i < 2; ++i) {
        const size_t kl = textLength(f[i]->key);
        w[i].put(static_cast<uint8_t>(0x30));
        w[i].len(derFieldBody(*f[i]));
        w[i].put(static_cast<uint8_t>(0x0c));
        w[i].len(kl);
        w[i].put(Slice{reinterpret_cast<const uint8_t *>(f[i]->key), kl});
    }
    for (size_t i = 0; i < w[0].n && i < w[1].n; ++i)
        if (x[i] != y[i]) return x[i] < y[i];
    return w[0].n < w[1].n;
}

// A libaks dictionary; `sorted` puts the entries in DER's order, otherwise they stay as listed. 0 when it does not fit.
OPD_AKS_CALL static inline size_t derDictionary(const DerField *fields, size_t count, bool sorted, uint8_t *out, size_t cap) {
    uint8_t order[16];
    if (count > sizeof(order)) return 0;
    size_t total = 0;
    for (size_t i = 0; i < count; ++i) {
        const size_t body = derFieldBody(fields[i]);
        total += 1 + DerWriter::lenWidth(body) + body;
        size_t j = i;
        while (sorted && j > 0 && derFieldBefore(fields[i], fields[order[j - 1]])) { order[j] = order[j - 1]; --j; }
        order[j] = static_cast<uint8_t>(i);
    }
    DerWriter w{out, cap};
    w.put(static_cast<uint8_t>(0x31));
    w.len(total);
    for (size_t i = 0; i < count; ++i) {
        const DerField &f = fields[order[i]];
        uint8_t c[9];
        const size_t kl = textLength(f.key);
        w.put(static_cast<uint8_t>(0x30));
        w.len(derFieldBody(f));
        w.put(static_cast<uint8_t>(0x0c));
        w.len(kl);
        w.put(Slice{reinterpret_cast<const uint8_t *>(f.key), kl});
        if (f.kind == DerField::kRaw) { w.put(f.bytes); continue; }
        const Slice value = f.kind == DerField::kInteger ? Slice{c, derIntegerBytes(f.number, c)} : f.bytes;
        w.put(static_cast<uint8_t>(f.kind == DerField::kInteger ? 0x02 : 0x04));
        w.len(value.len);
        w.put(value);
    }
    return w.ok ? w.n : 0;
}

static inline size_t derOctetString(Slice bytes, uint8_t *out, size_t cap) {
    DerWriter w{out, cap};
    w.put(static_cast<uint8_t>(0x04));
    w.len(bytes.len);
    w.put(bytes);
    return w.ok ? w.n : 0;
}

// ---- hashes ----------------------------------------------------------------------------------------------------------------------
// H gives Sha256 and Sha512, plain structs with init(), update(const void *, size_t) and final(uint8_t *): libkern's in the driver,
// the test's own on a host.

constexpr size_t kHashBytes = 32;

template <class H>
struct HmacWork {
    typename H::Sha256 ctx;
    uint8_t pad[64];
    uint8_t digest[kHashBytes];
};

// HMAC-SHA256 (RFC 2104) over the parts one after the other. A key here always has 32 bytes.
template <class H>
OPD_AKS_CALL static void hmac256(HmacWork<H> &w, const uint8_t key[kHashBytes], const Slice *parts, size_t count, uint8_t out[kHashBytes]) {
    for (size_t i = 0; i < sizeof(w.pad); ++i) w.pad[i] = static_cast<uint8_t>((i < kHashBytes ? key[i] : 0) ^ 0x36);
    w.ctx.init();
    w.ctx.update(w.pad, sizeof(w.pad));
    for (size_t i = 0; i < count; ++i)
        if (parts[i].len) w.ctx.update(parts[i].data, parts[i].len);
    w.ctx.final(w.digest);
    for (size_t i = 0; i < sizeof(w.pad); ++i) w.pad[i] = static_cast<uint8_t>(w.pad[i] ^ 0x36 ^ 0x5c);
    w.ctx.init();
    w.ctx.update(w.pad, sizeof(w.pad));
    w.ctx.update(w.digest, sizeof(w.digest));
    w.ctx.final(out);
    wipe(&w, sizeof(w));
}

template <class H>
struct PbkdfWork {
    typename H::Sha512 inner, outer, ctx;
    uint8_t key[128];
    uint8_t u[64], t[64];
};

// PBKDF2-HMAC-SHA512 (RFC 8018 5.2), first block only: every use here takes 32 bytes.
template <class H>
OPD_AKS_CALL static void pbkdf2(PbkdfWork<H> &w, Slice password, Slice salt, uint32_t rounds, uint8_t out[kHashBytes]) {
    wipe(&w, sizeof(w));
    if (password.len > sizeof(w.key)) {
        w.ctx.init();
        w.ctx.update(password.data, password.len);
        w.ctx.final(w.key);
    } else {
        for (size_t i = 0; i < password.len; ++i) w.key[i] = password.data[i];
    }
    for (size_t i = 0; i < sizeof(w.key); ++i) w.key[i] ^= 0x36;
    w.inner.init();
    w.inner.update(w.key, sizeof(w.key));
    for (size_t i = 0; i < sizeof(w.key); ++i) w.key[i] ^= 0x36 ^ 0x5c;
    w.outer.init();
    w.outer.update(w.key, sizeof(w.key));
    const uint8_t block[4] = {0, 0, 0, 1};
    for (uint32_t r = 0; r < rounds; ++r) {
        w.ctx = w.inner;
        if (r == 0) {
            if (salt.len) w.ctx.update(salt.data, salt.len);
            w.ctx.update(block, sizeof(block));
        } else {
            w.ctx.update(w.u, sizeof(w.u));
        }
        w.ctx.final(w.u);
        w.ctx = w.outer;
        w.ctx.update(w.u, sizeof(w.u));
        w.ctx.final(w.u);
        for (size_t i = 0; i < sizeof(w.t); ++i) w.t[i] ^= w.u[i];
    }
    for (size_t i = 0; i < kHashBytes; ++i) out[i] = w.t[i];
    wipe(&w, sizeof(w));
}

} // namespace opd2515_aks
