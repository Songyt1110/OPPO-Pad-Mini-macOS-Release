// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, NativeKeyStoreEvents contributors. All rights reserved.
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// Software reference keys: call 43 (aks_ref_key_*), private keys that a Secure Enclave would keep. identityservicesd, akd and ctkd make
// them through CryptoTokenKit. No kernel headers; tests/keystore_refkey_host_test.cpp compiles this file with a stand-in for the curves.
//
// Ported from drivers/common/platform/KeyStoreStandIn.cpp of the OnePlus Pad 2 Pro port (yzddmr6/onepluspad-2pro-macos), PR #416 by
// snwct: operations, key types, limits, the fields that are authenticated and the refusals; the installation's secret from their commit
// b2f808c3 by yzddmr6. Different here: this driver has no key bag for each user, so a user's keys hang on that secret, the device key and
// the uid and not on the password; and all buffers are in one heap block.
//
// The driver keeps no keys. The caller stores { "rk": { bc, kid, kt, kv, pd, pub, [rko] }, ["ed"] } and sends it with every call; pd is
// nonce 16 | (public key | private key) XOR stream | HMAC-SHA256 over all other fields. Programs keep these blobs where they like, and
// device key and uid are no secrets, so the wrapping key also needs a random value that only root can read: a blob is worth nothing
// elsewhere, and without a Secure Enclave the private key is as safe as the root account of this Mac. Attestation, which would claim a
// real enclave, stays refused, and so does a key that wants a passcode or a fingerprint at each use (their commit c017fa07 by yzddmr6):
// nothing here would ask for it.
#pragma once

#include "Opd2515KeyStoreCodec.h"

namespace opd2515_aks {

constexpr uint32_t kCallRefKey = 43;
constexpr size_t kMaxRefDer = 16384;     // in and out
constexpr size_t kMaxEdBytes = 4096;     // the caller's own data, kept as it is
constexpr size_t kMaxDigest = 128;
constexpr size_t kMaxPublic = 1568;      // Kyber-1024 / ML-KEM-1024
constexpr size_t kMaxPair = 1568 + 3168;
constexpr size_t kMaxCipher = 1568;
constexpr size_t kMaxSignature = 128;    // P-384 in DER needs 104
constexpr size_t kMaxSecret = 64;
constexpr size_t kNonceBytes = 16;
constexpr size_t kKeyIdBytes = 16;
constexpr int64_t kAnonymousAttestation = 0x40;   // in rko
constexpr uint32_t kFirstUser = 500;
constexpr size_t kInstallBytes = 32;

enum class Algorithm : uint8_t { kNone, kP256, kP384, kKyber768, kKyber1024, kMlKem768, kMlKem1024 };

struct KeySizes {
    size_t pub, priv, cipher, secret;
    bool curve;
};

// aks_key_type of CryptoTokenKit. 6 is an attestation key, 11 and 12 do not exist.
static inline Algorithm algorithmOf(int64_t keyType) {
    switch (keyType) {
    case 4: case 5: return Algorithm::kP256;
    case 7: case 8: return Algorithm::kP384;
    case 9: return Algorithm::kKyber768;
    case 10: return Algorithm::kKyber1024;
    case 13: return Algorithm::kMlKem768;
    case 14: return Algorithm::kMlKem1024;
    default: return Algorithm::kNone;
    }
}

static inline KeySizes sizesOf(Algorithm a) {
    switch (a) {
    case Algorithm::kP256: return {65, 32, 0, 32, true};
    case Algorithm::kP384: return {97, 48, 0, 48, true};
    case Algorithm::kKyber768: case Algorithm::kMlKem768: return {1184, 2400, 1088, 32, false};     // FIPS 203, table 3
    case Algorithm::kKyber1024: case Algorithm::kMlKem1024: return {1568, 3168, 1568, 32, false};
    default: return {0, 0, 0, 0, false};
    }
}

struct RefRights {
    bool keychain;   // com.apple.keystore.access-keychain-keys
    bool sik;        // com.apple.keystore.sik.access
    uint32_t uid;
};

struct RefCounts {
    uint32_t done, noRight, badScope, badDer, constrained, badKeyType, badClass, badBlob, badMac, cryptoFailed, noSecret, noRoom,
        unknownOp;
};

// The file with the random value of this macOS installation.
struct SecretFile {
    bool regular;
    uint32_t owner, mode;
    uint64_t size;
};

// Reads the value, or makes it when the file is new: `f` was just opened, or made with mode 0600. An empty file is a new one, or one whose
// value never reached the disk; no key was made with it. A file that others can read or that has another size is left as it is, and there
// are no keys then.
// F: bool facts(SecretFile &); bool read(uint8_t *, size_t); bool write(const uint8_t *, size_t), true when it is on the disk;
//    void random(void *, size_t).
template <class F>
static inline bool loadSecret(F &f, uint8_t out[kInstallBytes]) {
    SecretFile s{};
    bool ok = f.facts(s) && s.regular && s.owner == 0 && !(s.mode & 077);
    if (ok && s.size == 0) {
        f.random(out, kInstallBytes);
        ok = f.write(out, kInstallBytes);
    } else if (ok) {
        ok = s.size == kInstallBytes && f.read(out, kInstallBytes);
    }
    if (!ok) wipe(out, kInstallBytes);
    return ok;
}

// Whose keys a bag handle means: 0 the system's, else a uid. 0 and -3 are "mine", -2 is the session's, -uid only the caller's own, -6 the
// device's and only for the keychain daemons.
static inline int32_t refScope(uint64_t raw, const RefRights &r, uint32_t &scope) {
    const int32_t h = static_cast<int32_t>(raw);
    if (raw >> 32 && raw >> 32 != 0xffffffffull) return kFailed;
    if (raw >> 32 && h >= 0) return kFailed;
    const bool user = r.uid >= kFirstUser;
    if (h == -6) {
        scope = 0;
        return r.keychain ? kOk : kNotPermitted;
    }
    if (h == 0 || h == -3) {
        scope = user ? r.uid : 0;
        return kOk;
    }
    if (user && (h == -2 || (h < -3 && static_cast<uint32_t>(-static_cast<int64_t>(h)) == r.uid))) {
        scope = r.uid;
        return kOk;
    }
    return kFailed;
}

// The protection class is in the low 5 bits. 20 is for a class of keys with an entitlement of its own.
static inline int32_t refClass(int64_t bc) {
    const uint32_t c = static_cast<uint32_t>(bc) & 0x1f;
    return c == 0 ? kBadArgument : c == 20 ? kNotPermitted : kOk;
}

struct RefKey {
    int64_t keyType, keyClass, options;
    bool hasOptions;
    uint8_t id[kKeyIdBytes];
    Slice pub;
    Slice ed;    // the whole value with its header, or empty
};

// E: the hashes and deviceKey(), random() as in Opd2515KeyStoreToken.h, and
//   bool installSecret(uint8_t out[kInstallBytes]);                        from loadSecret()
//   bool makeKey(Algorithm, uint8_t *pair);                                public | private
//   bool sign(Algorithm, const uint8_t *pair, Slice digest, uint8_t *signature, size_t &length);
//   bool agree(Algorithm, const uint8_t *pair, Slice peer, uint8_t *secret);
//   bool encapsulate(Algorithm, Slice peer, uint8_t *cipher, uint8_t *secret);
//   bool decapsulate(Algorithm, const uint8_t *priv, Slice cipher, uint8_t *secret);
template <class E>
struct RefWork {
    HmacWork<E> hmac;
    typename E::Sha256 stream;
    uint8_t install[kInstallBytes], dev[kHashBytes], enc[kHashBytes], mac[kHashBytes], tag[kHashBytes], block[kHashBytes];
    uint8_t secret[kMaxSecret], signature[kMaxSignature];
    uint8_t cipher[kMaxCipher];
    uint8_t pair[kMaxPair];
    uint8_t sealed[kNonceBytes + kMaxPair + kHashBytes];
    uint8_t inner[8192];
    RefKey key;
    DerField field[7];
    uint8_t out[kMaxRefDer];
    size_t outLen;
};

template <class E>
OPD_AKS_CALL static bool refKeys(E &env, RefWork<E> &w, RefCounts &n, uint32_t scope, int64_t keyClass, const uint8_t *nonce) {
    if (!env.deviceKey(w.dev)) return false;
    if (!env.installSecret(w.install)) { ++n.noSecret; return false; }
    const Slice device{w.dev, kHashBytes};
    hmac256<E>(w.hmac, w.install, &device, 1, w.dev);
    uint8_t s[4], c[8];
    putLe32(s, scope);
    putLe64(c, static_cast<uint64_t>(keyClass));
    const char *domain[2] = {"AKS-RK-ENC-v1", "AKS-RK-MAC-v1"};
    for (unsigned i = 0; i < 2; ++i) {
        const Slice parts[] = {{reinterpret_cast<const uint8_t *>(domain[i]), 13}, {s, 4}, {c, 8}, {nonce, kNonceBytes}};
        hmac256<E>(w.hmac, w.dev, parts, 4, i ? w.mac : w.enc);
    }
    return true;
}

template <class E>
static inline void refStream(RefWork<E> &w, const uint8_t *nonce, const uint8_t *in, uint8_t *out, size_t n) {
    uint8_t counter[4];
    for (size_t at = 0; at < n; at += kHashBytes) {
        putLe32(counter, static_cast<uint32_t>(at / kHashBytes));
        w.stream.init();
        w.stream.update(w.enc, kHashBytes);
        w.stream.update(nonce, kNonceBytes);
        w.stream.update(counter, sizeof(counter));
        w.stream.final(w.block);
        for (size_t i = 0; i < kHashBytes && at + i < n; ++i) out[at + i] = static_cast<uint8_t>(in[at + i] ^ w.block[i]);
    }
}

// w.tag over every field that comes back from the caller.
template <class E>
OPD_AKS_CALL static void refTag(RefWork<E> &w, uint32_t scope, Slice sealed) {
    const RefKey &k = w.key;
    uint8_t head[29], pubLen[4], edLen[4];
    __builtin_memcpy(head, "RK1", 4);
    putLe32(head + 4, scope);
    putLe64(head + 8, static_cast<uint64_t>(k.keyClass));
    putLe32(head + 16, static_cast<uint32_t>(k.keyType));
    head[20] = k.hasOptions ? 1 : 0;
    putLe64(head + 21, static_cast<uint64_t>(k.options));
    putLe32(pubLen, static_cast<uint32_t>(k.pub.len));
    putLe32(edLen, static_cast<uint32_t>(k.ed.len));
    const Slice parts[] = {{head, sizeof(head)}, {k.id, kKeyIdBytes}, {pubLen, 4}, k.pub, {edLen, 4}, k.ed, sealed};
    hmac256<E>(w.hmac, w.mac, parts, 7, w.tag);
}

// w.out = the blob for w.key and w.pair.
template <class E>
OPD_AKS_CALL static int32_t refSeal(E &env, RefWork<E> &w, RefCounts &n, uint32_t scope) {
    const RefKey &k = w.key;
    const KeySizes z = sizesOf(algorithmOf(k.keyType));
    const size_t pair = z.pub + z.priv;
    env.random(w.sealed, kNonceBytes);
    if (!refKeys<E>(env, w, n, scope, k.keyClass, w.sealed)) return kFailed;
    refStream<E>(w, w.sealed, w.pair, w.sealed + kNonceBytes, pair);
    refTag<E>(w, scope, Slice{w.sealed + kNonceBytes, pair});
    __builtin_memcpy(w.sealed + kNonceBytes + pair, w.tag, kHashBytes);
    DerField *f = w.field;
    *f++ = {"bc", DerField::kInteger, k.keyClass, {}};
    *f++ = {"kid", DerField::kOctets, 0, {k.id, kKeyIdBytes}};
    *f++ = {"kt", DerField::kInteger, k.keyType, {}};
    *f++ = {"kv", DerField::kInteger, 1, {}};
    *f++ = {"pd", DerField::kOctets, 0, {w.sealed, kNonceBytes + pair + kHashBytes}};
    *f++ = {"pub", DerField::kOctets, 0, k.pub};
    *f++ = {"rko", DerField::kInteger, k.options, {}};
    const size_t inner = derDictionary(w.field, k.hasOptions ? 7 : 6, true, w.inner, sizeof(w.inner));
    w.field[0] = {"rk", DerField::kRaw, 0, {w.inner, inner}};
    w.field[1] = {"ed", DerField::kRaw, 0, k.ed};
    w.outLen = inner ? derDictionary(w.field, k.ed.len ? 2 : 1, true, w.out, sizeof(w.out)) : 0;
    if (!w.outLen) { ++n.noRoom; return kFailed; }
    ++n.done;
    return kOk;
}

// The blob in `rk` -> w.key and, when its tag is right, w.pair.
template <class E>
OPD_AKS_CALL static int32_t refOpen(E &env, RefWork<E> &w, RefCounts &n, uint32_t scope, Slice blob) {
    RefKey &k = w.key;
    DerDict d;
    DerEntry e{};
    Slice rk{}, id{}, sealed{};
    int64_t version = 0;
    unsigned seen = 0;
    d.begin(blob);
    while (d.next(e)) {
        // Nothing but these two: an access control list next to them would look enforced and is not.
        const unsigned bit = derTextIs(e.key, "rk") && e.tag == 0x31 ? 1 : derTextIs(e.key, "ed") && e.whole.len <= kMaxEdBytes ? 2 : 0;
        if (!bit || seen & bit) { ++n.badBlob; return kBadArgument; }
        seen |= bit;
        (bit == 1 ? rk : k.ed) = e.whole;
    }
    if (d.bad || !(seen & 1)) { ++n.badBlob; return kBadArgument; }
    seen = 0;
    d.begin(rk);
    while (d.next(e)) {
        unsigned bit = 0;
        bool ok = false;
        if (derTextIs(e.key, "bc")) { bit = 1; ok = e.tag == 0x02 && derInteger(e.body, k.keyClass); }
        else if (derTextIs(e.key, "kid")) { bit = 2; ok = e.tag == 0x04; id = e.body; }
        else if (derTextIs(e.key, "kt")) { bit = 4; ok = e.tag == 0x02 && derInteger(e.body, k.keyType); }
        else if (derTextIs(e.key, "kv")) { bit = 8; ok = e.tag == 0x02 && derInteger(e.body, version); }
        else if (derTextIs(e.key, "pd")) { bit = 16; ok = e.tag == 0x04; sealed = e.body; }
        else if (derTextIs(e.key, "pub")) { bit = 32; ok = e.tag == 0x04; k.pub = e.body; }
        else if (derTextIs(e.key, "rko")) { bit = 64; ok = e.tag == 0x02 && derInteger(e.body, k.options); k.hasOptions = true; }
        if (!ok || seen & bit) { ++n.badBlob; return kFailed; }
        seen |= bit;
    }
    if (d.bad || (seen & 63) != 63 || version != 1) { ++n.badBlob; return kFailed; }
    const Algorithm a = algorithmOf(k.keyType);
    if (a == Algorithm::kNone || (k.hasOptions && k.options & kAnonymousAttestation)) { ++n.badKeyType; return kNoSuchMode; }
    if (refClass(k.keyClass) != kOk) { ++n.badClass; return kFailed; }
    const KeySizes z = sizesOf(a);
    const size_t pair = z.pub + z.priv;
    if (id.len != kKeyIdBytes || k.pub.len != z.pub || sealed.len != kNonceBytes + pair + kHashBytes) { ++n.badBlob; return kFailed; }
    __builtin_memcpy(k.id, id.data, kKeyIdBytes);
    if (!refKeys<E>(env, w, n, scope, k.keyClass, sealed.data)) return kFailed;
    refTag<E>(w, scope, Slice{sealed.data + kNonceBytes, pair});
    if (!sameBytes(w.tag, sealed.data + kNonceBytes + pair, kHashBytes)) { ++n.badMac; return kFailed; }
    refStream<E>(w, sealed.data, sealed.data + kNonceBytes, w.pair, pair);
    if (!sameBytes(w.pair, k.pub.data, z.pub)) { ++n.badMac; return kFailed; }
    return kOk;
}

// An integer of the request: false when it is there and wrong.
static inline bool refInteger(Slice request, const char *key, bool &present, int64_t &value) {
    DerEntry e{};
    if (!derLookup(request, key, present, e)) return false;
    return !present || (e.tag == 0x02 && derInteger(e.body, value));
}

static inline bool refOctets(Slice request, const char *key, Slice &value) {
    DerEntry e{};
    bool present = false;
    if (!derLookup(request, key, present, e) || !present || e.tag != 0x04) return false;
    value = e.body;
    return true;
}

// CryptoTokenKit puts a key's SecAccessControl into "ed": { "acl": { operation: true or a constraint, ... } }. A Secure Enclave checks a
// constraint (passcode, biometrics, the application's password "prp") at every use. True when there is none.
OPD_AKS_CALL static inline bool refUnconstrained(Slice ed) {
    if (!ed.len || ed.data[0] != 0x31) return true;   // no dictionary: the caller's own data
    DerEntry acl{}, e{};
    bool found = false;
    if (!derLookup(ed, "acl", found, acl)) return false;
    if (!found) return true;
    DerDict d;
    d.begin(acl.whole);
    while (d.next(e)) {
        const bool operation = e.key.data[0] == 'o' || derTextIs(e.key, "dacl");
        if (!operation || e.tag != 0x01 || e.body.len != 1 || !e.body.data[0]) return false;
    }
    return !d.bad;
}

template <class E>
OPD_AKS_CALL static int32_t refCreate(E &env, RefWork<E> &w, RefCounts &n, uint32_t scope, Slice request) {
    RefKey &k = w.key;
    bool hasType = false, hasClass = false, hasEd = false;
    DerEntry ed{};
    if (!refInteger(request, "kt", hasType, k.keyType) || !hasType || !refInteger(request, "bc", hasClass, k.keyClass) || !hasClass ||
        !refInteger(request, "rko", k.hasOptions, k.options) || !derLookup(request, "ed", hasEd, ed) || (hasEd && ed.tag != 0x04) ||
        ed.whole.len > kMaxEdBytes) {
        ++n.badDer;
        return kBadArgument;
    }
    if (!refUnconstrained(ed.body)) { ++n.constrained; return kNoSuchMode; }
    k.ed = ed.whole;
    const Algorithm a = algorithmOf(k.keyType);
    if (a == Algorithm::kNone || (k.hasOptions && k.options & kAnonymousAttestation)) { ++n.badKeyType; return kNoSuchMode; }
    const int32_t rc = refClass(k.keyClass);
    if (rc != kOk) { ++n.badClass; return rc; }
    if (!env.makeKey(a, w.pair)) { ++n.cryptoFailed; return kFailed; }
    env.random(k.id, kKeyIdBytes);
    k.pub = Slice{w.pair, sizesOf(a).pub};
    return refSeal<E>(env, w, n, scope);
}

// One call 43. The answer is in w.out/w.outLen; it may be empty. The caller zeroes w before and wipes it after.
template <class E>
OPD_AKS_CALL static int32_t refCall(E &env, RefWork<E> &w, RefCounts &n, uint64_t handle, const RefRights &r, Slice request) {
    w.outLen = 0;
    if (!r.keychain && !r.sik) { ++n.noRight; return kNotEntitled; }
    uint32_t scope = 0;
    int32_t rc = refScope(handle, r, scope);
    if (rc != kOk) { ++n.badScope; return rc; }
    DerEntry op{}, rk{};
    bool found = false;
    if (!derLookup(request, "o", found, op) || !found || op.tag != 0x0c) { ++n.badDer; return kBadArgument; }
    if (derTextIs(op.body, "oc")) return refCreate<E>(env, w, n, scope, request);
    const bool sign = derTextIs(op.body, "osgn"), agree = derTextIs(op.body, "ock"), open = derTextIs(op.body, "okd");
    const bool encapsulate = derTextIs(op.body, "oke"), setClass = derTextIs(op.body, "oskc");
    const bool check = derTextIs(op.body, "odel") || derTextIs(op.body, "ovk");
    if (!sign && !agree && !open && !encapsulate && !setClass && !check) { ++n.unknownOp; return kNoSuchMode; }
    if (!derLookup(request, "rk", found, rk) || !found || rk.tag != 0x31) { ++n.badDer; return kBadArgument; }
    rc = refOpen<E>(env, w, n, scope, rk.whole);
    if (rc != kOk) return rc;
    if (check) { ++n.done; return kOk; }   // nothing is kept here that could be deleted
    if (setClass) {
        bool present = false;
        int64_t keyClass = 0;
        if (!refInteger(request, "bc", present, keyClass) || !present) { ++n.badDer; return kBadArgument; }
        rc = refClass(keyClass);
        if (rc != kOk) { ++n.badClass; return rc; }
        w.key.keyClass = keyClass;
        return refSeal<E>(env, w, n, scope);
    }
    const Algorithm a = algorithmOf(w.key.keyType);
    const KeySizes z = sizesOf(a);
    if (z.curve != (sign || agree)) { ++n.badKeyType; return kFailed; }
    Slice in{};
    if (!refOctets(request, agree || encapsulate ? "pub" : "d", in)) { ++n.badDer; return kBadArgument; }
    // A peer's point as X9.63, compressed, or x alone.
    const bool fits = sign ? in.len && in.len <= kMaxDigest
                    : agree ? in.len == z.pub || in.len == z.priv || in.len == z.priv + 1
                            : in.len == (encapsulate ? z.pub : z.cipher);
    if (!fits) { ++n.badDer; return kBadArgument; }
    size_t len = z.secret;
    bool ok = false;
    if (sign) {
        len = sizeof(w.signature);
        ok = env.sign(a, w.pair, in, w.signature, len) && len && len <= sizeof(w.signature);
        if (ok) w.outLen = derOctetString(Slice{w.signature, len}, w.out, sizeof(w.out));
    } else if (agree) {
        ok = env.agree(a, w.pair, in, w.secret);
        if (ok) w.outLen = derOctetString(Slice{w.secret, len}, w.out, sizeof(w.out));
    } else if (encapsulate) {
        ok = env.encapsulate(a, in, w.cipher, w.secret);
        w.field[0] = {"d", DerField::kOctets, 0, {w.cipher, z.cipher}};
        w.field[1] = {"ock", DerField::kOctets, 0, {w.secret, len}};
        if (ok) w.outLen = derDictionary(w.field, 2, true, w.out, sizeof(w.out));
    } else {
        ok = env.decapsulate(a, w.pair + z.pub, in, w.secret);
        if (ok) { __builtin_memcpy(w.out, w.secret, len); w.outLen = len; }   // the bare secret
    }
    if (!ok || !w.outLen) { ++n.cryptoFailed; return kFailed; }
    ++n.done;
    return kOk;
}

} // namespace opd2515_aks
