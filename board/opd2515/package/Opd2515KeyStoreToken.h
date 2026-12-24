// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, NativeKeyStoreEvents contributors. All rights reserved.
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// Software SecureToken: the calls 74..78, 84 and 85 (aks_fv_*) that opendirectoryd makes when a password is set, changed or checked.
// No kernel headers; tests/keystore_token_host_test.cpp compiles this file.
//
// Ported from drivers/common/platform/KeyStoreStandIn.cpp of the OnePlus Pad 2 Pro port (yzddmr6/onepluspad-2pro-macos): the calls and
// the blobs from their PR #294 (1ff8c12f), the two proofs for AppleCredentialManager from PR #415, both by snwct. The blob format is kept
// byte for byte. Argument shapes, the error numbers, the credential sizes and flags were compared with AppleSEPKeyStore and
// AppleCredentialManager of 26C5035r.
//
// Two kinds of blob. A verifier holds a random key (KEK) under the user's password. An access token holds a second random key under that
// KEK, or "unbound" under the device key alone. macOS keeps both, in the key bag of the APFS container and in the user's record; the
// driver keeps nothing. There is no Secure Enclave: whoever can read the device identity and the blobs can try passwords, at the cost of
// 100000 rounds each. The volume itself is not encrypted, the access token opens nothing.
//
// Blob, 128 bytes:
//   0 "EFV1" verifier / "EFT1" access token      48 salt, 16
//   4 type: 1 access token, 2 verifier (LE32)    64 wrapped key, 32
//   8 flags: bit 27 unbound (LE32)               96 MAC of 0..95 under the wrapping key, 16
//  12 version 1 (LE32)                          112 MAC of 0..111 under the device key, 16
//  16 id: user or token UUID   32 key UUID
#pragma once

#include "Opd2515KeyStoreCodec.h"

namespace opd2515_aks {

enum : uint32_t {
    kCallNewToken = 74,
    kCallVerifyUser = 75,
    kCallNewVerifier = 76,
    kCallRewrapVerifier = 77,
    kCallBlobSize = 78,
    kCallSetProtection = 84,
    kCallBlobState = 85,
};

constexpr uint32_t kTypeToken = 1, kTypeVerifier = 2, kFlagUnbound = 1u << 27;
constexpr uint32_t kOpBind = 3, kOpGrantOwnership = 16, kOpOwnersExist = 17;
constexpr uint64_t kVerifyOtherDomain = 1u << 1;   // needs com.apple.keystore.domain.select as well
constexpr size_t kUuidBytes = 16, kKeyBytes = 32, kMacBytes = 16;
constexpr size_t kAtType = 4, kAtFlags = 8, kAtVersion = 12, kAtId = 16, kAtKid = 32, kAtSalt = 48, kAtKey = 64, kAtMac = 96;
constexpr size_t kAtDeviceMac = 112, kBlobBytes = 128;
constexpr size_t kMaxParams = 24;         // sizeof(aks_fv_param_s): options, 8 bytes, key class, 4 (_encode_fv_params_internal), ...
constexpr size_t kMaxTokenDer = 4096;     // what AppleKeyStore.framework uses for these calls
constexpr size_t kMaxPassword = 1024;
constexpr uint32_t kPasswordRounds = 100000;
constexpr size_t kAcmHandle = 16, kPasscodeProof = 88, kTokenProof = 112;

// How many scalars a call has and where the address of its DER is (-1: the DER is the structure input).
struct TokenShape {
    uint32_t scalars, results;
    int addressAt;
};

static inline bool tokenShape(uint32_t selector, TokenShape &s) {
    switch (selector) {
    case kCallNewToken: s = {2, 0, 0}; return true;          // address, length
    case kCallVerifyUser: s = {3, 0, 0}; return true;        // address, length, options
    case kCallNewVerifier: s = {3, 0, 1}; return true;       // options, address, length
    case kCallRewrapVerifier: s = {2, 0, 0}; return true;    // address, length
    case kCallBlobSize: s = {1, 1, -1}; return true;         // type; the size comes back as a scalar
    case kCallSetProtection: s = {4, 0, 2}; return true;     // operation, flags, address, length
    case kCallBlobState: s = {0, 0, -1}; return true;
    default: return false;
    }
}

// Every way out has a counter of its own.
struct TokenCounts {
    uint32_t done, badDer, badBlob, wrongPassword, refusedUser, refusedProof, noRoom, failedProof, proofs, unknownMode;
};

// E: the hashes (Sha256, Sha512) and
//   bool deviceKey(uint8_t[32]);  void random(void *, size_t);
//   bool mayHoldToken(const uint8_t user[16]);      false: this user gets no verifier
//   int32_t addCredential(const uint8_t *, size_t); hands one command to AppleCredentialManager
template <class E>
struct TokenWork {
    HmacWork<E> hmac;
    PbkdfWork<E> pbkdf;
    uint8_t dev[kKeyBytes], kek[kKeyBytes], vek[kKeyBytes];
    uint8_t wrap[kKeyBytes], mask[kKeyBytes], mac[kKeyBytes];
    uint8_t kid[kUuidBytes];
    uint8_t frame[kTokenProof];
    uint8_t blob[kBlobBytes];
    Slice item[5];
    DerField field[12];
    uint8_t out[256];
    size_t outLen;
    uint64_t number;
};

struct TokenRequest {
    uint32_t selector;
    uint64_t scalar[4];
    Slice der;
    size_t room;    // for the structure output
    bool proofs;    // hand proofs to AppleCredentialManager
};

static inline Slice label(const char *s) { return Slice{reinterpret_cast<const uint8_t *>(s), textLength(s)}; }

static inline bool blobShape(Slice b, uint32_t type) {
    if (!b.data || b.len != kBlobBytes || getLe32(b.data + kAtVersion) != 1) return false;
    const uint32_t have = getLe32(b.data + kAtType), flags = getLe32(b.data + kAtFlags);
    if (type && have != type) return false;
    if (have == kTypeVerifier) return sameBytes(b.data, label("EFV1").data, 4) && flags == 0;
    if (have == kTypeToken) return sameBytes(b.data, label("EFT1").data, 4) && (flags == 0 || flags == kFlagUnbound);
    return false;
}

template <class E>
static inline void deviceMac(TokenWork<E> &w, const uint8_t *blob) {
    const Slice parts[] = {label("FV-DMAC"), {blob, kAtDeviceMac}};
    hmac256<E>(w.hmac, w.dev, parts, 2, w.mac);
}

// A blob this device made, of this type (0: any).
template <class E>
static inline bool ownBlob(TokenWork<E> &w, Slice b, uint32_t type) {
    if (!blobShape(b, type)) return false;
    deviceMac<E>(w, b.data);
    return sameBytes(w.mac, b.data + kAtDeviceMac, kMacBytes);
}

// w.wrap = the key that wraps the key inside `blob`, from the blob's own type, flags, id, key id and salt.
template <class E>
OPD_AKS_CALL static void wrappingKey(TokenWork<E> &w, const uint8_t *blob, Slice password) {
    const Slice id{blob + kAtId, kUuidBytes}, kid{blob + kAtKid, kUuidBytes}, salt{blob + kAtSalt, kUuidBytes};
    if (getLe32(blob + kAtType) == kTypeVerifier) {
        const Slice parts[] = {label("FV-SALT"), id, salt};
        hmac256<E>(w.hmac, w.dev, parts, 3, w.mask);
        pbkdf2<E>(w.pbkdf, password, Slice{w.mask, kKeyBytes}, kPasswordRounds, w.wrap);
    } else if (getLe32(blob + kAtFlags) & kFlagUnbound) {
        const Slice parts[] = {label("FV-UNBD"), id, kid};
        hmac256<E>(w.hmac, w.dev, parts, 3, w.wrap);
    } else {
        const Slice parts[] = {label("FV-BIND"), {w.kek, kKeyBytes}, id, kid};
        hmac256<E>(w.hmac, w.dev, parts, 4, w.wrap);
    }
}

// w.mac = the inner MAC of `blob` under w.wrap; w.mask = what the key inside is XORed with.
template <class E>
static inline void innerMac(TokenWork<E> &w, const uint8_t *blob) {
    const char *domain = getLe32(blob + kAtType) == kTypeVerifier ? "FV-VTAG"
                         : (getLe32(blob + kAtFlags) & kFlagUnbound) ? "FV-UTAG" : "FV-BTAG";
    const Slice mask[] = {label("FV-XOR"), {blob + kAtSalt, kUuidBytes}};
    hmac256<E>(w.hmac, w.wrap, mask, 2, w.mask);
    const Slice parts[] = {label(domain), {blob, kAtMac}};
    hmac256<E>(w.hmac, w.wrap, parts, 2, w.mac);
}

// w.blob = `key` wrapped for `id`. A bound token uses w.kek.
template <class E>
OPD_AKS_CALL static void sealBlob(E &env, TokenWork<E> &w, uint32_t type, uint32_t flags, const uint8_t *id, const uint8_t *kid, Slice password,
                            const uint8_t *key) {
    uint8_t *b = w.blob;
    __builtin_memcpy(b, type == kTypeVerifier ? "EFV1" : "EFT1", 4);
    putLe32(b + kAtType, type);
    putLe32(b + kAtFlags, flags);
    putLe32(b + kAtVersion, 1);
    __builtin_memmove(b + kAtId, id, kUuidBytes);
    __builtin_memmove(b + kAtKid, kid, kUuidBytes);
    env.random(b + kAtSalt, kUuidBytes);
    wrappingKey<E>(w, b, password);
    innerMac<E>(w, b);
    for (size_t i = 0; i < kKeyBytes; ++i) b[kAtKey + i] = static_cast<uint8_t>(key[i] ^ w.mask[i]);
    innerMac<E>(w, b);
    __builtin_memcpy(b + kAtMac, w.mac, kMacBytes);
    deviceMac<E>(w, b);
    __builtin_memcpy(b + kAtDeviceMac, w.mac, kMacBytes);
}

// Checks `b` and takes the key out of it.
template <class E>
OPD_AKS_CALL static int32_t openBlob(TokenWork<E> &w, TokenCounts &n, Slice b, uint32_t type, bool unbound, Slice password, uint8_t *key) {
    if (!ownBlob<E>(w, b, type)) { ++n.badBlob; return kFailed; }
    // A bound token under another key, or an unbound one where a bound one is needed: the credentials do not fit together.
    const int32_t mismatch = unbound ? kFailed : kWrongPassword;
    if (type == kTypeToken && getLe32(b.data + kAtFlags) != (unbound ? kFlagUnbound : 0)) { ++n.badBlob; return mismatch; }
    wrappingKey<E>(w, b.data, password);
    innerMac<E>(w, b.data);
    if (!sameBytes(w.mac, b.data + kAtMac, kMacBytes)) { ++n.wrongPassword; return mismatch; }
    for (size_t i = 0; i < kKeyBytes; ++i) key[i] = static_cast<uint8_t>(b.data[kAtKey + i] ^ w.mask[i]);
    return kOk;
}

// AddCredential for AppleCredentialManager: 8 bytes of command header, the caller's context, a credential (32 bytes and its data) and the
// scope. Type 1, "passcode validated", is what a policy asks for that wants the owner of the device; type 10 carries the bits for a
// SecureToken and for BootPolicy. _DeserializeCredential of 26C5035r takes 28 and 52 bytes of data for these types.
// Type 10 holds three UUIDs. AppleCredentialManager calls them userUuid, tokenUuid and kekGroupUuid (_Exec_ACMContextCredential-
// GetProperty_Impl, properties 0x1f5 and 0x1f7) and compares the first two when a policy names a user (__findValidCredential); the port
// that this comes from has them in this order since its commit 129013f8. A group of KEKs does not exist here, so the third stays zero.
// That port fills it from the first 16 bytes of the call's params, taken for the UUID of a volume; in 26C5035r these are options and class.
static inline size_t proofFrame(uint8_t f[kTokenProof], bool token, const uint8_t *context, const uint8_t *user, const uint8_t *tokenId) {
    wipe(f, kTokenProof);
    const uint32_t data = token ? 52 : 28;
    putLe32(f, 0x53435244);            // "DRCS"
    f[4] = 5;                          // AddCredential
    f[7] = 2;                          // protocol version
    __builtin_memcpy(f + 8, context, kAcmHandle);
    putLe32(f + 24, token ? 10 : 1);   // credential: type, version, (domain), tag, ..., length of the data
    putLe32(f + 28, 1);
    putLe32(f + 36, 0xffffffff);
    putLe32(f + 52, data);
    if (token) {
        putLe32(f + 56, 1u << 4 | 1u << 3);   // BootPolicy, SecureToken
        __builtin_memcpy(f + 60, user, kUuidBytes);
        __builtin_memcpy(f + 76, tokenId, kUuidBytes);
    } else {
        putLe32(f + 56, 1u << 1);             // validated against the device's key bag
        __builtin_memcpy(f + 68, user, kUuidBytes);
    }
    putLe32(f + 56 + data, 1);         // scope: this context only
    return 56 + data + 4;
}

template <class E>
static inline int32_t blobReply(TokenWork<E> &w, TokenCounts &n) {
    uint8_t *o = w.out;
    // SEQUENCE { OCTET STRING blob }, 128 bytes: both lengths take the 0x81 form.
    DerWriter d{o, sizeof(w.out)};
    d.put(static_cast<uint8_t>(0x30));
    d.len(kBlobBytes + 3);
    w.outLen = d.n + derOctetString(Slice{w.blob, kBlobBytes}, o + d.n, sizeof(w.out) - d.n);
    ++n.done;
    return kOk;
}

// SEQUENCE { params, password, user id }
template <class E>
OPD_AKS_CALL static int32_t newVerifier(E &env, TokenWork<E> &w, TokenCounts &n, const TokenRequest &r) {
    if (r.scalar[0] >> 32 || !derOctets(r.der, w.item, 3) || w.item[0].len > kMaxParams || w.item[1].len > kMaxPassword ||
        w.item[2].len != kUuidBytes) { ++n.badDer; return kBadArgument; }
    if (!env.mayHoldToken(w.item[2].data)) { ++n.refusedUser; return kUnsupported; }
    env.random(w.kek, kKeyBytes);
    env.random(w.kid, kUuidBytes);
    sealBlob<E>(env, w, kTypeVerifier, 0, w.item[2].data, w.kid, w.item[1], w.kek);
    return blobReply<E>(w, n);
}

// SEQUENCE { params, password, verifier or empty, token id }. The real call also returns the volume key; nothing here has one.
template <class E>
OPD_AKS_CALL static int32_t newToken(E &env, TokenWork<E> &w, TokenCounts &n, const TokenRequest &r) {
    if (!derOctets(r.der, w.item, 4) || w.item[0].len > kMaxParams || w.item[1].len > kMaxPassword || w.item[3].len != kUuidBytes ||
        (!w.item[2].len && w.item[1].len)) { ++n.badDer; return kBadArgument; }
    const bool bound = w.item[2].len != 0;
    if (bound) {
        const int32_t rc = openBlob<E>(w, n, w.item[2], kTypeVerifier, false, w.item[1], w.kek);
        if (rc != kOk) return rc;
    }
    env.random(w.vek, kKeyBytes);
    env.random(w.kid, kUuidBytes);
    sealBlob<E>(env, w, kTypeToken, bound ? 0 : kFlagUnbound, w.item[3].data, w.kid, Slice{nullptr, 0}, w.vek);
    return blobReply<E>(w, n);
}

// SEQUENCE { params, password, verifier, new user id, new password }: the same key under another password, or for another user.
template <class E>
OPD_AKS_CALL static int32_t rewrapVerifier(E &env, TokenWork<E> &w, TokenCounts &n, const TokenRequest &r) {
    if (!derOctets(r.der, w.item, 5) || w.item[0].len > kMaxParams || w.item[1].len > kMaxPassword || w.item[3].len != kUuidBytes ||
        w.item[4].len > kMaxPassword) { ++n.badDer; return kBadArgument; }
    if (!env.mayHoldToken(w.item[3].data)) { ++n.refusedUser; return kUnsupported; }
    const int32_t rc = openBlob<E>(w, n, w.item[2], kTypeVerifier, false, w.item[1], w.kek);
    if (rc != kOk) return rc;
    env.random(w.kid, kUuidBytes);
    sealBlob<E>(env, w, kTypeVerifier, 0, w.item[3].data, w.kid, w.item[4], w.kek);
    return blobReply<E>(w, n);
}

// SEQUENCE { params, password, verifier, access token, ACM context or empty }. With a context, AppleCredentialManager is told that the
// password was right; without that a dialog that asks for an administrator turns the right password down.
template <class E>
OPD_AKS_CALL static int32_t verifyUser(E &env, TokenWork<E> &w, TokenCounts &n, const TokenRequest &r) {
    if (r.scalar[2] >> 32 || !derOctets(r.der, w.item, 5) || w.item[0].len > kMaxParams || w.item[1].len > kMaxPassword ||
        (w.item[4].len && w.item[4].len != kAcmHandle)) { ++n.badDer; return kBadArgument; }
    if (w.item[4].len && !r.proofs) { ++n.refusedProof; return kNotPermitted; }
    // Before anything is proved: a caller that cannot take the answer must not leave a credential behind.
    if (r.room < 2) { ++n.noRoom; return kNoSpace; }
    int32_t rc = openBlob<E>(w, n, w.item[2], kTypeVerifier, false, w.item[1], w.kek);
    if (rc == kOk) rc = openBlob<E>(w, n, w.item[3], kTypeToken, false, Slice{nullptr, 0}, w.vek);
    if (rc != kOk) return rc;
    if (w.item[4].len) {
        const uint8_t *user = w.item[2].data + kAtId, *token = w.item[3].data + kAtId;
        for (unsigned i = 0; i < 2 && rc == kOk; ++i)
            rc = env.addCredential(w.frame, proofFrame(w.frame, i == 1, w.item[4].data, user, token));
        if (rc != kOk) { ++n.failedProof; return kFailed; }
        ++n.proofs;
    }
    w.out[0] = 0x30;   // an empty SEQUENCE: no key to hand out
    w.out[1] = 0;
    w.outLen = 2;
    ++n.done;
    return kOk;
}

// Operation 3: SEQUENCE { params, password, verifier, unbound token } -> the token bound to that verifier.
// 16 and 17 ask about the owners in the boot policy of a Secure Enclave. There is none.
template <class E>
OPD_AKS_CALL static int32_t setProtection(E &env, TokenWork<E> &w, TokenCounts &n, const TokenRequest &r) {
    if (r.scalar[0] >> 32 || r.scalar[1] >> 32 || !derOctets(r.der, w.item, 4) || w.item[0].len > kMaxParams) {
        ++n.badDer;
        return kBadArgument;
    }
    if (r.scalar[0] != kOpBind) {
        ++n.unknownMode;
        return r.scalar[0] == kOpGrantOwnership || r.scalar[0] == kOpOwnersExist ? kNoSuchMode : kFailed;
    }
    if (r.scalar[1] || w.item[1].len > kMaxPassword) { ++n.badDer; return kBadArgument; }
    int32_t rc = openBlob<E>(w, n, w.item[2], kTypeVerifier, false, w.item[1], w.kek);
    if (rc == kOk) rc = openBlob<E>(w, n, w.item[3], kTypeToken, true, Slice{nullptr, 0}, w.vek);
    if (rc != kOk) return rc;
    sealBlob<E>(env, w, kTypeToken, 0, w.item[3].data + kAtId, w.item[3].data + kAtKid, Slice{nullptr, 0}, w.vek);
    return blobReply<E>(w, n);
}

// SEQUENCE { params, blob } -> what the blob says about itself. No failed attempts are counted, so all lock-out fields are 0.
template <class E>
OPD_AKS_CALL static int32_t blobState(TokenWork<E> &w, TokenCounts &n, const TokenRequest &r) {
    if (!derOctets(r.der, w.item, 2) || w.item[0].len > kMaxParams) { ++n.badDer; return kBadArgument; }
    const uint8_t *b = w.item[1].data;
    if (!ownBlob<E>(w, w.item[1], 0)) { ++n.badBlob; return kFailed; }
    DerField *f = w.field;
    *f++ = {"kt", DerField::kInteger, getLe32(b + kAtType), {}};
    *f++ = {"kid", DerField::kOctets, 0, {b + kAtKid, kUuidBytes}};
    *f++ = {"id", DerField::kOctets, 0, {b + kAtId, kUuidBytes}};
    *f++ = {"f", DerField::kInteger, getLe32(b + kAtFlags), {}};
    *f++ = {"kv", DerField::kInteger, getLe32(b + kAtVersion), {}};
    *f++ = {"sr", DerField::kOctets, 0, {b + kAtSalt, 8}};
    const char *const none[] = {"sfa", "sfao", "mua", "sb", "sbo", "vgsg"};
    for (const char *key : none) *f++ = {key, DerField::kInteger, 0, {}};
    w.outLen = derDictionary(w.field, 12, false, w.out, sizeof(w.out));
    ++n.done;
    return w.outLen ? kOk : kNoSpace;
}

// One call whose shape was checked with tokenShape(). The answer is in w.out/w.outLen, for call 78 in w.number. The caller wipes w.
template <class E>
static inline int32_t tokenCall(E &env, TokenWork<E> &w, TokenCounts &n, const TokenRequest &r) {
    w.outLen = 0;
    if (r.selector == kCallBlobSize) {
        if (!derOctets(r.der, w.item, 1) || w.item[0].len > kMaxParams || (r.scalar[0] != kTypeToken && r.scalar[0] != kTypeVerifier)) {
            ++n.badDer;
            return kBadArgument;
        }
        w.number = kBlobBytes;
        ++n.done;
        return kOk;
    }
    if (!env.deviceKey(w.dev)) return kFailed;
    switch (r.selector) {
    case kCallNewToken: return newToken<E>(env, w, n, r);
    case kCallVerifyUser: return verifyUser<E>(env, w, n, r);
    case kCallNewVerifier: return newVerifier<E>(env, w, n, r);
    case kCallRewrapVerifier: return rewrapVerifier<E>(env, w, n, r);
    case kCallSetProtection: return setProtection<E>(env, w, n, r);
    case kCallBlobState: return blobState<E>(w, n, r);
    default: return kUnsupported;
    }
}

} // namespace opd2515_aks
