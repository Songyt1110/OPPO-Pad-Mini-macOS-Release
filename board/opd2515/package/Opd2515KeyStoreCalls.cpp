// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, NativeKeyStoreEvents contributors. All rights reserved.
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// OPPO Pad Mini (OPD2515): key store calls that need more than an answer. NativeKeyStoreEvents asks opd2515_aks_route() first; a call that
// is switched off (the default) comes back unchanged and gets the answer it always had.
//   74..78, 84, 85   SecureToken: checking and changing a password (Opd2515KeyStoreToken.h)
//   75 with context  the same check for a dialog that asks for an administrator
//   142              internal state, for holders of com.apple.keystore.info: the answer of call 17
//   43               reference keys of identityservicesd, akd and ctkd (Opd2515KeyStoreRefKey.h)
//   sudo sysctl kern.opd2515_aks_calls=<bits>, kern.opd2515_aks_user=<rule> (Opd2515KeyStoreSwitch.h), kern.opd2515_aks_state
// Passwords and keys live in one heap block for the time of a call and are never logged. The first call 43 that needs a key makes
// kInstallPath and keeps its 32 bytes in memory until the next start. It is the only file this driver writes; with call 43 off there is
// none.
// The kernel side follows drivers/common/platform/KeyStoreStandIn.cpp of the OnePlus Pad 2 Pro port (yzddmr6/onepluspad-2pro-macos), PR
// #294, #415 and #416 by snwct, and the file from their commit b2f808c3 by yzddmr6.
#include <IOKit/IOService.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/crypto/sha2.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/mount.h>
#include <sys/random.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>

#include "Opd2515KeyStoreRefKey.h"
#include "Opd2515KeyStoreSwitch.h"
#include "Opd2515KeyStoreToken.h"

extern "C" size_t native_aks_device_id(uint8_t *out, size_t capacity);
extern "C" uint32_t opd2515_aks_route(uint32_t selector, IOExternalMethodArguments *args, IOReturn *rc);
extern "C" void opd2515_aks_calls_init(void);

// Curves and KEMs of Apple's com.apple.kec.corecrypto in the same kernel collection. The kernel links two archives of its own with these
// names, so the build gives Apple's another one: opd2515_cc_<name>, from corecrypto-26C5035r.json.
extern "C" {
struct ccec_cp;
struct ccrng_state;
struct cckem_info;
const ccec_cp *opd2515_cc_ccec_cp_256(void);
const ccec_cp *opd2515_cc_ccec_cp_384(void);
ccrng_state *opd2515_cc_ccrng(int *error);
int opd2515_cc_ccec_compact_generate_key(const ccec_cp *cp, ccrng_state *rng, void *key);
void opd2515_cc_ccec_x963_export(int full, void *out, void *key);
int opd2515_cc_ccec_x963_import_priv(const ccec_cp *cp, size_t n, const void *in, void *key);
int opd2515_cc_ccec_x963_import_pub(const ccec_cp *cp, size_t n, const void *in, void *key);
int opd2515_cc_ccec_compact_import_pub(const ccec_cp *cp, size_t n, const void *in, void *key);
int opd2515_cc_ccec_sign(void *key, size_t digestBytes, const uint8_t *digest, size_t *n, void *signature, ccrng_state *rng);
int opd2515_cc_ccecdh_compute_shared_secret(void *mine, void *theirs, size_t *n, uint8_t *secret, ccrng_state *rng);
const cckem_info *opd2515_cc_cckem_kyber768(void);
const cckem_info *opd2515_cc_cckem_kyber1024(void);
const cckem_info *opd2515_cc_cckem_mlkem768(void);
const cckem_info *opd2515_cc_cckem_mlkem1024(void);
size_t opd2515_cc_cckem_sizeof_full_ctx(const cckem_info *info);
size_t opd2515_cc_cckem_sizeof_pub_ctx(const cckem_info *info);
size_t opd2515_cc_cckem_pubkey_nbytes_info(const cckem_info *info);
size_t opd2515_cc_cckem_privkey_nbytes_info(const cckem_info *info);
size_t opd2515_cc_cckem_encapsulated_key_nbytes_info(const cckem_info *info);
size_t opd2515_cc_cckem_shared_key_nbytes_info(const cckem_info *info);
void opd2515_cc_cckem_full_ctx_init(void *ctx, const cckem_info *info);
void opd2515_cc_cckem_pub_ctx_init(void *ctx, const cckem_info *info);
void *opd2515_cc_cckem_public_ctx(void *ctx);
int opd2515_cc_cckem_generate_key(void *ctx, ccrng_state *rng);
int opd2515_cc_cckem_encapsulate(const void *ctx, size_t cipherBytes, uint8_t *cipher, size_t n, uint8_t *secret, ccrng_state *rng);
int opd2515_cc_cckem_decapsulate(const void *ctx, size_t cipherBytes, const uint8_t *cipher, size_t n, uint8_t *secret);
int opd2515_cc_cckem_export_pubkey(const void *ctx, size_t *n, uint8_t *key);
int opd2515_cc_cckem_export_privkey(const void *ctx, size_t *n, uint8_t *key);
int opd2515_cc_cckem_import_pubkey(const cckem_info *info, size_t n, const uint8_t *key, void *ctx);
int opd2515_cc_cckem_import_privkey(const cckem_info *info, size_t n, const uint8_t *key, void *ctx);
}

using namespace opd2515_aks;

namespace {

constexpr uint32_t kAnswered = ~0u;   // no such call: the driver's switch leaves `rc` alone
const char kDiskKeyProperty[] = "no-effaceable-storage";
const char kInstallPath[] = "/private/var/db/opd2515-keystore-secret";

// Why a call never reached the shared code, apart from its own counters.
struct GlueCounts {
    uint32_t off, noEntitlement, noAdmin, badShape, badInput, noMemory, noRoom, noAcm, acmRefused, noRandom, badSizes;
};

struct State {
    lck_spin_t *lock;
    IOLock *installLock;   // for the two below; it is held while the file is read
    bool haveInstall;
    uint8_t install[kInstallBytes];
    uint32_t calls;
    bool madeProperty;
    bool refusedAny;
    uint8_t refused[16];
    UserRule rule;
    TokenCounts token;
    RefCounts ref;
    GlueCounts glue;
    struct sysctl_oid oidCalls, oidUser, oidState;
} gAks;

void bump(uint32_t &counter) { __atomic_fetch_add(&counter, 1u, __ATOMIC_RELAXED); }

template <class C>
void addCounts(C &total, const C &one) {
    static_assert(sizeof(C) % sizeof(uint32_t) == 0, "counters only");
    uint32_t *to = reinterpret_cast<uint32_t *>(&total);
    const uint32_t *from = reinterpret_cast<const uint32_t *>(&one);
    for (size_t i = 0; i < sizeof(C) / sizeof(uint32_t); ++i)
        if (from[i]) __atomic_fetch_add(&to[i], from[i], __ATOMIC_RELAXED);
}

struct Hash256 {
    SHA256_CTX c;
    void init() { SHA256_Init(&c); }
    void update(const void *p, size_t n) { SHA256_Update(&c, p, n); }
    void final(uint8_t *out) { SHA256_Final(out, &c); }
};
struct Hash512 {
    SHA512_CTX c;
    void init() { SHA512_Init(&c); }
    void update(const void *p, size_t n) { SHA512_Update(&c, p, n); }
    void final(uint8_t *out) { SHA512_Final(out, &c); }
};

bool entitled(const char *name) {
    OSObject *value = IOUserClient::copyClientEntitlement(current_task(), name);
    const bool yes = value == kOSBooleanTrue;
    OSSafeReleaseNULL(value);
    return yes;
}

// A zeroed heap block that is wiped before it goes back.
struct Secret {
    uint8_t *data = nullptr;
    size_t size = 0;
    ~Secret() {
        if (!data) return;
        wipe(data, size);
        IOFreeData(data, size);
    }
    bool alloc(size_t n) {
        data = static_cast<uint8_t *>(IOMallocZeroData(n));
        size = data ? n : 0;
        return data != nullptr;
    }
};

// kInstallPath in the kernel's context: no sandbox of the caller applies.
struct InstallFile {
    static constexpr int kMode = FREAD | FWRITE;
    vfs_context_t ctx = vfs_context_kernel();
    vnode_t vp = NULLVP;

    ~InstallFile() {
        if (vp) vnode_close(vp, kMode, ctx);
    }
    // Fails while the Data volume is not mounted; the next call tries again.
    bool open() { return !vnode_open(kInstallPath, kMode | O_CREAT, 0600, VNODE_LOOKUP_NOFOLLOW, &vp, ctx); }
    OPD_AKS_CALL bool facts(SecretFile &s) {
        struct vnode_attr va;
        VATTR_INIT(&va);
        VATTR_WANTED(&va, va_uid);
        VATTR_WANTED(&va, va_mode);
        VATTR_WANTED(&va, va_data_size);
        if (vnode_getattr(vp, &va, ctx) || !VATTR_IS_SUPPORTED(&va, va_uid) || !VATTR_IS_SUPPORTED(&va, va_mode) ||
            !VATTR_IS_SUPPORTED(&va, va_data_size)) return false;
        s = {vnode_isreg(vp) != 0, va.va_uid, va.va_mode, va.va_data_size};
        return true;
    }
    OPD_AKS_CALL bool move(enum uio_rw way, uint8_t *data, size_t n) {
        int left = 0;
        return !vn_rdwr(way, vp, reinterpret_cast<caddr_t>(data), static_cast<int>(n), 0, UIO_SYSSPACE, IO_NOAUTH,
                        vfs_context_ucred(ctx), &left, vfs_context_proc(ctx)) && !left;
    }
    bool read(uint8_t *out, size_t n) { return move(UIO_READ, out, n); }
    bool write(const uint8_t *in, size_t n) { return move(UIO_WRITE, const_cast<uint8_t *>(in), n) && !VNOP_FSYNC(vp, MNT_WAIT, ctx); }
    void random(void *out, size_t n) { read_random(out, static_cast<unsigned int>(n)); }
};

struct Env {
    using Sha256 = Hash256;
    using Sha512 = Hash512;

    // The key that the driver's calls 10 and 11 use as well.
    OPD_AKS_CALL bool deviceKey(uint8_t out[32]) {
        uint8_t id[64];
        const size_t n = native_aks_device_id(id, sizeof(id));
        if (!n) return false;
        Hash256 h;
        h.init();
        h.update("UniXNU AppleKeyStore v1", 23);
        h.update(id, n);
        h.final(out);
        wipe(id, sizeof(id));
        return true;
    }
    void random(void *out, size_t n) { read_random(out, static_cast<unsigned int>(n)); }

    OPD_AKS_CALL bool installSecret(uint8_t out[kInstallBytes]) {
        IOLockLock(gAks.installLock);
        if (!gAks.haveInstall) {
            InstallFile f;
            gAks.haveInstall = f.open() && loadSecret(f, gAks.install);
        }
        const bool have = gAks.haveInstall;
        if (have) memcpy(out, gAks.install, kInstallBytes);
        IOLockUnlock(gAks.installLock);
        return have;
    }

    bool mayHoldToken(const uint8_t user[16]) {
        lck_spin_lock(gAks.lock);
        const bool yes = ruleAllows(gAks.rule, user);
        if (!yes) {
            memcpy(gAks.refused, user, sizeof(gAks.refused));
            gAks.refusedAny = true;
        }
        lck_spin_unlock(gAks.lock);
        return yes;
    }

    int32_t addCredential(const uint8_t *frame, size_t n);

    bool makeKey(Algorithm a, uint8_t *pair);
    bool sign(Algorithm a, const uint8_t *pair, Slice digest, uint8_t *signature, size_t &length);
    bool agree(Algorithm a, const uint8_t *pair, Slice peer, uint8_t *secret);
    bool encapsulate(Algorithm a, Slice peer, uint8_t *cipher, uint8_t *secret);
    bool decapsulate(Algorithm a, const uint8_t *priv, Slice cipher, uint8_t *secret);
};

// What AppleCredentialManager's performCommandV3 takes as its last argument. -2 is the kernel; without it the credential is refused.
struct __attribute__((packed)) AcmCaller {
    int32_t pid;
    uint64_t task;
    uint8_t command;
    uint8_t reserved[19];
};
static_assert(sizeof(AcmCaller) == 32, "size read by performCommandGated");

OPD_AKS_CALL IOService *findAcm() {
    OSDictionary *matching = IOService::serviceMatching("AppleCredentialManager");
    OSIterator *it = matching ? IOService::getMatchingServices(matching) : nullptr;
    OSSafeReleaseNULL(matching);
    IOService *acm = it ? OSDynamicCast(IOService, it->getNextObject()) : nullptr;
    if (acm) acm->retain();
    OSSafeReleaseNULL(it);
    return acm;
}

OPD_AKS_CALL int32_t Env::addCredential(const uint8_t *frame, size_t n) {
    IOService *acm = findAcm();
    if (!acm) { bump(gAks.glue.noAcm); return kFailed; }
    IOReturn rc = kIOReturnNoMemory;
    if (IOMemoryDescriptor *d = IOMemoryDescriptor::withAddress(const_cast<uint8_t *>(frame), n, kIODirectionOut)) {
        AcmCaller caller{-2, 0, 5, {}};
        uint32_t outLength = 0;
        rc = acm->callPlatformFunction("performCommandV3", true, d, nullptr, &outLength, &caller);
        d->release();
    }
    acm->release();
    if (rc == kIOReturnSuccess) return kOk;
    bump(gAks.glue.acmRefused);
    return kFailed;
}

size_t outputRoom(const IOExternalMethodArguments *a) {
    return a->structureOutputDescriptor ? static_cast<size_t>(a->structureOutputDescriptor->getLength())
                                        : a->structureOutput ? a->structureOutputSize : 0;
}

OPD_AKS_CALL IOReturn writeAnswer(IOExternalMethodArguments *a, const uint8_t *data, size_t n) {
    if (n > outputRoom(a)) { bump(gAks.glue.noRoom); return kNoSpace; }
    if (IOMemoryDescriptor *d = a->structureOutputDescriptor) {
        if (n) {
            const IOReturn rc = d->prepare();
            if (rc != kIOReturnSuccess) return rc;
            const IOByteCount wrote = d->writeBytes(0, data, n);
            d->complete();
            if (wrote != n) return kIOReturnVMError;
        }
        a->structureOutputDescriptorSize = static_cast<uint32_t>(n);
        return kIOReturnSuccess;
    }
    if (n) memcpy(a->structureOutput, data, n);
    a->structureOutputSize = static_cast<uint32_t>(n);
    return kIOReturnSuccess;
}

// The structure input, copied once: what is checked is what is used.
OPD_AKS_CALL IOReturn readInput(const IOExternalMethodArguments *a, Secret &in, size_t most) {
    IOMemoryDescriptor *d = a->structureInputDescriptor;
    const size_t n = d ? static_cast<size_t>(d->getLength()) : a->structureInputSize;
    if (!n || n > most || (!d && !a->structureInput)) return kIOReturnBadArgument;
    if (!in.alloc(n)) return kIOReturnNoMemory;
    if (!d) {
        memcpy(in.data, a->structureInput, n);
        return kIOReturnSuccess;
    }
    const IOReturn rc = d->prepare();
    if (rc != kIOReturnSuccess) return rc;
    const IOByteCount got = d->readBytes(0, in.data, n);
    d->complete();
    return got == n ? kIOReturnSuccess : kIOReturnVMError;
}

OPD_AKS_CALL IOReturn readUser(uint64_t address, uint64_t n, Secret &in, size_t most) {
    if (!n || n > most) return kIOReturnBadArgument;
    if (!in.alloc(static_cast<size_t>(n))) return kIOReturnNoMemory;
    return copyin(static_cast<user_addr_t>(address), in.data, static_cast<size_t>(n)) ? kIOReturnBadArgument : kIOReturnSuccess;
}

OPD_AKS_CALL IOReturn tokenRights(uint32_t selector, const IOExternalMethodArguments *a) {
    if (!entitled("com.apple.keystore.filevault")) { bump(gAks.glue.noEntitlement); return kNotEntitled; }
    if (IOUserClient::clientHasPrivilege(current_task(), kIOClientPrivilegeAdministrator) != kIOReturnSuccess) {
        bump(gAks.glue.noAdmin);
        return kNotPermitted;
    }
    if (selector == kCallVerifyUser && a->scalarInput[2] & kVerifyOtherDomain && !entitled("com.apple.keystore.domain.select")) {
        bump(gAks.glue.noEntitlement);
        return kNotEntitled;
    }
    return kIOReturnSuccess;
}

OPD_AKS_CALL IOReturn tokenRequest(uint32_t selector, IOExternalMethodArguments *a, uint32_t calls) {
    TokenShape shape{};
    if (!tokenShape(selector, shape) || a->scalarInputCount != shape.scalars || a->scalarOutputCount != shape.results ||
        (shape.scalars && !a->scalarInput) || (shape.results && !a->scalarOutput)) {
        bump(gAks.glue.badShape);
        return kIOReturnBadArgument;
    }
    IOReturn rc = tokenRights(selector, a);
    if (rc != kIOReturnSuccess) return rc;
    Secret in, work;
    rc = shape.addressAt < 0 ? readInput(a, in, kMaxTokenDer)
                             : readUser(a->scalarInput[shape.addressAt], a->scalarInput[shape.addressAt + 1], in, kMaxTokenDer);
    if (rc != kIOReturnSuccess) { bump(gAks.glue.badInput); return rc; }
    if (!work.alloc(sizeof(TokenWork<Env>))) { bump(gAks.glue.noMemory); return kIOReturnNoMemory; }
    TokenWork<Env> &w = *reinterpret_cast<TokenWork<Env> *>(work.data);
    TokenRequest r{selector, {}, {in.data, in.size}, outputRoom(a), (calls & kSwitchProofs) != 0};
    for (uint32_t i = 0; i < shape.scalars; ++i) r.scalar[i] = a->scalarInput[i];
    TokenCounts n{};
    Env env;
    rc = tokenCall<Env>(env, w, n, r);
    addCounts(gAks.token, n);
    if (rc != kIOReturnSuccess) return rc;
    if (!shape.results) return writeAnswer(a, w.out, w.outLen);
    a->scalarOutput[0] = w.number;
    return kIOReturnSuccess;
}

// ---- the arithmetic of call 43 ---------------------------------------------------------------------------------------------------

constexpr size_t kCurveContext = 512;      // ccec_full_ctx of P-384 needs 208
constexpr size_t kMostKemContext = 32768;

ccrng_state *randomSource() {
    int err = 0;
    ccrng_state *rng = opd2515_cc_ccrng(&err);
    if (rng && !err) return rng;
    bump(gAks.glue.noRandom);
    return nullptr;
}

const ccec_cp *curveOf(Algorithm a) { return a == Algorithm::kP256 ? opd2515_cc_ccec_cp_256() : opd2515_cc_ccec_cp_384(); }

// Null when corecrypto's sizes are not those of FIPS 203 that the shared code works with.
OPD_AKS_CALL const cckem_info *kemOf(Algorithm a) {
    const cckem_info *i = a == Algorithm::kKyber768 ? opd2515_cc_cckem_kyber768() : a == Algorithm::kKyber1024 ? opd2515_cc_cckem_kyber1024()
                        : a == Algorithm::kMlKem768 ? opd2515_cc_cckem_mlkem768() : a == Algorithm::kMlKem1024 ? opd2515_cc_cckem_mlkem1024()
                                                                                                                : nullptr;
    const KeySizes z = sizesOf(a);
    if (i && opd2515_cc_cckem_pubkey_nbytes_info(i) == z.pub && opd2515_cc_cckem_privkey_nbytes_info(i) == z.priv &&
        opd2515_cc_cckem_encapsulated_key_nbytes_info(i) == z.cipher && opd2515_cc_cckem_shared_key_nbytes_info(i) == z.secret &&
        opd2515_cc_cckem_sizeof_full_ctx(i) <= kMostKemContext && opd2515_cc_cckem_sizeof_pub_ctx(i) <= kMostKemContext) return i;
    bump(gAks.glue.badSizes);
    return nullptr;
}

OPD_AKS_CALL bool makeKemKey(Algorithm a, uint8_t *pair, ccrng_state *rng) {
    const cckem_info *info = kemOf(a);
    const KeySizes z = sizesOf(a);
    size_t pub = z.pub, priv = z.priv;
    Secret ctx;
    if (!info || !ctx.alloc(opd2515_cc_cckem_sizeof_full_ctx(info))) return false;
    opd2515_cc_cckem_full_ctx_init(ctx.data, info);
    return !opd2515_cc_cckem_generate_key(ctx.data, rng) &&
           !opd2515_cc_cckem_export_pubkey(opd2515_cc_cckem_public_ctx(ctx.data), &pub, pair) && pub == z.pub &&
           !opd2515_cc_cckem_export_privkey(ctx.data, &priv, pair + z.pub) && priv == z.priv;
}

OPD_AKS_CALL bool Env::makeKey(Algorithm a, uint8_t *pair) {
    ccrng_state *rng = randomSource();
    if (!rng) return false;
    if (!sizesOf(a).curve) return makeKemKey(a, pair, rng);
    Secret ctx;
    if (!ctx.alloc(kCurveContext) || opd2515_cc_ccec_compact_generate_key(curveOf(a), rng, ctx.data)) return false;
    opd2515_cc_ccec_x963_export(1, pair, ctx.data);   // 04 | x | y | k, tells of no error
    return pair[0] == 0x04;
}

OPD_AKS_CALL bool Env::sign(Algorithm a, const uint8_t *pair, Slice digest, uint8_t *signature, size_t &length) {
    ccrng_state *rng = randomSource();
    const KeySizes z = sizesOf(a);
    Secret ctx;
    return rng && ctx.alloc(kCurveContext) && !opd2515_cc_ccec_x963_import_priv(curveOf(a), z.pub + z.priv, pair, ctx.data) &&
           !opd2515_cc_ccec_sign(ctx.data, digest.len, digest.data, &length, signature, rng);
}

OPD_AKS_CALL bool Env::agree(Algorithm a, const uint8_t *pair, Slice peer, uint8_t *secret) {
    ccrng_state *rng = randomSource();
    const KeySizes z = sizesOf(a);
    size_t n = z.secret;
    Secret mine, theirs;
    if (!rng || !mine.alloc(kCurveContext) || !theirs.alloc(kCurveContext)) return false;
    const int err = peer.len == z.priv ? opd2515_cc_ccec_compact_import_pub(curveOf(a), peer.len, peer.data, theirs.data)
                                       : opd2515_cc_ccec_x963_import_pub(curveOf(a), peer.len, peer.data, theirs.data);
    return !err && !opd2515_cc_ccec_x963_import_priv(curveOf(a), z.pub + z.priv, pair, mine.data) &&
           !opd2515_cc_ccecdh_compute_shared_secret(mine.data, theirs.data, &n, secret, rng) && n == z.secret;
}

OPD_AKS_CALL bool Env::encapsulate(Algorithm a, Slice peer, uint8_t *cipher, uint8_t *secret) {
    ccrng_state *rng = randomSource();
    const cckem_info *info = kemOf(a);
    const KeySizes z = sizesOf(a);
    Secret ctx;
    if (!rng || !info || !ctx.alloc(opd2515_cc_cckem_sizeof_pub_ctx(info))) return false;
    opd2515_cc_cckem_pub_ctx_init(ctx.data, info);
    return !opd2515_cc_cckem_import_pubkey(info, peer.len, peer.data, ctx.data) &&
           !opd2515_cc_cckem_encapsulate(ctx.data, z.cipher, cipher, z.secret, secret, rng);
}

OPD_AKS_CALL bool Env::decapsulate(Algorithm a, const uint8_t *priv, Slice cipher, uint8_t *secret) {
    const cckem_info *info = kemOf(a);
    const KeySizes z = sizesOf(a);
    Secret ctx;
    if (!info || !ctx.alloc(opd2515_cc_cckem_sizeof_full_ctx(info))) return false;
    opd2515_cc_cckem_full_ctx_init(ctx.data, info);
    return !opd2515_cc_cckem_import_privkey(info, z.priv, priv, ctx.data) &&
           !opd2515_cc_cckem_decapsulate(ctx.data, cipher.len, cipher.data, z.secret, secret);
}

OPD_AKS_CALL IOReturn refRequest(IOExternalMethodArguments *a) {
    if (a->scalarInputCount != 1 || !a->scalarInput || a->scalarOutputCount != 0) {
        bump(gAks.glue.badShape);
        return kIOReturnBadArgument;
    }
    const RefRights who{entitled("com.apple.keystore.access-keychain-keys"), entitled("com.apple.keystore.sik.access"),
                        static_cast<uint32_t>(kauth_cred_getuid(kauth_cred_get()))};
    Secret in, work;
    IOReturn rc = readInput(a, in, kMaxRefDer);
    if (rc != kIOReturnSuccess) { bump(gAks.glue.badInput); return rc; }
    if (!work.alloc(sizeof(RefWork<Env>))) { bump(gAks.glue.noMemory); return kIOReturnNoMemory; }
    RefWork<Env> &w = *reinterpret_cast<RefWork<Env> *>(work.data);
    RefCounts n{};
    Env env;
    rc = refCall<Env>(env, w, n, a->scalarInput[0], who, Slice{in.data, in.size});
    addCounts(gAks.ref, n);
    return rc == kIOReturnSuccess ? writeAnswer(a, w.out, w.outLen) : rc;
}

IORegistryEntry *defaultsNode() { return IORegistryEntry::fromPath("/defaults", gIODTPlane); }

// apfs.kext wraps the container's key bag with a key from effaceable storage, which this tablet does not have, unless this property is
// there; it looks every time and keeps the key it got until the next start. The property stays until then as well: taking it away
// under a mounted container could only make a key bag unreadable that was written with it.
OPD_AKS_CALL void setDiskKey() {
    IORegistryEntry *node = defaultsNode();
    if (!node) return;
    if (!node->getProperty(kDiskKeyProperty)) {
        uint32_t one = 1;
        gAks.madeProperty = node->setProperty(kDiskKeyProperty, &one, sizeof(one));
    }
    node->release();
}

void setCalls(uint32_t calls) {
    if (calls & (kSwitchTokens | kSwitchDiskKey)) setDiskKey();
    if (__atomic_exchange_n(&gAks.calls, calls, __ATOMIC_ACQ_REL) != calls) IOLog("OPD2515-AKS: calls %u\n", calls);
}

bool setRule(const char *text) {
    UserRule rule{};
    if (!parseRule(text, rule)) return false;
    lck_spin_lock(gAks.lock);
    gAks.rule = rule;
    lck_spin_unlock(gAks.lock);
    return true;
}

bool isRoot() { return kauth_cred_issuser(kauth_cred_get()); }

int sysctlCalls(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    int32_t value = static_cast<int32_t>(__atomic_load_n(&gAks.calls, __ATOMIC_ACQUIRE));
    const int err = sysctl_io_number(req, value, sizeof(value), &value, nullptr);
    if (err || req->newptr == USER_ADDR_NULL) return err;
    if (!isRoot()) return EPERM;
    if (value < 0 || static_cast<uint32_t>(value) & ~static_cast<uint32_t>(kSwitchAll)) return EINVAL;
    setCalls(static_cast<uint32_t>(value));
    return 0;
}

int sysctlUser(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (!isRoot()) return EPERM;
    char text[kRuleText + 1] = {};
    lck_spin_lock(gAks.lock);
    const UserRule rule = gAks.rule;
    lck_spin_unlock(gAks.lock);
    formatRule(rule, text);
    int err = SYSCTL_OUT(req, text, textLength(text) + 1);
    if (err || req->newptr == USER_ADDR_NULL) return err;
    if (req->newlen >= sizeof(text)) return EINVAL;
    memset(text, 0, sizeof(text));
    err = SYSCTL_IN(req, text, req->newlen);
    if (err) return err;
    return setRule(text) ? 0 : EINVAL;
}

struct Text {
    char data[1024];
    size_t n;
    OPD_AKS_CALL void add(const char *name, uint32_t v) {
        n += static_cast<size_t>(scnprintf(data + n, sizeof(data) - n, " %s=%u", name, v));
    }
    OPD_AKS_CALL void add(const char *words) { n += static_cast<size_t>(scnprintf(data + n, sizeof(data) - n, "%s", words)); }
};

OPD_AKS_CALL void describe(Text &t) {
    char user[37] = "none";
    lck_spin_lock(gAks.lock);
    const bool any = gAks.refusedAny;
    uint8_t id[16];
    memcpy(id, gAks.refused, sizeof(id));
    lck_spin_unlock(gAks.lock);
    if (any) formatUuid(id, user);
    bool property = false;
    if (IORegistryEntry *node = defaultsNode()) {
        property = node->getProperty(kDiskKeyProperty) != nullptr;
        node->release();
    }
    t.add("calls", __atomic_load_n(&gAks.calls, __ATOMIC_ACQUIRE));
    t.add("disk_key", property);
    t.add("disk_key_ours", gAks.madeProperty);
    t.add(" refused_user=");
    t.add(user);
    const GlueCounts &g = gAks.glue;
    t.add("\noff:");
    t.add("calls", g.off);
    t.add("\nrefused:");
    t.add("entitlement", g.noEntitlement);
    t.add("admin", g.noAdmin);
    t.add("shape", g.badShape);
    t.add("input", g.badInput);
    t.add("memory", g.noMemory);
    t.add("room", g.noRoom);
    t.add("no_acm", g.noAcm);
    t.add("acm", g.acmRefused);
    t.add("random", g.noRandom);
    t.add("sizes", g.badSizes);
}

OPD_AKS_CALL void describeToken(Text &t) {
    const TokenCounts &c = gAks.token;
    t.add("\ntoken:");
    t.add("done", c.done);
    t.add("proofs", c.proofs);
    t.add("wrong_password", c.wrongPassword);
    t.add("user", c.refusedUser);
    t.add("proof_off", c.refusedProof);
    t.add("proof_failed", c.failedProof);
    t.add("der", c.badDer);
    t.add("blob", c.badBlob);
    t.add("room", c.noRoom);
    t.add("mode", c.unknownMode);
}

OPD_AKS_CALL void describeRef(Text &t) {
    const RefCounts &c = gAks.ref;
    t.add("\nref_key:");
    t.add("done", c.done);
    t.add("entitlement", c.noRight);
    t.add("scope", c.badScope);
    t.add("der", c.badDer);
    t.add("constraint", c.constrained);
    t.add("type", c.badKeyType);
    t.add("class", c.badClass);
    t.add("blob", c.badBlob);
    t.add("mac", c.badMac);
    t.add("crypto", c.cryptoFailed);
    t.add("secret", c.noSecret);
    t.add("room", c.noRoom);
    t.add("op", c.unknownOp);
}

int sysctlState(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (!isRoot()) return EPERM;
    Text *t = static_cast<Text *>(IOMallocZeroData(sizeof(Text)));
    if (!t) return ENOMEM;
    describe(*t);
    describeToken(*t);
    describeRef(*t);
    const int err = SYSCTL_OUT(req, t->data, t->n + 1);
    IOFreeData(t, sizeof(Text));
    return err;
}

using Handler = int (*)(struct sysctl_oid *, void *, int, struct sysctl_req *);

void addSysctl(struct sysctl_oid &oid, const char *name, int kind, const char *fmt, Handler handler) {
    oid.oid_parent = &sysctl__kern_children;
    oid.oid_number = OID_AUTO;
    oid.oid_kind = static_cast<int>(static_cast<uint32_t>(kind) | CTLFLAG_LOCKED | CTLFLAG_OID2);
    oid.oid_name = name;
    oid.oid_handler = handler;
    oid.oid_fmt = fmt;
    oid.oid_descr = "OPD2515 software key store";
    oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&oid);
}

} // namespace

// Which call the driver should answer: `selector`, another one, or none because `rc` has the result.
uint32_t opd2515_aks_route(uint32_t selector, IOExternalMethodArguments *args, IOReturn *rc) {
    const uint32_t needs = switchOf(selector);
    if (!needs) return selector;
    const uint32_t calls = __atomic_load_n(&gAks.calls, __ATOMIC_ACQUIRE);
    if (!(calls & needs)) { bump(gAks.glue.off); return selector; }
    if (selector == kCallInternalState) {
        if (!entitled("com.apple.keystore.info")) { bump(gAks.glue.noEntitlement); *rc = kNotEntitled; return kAnswered; }
        if (args->scalarInputCount != 1 || !args->scalarInput) { bump(gAks.glue.badShape); *rc = kIOReturnBadArgument; return kAnswered; }
        return kCallExtendedState;
    }
    *rc = selector == kCallRefKey ? refRequest(args) : tokenRequest(selector, args, calls);
    return kAnswered;
}

void opd2515_aks_calls_init(void) {
    if (gAks.lock) return;
    lck_grp_t *group = lck_grp_alloc_init("opd2515_aks", LCK_GRP_ATTR_NULL);
    gAks.installLock = IOLockAlloc();
    gAks.lock = group && gAks.installLock ? lck_spin_alloc_init(group, LCK_ATTR_NULL) : nullptr;
    if (!gAks.lock) return;
    char text[kRuleText + 1] = {};
    if (PE_parse_boot_argn("opd-aks-user", text, sizeof(text)) && !setRule(text)) IOLog("OPD2515-AKS: opd-aks-user is no rule\n");
    uint32_t calls = 0;
    if (PE_parse_boot_argn("opd-aks", &calls, sizeof(calls)) && !(calls & ~static_cast<uint32_t>(kSwitchAll))) setCalls(calls);
    addSysctl(gAks.oidCalls, "opd2515_aks_calls", static_cast<int>(CTLTYPE_INT | CTLFLAG_RW), "I", sysctlCalls);
    addSysctl(gAks.oidUser, "opd2515_aks_user", static_cast<int>(CTLTYPE_STRING | CTLFLAG_RW), "A", sysctlUser);
    addSysctl(gAks.oidState, "opd2515_aks_state", static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD), "A", sysctlState);
}
