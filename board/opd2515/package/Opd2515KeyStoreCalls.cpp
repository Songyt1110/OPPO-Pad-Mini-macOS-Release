// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, NativeKeyStoreEvents contributors. All rights reserved.
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// OPPO Pad Mini (OPD2515): key store calls that need more than an answer. NativeKeyStoreEvents asks opd2515_aks_route() first; a call that
// is switched off (the default) comes back unchanged and gets the answer it always had.
//   74..78, 84, 85   SecureToken: checking and changing a password (Opd2515KeyStoreToken.h)
//   75 with context  the same check for a dialog that asks for an administrator
//   142              internal state, for holders of com.apple.keystore.info: the answer of call 17
//   sudo sysctl kern.opd2515_aks_calls=<bits>, kern.opd2515_aks_user=<rule> (Opd2515KeyStoreSwitch.h), kern.opd2515_aks_state
// Passwords and keys live in one heap block for the time of a call and are never logged.
// The kernel side follows drivers/common/platform/KeyStoreStandIn.cpp of the OnePlus Pad 2 Pro port (yzddmr6/onepluspad-2pro-macos), PR
// #294 and #415 by snwct.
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
#include <sys/kauth.h>
#include <sys/random.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

#include "Opd2515KeyStoreSwitch.h"
#include "Opd2515KeyStoreToken.h"

extern "C" size_t native_aks_device_id(uint8_t *out, size_t capacity);
extern "C" uint32_t opd2515_aks_route(uint32_t selector, IOExternalMethodArguments *args, IOReturn *rc);
extern "C" void opd2515_aks_calls_init(void);

using namespace opd2515_aks;

namespace {

constexpr uint32_t kAnswered = ~0u;   // no such call: the driver's switch leaves `rc` alone
const char kDiskKeyProperty[] = "no-effaceable-storage";

// Why a call never reached the shared code, apart from its own counters.
struct GlueCounts {
    uint32_t off, noEntitlement, noAdmin, badShape, badInput, noMemory, noRoom, noAcm, acmRefused;
};

struct State {
    lck_spin_t *lock;
    uint32_t calls;
    bool madeProperty;
    bool refusedAny;
    uint8_t refused[16];
    UserRule rule;
    TokenCounts token;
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

int sysctlState(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (!isRoot()) return EPERM;
    Text *t = static_cast<Text *>(IOMallocZeroData(sizeof(Text)));
    if (!t) return ENOMEM;
    describe(*t);
    describeToken(*t);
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
    *rc = tokenRequest(selector, args, calls);
    return kAnswered;
}

void opd2515_aks_calls_init(void) {
    if (gAks.lock) return;
    lck_grp_t *group = lck_grp_alloc_init("opd2515_aks", LCK_GRP_ATTR_NULL);
    gAks.lock = group ? lck_spin_alloc_init(group, LCK_ATTR_NULL) : nullptr;
    if (!gAks.lock) return;
    char text[kRuleText + 1] = {};
    if (PE_parse_boot_argn("opd-aks-user", text, sizeof(text)) && !setRule(text)) IOLog("OPD2515-AKS: opd-aks-user is no rule\n");
    uint32_t calls = 0;
    if (PE_parse_boot_argn("opd-aks", &calls, sizeof(calls)) && !(calls & ~static_cast<uint32_t>(kSwitchAll))) setCalls(calls);
    addSysctl(gAks.oidCalls, "opd2515_aks_calls", static_cast<int>(CTLTYPE_INT | CTLFLAG_RW), "I", sysctlCalls);
    addSysctl(gAks.oidUser, "opd2515_aks_user", static_cast<int>(CTLTYPE_STRING | CTLFLAG_RW), "A", sysctlUser);
    addSysctl(gAks.oidState, "opd2515_aks_state", static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD), "A", sysctlState);
}
