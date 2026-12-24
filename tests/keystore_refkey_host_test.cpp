// SPDX-License-Identifier: BSD-2-Clause-Patent
// Software reference keys, call 43 (Opd2515KeyStoreRefKey.h). The two blobs were computed with Python's hashlib and hmac from PR #416 of
// the OnePlus Pad 2 Pro port, not by this code. The curves are a stand-in: this test covers the DER, the blob, the rights and which
// function gets what. That corecrypto of the running kernel does the arithmetic can only be seen on the tablet.
#include <algorithm>

#include "keystore_host_env.h"
#include "../board/opd2515/package/Opd2515KeyStoreRefKey.h"

using namespace opd2515_aks;

struct Env : HostEnv {
    std::string log;
    bool fail = false;
    static uint8_t pattern(size_t i) { return static_cast<uint8_t>(i ? i * 5 + 1 : 4); }
    bool makeKey(Algorithm a, uint8_t *pair) {
        const KeySizes z = sizesOf(a);
        for (size_t i = 0; i < z.pub + z.priv; ++i) pair[i] = pattern(i);
        return !fail;
    }
    void whole(Algorithm a, const uint8_t *p, size_t from) {
        const KeySizes z = sizesOf(a);
        for (size_t i = from; i < z.pub + z.priv; ++i) assert(*p++ == pattern(i));
    }
    bool sign(Algorithm a, const uint8_t *pair, Slice digest, uint8_t *signature, size_t &length) {
        whole(a, pair, 0);
        assert(length == kMaxSignature);
        length = 70;
        std::memset(signature, digest.data[0], length);
        log += "sign ";
        return !fail;
    }
    bool agree(Algorithm a, const uint8_t *pair, Slice peer, uint8_t *secret) {
        whole(a, pair, 0);
        std::memset(secret, peer.data[0], sizesOf(a).secret);
        log += "agree ";
        return !fail;
    }
    bool encapsulate(Algorithm a, Slice peer, uint8_t *cipher, uint8_t *secret) {
        std::memset(cipher, peer.data[0], sizesOf(a).cipher);
        std::memset(secret, 0x77, 32);
        log += "encapsulate ";
        return !fail;
    }
    bool decapsulate(Algorithm a, const uint8_t *priv, Slice cipher, uint8_t *secret) {
        whole(a, priv, sizesOf(a).pub);
        std::memset(secret, cipher.data[0], 32);
        log += "decapsulate ";
        return !fail;
    }
};

static RefCounts gCounts;
static const RefRights kUser{false, true, 501}, kDaemon{false, true, 0}, kKeychain{true, false, 0}, kNobody{false, false, 0};
constexpr uint64_t kMine = 0, kDevice = static_cast<uint64_t>(-3), kSystem = static_cast<uint64_t>(-6);

struct Reply {
    int32_t rc;
    Bytes out;
};

static Reply call(Env &env, const RefRights &who, uint64_t handle, const Bytes &request) {
    std::vector<RefWork<Env>> w(1);
    const int32_t rc = refCall<Env>(env, w[0], gCounts, handle, who, slice(request));
    return {rc, rc == kOk ? Bytes(w[0].out, w[0].out + w[0].outLen) : Bytes{}};
}

static Bytes number(int64_t v) {
    Bytes b;
    int n = 1;
    while (n < 8 && (v >> (8 * n - 1)) != 0 && (v >> (8 * n - 1)) != -1) ++n;
    while (n--) b.push_back(static_cast<uint8_t>(v >> (8 * n)));
    return der(0x02, b);
}
using Entries = std::vector<std::pair<std::string, Bytes>>;
static Bytes dictionary(const Entries &entries) {
    std::vector<Bytes> all;
    Bytes body;
    for (const auto &e : entries) all.push_back(der(0x30, der(0x0c, text(e.first)) + e.second));
    std::sort(all.begin(), all.end());
    for (const Bytes &b : all) body = body + b;
    return der(0x31, body);
}
static Bytes operation(const char *op, Entries more = {}) {
    more.emplace_back("o", der(0x0c, text(op)));
    return dictionary(more);
}
static Bytes create(int64_t type, int64_t keyClass = 7) { return operation("oc", {{"kt", number(type)}, {"bc", number(keyClass)}}); }

static const Bytes kEd = octets({1, 2, 3});
static const Bytes kBlob = unhex(
    "3182013a30090c02656404030102033082012b0c02726b3182012330070c02626302010730070c026b7402010430070c026b7602010130080c03726b"
    "6f02010130170c036b69640410030a11181f262d343b424950575e656c30480c03707562044104060b10151a1f24292e33383d42474c51565b60656a"
    "6f74797e83888d92979ca1a6abb0b5babfc4c9ced3d8dde2e7ecf1f6fb00050a0f14191e23282d32373c413081980c027064048191737a81888f969d"
    "a4abb2b9c0c7ced5dc0d74f4d48a39e93718a6fbbd1a864e1bc9751eb981bfb8588ba12d0b87ab110ce0d29049b715f1e6b5c5b63e2851331d4d632a"
    "cd71f1bbfe80db41503a972b852bd395cbafac75c28019a05924cef2f52a052dda75aebb0552c155682bbb010f6ed29e44e6454218c675808ae2f168"
    "b9f4e48138cffc44f31204d594510c21dad7");

static void vectors() {
    Env env;
    const Reply r = call(env, kUser, kMine, operation("oc", {{"kt", number(4)}, {"bc", number(7)}, {"rko", number(1)}, {"ed", kEd}}));
    assert(r.rc == kOk && r.out == kBlob);
    Env again;
    const Reply big = call(again, kDaemon, kDevice, create(14, 6));
    uint8_t digest[32];
    HostEnv::Sha256 h;
    h.init();
    h.update(big.out.data(), big.out.size());
    h.final(digest);
    assert(big.out.size() == 6445 && Bytes(digest, digest + 32) == unhex("d460059bd7cddded6e20455e8bceff95855d2036e609c1044cea19cff24c2ccd"));
}

static void operations() {
    Env env;
    const Bytes digest(32, 0x11);
    assert(call(env, kUser, kMine, operation("osgn", {{"rk", kBlob}, {"d", octets(digest)}})).out == octets(Bytes(70, 0x11)));
    for (size_t n : {65u, 33u, 32u})
        assert(call(env, kUser, kMine, operation("ock", {{"rk", kBlob}, {"pub", octets(Bytes(n, 0x22))}})).out == octets(Bytes(32, 0x22)));
    assert(env.log == "sign agree agree agree ");
    for (const char *op : {"ovk", "odel"}) {
        const Reply r = call(env, kUser, kMine, operation(op, {{"rk", kBlob}}));
        assert(r.rc == kOk && r.out.empty());
    }
    const Bytes moved = call(env, kUser, kMine, operation("oskc", {{"rk", kBlob}, {"bc", number(9)}})).out;
    assert(!moved.empty() && moved != kBlob && call(env, kUser, kMine, operation("ovk", {{"rk", moved}})).rc == kOk);
    const struct { int64_t type; size_t pub, cipher; } kems[] = {{9, 1184, 1088}, {10, 1568, 1568}, {13, 1184, 1088}, {14, 1568, 1568}};
    for (const auto &k : kems) {
        env.log.clear();
        const Bytes key = call(env, kUser, kMine, create(k.type)).out;
        assert(call(env, kUser, kMine, operation("okd", {{"rk", key}, {"d", octets(Bytes(k.cipher, 0x33))}})).out == Bytes(32, 0x33));
        assert(call(env, kUser, kMine, operation("oke", {{"rk", key}, {"pub", octets(Bytes(k.pub, 0x44))}})).out ==
               dictionary({{"d", octets(Bytes(k.cipher, 0x44))}, {"ock", octets(Bytes(32, 0x77))}}));
        assert(call(env, kUser, kMine, operation("okd", {{"rk", key}, {"d", octets(Bytes(k.cipher - 1))}})).rc == kBadArgument);
        assert(call(env, kUser, kMine, operation("osgn", {{"rk", key}, {"d", octets(digest)}})).rc == kFailed);
        assert(env.log == "decapsulate encapsulate ");
    }
    for (int64_t type : {5, 7, 8}) {
        const Bytes key = call(env, kUser, kMine, create(type)).out;
        assert(call(env, kUser, kMine, operation("osgn", {{"rk", key}, {"d", octets(digest)}})).rc == kOk);
        assert(call(env, kUser, kMine, operation("okd", {{"rk", key}, {"d", octets(digest)}})).rc == kFailed);
    }
    assert(call(env, kUser, kMine, operation("osgn", {{"rk", kBlob}, {"d", octets(Bytes(129))}})).rc == kBadArgument);
    assert(call(env, kUser, kMine, operation("osgn", {{"rk", kBlob}})).rc == kBadArgument);
    assert(call(env, kUser, kMine, operation("oatt", {{"rk", kBlob}})).rc == kNoSuchMode);
    env.fail = true;
    assert(call(env, kUser, kMine, create(4)).rc == kFailed);
    assert(call(env, kUser, kMine, operation("osgn", {{"rk", kBlob}, {"d", octets(digest)}})).rc == kFailed);
}

static void owners() {
    Env env;
    const auto check = [&](const RefRights &who, uint64_t handle) { return call(env, who, handle, operation("ovk", {{"rk", kBlob}})).rc; };
    // kBlob belongs to uid 501: by every name of its own bag, and to nobody else.
    assert(check(kUser, kMine) == kOk && check(kUser, kDevice) == kOk && check(kUser, static_cast<uint64_t>(-2)) == kOk);
    assert(check(kUser, static_cast<uint64_t>(-501)) == kOk && check(kUser, 0xfffffffdull) == kOk);
    assert(check({true, true, 502}, kMine) == kFailed && check({true, true, 502}, static_cast<uint64_t>(-501)) == kFailed);
    assert(check(kDaemon, kMine) == kFailed && check(kKeychain, kSystem) == kFailed && check(kDaemon, static_cast<uint64_t>(-501)) == kFailed);
    assert(check(kNobody, kMine) == kNotEntitled && check(kUser, kSystem) == kNotPermitted);
    for (unsigned long long handle : {1ull, ~0ull, ~3ull, 0x100000000ull, 0xffffffff00000000ull})
        assert(check(kUser, handle) == kFailed);
    assert(check(kDaemon, static_cast<uint64_t>(-2)) == kFailed);
    const Bytes shared = call(env, kDaemon, kMine, create(4)).out;
    assert(call(env, kKeychain, kSystem, operation("ovk", {{"rk", shared}})).rc == kOk);
    assert(call(env, kUser, kMine, operation("ovk", {{"rk", shared}})).rc == kFailed);
}

static void refusals() {
    Env env;
    for (int64_t type : {0, 1, 2, 3, 6, 11, 12, 15, -1}) assert(call(env, kUser, kMine, create(type)).rc == kNoSuchMode);
    assert(call(env, kUser, kMine, create(4, 0)).rc == kBadArgument && call(env, kUser, kMine, create(4, 32)).rc == kBadArgument);
    assert(call(env, kUser, kMine, create(4, 20)).rc == kNotPermitted);
    assert(call(env, kUser, kMine, operation("oskc", {{"rk", kBlob}, {"bc", number(20)}})).rc == kNotPermitted);
    assert(call(env, kUser, kMine, operation("oc", {{"kt", number(4)}, {"bc", number(7)}, {"rko", number(0x40)}})).rc == kNoSuchMode);
    assert(call(env, kUser, kMine, operation("oc", {{"kt", number(4)}})).rc == kBadArgument);
    assert(call(env, kUser, kMine, operation("oc", {{"kt", number(4)}, {"kt", number(4)}, {"bc", number(7)}})).rc == kBadArgument);
    assert(call(env, kUser, kMine, operation("oc", {{"kt", number(4)}, {"bc", number(7)}, {"ed", octets(Bytes(4093))}})).rc == kBadArgument);
    assert(call(env, kUser, kMine, operation("oc", {{"kt", number(14)}, {"bc", number(7)}, {"ed", octets(Bytes(4092))}})).rc == kOk);
    // Every byte of a blob counts: its framing, its fields and the sealed key.
    for (size_t i = 0; i < kBlob.size(); ++i) {
        Bytes b = kBlob;
        b[i] ^= 1;
        assert(call(env, kUser, kMine, operation("ovk", {{"rk", b}})).rc != kOk);
    }
    for (size_t n = 0; n < kBlob.size(); n += 7) {
        const Bytes cut(kBlob.begin(), kBlob.begin() + static_cast<long>(n));
        assert(call(env, kUser, kMine, operation("ovk", {{"rk", cut}})).rc != kOk && call(env, kUser, kMine, cut).rc == kBadArgument);
    }
    // An access control list next to the key would look enforced and is not.
    const Bytes rk(kBlob.begin() + 23, kBlob.end());
    assert(rk[0] == 0x31 && dictionary({{"ed", kEd}, {"rk", rk}}) == kBlob);
    assert(call(env, kUser, kMine, operation("ovk", {{"rk", dictionary({{"ed", kEd}, {"rk", rk}, {"ad", kEd}})}})).rc == kBadArgument);
    assert(call(env, kUser, kMine, operation("ovk", {{"rk", dictionary({{"rk", rk}})}})).rc == kFailed);   // without its "ed"
    assert(call(env, kUser, kMine, operation("ovk", {{"rk", rk}})).rc == kBadArgument);
    env.key[31] ^= 1;
    assert(call(env, kUser, kMine, operation("ovk", {{"rk", kBlob}})).rc == kFailed);   // another device
}

// What SecAccessControlCreateWithFlags() puts next to a key, as the test of the reference has it (its commit c017fa07).
static void constraints() {
    Env env;
    const Bytes yes = der(0x01, {0x01}), no = der(0x01, {0x00}), presence = dictionary({{"cpo", der(0x0c, text("DeviceOwnerAuthentication"))}});
    const auto make = [&](int64_t type, const Bytes &ed) {
        return call(env, kUser, kMine, operation("oc", {{"kt", number(type)}, {"bc", number(7)}, {"ed", ed}})).rc;
    };
    const auto acl = [](const Entries &e) { return octets(dictionary({{"acl", dictionary(e)}})); };
    for (int64_t type : {4, 7, 10, 14}) {
        // Private key use and nothing else, which is CryptoKit's default; no list at all; the caller's own bytes.
        assert(make(type, acl({{"osgn", yes}, {"ock", yes}, {"okd", yes}, {"oa", yes}, {"odel", yes}})) == kOk);
        assert(make(type, acl({{"dacl", yes}})) == kOk && make(type, octets({})) == kOk && make(type, kEd) == kOk);
        assert(make(type, octets(dictionary({{"x", number(1)}}))) == kOk);
        const uint32_t before = gCounts.constrained;
        // .userPresence, .biometryAny, .applicationPassword, an operation that is switched off.
        assert(make(type, acl({{"osgn", presence}, {"ock", presence}, {"odel", yes}})) == kNoSuchMode);
        assert(make(type, acl({{"osgn", dictionary({{"cbio", dictionary({})}})}})) == kNoSuchMode);
        assert(make(type, acl({{"osgn", yes}, {"prp", yes}})) == kNoSuchMode && make(type, acl({{"osgn", no}})) == kNoSuchMode);
        // A list that cannot be read: no dictionary, there twice, cut.
        assert(make(type, octets(dictionary({{"acl", yes}}))) == kNoSuchMode);
        assert(make(type, octets(dictionary({{"acl", dictionary({})}, {"acl", dictionary({{"prp", yes}})}}))) == kNoSuchMode);
        assert(make(type, octets({0x31, 0x05, 0x30})) == kNoSuchMode && gCounts.constrained == before + 7);
        assert(make(type, dictionary({{"acl", dictionary({{"osgn", yes}})}})) == kBadArgument);
    }
}

static void integers() {
    // The shortest INTEGER, X.690 8.3.
    const struct { int64_t v; const char *der; } known[] = {{0, "00"}, {127, "7f"}, {128, "0080"}, {256, "0100"}, {-1, "ff"}, {-128, "80"},
        {-129, "ff7f"}, {0x7fffffffffffffff, "7fffffffffffffff"}, {static_cast<int64_t>(1ull << 63), "8000000000000000"}};
    for (const auto &k : known) {
        uint8_t out[9];
        const size_t n = derIntegerBytes(k.v, out);
        int64_t back = 0;
        assert(Bytes(out, out + n) == unhex(k.der) && derInteger(Slice{out, n}, back) && back == k.v);
    }
    int64_t v = 0;
    for (const char *bad : {"", "007f", "ff80", "000000000000000001"}) {
        const Bytes b = unhex(bad);
        assert(!derInteger(slice(b), v));
    }
}

int main() {
    checkHashes();
    integers();
    vectors();
    operations();
    owners();
    refusals();
    constraints();
    std::puts("PASS: key store reference keys, DER, sealing, owners, constraints and refusals");
}
