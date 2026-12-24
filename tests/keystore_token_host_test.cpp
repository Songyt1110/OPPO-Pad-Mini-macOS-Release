// SPDX-License-Identifier: BSD-2-Clause-Patent
// Software SecureToken (Opd2515KeyStoreToken.h) and its switches (Opd2515KeyStoreSwitch.h).
// The four blobs were computed with Python's hashlib and hmac from the layout in the header's comment, not by this code. The proofs
// for AppleCredentialManager are the frames of PR #415 of the OnePlus Pad 2 Pro port, with the user's UUID in the field that
// AppleCredentialManager of 26C5035r reads as the user's. The order of the calls is opendirectoryd's.
#include "keystore_host_env.h"
#include "../board/opd2515/package/Opd2515KeyStoreSwitch.h"
#include "../board/opd2515/package/Opd2515KeyStoreToken.h"

using namespace opd2515_aks;

struct Env : HostEnv {
    std::vector<Bytes> frames;
    int32_t acm = 0;
    size_t acmFailsAt = 0;
    UserRule rule{UserRule::kAll, {}};
    bool mayHoldToken(const uint8_t user[16]) { return ruleAllows(rule, user); }
    int32_t addCredential(const uint8_t *f, size_t n) {
        frames.emplace_back(f, f + n);
        return acmFailsAt == frames.size() ? acm : 0;
    }
};

static const Bytes kUser = counted(0xa0, 16), kToken = counted(0xb0, 16), kVolume = counted(0xc0, 24), kContext = counted(0xd0, 16);
static const Bytes kPassword = text("correct horse"), kNone;

static const Bytes kVerifier = unhex(
    "45465631020000000000000001000000a0a1a2a3a4a5a6a7a8a9aaabacadaeafe3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0"
    "a7aeb5bc8b94a9320d1d3b857ce4d11a28f9e0477eba5833f974d5db8394b86a7504b07342535aedb6fdd483c1d22db978295ac1335e9e46ecb1dea1"
    "d8d57817d2aed8ff");
static const Bytes kUnbound = unhex(
    "45465431010000000000000801000000b0b1b2b3b4b5b6b7b8b9babbbcbdbebfe3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0"
    "a7aeb5bccbf5f38b8309e95e4325fe026bfea02d239213383832d8ed2eafe78e98ef4b5208d4ca5a9bfa54130d0c310dcefa0d402ec3212f8f35326d"
    "20a5a01d58f25a9e");
static const Bytes kBound = unhex(
    "45465431010000000000000001000000b0b1b2b3b4b5b6b7b8b9babbbcbdbebfe3eaf1f8ff060d141b222930373e454c030a11181f262d343b424950"
    "575e656c193041186f229dcbcbe1aafd5c7a8ee0029bc6d5d790e0863a794d683225e6029f3fc7bdd2d7e57abb6a090184534e0158e0a12ea2f11739"
    "0e272493c35714b8");
static const Bytes kRewrapped = unhex(
    "45465631020000000000000001000000a0a1a2a3a4a5a6a7a8a9aaabacadaeaf030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0"
    "c7ced5dc28d4896b909dc250254759da6d7d6211f9a0f3bb19d567f3ed761c3024231b4f347567d62b328b48b9cf8616776f90b481980ed0cedd6f78"
    "a0d8ae180a945a10");

struct Reply {
    int32_t rc;
    Bytes out;
    uint64_t number;
};

static TokenCounts gCounts;

static Reply call(Env &env, uint32_t selector, const Bytes &in, std::vector<uint64_t> scalars = {}, bool proofs = true, size_t room = 4096) {
    TokenWork<Env> w{};
    TokenRequest r{selector, {0, 0, 0, 0}, slice(in), room, proofs};
    for (size_t i = 0; i < scalars.size(); ++i) r.scalar[i] = scalars[i];
    const int32_t rc = tokenCall<Env>(env, w, gCounts, r);
    return {rc, rc == kOk ? Bytes(w.out, w.out + w.outLen) : Bytes{}, w.number};
}

static Bytes changed(Bytes b, size_t at) {
    b[at] ^= 1;
    return b;
}

static void vectors() {
    Env env;
    assert(call(env, 78, sequence({kVolume}), {2}).number == 128 && call(env, 78, sequence({kNone}), {1}).number == 128);
    assert(call(env, 78, sequence({kVolume}), {3}).rc == kBadArgument && call(env, 78, sequence({Bytes(25)}), {1}).rc == kBadArgument);
    assert(call(env, 76, sequence({kVolume, kPassword, kUser})).out == sequence({kVerifier}));
    env.drawn = 0;
    assert(call(env, 74, sequence({kVolume, kNone, kNone, kToken})).out == sequence({kUnbound}));
    env.drawn = 0;
    assert(call(env, 84, sequence({kVolume, kPassword, kVerifier, kUnbound}), {3, 0}).out == sequence({kBound}));
    env.drawn = 0;
    assert(call(env, 77, sequence({kVolume, kPassword, kVerifier, kUser, text("new one")})).out == sequence({kRewrapped}));
    const Reply ok = call(env, 75, sequence({kVolume, kPassword, kVerifier, kBound, kNone}));
    assert(ok.rc == kOk && ok.out == (Bytes{0x30, 0x00}) && env.frames.empty());
    // After the change of password: the new one opens the token, the old one does not.
    assert(call(env, 75, sequence({kVolume, text("new one"), kRewrapped, kBound, kNone})).rc == kOk);
    assert(call(env, 75, sequence({kVolume, kPassword, kRewrapped, kBound, kNone})).rc == kWrongPassword);
    // A bound token straight away: call 74 with a verifier.
    const Reply direct = call(env, 74, sequence({kVolume, kPassword, kVerifier, kToken}));
    const Bytes token(direct.out.end() - 128, direct.out.end());
    assert(direct.rc == kOk && call(env, 75, sequence({kVolume, kPassword, kVerifier, token, kNone})).rc == kOk);
}

static void state() {
    Env env;
    const auto entry = [](const char *key, const Bytes &value) { return der(0x30, der(0x0c, text(key)) + value); };
    const auto number = [](uint32_t v) { return v < 128 ? der(0x02, Bytes{static_cast<uint8_t>(v)}) : der(0x02, Bytes{8, 0, 0, 0}); };
    const auto dictionary = [&](uint32_t type, uint32_t flags, const Bytes &blob) {
        Bytes b = entry("kt", number(type)) + entry("kid", octets(Bytes(&blob[32], &blob[48]))) +
                  entry("id", octets(Bytes(&blob[16], &blob[32]))) + entry("f", number(flags)) + entry("kv", number(1)) +
                  entry("sr", octets(Bytes(&blob[48], &blob[56])));
        for (const char *k : {"sfa", "sfao", "mua", "sb", "sbo", "vgsg"}) b = b + entry(k, number(0));
        return der(0x31, b);
    };
    assert(call(env, 85, sequence({kVolume, kVerifier})).out == dictionary(2, 0, kVerifier));
    assert(call(env, 85, sequence({kVolume, kUnbound})).out == dictionary(1, 1u << 27, kUnbound));
    assert(call(env, 85, sequence({kVolume, kBound})).out == dictionary(1, 0, kBound));
    assert(call(env, 85, sequence({kVolume, changed(kBound, 20)})).rc == kFailed && call(env, 85, sequence({kVolume})).rc == kBadArgument);
}

static void refusals() {
    Env env;
    const auto verify = [&](const Bytes &password, const Bytes &verifier, const Bytes &token) {
        return call(env, 75, sequence({kVolume, password, verifier, token, kContext})).rc;
    };
    assert(verify(text("correct horsf"), kVerifier, kBound) == kWrongPassword && verify(kNone, kVerifier, kBound) == kWrongPassword);
    // One changed bit anywhere, another device, the wrong kind of blob.
    for (size_t i = 0; i < 128; ++i) {
        assert(call(env, 85, sequence({kVolume, changed(kVerifier, i)})).rc == kFailed);
        assert(call(env, 85, sequence({kVolume, changed(kUnbound, i)})).rc == kFailed);
    }
    assert(verify(kPassword, changed(kVerifier, 64), kBound) == kFailed && verify(kPassword, kVerifier, changed(kBound, 127)) == kFailed);
    assert(verify(kPassword, kBound, kBound) == kFailed && verify(kPassword, kVerifier, kVerifier) == kFailed);
    assert(verify(kPassword, kVerifier, kUnbound) == kWrongPassword);
    assert(call(env, 84, sequence({kVolume, kPassword, kVerifier, kBound}), {3, 0}).rc == kFailed);
    Env other;
    other.key[0] ^= 1;
    assert(call(other, 75, sequence({kVolume, kPassword, kVerifier, kBound, kNone})).rc == kFailed);
    other.haveKey = false;
    assert(call(other, 76, sequence({kVolume, kPassword, kUser})).rc == kFailed);
    // Another user's verifier does not open this token.
    env.drawn = 99;
    const Bytes theirs = call(env, 76, sequence({kVolume, kPassword, counted(1, 16)})).out;
    assert(verify(kPassword, Bytes(theirs.end() - 128, theirs.end()), kBound) == kWrongPassword);
    assert(env.frames.empty());
    // Ownership belongs to a Secure Enclave.
    assert(call(env, 84, sequence({kNone, kNone, kNone, kNone}), {16, 0}).rc == kNoSuchMode);
    assert(call(env, 84, sequence({kNone, kNone, kNone, kNone}), {17, 0}).rc == kNoSuchMode);
    assert(call(env, 84, sequence({kNone, kNone, kNone, kNone}), {4, 0}).rc == kFailed);
    assert(call(env, 84, sequence({kVolume, kPassword, kVerifier, kUnbound}), {3, 1}).rc == kBadArgument);
}

static void shapes() {
    Env env;
    const Bytes good = sequence({kVolume, kPassword, kUser});
    Bytes longer = good;
    longer.push_back(0);
    for (const Bytes &bad : {Bytes{}, Bytes(good.begin(), good.end() - 1), longer, sequence({kVolume, kPassword}),
                             sequence({kVolume, kPassword, kUser, kNone}), sequence({kVolume, kPassword, Bytes(15)}),
                             sequence({Bytes(25), kPassword, kUser}), sequence({kVolume, Bytes(1025), kUser}), changed(good, 0), changed(good, 2)})
        assert(call(env, 76, bad).rc == kBadArgument);
    // Lengths in a longer form than needed, X.690 10.1.
    assert(call(env, 78, {0x30, 0x02, 0x04, 0x00}, {1}).rc == kOk);
    for (const Bytes &bad : {Bytes{0x30, 0x81, 0x02, 0x04, 0x00}, Bytes{0x30, 0x82, 0x00, 0x02, 0x04, 0x00}, Bytes{0x30, 0x80, 0x04, 0x00},
                             Bytes{0x30, 0x03, 0x04, 0x81, 0x00}, Bytes{0x30, 0x80}, Bytes{0x30}})
        assert(call(env, 78, bad, {1}).rc == kBadArgument);
    assert(call(env, 76, sequence({kVolume, Bytes(1024, 'x'), kUser})).rc == kOk);
    assert(call(env, 76, good, {1ull << 32}).rc == kBadArgument);
    assert(call(env, 74, sequence({kVolume, kPassword, kNone, kToken})).rc == kBadArgument);   // a password for nothing
    TokenShape s{};
    for (uint32_t i = 0; i < 256; ++i) assert(tokenShape(i, s) == (switchOf(i) == kSwitchTokens));
    assert(tokenShape(75, s) && s.scalars == 3 && s.addressAt == 0 && tokenShape(76, s) && s.addressAt == 1);
    assert(tokenShape(84, s) && s.scalars == 4 && s.addressAt == 2 && tokenShape(78, s) && s.results == 1 && s.addressAt == -1);
}

static void proofs() {
    const Bytes request = sequence({kVolume, kPassword, kVerifier, kBound, kContext});
    const Bytes head = unhex("4452435305000002") + kContext;
    const Bytes first = head + unhex("01000000" "01000000" "00000000" "ffffffff" "00000000" "00000000" "00000000" "1c000000") +
                        unhex("02000000" "0000000000000000") + kUser + unhex("01000000");
    const Bytes second = head + unhex("0a000000" "01000000" "00000000" "ffffffff" "00000000" "00000000" "00000000" "34000000") +
                         unhex("18000000") + kUser + kToken + kUser + unhex("01000000");
    assert(first.size() == 88 && second.size() == 112);
    Env env;
    assert(call(env, 75, request).rc == kOk && env.frames == (std::vector<Bytes>{first, second}));
    // Switched off, no room for the answer, half a context: nothing is proved.
    env.frames.clear();
    assert(call(env, 75, request, {}, false).rc == kNotPermitted && call(env, 75, request, {}, true, 1).rc == kNoSpace);
    assert(call(env, 75, sequence({kVolume, kPassword, kVerifier, kBound, Bytes(15)})).rc == kBadArgument && env.frames.empty());
    // A failure of AppleCredentialManager is a failure of the call.
    for (size_t at : {1u, 2u}) {
        env.frames.clear();
        env.acm = static_cast<int32_t>(0xe00002bc);
        env.acmFailsAt = at;
        assert(call(env, 75, request).rc == kFailed && env.frames.size() == at);
    }
}

static void switches() {
    unsigned on = 0;
    for (uint32_t i = 0; i < 300; ++i) on += switchOf(i) != 0;
    assert(on == 9 && switchOf(142) == kSwitchState && switchOf(43) == kSwitchRefKeys && !switchOf(150) && !switchOf(17));
    const char *id = "A0A1A2A3-A4A5-A6A7-A8A9-AAABACADAEAF";
    UserRule rule{};
    char out[kRuleText];
    assert(!ruleAllows(rule, kUser.data()));
    const auto round = [&](const std::string &s) {
        assert(parseRule(s.c_str(), rule));
        formatRule(rule, out);
        return std::string(out);
    };
    const Bytes other = counted(0xa1, 16);
    assert(round(id) == id && ruleAllows(rule, kUser.data()) && !ruleAllows(rule, other.data()));
    assert(round("a0a1a2a3-a4a5-a6a7-a8a9-aaabacadaeaf") == id);
    assert(round(std::string("not:") + id) == std::string("not:") + id && !ruleAllows(rule, kUser.data()) && ruleAllows(rule, other.data()));
    for (const char *bad : {"", "nobody", "ALL", "al", "alle", "not:", "not", "A0A1A2A3-A4A5-A6A7-A8A9-AAABACADAEA", "A0A1A2A3-A4A5-A6A7-A8A9-AAABACADAEAF0",
                            "A0A1A2A3A4A5-A6A7-A8A9-AAABACADAEAF--", "G0A1A2A3-A4A5-A6A7-A8A9-AAABACADAEAF"})
        assert(!parseRule(bad, rule) && rule.kind == UserRule::kExcept);
    assert(round("all") == "all" && ruleAllows(rule, other.data()) && round("none") == "none" && !ruleAllows(rule, other.data()));
    // Who is not on the list gets the answer the driver gives today; a change of password of an existing token needs the list too.
    Env env;
    parseRule((std::string("not:") + id).c_str(), env.rule);
    assert(call(env, 76, sequence({kVolume, kPassword, kUser})).rc == kUnsupported && env.drawn == 0);
    assert(call(env, 77, sequence({kVolume, kPassword, kVerifier, kUser, kPassword})).rc == kUnsupported);
    assert(call(env, 76, sequence({kVolume, kPassword, other})).rc == kOk);
    assert(call(env, 75, sequence({kVolume, kPassword, kVerifier, kBound, kNone})).rc == kOk);   // a token that exists keeps working
}

int main() {
    checkHashes();
    vectors();
    state();
    refusals();
    shapes();
    proofs();
    switches();
    std::puts("PASS: key store SecureToken calls, blobs, proofs and switches");
}
