// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
//
// Which of the newer key store calls are on, and which users may get a SecureToken. Everything is off by default, and a call that is off
// goes to the old driver unchanged. No kernel headers; tests/keystore_token_host_test.cpp compiles this file.
#pragma once

#include "Opd2515KeyStoreCodec.h"

namespace opd2515_aks {

// opd-aks=<n>, kern.opd2515_aks_calls
enum : uint32_t {
    kSwitchTokens = 1,    // calls 74..78, 84, 85, and kSwitchDiskKey
    kSwitchProofs = 2,    // call 75 tells AppleCredentialManager
    kSwitchState = 4,     // call 142
    kSwitchRefKeys = 8,   // call 43
    kSwitchDiskKey = 16,  // only /defaults/no-effaceable-storage, which apfs.kext needs to read a key bag written with it
    kSwitchAll = 31,
};
constexpr uint32_t kCallExtendedState = 17, kCallInternalState = 142;

// The switch that a call hangs on; 0 for the calls the old driver answers.
static inline uint32_t switchOf(uint32_t selector) {
    switch (selector) {
    case 74: case 75: case 76: case 77: case 78: case 84: case 85: return kSwitchTokens;
    case kCallInternalState: return kSwitchState;
    case 43: return kSwitchRefKeys;
    default: return 0;
    }
}

// macOS gives an account a token by itself when its password is checked, and an account with a token may be locked out once the calls are
// off again (not tested). So a new token needs the user's UUID here (opd-aks-user=, kern.opd2515_aks_user): "none" (the default), "all",
// "<uuid>" only this one, "not:<uuid>" everybody else.
struct UserRule {
    enum Kind : uint8_t { kNobody, kAll, kOnly, kExcept } kind;
    uint8_t id[16];
};
constexpr size_t kRuleText = 41;   // "not:", a UUID and the end

static inline bool parseUuid(const char *s, uint8_t out[16]) {
    unsigned digits = 0;
    for (unsigned i = 0; i < 36; ++i) {
        const char c = s[i];
        if (i == 8 || i == 13 || i == 18 || i == 23) {
            if (c != '-') return false;
            continue;
        }
        const int v = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
        if (v < 0) return false;
        out[digits / 2] = static_cast<uint8_t>(digits & 1 ? out[digits / 2] | v : v << 4);
        ++digits;
    }
    return s[36] == 0;
}

static inline void formatUuid(const uint8_t id[16], char out[37]) {
    unsigned at = 0;
    for (unsigned i = 0; i < 16; ++i) {
        if (i == 4 || i == 6 || i == 8 || i == 10) out[at++] = '-';
        for (int shift = 4; shift >= 0; shift -= 4) {
            const unsigned v = id[i] >> shift & 15u;
            out[at++] = static_cast<char>(v < 10 ? '0' + v : 'A' + v - 10);
        }
    }
    out[at] = 0;
}

static inline bool sameText(const char *a, const char *b) {
    while (*a && *a == *b) { ++a; ++b; }
    return *a == *b;
}

// False leaves `rule` alone. `s` ends with a zero.
static inline bool parseRule(const char *s, UserRule &rule) {
    UserRule r{UserRule::kNobody, {}};
    if (sameText(s, "all")) {
        r.kind = UserRule::kAll;
    } else if (s[0] == 'n' && s[1] == 'o' && s[2] == 't' && s[3] == ':') {
        r.kind = UserRule::kExcept;
        if (!parseUuid(s + 4, r.id)) return false;
    } else if (!sameText(s, "none")) {
        r.kind = UserRule::kOnly;
        if (!parseUuid(s, r.id)) return false;
    }
    rule = r;
    return true;
}

static inline void formatRule(const UserRule &rule, char out[kRuleText]) {
    unsigned at = 0;
    const char *word = rule.kind == UserRule::kAll ? "all" : rule.kind == UserRule::kExcept ? "not:" : rule.kind == UserRule::kNobody ? "none" : "";
    while (*word) out[at++] = *word++;
    out[at] = 0;
    if (rule.kind == UserRule::kOnly || rule.kind == UserRule::kExcept) formatUuid(rule.id, out + at);
}

static inline bool ruleAllows(const UserRule &rule, const uint8_t user[16]) {
    const bool same = sameBytes(rule.id, user, 16);
    return rule.kind == UserRule::kAll || (rule.kind == UserRule::kOnly && same) || (rule.kind == UserRule::kExcept && !same);
}

} // namespace opd2515_aks
