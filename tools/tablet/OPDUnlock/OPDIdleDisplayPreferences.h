// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "Opd2515IdleDisplayProto.h"
#include <string>
#include <string_view>

namespace opd_idle {

constexpr int modeForEnabled(bool enabled) { return enabled ? 2 : 0; }

inline std::string encodePreference(int mode) {
    return "{\"mode\":" + std::to_string(mode) + "}\n";
}

// This private file has exactly one field. Require the complete document so
// a truncated write, duplicate key or numeric prefix falls back to OFF.
inline int preferenceMode(std::string_view json) {
    auto trim = [&] {
        auto start = json.find_first_not_of(" \t\r\n");
        json.remove_prefix(start == json.npos ? json.size() : start);
    };
    auto consume = [&](std::string_view token) {
        if (json.substr(0, token.size()) != token) return false;
        json.remove_prefix(token.size());
        trim();
        return true;
    };
    trim();
    if (!consume("{") || !consume("\"mode\"") || !consume(":") || json.empty()) return kDefaultMode;
    const int mode = json.front() - '0';
    json.remove_prefix(1);
    trim();
    if (mode < 0 || mode > 2 || !consume("}") || !json.empty()) return kDefaultMode;
    return mode;
}

} // namespace opd_idle
