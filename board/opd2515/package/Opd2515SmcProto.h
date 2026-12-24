// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPPO Pad Mini (OPD2515 / SM8845P): the one key of Apple's SMC that macOS needs to offer "High Power" in the Energy Mode menu.
//
// System Settings shows the three modes (Automatic, Low Power, High Power) only when IOKit's smcSupportsHPM() is true: a service of class
// AppleSMC whose user client answers the key 'MSHP' with the byte 1. Everything else here says "no such key", nothing can be written.
// How macOS asks was worked out by the UniXNU port for the Xiaomi Pad 8 Pro (lenzhang/UniXNU-xiaomipad8pro, docs/policy.md section 12,
// BSD-2-Clause-Patent); this is a new, smaller implementation.
//
// The structure, the same in both directions (80 bytes from IOKit and powerd, 168 in some of powerd's calls):
//   0x00 u32 key   0x1c u32 size of the data   0x20 u32 type   0x24 u8 attributes   0x28 u8 result   0x2a u8 command   0x30 data
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace opd2515_smc {

constexpr uint32_t fourCc(char a, char b, char c, char d) {
    return static_cast<uint32_t>(static_cast<uint8_t>(a)) << 24 | static_cast<uint32_t>(static_cast<uint8_t>(b)) << 16 |
           static_cast<uint32_t>(static_cast<uint8_t>(c)) << 8 | static_cast<uint32_t>(static_cast<uint8_t>(d));
}
constexpr uint32_t kKeyHighPower = fourCc('M', 'S', 'H', 'P'), kTypeUi8 = fourCc('u', 'i', '8', ' ');
constexpr size_t   kAtKey = 0x00, kAtSize = 0x1c, kAtType = 0x20, kAtAttr = 0x24, kAtResult = 0x28, kAtCommand = 0x2a, kAtData = 0x30;
constexpr size_t   kMinBytes = kAtData + 1u, kMaxBytes = 0x200;
constexpr uint8_t  kCmdRead = 5u, kCmdKeyByIndex = 8u, kCmdKeyInfo = 9u;
constexpr uint8_t  kOk = 0u, kNoSuchKey = 0x84u, kNoSuchIndex = 0xb8u, kAttrRead = 0x80u;

inline uint32_t getWord(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8 | static_cast<uint32_t>(p[2]) << 16 | static_cast<uint32_t>(p[3]) << 24;
}
inline void putWord(uint8_t *p, uint32_t v) {
    for (uint32_t i = 0u; i < 4u; ++i) p[i] = static_cast<uint8_t>(v >> (8u * i));
}

// Answers one call. The caller sees its own key and command again, never its own data. false: sizes nobody sends.
inline bool answer(const uint8_t *in, size_t inBytes, uint8_t *out, size_t outBytes) {
    if (!in || !out || inBytes < kMinBytes || inBytes > kMaxBytes || outBytes < kMinBytes || outBytes > kMaxBytes) return false;
    const uint32_t key = getWord(in + kAtKey);
    const uint8_t command = in[kAtCommand];
    for (size_t i = 0u; i < outBytes; ++i) out[i] = i < kAtData && i < inBytes ? in[i] : 0u;
    const bool known = key == kKeyHighPower && (command == kCmdRead || command == kCmdKeyInfo);
    putWord(out + kAtSize, known ? 1u : 0u);
    putWord(out + kAtType, known ? kTypeUi8 : 0u);
    out[kAtAttr] = known ? kAttrRead : 0u;
    out[kAtResult] = known ? kOk : (command == kCmdKeyByIndex ? kNoSuchIndex : kNoSuchKey);
    out[kAtResult + 1u] = 0u;
    if (known && command == kCmdRead) out[kAtData] = 1u;
    return true;
}

}  // namespace opd2515_smc
