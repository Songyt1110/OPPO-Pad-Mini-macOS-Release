// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test for Opd2515SmcProto.h: the calls as IOKit.framework (80 bytes) and powerd (168 bytes) make them.
#include "../board/opd2515/package/Opd2515SmcProto.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
using namespace opd2515_smc;

static bool call(uint32_t key, uint8_t command, size_t bytes, uint8_t *out) {
    uint8_t in[kMaxBytes];
    memset(in, 0xEE, sizeof(in));   // data of the caller that must not come back
    putWord(in + kAtKey, key);
    in[kAtCommand] = command;
    memset(out, 0x55, kMaxBytes);
    return answer(in, bytes, out, bytes);
}

int main() {
    uint8_t out[kMaxBytes];
    for (size_t bytes : { size_t(80), size_t(168) }) {
        assert(call(kKeyHighPower, kCmdKeyInfo, bytes, out) && out[kAtResult] == kOk && getWord(out + kAtSize) == 1u && getWord(out + kAtType) == kTypeUi8);
        assert(call(kKeyHighPower, kCmdRead, bytes, out) && out[kAtResult] == kOk && out[kAtData] == 1u && out[kAtData + 1u] == 0u);
        assert(out[bytes] == 0x55u);   // nothing behind the caller's structure
        assert(call(kKeyHighPower, 6u, bytes, out) && out[kAtResult] == kNoSuchKey && out[kAtData] == 0u);   // no writes
        assert(call(fourCc('C', 'L', 'W', 'K'), kCmdKeyInfo, bytes, out) && out[kAtResult] == kNoSuchKey && getWord(out + kAtSize) == 0u);
        assert(call(fourCc('T', 'B', '0', 'T'), kCmdRead, bytes, out) && out[kAtResult] == kNoSuchKey && out[kAtData] == 0u);
        assert(call(kKeyHighPower, kCmdKeyByIndex, bytes, out) && out[kAtResult] == kNoSuchIndex);
        for (size_t i = kAtData + 1u; i < bytes; ++i) assert(out[i] == 0u);
    }
    assert(!call(kKeyHighPower, kCmdRead, kAtData, out) && !answer(nullptr, 80u, out, 80u) && !answer(out, 80u, out + 80, kMaxBytes + 1u));
    puts("smc_host_test: ALL PASSED");
}
