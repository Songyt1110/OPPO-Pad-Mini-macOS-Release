// SPDX-License-Identifier: BSD-2-Clause-Patent
// What the key store tests need from the kernel: SHA-2 (FIPS 180-4), a random source that repeats and a device key.
// SHA-256 uses the upper halves of SHA-512's constants: both are the roots of the same primes.
#pragma once

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "../board/opd2515/package/Opd2515KeyStoreCodec.h"

constexpr uint64_t kShaK[80] = {
    0x428a2f98d728ae22ull, 0x7137449123ef65cdull, 0xb5c0fbcfec4d3b2full, 0xe9b5dba58189dbbcull, 0x3956c25bf348b538ull,
    0x59f111f1b605d019ull, 0x923f82a4af194f9bull, 0xab1c5ed5da6d8118ull, 0xd807aa98a3030242ull, 0x12835b0145706fbeull,
    0x243185be4ee4b28cull, 0x550c7dc3d5ffb4e2ull, 0x72be5d74f27b896full, 0x80deb1fe3b1696b1ull, 0x9bdc06a725c71235ull,
    0xc19bf174cf692694ull, 0xe49b69c19ef14ad2ull, 0xefbe4786384f25e3ull, 0x0fc19dc68b8cd5b5ull, 0x240ca1cc77ac9c65ull,
    0x2de92c6f592b0275ull, 0x4a7484aa6ea6e483ull, 0x5cb0a9dcbd41fbd4ull, 0x76f988da831153b5ull, 0x983e5152ee66dfabull,
    0xa831c66d2db43210ull, 0xb00327c898fb213full, 0xbf597fc7beef0ee4ull, 0xc6e00bf33da88fc2ull, 0xd5a79147930aa725ull,
    0x06ca6351e003826full, 0x142929670a0e6e70ull, 0x27b70a8546d22ffcull, 0x2e1b21385c26c926ull, 0x4d2c6dfc5ac42aedull,
    0x53380d139d95b3dfull, 0x650a73548baf63deull, 0x766a0abb3c77b2a8ull, 0x81c2c92e47edaee6ull, 0x92722c851482353bull,
    0xa2bfe8a14cf10364ull, 0xa81a664bbc423001ull, 0xc24b8b70d0f89791ull, 0xc76c51a30654be30ull, 0xd192e819d6ef5218ull,
    0xd69906245565a910ull, 0xf40e35855771202aull, 0x106aa07032bbd1b8ull, 0x19a4c116b8d2d0c8ull, 0x1e376c085141ab53ull,
    0x2748774cdf8eeb99ull, 0x34b0bcb5e19b48a8ull, 0x391c0cb3c5c95a63ull, 0x4ed8aa4ae3418acbull, 0x5b9cca4f7763e373ull,
    0x682e6ff3d6b2b8a3ull, 0x748f82ee5defb2fcull, 0x78a5636f43172f60ull, 0x84c87814a1f0ab72ull, 0x8cc702081a6439ecull,
    0x90befffa23631e28ull, 0xa4506cebde82bde9ull, 0xbef9a3f7b2c67915ull, 0xc67178f2e372532bull, 0xca273eceea26619cull,
    0xd186b8c721c0c207ull, 0xeada7dd6cde0eb1eull, 0xf57d4f7fee6ed178ull, 0x06f067aa72176fbaull, 0x0a637dc5a2c898a6ull,
    0x113f9804bef90daeull, 0x1b710b35131c471bull, 0x28db77f523047d84ull, 0x32caab7b40c72493ull, 0x3c9ebe0a15c9bebcull,
    0x431d67c49c100d4cull, 0x4cc5d4becb3e42b6ull, 0x597f299cfc657e2aull, 0x5fcb6fab3ad6faecull, 0x6c44198c4a475817ull,
};
constexpr uint64_t kShaIv[8] = {
    0x6a09e667f3bcc908ull, 0xbb67ae8584caa73bull, 0x3c6ef372fe94f82bull, 0xa54ff53a5f1d36f1ull,
    0x510e527fade682d1ull, 0x9b05688c2b3e6c1full, 0x1f83d9abfb41bd6bull, 0x5be0cd19137e2179ull};

template <class W, unsigned Rounds, unsigned B0, unsigned B1, unsigned B2, unsigned E0, unsigned E1, unsigned E2, unsigned S0, unsigned S1,
          unsigned S2, unsigned T0, unsigned T1, unsigned T2>
struct Sha2 {
    static constexpr size_t kBlock = 16 * sizeof(W), kOut = 8 * sizeof(W);
    W h[8];
    uint8_t buffer[kBlock];
    uint64_t total;
    static W upper(uint64_t v) { return static_cast<W>(v >> (64 - 8 * sizeof(W))); }
    static W ror(W v, unsigned n) { return static_cast<W>(v >> n | v << (8 * sizeof(W) - n)); }
    void init() {
        for (unsigned i = 0; i < 8; ++i) h[i] = upper(kShaIv[i]);
        total = 0;
    }
    void block() {
        W w[Rounds];
        for (unsigned i = 0; i < 16; ++i) {
            w[i] = 0;
            for (unsigned j = 0; j < sizeof(W); ++j) w[i] = static_cast<W>(w[i] << 8 | buffer[i * sizeof(W) + j]);
        }
        for (unsigned i = 16; i < Rounds; ++i) {
            const W a = w[i - 15], b = w[i - 2];
            w[i] = w[i - 16] + (ror(a, S0) ^ ror(a, S1) ^ a >> S2) + w[i - 7] + (ror(b, T0) ^ ror(b, T1) ^ b >> T2);
        }
        W s[8];
        std::memcpy(s, h, sizeof(s));
        for (unsigned i = 0; i < Rounds; ++i) {
            const W t = s[7] + (ror(s[4], E0) ^ ror(s[4], E1) ^ ror(s[4], E2)) + ((s[4] & s[5]) ^ (~s[4] & s[6])) + upper(kShaK[i]) + w[i];
            const W u = (ror(s[0], B0) ^ ror(s[0], B1) ^ ror(s[0], B2)) + ((s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]));
            for (unsigned j = 7; j; --j) s[j] = s[j - 1];
            s[4] += t;
            s[0] = t + u;
        }
        for (unsigned i = 0; i < 8; ++i) h[i] += s[i];
    }
    void update(const void *data, size_t n) {
        const uint8_t *p = static_cast<const uint8_t *>(data);
        while (n--) {
            buffer[total++ % kBlock] = *p++;
            if (total % kBlock == 0) block();
        }
    }
    void final(uint8_t *out) {
        const uint64_t bits = total * 8;
        const uint8_t one = 0x80, zero = 0;
        update(&one, 1);
        while (total % kBlock != kBlock - 8) update(&zero, 1);
        uint8_t length[8];
        for (unsigned i = 0; i < 8; ++i) length[i] = static_cast<uint8_t>(bits >> (56 - 8 * i));
        update(length, 8);
        for (unsigned i = 0; i < kOut; ++i) out[i] = static_cast<uint8_t>(h[i / sizeof(W)] >> (8 * (sizeof(W) - 1 - i % sizeof(W))));
    }
};

using Bytes = std::vector<uint8_t>;

inline Bytes unhex(const std::string &s) {
    Bytes b;
    for (size_t i = 0; i + 1 < s.size(); i += 2) b.push_back(static_cast<uint8_t>(std::stoul(s.substr(i, 2), nullptr, 16)));
    return b;
}
inline Bytes counted(uint8_t first, size_t n) {
    Bytes b;
    while (n--) b.push_back(first++);
    return b;
}
inline Bytes text(const std::string &s) { return Bytes(s.begin(), s.end()); }
inline Bytes operator+(Bytes a, const Bytes &b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}
inline opd2515_aks::Slice slice(const Bytes &b) { return {b.data(), b.size()}; }

inline Bytes der(uint8_t tag, const Bytes &body) {
    const size_t n = body.size();
    Bytes head{tag};
    if (n >= 256) head = head + Bytes{0x82, static_cast<uint8_t>(n >> 8)};
    else if (n >= 128) head.push_back(0x81);
    head.push_back(static_cast<uint8_t>(n));
    return head + body;
}
inline Bytes octets(const Bytes &b) { return der(0x04, b); }
inline Bytes sequence(const std::vector<Bytes> &items) {
    Bytes body;
    for (const Bytes &i : items) body = body + octets(i);
    return der(0x30, body);
}

struct HostEnv {
    using Sha256 = Sha2<uint32_t, 64, 2, 13, 22, 6, 11, 25, 7, 18, 3, 17, 19, 10>;
    using Sha512 = Sha2<uint64_t, 80, 28, 34, 39, 14, 18, 41, 1, 8, 7, 19, 61, 6>;
    unsigned drawn = 0;
    bool haveKey = true;
    Bytes key = counted(0x40, 32);
    void random(void *out, size_t n) {
        for (size_t i = 0; i < n; ++i) static_cast<uint8_t *>(out)[i] = static_cast<uint8_t>(drawn++ * 7 + 3);
    }
    bool deviceKey(uint8_t out[32]) {
        if (haveKey) std::memcpy(out, key.data(), 32);
        return haveKey;
    }
};

// FIPS 180-4 "abc", RFC 4231 case 2 with its key filled up to 32 bytes, PBKDF2-HMAC-SHA512 of "password" and "salt".
inline void checkHashes() {
    uint8_t out[64];
    HostEnv::Sha256 a;
    a.init();
    a.update("abc", 3);
    a.final(out);
    assert(Bytes(out, out + 32) == unhex("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"));
    HostEnv::Sha512 b;
    b.init();
    b.update("abc", 3);
    b.final(out);
    assert(Bytes(out, out + 64) == unhex("ddaf35a193617abacc417349ae20413112e6fa4e89a97ea20a9eeee64b55d39a"
                                         "2192992a274fc1a836ba3c23a3feebbd454d4423643ce80e2a9ac94fa54ca49f"));
    using namespace opd2515_aks;
    Bytes key = text("Jefe");
    key.resize(32);
    const Bytes one = text("what do ya want "), two = text("for nothing?");
    const Slice parts[] = {slice(one), slice(two)};
    HmacWork<HostEnv> h;
    hmac256<HostEnv>(h, key.data(), parts, 2, out);
    assert(Bytes(out, out + 32) == unhex("5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843"));
    PbkdfWork<HostEnv> p;
    pbkdf2<HostEnv>(p, slice(text("password")), slice(text("salt")), 1, out);
    assert(Bytes(out, out + 32) == unhex("867f70cf1ade02cff3752599a3a53dc4af34c7a669815ae5d513554e1c8cf252"));
    pbkdf2<HostEnv>(p, slice(text("password")), slice(text("salt")), 4096, out);
    assert(Bytes(out, out + 32) == unhex("d197b1b33db0143e018b12f3d1d1479e6cdebdcc97c5c0f87f6902e072f457b5"));
    pbkdf2<HostEnv>(p, slice(Bytes(200, 'p')), slice(text("salt")), 2, out);   // a password longer than a block
    assert(Bytes(out, out + 32) == unhex("0557029baeb4ba610258820dbe91999b7103d70c89ce171e5c96a67b39ccb7bc"));
}
