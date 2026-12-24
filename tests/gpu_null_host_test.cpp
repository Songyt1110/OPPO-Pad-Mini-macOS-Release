// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gate C host test (ASan+UBSan) for Opd2515GpuNull.h: what a program's shader finds at GPU address 0.
//
// The tables the driver's code writes are walked here by a second implementation of the translation, written from the Arm
// architecture (ARMv8-A VMSA, 4 KiB granule, 39-bit input, first lookup at level 1; stage 1 AP[2:1] in bits 7:6, access flag in
// bit 10), not by the driver's own helpers. The addresses of the GMU's firmware and of the ring are those of the driver.

#include "Opd2515GpuNull.h"

#include <cstdio>
#include <cstring>
#include <map>
#include <memory>

namespace {

int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

struct Memory {   // physical memory, a page at a time
    std::map<uint64_t, std::unique_ptr<uint64_t[]>> pages;
    uint64_t next = 0x880000000ULL;
    uint64_t page() {
        const uint64_t pa = next;
        next += 0x3000;   // never neighbours: a walk that ran off the end of a table would be seen
        pages[pa] = std::make_unique<uint64_t[]>(512);
        return pa;
    }
    uint64_t *at(uint64_t pa) { const auto i = pages.find(pa); return i == pages.end() ? nullptr : i->second.get(); }
};

enum Result { Ok, Translation, Permission };

Result walk(Memory &m, uint64_t root, uint64_t va, bool write, bool privileged, uint64_t *pa) {
    uint64_t table = root;
    for (int level = 1; level <= 3; ++level) {
        const uint64_t *t = m.at(table);
        CHECK(t != nullptr);
        if (!t) return Translation;
        const uint64_t e = t[(va >> (39 - 9 * level)) & 0x1ff];
        if ((e & 3) != 3) return Translation;
        const uint64_t next = e & 0x0000fffffffff000ULL;
        if (level < 3) { table = next; continue; }
        if (!(e & (1ULL << 10))) return Translation;                       // access flag
        if (write && (e & (1ULL << 7))) return Permission;                 // AP[2]: read-only
        if (!privileged && !(e & (1ULL << 6))) return Permission;          // AP[1]: programs may not
        *pa = next | (va & 0xfff);
    }
    return Ok;
}

constexpr uint64_t kGmuLeaf  = (2ULL << 8) | (1ULL << 10) | (1ULL << 11) | 3;   // kPteGmu | valid
constexpr uint64_t kCoreLeaf = kGmuLeaf | (1ULL << 6);                          // kPteCore | valid
constexpr uint64_t kReadOnly = 1ULL << 7;
constexpr uint64_t kIcache   = 0x4000;
constexpr uint64_t kRing     = 0x02000000;

struct Rig {
    Memory m;
    uint64_t root, l2, zeros = 0, leaf = 0, low = 0;
    std::map<uint64_t, uint64_t> kernel;   // va -> pa
    void map(uint64_t va, uint64_t pa, uint64_t attr) {
        uint64_t &e = m.at(l2)[(va >> 21) & 0x1ff];
        if (!e) e = m.page() | 3;
        m.at(e & ~0xfffULL)[(va >> 12) & 0x1ff] = pa | attr;
        kernel[va] = pa;
    }
    Rig() {
        root = m.page();
        l2 = m.page();
        m.at(root)[0] = l2 | 3;
        for (uint64_t va = kIcache; va < 0x01000000; va += 0x1000) map(va, 0x900000000ULL + va, kGmuLeaf);
        for (uint64_t off = 0; off < 0x8000; off += 0x1000) map(kRing + off, 0xa00000000ULL + off, kCoreLeaf);
        for (uint64_t off = 0; off < 0x4000; off += 0x1000) map(0x02400000 + off, 0xa10000000ULL + off, kCoreLeaf);
    }
    uint64_t client(bool withZeros) {   // a program's root, as opd2515_gpu_space_create() fills it
        const uint64_t r = m.page();
        if (withZeros) {
            zeros = m.page(); leaf = m.page(); low = m.page();
            opd2515_gpu_null::leafTable(m.at(leaf), zeros, kCoreLeaf | kReadOnly);
            opd2515_gpu_null::clientTable(m.at(low), m.at(l2), leaf | 3);
            m.at(r)[0] = low | 3;
        } else {
            m.at(r)[0] = m.at(root)[0];
        }
        return r;
    }
};

void unboundReads() {
    Rig rig;
    uint64_t pa = 0;
    // Before: the first page is not there, and what follows is the GMU's firmware, which a program may not read.
    const uint64_t before = rig.client(false);
    CHECK(walk(rig.m, before, 0, false, false, &pa) == Translation);
    CHECK(walk(rig.m, before, 0x4010, false, false, &pa) == Permission);
    // Now: zeros, all of the 1 MiB, for a read of any size at any offset; never writable, not by the command processor either.
    const uint64_t now = rig.client(true);
    for (uint64_t va = 0; va < 0x100000; va += 0x1000) {
        pa = 0;
        CHECK(walk(rig.m, now, va + 0x7f4, false, false, &pa) == Ok && pa == rig.zeros + 0x7f4);
        CHECK(walk(rig.m, now, va, true, false, &pa) == Permission);
        CHECK(walk(rig.m, now, va, true, true, &pa) == Permission);
    }
    for (int i = 0; i < 512; ++i) CHECK(rig.m.at(rig.zeros)[i] == 0);
    CHECK(opd2515_gpu_null::kBytes == 0x100000);
    // The range ends there: a wild address still faults, right behind it, in the firmware and past it.
    for (uint64_t va = 0x100000; va < kRing; va += 0x1000) CHECK(walk(rig.m, now, va, false, false, &pa) != Ok);
}

void nothingElseMoves() {
    Rig rig;
    const uint64_t now = rig.client(true);
    for (const auto &k : rig.kernel) {
        uint64_t pa = 0;
        // The kernel's and the GMU's own space keep the firmware.
        CHECK(walk(rig.m, rig.root, k.first, true, true, &pa) == Ok && pa == k.second);
        // The ring and the buffers of the command processor are where they were in a program's space.
        if (k.first >= kRing) CHECK(walk(rig.m, now, k.first, true, true, &pa) == Ok && pa == k.second);
    }
    // The leaves above the zeros are the same tables, not copies: a kernel page taken away is gone in the programs' spaces too.
    uint64_t pa = 0;
    rig.m.at(rig.m.at(rig.l2)[(0x02400000 >> 21) & 0x1ff] & ~0xfffULL)[0] = 0;
    CHECK(walk(rig.m, now, 0x02400000, false, true, &pa) == Translation);
}

void counting() {
    using namespace opd2515_gpu_null;
    Faults f = {};
    // FSYNR0 bit 4 = write, FSR bit 3 = permission fault, bit 1 = translation fault, bit 31 = more than one (Arm IHI 0062)
    CHECK(faultKind(0x30, 0x10) == Fault::NullWrite);
    CHECK(faultKind(0xfffff, 0x13) == Fault::NullWrite);
    CHECK(faultKind(0x30, 0x03) == Fault::NullRead);
    CHECK(faultKind(0x100000, 0x10) == Fault::Real);
    CHECK(faultKind(0x100000, 0) == Fault::Real);
    CHECK(faultKind(0x123456000ULL, 0) == Fault::Real);

    unsigned lines = 0;
    for (unsigned i = 0; i < 1000; ++i) lines += faultNote(f, Fault::NullWrite, 0x8, 0x30, 0x10) ? 1u : 0u;
    CHECK(lines == 10 && f.nullWrites == 1000 && f.real == 0);   // 1, 2, 4 .. 512
    // A real fault behind a thousand harmless ones is still told, and told with its address.
    CHECK(faultNote(f, faultKind(0x1fffff000ULL, 0), 0x80000002u, 0x1fffff000ULL, 0));
    CHECK(f.real == 1 && f.far == 0x1fffff000ULL && f.fsr == 0x80000002u && f.more == 1);
    // The same FSR value a second time counts as well (the old look printed and cleared a value only when it changed).
    CHECK(faultNote(f, Fault::Real, 0x80000002u, 0x1ffffe000ULL, 0x10) && f.real == 2 && f.far == 0x1ffffe000ULL);
    CHECK(!faultNote(f, Fault::None, 0, 0, 0) && f.nullWrites == 1000 && f.nullReads == 0);
    CHECK(faultNote(f, Fault::NullRead, 0x2, 0x40, 0) && f.nullReads == 1);
    CHECK(std::strcmp(faultName(Fault::Real), "page fault") == 0);
}

}  // namespace

int main() {
    unboundReads();
    nothingElseMoves();
    counting();
    if (failures) return 1;
    std::printf("gpu_null_host_test: all passed (1 MiB of zeros, firmware and ring untouched, faults counted by kind)\n");
    return 0;
}
