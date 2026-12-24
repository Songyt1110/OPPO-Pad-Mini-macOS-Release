/*
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * What a program's shader finds at GPU address 0, without the kernel: shared by the driver (Opd2515GpuProbe.cpp) and the host test
 * (tests/gpu_null_host_test.cpp).
 *
 * A shader that reads through a null address reads at 0 + offset, and Apple's GPUs answer zeros. The Metal driver gives a slot
 * nobody bound a small buffer of zeros of its own; what is left for the kernel are null addresses that a program writes into its
 * argument buffers itself. Here the first 1 MiB of every program's address space is one page of zeros, mapped over and over and
 * read-only, for the price of three pages in all: the zeros, a level-3 table that names them, and a level-2 table that names that
 * one. A write there still fails in the SMMU and is counted: it is a bug of the program, and zeros must stay zeros for everybody
 * else. From 1 MiB on nothing is there for a program, and an access faults as before.
 *
 * The kernel's own address space (ASID 0, and the GMU's bank, ASID 1) is left alone: there the same addresses hold the GMU's
 * firmware (0x4000..0x1000000). The programs' spaces used to share that table; now they share a copy whose first 2 MiB are these.
 *
 * The idea (one zero page under the unbound addresses, reads answered, writes counted) is from the OnePlus Pad 2 Pro port,
 * github.com/yzddmr6/onepluspad-2pro-macos, commit e29bd2620 (MIT); the code is our own.
 */
#ifndef OPD2515_GPU_NULL_H
#define OPD2515_GPU_NULL_H

#include <stdint.h>

namespace opd2515_gpu_null {

constexpr unsigned kEntries = 512u;                 // of one table
constexpr unsigned kPages   = 256u;                 // of zeros
constexpr uint64_t kBytes   = kPages * 4096ULL;     // 1 MiB

// The level-3 table of the first 2 MiB: 1 MiB of the page of zeros, then nothing. `attr` = the leaf's attributes with the read-only
// and valid bits in it.
inline void leafTable(uint64_t *l3, uint64_t zerosPa, uint64_t attr) {
    for (unsigned i = 0; i < kEntries; ++i) l3[i] = i < kPages ? (zerosPa | attr) : 0ULL;
}

// The programs' level-2 table of the first GiB: the kernel's, with that one in front.
inline void clientTable(uint64_t *l2, const uint64_t *kernelL2, uint64_t leafEntry) {
    l2[0] = leafEntry;
    for (unsigned i = 1; i < kEntries; ++i) l2[i] = kernelL2[i];
}

// ---- the faults the core's context bank reports ----
// SMMU_CBn_FSR and SMMU_CBn_FSYNR0 (Arm IHI 0062)
constexpr uint32_t kFsrMulti  = 1u << 31;           // more faults came while this one was waiting to be read
constexpr uint32_t kFsynr0Wnr = 1u << 4;            // the access was a write

enum class Fault : uint8_t {
    None,
    NullWrite,      // a program writes through a buffer it never bound
    NullRead,       // must not happen: the zeros are not mapped where they should be
    Real,
};

struct Faults {
    uint32_t nullWrites, nullReads, real;           // times the bank was found with a fault
    uint32_t more;                                  // of these: with others behind it, whose addresses are lost
    uint64_t far;                                   // the last one that was real
    uint32_t fsr, fsynr0;
};

inline Fault faultKind(uint64_t far, uint32_t fsynr0) {
    if (far >= kBytes) return Fault::Real;
    return (fsynr0 & kFsynr0Wnr) != 0u ? Fault::NullWrite : Fault::NullRead;
}

// Counts one. Returns true if it is worth a line in the log: the 1st, 2nd, 4th, 8th.. of its own kind, so that a program that
// faults in every frame neither fills the log nor hides the other kinds.
inline bool faultNote(Faults &f, Fault kind, uint32_t fsr, uint64_t far, uint32_t fsynr0) {
    uint32_t *n = nullptr;
    switch (kind) {
    case Fault::NullWrite: n = &f.nullWrites; break;
    case Fault::NullRead:  n = &f.nullReads;  break;
    case Fault::Real:      n = &f.real;       break;
    case Fault::None:      return false;
    }
    *n = *n + 1u;
    if ((fsr & kFsrMulti) != 0u) f.more = f.more + 1u;
    if (kind == Fault::Real) { f.far = far; f.fsr = fsr; f.fsynr0 = fsynr0; }
    return (*n & (*n - 1u)) == 0u;
}

inline const char *faultName(Fault kind) {
    switch (kind) {
    case Fault::NullWrite: return "write to an unbound buffer";
    case Fault::NullRead:  return "READ of the zero range";
    case Fault::Real:      return "page fault";
    case Fault::None:      break;
    }
    return "none";
}

}  // namespace opd2515_gpu_null

#endif  // OPD2515_GPU_NULL_H
