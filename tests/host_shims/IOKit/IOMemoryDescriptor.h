/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host tests: a memory descriptor that has a length and nothing behind it (the driver under test never reads the bytes). */
#ifndef OPD_HOST_IOMEMORYDESCRIPTOR_H
#define OPD_HOST_IOMEMORYDESCRIPTOR_H
#include <stdint.h>
enum { kIOMemoryIncoherentIOFlush = 1 };
class IOMemoryMap;
class IOMemoryDescriptor {
public:
    explicit IOMemoryDescriptor(uint64_t length) : length_(length) {}
    uint64_t getLength() const { return length_; }
    int performOperation(int, uint64_t, uint64_t) { return 0; }
private:
    uint64_t length_;
};
#endif
