// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// What the guest is asked for so that its pixel buffers can be the device's own CAPTURE buffers (VtHost.cpp pixelBufferAttributes and
// surfaceFits). Portable: tests/video_host_test.cpp.
#pragma once
#include <stdint.h>
#include "VtWire.h"

namespace vtwire {

// The bytes of one linear picture as the device wants them (IrisBuffers.c iris_yuv_buffer_size_nv12 and _p010): rows of 128 bytes
// (P010: 256), 32 of them, the chroma half as many, and then whole pages of 4 KiB.
constexpr uint64_t pictureAllocation(uint32_t width, uint32_t height, bool tenBit) {
    const uint64_t stride = tenBit ? (uint64_t(width) * 2 + 255) & ~255ull : (uint64_t(width) + 127) & ~127ull;
    const uint64_t rows = (uint64_t(height) + 31) & ~31ull;
    return (stride * rows + stride * (rows / 2) + 4095) & ~4095ull;
}

// The surface's own properties: its colours, and the size of its memory. CoreVideo allocates what the planes take, or this if it is
// more. The planes of 854x480 end half a page before the device's buffer does; without the size such a surface did not fit and every
// picture was copied. After snwct and yzddmr6, OnePlus Pad 2 Pro port, d49f153ec and a4cc9c7ee (BSD-2-Clause-Patent).
inline int surfaceProperties(Plist &p, const char *matrix, const char *primaries, const char *transfer, uint64_t allocation) {
    int keys[4], values[4];
    unsigned n = 0;
    if (matrix) { keys[n] = p.string("IOSurfaceYCbCrMatrix"); values[n++] = p.string(matrix); }
    if (primaries) { keys[n] = p.string("IOSurfaceColorPrimaries"); values[n++] = p.string(primaries); }
    if (transfer) { keys[n] = p.string("IOSurfaceTransferFunction"); values[n++] = p.string(transfer); }
    if (allocation) { keys[n] = p.string("IOSurfaceAllocSize"); values[n++] = p.integer(int64_t(allocation)); }
    return p.dict(n ? keys : nullptr, n ? values : nullptr, n);
}

}  // namespace vtwire
