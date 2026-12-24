/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved. */
/* Minimal host-test kernel API shim so production C drivers (e.g. Opd2515Firmware.c)
 * compile and run directly on macOS and Linux (glibc -std=c11 -Werror) under ASan/UBSan
 * with zero copied code. */
#ifndef OPD_HOST_KERNEL_SHIM_H
#define OPD_HOST_KERNEL_SHIM_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef EFTYPE
#define EFTYPE 79
#endif

/* Under strict -std=c11 on glibc, bzero() is not declared in <strings.h>. */
#ifndef bzero
#define bzero(ptr, len) memset((ptr), 0, (len))
#endif

typedef int boolean_t;

static inline void *IOMallocData(size_t sz) {
    return calloc(1u, sz ? sz : 1u);
}

static inline void IOFreeData(void *p, size_t sz) {
    (void)sz;
    free(p);
}

#define IOMallocType(T) ((T *)calloc(1u, sizeof(T)))
#define IOFreeType(p, T) do { (void)sizeof(T); free(p); } while (0)

static inline void IOSleep(unsigned ms) {
    (void)ms;
}

/* Provide strlcpy cleanly on platforms whose libc headers omit it under -std=c11
 * (note: glibc >= 2.38 only declares strlcpy when __USE_MISC is active, NOT under
 * strict -std=c11 / __STRICT_ANSI__!). */
#if !defined(__APPLE__) && !(defined(__GLIBC__) && defined(__USE_MISC) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 38)))
static inline size_t opd_host_strlcpy(char *dst, const char *src, size_t cap) {
    size_t slen = strlen(src);
    if (cap > 0u) {
        size_t take = (slen < cap - 1u) ? slen : (cap - 1u);
        memcpy(dst, src, take);
        dst[take] = '\0';
    }
    return slen;
}
#ifndef strlcpy
#define strlcpy opd_host_strlcpy
#endif
#endif

#endif /* OPD_HOST_KERNEL_SHIM_H */
