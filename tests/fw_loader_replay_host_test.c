/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved. */
/* L0.1 Driver-Level Thin-HAL Replay Harness for REAL production Opd2515Firmware.c,
 * qcom/FatVolume.c, qcom/QcomMdt.c, and Opd2515BtProto.h.
 *
 * Modes:
 *   1) Default (Gate C portable, zero external files):
 *      Builds synthetic 4K-sector GPT + FAT16/FAT32 + Qualcomm split MDT images in RAM
 *      and verifies A/B slot auto-detection, boot-arg pin override, early UFS-not-ready
 *      retry, corrupt/missing partition fallback, split ELF reconstruction, UFS read
 *      fault injection, and BT rampatch (.tlv <-> .mbn) retry state machine.
 *   2) Real local firmware replay (`--real-part <part>=<raw_img_path> ...`):
 *      Mounts genuine local Android partition images (e.g. ColorOS .500 bluetooth.img /
 *      modem.img from gitignored capture/) directly through production Opd2515Firmware.c!
 */
#define _POSIX_C_SOURCE 200809L
#define _FILE_OFFSET_BITS 64

#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../board/opd2515/package/Opd2515FwSlot.h"
#include "../board/opd2515/package/Opd2515BtProto.h"
#include "../board/opd2515/package/qcom/QcomMdt.h"

/* Production symbols from Opd2515Firmware.c */
extern void opd2515_fw_host_reset_state(void);
extern char opd2515_fw_active_slot(void);
extern const char *opd2515_fw_active_slot_name(void);
extern int opd2515_fw_open(const char *path, void **handle, uint64_t *size);
extern int opd2515_fw_read(void *handle, uint64_t offset, void *to, size_t length);
extern void opd2515_fw_close(void *handle);
extern int opd2515_fw_read_part_file(const char *part_name, const char *path, uint8_t **out_buf, uint32_t *out_size);
extern int opd2515_fw_read_slot_file(const char *part_base, const char *path,
                                     uint8_t **out_buf, uint32_t *out_size,
                                     char *out_part_used, size_t out_part_cap);
extern void opd2515_fw_free_buf(uint8_t *buf, uint32_t size);

/* ============================================================================
 * Mock UFS LUN4 Block Device + Boot-Arg + Serial HAL (Thin HAL)
 * ============================================================================ */
#define MAX_MOCK_PARTS 16

typedef struct {
    char name[48];
    uint32_t lun;
    uint64_t first_lba;
    uint64_t blocks;
    uint8_t *mem;        /* in-memory image (4K sectors) */
    FILE *fp;            /* optional file-backed raw partition image */
    bool owned;
} MockPart;

static struct {
    MockPart parts[MAX_MOCK_PARTS];
    unsigned part_count;
    uint8_t *lun4_gpt;     /* LBA 0..15 of LUN4 for primary GPT */
    uint64_t lun4_gpt_blks;
    bool ufs_ready;
    int fail_read_countdown; /* >0: fail the N-th native_ufs_part_read call */
    char boot_arg_fw_slot[16];
    char last_log[2048];
    size_t last_log_len;
} gHal;

static void halReset(void) {
    for (unsigned i = 0; i < gHal.part_count; ++i) {
        if (gHal.parts[i].owned && gHal.parts[i].mem) free(gHal.parts[i].mem);
        if (gHal.parts[i].fp) fclose(gHal.parts[i].fp);
    }
    free(gHal.lun4_gpt);
    memset(&gHal, 0, sizeof(gHal));
    gHal.ufs_ready = true;
    opd2515_fw_host_reset_state();
}

static void halAddMemPart(const char *name, uint64_t first_lba, uint8_t *data, uint64_t blocks, bool owned) {
    assert(gHal.part_count < MAX_MOCK_PARTS);
    MockPart *p = &gHal.parts[gHal.part_count++];
    snprintf(p->name, sizeof(p->name), "%s", name);
    p->lun = 4u;
    p->first_lba = first_lba;
    p->blocks = blocks;
    p->mem = data;
    p->fp = NULL;
    p->owned = owned;
}

static void halAddFilePart(const char *name, uint64_t first_lba, const char *path) {
    assert(gHal.part_count < MAX_MOCK_PARTS);
    FILE *fp = fopen(path, "rb");
    assert(fp != NULL);
    assert(fseeko(fp, 0, SEEK_END) == 0);
    off_t sz = ftello(fp);
    assert(sz >= 4096);
    MockPart *p = &gHal.parts[gHal.part_count++];
    snprintf(p->name, sizeof(p->name), "%s", name);
    p->lun = 4u;
    p->first_lba = first_lba;
    p->blocks = (uint64_t)((sz + 4095) / 4096);
    p->mem = NULL;
    p->fp = fp;
    p->owned = false;
}

/* Kernel externs satisfied by Thin HAL */
int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks) {
    if (!gHal.ufs_ready || !name) return 0;
    for (unsigned i = 0; i < gHal.part_count; ++i) {
        if (strcmp(gHal.parts[i].name, name) == 0) {
            if (lun) *lun = gHal.parts[i].lun;
            if (first) *first = gHal.parts[i].first_lba;
            if (blocks) *blocks = gHal.parts[i].blocks;
            return 1;
        }
    }
    return 0;
}

int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst) {
    if (!gHal.ufs_ready || lun != 4u || !dst || blocks == 0u) return 0;
    if (gHal.fail_read_countdown > 0) {
        if (--gHal.fail_read_countdown == 0) return 0;
    }
    if (gHal.lun4_gpt && lba + blocks <= gHal.lun4_gpt_blks) {
        memcpy(dst, gHal.lun4_gpt + lba * 4096u, (size_t)blocks * 4096u);
        return 1;
    }
    for (unsigned i = 0; i < gHal.part_count; ++i) {
        MockPart *p = &gHal.parts[i];
        if (lba >= p->first_lba && lba + blocks <= p->first_lba + p->blocks) {
            uint64_t rel = lba - p->first_lba;
            if (p->mem) {
                memcpy(dst, p->mem + rel * 4096u, (size_t)blocks * 4096u);
                return 1;
            }
            if (p->fp) {
                if (fseeko(p->fp, (off_t)(rel * 4096u), SEEK_SET) != 0) return 0;
                memset(dst, 0, (size_t)blocks * 4096u);
                size_t want = (size_t)blocks * 4096u;
                size_t got = fread(dst, 1u, want, p->fp);
                return (got > 0u && !ferror(p->fp)) ? 1 : 0;
            }
        }
    }
    return 0;
}

int PE_parse_boot_arg_str(const char *arg_string, char *arg_ptr, int max_arg) {
    if (arg_string && strcmp(arg_string, "fw_slot") == 0 && gHal.boot_arg_fw_slot[0] != '\0') {
        snprintf(arg_ptr, (size_t)max_arg, "%s", gHal.boot_arg_fw_slot);
        return 1;
    }
    return 0;
}

void sm8845_usbcon_printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    if (gHal.last_log_len + 1u < sizeof(gHal.last_log)) {
        int n = vsnprintf(gHal.last_log + gHal.last_log_len,
                          sizeof(gHal.last_log) - gHal.last_log_len, fmt, ap);
        if (n > 0) {
            size_t add = (size_t)n;
            if (gHal.last_log_len + add >= sizeof(gHal.last_log)) {
                gHal.last_log_len = sizeof(gHal.last_log) - 1u;
            } else {
                gHal.last_log_len += add;
            }
        }
    }
    va_end(ap);
}

/* ============================================================================
 * Synthetic 4K GPT + Minimal FAT16 Builder & Qualcomm ELF32 Split MDT Builder
 * ============================================================================ */
static void putLe16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void putLe32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void putLe64(uint8_t *p, uint64_t v) { putLe32(p, (uint32_t)v); putLe32(p + 4, (uint32_t)(v >> 32)); }

static void halInstallGpt(uint64_t boot_a_attrs, uint64_t boot_b_attrs) {
    gHal.lun4_gpt_blks = 8u;
    gHal.lun4_gpt = (uint8_t *)calloc(gHal.lun4_gpt_blks, 4096u);
    assert(gHal.lun4_gpt != NULL);

    uint8_t *hdr = gHal.lun4_gpt + 4096u; /* LBA 1 */
    memcpy(hdr, "EFI PART", 8u);
    putLe32(hdr + 8u, 0x00010000u);
    putLe32(hdr + 12u, 92u);
    putLe64(hdr + 24u, 1ULL); /* my_lba = 1 */
    putLe64(hdr + 72u, 2ULL); /* entries LBA */
    putLe32(hdr + 80u, 4u);   /* num entries */
    putLe32(hdr + 84u, 128u); /* entry size */

    uint8_t *ent = gHal.lun4_gpt + 2u * 4096u; /* LBA 2 */
    const char *names[2] = { "boot_a", "boot_b" };
    const uint64_t attrs[2] = { boot_a_attrs, boot_b_attrs };
    for (unsigned i = 0; i < 2; ++i) {
        uint8_t *e = ent + i * 128u;
        e[0] = 0x11u + (uint8_t)i; /* non-zero type GUID */
        putLe64(e + 32u, 100ULL + i * 16ULL);
        putLe64(e + 40u, 115ULL + i * 16ULL);
        putLe64(e + 48u, attrs[i]);
        for (size_t c = 0; names[i][c]; ++c) {
            putLe16(e + 56u + c * 2u, (uint16_t)(unsigned char)names[i][c]);
        }
    }
    /* Register dummy boot_a / boot_b partitions so native_ufs_part_find("boot_a") succeeds */
    halAddMemPart("boot_a", 100u, (uint8_t *)calloc(1u, 4096u), 1u, true);
    halAddMemPart("boot_b", 116u, (uint8_t *)calloc(1u, 4096u), 1u, true);
}

typedef struct {
    const char *name83; /* 11-byte uppercase 8.3 name, e.g. "ORNBTFW1TLV" */
    const uint8_t *data;
    uint32_t size;
} FatSeedFile;

/* Build a valid FAT16 partition (4K logical sectors -> 4K clusters) containing /IMAGE/<files>. */
static uint8_t *buildFat16Image(const FatSeedFile *files, unsigned nfiles, uint64_t *out_blocks) {
    /* Layout (4096 B sectors, 1 sector/cluster, 1 FAT of 4 sectors, 1 root dir sector):
     *   sector 0: BPB
     *   sectors 1..4: FAT16 (up to 8192 clusters)
     *   sector 5: root directory (128 entries -> 4096 B) containing "IMAGE" dir at cluster 2
     *   sector 6 (cluster 2): IMAGE directory
     *   sectors 7..: file data clusters (starting at cluster 3)
     */
    uint32_t total_clusters = 4u; /* cluster 2 = IMAGE dir + headroom */
    for (unsigned i = 0; i < nfiles; ++i) {
        total_clusters += (files[i].size + 4095u) / 4096u + 1u;
    }
    if (total_clusters < 4200u) total_clusters = 4200u; /* FAT16 requires >= 4085 clusters */
    uint64_t total_sectors = 6u + total_clusters;
    uint8_t *img = (uint8_t *)calloc(total_sectors, 4096u);
    assert(img != NULL);

    /* BPB */
    uint8_t *bpb = img;
    bpb[0] = 0xeb; bpb[1] = 0x3c; bpb[2] = 0x90;
    memcpy(bpb + 3, "MSDOS5.0", 8);
    putLe16(bpb + 11, 4096u);             /* bytes/sector */
    bpb[13] = 1u;                         /* sectors/cluster */
    putLe16(bpb + 14, 1u);                /* reserved sectors */
    bpb[16] = 1u;                         /* num FATs */
    putLe16(bpb + 17, 128u);              /* root entries (128 * 32 = 4096 = 1 sector) */
    putLe16(bpb + 19, 0u);
    bpb[21] = 0xf8u;
    putLe16(bpb + 22, 4u);                /* sectors/FAT (4 * 4096 / 2 = 8192 entries) */
    putLe32(bpb + 32, (uint32_t)total_sectors);
    memcpy(bpb + 54, "FAT16   ", 8);
    bpb[510] = 0x55; bpb[511] = 0xaa;

    uint8_t *fat = img + 1u * 4096u;
    putLe16(fat + 0u, 0xfff8u);
    putLe16(fat + 2u, 0xffffu);
    putLe16(fat + 4u, 0xffffu); /* cluster 2 (IMAGE dir) EOC */

    /* Root dir entry: IMAGE (directory, cluster 2) */
    uint8_t *root = img + 5u * 4096u;
    memcpy(root, "IMAGE      ", 11u);
    root[11] = 0x10u; /* ATTR_DIRECTORY */
    putLe16(root + 26u, 2u);

    /* IMAGE dir entries */
    uint8_t *imgdir = img + 6u * 4096u;
    uint16_t next_cl = 3u;
    for (unsigned i = 0; i < nfiles; ++i) {
        uint8_t *de = imgdir + i * 32u;
        memcpy(de, files[i].name83, 11u);
        de[11] = 0x20u; /* ATTR_ARCHIVE */
        uint16_t first_cl = next_cl;
        putLe16(de + 26u, first_cl);
        putLe32(de + 28u, files[i].size);

        uint32_t need_cl = (files[i].size + 4095u) / 4096u;
        if (need_cl == 0u) need_cl = 1u;
        for (uint32_t c = 0; c < need_cl; ++c) {
            uint16_t cl = (uint16_t)(first_cl + c);
            uint16_t next = (c + 1u < need_cl) ? (uint16_t)(cl + 1u) : 0xffffu;
            putLe16(fat + (size_t)cl * 2u, next);
            uint8_t *dst = img + (6u + (uint64_t)(cl - 2u)) * 4096u;
            uint32_t off = c * 4096u;
            if (off < files[i].size) {
                uint32_t take = files[i].size - off;
                if (take > 4096u) take = 4096u;
                memcpy(dst, files[i].data + off, take);
            }
        }
        next_cl = (uint16_t)(next_cl + need_cl);
    }

    *out_blocks = total_sectors;
    return img;
}

/* Build synthetic Qualcomm ELF32 split MDT (.b00 header + .b01 hash + .b02 loadable payload). */
static void buildSplitMdtFixture(uint8_t b00[256], uint32_t *b00_sz,
                                 uint8_t b01[64], uint32_t *b01_sz,
                                 uint8_t b02[128], uint32_t *b02_sz) {
    memset(b00, 0, 256);
    /* ELF32 header (52 B) + 3 program headers (3 * 32 = 96 B) = 148 B */
    b00[0] = 0x7f; b00[1] = 'E'; b00[2] = 'L'; b00[3] = 'F';
    b00[4] = 1u; /* ELFCLASS32 */
    b00[5] = 1u; /* ELFDATA2LSB */
    b00[6] = 1u; /* EV_CURRENT */
    putLe16(b00 + 16, 2u);   /* ET_EXEC */
    putLe16(b00 + 18, 164u); /* EM_QDSP6 */
    putLe32(b00 + 20, 1u);
    putLe32(b00 + 28, 52u);  /* e_phoff */
    putLe16(b00 + 40, 52u);  /* e_ehsize */
    putLe16(b00 + 42, 32u);  /* e_phentsize */
    putLe16(b00 + 44, 3u);   /* e_phnum */

    /* PH 0: headers (p_type=0, offset=0, filesz=148) */
    uint8_t *ph0 = b00 + 52u;
    putLe32(ph0 + 0, 0u);
    putLe32(ph0 + 4, 0u);
    putLe32(ph0 + 16, 148u);

    /* PH 1: hash segment (p_type=0, flags=QCOM_MDT_TYPE_HASH, offset=0x1000, filesz=64) */
    uint8_t *ph1 = b00 + 84u;
    putLe32(ph1 + 0, 0u);
    putLe32(ph1 + 4, 0x1000u);
    putLe32(ph1 + 8, 0x80000000u);
    putLe32(ph1 + 12, 0x80000000u);
    putLe32(ph1 + 16, 64u);
    putLe32(ph1 + 20, 64u);
    putLe32(ph1 + 24, QCOM_MDT_TYPE_HASH);

    /* PH 2: PT_LOAD relocatable segment (offset=0x2000, filesz=128, memsz=256) */
    uint8_t *ph2 = b00 + 116u;
    putLe32(ph2 + 0, 1u); /* PT_LOAD */
    putLe32(ph2 + 4, 0x2000u);
    putLe32(ph2 + 8, 0x80010000u);
    putLe32(ph2 + 12, 0x80010000u);
    putLe32(ph2 + 16, 128u);
    putLe32(ph2 + 20, 256u);
    putLe32(ph2 + 24, QCOM_MDT_RELOCATABLE | 0x5u);

    *b00_sz = 148u;
    for (unsigned i = 0; i < 64u; ++i) b01[i] = (uint8_t)(0xA0u + (i & 0x3fu));
    *b01_sz = 64u;
    for (unsigned i = 0; i < 128u; ++i) b02[i] = (uint8_t)(0x10u + i);
    *b02_sz = 128u;
}

/* ============================================================================
 * Portable Gate C Tests (Real Opd2515Firmware.c + FatVolume.c + QcomMdt.c)
 * ============================================================================ */
static const uint64_t kSlotActiveAttrs   = (3ULL << OPD_GPT_ATTR_PRIORITY_SHIFT) |
                                           (1ULL << OPD_GPT_ATTR_ACTIVE_BIT) |
                                           (1ULL << OPD_GPT_ATTR_SUCCESSFUL_BIT);
static const uint64_t kSlotInactiveAttrs = (2ULL << OPD_GPT_ATTR_PRIORITY_SHIFT) |
                                           (1ULL << OPD_GPT_ATTR_SUCCESSFUL_BIT);

static void testSlotAutoDetectAndEarlyUfsRetry(void) {
    halReset();
    /* Before UFS is ready, active slot returns default 'a' without caching it! */
    gHal.ufs_ready = false;
    assert(opd2515_fw_active_slot() == 'a');

    /* Now bring UFS up with slot _b active (higher priority + active bit). */
    gHal.ufs_ready = true;
    halInstallGpt(kSlotInactiveAttrs, kSlotActiveAttrs);

    assert(opd2515_fw_active_slot() == 'b');
    assert(strcmp(opd2515_fw_active_slot_name(), "_b") == 0);
}

static void testDualSlotBtRampatchFallbackAndPin(void) {
    halReset();
    halInstallGpt(kSlotActiveAttrs, kSlotInactiveAttrs);

    /* Simulate .310 on _a (only .tlv) and .500 on _b (both .tlv and .mbn). */
    const uint8_t tlvA[16] = "TLV_310_SLOT_A!";
    const uint8_t tlvB[16] = "TLV_500_SLOT_B!";
    const uint8_t mbnB[20] = "MBN_500_SLOT_B_OK!!";
    const uint8_t nvB[12]  = "NV_500_OK!!";

    FatSeedFile fA[] = { { "ORNBTFW1TLV", tlvA, sizeof(tlvA) } };
    FatSeedFile fB[] = {
        { "ORNBTFW1TLV", tlvB, sizeof(tlvB) },
        { "ORNBTFW1MBN", mbnB, sizeof(mbnB) },
        { "ORNNV10 BIN", nvB,  sizeof(nvB)  },
    };
    uint64_t blkA = 0, blkB = 0;
    uint8_t *imgA = buildFat16Image(fA, 1u, &blkA);
    uint8_t *imgB = buildFat16Image(fB, 3u, &blkB);

    /* Corrupt bluetooth_a FAT header so primary _a fails -> must auto-fallback to bluetooth_b! */
    memset(imgA, 0x55, 512u);
    halAddMemPart("bluetooth_a", 10000u, imgA, blkA, true);
    halAddMemPart("bluetooth_b", 20000u, imgB, blkB, true);

    uint8_t *buf = NULL;
    uint32_t sz = 0;
    char used[32] = {0};
    assert(opd2515_fw_read_slot_file("bluetooth", "image/ornbtfw1.tlv", &buf, &sz, used, sizeof(used)) == 0);
    assert(strcmp(used, "bluetooth_b") == 0);
    assert(sz == sizeof(tlvB) && memcmp(buf, tlvB, sz) == 0);
    opd2515_fw_free_buf(buf, sz);

    /* Combine with real Opd2515BtProto.h rampatch retry: if controller rejects .tlv, select .mbn! */
    OpdBtFwRetry retry;
    opd_bt_fw_retry_init(&retry, false); /* start with .tlv */
    assert(!retry.use_mbn);
    assert(opd_bt_fw_retry_failed(&retry, opd_bt_fw_rejected(true, 0x01)));
    assert(retry.use_mbn);
    assert(opd2515_fw_read_slot_file("bluetooth", "image/ornbtfw1.mbn", &buf, &sz, used, sizeof(used)) == 0);
    assert(strcmp(used, "bluetooth_b") == 0);
    assert(sz == sizeof(mbnB) && memcmp(buf, mbnB, sz) == 0);
    opd2515_fw_free_buf(buf, sz);

    /* Boot-arg pin `fw_slot=a` MUST refuse silent fallback to bluetooth_b when bluetooth_a is corrupt! */
    opd2515_fw_host_reset_state();
    snprintf(gHal.boot_arg_fw_slot, sizeof(gHal.boot_arg_fw_slot), "a");
    buf = NULL; sz = 0;
    assert(opd2515_fw_read_slot_file("bluetooth", "image/ornbtfw1.tlv", &buf, &sz, used, sizeof(used)) != 0);
    assert(buf == NULL && sz == 0);

    /* Anti-mix invariant (OPD_FW_READ_FILE_MISSING): when active bluetooth_a has a VALID FAT volume
     * that lacks .mbn (e.g. .310 slot_a + .500 slot_b), MUST NOT cross-slot fallback to bluetooth_b! */
    halReset();
    halInstallGpt(kSlotActiveAttrs, kSlotInactiveAttrs);
    uint64_t blkA2 = 0, blkB2 = 0;
    uint8_t *imgA2 = buildFat16Image(fA, 1u, &blkA2); /* only ornbtfw1.tlv, valid FAT */
    uint8_t *imgB2 = buildFat16Image(fB, 3u, &blkB2); /* has ornbtfw1.mbn */
    halAddMemPart("bluetooth_a", 10000u, imgA2, blkA2, true);
    halAddMemPart("bluetooth_b", 20000u, imgB2, blkB2, true);
    buf = NULL; sz = 0; used[0] = '\0';
    assert(opd2515_fw_read_slot_file("bluetooth", "image/ornbtfw1.mbn", &buf, &sz, used, sizeof(used)) != 0);
    assert(buf == NULL && sz == 0);
    assert(strcmp(used, "bluetooth_a") == 0);
}

static void testSplitMdtReconstructionAndFaultInjection(void) {
    halReset();
    halInstallGpt(kSlotActiveAttrs, kSlotInactiveAttrs);

    uint8_t b00[256], b01[64], b02[128];
    uint32_t s00 = 0, s01 = 0, s02 = 0;
    buildSplitMdtFixture(b00, &s00, b01, &s01, b02, &s02);

    FatSeedFile modemFiles[] = {
        { "WPSS    B00", b00, s00 },
        { "WPSS    B01", b01, s01 },
        { "WPSS    B02", b02, s02 },
    };
    uint64_t blkM = 0;
    uint8_t *imgM = buildFat16Image(modemFiles, 3u, &blkM);
    halAddMemPart("modem_a", 30000u, imgM, blkM, true);

    void *h = NULL;
    uint64_t totalSz = 0;
    assert(opd2515_fw_open("modem:wpss", &h, &totalSz) == 0);
    assert(h != NULL && totalSz == 0x2080ULL);

    /* Parse joined split MDT through production qcom_mdt_parse via opd2515_fw_read */
    QcomMdtImage mdt;
    memset(&mdt, 0, sizeof(mdt));
    assert(qcom_mdt_parse(&mdt, totalSz, opd2515_fw_read, h) == QcomMdtOk);
    assert(mdt.elf64 == 0u && mdt.count == 3u && mdt.hash == 1 && mdt.relocatable == 1u);
    assert(qcom_mdt_span(&mdt) >= 0x1000ULL);

    uint8_t readHash[64] = {0};
    uint8_t readSeg[128] = {0};
    uint8_t readGap[32]  = {0};
    memset(readGap, 0xff, sizeof(readGap));
    assert(opd2515_fw_read(h, 0x1000ULL, readHash, sizeof(readHash)) == 0);
    assert(memcmp(readHash, b01, sizeof(readHash)) == 0);
    assert(opd2515_fw_read(h, 0x2000ULL, readSeg, sizeof(readSeg)) == 0);
    assert(memcmp(readSeg, b02, sizeof(readSeg)) == 0);
    /* Gap between pieces must read as zero */
    assert(opd2515_fw_read(h, 0x1800ULL, readGap, sizeof(readGap)) == 0);
    for (size_t i = 0; i < sizeof(readGap); ++i) assert(readGap[i] == 0u);
    opd2515_fw_close(h);

    /* Fault injection across read countdowns 1..6 exercises BOTH fat_mount failure AND
     * post-IOMallocData fat_read failure with 0 leaks under ASan. */
    unsigned faultFailures = 0u;
    for (int cd = 1; cd <= 6; ++cd) {
        gHal.fail_read_countdown = cd;
        uint8_t *badBuf = NULL;
        uint32_t badSz = 0;
        int frc = opd2515_fw_read_part_file("modem_a", "image/wpss.b02", &badBuf, &badSz);
        if (frc == 0) {
            opd2515_fw_free_buf(badBuf, badSz);
        } else {
            assert(badBuf == NULL && badSz == 0);
            faultFailures++;
        }
    }
    assert(faultFailures >= 4u);
    gHal.fail_read_countdown = 0;
}

static int runRealPartitionMatrix(int argc, char **argv) {
    halReset();
    const char *slot_arg = "a";
    uint64_t next_lba = 10000u;
    const char *probe_specs[16];
    unsigned nprobes = 0;
    const char *slot_reads[16];
    unsigned nreads = 0;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--slot") == 0 && i + 1 < argc) {
            slot_arg = argv[++i];
        } else if (strcmp(argv[i], "--real-part") == 0 && i + 1 < argc) {
            const char *spec = argv[++i];
            const char *eq = strchr(spec, '=');
            if (!eq) { fprintf(stderr, "Bad --real-part: %s\n", spec); halReset(); return 2; }
            char pname[48];
            size_t nlen = (size_t)(eq - spec);
            if (nlen == 0 || nlen >= sizeof(pname)) { halReset(); return 2; }
            memcpy(pname, spec, nlen);
            pname[nlen] = '\0';
            halAddFilePart(pname, next_lba, eq + 1);
            next_lba += gHal.parts[gHal.part_count - 1].blocks + 1024u;
        } else if (strcmp(argv[i], "--open") == 0 && i + 1 < argc) {
            if (nprobes >= 16u) { fprintf(stderr, "Too many --open args\n"); halReset(); return 2; }
            probe_specs[nprobes++] = argv[++i];
        } else if (strcmp(argv[i], "--read-slot") == 0 && i + 1 < argc) {
            if (nreads >= 16u) { fprintf(stderr, "Too many --read-slot args\n"); halReset(); return 2; }
            slot_reads[nreads++] = argv[++i]; /* format: base:path */
        }
    }

    if (slot_arg[0] == 'b') {
        halInstallGpt(kSlotInactiveAttrs, kSlotActiveAttrs);
    } else {
        halInstallGpt(kSlotActiveAttrs, kSlotInactiveAttrs);
    }

    printf("REAL-FW-REPLAY: active_slot=_%c\n", opd2515_fw_active_slot());
    for (unsigned i = 0; i < nprobes; ++i) {
        void *h = NULL;
        uint64_t sz = 0;
        int rc = opd2515_fw_open(probe_specs[i], &h, &sz);
        if (rc != 0) {
            fprintf(stderr, "FAIL: opd2515_fw_open(%s) rc=%d\n", probe_specs[i], rc);
            halReset();
            return 4;
        }
        QcomMdtImage mdt;
        int mrc = qcom_mdt_parse(&mdt, sz, opd2515_fw_read, h);
        opd2515_fw_close(h);
        if (mrc != QcomMdtOk) {
            fprintf(stderr, "FAIL: qcom_mdt_parse(%s) rc=%d\n", probe_specs[i], mrc);
            halReset();
            return 4;
        }
        printf("  OK open %-20s size=%llu KiB elf%u ph=%u reloc=%u span=0x%llx\n",
               probe_specs[i], (unsigned long long)(sz >> 10), mdt.elf64 ? 64u : 32u,
               mdt.count, mdt.relocatable, (unsigned long long)qcom_mdt_span(&mdt));
    }

    for (unsigned i = 0; i < nreads; ++i) {
        const char *colon = strchr(slot_reads[i], ':');
        if (!colon) { halReset(); return 2; }
        char base[32];
        size_t blen = (size_t)(colon - slot_reads[i]);
        if (blen == 0 || blen >= sizeof(base)) { halReset(); return 2; }
        memcpy(base, slot_reads[i], blen);
        base[blen] = '\0';
        const char *fpath = colon + 1;
        uint8_t *buf = NULL;
        uint32_t sz = 0;
        char used[32] = {0};
        int rc = opd2515_fw_read_slot_file(base, fpath, &buf, &sz, used, sizeof(used));
        if (rc != 0 || !buf || sz == 0) {
            fprintf(stderr, "FAIL: opd2515_fw_read_slot_file(%s, %s) rc=%d\n", base, fpath, rc);
            halReset();
            return 4;
        }
        printf("  OK read %-12s %-24s -> %s (%u B)\n", base, fpath, used, sz);
        opd2515_fw_free_buf(buf, sz);
    }

    halReset();
    printf("PASS: real firmware partition replay\n");
    return 0;
}

int main(int argc, char **argv) {
    if (argc > 1) {
        return runRealPartitionMatrix(argc, argv);
    }
    testSlotAutoDetectAndEarlyUfsRetry();
    testDualSlotBtRampatchFallbackAndPin();
    testSplitMdtReconstructionAndFaultInjection();
    halReset();
    printf("PASS: fw_loader_replay_host_test (3/3 suites: A/B GPT slot, BT .310/.500 fallback+pin, split MDT + UFS fault injection + ASan/UBSan)\n");
    return 0;
}
