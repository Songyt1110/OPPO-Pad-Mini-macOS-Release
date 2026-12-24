// SPDX-License-Identifier: BSD-2-Clause-Patent
// opd-settings.h: the tablet's own settings, one "key value" per line in a file that the control centre writes and the root daemons read.
// Keys and ranges are those of opd-tuned.c; whatever is not a known key with a number in its range is ignored.
#pragma once
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define OPD_SETTINGS_DIR  "/Library/Application Support/org.unixnu.OPDTune"
#define OPD_SETTINGS_FILE OPD_SETTINGS_DIR "/settings"
#define OPD_SETTINGS_NOTE "org.unixnu.opd.tune"      // posted after the file has changed
#define OPD_ENERGY_NOTE   "org.unixnu.opd.energy"    // its state: 0x100 | 0x10 for the adapter (else the battery) | energy mode 0..2

// The file as text; an empty text when there is none. No links, nothing large.
static inline void opdSettingsRead(char *text, size_t size) {
    text[0] = 0;
    const int fd = open(OPD_SETTINGS_FILE, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    struct stat st;
    if (fd < 0) return;
    if (fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_size > 0 && (size_t)st.st_size < size) {
        const ssize_t n = read(fd, text, size - 1);
        text[n > 0 ? n : 0] = 0;
    }
    close(fd);
}

static inline long opdSetting(const char *text, const char *key, long lo, long hi, long otherwise) {
    const size_t len = strlen(key);
    for (const char *p = text; p && *p; p = strchr(p, '\n'), p = p ? p + 1 : NULL) {
        if (strncmp(p, key, len) != 0 || p[len] != ' ') continue;
        char *end = NULL;
        const long v = strtol(p + len + 1, &end, 10);
        return end != p + len + 1 && (*end == '\n' || *end == 0) && v >= lo && v <= hi ? v : otherwise;
    }
    return otherwise;
}

// Must a value be sent? has: what was sent last, or the stock value at the start of the program. taken: the driver took it from this run of the
// program. settled: the system is up for long enough that the driver may have something else than its own stock value.
static inline int opdMustSend(long want, long has, int taken, int settled, long stock) {
    if (want != has) return 1;
    return !taken && (settled || want != stock);
}
