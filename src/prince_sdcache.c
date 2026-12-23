/*
 * frank-prince — a cache of the SD card's sectors in PSRAM, under FatFs
 * (CMakeLists.txt wraps its disk_read and disk_write).
 *
 * The game is a thousand small files in long folders, and FatFs goes through
 * a folder a sector at a time for each: a level took sixteen seconds. Small
 * reads come from here, eight sectors (4 KB, most of the files) at a time
 * from the card; long ones go straight to it; writes go through.
 *
 * Core 0 only, as FatFs is.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "ff.h"
#include "diskio.h"
#include "frank/platform.h"

DRESULT __real_disk_read(BYTE pdrv, BYTE *buf, LBA_t sector, UINT count);
DRESULT __real_disk_write(BYTE pdrv, const BYTE *buf, LBA_t sector, UINT count);
DSTATUS __real_disk_initialize(BYTE pdrv);

#define SECTOR 512u
#define LINE 8u            /* sectors */
#define SETS 128u
#define WAYS 4u            /* 2 MB in all */
#define SMALL 16u          /* sectors: longer reads pass by */

static uint8_t (*data)[LINE * SECTOR];
static struct { uint32_t line; uint32_t used; bool ok; } tags[SETS][WAYS];
static uint32_t clock_;

static void forget(void) { memset(tags, 0, sizeof tags); }

static int find(uint32_t line) {
    const uint32_t s = line % SETS;
    for (uint32_t w = 0; w < WAYS; w++)
        if (tags[s][w].ok && tags[s][w].line == line) return (int)(s * WAYS + w);
    return -1;
}

static int fill(BYTE pdrv, uint32_t line) {
    const uint32_t s = line % SETS;
    uint32_t w = 0;
    for (uint32_t k = 0; k < WAYS; k++) {
        if (!tags[s][k].ok) {
            w = k;
            break;
        }
        if (tags[s][k].used < tags[s][w].used) w = k;
    }
    tags[s][w].ok = false;
    if (__real_disk_read(pdrv, data[s * WAYS + w], (LBA_t)line * LINE, LINE) != RES_OK) return -1;
    tags[s][w].line = line;
    tags[s][w].ok = true;
    return (int)(s * WAYS + w);
}

DRESULT __wrap_disk_read(BYTE pdrv, BYTE *buf, LBA_t sector, UINT count) {
    if (!data && frank_psram_size()) data = frank_psram_malloc(SETS * WAYS * LINE * SECTOR);
    if (!data || count > SMALL) return __real_disk_read(pdrv, buf, sector, count);
    while (count) {
        const uint32_t line = (uint32_t)(sector / LINE), at = (uint32_t)(sector % LINE);
        const UINT n = count < LINE - at ? count : LINE - at;
        int k = find(line);
        if (k < 0) k = fill(pdrv, line);
        if (k < 0) {   /* the card's last few sectors, or an error: as asked */
            const DRESULT r = __real_disk_read(pdrv, buf, sector, n);
            if (r != RES_OK) return r;
        } else {
            tags[k / WAYS][k % WAYS].used = ++clock_;
            memcpy(buf, data[k] + at * SECTOR, n * SECTOR);
        }
        buf += n * SECTOR;
        sector += n;
        count -= n;
    }
    return RES_OK;
}

DRESULT __wrap_disk_write(BYTE pdrv, const BYTE *buf, LBA_t sector, UINT count) {
    for (uint32_t line = (uint32_t)(sector / LINE); data && line <= (uint32_t)((sector + count - 1) / LINE); line++) {
        const int k = find(line);
        if (k >= 0) tags[k / WAYS][k % WAYS].ok = false;
    }
    return __real_disk_write(pdrv, buf, sector, count);
}

DSTATUS __wrap_disk_initialize(BYTE pdrv) {
    forget();   /* another card, perhaps */
    return __real_disk_initialize(pdrv);
}
