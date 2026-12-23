/*
 * frank-prince — a picture in a palette of its own, drawn with gfx_blit at a
 * base index (theme.h's ART_BASE): box art (romdb.c reads it ready from
 * metadata.bin), or made here from RGB555 (art_make: scaled, reduced by
 * median cut; the controls page's glow, the host previews).
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define ART_MAX_W 320
#define ART_MAX_H 200
#define ART_MAX_COLORS 88

typedef struct {
    int w, h;
    int ncolors;
    uint32_t pal[ART_MAX_COLORS];   /* 0xRRGGBB */
    uint8_t px[ART_MAX_W * ART_MAX_H];
} art_t;

/* src: sw x sh RGB555 (x1R5G5B5, little-endian words); scaled to dw x dh
 * (at most ART_MAX_W x ART_MAX_H), reduced to at most maxc colours (median
 * cut). false: sizes out of range. */
bool art_make(art_t *a, const uint16_t *src, int sw, int sh, int dw, int dh, int maxc);
