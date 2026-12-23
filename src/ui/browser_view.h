/*
 * frank-prince — the game list's picture: the games on the left, the chosen
 * one (its title screen, title, facts, description) on the right. Drawing
 * only; browser.c owns the list.
 *
 *   header   0..51     logo, board and version
 *   list     16..271   the directory, its path above it
 *   detail   296..615  the title screen 320x200, under it the title,
 *                      the facts and the description
 *   footer   428..479  the buttons
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "art.h"

#define BV_HEADER_H 52
#define BV_LOGO_X 24        /* the logo's left edge: the screens' titles start there too */
#define BV_FOOTER_Y 428
#define BV_LIST_X 24        /* the list's icons and the path line up with the logo */
#define BV_LIST_W 240       /* to the sizes' right edge; the chosen row reaches 8 beyond */
#define BV_LIST_Y 92        /* the first row */
#define BV_ROW_H 26
#define BV_ROWS 12
#define BV_DETAIL_X 296
#define BV_DETAIL_W (640 - 24 - BV_DETAIL_X)
#define BV_ART_W 320
#define BV_ART_H 200
#define BV_ART_Y 68

typedef enum { BV_UP, BV_DIR, BV_ROM, BV_FILE } bv_kind_t;

typedef struct {
    const char *name;
    bv_kind_t kind;
    uint32_t size;
} bv_entry_t;

typedef struct {
    const char *path;               /* shown above the list */
    const bv_entry_t *(*entry)(int i, void *ctx);
    void *ctx;
    int count, sel, top;            /* top: the first row shown */
    /* the chosen entry */
    const art_t *art;               /* NULL: a cartridge drawn instead */
    const char *title;              /* NULL: the entry's name */
    const char *year, *publisher, *genre, *players, *desc;
    const char *note;               /* the footer's line instead of the position (a countdown) */
} bv_t;

/* A file name as a title: no extension, no trailing (...) or [...] tags
 * ("Castlevania (USA) (Rev 1).md" -> "Castlevania") */
void bv_clean_name(const char *file, char *out, int n);
/* Runs of white space (the XML's line breaks) as one space, in place */
void bv_collapse_space(char *s);

/* The art entries for a detail without box art (its cartridge or icon) */
void bv_placeholder_palette(void);

/* The header, footer and empty panels, into the current target */
void bv_draw_page(const char *board, const char *version);
/* The list (path, rows, scroll bar) */
void bv_draw_list(const bv_t *v);
/* The detail column; art at a horizontal offset dx (a slide). Its text at
 * the current text_level_max (a fade) */
void bv_draw_detail(const bv_t *v, int dx);
/* The footer's buttons for the chosen entry */
void bv_draw_footer(const bv_t *v);
/* One row of the list, at screen y, chosen or not */
void bv_draw_row(const bv_t *v, int i, int y, bool chosen);
/* The rectangles they own: for ui_back_restore / ui_present_rect */
#define BV_LIST_RECT BV_LIST_X - 8, BV_HEADER_H + 4, BV_LIST_W + 20, BV_FOOTER_Y - BV_HEADER_H - 8
#define BV_DETAIL_RECT BV_DETAIL_X - 24, BV_HEADER_H + 4, 640 - BV_DETAIL_X + 24, BV_FOOTER_Y - BV_HEADER_H - 8
#define BV_FOOTER_RECT 0, BV_FOOTER_Y + 1, 640, 480 - BV_FOOTER_Y - 1
