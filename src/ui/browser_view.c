/*
 * frank-prince — the ROM browser's picture (see browser_view.h)
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "browser_view.h"

#include <stdio.h>
#include <string.h>

#include "princelogo.h"
#include "ui_core.h"

/* ---- pixel icons: one character a pixel, '.' clear ---- */

typedef struct {
    int w, h;
    const char *const *rows;
} icon_t;

static const char *const folder_rows[] = {
    "DDDDD.........",
    "DGGGGD........",
    "DDDDDDDDDDDDDD",
    "DGGGGGGGGGGGGD",
    "DGGGGGGGGGGGGD",
    "DGGGGGGGGGGGGD",
    "DGGGGGGGGGGGGD",
    "DGGGGGGGGGGGGD",
    "DDDDDDDDDDDDDD",
};
static const char *const cart_rows[] = {   /* a floppy: the shareware went round on them */
    "KKKKKKKKKKK.",
    "KKWWWWWWWKKK",
    "KKWWWWWWWKKK",
    "KKKKKKKKKKKK",
    "KKKKKKKKKKKK",
    "KKMMMMMMMMKK",
    "KKMRRRRRRMKK",
    "KKMMMMMMMMKK",
    "KKMMMMMMMMKK",
    "KKKKKKKKKKKK",
};
static const char *const up_rows[] = {
    "...##...",
    "..####..",
    ".######.",
    "##.##.##",
    "...##...",
    "...##...",
    "...#####",
    "...#####",
};
static const char *const file_rows[] = {
    "MMMMMM..",
    "M....MM.",
    "M....MMM",
    "M......M",
    "M......M",
    "M......M",
    "M......M",
    "MMMMMMMM",
};
static const icon_t icon_folder = {14, 9, folder_rows};
static const icon_t icon_cart = {12, 10, cart_rows};
static const icon_t icon_up = {8, 8, up_rows};
static const icon_t icon_file = {8, 8, file_rows};

/* the cartridge drawn for a game without box art takes its colours from the
 * art entries (bv_placeholder_palette), so they fade with the detail */
enum { PH_GREY, PH_GREY_MID, PH_GREY_DARK, PH_ACCENT, PH_GOLD, PH_GOLD_DARK, PH_COUNT };

void bv_placeholder_palette(void) {
    static const uint32_t rgb[PH_COUNT] = {RGB_GREY, RGB_GREY_MID, RGB_GREY_DARK, RGB_ACCENT, RGB_GOLD, RGB_GOLD_DARK};
    for (int i = 0; i < PH_COUNT; i++) pal_set(ART_BASE + i, rgb[i]);
}

static uint8_t icon_colour(char c) {
    static const char keys[] = "WMKRGD";   /* in PH_* order */
    if (c == '#') c = 'M';
    const char *k = strchr(keys, c);
    if (!k) return 0;
    static const uint8_t flat[PH_COUNT] = {C_GREY, C_GREY_MID, C_GREY_DARK, C_ACCENT, C_GOLD, C_GOLD_DARK};
    return flat[k - keys];
}

static void draw_icon(const icon_t *ic, int x, int y) {
    for (int j = 0; j < ic->h; j++)
        for (int i = 0; i < ic->w; i++) {
            char c = ic->rows[j][i];
            if (c != '.') gfx_fill(x + i, y + j, 1, 1, icon_colour(c));
        }
}

void bv_clean_name(const char *file, char *out, int n) {
    snprintf(out, (size_t)n, "%s", file);
    char *dot = strrchr(out, '.');
    if (dot && dot != out) *dot = 0;
    for (;;) {
        int l = (int)strlen(out);
        while (l > 0 && out[l - 1] == ' ') out[--l] = 0;
        if (l < 3 || (out[l - 1] != ')' && out[l - 1] != ']')) break;
        char open = out[l - 1] == ')' ? '(' : '[';
        char *o = strrchr(out, open);
        if (!o || o == out) break;
        *o = 0;
    }
    if (!out[0]) snprintf(out, (size_t)n, "%s", file);
}

void bv_collapse_space(char *s) {
    char *const start = s;
    char *d = s;
    bool gap = false;
    for (; *s; s++) {
        if (*s == ' ' || *s == '\n' || *s == '\r' || *s == '\t') {
            gap = true;
            continue;
        }
        if (gap && d != start) *d++ = ' ';   /* one space for the run; none at the start */
        *d++ = *s;
        gap = false;
    }
    *d = 0;
}

/* ---- the page ---- */

void bv_draw_page(const char *board, const char *version) {
    gfx_fill(0, 0, GFX_W, BV_HEADER_H, C_BAR);
    gfx_fill(0, BV_HEADER_H - 2, GFX_W, 2, C_ACCENT_DARK);
    gfx_fill(0, BV_HEADER_H, GFX_W, BV_FOOTER_Y - BV_HEADER_H, C_BG);
    gfx_fill(0, BV_FOOTER_Y, GFX_W, GFX_H - BV_FOOTER_Y, C_BAR);
    gfx_hline(0, BV_FOOTER_Y, GFX_W, C_DIVIDER);

    princelogo_draw(BV_LOGO_X, 13, LOGO_FRANK_SMALL);
    princelogo_draw(BV_LOGO_X + princelogo_width(LOGO_FRANK_SMALL) + 12, 13, LOGO_PRINCE_SMALL);

    char right[48];
    snprintf(right, sizeof right, "%s  \xC2\xB7  v%s", board, version);
    text_level_max(9);
    text_draw(&font_small, GFX_W - 24 - text_width(&font_small, right, -1), 31, right, RAMP_CHROME);
    text_level_max(15);
}


/* ---- the list ---- */

static void size_text(char *buf, size_t n, uint32_t size) {
    if (!size) buf[0] = 0;
    else if (size >= 1024 * 1024) snprintf(buf, n, "%lu.%lu MB", (unsigned long)(size >> 20), (unsigned long)((size >> 10) % 1024 * 10 / 1024));
    else snprintf(buf, n, "%lu KB", (unsigned long)((size + 1023) >> 10));
}

void bv_draw_row(const bv_t *v, int i, int y, bool chosen) {
    const bv_entry_t *e = v->entry(i, v->ctx);
    const int x = BV_LIST_X;
    uint8_t text_ramp = RAMP_TEXT, dim_ramp = RAMP_MUTED;
    if (chosen) {
        gfx_round_rect(x - 8, y, BV_LIST_W + 16, BV_ROW_H - 2, 7, RAMP_ACCENT);
        text_ramp = dim_ramp = RAMP_ONSEL;
    }
    const icon_t *ic = e->kind == BV_DIR ? &icon_folder : e->kind == BV_ROM ? &icon_cart
                     : e->kind == BV_UP ? &icon_up : &icon_file;
    draw_icon(ic, x + (14 - ic->w) / 2, y + (BV_ROW_H - 2 - ic->h) / 2);
    int name_x = x + 22, name_w = BV_LIST_W - 22;
    if ((e->kind == BV_ROM || e->kind == BV_FILE) && !text_is_crisp()) {   /* composite: the name, all the width */
        char s[16];
        size_text(s, sizeof s, e->size);
        int sw = text_width(&font_small, s, -1);
        text_level_max(chosen ? 12 : 15);
        text_draw(&font_small, x + BV_LIST_W - sw, y + 16, s, dim_ramp);
        text_level_max(15);
        name_w -= sw + 10;
    }
    const char *name = e->kind == BV_UP ? ".." : e->name;
    if (e->kind == BV_DIR) {
        text_draw_fit(&font_bold, name_x, y + 17, name_w, name, text_ramp);
    } else {
        /* the ROM's name without its extension */
        char n[256];
        snprintf(n, sizeof n, "%s", name);
        char *dot = strrchr(n, '.');
        if (dot && e->kind == BV_ROM) *dot = 0;
        text_draw_fit(&font_body, name_x, y + 17, name_w, n, text_ramp);
    }
}

void bv_draw_list(const bv_t *v) {
    /* the path, as a breadcrumb, and how many entries */
    char count[24];
    snprintf(count, sizeof count, "%d", v->count);
    int cw = text_width(&font_small, count, -1);
    text_draw(&font_small, BV_LIST_X + BV_LIST_W - cw, 80, count, RAMP_MUTED);
    text_draw_fit(&font_small, BV_LIST_X, 80, BV_LIST_W - cw - 20, v->path, RAMP_ACCENT);

    for (int r = 0; r < BV_ROWS && v->top + r < v->count; r++) {
        int i = v->top + r;
        bv_draw_row(v, i, BV_LIST_Y + r * BV_ROW_H, i == v->sel);
    }
    const int tx = BV_LIST_X + BV_LIST_W + 12;
    if (v->count <= BV_ROWS) {
        /* the panels' divider, where the scroll bar would be: with a scroll
         * bar a line beside it would only double it */
        gfx_fill(tx, BV_HEADER_H + 16, 1, BV_FOOTER_Y - BV_HEADER_H - 32, C_DIVIDER);
    } else {
        const int ty = BV_LIST_Y, th = BV_ROWS * BV_ROW_H - 2;
        gfx_fill(tx, ty, 2, th, C_DIVIDER);
        int h = th * BV_ROWS / v->count;
        if (h < 16) h = 16;
        int y = ty + (th - h) * v->top / (v->count - BV_ROWS);
        gfx_fill(tx, y, 2, h, C_GREY_MID);
    }
    if (v->count == 0) text_draw(&font_body, BV_LIST_X, BV_LIST_Y + 17, "This folder is empty", RAMP_MUTED);
}

/* ---- the detail ---- */

/* A game without a title screen: its name on a dark plate */
static void draw_plate(int x, int y, int w, int h, const char *name) {
    gfx_fill(x, y, w, h, C_GREY_DARK);
    gfx_fill(x + 3, y + 3, w - 6, h - 6, C_BAR);
    text_draw(&font_title, x + (w - text_width(&font_title, name, w - 20)) / 2, y + h / 2 + 10, name, RAMP_ACCENT);
}

void bv_draw_detail(const bv_t *v, int dx) {
    const int ax = BV_DETAIL_X + dx, ay = BV_ART_Y;
    const bv_entry_t *e = v->count ? v->entry(v->sel, v->ctx) : NULL;
    if (!e || e->kind != BV_ROM) return;
    /* the game's own title screen, 1:1 */
    if (v->art) {
        gfx_shadow(ax, ay + 6, v->art->w, v->art->h, 4, 14, 11, RAMP_SHADOW);
        gfx_blit(ax, ay, v->art->px, v->art->w, v->art->h, v->art->w, ART_BASE, 1, 4, -1);
    } else {
        gfx_shadow(ax, ay + 6, BV_ART_W, BV_ART_H, 4, 14, 9, RAMP_SHADOW);
        draw_plate(ax, ay, BV_ART_W, BV_ART_H, "PRINCE");
    }
    /* under it: the title, the facts, the description */
    const int tx = BV_DETAIL_X, tw = BV_DETAIL_W;
    int y = ay + BV_ART_H + 34;
    text_draw_fit(&font_head, tx, y, tw, v->title ? v->title : e->name, RAMP_TEXT);
    y += 22;
    char facts[128];
    const char *const part[] = {v->year, v->publisher, v->players};
    size_t at = 0;
    facts[0] = 0;
    for (int i = 0; i < 3; i++)
        if (part[i] && at < sizeof facts) at += (size_t)snprintf(facts + at, sizeof facts - at, "%s%s", at ? "  \xC2\xB7  " : "", part[i]);
    text_draw_fit(&font_small, tx, y, tw, facts, RAMP_ACCENT);
    y += 22;
    if (v->desc && v->desc[0]) {
        const int max_lines = (BV_FOOTER_Y - 6 - y) / 19 + 1;
        text_level_max(12);
        text_draw_wrap(&font_body, tx, y, tw, 19, max_lines, v->desc, RAMP_TEXT, true);
        text_level_max(15);
    }
}


/* ---- the footer: the pad's buttons as on the pad ---- */

void bv_draw_footer(const bv_t *v) {
    const int y = BV_FOOTER_Y + 13;
    int x = 24;
    if (v->count) x = ui_hint(x, y, UI_BTN_A, "Play");
    x = ui_hint(x, y, UI_BTN_MENU, "Settings");
    if (v->note) {
        text_level_max(13);
        text_draw(&font_small, x + 6, y + 18, v->note, RAMP_ACCENT);
        text_level_max(15);
    } else if (v->count) {
        char pos[24];
        snprintf(pos, sizeof pos, "%d / %d", v->sel + 1, v->count);
        text_level_max(9);
        text_draw(&font_small, GFX_W - 24 - text_width(&font_small, pos, -1), y + 18, pos, RAMP_CHROME);
        text_level_max(15);
    }
}
