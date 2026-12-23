/*
 * frank-prince — the welcome screen (see welcome.h): a palace over the water
 * by night, going by in three depths under the moon, its lights and all of it
 * again, rippled, in the water; PRINCE in bevelled letters over it.
 *
 * ui_bg holds the letters and the text over C_HOLE; the scene is drawn
 * straight onto the screen in the holes (spans[]: where they are), a line at
 * a time from the vertical blank on, ahead of the beam: 320x240 of it, each
 * pixel 2x2.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "welcome.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "princelogo.h"
#include "ui_core.h"

/* the colours, in the art entries: the scene's, then the same in the water */
#define T_SKY 0
#define N_SKY 20
#define T_MOON 20
#define N_MOON 5
#define T_FAR 25
#define N_FAR 6
#define T_MID 31
#define N_MID 6
#define T_NEAR 37
#define N_NEAR 4
#define T_LAMP 41
#define N_TONES 43
#define C_HOLE (ART_BASE + 2 * N_TONES)
#define CLEAR 255

#define LOGO_Y 82
#define SUB_Y 236
#define FOOT1_Y 436
#define FOOT2_Y 456
#define FRAMES 600
#define COLS (GFX_W / 2)
#define ROWS (GFX_H / 2)
#define SHORE 188                 /* the water's edge, rows */
#define LOOP 512                  /* a layer's length before it comes round */

static uint32_t hash2(int x, int y) {
    uint32_t h = (uint32_t)x * 0x8DA6B343u ^ (uint32_t)y * 0xD8163841u;
    h ^= h >> 13;
    h *= 0x85EBCA6Bu;
    return h ^ (h >> 16);
}
static int lim(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }
static const uint8_t bayer[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};

/* ---- the scene ---- */

static uint8_t sky[SHORE][COLS] UI_PSRAM_BSS;
static uint8_t layer[3][SHORE][LOOP] UI_PSRAM_BSS;    /* far, mid, near; CLEAR: see-through */
static const uint8_t base_of[3] = {T_FAR, T_MID, T_NEAR}, tones_of[3] = {N_FAR, N_MID, N_NEAR};
static int now;                                       /* the layer being built */

/* a run of a round or flat body, x0..x1 of it from cx - r to cx + r: lit from
 * the right, where the moon is */
static void run(int y, int cx, float w, float r) {
    if (y < 0 || y >= SHORE || w <= 0) return;
    const int n = tones_of[now];
    for (int x = (int)ceilf(-w); x <= (int)floorf(w); x++) {
        const float at = r > 0 ? (x + r) / (2 * r) : 0.3f;
        const int px = (cx + x) & (LOOP - 1);
        const int t = (int)(at * at * (n - 1) * 16) + bayer[y & 3][px & 3] - 4;
        layer[now][y][px] = (uint8_t)(base_of[now] + lim(t >> 4, 0, n - 1));
    }
}

/* an onion dome whose foot is at y: as wide as r at its belly, drawn in to
 * a point */
static void dome(int cx, int y, int r) {
    const int h = r * 17 / 10;
    for (int k = 0; k < h; k++) {
        const float f = (float)k / h;             /* 0 the foot, 1 the tip */
        const float w = f < 0.25f ? 0.86f + 0.14f * sinf(f * 6.283f)
                                  : f < 0.62f ? cosf((f - 0.25f) * 2.6f) : 0.57f * powf(1 - (f - 0.62f) / 0.38f, 1.7f) + 0.02f;
        run(y - k, cx, w * r, r);
    }
    for (int k = 0; k < r / 3 + 3; k++) run(y - h - k, cx, k == r / 6 + 1 ? 1.2f : 0.4f, 0);
}

static void block(int x0, int x1, int top) {
    for (int y = top; y < SHORE; y++) run(y, (x0 + x1) / 2, (x1 - x0) / 2.0f, (x1 - x0) / 2.0f + 6);
}

static void merlons(int x0, int x1, int top, int w) {
    for (int x = x0; x + w <= x1; x += 2 * w)
        for (int k = 1; k <= w; k++) run(top - k, x + w / 2, w / 2.0f - (k == w ? 0.8f : 0), w);
}

static void minaret(int cx, int top, int w) {
    for (int y = top; y < SHORE; y++) run(y, cx, w, w);
    const int b = top + (SHORE - top) / 5;
    for (int k = 0; k < 3; k++) run(top - 1 + k, cx, w + 2, w + 2), run(b + k, cx, w + 2.0f - k * 0.7f, w + 2);
    dome(cx, top - 2, w + 1);
}

static void lamp(int cx, int y, int w, int h) {   /* a pointed window with a light */
    for (int k = 0; k < h; k++) {
        const int half = k < w ? (k * w / (w + 1)) / 2 : w / 2;
        for (int x = -half; x <= half; x++)
            if (y + k < SHORE) layer[now][y + k][(cx + x) & (LOOP - 1)] = (uint8_t)(T_LAMP + (k > h / 2));
    }
}

static void build(void) {
    memset(layer, CLEAR, sizeof layer);
    now = 0;                       /* the far city */
    block(0, LOOP, 172);
    for (int i = 0; i < 9; i++) {
        const int x = i * 57 + (int)(hash2(i, 1) % 20), top = 150 + (int)(hash2(i, 2) % 14);
        block(x - 17, x + 17, top);
        dome(x, top, 9 + (int)(hash2(i, 3) % 6));
        minaret(x + 28, 128 + (int)(hash2(i, 4) % 16), 2);
    }
    now = 1;                       /* the palace */
    block(0, LOOP, 170);
    merlons(0, LOOP, 170, 4);
    static const struct { int x, half, top, r; } halls[] = {{70, 44, 146, 30}, {214, 34, 152, 22}, {330, 52, 140, 34}, {456, 30, 154, 19}};
    for (int i = 0; i < 4; i++) {
        const int x = halls[i].x, t = halls[i].top, w = halls[i].half;
        block(x - w, x + w, t);
        merlons(x - w, x + w, t, 4);
        block(x - halls[i].r + 3, x + halls[i].r - 3, t - 8);
        dome(x, t - 8, halls[i].r);
        dome(x - w + 7, t - 3, 7);
        dome(x + w - 7, t - 3, 7);
        minaret(x - w - 12, t - 52, 4);
        minaret(x + w + 12, t - 44, 4);
        for (int k = -w + 9; k < w - 4; k += 11)
            if (hash2(x + k, 9) % 3) lamp(x + k, t + 10, 5, 10);
        lamp(x - w - 12, t - 36, 3, 7);
        lamp(x + w + 12, t - 28, 3, 7);
    }
    now = 2;                       /* the wall at the water */
    block(0, LOOP, 180);
    merlons(0, LOOP, 180, 6);
    for (int i = 0; i < 4; i++) {
        const int x = 30 + i * 128;
        block(x - 11, x + 11, 166);
        merlons(x - 12, x + 12, 166, 5);
        lamp(x, 173, 5, 9);
    }

    for (int y = 0; y < SHORE; y++)
        for (int x = 0; x < COLS; x++) {
            const float f = (float)y / SHORE;
            int t = (int)(f * f * (N_SKY - 1) * 16) + bayer[y & 3][x & 3];
            const int dx = x - 296, dy = y - 24, d2 = dx * dx + dy * dy;
            if (d2 < 3600) t += (3600 - d2) / 70;      /* the moon's glow */
            uint8_t v = (uint8_t)(T_SKY + lim(t >> 4, 0, N_SKY - 1));
            if (hash2(x, y) % 260 == 0 && y < 150 && d2 > 900) v = (uint8_t)(T_MOON + hash2(y, x) % 3);
            if (d2 < 400) {
                const int e = (dx + 9) * (dx + 9) + (dy + 4) * (dy + 4);
                if (e >= 330) v = (uint8_t)(T_MOON + (d2 > 350 ? 2 : 4 - (int)(hash2(x / 3, y / 3) % 5 == 0)));
            }
            sky[y][x] = v;
        }
}

/* the holes of each two lines, from x0 to x1 (pixels): the letters' lines
 * have many; what does not fit stays as it was drawn last */
#define SPANS 64
typedef struct { uint8_t n; int16_t x[SPANS][2]; } spans_t;
static spans_t spans[GFX_H] UI_PSRAM_BSS;

static void find_spans(void) {
    for (int y = 0; y < GFX_H; y++) {
        const uint8_t *p = ui_bg + y * GFX_W;
        spans_t *s = &spans[y];
        s->n = 0;
        for (int x = 0; x < GFX_W && s->n < SPANS;) {
            while (x < GFX_W && p[x] != C_HOLE) x++;
            const int x0 = x;
            while (x < GFX_W && p[x] == C_HOLE) x++;
            if (x > x0) s->x[s->n][0] = (int16_t)x0, s->x[s->n++][1] = (int16_t)x;
        }
    }
}

/* a row of the scene, at (ms) */
static void row_of(int y, uint32_t at, uint8_t *out) {
    static const int speed[3] = {110, 48, 24};        /* ms a pixel */
    memcpy(out, sky[y], COLS);
    /* a few stars go dim for a moment */
    if (y < 150)
        for (int x = (int)(hash2(y, 5) % 7); x < COLS; x += 7)
            if (out[x] >= T_MOON && out[x] < T_MOON + 3) out[x] = (uint8_t)(T_MOON + ((at >> 8) + (unsigned)x) % 3);
    for (int k = 0; k < 3; k++) {
        const uint8_t *l = layer[k][y];
        const unsigned off = at / (unsigned)speed[k];
        const bool dim = ((at >> 6) * 7 + (unsigned)y) % 11 == 0;     /* the lamps' flicker */
        for (int x = 0; x < COLS; x++) {
            const uint8_t v = l[((unsigned)x + off) & (LOOP - 1)];
            if (v != CLEAR) out[x] = v == T_LAMP && dim ? T_LAMP + 1 : v;
        }
    }
}

static void draw(uint8_t *fb, uint32_t at) {
    static uint8_t row[COLS], line[GFX_W];
    for (int r = 0; r < ROWS; r++) {
        const spans_t *s = &spans[2 * r];
        if (!s[0].n && !s[1].n) continue;
        if (r < SHORE) {
            row_of(r, at, row);
            for (int x = 0; x < COLS; x++) line[2 * x] = line[2 * x + 1] = (uint8_t)(ART_BASE + row[x]);
        } else {   /* the water: the scene upside down, drawn out and rippled */
            const int d = r - SHORE;
            const float w = sinf(d * 0.9f - at * 0.0042f) * (0.6f + d * 0.07f);
            row_of(lim(SHORE - 1 - d * 3 - (int)(w * 1.5f), 0, SHORE - 1), at, row);
            const int sx = (int)(w * 1.6f);
            for (int x = 0; x < COLS; x++) line[2 * x] = line[2 * x + 1] = (uint8_t)(ART_BASE + N_TONES + row[lim(x + sx, 0, COLS - 1)]);
        }
        for (int k = 0; k < 2; k++, s++) {
            uint8_t *d = fb + (2 * r + k) * GFX_W;
            for (int i = 0; i < s->n; i++) memcpy(d + s->x[i][0], line + s->x[i][0], (size_t)(s->x[i][1] - s->x[i][0]));
        }
    }
}

static void ramp(int base, int n, const uint32_t *stops, int nstops) {
    for (int i = 0; i < n; i++) {
        const int pos = i * (nstops - 1) * 256 / (n - 1), k = pos >> 8, f = pos & 255;
        pal_set(base + i, pal_mix(stops[k], stops[k + 1 < nstops ? k + 1 : k], f));
    }
}

static void palette(void) {
    theme_load_palette();
    static const uint32_t skies[] = {0x030616, 0x0A1238, 0x24205E, 0x5A3278, 0xA8506C, 0xE88C58};
    ramp(ART_BASE + T_SKY, N_SKY, skies, 6);
    static const uint32_t moon[] = {0x6C78A8, 0xB4BCDC, 0xF0ECD0, 0xE4DCB4, 0xFFFAE4};
    ramp(ART_BASE + T_MOON, N_MOON, moon, 5);
    static const uint32_t farc[] = {0x43305F, 0x5C4478, 0x8A6494};
    ramp(ART_BASE + T_FAR, N_FAR, farc, 3);
    static const uint32_t mid[] = {0x17142F, 0x2A2850, 0x5A5488, 0x9890B8};
    ramp(ART_BASE + T_MID, N_MID, mid, 4);
    static const uint32_t nearc[] = {0x06070F, 0x10122A, 0x24284A};
    ramp(ART_BASE + T_NEAR, N_NEAR, nearc, 3);
    pal_set(ART_BASE + T_LAMP, 0xFFD070);
    pal_set(ART_BASE + T_LAMP + 1, 0xF0943C);
    for (int i = 0; i < N_TONES; i++) pal_set(ART_BASE + N_TONES + i, pal_mix(pal_master[ART_BASE + i], 0x04102A, 110));
    pal_set(C_HOLE, 0);
}

/* ---- text over it: outlined ---- */

static void outlined_center(const font_t *f, int y, const char *s, uint8_t r) {
    const int w = text_width(f, s, -1), x = GFX_W / 2 - w / 2;
    for (int dy = -2; dy <= 2; dy++)
        for (int dx = -2; dx <= 2; dx++)
            if (dx * dx + dy * dy <= 5 && (dx || dy)) text_draw(f, x + dx, y + dy, s, RAMP_SHADOW);
    text_draw(f, x, y, s, r);
}

void welcome_run(const char *board, const char *version, const char *clocks) {
    palette();
    build();
    memset(ui_bg, C_HOLE, GFX_W * GFX_H);
    gfx_target(ui_bg);
    princelogo_draw(GFX_W / 2 - princelogo_width(LOGO_PRINCE_BIG) / 2, LOGO_Y, LOGO_PRINCE_BIG);
    princelogo_draw(GFX_W / 2 - princelogo_width(LOGO_FRANK_BIG) / 2, 28, LOGO_FRANK_BIG);
    outlined_center(&font_bold, SUB_Y, "PRINCE OF PERSIA", RAMP_TEXT);
    /* the version, the board and its clocks, and the author, at the foot */
    char foot[96];
    snprintf(foot, sizeof foot, "v%s  \xC2\xB7  %s  \xC2\xB7  %s", version, board, clocks);
    outlined_center(&font_small, FOOT1_Y, foot, RAMP_TEXT);
    outlined_center(&font_small, FOOT2_Y, "\xC2\xA9 2024-2026 Mikhail Matveev, https://rh1.tech", RAMP_TEXT);
    gfx_target(NULL);
    find_spans();
    memcpy(ui_back, ui_bg, GFX_W * GFX_H);
    ui_show(0);
    ui_present();
    ui_input_flush();

    uint8_t *fb = ui_hal_fb();
    const uint32_t t0 = ui_hal_ms();
    for (int f = 0; f < FRAMES && !ui_input(NULL); f++) {
        ui_show(f < 16 ? ui_ease_io(f + 1, 16) : 256);
        ui_hal_wait_vblank();
        draw(fb, ui_hal_ms() - t0);
    }
    ui_fade_out(16);
}
