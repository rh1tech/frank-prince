/*
 * frank-prince — the logo (see princelogo.h)
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "princelogo.h"

#include <stdbool.h>
#include <stdint.h>

#include "fonts/logo_masks.h"
#include "gfx.h"
#include "palette.h"
#include "theme.h"

/* the colours: LOGO_BASE + */
enum { L_GOLD = 0, L_SILVER = 12, L_LIGHT = 20, L_DARK = 21, L_LIGHT_S = 22, L_DARK_S = 23, N_GOLD = 12, N_SILVER = 8 };

static void ramp_n(int base, int n, const uint32_t *stops, int nstops) {
    for (int i = 0; i < n; i++) {
        const int pos = i * (nstops - 1) * 256 / (n - 1), k = pos >> 8, f = pos & 255;
        const uint32_t a = stops[k], b = stops[k + 1 < nstops ? k + 1 : k];
        uint32_t rgb = 0;
        for (int sh = 0; sh <= 16; sh += 8) {
            const int ca = (int)(a >> sh & 255), cb = (int)(b >> sh & 255);
            rgb |= (uint32_t)(ca + (cb - ca) * f / 256) << sh;
        }
        pal_set(base + i, rgb);
    }
}

void princelogo_palette(void) {
    static const uint32_t gold[] = {0xFFF0B0, 0xFFD050, 0xF0A018, 0xC87010};
    ramp_n(LOGO_BASE + L_GOLD, N_GOLD, gold, 4);
    static const uint32_t silver[] = {0xFFFFFF, 0xD8DCE8, 0xA0A8C0};
    ramp_n(LOGO_BASE + L_SILVER, N_SILVER, silver, 3);
    pal_set(LOGO_BASE + L_LIGHT, 0xFFFCE8);
    pal_set(LOGO_BASE + L_DARK, 0x8A4808);
    pal_set(LOGO_BASE + L_LIGHT_S, 0xFFFFFF);
    pal_set(LOGO_BASE + L_DARK_S, 0x68708C);
}

static const struct {
    const uint8_t *bits;
    int w, h, rim, shadow;
    bool gold;
} logos[] = {
    [LOGO_PRINCE_BIG] = {prince_big_bits, PRINCE_BIG_W, PRINCE_BIG_H, 2, 4, true},
    [LOGO_FRANK_BIG] = {frank_big_bits, FRANK_BIG_W, FRANK_BIG_H, 0, 2, false},
    [LOGO_PRINCE_SMALL] = {prince_small_bits, PRINCE_SMALL_W, PRINCE_SMALL_H, 0, 1, true},
    [LOGO_FRANK_SMALL] = {frank_small_bits, FRANK_SMALL_W, FRANK_SMALL_H, 0, 1, false},
};

int princelogo_width(princelogo_t which) { return logos[which].w; }

static bool in(princelogo_t l, int x, int y) {
    if (x < 0 || y < 0 || x >= logos[l].w || y >= logos[l].h) return false;
    return logos[l].bits[y * ((logos[l].w + 7) / 8) + x / 8] >> (x & 7) & 1;
}

void princelogo_draw(int x0, int y0, princelogo_t l) {
    uint8_t *fb = gfx_target_buf();
    const int r = logos[l].rim, s = logos[l].shadow, h = logos[l].h, o = r ? 2 : 1;
    const bool gold = logos[l].gold;
    for (int y = -o; y < h + s + o; y++) {
        if ((unsigned)(y0 + y) >= GFX_H) continue;
        for (int x = -o; x < logos[l].w + s + o; x++) {
            if ((unsigned)(x0 + x) >= GFX_W) continue;
            int col = -1;
            if (in(l, x, y)) {
                const int n = gold ? N_GOLD : N_SILVER, base = gold ? L_GOLD : L_SILVER;
                if (r && (!in(l, x - 1, y) || !in(l, x, y - 1) || !in(l, x - 1, y - 1))) col = L_LIGHT;
                else if (r && (!in(l, x + 1, y) || !in(l, x, y + 1) || !in(l, x + r, y + r))) col = L_DARK;
                else {   /* down the letter, the steps dithered */
                    const int t = y * (n - 1) * 4 / h, d = (x ^ y) & 1 ? (y & 1 ? 1 : 3) : (y & 1 ? 2 : 0);
                    col = base + (t + d) / 4;
                }
                col += LOGO_BASE;
            } else {   /* the outline and a shadow down and right */
                for (int k = 1; k <= s && col < 0; k++)
                    if (in(l, x - k, y - k)) col = C_BLACK;
                for (int dy = -o; dy <= o && col < 0; dy++)
                    for (int dx = -o; dx <= o && col < 0; dx++)
                        if (dx * dx + dy * dy <= o * o + 1 && in(l, x + dx, y + dy)) col = C_BLACK;
            }
            if (col >= 0) fb[(y0 + y) * GFX_W + x0 + x] = (uint8_t)col;
        }
    }
}
