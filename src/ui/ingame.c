/*
 * frank-prince — the menu over a paused game (see ingame.h)
 *
 * The paused frame fills the screen at 2x, every other pixel black (an old
 * TV's dimmed picture), its 256 colours reduced to the art entries' 88.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "ingame.h"

#include <stdio.h>
#include <string.h>

#include "browser_view.h"
#include "prince_games.h"
#include "ui_core.h"

#define CARD_W 300
#define CARD_X ((640 - CARD_W) / 2)
#define CARD_Y ((480 - CARD_H) / 2)
#define ITEM_Y (CARD_Y + 92)
#define ITEM_H 32

static const char *const labels[IG_COUNT] = {"Resume",        "Quick save", "Quick load",
                                             "Restart level", "Settings",   "Quit to the list"};
static ig_result_t items[IG_COUNT];   /* those offered now */
static int nitems;
#define CARD_H (92 + nitems * ITEM_H + 48)

static const ingame_ctx_t *ctx;
static uint8_t map[256];

/* the paused game at 2x, every other pixel dark (an old TV's dimmed
 * picture), in the art entries */
static void draw_backdrop(void) {
    for (int y = 0; y < 480; y++) {
        uint8_t *d = ui_bg + y * GFX_W;
        const uint8_t *s = ctx->shot + (y * SHOT_H / 480) * SHOT_W;
        for (int x = 0; x < 640; x++) d[x] = (x + y) & 1 ? C_BLACK : (uint8_t)(ART_BASE + map[s[x / 2]]);
    }
}

static void palette(void) {
    theme_load_palette();
    uint32_t out[ART_COLORS];
    int n = 0;
    prince_reduce(ctx->shot, SHOT_W * SHOT_H, ctx->rgb, ART_COLORS, map, out, &n);
    for (int i = 0; i < n; i++) pal_set(ART_BASE + i, out[i]);
}


/* the card: PAUSED, the game's name, the items */
static void draw_card(int sel) {
    memcpy(ui_back, ui_bg, GFX_W * GFX_H);
    gfx_target(ui_back);
    gfx_round_rect(CARD_X, CARD_Y, CARD_W, CARD_H, 14, RAMP_CARD);
    text_draw_center(&font_title, GFX_W / 2, CARD_Y + 42, "Paused", RAMP_ACCENT);
    const int tw = text_width(&font_bold, ctx->title, -1);
    if (tw > CARD_W - 48) text_draw_fit(&font_bold, CARD_X + 24, CARD_Y + 66, CARD_W - 48, ctx->title, RAMP_ONCARD);
    else text_draw(&font_bold, GFX_W / 2 - tw / 2, CARD_Y + 66, ctx->title, RAMP_ONCARD);
    for (int i = 0; i < nitems; i++) {
        const int y = ITEM_Y + i * ITEM_H;
        if (i == sel) gfx_round_rect(CARD_X + 14, y, CARD_W - 28, ITEM_H - 4, 8, RAMP_ACCENT);
        text_draw(&font_body, CARD_X + 24, y + 19, labels[items[i]], i == sel ? RAMP_ONSEL : RAMP_ONCARD);
    }
    char line[64];
    text_level_max(9);
    text_draw_center(&font_small, GFX_W / 2, CARD_Y + CARD_H - 18, ui_hint_line(line, sizeof line, "choose", "resume"),
                     RAMP_ONCARD);
    text_level_max(15);
    gfx_target(NULL);
}

ig_result_t ingame_menu(const ingame_ctx_t *c) {
    ctx = c;
    nitems = 0;
    for (int i = 0; i < IG_COUNT; i++)
        if (i == IG_RESUME || i >= IG_SETTINGS || (c->offer >> i & 1)) items[nitems++] = (ig_result_t)i;
    palette();
    draw_backdrop();
    int sel = 0;
    draw_card(sel);
    ui_show(0);
    ui_present();
    ui_fade_in(10);
    ui_input_flush();
    for (;;) {
        uint32_t in = ui_input(NULL);
        if (!in) {
            if (ui_hints_stale()) draw_card(sel), ui_present();
            ui_hal_wait_vblank();
            continue;
        }
        if (in & (UI_BTN_B | UI_BTN_START | UI_BTN_MENU)) sel = 0, in = UI_BTN_A;
        if (in & UI_BTN_UP) sel = (sel + nitems - 1) % nitems;
        if (in & UI_BTN_DOWN) sel = (sel + 1) % nitems;
        if (in & UI_BTN_A) {
            ui_fade_out(items[sel] == IG_QUIT ? 12 : 8);
            return items[sel];
        }
        draw_card(sel);
        ui_present();
    }
}
