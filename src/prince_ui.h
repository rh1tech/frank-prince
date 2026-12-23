/*
 * frank-prince — the menus in the firmware's flow: the welcome screen and
 * the game list before a game, the menu over a paused game (F12, the pad's
 * Back or Home), the settings from either.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "prince_games.h"

#ifdef __cplusplus
extern "C" {
#endif

/* the screens' memory, the console's ~C k~ (once, after the video) */
void prince_ui_init(void);

/* The welcome screen (when set), then the game list until one is chosen:
 * the game block is then fresh for the engine (prince_mem_game_fresh) */
const prince_game_t *prince_ui_launcher(const char *notice);

/* A page that says what is wrong; never returns (~RST~ still works) */
void prince_ui_error(const char *title, const char *line1, const char *line2, const char *hint)
    __attribute__((noreturn));

/* The menu over the paused game, the settings from it; true: quit asked */
bool prince_ui_ingame(void);

/* ---- ui_hal_pico.c ---- */
void prince_inject_init(void);
uint32_t prince_inject_pad(void);   /* the pad bits ~C k~ holds now */
uint32_t prince_pads(void);         /* every pad, the left stick as the D-pad */

#ifdef __cplusplus
}
#endif
