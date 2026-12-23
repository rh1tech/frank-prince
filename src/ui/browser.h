/*
 * frank-prince — the game list: the games found on the card, the chosen one's
 * title screen (read from its files) and facts beside the list.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>

#include "prince_games.h"

typedef enum { BROWSER_PLAY, BROWSER_SETTINGS } browser_result_t;

/* Shows the list (faded in) with sel chosen, until a game is chosen
 * (BROWSER_PLAY, its index in *sel) or the settings are asked for; faded
 * out either way. autostart: the chosen game starts by itself after a
 * countdown unless a button is pressed (once). */
browser_result_t browser_run(const prince_game_t *const *list, int n, int *sel, bool autostart, const char *notice,
                             const char *board, const char *version);
