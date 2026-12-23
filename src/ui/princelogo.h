/*
 * frank-prince — the logo, FRANK in silver and PRINCE in gold, in letters
 * after the game's own title: masks of tools/mklogo.py, coloured and
 * bevelled here.
 *
 * Its colours are the palette's last LOGO_COLORS entries (theme.h's
 * LOGO_BASE): princelogo_palette() sets them in pal_master.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

typedef enum { LOGO_PRINCE_BIG, LOGO_FRANK_BIG, LOGO_PRINCE_SMALL, LOGO_FRANK_SMALL } princelogo_t;

void princelogo_palette(void);
int princelogo_width(princelogo_t which);
/* with its top left at x, y, into the current target (gfx.h) */
void princelogo_draw(int x, int y, princelogo_t which);
