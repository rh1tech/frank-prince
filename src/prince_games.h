/*
 * frank-prince — what can be started: the game on the card and the level sets
 * (SDLPoP's mods, /prince/mods/NAME), with their title pictures.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "ui/art.h"

#define PRINCE_GAMES_MAX 48

typedef struct {
    char mod[48];             /* its folder, "": the original */
    const char *label;        /* the same, or the game's name */
    const char *year, *studio, *desc;
    uint32_t size;            /* its files' */
} prince_game_t;

/* the original (when its files are there) first, then the mods by name */
int prince_games_scan(const prince_game_t **out, int max);
/* its name in the ini: "prince", or the mod's folder */
const char *prince_game_id(const prince_game_t *g);
uint32_t prince_game_size(const prince_game_t *g);

/* The game's title screen, 320x200 in at most maxc colours; false: none */
bool prince_game_title(const prince_game_t *g, art_t *art, int maxc);

/* A picture of 256-colour indices to at most maxc colours (median cut over
 * the colours used, weighted by how much): map[i] is index i's new one,
 * out[0..*n-1] the new colours (0xRRGGBB) */
void prince_reduce(const uint8_t *px, int npx, const uint8_t (*pal)[3], int maxc, uint8_t map[256],
                   uint32_t *out, int *n);
