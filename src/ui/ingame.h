/*
 * frank-prince — the menu over a paused game: resume, save, load, restart
 * the level, settings, quit to the list.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define SHOT_W 320
#define SHOT_H 200

typedef struct {
    const uint8_t *shot;          /* SHOT_W x SHOT_H palette indices: the paused game */
    const uint8_t (*rgb)[3];      /* its 256 colours */
    const char *title;            /* the game's name */
    unsigned offer;               /* 1 << IG_SAVE, IG_LOAD, IG_RESTART: those that can be done now */
} ingame_ctx_t;

typedef enum { IG_RESUME, IG_SAVE, IG_LOAD, IG_RESTART, IG_SETTINGS, IG_QUIT, IG_COUNT } ig_result_t;

/* Shown over the paused game (the screen in its 640x480 mode), until one
 * of those is chosen; faded out. */
ig_result_t ingame_menu(const ingame_ctx_t *c);
