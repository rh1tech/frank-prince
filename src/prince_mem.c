/*
 * frank-prince — the game block (see prince_mem.h)
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "prince_mem.h"

#include <stdio.h>
#include <string.h>

#include "frank/platform.h"

/* the linker script's (CMakeLists.txt) */
extern uint8_t __prince_block_start__[], __prince_block_end__[];

#define SCREEN_BYTES (640 * 480)
#define BLOCK_BYTES ((size_t)(__prince_block_end__ - __prince_block_start__))

static uint8_t *aside;   /* PSRAM, kept once taken */
static bool is_out;

uint8_t *prince_mem_screen(void) { return __prince_block_start__; }

uint8_t *prince_mem_spare(size_t *n) {
    if (n) *n = BLOCK_BYTES - SCREEN_BYTES;
    return __prince_block_start__ + SCREEN_BYTES;
}

void prince_mem_game_fresh(void) {
    memset(__prince_block_start__, 0, BLOCK_BYTES);
    is_out = false;
    printf("game block: %u KB at %p\n", (unsigned)(BLOCK_BYTES / 1024), __prince_block_start__);
}

bool prince_mem_game_out(void) {
    if (is_out) return true;
    if (!aside) aside = frank_psram_malloc(BLOCK_BYTES);
    if (!aside) return false;
    memcpy(aside, __prince_block_start__, BLOCK_BYTES);
    is_out = true;
    return true;
}

void prince_mem_game_in(void) {
    if (!is_out) return;
    memcpy(__prince_block_start__, aside, BLOCK_BYTES);
    is_out = false;
}
