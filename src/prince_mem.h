/*
 * frank-prince — the game block: one stretch of SRAM that is the game's own
 * (the engine's .bss: its variables, the picture it draws, the two pictures
 * shown in turn, the page cache; CMakeLists.txt puts the marks round it).
 *
 * While the menus are up it is their 640x480 screen, and on PIO HDMI that
 * mode's tables after it. Before a game nothing is lost: the block is zeroed
 * when the game starts. Over a paused game it is put aside in PSRAM and
 * brought back: nothing in the engine may run, or be read, in between.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* the menus' 640x480 screen: the block's start */
uint8_t *prince_mem_screen(void);
/* the block past that screen (PIO HDMI's 640x480 tables) */
uint8_t *prince_mem_spare(size_t *n);
/* the block zeroed, as at power-on: for a game that starts */
void prince_mem_game_fresh(void);
/* the block put aside in PSRAM (false: no room), and back */
bool prince_mem_game_out(void);
void prince_mem_game_in(void);
