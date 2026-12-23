/*
 * frank-prince — tools/host_game.sh, host_compare.sh: a clock of our own, the
 * keys of a script and the frames' record, the same for the port and for
 * SDLPoP on SDL2.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

extern uint64_t host_us;
/* sound(n): n us have passed; called every millisecond */
extern void (*host_sound)(uint32_t us);
/* SECONDS OUT_DIR PNG_EVERY_MS KEYS [game arguments ...]; KEYS: ms:hid:mods:hold,... (hid in hex; mods 1 Ctrl
 * 2 Shift 4 Alt) or "-"; the game's arguments' count and where they start */
int host_start(int argc, char **argv, char ***game);
void host_sleep(uint32_t us);
bool host_key(int *hid, int *mods, bool *down);   /* the next event that is due */
void host_frame(const uint8_t *rgb, int pitch);   /* 320x200, 3 bytes a pixel */
void host_finish(const char *why) __attribute__((noreturn));
