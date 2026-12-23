/*
 * frank-prince — the picture: frank-sdk's frank/video.h (HDMI, VGA or
 * composite, the build's FRANK_VIDEO_OUT), its interrupt on core 1.
 *
 * The game's 320x200 is shown 1:1 in the middle of 320x240, or stretched to
 * all of it (the 4:3 a VGA showed). Its two pictures shown in turn are in
 * SRAM (prince_glue.c, the game block), so the interrupt reads them itself;
 * a new one, and its palette, go up at a vertical blank.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GAME_W 320
#define GAME_H 200

void video_set_tv_pal(bool pal);     /* composite: PAL, else NTSC; before init */
void video_init(void);               /* the output starts, black, on core 1 */
bool video_wait_vsync(void);         /* false: no frame in 50 ms */
uint32_t video_frame_count(void);

/* ---- the game's picture ---- */

/* the two pictures shown in turn (320x200 each, word-aligned, SRAM) */
void video_set_buffers(uint8_t *a, uint8_t *b);
/* src (320x200) copied, with what the settings add, and shown at the next
 * vertical blank; waits first until the last one is up */
void video_present(const uint8_t *src);
/* 256 colours 0xRRGGBB, each channel fade less: with the next video_present */
void video_palette(const uint32_t *colors, int fade);
/* the last picture's pixels and colours again (after the menus) */
void video_restore(void);
/* what is on the screen, for the paused menu: 320x200 and 256 RGB */
const uint8_t *video_shown(void);
const uint8_t *video_shown_rgb(void);
/* the same without the shift */
void video_shown_copy(uint8_t *dst);
void video_set_geometry(bool stretch, int shift_x, int shift_y);
extern bool video_show_fps;
extern uint32_t video_bench_waited;   /* PRINCE_BENCH */

/* ---- the menus' 640x480 (the game block, prince_mem.h) ---- */

/* shown from the next blank through a black palette (they fade in
 * themselves); off: the game's picture again. false: not on this output */
bool video_set_ui(bool on);
void video_set_ui_palette(const uint8_t *rgb);

/* ---- the CRT look (frank-sdk's FRANK_CRT_*, strength 0..10) ---- */
bool video_set_crt(int mode, int strength);
bool video_crt_available(void);

/* core 1's work between the picture's interrupts (the sound: prince_sound.c) */
extern void (*volatile video_core1_work)(void);

#ifdef __cplusplus
}
#endif
