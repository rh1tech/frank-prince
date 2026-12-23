/*
 * frank-prince — the firmware's own settings, /frank-prince.ini on the card,
 * and the clocks (see prince_cfg.c). They are over SDLPoP.ini's; what only
 * that has (the custom gameplay's numbers) stays its own.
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

#define PRINCE_KEYS 9

typedef struct {
    int cpu_mhz;            /* 378, 504 */
    int psram_mhz;          /* the PSRAM's top speed: 66 (safe) .. the board's */
    int flash_mhz;          /* the flash's, the same */
    int shift_x, shift_y;   /* the picture's shift, pixels */
    int stretch;            /* 200 lines over all 240: the 4:3 a VGA showed */
    int show_fps;
    int keyboard;           /* layout: 0 US, 1 UK, 2 German, 3 French */
    char autostart[48];     /* what starts at boot: "prince" or a mod's folder, "" for the list */
    int audio;              /* the sound output, PRINCE_AUDIO_* */
    int fx_volume, music_volume;   /* 0..10 */
    int tv_pal;             /* composite: PAL (1) or NTSC (0), from the next start */
    int crt, crt_strength;  /* the CRT look: PRINCE_CRT_*, 0..10 */
    int welcome;            /* the welcome screen at boot */
    int dead_zone;          /* the sticks', percent */
    /* the game's (prince_glue.c gives them to the engine) */
    int stick_across;       /* the sticks only walk: no jump or crouch by them */
    int jump_on_a;          /* A jumps and Y crouches; else as SDLPoP: A crouches, Y jumps */
    int music, fade, flash, lighting;
    int copyprot, save_penalty;
    int cheats;             /* 1, and with the debug ones: 2 */
    int enhanced;           /* the fixes below */
    int fix[48];            /* prince_fixes.h, in its order */
    int key[PRINCE_KEYS];   /* HID usages: left right up down, jump left, jump right, action, enter, esc */
} prince_cfg_t;

enum { PRINCE_CRT_OFF, PRINCE_CRT_SCANLINES, PRINCE_CRT_GRILLE, PRINCE_CRT_COUNT };
extern const char *const prince_crt_names[PRINCE_CRT_COUNT];   /* as the ini spells them */

/* the sound output (frank-sdk): auto (a HAT, the DAC or PWM, as it finds
 * them), HDMI (the TV), the board's codec to its speaker or its headphone
 * jack only, a PCM5122 DAC HAT. One the board lacks falls back to auto. */
enum { PRINCE_AUDIO_ANALOG, PRINCE_AUDIO_HDMI, PRINCE_AUDIO_SPEAKER, PRINCE_AUDIO_HEADPHONES, PRINCE_AUDIO_HAT, PRINCE_AUDIO_COUNT };
extern const char *const prince_audio_names[PRINCE_AUDIO_COUNT];

extern prince_cfg_t prince_cfg;
extern bool prince_clocks_reverted;   /* the last start with the chosen clocks failed */

#define PRINCE_CPU_DEFAULT 504
#define PRINCE_MEM_DEFAULT 126
#define PRINCE_MEM_SAFE 66

/* read; the clocks put to work (true: mount the SD card again) */
bool prince_cfg_boot(void);
void prince_cfg_default_clocks(void);
int prince_cfg_fit_cpu(int mhz);      /* a clock this picture takes */
int prince_cfg_psram_top(void), prince_cfg_flash_top(void);
void prince_cfg_dvi_check(void);      /* DEL at power-on: the defaults back, saved */
void prince_cfg_boot_ok(void);        /* the menus are up: the clocks are proven */
bool prince_cfg_save(void);
void prince_cfg_apply_picture(void);  /* the shift, the height, the frame counter */

#ifdef __cplusplus
}
#endif
