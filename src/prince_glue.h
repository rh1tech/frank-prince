/*
 * frank-prince — between the engine (src/sdlpop) and the firmware.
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

/* The game, until it is quit; mod: a folder of /prince/mods, NULL: the
 * original. The game block is fresh (prince_mem.h) */
void prince_engine_run(const char *mod) __attribute__((noreturn));
/* main.c: every way out of a game. An error is shown; else the board restarts */
void prince_quit(const char *error) __attribute__((noreturn));

/* ---- prince_glue.c: the engine's settings are prince_cfg's ---- */

void prince_opts_to_engine(void);     /* after the INI, and after the F12 menu */
void prince_engine_ready(void);       /* its options are all in */
extern int prince_level_asked;        /* a level to start at (process_key), 0: none */

/* what the F12 menu may offer now; and what it asked for */
typedef struct {
    bool in_level;                    /* not the title, a cutscene or the ending */
    bool can_load;                    /* there is a quicksave */
    int level;
} prince_state_t;
void prince_state_get(prince_state_t *s);
enum { PRINCE_ASK_NONE, PRINCE_ASK_SAVE, PRINCE_ASK_LOAD, PRINCE_ASK_RESTART };
void prince_ask(int what);

/* ---- prince_input.c ---- */
enum { PRINCE_RUNS, PRINCE_PAUSED, PRINCE_RESUME };
extern int prince_pause;              /* do_paused waits for a key; a pad's button or the F12 menu ends it */
bool prince_menu_open(void);          /* prince_ui.c's F12 menu; true: quit asked */

/* ---- prince_sound.c ---- */
#define PRINCE_SOUND_FRAMES 64        /* made at a time */
extern volatile short speaker_playing, digi_playing, midi_playing, ogg_playing;   /* the engine's names */
void prince_opl_reset(void);
void prince_opl_write(int reg, int value);
void prince_opl_render(short *out, int frames);
void prince_sound_poll(void);         /* core 0, often: a mod's OGG music is decoded here */
void prince_sound_pause(bool on);
void prince_sound_reopen(void);       /* the output changed */

#ifdef COMMON_H   /* the engine's own, which its proto.h leaves out */
void prince_sound_midi_of(const sound_buffer_type *b);
extern int digi_unavailable, audio_speed;
extern char last_text_input;
#define PRINCE_REPLAY_TICKS 345600   /* replay.c's MAX_REPLAY_DURATION */
sound_buffer_type *convert_digi_sound(sound_buffer_type *digi_buffer);
void play_speaker_sound(sound_buffer_type *buffer);
void play_digi_sound(sound_buffer_type *buffer);
void play_ogg_sound(sound_buffer_type *buffer);
const char *find_first_file_match(char *dst, int size, char *format, const char *filename);
int calc_stride(image_data_type *image_data);
void decompr_img(byte *dest, const image_data_type *source, int decomp_size, int cmeth, int stride);
void load_font(void);
const char *get_quick_path(char *buffer, size_t max);
#endif

#ifdef __cplusplus
}
#endif
