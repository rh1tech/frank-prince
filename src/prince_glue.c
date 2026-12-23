/*
 * frank-prince — between the engine and the firmware (see prince_glue.h).
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "common.h"

#include "pico/rand.h"
#include "prince_cfg.h"
#include "prince_fixes.h"
#include "prince_video.h"

int prince_level_asked;
static bool set_once;

static void fixes_in(void) {
	int i = 0;
#define X(name, label, help) fixes_saved.name = prince_cfg.fix[i++] != 0;
	PRINCE_FIXES(X)
#undef X
	turn_fixes_and_enhancements_on_off(prince_cfg.enhanced != 0);
}

/* The settings are the firmware's (prince_cfg.h). At the start they go over
 * SDLPoP.ini's, and a mod's own ini over them; after the F12 menu, what was
 * changed there goes in (the fixes only then, or a mod's would be lost) */
void prince_opts_to_engine(void) {
	static prince_cfg_t last;
	enable_music = prince_cfg.music != 0;
	enable_fade = prince_cfg.fade != 0;
	enable_flash = prince_cfg.flash != 0;
	enable_info_screen = 0;
	enable_copyprot = prince_cfg.copyprot != 0;
	enable_quicksave = 1;
	enable_quicksave_penalty = prince_cfg.save_penalty != 0;
	joystick_only_horizontal = prince_cfg.stick_across != 0;
	joystick_threshold = prince_cfg.dead_zone * 32767 / 100;
	key_left = prince_cfg.key[0];
	key_right = prince_cfg.key[1];
	key_up = prince_cfg.key[2];
	key_down = prince_cfg.key[3];
	key_jump_left = prince_cfg.key[4];
	key_jump_right = prince_cfg.key[5];
	key_action = prince_cfg.key[6];
	key_enter = prince_cfg.key[7];
	key_esc = prince_cfg.key[8];
	if (!set_once || last.enhanced != prince_cfg.enhanced || memcmp(last.fix, prince_cfg.fix, sizeof last.fix)) fixes_in();
	if (set_once && last.cheats != prince_cfg.cheats) {
		cheats_enabled = prince_cfg.cheats != 0;
		debug_cheats_enabled = prince_cfg.cheats > 1;
		if (!debug_cheats_enabled) is_timer_displayed = is_feather_timer_displayed = 0;
	}
	if (enable_lighting != (prince_cfg.lighting != 0)) {
		enable_lighting = prince_cfg.lighting != 0;
		if (set_once) {
			init_lighting();
			redraw_lighting();
			/* the picture again, with the light or without */
			if (start_level >= 0 && !is_cutscene && onscreen_surface_ && offscreen_surface) {
				pic_blit(offscreen_surface, NULL, onscreen_surface_, 0, 0, PIC_OPAQUE, 0);
				if (enable_lighting) update_lighting(&rect_top);
			}
		}
	}
	last = prince_cfg;
	set_once = true;
}

void prince_engine_ready(void) {}

void prince_state_get(prince_state_t *s) {
	s->in_level = start_level >= 0 && !is_cutscene && !is_ending_sequence && current_level > 0 && current_level < 16;
	s->level = current_level;
	char path[POP_MAX_PATH];
	s->can_load = file_exists(get_quick_path(path, sizeof path));
}

/* on this stack: main's, 8 KB */
void prince_engine_run(const char *mod) {
	static uint8_t frame[2][GAME_W * GAME_H] __attribute__((aligned(4)));
	static char seed[24], name[64];
	static char *argv[8];
	int n = 0;
	argv[n++] = "prince";
	if (mod && mod[0]) {
		snprintf(name, sizeof name, "%s", mod);
		argv[n++] = "mod";
		argv[n++] = name;
	}
	if (prince_cfg.cheats) argv[n++] = "megahit";
	if (prince_cfg.cheats > 1) argv[n++] = "debug";
	snprintf(seed, sizeof seed, "seed=%u", (unsigned)(get_rand_32() & 0x7FFFFFFF));
	argv[n++] = seed;
	g_argc = n;
	g_argv = argv;
	set_once = false;
	extern byte *moves;                      /* a replay's: 345 KB */
	moves = pic_need(calloc(1, PRINCE_REPLAY_TICKS));
	video_set_buffers(frame[0], frame[1]);
	pop_main();
	quit(0);
	for (;;) {}
}
