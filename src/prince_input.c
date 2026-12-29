/*
 * frank-prince — the engine's keys, pads and time (what its seg009.c took
 * from SDL's events) on frank-sdk's keyboards and pads, and the F12 menu over
 * the game.
 *
 * Its state is not in the game block: only the menu runs while that is away.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "common.h"

#include "frank/input.h"
#include "frank/platform.h"
#include "pico/stdlib.h"
#include "prince_cfg.h"
#include "prince_ui.h"
#include "prince_video.h"

/* ---- time: stops while the menu is open ---- */

static uint64_t paused_us;
static SDL_TimerCallback timer_fn;
static void *timer_arg;
static uint64_t timer_at;

Uint64 SDL_GetPerformanceCounter(void) { return time_us_64() - paused_us; }
Uint64 SDL_GetPerformanceFrequency(void) { return 1000000; }
Uint32 SDL_GetTicks(void) { return (Uint32)(SDL_GetPerformanceCounter() / 1000); }

void SDL_Delay(Uint32 ms) {
	frank_watchdog_feed();
	prince_sound_poll();
#if PRINCE_BENCH
	const uint32_t t0 = time_us_32();
#endif
	if (ms) sleep_ms(ms > 5000 ? 5000 : ms);
#if PRINCE_BENCH
	video_bench_waited += time_us_32() - t0;
#endif
}

SDL_TimerID SDL_AddTimer(Uint32 ms, SDL_TimerCallback fn, void *param) {
	timer_fn = fn;
	timer_arg = param;
	timer_at = SDL_GetPerformanceCounter() + ms * 1000ull;
	return 1;
}

/* ---- keys ---- */

/* HID usages 0x04..0x38, unshifted and shifted (US) */
static const char keys_us[] = "abcdefghijklmnopqrstuvwxyz1234567890\r\x1b\b\t -=[]\\\\;'`,./";
static const char keys_us_shift[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ!@#$%^&*()\r\x1b\b\t _+{}||:\"~<>?";

/* the letters that sit elsewhere: German, French */
static int layout_usage(int u) {
	if (prince_cfg.keyboard == 2) return u == 0x1C ? 0x1D : u == 0x1D ? 0x1C : u;
	if (prince_cfg.keyboard == 3) switch (u) {
		case 0x04: return 0x14;
		case 0x14: return 0x04;
		case 0x1A: return 0x1D;
		case 0x1D: return 0x1A;
		case 0x33: return 0x10;   /* m */
		case 0x10: return 0x36;   /* , */
		case 0x36: return 0x33;   /* ; */
	}
	return u;
}

enum { M_CTRL = 1, M_SHIFT = 2, M_ALT = 4 };
static bool menu_asked;

static void keyboard_used(void) {
	is_keyboard_mode = 1;
	is_joyst_mode = 0;
}

static void key_press(int code, int mods) {
	if (code == SDL_SCANCODE_GRAVE) {   /* fast forward while it is held */
		init_timer(BASE_FPS * FAST_FORWARD_RATIO);
		audio_speed = FAST_FORWARD_RATIO;
		return;
	}
	if ((mods & M_ALT) && code == SDL_SCANCODE_RETURN) {   /* SDLPoP's full screen: here the full height */
		prince_cfg.stretch = !prince_cfg.stretch;
		prince_cfg_apply_picture();
		return;
	}
	/* Alt+F1..F12: a level (Alt+Shift+F1, F2: 13, 14); Alt+Esc: the cheats */
	if ((mods & M_ALT) && code >= SDL_SCANCODE_F1 && code <= SDL_SCANCODE_F12) {
		const int n = code - SDL_SCANCODE_F1 + 1 + (mods & M_SHIFT ? 12 : 0);
		if (n <= 14 && (start_level < 0 || cheats_enabled)) prince_level_asked = n;
		return;
	}
	if ((mods & M_ALT) && code == SDL_SCANCODE_ESCAPE) {
		prince_cfg.cheats = cheats_enabled = !cheats_enabled;   /* the F12 menu shows it */
		if (start_level >= 0 && !is_cutscene) {
			display_text_bottom(cheats_enabled ? "CHEATS ON" : "CHEATS OFF");
			text_time_total = text_time_remaining = 24;
		}
		return;
	}
	last_any_key_scancode = code;
	key_states[code] |= KEYSTATE_HELD | KEYSTATE_HELD_NEW;
	switch (code) {
	case SDL_SCANCODE_LSHIFT:
	case SDL_SCANCODE_RSHIFT:
		keyboard_used();
		return;
	case SDL_SCANCODE_LCTRL:
	case SDL_SCANCODE_LALT:
	case SDL_SCANCODE_LGUI:
	case SDL_SCANCODE_RCTRL:
	case SDL_SCANCODE_RALT:
	case SDL_SCANCODE_RGUI:
	case SDL_SCANCODE_CAPSLOCK:
	case SDL_SCANCODE_SCROLLLOCK:
	case SDL_SCANCODE_NUMLOCKCLEAR:
	case SDL_SCANCODE_PRINTSCREEN:
	case SDL_SCANCODE_PAUSE:
		return;
	}
	last_key_scancode = code | (mods & M_SHIFT ? WITH_SHIFT : 0) | (mods & M_CTRL ? WITH_CTRL : 0) |
	                    (mods & M_ALT ? WITH_ALT : 0);
	if ((code >= SDL_SCANCODE_HOME && code <= SDL_SCANCODE_UP) || (code >= SDL_SCANCODE_KP_1 && code <= SDL_SCANCODE_KP_9) ||
	    code == key_left || code == key_right || code == key_up || code == key_down || code == key_jump_left ||
	    code == key_jump_right || code == key_action)
		keyboard_used();
}

static void key_release(int code) {
	if (code == SDL_SCANCODE_GRAVE) {
		init_timer(BASE_FPS);
		audio_speed = 1;
		return;
	}
	key_states[code] &= ~KEYSTATE_HELD;
}

/* what the key types: names in the hall of fame, and + and - wherever they
 * are on the keyboard */
static void typed(char c) {
	last_text_input = c;
	if (c == '-') last_key_scancode = SDL_SCANCODE_KP_MINUS;
	if (c == '+') last_key_scancode = SDL_SCANCODE_KP_PLUS;
}

const Uint8 *SDL_GetKeyboardState(int *n) {
	if (n) *n = SDL_NUM_SCANCODES;
	return key_states;
}

int prince_pause;

/* taps (the console's, the pads' Start): down, and up 60 ms later, or a loop
 * that looks at the keys once a tick misses them */
#define TAPS 16
static struct { short code; uint8_t mods; bool down; char c; } taps[TAPS];
static unsigned tap_wr, tap_rd;
static uint32_t tap_ms;

static void tap(int code, int mods, char c) {
	for (int d = 1; d >= 0; d--)
		if (tap_wr - tap_rd < TAPS) {
			taps[tap_wr % TAPS].code = (short)code;
			taps[tap_wr % TAPS].mods = (uint8_t)mods;
			taps[tap_wr % TAPS].down = d;
			taps[tap_wr++ % TAPS].c = d ? c : 0;
		}
}

static void taps_run(void) {
	const uint32_t now = to_ms_since_boot(get_absolute_time());
	if (tap_rd == tap_wr || now - tap_ms < 60) return;
	const int k = (int)(tap_rd++ % TAPS);
	tap_ms = now;
	if (!taps[k].down) {
		key_release(taps[k].code);
		return;
	}
	key_press(taps[k].code, taps[k].mods);
	if (taps[k].c) typed(taps[k].c);
}

/* the F12 menu's quick save and the like: the engine's own keys */
void prince_ask(int what) {
	if (what == PRINCE_ASK_SAVE) tap(SDL_SCANCODE_F6, 0, 0);
	if (what == PRINCE_ASK_LOAD) tap(SDL_SCANCODE_F9, 0, 0);
	if (what == PRINCE_ASK_RESTART) tap(SDL_SCANCODE_A, M_CTRL, 0);
}

/* the console: a character is a key (capitals with Shift, ^A.. with Ctrl),
 * ESC [ A..D the arrows, ESC alone Esc */
static void console_poll(void) {
	static int esc;
	static uint32_t esc_at;
	int ch;
	while ((ch = getchar_timeout_us(0)) >= 0) {
		if (esc == 1) {
			esc = ch == '[' ? 2 : 0;
			if (esc) continue;
			tap(SDL_SCANCODE_ESCAPE, 0, 0);
		} else if (esc == 2) {
			esc = 0;
			static const short arrows[] = {SDL_SCANCODE_UP, SDL_SCANCODE_DOWN, SDL_SCANCODE_RIGHT, SDL_SCANCODE_LEFT};
			if (ch >= 'A' && ch <= 'D') tap(arrows[ch - 'A'], 0, 0);
			continue;
		}
		if (ch == 0x1b) {
			esc = 1, esc_at = time_us_32();
			continue;
		}
		if (ch == '\n') ch = '\r';
		if (ch == 0x7f) ch = '\b';
		const char *p;
		if (ch && ch < 0x20 && ch != '\r' && ch != '\b' && ch != '\t') tap(SDL_SCANCODE_A + ch - 1, M_CTRL, 0);
		else if (ch && (p = strchr(keys_us, ch))) tap(4 + (int)(p - keys_us), 0, ch >= ' ' ? (char)ch : 0);
		else if (ch && (p = strchr(keys_us_shift, ch))) tap(4 + (int)(p - keys_us_shift), M_SHIFT, (char)ch);
	}
	if (esc == 1 && time_us_32() - esc_at > 30000) esc = 0, tap(SDL_SCANCODE_ESCAPE, 0, 0);
}

/* "~C key NAME[+shift+ctrl+alt] [ms]~": any key, held (the bench) */
static int held_code;
static int held_mods;
static uint32_t held_until;
static void cmd_key(const char *a) {
	int code = 0, mods = 0, ms = 60;
	if (sscanf(a, "%i %i %i", &code, &mods, &ms) < 1 || code <= 0 || code >= SDL_NUM_SCANCODES) {
		printf("key HID [mods: 1 Ctrl, 2 Shift, 4 Alt] [ms]\n");
		return;
	}
	if (held_code) key_release(held_code);
	held_code = code;
	held_mods = mods;
	held_until = to_ms_since_boot(get_absolute_time()) + (uint32_t)ms;
	if (code == SDL_SCANCODE_F12) menu_asked = true, held_code = 0;
	else key_press(code, mods);
}
static void held_run(void) {
	if (held_code && (int32_t)(to_ms_since_boot(get_absolute_time()) - held_until) >= 0) {
		key_release(held_code);
		held_code = 0;
	}
}

/* ---- the pads ---- */

static uint32_t pad_bits;       /* FRANK_PAD_*, a USB pad's names */
static uint32_t pad_block;      /* held since the menus: not the game's until let go */

static void pad_button(int joy, bool down) {
	if (down && !(joy_button_states[joy] & KEYSTATE_HELD)) joy_button_states[joy] |= KEYSTATE_HELD | KEYSTATE_HELD_NEW;
	else if (!down) joy_button_states[joy] &= ~KEYSTATE_HELD;
}

static void pads_poll(void) {
	uint32_t p = frank_input_pad_usb() | prince_inject_pad();
	int8_t ax[4] = {0};
	if (frank_input_pad_connected()) frank_input_pad_axes(0, ax);
#ifdef FRANK_HAS_NESPAD
	/* a NES pad has the D-pad and two buttons: both act; SNES X jumps */
	const uint32_t n = frank_input_pad_nes(0) | frank_input_pad_nes(1);
	p |= n & ~(FRANK_PAD_SOUTH | FRANK_PAD_EAST | FRANK_PAD_NORTH);
	if (n & (FRANK_PAD_SOUTH | FRANK_PAD_EAST)) p |= FRANK_PAD_WEST;
	if (n & FRANK_PAD_NORTH) p |= prince_cfg.jump_on_a ? FRANK_PAD_SOUTH : FRANK_PAD_NORTH;
#endif
	pad_block &= p;
	p &= ~pad_block;
	const uint32_t hit = p & ~pad_bits;
	pad_bits = p;

	bool moved = false;
	for (int i = 0; i < 4; i++) {
		const int v = ax[i] * 258;
		joy_axis[i] = v;
		if (abs(v) > abs(joy_axis_max[i])) joy_axis_max[i] = v;
		moved = moved || v >= joystick_threshold || v <= -joystick_threshold;
	}
	const uint32_t action = FRANK_PAD_WEST | FRANK_PAD_EAST | FRANK_PAD_L1 | FRANK_PAD_R1 | FRANK_PAD_L2 | FRANK_PAD_R2;
	const bool south = p & FRANK_PAD_SOUTH, north = p & FRANK_PAD_NORTH;
	pad_button(JOYINPUT_DPAD_LEFT, p & FRANK_PAD_LEFT);
	pad_button(JOYINPUT_DPAD_RIGHT, p & FRANK_PAD_RIGHT);
	pad_button(JOYINPUT_DPAD_UP, p & FRANK_PAD_UP);
	pad_button(JOYINPUT_DPAD_DOWN, p & FRANK_PAD_DOWN);
	pad_button(JOYINPUT_Y, prince_cfg.jump_on_a ? south : north);   /* the engine's Y jumps, its A crouches */
	pad_button(JOYINPUT_A, prince_cfg.jump_on_a ? north : south);
	pad_button(JOYINPUT_X, p & action);
	if (hit || moved) is_joyst_mode = 1, is_keyboard_mode = 0;

	/* paused: any button but the menu's goes on (Esc would step one frame, as in the DOS game) */
	if (prince_pause != PRINCE_RUNS && (hit & ~(FRANK_PAD_SELECT | FRANK_PAD_HOME))) {
		prince_pause = PRINCE_RESUME;
		return;
	}

	/* the title, a scene, after a death: any button is Enter */
	const uint32_t enter = FRANK_PAD_SOUTH | FRANK_PAD_EAST | FRANK_PAD_START;
	if ((hit & enter) && (start_level < 0 || is_cutscene || Kid.alive > 6)) tap(SDL_SCANCODE_RETURN, 0, 0);
	else if (hit & FRANK_PAD_START) tap(SDL_SCANCODE_ESCAPE, 0, 0);
	if (hit & (FRANK_PAD_SELECT | FRANK_PAD_HOME)) menu_asked = true;
}

/* ---- all of it ---- */

static void open_menu(void) {
	const uint64_t t0 = time_us_64();
	menu_asked = false;
	prince_sound_pause(true);
	const bool quit_asked = prince_ui_ingame();
	if (quit_asked) quit(0);
	prince_sound_pause(false);
	frank_key_t ev;
	while (frank_input_key(&ev)) {}
	memset(key_states, 0, sizeof key_states);
	memset(joy_button_states, 0, sizeof joy_button_states);
	pad_bits = 0;
	pad_block = ~0u;
	paused_us += time_us_64() - t0;
	if (prince_pause == PRINCE_PAUSED) prince_pause = PRINCE_RESUME;
}

void process_events(void) {
	static bool ready;
	if (!ready) {
		ready = true;
		frank_console_add("key", cmd_key, "HID [mods] [ms]: a key to the game (mods: 1 Ctrl, 2 Shift, 4 Alt)");
	}
	frank_watchdog_feed();
	frank_crumb_tick();
	prince_sound_poll();
	console_poll();
	frank_input_poll();
	prince_cfg_dvi_check();
	frank_key_t ev;
	while (frank_input_key(&ev)) {
		if (ev.key == SDL_SCANCODE_F12) {
			if (ev.down) menu_asked = true;
			continue;
		}
		const int u = layout_usage(ev.key);
		if (!ev.down) {
			key_release(u);
			continue;
		}
		const int m = ev.modifiers;
		key_press(u, (m & 0x11 ? M_CTRL : 0) | (m & 0x22 ? M_SHIFT : 0) | (m & 0x44 ? M_ALT : 0));
		if (!(m & 0x55) && u >= 4 && u <= 0x38) {
			const char c = (m & 0x22 ? keys_us_shift : keys_us)[u - 4];
			if (c >= ' ') typed(c);
		}
	}
	held_run();
	taps_run();
	pads_poll();
	if (timer_fn && SDL_GetPerformanceCounter() >= timer_at) {
		SDL_TimerCallback fn = timer_fn;
		timer_fn = NULL;
		fn(0, timer_arg);
	}
	if (menu_asked) open_menu();
}

void toggle_fullscreen(void) {}
void window_resized(void) {}
