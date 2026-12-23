/*
 * frank-prince — SDLPoP as it is, on SDL2, over clock.c: what the port is
 * compared with. Its images come through the port's PNG reader (png.c).
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "SDL2/SDL_image.h"
#include "../clock.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static SDL_AudioSpec spec;
static SDL_TimerCallback timer_fn;
static void *timer_arg;
static uint64_t timer_at, played;

int h_PollEvent(SDL_Event *e) {
	static bool fresh = true;
	int hid, mods;
	bool down;
	static char text;
	if (text) {   /* what SDL sends after a key that types */
		memset(e, 0, sizeof *e);
		e->type = SDL_TEXTINPUT;
		e->text.text[0] = text;
		text = 0;
		return 1;
	}
	if (fresh) host_sleep(1000);
	if (fresh && timer_fn && host_us >= timer_at) {
		SDL_TimerCallback fn = timer_fn;
		timer_fn = NULL;
		fn(0, timer_arg);
	}
	fresh = !host_key(&hid, &mods, &down);
	if (fresh) return 0;
	memset(e, 0, sizeof *e);
	e->type = down ? SDL_KEYDOWN : SDL_KEYUP;
	e->key.keysym.scancode = (SDL_Scancode)hid;
	e->key.keysym.mod = (Uint16)((mods & 1 ? KMOD_LCTRL : 0) | (mods & 2 ? KMOD_LSHIFT : 0) | (mods & 4 ? KMOD_LALT : 0));
	static const char lower[] = "abcdefghijklmnopqrstuvwxyz1234567890", upper[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ!@#$%^&*()";
	if (down && !(mods & 5) && hid >= 4 && hid <= 0x27) text = (mods & 2 ? upper : lower)[hid - 4];
	return 1;
}

void h_UpdateTexture(const void *px, int pitch) { host_frame(px, pitch); }

static void sound(uint32_t us) {
	(void)us;
	static Uint8 buf[64 * 4];
	for (const uint64_t due = host_us * 44100 / 1000000; spec.callback && played < due; played += 64) spec.callback(NULL, buf, sizeof buf);
}
int h_OpenAudio(SDL_AudioSpec *want, SDL_AudioSpec *got) {
	(void)got;
	want->silence = 0;
	spec = *want;
	played = host_us * 44100 / 1000000;
	host_sound = sound;
	return 0;
}
SDL_TimerID h_AddTimer(Uint32 ms, SDL_TimerCallback fn, void *arg) {
	timer_fn = fn, timer_arg = arg, timer_at = host_us + ms * 1000ull;
	return 1;
}

uint8_t *host_png(const void *data, size_t n, int *w, int *h, int *colors, uint8_t rgb[768]);
static SDL_Surface *load(const void *data, size_t n) {
	int w, h, nc;
	uint8_t rgb[768], *px = host_png(data, n, &w, &h, &nc, rgb);
	if (!px) return NULL;
	SDL_Surface *s = SDL_CreateRGBSurface(0, w, h, 8, 0, 0, 0, 0);
	SDL_Color c[256];
	for (int i = 0; i < nc; i++) c[i] = (SDL_Color){rgb[i * 3], rgb[i * 3 + 1], rgb[i * 3 + 2], 255};
	SDL_SetPaletteColors(s->format->palette, c, 0, nc);
	for (int y = 0; y < h; y++) memcpy((uint8_t *)s->pixels + y * s->pitch, px + y * w, (size_t)w);
	free(px);
	return s;
}
SDL_Surface *IMG_Load_RW(SDL_RWops *rw, int close) {
	(void)close;
	const size_t n = (size_t)SDL_RWsize(rw);
	void *p = malloc(n);
	SDL_RWread(rw, p, 1, n);
	SDL_Surface *s = load(p, n);
	free(p);
	return s;
}
SDL_Surface *IMG_Load(const char *path) {
	SDL_RWops *rw = SDL_RWFromFile(path, "rb");
	SDL_Surface *s = rw ? IMG_Load_RW(rw, 0) : NULL;
	if (rw) SDL_RWclose(rw);
	return s;
}

extern int g_argc;
extern char **g_argv;
void pop_main(void);
int main(int argc, char **argv) {
	static char *args[32] = {"prince"};
	char **game;
	const int n = host_start(argc, argv, &game);
	for (int i = 0; i < n && i < 30; i++) args[i + 1] = game[i];
	g_argc = n + 1;
	g_argv = args;
	pop_main();
	return 0;
}
