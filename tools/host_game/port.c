/*
 * frank-prince — the game itself on the desktop, without a window: the engine
 * and the firmware's input and sound over clock.c, its sound to a WAV.
 * ENHANCED=1, LIGHT=1, COPYPROT=1: those settings on.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "common.h"

#include "clock.h"
#include "frank/audio.h"
#include "frank/input.h"
#include "prince_cfg.h"
#include "prince_video.h"

prince_cfg_t prince_cfg;
void (*volatile video_core1_work)(void);
bool prince_ui_ingame(void) { return false; }
uint32_t prince_inject_pad(void) { return 0; }
void prince_cfg_dvi_check(void) {}
void prince_cfg_apply_picture(void) {}

static FILE *wav;
static uint32_t wav_n, ring;
static uint64_t played;

static void wav_end(void) {
	const uint32_t h[11] = {0x46464952, 36 + wav_n * 4, 0x45564157, 0x20746d66, 16, 0x20001, 49716, 49716 * 4, 0x100004, 0x61746164, wav_n * 4};
	fseek(wav, 0, SEEK_SET);
	fwrite(h, 4, 11, wav);
	fclose(wav);
}

static void sound(uint32_t us) {
	(void)us;
	const uint64_t due = host_us * 49716 / 1000000;
	const uint32_t n = (uint32_t)(due - played);
	ring -= n < ring ? n : ring;
	played = due;
	if (video_core1_work)
		for (int i = 0; i < 20; i++) video_core1_work();
}

bool frank_audio_available(frank_audio_out_t o) { return (void)o, true; }
int frank_audio_init(frank_audio_out_t o, uint32_t r) { return (void)o, (void)r, 1; }
int frank_audio_switch(frank_audio_out_t o, uint32_t r) { return (void)o, (void)r, 1; }
const char *frank_audio_name(void) { return "wav"; }
/* no queue ahead, or a sound ends 20 ms sooner here than in the reference */
unsigned frank_audio_free(void) { return ring < 64 ? 2048 : 0; }
unsigned frank_audio_write(const uint32_t *f, unsigned n) {
	fwrite(f, 4, n, wav);
	ring += n, wav_n += n;
	return n;
}

void frank_input_poll(void) { host_sleep(1000); }
bool frank_input_key(frank_key_t *ev) {
	int hid, mods;
	bool down;
	if (!host_key(&hid, &mods, &down)) return false;
	*ev = (frank_key_t){(uint8_t)hid, down, (uint8_t)mods};
	return true;
}

static uint32_t rgb[256];
void video_set_buffers(uint8_t *a, uint8_t *b) { (void)a, (void)b; }
void video_palette(const uint32_t *c, int fade) {
	for (int i = 0; i < 256; i++) {
		rgb[i] = 0;
		for (int sh = 0; sh <= 16; sh += 8) {
			const int v = (int)(c[i] >> sh & 255) - fade;
			rgb[i] |= (uint32_t)(v > 0 ? v : 0) << sh;
		}
	}
}
void video_present(const uint8_t *src) {
	static uint8_t px[64000 * 3];
	for (int i = 0; i < 64000; i++) px[i * 3] = (uint8_t)(rgb[src[i]] >> 16), px[i * 3 + 1] = (uint8_t)(rgb[src[i]] >> 8), px[i * 3 + 2] = (uint8_t)rgb[src[i]];
	host_frame(px, 960);
}

void prince_quit(const char *error) { host_finish(error ? error : "quit"); }

int main(int argc, char **argv) {
	extern byte *moves;
	static char *args[32] = {"prince"};
	char **game;
	const int n = host_start(argc, argv, &game);
	for (int i = 0; i < n && i < 30; i++) args[i + 1] = game[i];
	prince_cfg = (prince_cfg_t){.fx_volume = 10, .music_volume = 10, .dead_zone = 25, .music = 1, .fade = 1, .flash = 1, .save_penalty = 1};
	prince_cfg.enhanced = getenv("ENHANCED") != NULL;
	prince_cfg.lighting = getenv("LIGHT") != NULL;
	prince_cfg.copyprot = getenv("COPYPROT") != NULL;
	for (int i = 0; i < 48; i++) prince_cfg.fix[i] = 1;
	static const int keys[PRINCE_KEYS] = {0x50, 0x4F, 0x52, 0x51, 0x4A, 0x4B, 0xE5, 0x28, 0x29};
	memcpy(prince_cfg.key, keys, sizeof keys);
	char p[512];
	snprintf(p, sizeof p, "%s/sound.wav", argv[2]);
	wav = fopen(p, "wb");
	fseek(wav, 44, SEEK_SET);
	atexit(wav_end);
	host_sound = sound;
	moves = calloc(1, PRINCE_REPLAY_TICKS);
	g_argc = n + 1;
	g_argv = args;
	pop_main();
	return 0;
}
