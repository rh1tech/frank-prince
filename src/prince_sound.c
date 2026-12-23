/*
 * frank-prince — SDLPoP's sound (what its seg009.c did in SDL's callback):
 * core 1 mixes all of it between the picture's interrupts, into frank-sdk's
 * ring. The digitized sounds are read as they are on the disk (8 bits, their
 * own rate), the PC speaker is a square wave, the music is the engine's MIDI
 * sequencer (midi.c) on an OPL2. A mod's OGG music is decoded on core 0
 * (prince_sound_poll), some 0.3 s ahead.
 *
 * Nothing here is in the game block (prince_mem.h), but the sequencer and the
 * engine's switches are: while the menus are up core 1 only sends silence.
 *
 * SDLPoP: Copyright (C) 2013-2025 Dávid Nagy
 * Changes: Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "common.h"

#include "emu8950.h"
#include "frank/audio.h"
#include "frank/platform.h"
#include "hardware/sync.h"
#include "pico/mutex.h"
#include "pico/stdlib.h"
#include "prince_cfg.h"
#include "prince_video.h"

#define RATE 49716               /* the OPL2's own: nothing to resample for a DAC */
#define HDMI_RATE 44100
#define N PRINCE_SOUND_FRAMES
#define OPL_GAIN 512             /* /256: emu8950 is half as loud as Nuked OPL3 (measured, frank-wolf3d) */
#define SPEAKER_AMP 4000
#define AHEAD 1024               /* frames kept queued: 20 ms */
#ifndef FRANK_AUDIO_RING
#define FRANK_AUDIO_RING 2048
#endif

auto_init_recursive_mutex(sound_mutex);
void SDL_LockAudio(void) { recursive_mutex_enter_blocking(&sound_mutex); }
void SDL_UnlockAudio(void) { recursive_mutex_exit(&sound_mutex); }

volatile short speaker_playing, digi_playing, midi_playing, ogg_playing;
int audio_speed = 1;             /* above 1: so many times as fast, silent */
int digi_unavailable;
static SDL_AudioSpec spec = {.freq = RATE, .channels = 2};
SDL_AudioSpec *digi_audiospec;

static volatile bool sound_open, sound_paused, sound_hdmi;

static inline int clamp16(int v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : v; }

/* ---- the OPL2, for midi.c ---- */

static OPL *opl;
static int32_t opl_buf[N];

void prince_opl_reset(void) {
	if (!opl) opl = pic_need(OPL_new(3579545, RATE));
	OPL_reset(opl);
	OPL_writeReg(opl, 1, 0x20);   /* the wave forms, which an OPL3 always has */
}
void prince_opl_write(int reg, int value) {
	if (reg < 0x100) OPL_writeReg(opl, (uint32_t)reg, (uint8_t)value);
}
void __not_in_flash_func(prince_opl_render)(short *out, int frames) {
	if (audio_speed > 1) {   /* nobody hears it */
		memset(out, 0, (size_t)frames * 4);
		return;
	}
	OPL_calc_buffer_stereo(opl, opl_buf, (uint32_t)frames);
	const int gain = OPL_GAIN * prince_cfg.music_volume / 10;
	for (int i = 0; i < frames; i++) out[i * 2] = out[i * 2 + 1] = (short)clamp16(((int16_t)opl_buf[i] * gain) >> 8);
}

/* ---- the PC speaker ---- */

static const speaker_type *spk;
static int spk_note, spk_done;           /* the note, and its samples already out */
static uint32_t spk_phase;               /* 0..2^32: a period */

static void speaker_mix(short *out) {
	const int tempo = spk->tempo, amp = SPEAKER_AMP * prince_cfg.fx_volume / 10;
	for (int left = N; left > 0;) {
		const note_type *n = &spk->notes[spk_note];
		const int hz = n->frequency;
		if (hz == 0x12) {   /* the end */
			speaker_playing = 0;
			return;
		}
		const int total = tempo ? n->length * RATE / tempo : 0;
		const int k = MIN(total - spk_done, left);
		if (k > 0) {
			if (hz > 1 && is_sound_on) {
				const uint32_t step = (uint32_t)(((uint64_t)hz << 32) / RATE);
				for (int i = 0; i < k; i++, spk_phase += step) {
					const int v = spk_phase >> 31 ? -amp : amp;
					out[i * 2] = (short)clamp16(out[i * 2] + v);
					out[i * 2 + 1] = (short)clamp16(out[i * 2 + 1] + v);
				}
			}
			out += k * 2;
			left -= k;
			spk_done += k;
		}
		if (spk_done >= total) spk_note++, spk_done = 0;
	}
}

void speaker_sound_stop(void) {
	SDL_LockAudio();
	speaker_playing = 0;
	spk = NULL;
	SDL_UnlockAudio();
}

void play_speaker_sound(sound_buffer_type *buffer) {
	stop_sounds();
	init_digi();
	SDL_LockAudio();
	spk = &buffer->speaker;
	spk_note = spk_done = 0;
	speaker_playing = 1;
	SDL_UnlockAudio();
}

/* ---- the digitized sounds ---- */

typedef struct {
	uint32_t rate;
	uint32_t count;
	byte data[];                         /* one more than count: the last again */
} pcm_t;
static const pcm_t *pcm;
static uint32_t pcm_at, pcm_frac;        /* the sample, 16.16 within the next */

static void digi_mix(short *out) {
	const uint32_t step = (pcm->rate << 16) / RATE;
	const int gain = is_sound_on ? 256 * prince_cfg.fx_volume / 10 : 0;
	const byte *p = pcm->data;
	for (int i = 0; i < N; i++, out += 2) {
		const int a = p[pcm_at], b = p[pcm_at + 1];
		const int v = (((a - 128) * 256 + (b - a) * (int)(pcm_frac >> 8)) * gain) >> 8;
		out[0] = (short)clamp16(out[0] + v);
		out[1] = (short)clamp16(out[1] + v);
		pcm_frac += step;
		pcm_at += pcm_frac >> 16;
		pcm_frac &= 0xFFFF;
		if (pcm_at >= pcm->count) {
			digi_playing = 0;
			return;
		}
	}
}

void stop_digi(void) {
	SDL_LockAudio();
	digi_playing = 0;
	pcm = NULL;
	SDL_UnlockAudio();
}

static bool wave_info(const sound_buffer_type *b, uint32_t *rate, uint32_t *count, const byte **data) {
	static int version;
	int v = version;
	if (!v) {
		v = (b->digi.sample_size == 8) + 2 * (b->digi_new.sample_size == 8);
		if (v == 1 || v == 2) version = v;
	}
	if (v == 1) {          /* 1.0, 1.1 */
		*rate = b->digi.sample_rate, *count = b->digi.sample_count, *data = b->digi.samples;
	} else if (v == 2) {   /* 1.3, 1.4 */
		*rate = b->digi_new.sample_rate, *count = b->digi_new.sample_count, *data = b->digi_new.samples;
	} else {
		printf("sound: a wave of no known version\n");
		return false;
	}
	return *rate && *count;
}

sound_buffer_type *convert_digi_sound(sound_buffer_type *digi_buffer) {
	uint32_t rate, count;
	const byte *data;
	if (!wave_info(digi_buffer, &rate, &count, &data)) return NULL;
	sound_buffer_type *r = pic_need(malloc(sizeof *r + 8 + sizeof(pcm_t) + count + 1));
	pcm_t *p = (pcm_t *)(((uintptr_t)(r + 1) + 7) & ~(uintptr_t)7);
	p->rate = rate;
	p->count = count;
	memcpy(p->data, data, count);
	p->data[count] = data[count - 1];
	r->type = sound_digi_converted;
	r->converted.length = (int)count;
	r->converted.samples = (short *)p;
	return r;
}

void play_digi_sound(sound_buffer_type *buffer) {
	init_digi();
	if ((buffer->type & 7) != sound_digi_converted) return;
	SDL_LockAudio();
	pcm = (const pcm_t *)buffer->converted.samples;
	pcm_at = pcm_frac = 0;
	digi_playing = 1;
	SDL_UnlockAudio();
}

/* ---- a mod's OGG music ---- */

#define OGG_RING 16384u                  /* frames, PSRAM */
#define OGG_ALLOC (400 * 1024)           /* the decoder's, PSRAM: more than files have been seen to need */
static stb_vorbis *ogg;
static const sound_buffer_type *ogg_of;
static char *ogg_mem;
static uint32_t *ogg_ring;
static volatile uint32_t ogg_wr, ogg_rd; /* frames */
static volatile bool ogg_ended;
static uint32_t ogg_step, ogg_frac;

void prince_sound_poll(void) {
	if (!ogg || ogg_ended) return;
	const uint64_t until = time_us_64() + 4000;   /* a frame has 16 ms */
	while (time_us_64() < until) {
		const uint32_t at = ogg_wr % OGG_RING, room = MIN(OGG_RING - (ogg_wr - ogg_rd), OGG_RING - at);
		if (room < 1024 && at + room < OGG_RING) return;
		if (!room) return;
		const int n = stb_vorbis_get_samples_short_interleaved(ogg, 2, (short *)(ogg_ring + at), (int)MIN(room, 1024u) * 2);
		if (n <= 0) {
			ogg_ended = true;
			return;
		}
		__dmb();
		ogg_wr += (uint32_t)n;
	}
}

static void ogg_mix(short *out) {
	const int gain = is_sound_on ? 256 * prince_cfg.music_volume / 10 : 0;
	for (int i = 0; i < N; i++, out += 2) {
		if (ogg_wr - ogg_rd < 2) {
			if (ogg_ended) ogg_playing = 0;
			return;                          /* or late: silence */
		}
		const uint32_t a = ogg_ring[ogg_rd % OGG_RING], b = ogg_ring[(ogg_rd + 1) % OGG_RING];
		const int f = (int)(ogg_frac >> 2);
		const int l = (int16_t)a + ((((int16_t)b - (int16_t)a) * f) >> 14);
		const int r = (int16_t)(a >> 16) + ((((int16_t)(b >> 16) - (int16_t)(a >> 16)) * f) >> 14);
		out[0] = (short)clamp16(out[0] + ((l * gain) >> 8));
		out[1] = (short)clamp16(out[1] + ((r * gain) >> 8));
		ogg_frac += ogg_step;
		ogg_rd += ogg_frac >> 16;
		ogg_frac &= 0xFFFF;
	}
}

void stop_ogg(void) {
	SDL_LockAudio();
	ogg_playing = 0;
	SDL_UnlockAudio();
	if (ogg) stb_vorbis_close(ogg);
	ogg = NULL;
	ogg_of = NULL;
}

void play_ogg_sound(sound_buffer_type *buffer) {
	stop_sounds();
	init_digi();
	if (!ogg_mem) {
		ogg_mem = pic_need(malloc(OGG_ALLOC));
		ogg_ring = pic_need(malloc(OGG_RING * 4));
	}
	int error = 0;
	const stb_vorbis_alloc a = {ogg_mem, OGG_ALLOC};
	ogg = stb_vorbis_open_memory(buffer->ogg.file_contents, buffer->ogg.total_length, &error, &a);
	if (!ogg) {
		printf("sound: an OGG file this cannot play (%d)\n", error);
		return;
	}
	ogg_of = buffer;
	ogg_step = (stb_vorbis_get_info(ogg).sample_rate << 16) / RATE;
	ogg_wr = ogg_rd = ogg_frac = 0;
	ogg_ended = false;
	prince_sound_poll();
	SDL_LockAudio();
	ogg_playing = 1;
	SDL_UnlockAudio();
}

/* ---- all of them ---- */

static const sound_buffer_type *midi_of;
void prince_sound_midi_of(const sound_buffer_type *b) { midi_of = b; }

void stop_sounds(void) {
	stop_digi();
	stop_midi();
	speaker_sound_stop();
	stop_ogg();
}

/* one that plays must not go from under core 1 */
void free_sound(sound_buffer_type *buffer) {
	if (!buffer) return;
	const byte type = buffer->type & 7;
	if (spk == &buffer->speaker) speaker_sound_stop();
	if (midi_of == buffer) stop_midi();
	if (type == sound_digi_converted && pcm == (const pcm_t *)buffer->converted.samples) stop_digi();
	if (type == sound_ogg) {
		if (ogg_of == buffer) stop_ogg();
		free(buffer->ogg.file_contents);
	}
	free(buffer);
}

/* ---- core 1: a tick's worth of everything ---- */

static uint32_t mix_buf[N + 1];          /* [0]: the last tick's last frame */

static void __not_in_flash_func(mix)(short *out) {
	memset(out, 0, N * 4);
	/* a digitized sound and the speaker cut each other short, the music
	 * goes on under them (as in the original) */
	if (digi_playing) digi_mix(out);
	else if (speaker_playing) speaker_mix(out);
	if (midi_playing) midi_callback(NULL, (Uint8 *)out, N * 4);
	else if (ogg_playing) ogg_mix(out);
}

static void __not_in_flash_func(sound_work)(void) {
	if (!sound_open || frank_audio_free() < FRANK_AUDIO_RING - AHEAD) return;
	uint32_t *const out = mix_buf + 1;
	const uint32_t before = out[N - 1];
	SDL_LockAudio();
	if (sound_paused) memset(out, 0, N * 4);
	else {
		mix((short *)out);
		if (audio_speed > 1) {
			for (int i = 1; i < audio_speed; i++) mix((short *)out);
			memset(out, 0, N * 4);
		}
	}
	SDL_UnlockAudio();
	if (!sound_hdmi) {
		frank_audio_write(out, N);
		return;
	}
	/* HDMI's 44.1 kHz, a line between each two frames */
	static uint32_t at;                  /* 16.16 from mix_buf[0] */
	uint32_t res[N];
	unsigned n = 0;
	mix_buf[0] = before;
	while (at < (uint32_t)N << 16) {
		const uint32_t a = mix_buf[at >> 16], b = mix_buf[(at >> 16) + 1];
		const int f = (int)(at & 0xFFFF) >> 2;
		const int l = (int16_t)a + ((((int16_t)b - (int16_t)a) * f) >> 14);
		const int r = (int16_t)(a >> 16) + ((((int16_t)(b >> 16) - (int16_t)(a >> 16)) * f) >> 14);
		res[n++] = (uint16_t)l | (uint32_t)r << 16;
		at += (uint32_t)(((uint64_t)RATE << 16) / HDMI_RATE);
	}
	at -= (uint32_t)N << 16;
	frank_audio_write(res, n);
}

/* ---- the output ---- */

static int audio_out = -1, opened_for = -1;

static int open_output(bool again) {
	int (*const open)(frank_audio_out_t, uint32_t) = again ? frank_audio_switch : frank_audio_init;
	static const frank_audio_out_t pick[PRINCE_AUDIO_COUNT] = {
		FRANK_AUDIO_AUTO, FRANK_AUDIO_HDMI, FRANK_AUDIO_SPEAKER, FRANK_AUDIO_HEADPHONES, FRANK_AUDIO_HAT};
	const frank_audio_out_t want = pick[prince_cfg.audio < PRINCE_AUDIO_COUNT ? prince_cfg.audio : 0];
	int out = -1;
	if (want == FRANK_AUDIO_HDMI) {
#if !FRANK_VIDEO_OUT_VGA && !FRANK_VIDEO_OUT_COMPOSITE && !FRANK_VIDEO_OUT_CVBS
		out = open(FRANK_AUDIO_HDMI, HDMI_RATE);
#endif
	} else if (want != FRANK_AUDIO_AUTO && frank_audio_available(want)) {
		out = open(want, RATE);
	}
	if (out < 0) out = open(FRANK_AUDIO_AUTO, RATE);
#if FRANK_VIDEO_OUT_VGA || FRANK_VIDEO_OUT_COMPOSITE || FRANK_VIDEO_OUT_CVBS
	if (out == FRANK_AUDIO_HDMI) out = -1;   /* nothing carries it */
#endif
	sound_hdmi = out == FRANK_AUDIO_HDMI;
	opened_for = prince_cfg.audio;
	printf("sound: %s\n", out >= 0 ? frank_audio_name() : "no output");
	return out;
}

void prince_sound_pause(bool on) {
	SDL_LockAudio();
	sound_paused = on;
	SDL_UnlockAudio();
}

void prince_sound_reopen(void) {
	if (audio_out < 0 || opened_for == prince_cfg.audio) return;
	sound_open = false;
	sleep_ms(5);                         /* core 1 out of sound_work */
	audio_out = open_output(true);
	sound_open = audio_out >= 0;
}

void init_digi(void) {
	if (digi_audiospec) return;
	digi_audiospec = &spec;
	prince_opl_reset();
	audio_out = open_output(false);
	sound_open = audio_out >= 0;
	video_core1_work = sound_work;
}
