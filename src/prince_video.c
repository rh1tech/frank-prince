/*
 * frank-prince — the picture (see prince_video.h)
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "prince_video.h"

#include <stdio.h>
#include <string.h>

#include "font6x8.h"
#include "frank/platform.h"
#include "frank/video.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include "prince_mem.h"

#define W FRANK_VIDEO_W
#define H FRANK_VIDEO_H
#define UI_W 640
#define UI_H 480

void (*volatile video_core1_work)(void);

static uint8_t *shown[2];                  /* the game's two pictures */
static int front_idx;
static uint8_t *volatile front;            /* on the screen; NULL: black */
static uint8_t *volatile next_front;       /* from the next blank */
static volatile uint32_t frames;
static int16_t row_of[H];                  /* a screen row's picture row, -1: black */
static int shift_x;

static uint8_t rgb[256 * 3], rgb_shown[256 * 3];
static bool pal_dirty;

static volatile bool ui_on;
static bool crt_ok;
static const uint8_t *ui_rgb;              /* the menus' colours (ui_hal_pico.c keeps them) */

/* An output without 640x480 (the one-pin composite: 320x240) shows the menus
 * halved: core 1 makes each row from two of theirs ahead of the interrupt, the
 * brightest of each 2x2, so thin light text stays */
#if FRANK_VIDEO_OUT_CVBS
#define UI_HALF 1
#define RING 16
static volatile bool ui_half;
static uint8_t ui_lum[256];
static uint8_t ring[RING][W] __attribute__((aligned(4)));
static volatile int32_t ring_row[RING];
static volatile int32_t last_row = -1;
#else
#define UI_HALF 0
#endif

static const uint8_t *__not_in_flash_func(row_cb)(uint32_t row) {
    if (ui_on) {
#if UI_HALF
        if (ui_half) {
            last_row = (int32_t)row;
            return ring_row[row % RING] == (int32_t)row ? ring[row % RING] : NULL;
        }
#endif
        return row < UI_H ? prince_mem_screen() + row * UI_W : NULL;
    }
    const uint8_t *fb = front;
    if (!fb || row >= H || row_of[row] < 0) return NULL;   /* black */
    return fb + row_of[row] * GAME_W;
}

static void __not_in_flash_func(vsync_cb)(void) {
    frames++;
#if UI_HALF
    last_row = -1;
#endif
    uint8_t *n = next_front;
    if (!n) return;
    front = n;
    __dmb();
    next_front = NULL;
}

#if UI_HALF
static void __not_in_flash_func(half_rows)(void) {
    for (int k = 0; k < RING - 1; k++) {
        const int row = (int)((last_row + 1 + k) % H), s = row % RING;
        if (ring_row[s] == row) continue;
        ring_row[s] = -1;
        __dmb();
        const uint8_t *a = prince_mem_screen() + 2 * row * UI_W, *b = a + UI_W;
        uint8_t *d = ring[s];
        for (int x = 0; x < W; x++, a += 2, b += 2) {
            uint8_t p = a[0], r = b[0];
            if (ui_lum[a[1]] > ui_lum[p]) p = a[1];
            if (ui_lum[b[1]] > ui_lum[r]) r = b[1];
            d[x] = ui_lum[r] > ui_lum[p] ? r : p;
        }
        __dmb();
        ring_row[s] = row;
    }
    /* the menus draw on their screen all the time: a row not on its way out
     * is made again the next time round */
    for (int s = 0; s < RING; s++) {
        const int32_t d = ring_row[s] - last_row;
        if (ring_row[s] >= 0 && (d < 0 || d >= RING)) ring_row[s] = -1;
    }
}
#endif

static void __not_in_flash_func(core1_idle)(void) {
#if UI_HALF
    if (ui_on && ui_half) half_rows();
#endif
    void (*work)(void) = video_core1_work;
    if (work) work();
}

static void core1_main(void) { frank_video_run(core1_idle); }

void video_init(void) {
    video_set_geometry(false, 0, 0);
#if UI_HALF
    for (int s = 0; s < RING; s++) ring_row[s] = -1;
#endif
    frank_video_init();
    frank_video_set_row_callback(row_cb);
    frank_video_set_vsync_callback(vsync_cb);
    crt_ok = frank_video_set_crt(FRANK_CRT_SCANLINES, 5) && frank_video_set_crt(FRANK_CRT_OFF, 5);
    frank_launch_core1(core1_main);
}

void video_set_tv_pal(bool pal) { frank_video_set_composite_pal(pal); }

uint32_t video_frame_count(void) { return frames; }

bool video_wait_vsync(void) {
    const uint32_t f = frames;
    const absolute_time_t until = make_timeout_time_ms(50);
    while (frames == f)
        if (time_reached(until)) return false;
    return true;
}

/* ---- the game's picture ---- */

void video_set_geometry(bool stretch, int sx, int sy) {
    shift_x = sx;
    for (int y = 0; y < H; y++) {
        const int s = y - sy;
        const int r = s < 0 || s >= H ? -1 : stretch ? s * GAME_H / H : s - (H - GAME_H) / 2;
        row_of[y] = (int16_t)(r < 0 || r >= GAME_H ? -1 : r);
    }
}

void video_set_buffers(uint8_t *a, uint8_t *b) {
    shown[0] = a;
    shown[1] = b;
    front_idx = 0;
    next_front = NULL;
    front = a;
}

static void wait_flip(void) {
    const absolute_time_t until = make_timeout_time_ms(50);   /* a frame is 16.7 ms */
    while (next_front)
        if (time_reached(until)) {   /* no scan-out: take the picture anyway */
            front = next_front;
            next_front = NULL;
        }
}

/* ---- the frame counter: how many pictures went up in the last second ---- */

bool video_show_fps;
static char fps_text[12];

#if PRINCE_BENCH   /* the time a picture takes to make, without the waits, to the console */
static uint32_t work_from, work_us, work_top, work_n;
uint32_t video_bench_waited;   /* the engine's own waits (SDL_Delay): not work */
static void bench(uint32_t now) {
    const uint32_t us = now - work_from - video_bench_waited;
    if (us > work_top) work_top = us;
    work_us += us;
    static uint32_t t0;
    if (++work_n < 70 && now - t0 < 1000000) return;
    if (work_n > 5)
        printf("BENCH %lu fps, a picture %lu us, at most %lu us\n", (unsigned long)(work_n * 1000000ull / (now - t0)),
               (unsigned long)(work_us / work_n), (unsigned long)work_top);
    t0 = now, work_us = work_top = work_n = 0;
}
#endif

static void fps_count(void) {
    static uint32_t t0, n;
    n++;
    const uint32_t now = to_ms_since_boot(get_absolute_time());
    if (now - t0 < 1000) return;
    snprintf(fps_text, sizeof fps_text, "%lu FPS", (unsigned long)((n * 1000 + (now - t0) / 2) / (now - t0)));
    t0 = now;
    n = 0;
}

static void fps_put(uint8_t *fb, int x, int y, uint8_t c) {
    for (const char *s = fps_text; *s; s++, x += 6)
        for (int r = 0; r < 8; r++)
            for (int k = 0; k < 6; k++)
                if (font6x8[*s - 32][r] & (0x80 >> k)) fb[(y + r) * GAME_W + x + k] = c;
}

void __not_in_flash_func(video_present)(const uint8_t *src) {
#if PRINCE_BENCH
    bench(time_us_32());
#endif
    wait_flip();
#if PRINCE_BENCH
    work_from = time_us_32();
    video_bench_waited = 0;
#endif
    uint8_t *d = shown[front_idx ^ 1];
    if (!d) return;
    if (!shift_x) {
        memcpy(d, src, GAME_W * GAME_H);
    } else {
        const int sx = shift_x, n = GAME_W - (sx < 0 ? -sx : sx);
        memset(d, 0, GAME_W * GAME_H);   /* 0 is black in the game's palette */
        for (int y = 0; y < GAME_H; y++) memcpy(d + y * GAME_W + (sx > 0 ? sx : 0), src + y * GAME_W - (sx < 0 ? sx : 0), n);
    }
    fps_count();
    if (video_show_fps && fps_text[0]) {
        const int x = GAME_W - 3 - 6 * (int)strlen(fps_text);
        uint8_t ink = 0;                 /* the brightest there is */
        for (int i = 1, best = 0; i < 256; i++) {
            const int l = rgb[i * 3] + 2 * rgb[i * 3 + 1] + rgb[i * 3 + 2];
            if (l > best) best = l, ink = (uint8_t)i;
        }
        fps_put(d, x + 1, 3, 0);
        fps_put(d, x, 2, ink);
    }
    if (pal_dirty) {   /* the output shows it from the blank the picture goes up at */
        pal_dirty = false;
        memcpy(rgb_shown, rgb, sizeof rgb);
        frank_video_set_palette(rgb, 3);
    }
    front_idx ^= 1;
    __dmb();
    next_front = d;
}

static inline uint8_t less(uint32_t v, int by) { return (int)(v & 255) > by ? (uint8_t)((v & 255) - (unsigned)by) : 0; }

void video_palette(const uint32_t *c, int fade) {
    for (int i = 0; i < 256; i++) {
        rgb[i * 3] = less(c[i] >> 16, fade);
        rgb[i * 3 + 1] = less(c[i] >> 8, fade);
        rgb[i * 3 + 2] = less(c[i], fade);
    }
    pal_dirty = true;
}

void video_restore(void) {
    frank_video_set_palette(rgb_shown, 3);
}

const uint8_t *video_shown(void) {
    wait_flip();
    return front;
}
void video_shown_copy(uint8_t *dst) {
    const uint8_t *s = video_shown();
    const int sx = shift_x, n = GAME_W - (sx < 0 ? -sx : sx);
    if (sx) memset(dst, 0, GAME_W * GAME_H);
    for (int y = 0; y < GAME_H; y++) memcpy(dst + y * GAME_W - (sx < 0 ? sx : 0), s + y * GAME_W + (sx > 0 ? sx : 0), n);
}
const uint8_t *video_shown_rgb(void) { return rgb_shown; }

/* ---- the menus' 640x480 ---- */

bool video_set_ui(bool on) {
    if (on == ui_on) return true;
    /* black over the change: its frame shows the other mode's rows */
    static const uint8_t black[256 * 3];
    frank_video_set_palette(black, 3);
    video_wait_vsync();
    const bool half = on && !frank_video_set_mode(UI_W, UI_H);
    if ((half || !on) && !frank_video_set_mode(W, H)) return false;
#if UI_HALF
    ui_half = half;
    for (int s = 0; s < RING; s++) ring_row[s] = -1;
#else
    if (half) return false;
#endif
    ui_on = on;
    video_wait_vsync();
    return true;
}

void video_set_ui_palette(const uint8_t *p) {
    ui_rgb = p;
#if UI_HALF
    for (int i = 0; i < 256; i++) ui_lum[i] = (uint8_t)((p[i * 3] * 77 + p[i * 3 + 1] * 150 + p[i * 3 + 2] * 29) >> 8);
#endif
    frank_video_set_palette(p, 3);
}

/* PIO HDMI's 640x480 tables: the game block past the menus' screen */
void *frank_video_hires_memory(size_t n) {
    size_t have;
    uint8_t *p = prince_mem_spare(&have);
    return n <= have ? p : NULL;
}

/* ---- the CRT look ---- */

bool video_crt_available(void) { return crt_ok; }

bool video_set_crt(int mode, int strength) {
    if (!frank_video_set_crt(mode, strength)) return false;
    /* its tables from the colours shown now */
    if (mode) frank_video_set_palette(ui_on && ui_rgb ? ui_rgb : rgb_shown, 3);
    return true;
}
