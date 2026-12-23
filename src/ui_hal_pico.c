/*
 * frank-prince — the menus' machine (src/ui/ui_hal.h) on the board: the
 * 640x480 screen in the game block (src/prince_mem.c), frank-sdk's PSRAM heap,
 * keyboards, every pad, and pad presses from the console (~C k NAME~).
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdlib.h>
#include <string.h>

#include "prince_video.h"
#include "frank/input.h"
#include "frank/platform.h"
#include "frank/video.h"
#include "prince_mem.h"
#include "prince_cfg.h"
#include "prince_ui.h"
#include "pico/stdlib.h"
#include "ui/ui_core.h"

uint8_t *ui_hal_fb(void) { return prince_mem_screen(); }

void ui_hal_wait_vblank(void) {
    frank_watchdog_feed();   /* a menu's loop is the main loop while it is shown */
    frank_crumb_tick();
    frank_console_poll(NULL, NULL);
    video_wait_vsync();
}

void ui_hal_palette(const uint32_t *rgb) {
    static uint8_t pal[256 * 3] UI_PSRAM_BSS;
    for (int i = 0; i < 256; i++) {
        pal[i * 3] = (uint8_t)(rgb[i] >> 16);
        pal[i * 3 + 1] = (uint8_t)(rgb[i] >> 8);
        pal[i * 3 + 2] = (uint8_t)rgb[i];
    }
    video_set_ui_palette(pal);
}

uint32_t ui_hal_quantize(uint32_t c) {
    const bool pio = !strcmp(frank_video_backend(), "pio");
    uint32_t out = 0;
    for (int sh = 0; sh <= 16; sh += 8) {
        int v = (c >> sh) & 255;
        v = pio ? ui_balanced_level(v) : (v >> 3) * 255 / 31;
        out |= (uint32_t)v << sh;
    }
    return out;
}

void *ui_hal_alloc(size_t n) { return frank_psram_malloc(n); }

void ui_hal_audio(const int16_t *s, int n) {   /* the menus are silent */
    (void)s, (void)n;
}

uint32_t ui_hal_ms(void) { return to_ms_since_boot(get_absolute_time()); }

/* ---- pad presses from the console (frank-ecat's "~C k NAME~"): each held
 * 100 ms, the next 80 ms after its release; the game gets them too ---- */

#define INJECT_MAX 32
static uint32_t inject_q[INJECT_MAX];
static uint16_t inject_ms[INJECT_MAX];   /* how long each is held */
static int inject_head, inject_n;
static uint32_t inject_now;              /* the bits held by the console now */
static uint64_t inject_next;
static bool inject_down;

static void cmd_k(const char *a) {
    static const struct { const char *name; uint32_t bit; } names[] = {
        {"up", FRANK_PAD_UP}, {"down", FRANK_PAD_DOWN}, {"left", FRANK_PAD_LEFT}, {"right", FRANK_PAD_RIGHT},
        {"a", FRANK_PAD_SOUTH}, {"b", FRANK_PAD_EAST}, {"x", FRANK_PAD_WEST}, {"y", FRANK_PAD_NORTH},
        {"lb", FRANK_PAD_L1}, {"rb", FRANK_PAD_R1}, {"lt", FRANK_PAD_L2}, {"rt", FRANK_PAD_R2},
        {"start", FRANK_PAD_START}, {"back", FRANK_PAD_SELECT}, {"select", FRANK_PAD_SELECT},
        {"home", FRANK_PAD_HOME},
    };
    /* "a", "down down a", "start+back", "rt:2000" (held 2 s); Xbox names */
    char buf[96];
    strncpy(buf, a, sizeof buf - 1);
    buf[sizeof buf - 1] = 0;
    char *save = NULL;
    for (char *w = strtok_r(buf, " ", &save); w; w = strtok_r(NULL, " ", &save)) {
        uint32_t bits = 0;
        int ms = 100;
        char *colon = strchr(w, ':');
        if (colon) *colon = 0, ms = atoi(colon + 1);
        char *s2 = NULL;
        for (char *p = strtok_r(w, "+", &s2); p; p = strtok_r(NULL, "+", &s2))
            for (unsigned i = 0; i < sizeof names / sizeof names[0]; i++)
                if (!strcmp(p, names[i].name)) bits |= names[i].bit;
        if (bits && inject_n < INJECT_MAX) {
            int at = (inject_head + inject_n++) % INJECT_MAX;
            inject_q[at] = bits;
            inject_ms[at] = (uint16_t)(ms < 20 ? 20 : ms > 10000 ? 10000 : ms);
        }
    }
}

void prince_inject_init(void) {
    frank_console_add("k", cmd_k, "NAME...: press pad buttons (up down left right a b x y lb rb lt rt start back home; a+b, a:2000)");
}

uint32_t prince_inject_pad(void) {
    uint64_t t = time_us_64();
    if (t < inject_next) return inject_now;
    if (inject_down) {
        inject_now = 0;
        inject_down = false;
        inject_next = t + 80000;
    } else if (inject_n) {
        inject_now = inject_q[inject_head];
        inject_next = t + inject_ms[inject_head] * 1000ull;
        inject_head = (inject_head + 1) % INJECT_MAX;
        inject_n--;
        inject_down = true;
    }
    return inject_now;
}

/* ---- buttons ---- */

#define KEY_A 0x04
#define KEY_X 0x1B
#define KEY_Z 0x1D
#define KEY_ENTER 0x28
#define KEY_ESC 0x29
#define KEY_BACKSPACE 0x2A
#define KEY_TAB 0x2B
#define KEY_SPACE 0x2C
#define KEY_F12 0x45
#define KEY_PGUP 0x4B
#define KEY_PGDN 0x4E
#define KEY_RIGHT 0x4F
#define KEY_LEFT 0x50
#define KEY_DOWN 0x51
#define KEY_UP 0x52
#define KEY_KP_ENTER 0x58

/* the device a button was last pressed on: 0 none yet, 1 a pad, 2 a keyboard */
static int last_dev;

bool ui_hal_text_crisp(void) {
    return !strcmp(frank_video_backend(), "composite") || !strcmp(frank_video_backend(), "cvbs");
}

bool ui_hal_kbd_hints(void) {
    if (last_dev) return last_dev == 2;
    return frank_input_keyboard() != FRANK_KBD_NONE;
}

/* every pad, the left stick as the D-pad */
uint32_t prince_pads(void) {
    uint32_t p = frank_input_pad(0) | frank_input_pad(1) | frank_input_pad_usb() | prince_inject_pad();
#ifdef FRANK_HAS_NESPAD
    p |= frank_input_pad_nes(0) | frank_input_pad_nes(1);
#endif
    int8_t ax[4];
    frank_input_pad_axes(0, ax);
    if (ax[1] < -64) p |= FRANK_PAD_UP;
    if (ax[1] > 64) p |= FRANK_PAD_DOWN;
    if (ax[0] < -64) p |= FRANK_PAD_LEFT;
    if (ax[0] > 64) p |= FRANK_PAD_RIGHT;
    return p;
}

uint32_t ui_hal_buttons(void) {
    frank_input_poll();
    prince_cfg_dvi_check();   /* DEL at power-on: the defaults back, saved */
    const uint32_t p = prince_pads();
    uint32_t b = 0, k = 0;   /* k: what the keyboard gives */
    if (frank_input_key_held(KEY_UP)) k |= UI_BTN_UP;
    if (frank_input_key_held(KEY_DOWN)) k |= UI_BTN_DOWN;
    if (frank_input_key_held(KEY_LEFT)) k |= UI_BTN_LEFT;
    if (frank_input_key_held(KEY_RIGHT)) k |= UI_BTN_RIGHT;
    if (frank_input_key_held(KEY_ENTER) || frank_input_key_held(KEY_KP_ENTER)) k |= UI_BTN_A;
    if (frank_input_key_held(KEY_ESC) || frank_input_key_held(KEY_BACKSPACE)) k |= UI_BTN_B;
    if (frank_input_key_held(KEY_TAB)) k |= UI_BTN_SELECT;
    if (frank_input_key_held(KEY_PGUP)) k |= UI_BTN_L;
    if (frank_input_key_held(KEY_PGDN)) k |= UI_BTN_R;
    if (frank_input_key_held(KEY_F12)) k |= UI_BTN_MENU;
    if (p & FRANK_PAD_UP) b |= UI_BTN_UP;
    if (p & FRANK_PAD_DOWN) b |= UI_BTN_DOWN;
    if (p & FRANK_PAD_LEFT) b |= UI_BTN_LEFT;
    if (p & FRANK_PAD_RIGHT) b |= UI_BTN_RIGHT;
    /* an Xbox pad's layout, as the games use the pads: A (south) chooses, B goes back */
    if (p & (FRANK_PAD_SOUTH | FRANK_PAD_R2)) b |= UI_BTN_A;
    if (p & FRANK_PAD_EAST) b |= UI_BTN_B;
    if (p & FRANK_PAD_START) b |= UI_BTN_START;
    if (p & FRANK_PAD_SELECT) b |= UI_BTN_SELECT;
    if (p & FRANK_PAD_L1) b |= UI_BTN_L;
    if (p & FRANK_PAD_R1) b |= UI_BTN_R;
    if (p & (FRANK_PAD_SELECT | FRANK_PAD_HOME)) b |= UI_BTN_MENU;   /* Back: the menu, as in the game */
    /* the hints follow the device a button was last pressed on */
    static uint32_t pads_was, k_was;
    if (p & ~pads_was) last_dev = 1;
    if (k & ~k_was) last_dev = 2;
    pads_was = p, k_was = k;
    return b | k;
}

uint32_t ui_hal_pad_raw(int dev, int port) {
    (void)dev, (void)port;
    return prince_pads();
}

bool ui_hal_key_held(uint8_t key) { return frank_input_key_held(key); }

static int key_pending;   /* a key ui_hal_char saw that was no character */

int ui_hal_key_pressed(void) {
    int k = key_pending;
    key_pending = 0;
    frank_key_t ev;
    while (!k && frank_input_key(&ev))
        if (ev.down) k = ev.key, last_dev = 2;
    return k;
}

int ui_hal_char(void) {
    frank_key_t k;
    while (frank_input_key(&k)) {
        if (!k.down) continue;
        last_dev = 2;
        bool shift = k.modifiers & 0x22;
        if (k.key >= KEY_A && k.key <= KEY_Z) return (shift ? 'A' : 'a') + (k.key - KEY_A);
        if (k.key >= 0x1E && k.key <= 0x26) return '1' + (k.key - 0x1E);
        if (k.key == 0x27) return '0';
        if (k.key == KEY_SPACE) return ' ';
        key_pending = k.key;
    }
    return 0;
}
