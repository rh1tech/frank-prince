/*
 * frank-prince — the menu screens rendered on the desktop, through the same
 * drawing code as the firmware, to PPM files (tools/host_render.sh makes
 * PNGs of them). The games' title screens come from $SD (a copy of the card).
 *
 *   SD=/path/to/card host_render OUT_DIR
 *
 * FN_PIO=1 shows the colours of the PIO output (the DC-balanced levels).
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <dirent.h>

#include "ff.h"
#include "prince_pic.h"
#include "prince_games.h"
#include "ui/browser.h"
#include "ui/ingame.h"
#include "ui/settings_ui.h"
#include "ui/ui_core.h"
#include "ui/welcome.h"

/* ---- FatFs on stdio ---- */

static void sd_path(char *out, size_t n, const char *p) {
    const char *root = getenv("SD") ? getenv("SD") : ".";
    snprintf(out, n, "%s/%s", root, p);
}
FRESULT f_open(FIL *f, const char *path, int mode) {
    (void)mode;
    char p[512];
    sd_path(p, sizeof p, path);
    f->fp = fopen(p, "rb");
    return f->fp ? FR_OK : FR_NO_FILE;
}
FRESULT f_read(FIL *f, void *buf, UINT n, UINT *got) {
    *got = (UINT)fread(buf, 1, n, f->fp);
    return FR_OK;
}
FRESULT f_lseek(FIL *f, FSIZE_t pos) { return fseek(f->fp, (long)pos, SEEK_SET) ? FR_NO_FILE : FR_OK; }
FRESULT f_close(FIL *f) {
    fclose(f->fp);
    return FR_OK;
}
FRESULT f_opendir(FFDIR *d, const char *path) {
    char p[512];
    sd_path(p, sizeof p, path);
    return (d->d = opendir(p)) ? FR_OK : FR_NO_FILE;
}
FRESULT f_readdir(FFDIR *d, FILINFO *fi) {
    struct dirent *e;
    do e = readdir(d->d);
    while (e && e->d_name[0] == '.');
    memset(fi, 0, sizeof *fi);
    if (!e) return FR_OK;
    snprintf(fi->fname, sizeof fi->fname, "%s", e->d_name);
    fi->fattrib = e->d_type == DT_DIR ? AM_DIR : 0;
    return FR_OK;
}
FRESULT f_closedir(FFDIR *d) { return closedir(d->d), FR_OK; }
void pic_free_screen(SDL_Surface *s) { (void)s; }
FRESULT f_stat(const char *path, FILINFO *fi) {
    FIL f;
    if (f_open(&f, path, FA_READ) != FR_OK) return FR_NO_FILE;
    fseek(f.fp, 0, SEEK_END);
    fi->fsize = (FSIZE_t)ftell(f.fp);
    f_close(&f);
    return FR_OK;
}

/* ---- ui_hal on the desktop ---- */

static uint8_t fb[UI_SCREEN_W * UI_SCREEN_H];
static uint32_t pal_shown[256];
static uint32_t ms;
static int pio;
static const char *out_dir;

/* a scripted run: buttons held over frames, the screen saved at others */
typedef struct {
    int frame;
    uint32_t buttons;   /* held from this frame on */
    const char *dump;   /* or the screen saved as this */
} step_t;
static const step_t *script;
static int frame;
static uint32_t held_now;

static void write_ppm(const char *name) {
    char p[512];
    snprintf(p, sizeof p, "%s/%s%s.ppm", out_dir, name, pio ? "_pio" : "");
    FILE *f = fopen(p, "wb");
    if (!f) return;
    fprintf(f, "P6\n%d %d\n255\n", UI_SCREEN_W, UI_SCREEN_H);
    for (int i = 0; i < UI_SCREEN_W * UI_SCREEN_H; i++) {
        const uint32_t c = ui_hal_quantize(pal_shown[fb[i]]);
        fputc((int)(c >> 16 & 255), f), fputc((int)(c >> 8 & 255), f), fputc((int)(c & 255), f);
    }
    fclose(f);
    printf("%s\n", p);
}

uint8_t *ui_hal_fb(void) { return fb; }
void ui_hal_wait_vblank(void) {
    ms += 16;
    frame++;
    for (const step_t *st = script; st && st->frame >= 0; st++) {
        if (st->frame != frame) continue;
        if (st->dump) write_ppm(st->dump);
        else held_now = st->buttons;
    }
}
void ui_hal_palette(const uint32_t *rgb) { memcpy(pal_shown, rgb, sizeof pal_shown); }
void *ui_hal_alloc(size_t n) { return calloc(1, n); }
uint32_t ui_hal_ms(void) { return ms; }
uint32_t ui_hal_buttons(void) { return held_now; }
bool ui_hal_kbd_hints(void) { return getenv("KBD") != NULL; }
bool ui_hal_text_crisp(void) { return getenv("CVBS") != NULL; }
void ui_hal_audio(const int16_t *s, int n) { (void)s, (void)n; }
int ui_hal_char(void) { return 0; }
int ui_hal_key_pressed(void) { return 0; }
bool ui_hal_key_held(uint8_t k) { (void)k; return false; }
uint32_t ui_hal_pad_raw(int d, int p) { (void)d, (void)p; return 0; }
uint32_t ui_hal_quantize(uint32_t c) {
    uint32_t out = 0;
    for (int sh = 0; sh <= 16; sh += 8) {
        int v = (c >> sh) & 255;
        v = pio ? ui_balanced_level(v) : (v >> 3) * 255 / 31;
        out |= (uint32_t)v << sh;
    }
    return out;
}

static void run(const step_t *s) {
    script = s;
    frame = 0;
    held_now = 0;
}

/* ---- a settings page to look at (the firmware's are src/prince_ui.c's) ---- */

static int v_crt = 2, v_str = 5, v_scr, v_gamma, v_fps = 1, v_sx, v_key = 'A', v_key2 = 0xad;
static const char *const crt_opts[] = {"Off", "Scanlines", "Aperture grille"};
static const si_item_t picture[] = {
    {"CRT effect", SI_RADIO, 0, 2, crt_opts, .var = &v_crt,
     .help = "A tube TV's look on the game: dark lines between the picture's lines, and with the grille its red, "
             "green and blue stripes. HDMI on the HSTX boards."},
    {"Scanlines", SI_INT, 0, 10, .var = &v_str, .help = "How dark the lines between the picture's lines are."},
    {"Torch light", SI_BOOL, .var = &v_scr, .help = "What is not near a torch is darker."},
    {"Full height", SI_BOOL, .var = &v_gamma, .help = "The game's 200 lines over the whole screen."},
    {"FPS counter", SI_BOOL, .var = &v_fps, .help = "Frames a second, top right."},
    {"Shift across", SI_INT, -32, 32, .var = &v_sx, .help = "Moves the game's picture."},
};
static const si_item_t keys[] = {
    {"Act: grip, pick up, strike", SI_KEY, .var = &v_key, .help = "Enter or A, then the new key. Esc cancels."},
    {"Left", SI_KEY, .var = &v_key2, .help = "Enter or A, then the new key. Esc cancels."},
};
static const si_cat_t cats[] = {
    {"Picture", picture, 6, NULL}, {"Sound", picture, 2, NULL}, {"Controls", picture, 3, NULL},
    {"Gamepad", picture, 4, NULL}, {"Keys", keys, 2, NULL}, {"System", picture, 1, NULL},
};
static const char *kname(int k) {
    static char b[8];
    if (k == 0xad) return "LEFT";
    snprintf(b, sizeof b, "%c", toupper(k));
    return b;
}
static int kfrom(int h) { return h; }
static void kbind(const si_item_t *it, int k) { *it->var = k; }

int main(int argc, char **argv) {
    out_dir = argc > 1 ? argv[1] : ".";
    pio = getenv("FN_PIO") != NULL;
    ui_init();

    static const step_t s_welcome[] = {{70, 0, "welcome"}, {260, 0, "welcome_2"}, {265, UI_BTN_A, NULL}, {-1, 0, NULL}};
    run(s_welcome);
    welcome_run("M2", "2.00", "504 / 126 / 126 MHz");

    const prince_game_t *found[PRINCE_GAMES_MAX];
    const int n = prince_games_scan(found, PRINCE_GAMES_MAX);
    printf("%d games in %s\n", n, getenv("SD") ? getenv("SD") : ".");
    if (!n) return fprintf(stderr, "no game: SD= is the card's root, with prince/ in it\n"), 1;
    static const step_t s_browser[] = {
        {40, 0, "browser"}, {42, UI_BTN_DOWN, NULL}, {44, 0, NULL}, {46, UI_BTN_DOWN, NULL}, {48, 0, NULL},
        {50, UI_BTN_DOWN, NULL}, {52, 0, NULL}, {100, 0, "browser_last"}, {102, UI_BTN_A, NULL},
        {-1, 0, NULL}};
    run(s_browser);
    int sel = 0;
    browser_run(found, n, &sel, false, NULL, "M2", "2.00");

    static const step_t s_settings[] = {
        {30, UI_BTN_A, NULL}, {32, 0, NULL}, {34, UI_BTN_DOWN, NULL}, {36, 0, NULL}, {60, 0, "settings"},
        {62, UI_BTN_B, NULL}, {64, 0, NULL}, {66, UI_BTN_B, NULL}, {68, 0, NULL}, {-1, 0, NULL}};
    run(s_settings);
    static const settings_ui_ctx_t ctx = {.board = "M2", .version = "2.00", .cats = cats, .ncats = 6,
                                          .key_name = kname, .key_from_hid = kfrom, .bind = kbind};
    settings_ui_run(&ctx);

    /* the paused game: the first game's title screen as its picture */
    static art_t art;
    static uint8_t shot[SHOT_W * SHOT_H];
    static uint8_t rgb[256][3];
    if (prince_game_title(found[0], &art, ART_COLORS)) {
        for (int i = 0; i < art.ncolors; i++)
            rgb[i][0] = (uint8_t)(art.pal[i] >> 16), rgb[i][1] = (uint8_t)(art.pal[i] >> 8), rgb[i][2] = (uint8_t)art.pal[i];
        memcpy(shot, art.px, 320 * 200);
    }
    static const step_t s_ingame[] = {{30, 0, "ingame"}, {32, UI_BTN_B, NULL}, {-1, 0, NULL}};
    run(s_ingame);
    const ingame_ctx_t ic = {.shot = shot, .rgb = (const uint8_t (*)[3])rgb, .title = found[0]->label, .offer = ~0u};
    ingame_menu(&ic);
    return 0;
}
