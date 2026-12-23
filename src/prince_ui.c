/*
 * frank-prince — the menus in the firmware's flow (see prince_ui.h), and the
 * settings they show.
 *
 * Over a game the menus' screen is the engine's memory (prince_mem.h): it is
 * put aside first, and nothing of the engine may be read or written until it
 * is back. The settings are all the firmware's own (prince_cfg.h); those of
 * the engine go to it afterwards (prince_opts_to_engine).
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "prince_ui.h"

#include <stdio.h>
#include <string.h>

#include "frank/audio.h"
#include "frank/platform.h"
#include "frank/video.h"
#include "hardware/clocks.h"
#include "hardware/structs/qmi.h"
#include "pico/stdlib.h"
#include "ui/browser.h"
#include "ui/browser_view.h"
#include "ui/ingame.h"
#include "ui/settings_ui.h"
#include "ui/ui_core.h"
#include "ui/welcome.h"
#include "prince_cfg.h"
#include "prince_fixes.h"
#include "prince_glue.h"
#include "prince_mem.h"
#include "prince_video.h"

#ifndef FRANK_VERSION
#define FRANK_VERSION "?"
#endif
#define BOARD FRANK_BOARD_ID
#define COUNT(a) ((int)(sizeof(a) / sizeof((a)[0])))

static bool in_game;        /* the settings over a game, not the launcher's */
static bool restart_asked;  /* new clocks: from a fresh start */
static const prince_game_t *playing;
static prince_state_t state;  /* the game's, before it was put aside */
static int level_wanted = 1, level_chosen;

static bool g_game(void) { return in_game; }
static bool launcher_only(void) { return !in_game; }
static bool enhanced(void) { return prince_cfg.enhanced != 0; }

/* ---- the firmware's own settings ---- */

#define PICTURE(name) \
    static int get_##name(void) { return prince_cfg.name; } \
    static void set_##name(int v) { prince_cfg.name = v; prince_cfg_apply_picture(); }
PICTURE(shift_x)
PICTURE(shift_y)
PICTURE(stretch)
PICTURE(show_fps)

static bool crt_offered(void) { return video_crt_available(); }
static void crt_apply(void) { video_set_crt(prince_cfg.crt, prince_cfg.crt_strength); }
static int get_crt(void) { return prince_cfg.crt; }
static void set_crt(int v) { prince_cfg.crt = v; crt_apply(); }
static bool crt_on(void) { return crt_offered() && prince_cfg.crt != PRINCE_CRT_OFF; }
static int get_crt_strength(void) { return prince_cfg.crt_strength; }
static void set_crt_strength(int v) { prince_cfg.crt_strength = v; crt_apply(); }

/* the clocks: the safe ones first (the image's, 66, 66); the PSRAM's and
 * flash's tops the board's; a CPU clock its picture cannot take is not
 * offered (PIO HDMI: 504 only) */
static const int cpu_mhz[] = {378, 504};
static const int mem_mhz[] = {66, 84, 100, 126, 168};
static int index_of(const int *a, int n, int v) {
    for (int i = 0; i < n; i++)
        if (a[i] == v) return i;
    return n - 1;
}
static int get_cpu(void) { return index_of(cpu_mhz, 2, prince_cfg.cpu_mhz); }
static void set_cpu(int v) { prince_cfg.cpu_mhz = cpu_mhz[v]; }
static bool cpu_ok(int v) { return prince_cfg_fit_cpu(cpu_mhz[v]) == cpu_mhz[v]; }
static int get_psram(void) { return index_of(mem_mhz, 5, prince_cfg.psram_mhz); }
static void set_psram(int v) { prince_cfg.psram_mhz = mem_mhz[v]; }
static bool psram_ok(int v) { return mem_mhz[v] <= prince_cfg_psram_top(); }
static int get_flash(void) { return index_of(mem_mhz, 5, prince_cfg.flash_mhz); }
static void set_flash(int v) { prince_cfg.flash_mhz = mem_mhz[v]; }
static bool flash_ok(int v) { return mem_mhz[v] <= prince_cfg_flash_top(); }
static bool cpu_changeable(void) { return !PRINCE_CPU_FIXED && cpu_ok(0); }
static void reset_clocks(void) { prince_cfg_default_clocks(); }
static void set_audio(int v) { prince_cfg.audio = v; }
/* the outputs this board has. The HAT by its board file, not by asking the
 * bus: its I2C pins may be the PS/2 port (Z0), probed while it runs. */
static bool audio_ok(int v) {
    switch (v) {
    case PRINCE_AUDIO_ANALOG: return true;
    case PRINCE_AUDIO_HDMI: return frank_audio_available(FRANK_AUDIO_HDMI);
    case PRINCE_AUDIO_SPEAKER: return frank_audio_available(FRANK_AUDIO_SPEAKER);
    case PRINCE_AUDIO_HEADPHONES: return frank_audio_available(FRANK_AUDIO_HEADPHONES);
#ifdef FRANK_HAS_AUDIO_HAT
    case PRINCE_AUDIO_HAT: return true;
#endif
    default: return false;
    }
}
/* an output this image has not (HDMI on a VGA or composite image, the card's
 * ini written by the HDMI one) shows as AUTO, which is what plays; the ini
 * keeps it until another is chosen */
static int get_audio(void) { return audio_ok(prince_cfg.audio) ? prince_cfg.audio : PRINCE_AUDIO_ANALOG; }
static bool is_composite(void) { return !strcmp(frank_video_backend(), "composite"); }
static int get_tv(void) { return prince_cfg.tv_pal; }
static void set_tv(int v) { prince_cfg.tv_pal = v; }

/* start at boot: over a game, this one or not; in the launcher, any found */
static const prince_game_t *found[PRINCE_GAMES_MAX];
static int nfound;
static const char *boot_names[PRINCE_GAMES_MAX + 1];
static int get_autostart(void) {
    if (in_game) return !strcmp(prince_cfg.autostart, prince_game_id(playing));
    for (int i = 0; i < nfound; i++)
        if (!strcmp(prince_cfg.autostart, prince_game_id(found[i]))) return i + 1;
    return 0;
}
static void set_autostart(int v) {
    const char *f = !v ? "" : in_game ? prince_game_id(playing) : prince_game_id(found[v - 1]);
    snprintf(prince_cfg.autostart, sizeof prince_cfg.autostart, "%s", f);
}

static const char *version_text(void) {
    static char buf[48];
    snprintf(buf, sizeof buf, "v%s  \xC2\xB7  %s", FRANK_VERSION, BOARD);
    return buf;
}
static const char *clocks_text(void) {
    static char buf[48];
    const unsigned sys = (unsigned)(clock_get_hz(clk_sys) / 1000000);
    const unsigned m1 = (qmi_hw->m[1].timing & QMI_M1_TIMING_CLKDIV_BITS) >> QMI_M1_TIMING_CLKDIV_LSB;
    const unsigned m0 = (qmi_hw->m[0].timing & QMI_M0_TIMING_CLKDIV_BITS) >> QMI_M0_TIMING_CLKDIV_LSB;
    snprintf(buf, sizeof buf, "%u / %u / %u MHz", sys, m1 ? sys / m1 : 0, m0 ? sys / m0 : 0);
    return buf;
}

/* ---- the items ---- */

static const char *const layout_opts[] = {"US", "UK", "German", "French"};
static const char *const cpu_opts[] = {"378 MHz", "504 MHz"};
static const char *const audio_opts[] = {"Board", "HDMI", "Speaker", "Headphones", "HAT"};
static const char *const tv_opts[] = {"NTSC", "PAL"};
static const char *const mem_opts[] = {"66 MHz", "84 MHz", "100 MHz", "126 MHz", "168 MHz"};
static const char *const crt_opts[] = {"Off", "Scanlines", "Aperture grille"};
static const char *const pad_opts[] = {"Crouch", "Jump"};
static const char *const stick_opts[] = {"All ways", "Across only"};
static const char *const cheat_opts[] = {"Off", "On", "On, with debug"};

#define KEY(l, i) {l, SI_KEY, .var = &prince_cfg.key[i], .help = "Enter or A, then the new key. Esc cancels."}
#define CLOCK_HELP " From the next start (the board restarts on leaving Settings). A start that hangs comes back at the safe clocks."

static const si_item_t picture[] = {
    {"CRT effect", SI_RADIO, 0, 2, crt_opts, crt_offered, .get = get_crt, .set = set_crt,
     .help = "A tube TV's look on the game: dark lines between the picture's lines, and with the grille its red, "
             "green and blue stripes. HDMI on the HSTX boards."},
    {"Scanlines", SI_INT, 0, 10, .visible = crt_on, .get = get_crt_strength, .set = set_crt_strength,
     .help = "How dark the lines between the picture's lines are."},
    {"Full height", SI_BOOL, .get = get_stretch, .set = set_stretch,
     .help = "The game's 200 lines over the whole screen, as a VGA monitor showed them. Off: 1:1, black above and "
             "below. Alt+Enter in the game."},
    {"Torch light", SI_BOOL, .var = &prince_cfg.lighting, .help = "What is not near a torch is darker. Not in the original."},
    {"Fades", SI_BOOL, .var = &prince_cfg.fade, .help = "Between the title's pictures, the scenes and the levels."},
    {"Flashes", SI_BOOL, .var = &prince_cfg.flash, .help = "The whole screen at a hit or a potion. Off for eyes that mind them."},
    {"FPS counter", SI_BOOL, .get = get_show_fps, .set = set_show_fps,
     .help = "Pictures a second, top right. The game itself runs at 12 steps a second, 10 in a fight, as the original."},
    {"Shift across", SI_INT, -32, 32, .get = get_shift_x, .set = set_shift_x,
     .help = "Moves the game's picture, for a TV that cuts its edges off."},
    {"Shift down", SI_INT, -32, 32, .get = get_shift_y, .set = set_shift_y, .help = "Moves the game's picture up or down."},
    {"TV system", SI_RADIO, 0, 1, tv_opts, is_composite, .get = get_tv, .set = set_tv,
     .help = "Composite: the TV's colour system. From the next start."},
};

static const si_item_t sound[] = {
    {"Output", SI_RADIO, 0, 4, audio_opts, NULL, audio_ok, .get = get_audio, .set = set_audio,
     .help = "Board: its DAC, a HAT or PWM (the picture plain DVI). HDMI: in the cable. Speaker, Headphones: the "
             "board's codec. From leaving the menu. DEL held at power-on: Board."},
    {"Effects volume", SI_INT, 0, 10, .var = &prince_cfg.fx_volume, .help = "Steps, swords, gates and falls."},
    {"Music volume", SI_INT, 0, 10, .var = &prince_cfg.music_volume, .help = "The AdLib's music, or a level set's own."},
    {"Music", SI_BOOL, .var = &prince_cfg.music, .help = "Ctrl+S in the game switches all sound."},
};

static const si_item_t controls[] = {
    {"Keyboard layout", SI_RADIO, 0, 3, layout_opts, .var = &prince_cfg.keyboard,
     .help = "The keyboard's layout (the digit row stays digits)."},
    KEY("Left", 0), KEY("Right", 1), KEY("Up, jump", 2), KEY("Down, crouch", 3), KEY("Jump left", 4), KEY("Jump right", 5),
    KEY("Act: grip, pick up, strike", 6), KEY("Restart, go on", 7), KEY("Pause", 8),
};

static const si_item_t pad[] = {
    {"A button", SI_RADIO, 0, 1, pad_opts, .var = &prince_cfg.jump_on_a,
     .help = "Y does the other. B, X and the shoulders act; Start pauses, Back opens this menu."},
    {"Sticks", SI_RADIO, 0, 1, stick_opts, .var = &prince_cfg.stick_across,
     .help = "Across only: a stick walks and runs; jumping and crouching are the buttons' and the D-pad's."},
    {"Dead zone", SI_INT, 5, 60, .var = &prince_cfg.dead_zone, .help = "Percent of the sticks' travel that does nothing."},
};

static void go_to_level(void) {
    level_chosen = level_wanted;
    settings_ui_leave();
}
static const si_item_t game[] = {
    {"Level", SI_INT, 1, 14, .visible = g_game, .var = &level_wanted, .help = "For the line below."},
    {"Go to this level", SI_ACTION, .visible = g_game, .run = go_to_level,
     .help = "It starts now, with a fresh hour. Alt+F1 .. Alt+F12 on the title do the same."},
    {"Cheats", SI_RADIO, 0, 2, cheat_opts, .var = &prince_cfg.cheats,
     .help = "Shift+L next level, K kills the guard, Shift+T a life more, Shift+S heals, Shift+W floats, + and - the "
             "time, R revives. Alt+Esc in the game. Debug: T shows the time, [ and ] nudge."},
    {"Loading costs time", SI_BOOL, .var = &prince_cfg.save_penalty,
     .help = "A quick load (F9) takes some of the hour, as a death does. Quick save is F6."},
    {"Copy protection level", SI_BOOL, .var = &prince_cfg.copyprot,
     .help = "The room of potions with the manual's letters, after level 1. The answer is shown nowhere but there."},
};

#define FIX_X(name, label, help_) {label, SI_BOOL, .visible = enhanced, .help = help_},
static si_item_t fixes[1 + PRINCE_FIX_COUNT] = {
    {"Enhanced mode", SI_BOOL, .var = &prince_cfg.enhanced,
     .help = "The original's bugs fixed and a few moves added, each to be chosen below. Off: exactly the original, "
             "tricks included."},
    PRINCE_FIXES(FIX_X)
};

static si_item_t system_items[] = {
    {"CPU clock", SI_RADIO, 0, 1, cpu_opts, cpu_changeable, cpu_ok, .get = get_cpu, .set = set_cpu,
     .help = "The processor's speed (504 by default)." CLOCK_HELP},
    {"PSRAM clock", SI_RADIO, 0, 4, mem_opts, NULL, psram_ok, .get = get_psram, .set = set_psram,
     .help = "At most: the game's memory (126 by default)." CLOCK_HELP},
    {"Flash clock", SI_RADIO, 0, 4, mem_opts, NULL, flash_ok, .get = get_flash, .set = set_flash,
     .help = "At most: the firmware's memory (126 by default)." CLOCK_HELP},
    {"Default clocks", SI_ACTION, .run = reset_clocks, .help = "504 / 126 / 126 MHz from the next start."},
    {"Welcome screen", SI_BOOL, .var = &prince_cfg.welcome, .help = "The palace by night when the board starts."},
    {"Start at boot", SI_BOOL, .visible = g_game, .get = get_autostart, .set = set_autostart,
     .help = "This one starts by itself at boot; a button in its first 3 seconds shows the list."},
    {"Start at boot", SI_RADIO, 0, 0, boot_names, launcher_only, .get = get_autostart, .set = set_autostart,
     .help = "What starts by itself at boot; a button in its first 3 seconds shows the list."},
    {"Clocks now", SI_INFO, .text = clocks_text, .help = "CPU, PSRAM and flash, as they run."},
    {"Version", SI_INFO, .text = version_text,
     .help = "frank-prince: Prince of Persia (SDLPoP) for the FRANK boards. rh1.tech"},
};

static const si_cat_t cats[] = {
    {"Picture", picture, COUNT(picture), NULL},
    {"Sound", sound, COUNT(sound), NULL},
    {"Controls", controls, COUNT(controls), NULL},
    {"Gamepad", pad, COUNT(pad), NULL},
    {"Game", game, COUNT(game), NULL},
    {"Fixes", fixes, COUNT(fixes), NULL},
    {"System", system_items, COUNT(system_items), NULL},
};

/* a new key for it; whoever had it gets its old one */
static void bind(const si_item_t *it, int key) {
    for (int i = 0; i < PRINCE_KEYS; i++)
        if (&prince_cfg.key[i] != it->var && prince_cfg.key[i] == key) prince_cfg.key[i] = *it->var;
    *it->var = key;
}

static int key_from_hid(int hid) { return hid == 0x45 ? 0 : hid; }   /* F12 is the menu's */

static const char *key_name(int u) {
    static char b[12];
    static const struct { uint8_t u; const char *name; } names[] = {
        {0x28, "ENTER"}, {0x29, "ESC"}, {0x2A, "BACKSPACE"}, {0x2B, "TAB"}, {0x2C, "SPACE"}, {0x2D, "-"}, {0x2E, "="},
        {0x2F, "["}, {0x30, "]"}, {0x31, "\\"}, {0x33, ";"}, {0x34, "'"}, {0x35, "`"}, {0x36, ","}, {0x37, "."},
        {0x38, "/"}, {0x39, "CAPS LOCK"}, {0x49, "INSERT"}, {0x4A, "HOME"}, {0x4B, "PAGE UP"}, {0x4C, "DELETE"},
        {0x4D, "END"}, {0x4E, "PAGE DOWN"}, {0x4F, "RIGHT"}, {0x50, "LEFT"}, {0x51, "DOWN"}, {0x52, "UP"},
        {0x54, "KP /"}, {0x55, "KP *"}, {0x56, "KP -"}, {0x57, "KP +"}, {0x58, "KP ENTER"}, {0x62, "KP 0"}, {0x63, "KP ."},
        {0xE0, "LEFT CTRL"}, {0xE1, "LEFT SHIFT"}, {0xE2, "LEFT ALT"}, {0xE4, "RIGHT CTRL"}, {0xE5, "RIGHT SHIFT"},
        {0xE6, "RIGHT ALT"}};
    for (int i = 0; i < COUNT(names); i++)
        if (names[i].u == u) return names[i].name;
    if (u >= 0x04 && u <= 0x1D) snprintf(b, sizeof b, "%c", 'A' + u - 0x04);
    else if (u >= 0x1E && u <= 0x27) snprintf(b, sizeof b, "%d", (u - 0x1D) % 10);
    else if (u >= 0x3A && u <= 0x45) snprintf(b, sizeof b, "F%d", u - 0x39);
    else if (u >= 0x59 && u <= 0x61) snprintf(b, sizeof b, "KP %d", u - 0x58);
    else snprintf(b, sizeof b, u ? "KEY %02X" : "---", u);
    return b;
}

/* ---- the settings screen ---- */

static void run_settings(void) {
    const int cpu = prince_cfg.cpu_mhz, psram = prince_cfg.psram_mhz, flash = prince_cfg.flash_mhz, tv = prince_cfg.tv_pal;
    for (int i = 0; i < COUNT(system_items); i++)   /* the launcher's choice of games */
        if (system_items[i].opts == boot_names) system_items[i].hi = nfound;
    for (int i = 0; i < PRINCE_FIX_COUNT; i++) fixes[1 + i].var = &prince_cfg.fix[i];
    boot_names[0] = "Off";
    for (int i = 0; i < nfound; i++) boot_names[i + 1] = found[i]->label;
    static const settings_ui_ctx_t ctx = {
        .board = BOARD, .version = FRANK_VERSION, .cats = cats, .ncats = COUNT(cats),
        .key_name = key_name, .key_from_hid = key_from_hid, .bind = bind,
    };
    settings_ui_run(&ctx);
    prince_cfg_save();
    if (prince_cfg.cpu_mhz != cpu || prince_cfg.psram_mhz != psram || prince_cfg.flash_mhz != flash || prince_cfg.tv_pal != tv)
        restart_asked = true;
    if (!in_game && restart_asked) {
        printf("settings: new clocks, restarting\n");
        frank_reboot_clean(false);
    }
}

/* ---- the launcher ---- */

void prince_ui_init(void) {
    ui_init();
    prince_inject_init();
}

static void screen_on(void) {
    if (!video_set_ui(true)) printf("menus: no 640x480 on this output\n");
}

const prince_game_t *prince_ui_launcher(const char *notice) {
    in_game = false;
    nfound = prince_games_scan(found, COUNT(found));
    screen_on();
    prince_cfg_boot_ok();   /* the menus are up: the clocks work */
    if (prince_cfg.welcome) welcome_run(BOARD, FRANK_VERSION, clocks_text());
    if (!nfound)
        prince_ui_error("NO GAME FOUND", "Put the prince folder of prince.zip (KID, LEVELS, PV,",
                     "TITLE, VDUNGEON ...) at the root of the card.", "Restart once it is there");
    int sel = get_autostart() - 1;
    bool autostart = sel >= 0;
    if (sel < 0) sel = 0;
    for (;;) {
        const browser_result_t r = browser_run(found, nfound, &sel, autostart, notice, BOARD, FRANK_VERSION);
        autostart = false;
        if (r == BROWSER_PLAY) break;
        run_settings();
    }
    /* the screen goes, the game block becomes the engine's again */
    playing = found[sel];
    video_set_ui(false);
    prince_mem_game_fresh();
    return playing;
}

void prince_ui_error(const char *title, const char *line1, const char *line2, const char *hint) {
    printf("%s: %s %s\n", title, line1, line2 ? line2 : "");
    screen_on();
    theme_load_palette();
    gfx_target(ui_back);
    bv_draw_page(BOARD, FRANK_VERSION);
    text_draw_center(&font_title, GFX_W / 2, 180, title, RAMP_ACCENT);
    text_draw_center(&font_body, GFX_W / 2, 230, line1, RAMP_TEXT);
    if (line2) text_draw_center(&font_body, GFX_W / 2, 256, line2, RAMP_TEXT);
    if (hint) text_draw_center(&font_small, GFX_W / 2, UI_FOOTER_Y + 30, hint, RAMP_CHROME);
    gfx_target(NULL);
    ui_show(0);
    ui_present();
    ui_fade_in(12);
    for (;;) ui_hal_wait_vblank();
}

/* ---- over a game ---- */

bool prince_ui_ingame(void) {
    in_game = true;
    nfound = 0;
    /* the paused picture and the engine's settings, before the menus take
     * its memory */
    static uint8_t *shot;   /* PSRAM, kept */
    static uint8_t rgb[256][3];
    if (!shot) shot = ui_hal_alloc(GAME_W * GAME_H);
    if (!shot) return false;
    video_shown_copy(shot);
    memcpy(rgb, video_shown_rgb(), sizeof rgb);
    prince_state_get(&state);
    if (state.level >= 1 && state.level <= 14) level_wanted = state.level;
    level_chosen = 0;
    if (!prince_mem_game_out()) {
        printf("menus: no PSRAM to put the game aside\n");
        return false;
    }
    bool quit = false;
    int ask = PRINCE_ASK_NONE;
    if (video_set_ui(true)) {
        const ingame_ctx_t ic = {.shot = shot, .rgb = (const uint8_t (*)[3])rgb, .title = playing->label,
                                 .offer = (state.in_level ? 1u << IG_SAVE | 1u << IG_RESTART : 0) |
                                          (state.can_load ? 1u << IG_LOAD : 0)};
        for (;;) {
            const ig_result_t r = ingame_menu(&ic);
            if (r != IG_SETTINGS) {
                quit = r == IG_QUIT;
                ask = r == IG_SAVE ? PRINCE_ASK_SAVE : r == IG_LOAD ? PRINCE_ASK_LOAD : r == IG_RESTART ? PRINCE_ASK_RESTART : 0;
                break;
            }
            run_settings();
            if (level_chosen) break;
        }
    }
    prince_mem_game_in();   /* before the picture is the game's again */
    video_set_ui(false);
    video_restore();
    prince_opts_to_engine();
    prince_level_asked = level_chosen;
    prince_ask(ask);
    if (restart_asked) {
        printf("settings: new clocks, restarting\n");
        frank_reboot_clean(false);
    }
    prince_sound_reopen();
    crt_apply();
    return quit;
}
