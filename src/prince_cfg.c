/*
 * frank-prince — the firmware's own settings (see prince_cfg.h): plain
 * key=value lines in frank-prince.ini at the root of the SD card.
 *
 * The clocks: the image starts at the safe ones, FRANK_CPU_MHZ (378; 504
 * where the picture needs it) / 66 / 66 MHz; the settings' (504 / 126 / 126
 * by default) are put to work here, before the picture and the sound start,
 * and the PSRAM is tested at them. A clock that does not work must not lock
 * the board out: while a start with them is on trial, watchdog scratch 3
 * says so and the watchdog is short; the menus coming up end the trial. A
 * start that hangs or crashes before then comes back with the mark set, and
 * the settings go to the safe clocks, as after a failed PSRAM test. DEL held
 * at power-on (frank-sdk: DVI) puts the sound back on the board's output and
 * the clocks back to 504 / 126 / 126.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "prince_cfg.h"
#include "ff.h"
#include "prince_fixes.h"
#include "prince_video.h"
#include "frank/platform.h"
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hardware/watchdog.h"
#include "hardware/xip_cache.h"
#include "frank/psram.h"
#include "frank/video.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define INI_PATH "frank-prince.ini"

prince_cfg_t prince_cfg;
bool prince_clocks_reverted;

static bool guard_armed;

_Static_assert(PRINCE_FIX_COUNT == sizeof prince_cfg.fix / sizeof prince_cfg.fix[0], "prince_cfg_t's fixes");
static const int default_keys[PRINCE_KEYS] = {0x50, 0x4F, 0x52, 0x51, 0x4A, 0x4B, 0xE5, 0x28, 0x29};

/* the plain numbers: their names in the ini, their limits */
static const struct { const char *name; int *var; int lo, hi; } numbers[] = {
    {"stick_across", &prince_cfg.stick_across, 0, 1}, {"jump_on_a", &prince_cfg.jump_on_a, 0, 1},
    {"music", &prince_cfg.music, 0, 1},               {"fade", &prince_cfg.fade, 0, 1},
    {"flash", &prince_cfg.flash, 0, 1},               {"lighting", &prince_cfg.lighting, 0, 1},
    {"copyprot", &prince_cfg.copyprot, 0, 1},         {"save_penalty", &prince_cfg.save_penalty, 0, 1},
    {"cheats", &prince_cfg.cheats, 0, 2},             {"enhanced", &prince_cfg.enhanced, 0, 1},
};
#define NUMBERS (sizeof numbers / sizeof numbers[0])

static void load(void) {
    memset(&prince_cfg, 0, sizeof(prince_cfg));
    prince_cfg.crt_strength = 5;
    prince_cfg.welcome = 1;
    prince_cfg.fx_volume = prince_cfg.music_volume = 10;
    prince_cfg.dead_zone = 25;
    prince_cfg.stick_across = prince_cfg.jump_on_a = 1;
    prince_cfg.music = prince_cfg.fade = prince_cfg.flash = prince_cfg.save_penalty = 1;
    for (int i = 0; i < PRINCE_FIX_COUNT; i++) prince_cfg.fix[i] = 1;
    memcpy(prince_cfg.key, default_keys, sizeof prince_cfg.key);
    prince_cfg_default_clocks();
    FIL f;
    if (f_open(&f, INI_PATH, FA_READ) != FR_OK) return;
    char line[160];
    while (f_gets(line, sizeof(line), &f)) {
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = 0;
        char *v = eq + 1;
        v[strcspn(v, "\r\n")] = 0;
        const int n = atoi(v);
        if (!strcmp(line, "cpu_mhz")) prince_cfg.cpu_mhz = n ? n : PRINCE_CPU_DEFAULT;   // 0 was "the build's"
        else if (!strcmp(line, "psram_mhz")) prince_cfg.psram_mhz = n ? n : PRINCE_MEM_DEFAULT;
        else if (!strcmp(line, "flash_mhz")) prince_cfg.flash_mhz = n ? n : PRINCE_MEM_DEFAULT;
        else if (!strcmp(line, "shift_x")) prince_cfg.shift_x = n;
        else if (!strcmp(line, "shift_y")) prince_cfg.shift_y = n;
        else if (!strcmp(line, "keyboard")) prince_cfg.keyboard = n;
        else if (!strcmp(line, "autostart")) snprintf(prince_cfg.autostart, sizeof(prince_cfg.autostart), "%s", v);
        else if (!strcmp(line, "audio")) {
            prince_cfg.audio = PRINCE_AUDIO_ANALOG;   // "analog", "auto", "i2s" and anything unknown
            for (int k = 0; k < PRINCE_AUDIO_COUNT; k++)
                if (!strcmp(v, prince_audio_names[k])) prince_cfg.audio = k;
        }
        else if (!strcmp(line, "tv")) prince_cfg.tv_pal = !strcmp(v, "pal");
        else if (!strcmp(line, "crt")) {
            for (int k = 0; k < PRINCE_CRT_COUNT; k++)
                if (!strcmp(v, prince_crt_names[k])) prince_cfg.crt = k;
        }
        else if (!strcmp(line, "crt_strength")) prince_cfg.crt_strength = n < 0 ? 0 : n > 10 ? 10 : n;
        else if (!strcmp(line, "welcome")) prince_cfg.welcome = n != 0;
        else if (!strcmp(line, "stretch")) prince_cfg.stretch = n != 0;
        else if (!strcmp(line, "show_fps")) prince_cfg.show_fps = n != 0;
        else if (!strcmp(line, "fx_volume")) prince_cfg.fx_volume = n < 0 ? 0 : n > 10 ? 10 : n;
        else if (!strcmp(line, "music_volume")) prince_cfg.music_volume = n < 0 ? 0 : n > 10 ? 10 : n;
        else if (!strcmp(line, "dead_zone")) prince_cfg.dead_zone = n < 0 ? 0 : n > 50 ? 50 : n;
        else if (!strcmp(line, "fixes_off")) {   /* the numbers of those switched off */
            for (char *t = v; *t;) {
                char *end;
                const long k = strtol(t, &end, 10);
                if (end == t) break;
                if (k >= 0 && k < PRINCE_FIX_COUNT) prince_cfg.fix[k] = 0;
                t = end;
            }
        }
        else if (!strcmp(line, "keys")) {
            char *t = v;
            for (int k = 0; k < PRINCE_KEYS; k++) {
                char *end;
                const long u = strtol(t, &end, 10);
                if (end == t) break;
                if (u > 0 && u < 256) prince_cfg.key[k] = (int)u;
                t = end;
            }
        }
        else
            for (unsigned k = 0; k < NUMBERS; k++)
                if (!strcmp(line, numbers[k].name)) *numbers[k].var = n < numbers[k].lo ? numbers[k].lo : n > numbers[k].hi ? numbers[k].hi : n;
    }
    f_close(&f);
}

static bool write(void) {
    FIL f;
    if (f_open(&f, INI_PATH, FA_WRITE | FA_CREATE_ALWAYS) != FR_OK) return false;
    f_printf(&f, "cpu_mhz=%d\npsram_mhz=%d\nflash_mhz=%d\nshift_x=%d\nshift_y=%d\nkeyboard=%d\nautostart=%s\naudio=%s\ntv=%s\n"
                 "crt=%s\ncrt_strength=%d\nwelcome=%d\n"
                 "stretch=%d\nshow_fps=%d\nfx_volume=%d\nmusic_volume=%d\ndead_zone=%d\n",
             prince_cfg.cpu_mhz, prince_cfg.psram_mhz, prince_cfg.flash_mhz, prince_cfg.shift_x, prince_cfg.shift_y, prince_cfg.keyboard,
             prince_cfg.autostart, prince_audio_names[prince_cfg.audio < PRINCE_AUDIO_COUNT ? prince_cfg.audio : 0],
             prince_cfg.tv_pal ? "pal" : "ntsc", prince_crt_names[prince_cfg.crt < PRINCE_CRT_COUNT ? prince_cfg.crt : 0],
             prince_cfg.crt_strength, prince_cfg.welcome, prince_cfg.stretch, prince_cfg.show_fps, prince_cfg.fx_volume,
             prince_cfg.music_volume, prince_cfg.dead_zone);
    for (unsigned k = 0; k < NUMBERS; k++) f_printf(&f, "%s=%d\n", numbers[k].name, *numbers[k].var);
    f_puts("fixes_off=", &f);
    for (int k = 0; k < PRINCE_FIX_COUNT; k++)
        if (!prince_cfg.fix[k]) f_printf(&f, "%d ", k);
    f_puts("\nkeys=", &f);
    for (int k = 0; k < PRINCE_KEYS; k++) f_printf(&f, "%d ", prince_cfg.key[k]);
    f_puts("\n", &f);
    return f_close(&f) == FR_OK;
}

bool prince_cfg_save(void) { return write(); }

// The clocks the picture can take: 640x480 wants a multiple of 126 MHz,
// PIO HDMI one of 252: 504 only
int prince_cfg_fit_cpu(int mhz) {
    if (PRINCE_CPU_FIXED) return FRANK_CPU_MHZ;
    return mhz == 378 ? 378 : PRINCE_CPU_DEFAULT;
}

// the memories' tops: the board file's (its tuned speeds), 133 / 66 without
int prince_cfg_psram_top(void) {
#ifdef FRANK_BOARD_PSRAM_MHZ
    return FRANK_BOARD_PSRAM_MHZ;
#else
    return 133;
#endif
}
int prince_cfg_flash_top(void) {
#ifdef FRANK_BOARD_FLASH_MHZ
    return FRANK_BOARD_FLASH_MHZ;
#else
    return 66;
#endif
}

void prince_cfg_default_clocks(void) {
    prince_cfg.cpu_mhz = PRINCE_CPU_FIXED ? FRANK_CPU_MHZ : PRINCE_CPU_DEFAULT;
    prince_cfg.psram_mhz = PRINCE_MEM_DEFAULT;
    prince_cfg.flash_mhz = PRINCE_MEM_DEFAULT;
}

static void safe_clocks(void) {
    prince_cfg.cpu_mhz = FRANK_CPU_MHZ;
    prince_cfg.psram_mhz = prince_cfg.flash_mhz = PRINCE_MEM_SAFE;
}

static bool is_safe(void) {
    return prince_cfg.cpu_mhz == FRANK_CPU_MHZ && prince_cfg.psram_mhz == PRINCE_MEM_SAFE && prince_cfg.flash_mhz == PRINCE_MEM_SAFE;
}

// frank-sdk sets voltage, flash timing and the clock in a safe order; the
// board file's flash read delay at its own clock and flash speed, the rule's
// at any other
static void set_clocks(int cpu, int psram, int flash) {
    const unsigned v = cpu >= 444 ? VREG_VOLTAGE_1_65 : VREG_VOLTAGE_1_50;
    int rx = -1;
#if defined(FRANK_BOARD_FLASH_RXDELAY) && defined(FRANK_BOARD_FLASH_MHZ)
    if (cpu == FRANK_BOARD_CPU_MHZ && flash >= FRANK_BOARD_FLASH_MHZ) rx = FRANK_BOARD_FLASH_RXDELAY;
#endif
    xip_cache_clean_all();   // nothing written back to the PSRAM at the new timing but new data
    if (!frank_clocks_apply((unsigned)cpu, v, (unsigned)flash, rx)) printf("clocks: %d MHz cannot be made\n", cpu);
    frank_psram_retime((unsigned)psram);
    frank_console_reclock();
}

// a pattern and its inverse over a block of the PSRAM, past the cache
#define TEST_BYTES (256u * 1024u)
static bool psram_test(void) {
    uint32_t *buf = frank_psram_malloc(TEST_BYTES);
    if (!buf) return true;   // nothing to test with
    volatile uint32_t *u = (volatile uint32_t *)((uintptr_t)buf - FRANK_PSRAM_BASE + FRANK_PSRAM_NOCACHE);
    bool ok = true;
    for (uint32_t inv = 0; inv < 2 && ok; inv++) {
        for (unsigned i = 0; i < TEST_BYTES / 4; i++) u[i] = (i * 0x9E3779B9u + 0x5A5A0F0Fu) ^ -inv;
        for (unsigned i = 0; i < TEST_BYTES / 4 && ok; i++) ok = u[i] == ((i * 0x9E3779B9u + 0x5A5A0F0Fu) ^ -inv);
    }
    xip_cache_invalidate_range((uintptr_t)buf - XIP_BASE, TEST_BYTES);
    free(buf);
    return ok;
}

// watchdog scratch 3 (frank-sdk keeps 0, 5 and 6): a start on trial
#define SCRATCH 3
#define TRYING 0x50500001u   // "PP"

const char *const prince_audio_names[PRINCE_AUDIO_COUNT] = {"auto", "hdmi", "speaker", "headphones", "hat"};
const char *const prince_crt_names[PRINCE_CRT_COUNT] = {"off", "scanlines", "grille"};

// "~C audio auto|hdmi|speaker|headphones|hat~": the sound output from the
// next start, saved (the bench)
static void cmd_audio(const char *args) {
    int k = 0;
    while (k < PRINCE_AUDIO_COUNT && strcmp(args, prince_audio_names[k])) k++;
    if (!strcmp(args, "analog")) k = PRINCE_AUDIO_ANALOG;
    if (k == PRINCE_AUDIO_COUNT) {
        printf("audio: %s (audio auto|hdmi|speaker|headphones|hat)\n", prince_audio_names[prince_cfg.audio]);
        return;
    }
    prince_cfg.audio = k;
    printf("audio: %s from the next start, %s\n", prince_audio_names[k], write() ? "saved" : "NOT saved");
}

// the bench, without a keyboard or a board that hangs: "~C dvi~" is DEL at
// power-on (frank-sdk's forced DVI); "~C hang~" restarts as a start that
// hung at the chosen clocks would
static void cmd_dvi(const char *a) {
    (void)a;
    frank_video_force_dvi();
}
static void cmd_hang(const char *a) {
    (void)a;
    printf("hang: restarting with the trial mark set\n");
    watchdog_hw->scratch[SCRATCH] = TRYING;
    frank_reboot_clean(false);
}

#if PRINCE_BENCH
static void cmd_rm(const char *a) { printf("RM %s: %d\n", a, (int)f_unlink(a)); }
/* core 0's stack: how far down it has been written since boot, roughly: the
 * lowest word that is not zero */
static void cmd_stack(const char *a) {
    (void)a;
    extern uint32_t __StackBottom, __StackTop;
    const uint32_t *p = &__StackBottom;
    while (p < &__StackTop && !*p) p++;
    printf("core 0 stack: %u of %u bytes\n", (unsigned)((&__StackTop - p) * 4), (unsigned)((&__StackTop - &__StackBottom) * 4));
}
#endif

bool prince_cfg_boot(void) {
#if PRINCE_BENCH
    frank_console_add("rm", cmd_rm, "PATH: a file or an empty folder of the card (the bench)");
    frank_console_add("stack", cmd_stack, "core 0's stack use (the bench)");
#endif
    const uint32_t mark = watchdog_hw->scratch[SCRATCH];
    watchdog_hw->scratch[SCRATCH] = 0;
    load();
    frank_console_add("audio", cmd_audio, "auto|hdmi|speaker|headphones|hat: the sound output from the next start (saved)");
    frank_console_add("dvi", cmd_dvi, "as DEL held at power-on: DVI, the sound and clocks to their defaults (saved)");
    frank_console_add("hang", cmd_hang, "restart as a start that hung at the chosen clocks (the bench)");
    prince_cfg.cpu_mhz = prince_cfg_fit_cpu(prince_cfg.cpu_mhz);
    if (prince_cfg.psram_mhz > prince_cfg_psram_top()) prince_cfg.psram_mhz = prince_cfg_psram_top();
    if (prince_cfg.flash_mhz > prince_cfg_flash_top()) prince_cfg.flash_mhz = prince_cfg_flash_top();
    if (is_safe()) return false;
    if (mark == TRYING) {
        printf("clocks: the last start at %d / %d / %d MHz did not finish: back to %d / %d / %d\n", prince_cfg.cpu_mhz,
               prince_cfg.psram_mhz, prince_cfg.flash_mhz, FRANK_CPU_MHZ, PRINCE_MEM_SAFE, PRINCE_MEM_SAFE);
        safe_clocks();
        prince_clocks_reverted = true;
        write();
        return false;
    }
    watchdog_hw->scratch[SCRATCH] = TRYING;   // a hang from here: the safe clocks next time
    frank_watchdog_start(8000);
    guard_armed = true;
    set_clocks(prince_cfg.cpu_mhz, prince_cfg.psram_mhz, prince_cfg.flash_mhz);
    if (!psram_test()) {
        printf("clocks: the PSRAM failed its test at %d MHz: back to %d / %d / %d\n", prince_cfg.psram_mhz,
               FRANK_CPU_MHZ, PRINCE_MEM_SAFE, PRINCE_MEM_SAFE);
        set_clocks(FRANK_CPU_MHZ, PRINCE_MEM_SAFE, PRINCE_MEM_SAFE);
        safe_clocks();
        prince_clocks_reverted = true;
        write();
    }
    printf("clocks: %lu / %d / %d MHz (CPU / PSRAM / flash at most)\n", (unsigned long)(clock_get_hz(clk_sys) / 1000000),
           prince_cfg.psram_mhz, prince_cfg.flash_mhz);
    return true;   // the SD card's SPI clock moved: mount it again
}

// DEL held at power-on (frank-sdk forced DVI): the sound on the board's
// output and the clocks 504 / 126 / 126 from the next start, saved, so the
// next boots start in DVI too
void prince_cfg_dvi_check(void) {
    static bool done;
    if (done || !frank_video_dvi_forced()) return;
    done = true;
    prince_cfg.audio = PRINCE_AUDIO_ANALOG;
    prince_cfg_default_clocks();
    printf("DEL at power-on: DVI, the sound on the board's output, the clocks %d / %d / %d MHz: %s\n", prince_cfg.cpu_mhz,
           prince_cfg.psram_mhz, prince_cfg.flash_mhz, write() ? "saved" : "NOT saved");
}

void prince_cfg_boot_ok(void) {
    frank_boot_ok();  // frank-sdk's boot guard: this boot counts as good
    if (!guard_armed) return;
    guard_armed = false;
    watchdog_hw->scratch[SCRATCH] = 0;   // the clocks work
    frank_watchdog_start(16000);  // the platform's period again
}

void prince_cfg_apply_picture(void) {
    int x = prince_cfg.shift_x, y = prince_cfg.shift_y;
    x = x < -32 ? -32 : x > 32 ? 32 : x;
    y = y < -32 ? -32 : y > 32 ? 32 : y;
    video_set_geometry(prince_cfg.stretch, x, y);
    video_show_fps = prince_cfg.show_fps;
}
