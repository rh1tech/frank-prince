/*
 * frank-prince — the start: the card and its settings, the clocks, the
 * picture, the menus; then the game chosen there, until it is quit (which
 * restarts the board: the engine never runs twice).
 *
 * The clocks at power-on, the flash's Quad Enable, the PSRAM and the heap
 * are frank-sdk's (its constructor, before main).
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdio.h>
#include <string.h>

#include "ff.h"
#include "frank/input.h"
#include "frank/platform.h"
#include "frank/storage.h"
#include "frank/video.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "prince_cfg.h"
#include "prince_glue.h"
#include "prince_ui.h"
#include "prince_video.h"

/* over the restart that follows an error: the menus show it */
static char error_text[256] __attribute__((section(".uninitialized_data.prince_error")));
static uint32_t error_mark __attribute__((section(".uninitialized_data.prince_error")));
#define ERROR_MARK 0x50455252u

void prince_quit(const char *error) {
    if (error) {
        printf("quit: %s\n", error);
        snprintf(error_text, sizeof error_text, "%s", error);
        error_mark = ERROR_MARK;
    }
    stdio_flush();
    frank_reboot_clean(false);
}

int main(void) {
    frank_init("frank-prince", FRANK_VERSION);

    /* the card first: the settings may change the clocks, which has to
     * happen before the picture and the sound start */
    FRESULT fr = frank_sd_mount();
    if (fr == FR_OK && prince_cfg_boot()) {
        f_unmount("");
        fr = frank_sd_mount();
    }
    if (!frank_psram_size()) {
        printf("frank-prince: no PSRAM answered: the game needs it\n");
        for (;;) {
            frank_watchdog_feed();
            frank_console_poll(NULL, NULL);
            sleep_ms(10);
        }
    }

    video_set_tv_pal(prince_cfg.tv_pal);
    video_init();
    /* HDMI only when the sound goes to it: the menus are plain DVI too, or a
     * DVI monitor that refuses the data islands shows nothing before a game */
    frank_video_set_dvi(prince_cfg.audio != PRINCE_AUDIO_HDMI);
    printf("video: %s\n", frank_video_backend());
    prince_cfg_apply_picture();
    video_set_crt(prince_cfg.crt, prince_cfg.crt_strength);
    prince_ui_init();
    if (fr != FR_OK)
        prince_ui_error("NO SD CARD", "The SD card did not mount.", "Put in a FAT32 or exFAT card with the game's files.",
                      "Restart once the card is in");
    frank_input_init();

    if (error_mark == ERROR_MARK) {
        error_mark = 0;
        error_text[sizeof error_text - 1] = 0;
        char *second = strchr(error_text, '\n');
        if (second) {
            *second++ = 0;
            char *more = strchr(second, '\n');
            if (more) *more = 0;
        }
        prince_ui_error("THE GAME STOPPED", error_text, second, "Restart the board to go back to the list");
    }

    const prince_game_t *g = prince_ui_launcher(prince_clocks_reverted ? "Clocks reset: the last start failed" : NULL);
    printf("game: %s\n", g->label);
    prince_engine_run(g->mod);
}
