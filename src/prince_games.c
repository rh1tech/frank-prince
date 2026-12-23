/*
 * frank-prince — what can be started (see prince_games.h)
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "prince_games.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "ff.h"
#include "frank/platform.h"
#include "prince_pic.h"
#include "ui/ui_hal.h"

#define ROOT "/prince"

static prince_game_t games[PRINCE_GAMES_MAX] UI_PSRAM_BSS;

static bool is_there(const char *path) {
    FILINFO fi;
    return f_stat(path, &fi) == FR_OK;
}

/* the size of a folder's files, two deep (a mod is a few hundred) */
static uint32_t size_of(const char *dir, int deep) {
    FFDIR d;
    FILINFO fi;
    uint32_t n = 0;
    if (f_opendir(&d, dir) != FR_OK) return 0;
    while (f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {
        frank_watchdog_feed();
        if (!(fi.fattrib & AM_DIR)) n += (uint32_t)fi.fsize;
        else if (deep) {
            char p[160];
            snprintf(p, sizeof p, "%s/%s", dir, fi.fname);
            n += size_of(p, deep - 1);
        }
    }
    f_closedir(&d);
    return n;
}

static int by_name(const void *a, const void *b) {
    return strcasecmp(((const prince_game_t *)a)->label, ((const prince_game_t *)b)->label);
}

int prince_games_scan(const prince_game_t **out, int max) {
    int n = 0;
    if (max > PRINCE_GAMES_MAX) max = PRINCE_GAMES_MAX;
    memset(games, 0, sizeof games);
    /* a folder of pictures or the DOS file: the engine takes either */
    if ((is_there(ROOT "/KID") || is_there(ROOT "/KID.DAT")) && (is_there(ROOT "/LEVELS") || is_there(ROOT "/LEVELS.DAT"))) {
        prince_game_t *g = &games[n++];
        g->label = "Prince of Persia";
        g->year = "1990";
        g->studio = "Broderbund";
        g->desc = "The vizier Jaffar gives the princess an hour: marry him or die. Sixty minutes, then, from the "
                  "dungeon to the top of the palace, past loose floors, spikes and swordsmen.";
    }
    const int first = n;
    FFDIR d;
    FILINFO fi;
    if (n && f_opendir(&d, ROOT "/mods") == FR_OK) {   /* they need the original's files */
        while (n < max && f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {
            if (!(fi.fattrib & AM_DIR) || fi.fname[0] == '.' || strlen(fi.fname) >= sizeof games[n].mod) continue;
            prince_game_t *g = &games[n++];
            strcpy(g->mod, fi.fname);
            g->label = g->mod;
            g->desc = "A level set for Prince of Persia, from this folder of /prince/mods.";
        }
        f_closedir(&d);
    }
    qsort(games + first, (size_t)(n - first), sizeof games[0], by_name);
    for (int i = 0; i < n; i++) out[i] = &games[i];
    return n;
}

const char *prince_game_id(const prince_game_t *g) { return g->mod[0] ? g->mod : "prince"; }

/* counted when it is first shown: the original is a thousand files */
uint32_t prince_game_size(const prince_game_t *g) {
    prince_game_t *w = &games[g - games];
    if (!w->size && w->mod[0]) {
        char p[80];
        snprintf(p, sizeof p, ROOT "/mods/%s", w->mod);
        w->size = size_of(p, 1);
    }
    return w->size;
}

/* ---- the colours ---- */

void prince_reduce(const uint8_t *px, int npx, const uint8_t (*pal)[3], int maxc, uint8_t map[256],
                uint32_t *out, int *n) {
    static uint32_t count[256] UI_PSRAM_BSS;
    static uint8_t idx[256] UI_PSRAM_BSS;
    memset(count, 0, sizeof count);
    for (int i = 0; i < npx; i++) count[px[i]]++;
    int used = 0;
    for (int i = 0; i < 256; i++)
        if (count[i]) idx[used++] = (uint8_t)i;
    /* boxes are runs of idx[]: split the one with the widest channel at its
     * weighted median until there are maxc */
    typedef struct { int start, end; } box_t;
    static box_t box[256] UI_PSRAM_BSS;
    int nb = used ? 1 : 0;
    box[0] = (box_t){0, used};
    while (nb < maxc) {
        int best = -1, best_range = 0, best_ch = 0;
        for (int b = 0; b < nb; b++) {
            if (box[b].end - box[b].start < 2) continue;
            for (int ch = 0; ch < 3; ch++) {
                int lo = 255, hi = 0;
                for (int k = box[b].start; k < box[b].end; k++) {
                    const int v = pal[idx[k]][ch];
                    if (v < lo) lo = v;
                    if (v > hi) hi = v;
                }
                const int r = (hi - lo) * (ch == 1 ? 3 : 2);   /* green counts most to the eye */
                if (r > best_range) best_range = r, best = b, best_ch = ch;
            }
        }
        if (best < 0) break;
        box_t *bx = &box[best];
        /* by the channel (insertion sort: a box has at most 256 entries) */
        for (int k = bx->start + 1; k < bx->end; k++) {
            const uint8_t e = idx[k];
            int j = k - 1;
            while (j >= bx->start && pal[idx[j]][best_ch] > pal[e][best_ch]) idx[j + 1] = idx[j], j--;
            idx[j + 1] = e;
        }
        uint64_t total = 0, acc = 0;
        for (int k = bx->start; k < bx->end; k++) total += count[idx[k]];
        int cut = bx->start + 1;
        for (int k = bx->start; k < bx->end - 1; k++) {
            acc += count[idx[k]];
            cut = k + 1;
            if (acc * 2 >= total) break;
        }
        box[nb++] = (box_t){cut, bx->end};
        bx->end = cut;
    }
    memset(map, 0, 256);
    for (int b = 0; b < nb; b++) {
        uint64_t s[3] = {0, 0, 0}, w = 0;
        for (int k = box[b].start; k < box[b].end; k++) {
            const uint32_t c = count[idx[k]];
            for (int ch = 0; ch < 3; ch++) s[ch] += (uint64_t)pal[idx[k]][ch] * c;
            w += c;
            map[idx[k]] = (uint8_t)b;
        }
        if (!w) w = 1;
        out[b] = (uint32_t)(s[0] / w) << 16 | (uint32_t)(s[1] / w) << 8 | (uint32_t)(s[2] / w);
    }
    *n = nb;
}

/* ---- the title screen: the palace, the name, the author ---- */

#define TITLE_W 320
#define TITLE_H 200
#define FILE_MAX (256 * 1024)

static SDL_Surface *png(const char *dir, int res) {
    static uint8_t *file;   /* PSRAM, kept */
    char p[96];
    FIL f;
    UINT n = 0;
    if (!file) file = ui_hal_alloc(FILE_MAX);
    snprintf(p, sizeof p, "%s/TITLE/res%d.png", dir, res);
    if (!file || f_open(&f, p, FA_READ) != FR_OK) return NULL;
    const bool ok = f_read(&f, file, FILE_MAX, &n) == FR_OK;
    f_close(&f);
    return ok ? pic_png(file, n) : NULL;
}

bool prince_game_title(const prince_game_t *g, art_t *art, int maxc) {
    static uint8_t pal[256][3] UI_PSRAM_BSS;
    static const struct { int res, x, y; } parts[] = {{51, 0, 0}, {54, 24, 107}, {55, 48, 184}};
    char own[80];
    snprintf(own, sizeof own, ROOT "/mods/%s", g->mod);
    memset(pal, 0, sizeof pal);
    memset(art->px, 0, TITLE_W * TITLE_H);
    int used = 0;
    for (int k = 0; k < 3; k++) {
        SDL_Surface *s = g->mod[0] ? png(own, parts[k].res) : NULL;
        if (!s) s = png(ROOT, parts[k].res);
        if (!s) {
            if (!k) return false;
            continue;
        }
        const SDL_Palette *p = s->format->palette;
        for (int i = 0; i < p->ncolors && used + i < 256; i++) {
            pal[used + i][0] = p->colors[i].r;
            pal[used + i][1] = p->colors[i].g;
            pal[used + i][2] = p->colors[i].b;
        }
        const uint8_t *q = s->pixels;
        for (int y = 0; y < s->h; y++)
            for (int x = 0; x < s->w; x++, q++) {
                const int dx = parts[k].x + x, dy = parts[k].y + y;
                if (dx < TITLE_W && dy < TITLE_H && (*q || !k) && used + *q < 256) art->px[dy * TITLE_W + dx] = (uint8_t)(used + *q);
            }
        used += p->ncolors;
        SDL_FreeSurface(s);
    }
    uint8_t map[256];
    prince_reduce(art->px, TITLE_W * TITLE_H, (const uint8_t (*)[3])pal, maxc, map, art->pal, &art->ncolors);
    for (int i = 0; i < TITLE_W * TITLE_H; i++) art->px[i] = map[art->px[i]];
    art->w = TITLE_W;
    art->h = TITLE_H;
    return true;
}
