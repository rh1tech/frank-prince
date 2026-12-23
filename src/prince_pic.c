/*
 * frank-prince — the engine's pictures (see prince_pic.h). Its state is in
 * the game block (prince_mem.h), like the engine's.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "prince_pic.h"

#include <stdio.h>


#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))

/* ---- the colours ---- */

uint32_t pic_rgb[256];
bool pic_rgb_dirty = true;
int pic_fade;

#define HASH 512
static uint16_t hash_tab[HASH];     /* an index + 1, 0: free; open addressing */
static uint8_t taken[256];
static int n_taken;
static int next_free = 1;
uint32_t pic_generation = 1;        /* moves when indices are taken back */
static bool full;                   /* nothing to take back until the next picture */
static SDL_Surface *screens;

static inline unsigned hash_of(uint32_t rgb) { return (rgb * 0x9E3779B1u) >> 23; }

static void hash_put(int i) {
    unsigned h = hash_of(pic_rgb[i]);
    while (hash_tab[h]) h = (h + 1) & (HASH - 1);
    hash_tab[h] = (uint16_t)(i + 1);
}

/* the indices no screen has a pixel of */
static void collect(void) {
    static uint8_t used[256];
    memset(used, 0, sizeof used);
    used[0] = 1;
    for (const SDL_Surface *s = screens; s; s = s->next) {
        const uint8_t *p = s->pixels;
        for (int n = s->w * s->h; n > 0; n--) used[*p++] = 1;
    }
    memset(hash_tab, 0, sizeof hash_tab);
    n_taken = 0;
    for (int i = 0; i < 256; i++) {
        taken[i] = taken[i] && used[i];
        if (taken[i]) n_taken++, hash_put(i);
    }
    next_free = 1;
    pic_generation++;
}

static int nearest(uint32_t rgb, int *dist) {
    int best = 0, bd = pic_distance(rgb, 0);
    for (int i = 1; i < 256; i++) {
        if (!taken[i]) continue;
        const int d = pic_distance(rgb, pic_rgb[i]);
        if (d < bd) bd = d, best = i;
    }
    *dist = bd;
    return best;
}

static int find(uint32_t rgb) {
    for (unsigned h = hash_of(rgb); hash_tab[h]; h = (h + 1) & (HASH - 1))
        if (pic_rgb[hash_tab[h] - 1] == rgb) return hash_tab[h] - 1;
    return -1;
}

static uint8_t make(uint32_t rgb) {
    if (n_taken >= 255 && !full) collect();
    if (n_taken >= 255) {
        full = true;
        int d;
        return (uint8_t)nearest(rgb, &d);
    }
    while (taken[next_free]) next_free = next_free == 255 ? 1 : next_free + 1;
    const int i = next_free;
    taken[i] = 1, n_taken++;
    pic_rgb[i] = rgb;
    pic_rgb_dirty = true;
    hash_put(i);
    return (uint8_t)i;
}

void pic_frame(void) { full = false; }

uint8_t pic_color(uint32_t rgb) {
    if (!rgb) return 0;
    const int i = find(rgb);
    return i >= 0 ? (uint8_t)i : make(rgb);
}

uint8_t pic_color_near(uint32_t rgb) {
    if (!rgb) return 0;
    int i = find(rgb), d;
    if (i >= 0) return (uint8_t)i;
    i = nearest(rgb, &d);
    return d <= 200 ? (uint8_t)i : make(rgb);
}

static inline uint32_t rgb_of(SDL_Color c) { return (uint32_t)c.r << 16 | (uint32_t)c.g << 8 | c.b; }

/* an image's table, made again after its colours changed or indices moved */
static const uint8_t *lut_of(SDL_Palette *p) {
    for (int tries = 0; p->made != pic_generation && tries < 3; tries++) {
        p->made = pic_generation;
        for (int i = 0; i < p->ncolors; i++) p->lut[i] = pic_color(rgb_of(p->colors[i]));
    }
    return p->lut;
}

/* ---- surfaces ---- */

enum { HOME_HEAP, HOME_BIG, HOME_POOL };

/* the engine's two screens; see CMakeLists.txt: part of the game block */
#define BIG_BYTES (320 * 200)
static uint8_t big[2][BIG_BYTES] __attribute__((aligned(4)));
static bool big_used[2];

/* what lies under the figures: taken in turn, given back all at once */
#define POOL_BYTES (64 * 1024)
static uint8_t pool[POOL_BYTES] __attribute__((aligned(4)));
static size_t pool_at;
static int pool_users;

SDL_Surface *pic_screen(int w, int h) {
    SDL_Surface *s = pic_need(calloc(1, sizeof *s));
    const size_t n = (size_t)(w * h);
    s->w = s->pitch = w;
    s->h = h;
    s->clip_rect = (SDL_Rect){0, 0, w, h};
    if (n > BIG_BYTES / 2 && n <= BIG_BYTES && !(big_used[0] && big_used[1])) {
        const int k = big_used[0];
        big_used[k] = true;
        s->pixels = big[k];
        s->home = HOME_BIG;
    } else if (pool_at + n <= POOL_BYTES) {
        s->pixels = pool + pool_at;
        pool_at += (n + 3) & ~(size_t)3;
        pool_users++;
        s->home = HOME_POOL;
    } else {
        s->pixels = pic_need(malloc(n));
        s->home = HOME_HEAP;
    }
    memset(s->pixels, 0, n);
    s->next = screens;
    screens = s;
    return s;
}



SDL_Surface *pic_mirrored(SDL_Surface *s) {
    static SDL_Surface v;
    v = *s;
    v.flip = !s->flip;
    v.view = 1;
    return &v;
}

void pic_free_screen(SDL_Surface *s) {
    for (SDL_Surface **p = &screens; *p; p = &(*p)->next)
        if (*p == s) {
            *p = s->next;
            break;
        }
    if (s->home == HOME_BIG) big_used[s->pixels == big[1]] = false;
    else if (s->home == HOME_HEAP) free(s->pixels);
    else if (--pool_users == 0) pool_at = 0;
}

int SDL_SetPaletteColors(SDL_Palette *p, const SDL_Color *c, int first, int n) {
    if (!p || first + n > p->ncolors) return -1;
    memcpy(p->colors + first, c, (size_t)n * sizeof *c);
    p->made = 0;
    return 0;
}

int SDL_SetClipRect(SDL_Surface *s, const SDL_Rect *r) {
    const SDL_Rect all = {0, 0, s->w, s->h};
    if (!r) return s->clip_rect = all, 1;
    const int x0 = MAX(r->x, 0), y0 = MAX(r->y, 0), x1 = MIN(r->x + r->w, s->w), y1 = MIN(r->y + r->h, s->h);
    s->clip_rect = (SDL_Rect){x0, y0, MAX(x1 - x0, 0), MAX(y1 - y0, 0)};
    return x1 > x0 && y1 > y0;
}

/* ---- drawing ---- */

/* r inside dst's clip; false: nothing left */
static bool clip(const SDL_Surface *dst, SDL_Rect *r) {
    const SDL_Rect *c = &dst->clip_rect;
    const int x0 = MAX(r->x, c->x), y0 = MAX(r->y, c->y), x1 = MIN(r->x + r->w, c->x + c->w),
              y1 = MIN(r->y + r->h, c->y + c->h);
    *r = (SDL_Rect){x0, y0, x1 - x0, y1 - y0};
    return x1 > x0 && y1 > y0;
}

void pic_fill_rect(SDL_Surface *dst, const SDL_Rect *rect, uint8_t c) {
    SDL_Rect r = rect ? *rect : (SDL_Rect){0, 0, dst->w, dst->h};
    if (!clip(dst, &r)) return;
    uint8_t *d = (uint8_t *)dst->pixels + r.y * dst->pitch + r.x;
    for (int y = 0; y < r.h; y++, d += dst->pitch) memset(d, c, (size_t)r.w);
}

void pic_dim_rect(SDL_Surface *dst, const SDL_Rect *rect) {
    SDL_Rect r = *rect;
    if (!clip(dst, &r)) return;
    for (int y = 0; y < r.h; y++) {
        uint8_t *d = (uint8_t *)dst->pixels + (r.y + y) * dst->pitch + r.x;
        for (int x = 0; x < r.w; x++) {
            const uint32_t c = pic_rgb[d[x]];
            d[x] = pic_color(((c >> 16 & 255) * 127 / 255) << 16 | ((c >> 8 & 255) * 127 / 255) << 8 |
                             ((c & 255) * 127 / 255));
        }
    }
}

#define FLAME 0xFC8400u   /* the orange in it */

void pic_blit(SDL_Surface *src, const SDL_Rect *sr, SDL_Surface *dst, int x, int y, int mode, uint32_t arg) {
    SDL_Rect s = sr ? *sr : (SDL_Rect){0, 0, src->w, src->h};
    if (s.x < 0) s.w += s.x, x -= s.x, s.x = 0;
    if (s.y < 0) s.h += s.y, y -= s.y, s.y = 0;
    s.w = MIN(s.w, src->w - s.x);
    s.h = MIN(s.h, src->h - s.y);
    SDL_Rect r = {x, y, s.w, s.h};
    if (!clip(dst, &r)) return;
    int sx = s.x + r.x - x;
    const int sy = s.y + r.y - y, w = r.w, step = src->flip ? -1 : 1;
    if (src->flip) sx = src->w - 1 - sx;
    const uint8_t *p = (const uint8_t *)src->pixels + sy * src->pitch + sx;
    uint8_t *d = (uint8_t *)dst->pixels + r.y * dst->pitch + r.x;
    SDL_Palette *pal = src->format ? src->format->palette : NULL;
    uint8_t other[256];
    const uint8_t *lut = NULL;
    if (pal && mode != PIC_MONO && mode != PIC_XOR) {
        lut = lut_of(pal);
        if (mode == PIC_TORCH) {
            memcpy(other, lut, (size_t)pal->ncolors);
            for (int i = 0; i < pal->ncolors; i++)
                if (rgb_of(pal->colors[i]) == FLAME) other[i] = pic_color(arg);
            lut = other;
        }
    }
    for (int row = 0; row < r.h; row++, p += src->pitch, d += dst->pitch) {
        const uint8_t *q = p;
        switch (mode) {
        case PIC_KEYED:
            if (lut) {
                for (int i = 0; i < w; i++, q += step)
                    if (*q) d[i] = lut[*q];
            } else {
                for (int i = 0; i < w; i++, q += step)
                    if (*q) d[i] = *q;
            }
            break;
        case PIC_MONO:
            for (int i = 0; i < w; i++, q += step)
                if (*q) d[i] = (uint8_t)arg;
            break;
        case PIC_XOR:
            for (int i = 0; i < w; i++, q += step) {
                const uint32_t c = pal ? rgb_of(pal->colors[*q]) : pic_rgb[*q];
                if (c) d[i] = pic_color(pic_rgb[d[i]] ^ c);
            }
            break;
        default:
            if (lut) {
                for (int i = 0; i < w; i++, q += step) d[i] = lut[*q];
            } else if (step > 0) {
                memcpy(d, q, (size_t)w);
            } else {
                for (int i = 0; i < w; i++, q += step) d[i] = *q;
            }
        }
    }
}
