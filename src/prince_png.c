/*
 * frank-prince — images: their memory, and a PNG reader (see prince_pic.h).
 * The game list reads its pictures through it too, so nothing here is in the
 * game block.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdio.h>

#include "prince_pic.h"

#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))

void *pic_need(void *p) {
    if (!p) {
        printf("gfx: out of memory\n");
        abort();
    }
    return p;
}

int pic_distance(uint32_t a, uint32_t b) {
    const int r = (int)(a >> 16 & 255) - (int)(b >> 16 & 255), g = (int)(a >> 8 & 255) - (int)(b >> 8 & 255),
              l = (int)(a & 255) - (int)(b & 255);
    return 2 * r * r + 4 * g * g + l * l;
}

static inline uint32_t rgb_of(SDL_Color c) { return (uint32_t)c.r << 16 | (uint32_t)c.g << 8 | c.b; }

SDL_Surface *pic_image(int w, int h, int ncolors) {
    typedef struct { SDL_Surface s; SDL_PixelFormat f; SDL_Palette p; } image_t;
    const size_t n = (size_t)(w * h);
    image_t *m = pic_need(malloc(sizeof *m + (size_t)ncolors * 5 + n));
    memset(m, 0, sizeof *m + (size_t)ncolors * 5);
    m->s.w = m->s.pitch = w;
    m->s.h = h;
    m->s.clip_rect = (SDL_Rect){0, 0, w, h};
    m->s.format = &m->f;
    m->f.palette = &m->p;
    m->p.ncolors = ncolors;
    m->p.colors = (SDL_Color *)(m + 1);
    m->p.lut = (uint8_t *)(m->p.colors + ncolors);
    m->s.pixels = m->p.lut + ncolors;
    return &m->s;
}

void SDL_FreeSurface(SDL_Surface *s) {
    if (!s || s->view) return;
    if (!s->format) pic_free_screen(s);
    free(s);
}

/* ---- PNG: inflate, then the lines' filters ---- */

typedef struct {
    const uint8_t *in, *end;
    uint32_t bits;
    int n;
    uint8_t *out, *out_start, *out_end;
    bool bad;
} inf_t;

static uint32_t take(inf_t *z, int n) {
    while (z->n < n) {
        if (z->in >= z->end) return z->bad = true, 0;
        z->bits |= (uint32_t)*z->in++ << z->n;
        z->n += 8;
    }
    const uint32_t v = z->bits & ((1u << n) - 1);
    z->bits >>= n;
    z->n -= n;
    return v;
}

typedef struct { uint16_t count[16], sym[288]; } huff_t;

static void huff_make(huff_t *h, const uint8_t *len, int n) {
    uint16_t at[16];
    memset(h->count, 0, sizeof h->count);
    for (int i = 0; i < n; i++) h->count[len[i]]++;
    h->count[0] = 0;
    at[1] = 0;
    for (int i = 1; i < 15; i++) at[i + 1] = (uint16_t)(at[i] + h->count[i]);
    for (int i = 0; i < n; i++)
        if (len[i]) h->sym[at[len[i]]++] = (uint16_t)i;
}

static int huff_get(inf_t *z, const huff_t *h) {
    int code = 0, first = 0, index = 0;
    for (int len = 1; len < 16; len++) {
        code |= (int)take(z, 1);
        const int c = h->count[len];
        if (code - c < first) return h->sym[index + code - first];
        index += c;
        first = (first + c) << 1;
        code <<= 1;
        if (z->bad) break;
    }
    z->bad = true;
    return 0;
}

static void inflate_block(inf_t *z, const huff_t *lit, const huff_t *dist) {
    static const uint16_t lbase[] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    static const uint8_t lbits[] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    static const uint16_t dbase[] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
    static const uint8_t dbits[] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
    while (!z->bad) {
        int s = huff_get(z, lit);
        if (s == 256 || z->bad) return;
        if (s < 256) {
            if (z->out >= z->out_end) return;   /* more than the picture needs */
            *z->out++ = (uint8_t)s;
            continue;
        }
        s -= 257;
        if (s > 28) { z->bad = true; return; }
        int len = lbase[s] + (int)take(z, lbits[s]);
        const int ds = huff_get(z, dist);
        if (ds > 29) { z->bad = true; return; }
        const int back = dbase[ds] + (int)take(z, dbits[ds]);
        if (back > z->out - z->out_start) { z->bad = true; return; }
        for (; len && z->out < z->out_end; len--, z->out++) *z->out = z->out[-back];
        if (len) return;
    }
}

static bool inflate(const uint8_t *in, size_t n, uint8_t *out, size_t want) {
    static huff_t lit, dist;
    inf_t z = {.in = in + 2, .end = in + n, .out = out, .out_start = out, .out_end = out + want};
    if (n < 6) return false;
    for (bool last = false; !last && !z.bad && z.out < z.out_end;) {
        last = take(&z, 1);
        const uint32_t type = take(&z, 2);
        uint8_t len[320];
        if (type == 0) {
            z.bits = 0, z.n = 0;
            if (z.end - z.in < 4) return false;
            size_t k = z.in[0] | (size_t)z.in[1] << 8;
            z.in += 4;
            if (k > (size_t)(z.end - z.in)) return false;
            const size_t m = MIN(k, (size_t)(z.out_end - z.out));
            memcpy(z.out, z.in, m);
            z.in += k, z.out += m;
            continue;
        }
        if (type == 3) return false;
        if (type == 1) {
            int i = 0;
            for (; i < 144; i++) len[i] = 8;
            for (; i < 256; i++) len[i] = 9;
            for (; i < 280; i++) len[i] = 7;
            for (; i < 288; i++) len[i] = 8;
            huff_make(&lit, len, 288);
            for (i = 0; i < 30; i++) len[i] = 5;
            huff_make(&dist, len, 30);
        } else {
            static const uint8_t order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
            const int nl = (int)take(&z, 5) + 257, nd = (int)take(&z, 5) + 1, nc = (int)take(&z, 4) + 4;
            memset(len, 0, 19);
            for (int i = 0; i < nc; i++) len[order[i]] = (uint8_t)take(&z, 3);
            huff_make(&lit, len, 19);
            for (int i = 0; i < nl + nd && !z.bad;) {
                const int s = huff_get(&z, &lit);
                if (s < 16) { len[i++] = (uint8_t)s; continue; }
                const uint8_t v = s == 16 && i ? len[i - 1] : 0;
                int k = s == 16 ? 3 + (int)take(&z, 2) : s == 17 ? 3 + (int)take(&z, 3) : 11 + (int)take(&z, 7);
                while (k-- && i < nl + nd) len[i++] = v;
            }
            if (nl > 288) return false;
            huff_make(&dist, len + nl, nd);
            huff_make(&lit, len, nl);
        }
        inflate_block(&z, &lit, &dist);
    }
    return !z.bad && z.out == z.out_end;
}

static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

static bool unfilter(uint8_t *p, int h, int stride, int bpp) {
    for (int y = 0; y < h; y++) {
        const int f = *p++;
        const uint8_t *up = y ? p - stride - 1 : NULL;
        for (int i = 0; i < stride && f; i++) {
            const int a = i >= bpp ? p[i - bpp] : 0, b = up ? up[i] : 0, c = up && i >= bpp ? up[i - bpp] : 0;
            int v;
            switch (f) {
            case 1: v = a; break;
            case 2: v = b; break;
            case 3: v = (a + b) >> 1; break;
            case 4: {
                const int q = a + b - c, pa = abs(q - a), pb = abs(q - b), pc = abs(q - c);
                v = pa <= pb && pa <= pc ? a : pb <= pc ? b : c;
                break;
            }
            default: return false;
            }
            p[i] = (uint8_t)(p[i] + v);
        }
        p += stride;
    }
    return true;
}

/* true colour (3 or 4 bytes a pixel) to an image: a colour each while there
 * are at most 255, then the nearest of those */
static SDL_Surface *reduced(const uint8_t *raw, int w, int h, int stride, int bpp) {
    SDL_Surface *s = pic_image(w, h, 256);
    SDL_Color *c = s->format->palette->colors;
    uint8_t *d = s->pixels;
    int n = 1, last = 0;
    bool hole = false;
    for (int y = 0; y < h; y++) {
        const uint8_t *p = raw + y * (stride + 1) + 1;
        for (int x = 0; x < w; x++, p += bpp, d++) {
            if (bpp == 4 && p[3] < 128) {
                if (!hole) hole = true, c[0] = (SDL_Color){p[0], p[1], p[2], 0};
                *d = 0;
                continue;
            }
            int k = last;
            if (!k || c[k].r != p[0] || c[k].g != p[1] || c[k].b != p[2]) {
                for (k = 1; k < n; k++)
                    if (c[k].r == p[0] && c[k].g == p[1] && c[k].b == p[2]) break;
                if (k == n && n < 256) c[n++] = (SDL_Color){p[0], p[1], p[2], 255};
                else if (k == n) {
                    const uint32_t rgb = (uint32_t)p[0] << 16 | (uint32_t)p[1] << 8 | p[2];
                    int bd = 1 << 30;
                    for (int i = 1; i < 256; i++) {
                        const int dd = pic_distance(rgb, rgb_of(c[i]));
                        if (dd < bd) bd = dd, k = i;
                    }
                }
            }
            *d = (uint8_t)(last = k);
        }
    }
    return s;
}

SDL_Surface *pic_png(const void *data, size_t size) {
    static const uint8_t magic[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
    const uint8_t *p = data, *end = p + size;
    if (size < 33 || memcmp(p, magic, 8)) return NULL;
    const int w = (int)be32(p + 16), h = (int)be32(p + 20), depth = p[24], type = p[25];
    if (p[28] || w <= 0 || h <= 0 || w > 4096 || h > 4096 || depth > 8) return NULL;
    static const uint8_t channels[7] = {1, 0, 3, 1, 2, 0, 4};
    if (type > 6 || !channels[type]) return NULL;
    const uint8_t *plte = NULL, *trns = NULL;
    int nplte = 0, ntrns = 0;
    /* the compressed data in one piece: often it is */
    const uint8_t *z = NULL;
    uint8_t *joined = NULL;
    size_t nz = 0;
    for (p += 8; p + 12 <= end;) {
        const uint32_t n = be32(p);
        if (n > (size_t)(end - p) - 12) break;
        const uint8_t *body = p + 8;
        if (!memcmp(p + 4, "PLTE", 4)) plte = body, nplte = (int)n / 3;
        else if (!memcmp(p + 4, "tRNS", 4)) trns = body, ntrns = (int)n;
        else if (!memcmp(p + 4, "IDAT", 4)) {
            if (!z) z = body, nz = n;
            else {
                if (!joined) {
                    joined = pic_need(malloc(size));
                    memcpy(joined, z, nz);
                    z = joined;
                }
                memcpy(joined + nz, body, n);
                nz += n;
            }
        } else if (!memcmp(p + 4, "IEND", 4)) break;
        p = body + n + 4;
    }
    const int bits = channels[type] * depth, stride = (w * bits + 7) / 8, bpp = MAX(bits / 8, 1);
    uint8_t *raw = pic_need(malloc((size_t)(stride + 1) * (size_t)h));
    SDL_Surface *s = NULL;
    if (z && inflate(z, nz, raw, (size_t)(stride + 1) * (size_t)h) && unfilter(raw, h, stride, bpp)) {
        bool plain = type == 0 || (type == 3 && plte);
        for (int i = 1; i < ntrns && type == 3; i++) plain = plain && trns[i] >= 128;   /* only 0 see-through */
        if (plain) {
            const int n = type == 3 ? MIN(nplte, 256) : 1 << depth;
            s = pic_image(w, h, MAX(n, 1 << depth));
            SDL_Color *c = s->format->palette->colors;
            for (int i = 0; i < n; i++) {
                const uint8_t g = (uint8_t)(i * 255 / (n > 1 ? n - 1 : 1));
                c[i] = type == 3 ? (SDL_Color){plte[i * 3], plte[i * 3 + 1], plte[i * 3 + 2], 255} : (SDL_Color){g, g, g, 255};
            }
            uint8_t *d = s->pixels;
            const int mask = (1 << depth) - 1;
            for (int y = 0; y < h; y++) {
                const uint8_t *q = raw + y * (stride + 1) + 1;
                if (depth == 8) memcpy(d, q, (size_t)w), d += w;
                else
                    for (int x = 0, sh = 8 - depth; x < w; x++) {
                        *d++ = (uint8_t)(*q >> sh & mask);
                        if ((sh -= depth) < 0) sh = 8 - depth, q++;
                    }
            }
        } else if (type == 3 && plte) {   /* see-through colours of its own: as true colour */
            uint8_t *rgba = pic_need(malloc((size_t)(w * 4 + 1) * (size_t)h));
            for (int y = 0; y < h; y++)
                for (int x = 0; x < w; x++) {
                    const int bit = x * depth, v = raw[y * (stride + 1) + 1 + bit / 8] >> (8 - depth - bit % 8) & ((1 << depth) - 1);
                    uint8_t *o = rgba + y * (w * 4 + 1) + 1 + x * 4;
                    if (v < nplte) memcpy(o, plte + v * 3, 3);
                    else memset(o, 0, 3);
                    o[3] = v < ntrns ? trns[v] : 255;
                }
            s = reduced(rgba, w, h, w * 4, 4);
            free(rgba);
        } else if (bpp >= 3) {
            s = reduced(raw, w, h, stride, bpp);
        }
    }
    free(raw);
    free(joined);
    return s;
}
