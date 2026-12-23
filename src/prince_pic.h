/*
 * frank-prince — the engine's pictures in 8 bits a pixel.
 *
 * SDLPoP draws in 24-bit colour. Here every screen (what is shown, what is
 * drawn next, what lay under a figure) holds indices into one table of
 * colours made as they are needed: 0 is black, and see-through where the
 * engine draws a screen over another. An image has its own colours and a
 * table from its pixels to those indices, so a blit is a look-up. A fade is
 * the whole table darkened when it goes to the output (pic_fade).
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "SDL2/SDL.h"

/* the colours, 0xRRGGBB, and an index for one (made when new). When all 256
 * are taken those no screen shows any more go; if none do, the nearest */
extern uint32_t pic_rgb[256];
extern bool pic_rgb_dirty;
uint8_t pic_color(uint32_t rgb);
/* one within a few steps of it will do (the torches' light) */
uint8_t pic_color_near(uint32_t rgb);
extern uint32_t pic_generation;   /* moves when indices are given to other colours */
void pic_frame(void);             /* a picture went out: old indices may be looked for again */
/* taken off every channel at the output, 0..252 */
extern int pic_fade;

/* a screen: w x h indices, black. The big two have SRAM of their own, those
 * under the figures a pool in SRAM */
SDL_Surface *pic_screen(int w, int h);
/* an image: w x h, ncolors (up to 256) colours, both still to be filled */
SDL_Surface *pic_image(int w, int h, int ncolors);
/* the same pixels, drawn mirrored; for one drawing (nothing to free) */
SDL_Surface *pic_mirrored(SDL_Surface *s);

enum { PIC_OPAQUE, PIC_KEYED, PIC_MONO, PIC_XOR, PIC_TORCH };
/* src (all of it, or sr) at x, y of dst, inside dst's clip. MONO: every
 * pixel but 0 in arg (an index); TORCH: opaque, the flame's orange in arg
 * (0xRRGGBB) */
void pic_blit(SDL_Surface *src, const SDL_Rect *sr, SDL_Surface *dst, int x, int y, int mode, uint32_t arg);
void pic_fill_rect(SDL_Surface *dst, const SDL_Rect *r, uint8_t c);
/* half as bright */
void pic_dim_rect(SDL_Surface *dst, const SDL_Rect *r);

/* A PNG (not interlaced) as an image; NULL: not one. One without a palette
 * gets one: its own colours, at most 255, 0 what is see-through */
SDL_Surface *pic_png(const void *data, size_t size);

void pic_free_screen(SDL_Surface *s);   /* SDL_FreeSurface()'s */
void *pic_need(void *p);   /* p, or the end */
int pic_distance(uint32_t a, uint32_t b);
