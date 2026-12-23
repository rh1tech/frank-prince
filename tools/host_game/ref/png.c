/* frank-prince — the port's PNG reader for ref.c, in plain C types
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later */
#include "prince_pic.h"
void pic_free_screen(SDL_Surface *s) { (void)s; }
uint8_t *host_png(const void *data, size_t n, int *w, int *h, int *colors, uint8_t rgb[768]);
uint8_t *host_png(const void *data, size_t n, int *w, int *h, int *colors, uint8_t rgb[768]) {
	SDL_Surface *s = pic_png(data, n);
	if (!s) return NULL;
	const SDL_Palette *p = s->format->palette;
	*w = s->w, *h = s->h, *colors = p->ncolors;
	for (int i = 0; i < p->ncolors; i++) rgb[i * 3] = p->colors[i].r, rgb[i * 3 + 1] = p->colors[i].g, rgb[i * 3 + 2] = p->colors[i].b;
	uint8_t *px = malloc((size_t)(s->w * s->h));
	memcpy(px, s->pixels, (size_t)(s->w * s->h));
	free(s);
	return px;
}
