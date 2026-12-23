#pragma once
#include <SDL2/SDL.h>
SDL_Surface *IMG_Load(const char *path);
SDL_Surface *IMG_Load_RW(SDL_RWops *rw, int close);
#define IMG_GetError SDL_GetError
static inline int IMG_SavePNG(SDL_Surface *s, const char *f) { (void)s, (void)f; return -1; }
