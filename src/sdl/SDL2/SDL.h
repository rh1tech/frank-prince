/*
 * frank-prince — what SDLPoP takes from SDL2, on this firmware: the types
 * and calls the engine still makes, nothing else. Surfaces are 8 bits a
 * pixel (prince_pic.h); events never happen (prince_input.c reads the keys
 * and pads itself); time is prince_input.c's.
 *
 * Scancodes are USB HID usages, as SDL's are.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

typedef uint8_t Uint8;
typedef int8_t Sint8;
typedef uint16_t Uint16;
typedef int16_t Sint16;
typedef uint32_t Uint32;
typedef int32_t Sint32;
typedef uint64_t Uint64;
typedef int64_t Sint64;
typedef int SDL_bool;
#define SDL_FALSE 0
#define SDL_TRUE 1

#define SDL_LIL_ENDIAN 1234
#define SDL_BIG_ENDIAN 4321
#define SDL_BYTEORDER SDL_LIL_ENDIAN
#define SDL_SwapLE16(x) ((Uint16)(x))
#define SDL_SwapLE32(x) ((Uint32)(x))
#define SDL_SwapBE16(x) __builtin_bswap16(x)
#define SDL_SwapBE32(x) __builtin_bswap32(x)
#define SDL_VERSION_ATLEAST(a, b, c) 0
#define SDL_memset memset
#define SDL_free free
#define SDL_COMPILE_TIME_ASSERT(name, x) typedef int SDL_dummy_##name[(x) * 2 - 1]

typedef struct { Uint8 major, minor, patch; } SDL_version;
#define SDL_VERSION(v) ((v)->major = 2, (v)->minor = 0, (v)->patch = 0)
#define SDL_GetVersion SDL_VERSION

/* ---- pictures (prince_pic.c) ---- */

typedef struct { int x, y, w, h; } SDL_Rect;
typedef struct { Uint8 r, g, b, a; } SDL_Color;
#define SDL_ALPHA_OPAQUE 255
#define SDL_ALPHA_TRANSPARENT 0

typedef struct {
    int ncolors;
    Uint32 made;            /* lut's generation (prince_pic.c); 0: colours changed */
    SDL_Color *colors;
    Uint8 *lut;             /* a pixel's index on the screen */
} SDL_Palette;
typedef struct { SDL_Palette *palette; } SDL_PixelFormat;
typedef struct SDL_Surface {
    int w, h, pitch;
    void *pixels;
    SDL_Rect clip_rect;
    SDL_PixelFormat *format;   /* format->palette: an image's own colours; NULL on a screen */
    Uint8 flip, view, home;    /* drawn mirrored; borrows its pixels; where they are (prince_pic.c) */
    struct SDL_Surface *next;  /* the screens' list */
} SDL_Surface;

void SDL_FreeSurface(SDL_Surface *s);
int SDL_SetPaletteColors(SDL_Palette *p, const SDL_Color *c, int first, int n);
int SDL_SetClipRect(SDL_Surface *s, const SDL_Rect *r);
static inline int SDL_LockSurface(SDL_Surface *s) { (void)s; return 0; }
static inline void SDL_UnlockSurface(SDL_Surface *s) { (void)s; }
static inline int SDL_SetColorKey(SDL_Surface *s, int on, Uint32 key) { (void)s, (void)on, (void)key; return 0; }
static inline const char *SDL_GetError(void) { return ""; }

/* the engine names them; nothing is ever made of them */
typedef struct SDL_Renderer SDL_Renderer;
typedef struct SDL_Window SDL_Window;
typedef struct SDL_Texture SDL_Texture;
typedef struct SDL_GameController SDL_GameController;
typedef struct SDL_Joystick SDL_Joystick;
typedef struct SDL_Haptic SDL_Haptic;

/* ---- memory as a stream (replay.c's options) ---- */

typedef struct { Uint8 *base; size_t at, size; } SDL_RWops;
SDL_RWops *SDL_RWFromMem(void *mem, int size);
size_t SDL_RWwrite(SDL_RWops *rw, const void *p, size_t size, size_t n);
size_t SDL_RWread(SDL_RWops *rw, void *p, size_t size, size_t n);
Sint64 SDL_RWtell(SDL_RWops *rw);
int SDL_RWclose(SDL_RWops *rw);
#define SDL_MESSAGEBOX_ERROR 0
#define SDL_ShowSimpleMessageBox(f, t, m, w) printf("%s: %s\n", t, m)

/* ---- time and keys (prince_input.c), sound (prince_sound.c) ---- */

Uint64 SDL_GetPerformanceCounter(void);   /* microseconds */
Uint64 SDL_GetPerformanceFrequency(void);
Uint32 SDL_GetTicks(void);
void SDL_Delay(Uint32 ms);
typedef Uint32 (*SDL_TimerCallback)(Uint32 interval, void *param);
typedef int SDL_TimerID;
SDL_TimerID SDL_AddTimer(Uint32 ms, SDL_TimerCallback fn, void *param);   /* one at a time, once */
const Uint8 *SDL_GetKeyboardState(int *n);

typedef struct { int freq; Uint16 format; Uint8 channels, silence; } SDL_AudioSpec;
void SDL_LockAudio(void);
void SDL_UnlockAudio(void);
#define SDL_PauseAudio(x) ((void)(x))
static inline void SDL_Quit(void) {}
#define SDL_HapticRumblePlay(h, strength, ms) ((void)(h), (void)(ms))
#define SDL_SetTextInputRect(r) ((void)(r))
#define SDL_StartTextInput() ((void)0)
#define SDL_StopTextInput() ((void)0)

enum {
    SDL_CONTROLLER_AXIS_LEFTX, SDL_CONTROLLER_AXIS_LEFTY, SDL_CONTROLLER_AXIS_RIGHTX, SDL_CONTROLLER_AXIS_RIGHTY,
    SDL_CONTROLLER_AXIS_TRIGGERLEFT, SDL_CONTROLLER_AXIS_TRIGGERRIGHT
};

#define SDL_NUM_SCANCODES 512
enum {
    SDL_SCANCODE_A = 4, SDL_SCANCODE_B, SDL_SCANCODE_C, SDL_SCANCODE_D, SDL_SCANCODE_E, SDL_SCANCODE_F, SDL_SCANCODE_G,
    SDL_SCANCODE_H, SDL_SCANCODE_I, SDL_SCANCODE_J, SDL_SCANCODE_K, SDL_SCANCODE_L, SDL_SCANCODE_M, SDL_SCANCODE_N,
    SDL_SCANCODE_O, SDL_SCANCODE_P, SDL_SCANCODE_Q, SDL_SCANCODE_R, SDL_SCANCODE_S, SDL_SCANCODE_T, SDL_SCANCODE_U,
    SDL_SCANCODE_V, SDL_SCANCODE_W, SDL_SCANCODE_X, SDL_SCANCODE_Y, SDL_SCANCODE_Z,
    SDL_SCANCODE_1, SDL_SCANCODE_0 = 0x27,
    SDL_SCANCODE_RETURN = 0x28, SDL_SCANCODE_ESCAPE, SDL_SCANCODE_BACKSPACE, SDL_SCANCODE_TAB, SDL_SCANCODE_SPACE,
    SDL_SCANCODE_MINUS, SDL_SCANCODE_EQUALS, SDL_SCANCODE_LEFTBRACKET, SDL_SCANCODE_RIGHTBRACKET, SDL_SCANCODE_BACKSLASH,
    SDL_SCANCODE_GRAVE = 0x35, SDL_SCANCODE_CAPSLOCK = 0x39,
    SDL_SCANCODE_F1 = 0x3A, SDL_SCANCODE_F2, SDL_SCANCODE_F3, SDL_SCANCODE_F4, SDL_SCANCODE_F5, SDL_SCANCODE_F6,
    SDL_SCANCODE_F7, SDL_SCANCODE_F8, SDL_SCANCODE_F9, SDL_SCANCODE_F10, SDL_SCANCODE_F11, SDL_SCANCODE_F12,
    SDL_SCANCODE_PRINTSCREEN, SDL_SCANCODE_SCROLLLOCK, SDL_SCANCODE_PAUSE, SDL_SCANCODE_INSERT, SDL_SCANCODE_HOME,
    SDL_SCANCODE_PAGEUP, SDL_SCANCODE_DELETE, SDL_SCANCODE_END, SDL_SCANCODE_PAGEDOWN, SDL_SCANCODE_RIGHT,
    SDL_SCANCODE_LEFT, SDL_SCANCODE_DOWN, SDL_SCANCODE_UP, SDL_SCANCODE_NUMLOCKCLEAR, SDL_SCANCODE_KP_DIVIDE,
    SDL_SCANCODE_KP_MULTIPLY, SDL_SCANCODE_KP_MINUS, SDL_SCANCODE_KP_PLUS, SDL_SCANCODE_KP_ENTER, SDL_SCANCODE_KP_1,
    SDL_SCANCODE_KP_2, SDL_SCANCODE_KP_3, SDL_SCANCODE_KP_4, SDL_SCANCODE_KP_5, SDL_SCANCODE_KP_6, SDL_SCANCODE_KP_7,
    SDL_SCANCODE_KP_8, SDL_SCANCODE_KP_9, SDL_SCANCODE_KP_0,
    SDL_SCANCODE_CLEAR = 0x9C,
    SDL_SCANCODE_LCTRL = 0xE0, SDL_SCANCODE_LSHIFT, SDL_SCANCODE_LALT, SDL_SCANCODE_LGUI,
    SDL_SCANCODE_RCTRL, SDL_SCANCODE_RSHIFT, SDL_SCANCODE_RALT, SDL_SCANCODE_RGUI
};
