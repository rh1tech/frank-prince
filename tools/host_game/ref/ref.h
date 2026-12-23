/* frank-prince — tools/host_compare.sh: before each of SDLPoP's own files */
#pragma once
#include <SDL2/SDL.h>
#include <stdlib.h>
#include "../clock.h"
int h_PollEvent(SDL_Event *e);
void h_UpdateTexture(const void *px, int pitch);
int h_OpenAudio(SDL_AudioSpec *want, SDL_AudioSpec *got);
SDL_TimerID h_AddTimer(Uint32 ms, SDL_TimerCallback fn, void *arg);
#define SDL_Delay(ms) host_sleep((uint32_t)(ms) * 1000)
#define SDL_GetPerformanceCounter() ((Uint64)host_us)
#define SDL_GetPerformanceFrequency() ((Uint64)1000000)
#define SDL_GetTicks() ((Uint32)(host_us / 1000))
#define SDL_PollEvent h_PollEvent
#define SDL_UpdateTexture(t, r, px, pitch) h_UpdateTexture(px, pitch)
#define SDL_OpenAudio h_OpenAudio
#define SDL_AddTimer h_AddTimer
#define SDL_LockAudio() ((void)0)
#define SDL_UnlockAudio() ((void)0)
#define SDL_PauseAudio(x) ((void)(x))
#define exit(code) host_finish("quit")
