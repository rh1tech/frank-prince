/*
 * frank-prince — tools/host_game: the clock, the keys, the record of frames
 * (see clock.h). frames.txt has a line for each picture that differs from
 * the one before: ms, number, hash; DUMP=n,m,... saves those numbers.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "clock.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#undef exit   /* ref/ref.h has its own */

uint64_t host_us = 1000000;
void (*host_sound)(uint32_t us);

static uint64_t end_us, png_every, png_next;
static const char *out;
static FILE *frames;
static unsigned shown, different;
typedef struct { uint64_t us; int hid, mods; bool down; } press_t;
static press_t keys[4096];
static int nkeys, key_at;
static int dump[64], ndump;

static int by_time(const void *a, const void *b) {
    const press_t *p = a, *q = b;
    return p->us < q->us ? -1 : p->us > q->us;
}

int host_start(int argc, char **argv, char ***game) {
    if (argc < 5) exit(2);
    end_us = host_us + (uint64_t)atoi(argv[1]) * 1000000;
    out = argv[2];
    png_every = (uint64_t)atoi(argv[3]) * 1000;
    for (char *p = strtok(argv[4], ","); p; p = strtok(NULL, ",")) {
        int ms, hid, mods = 0, hold = 80;
        if (sscanf(p, "%d:%x:%d:%d", &ms, &hid, &mods, &hold) < 2 || nkeys + 2 > 4096) continue;
        keys[nkeys++] = (press_t){1000000 + ms * 1000ull, hid, mods, true};
        keys[nkeys++] = (press_t){1000000 + (ms + hold) * 1000ull, hid, mods, false};
    }
    qsort(keys, (size_t)nkeys, sizeof keys[0], by_time);
    const char *d = getenv("DUMP");
    for (char *q; d && *d && ndump < 64; d = *q ? q + 1 : q) dump[ndump++] = (int)strtol(d, &q, 10);
    char name[512];
    snprintf(name, sizeof name, "%s/frames.txt", out);
    frames = fopen(name, "w");
    *game = argv + 5;
    return argc - 5;
}

void host_finish(const char *why) {
    printf("%s: %u pictures, %u different, in %u ms\n", why, shown, different, (unsigned)(host_us / 1000));
    if (frames) fclose(frames);
    fflush(NULL);
    exit(0);
}

void host_sleep(uint32_t us) {
    while (us) {
        const uint32_t k = us > 1000 ? 1000 : us;
        host_us += k, us -= k;
        if (host_sound) host_sound(k);
    }
    if (host_us >= end_us) host_finish("the end");
}

bool host_key(int *hid, int *mods, bool *down) {
    if (key_at >= nkeys || keys[key_at].us > host_us) return false;
    *hid = keys[key_at].hid, *mods = keys[key_at].mods, *down = keys[key_at].down;
    key_at++;
    return true;
}

static void save(const uint8_t *rgb, int pitch, const char *kind, unsigned n) {
    char p[512];
    snprintf(p, sizeof p, "%s/%s%06u.ppm", out, kind, n);
    FILE *f = fopen(p, "wb");
    if (!f) return;
    fprintf(f, "P6\n320 200\n255\n");
    for (int y = 0; y < 200; y++) fwrite(rgb + y * pitch, 1, 960, f);
    fclose(f);
}

void host_frame(const uint8_t *rgb, int pitch) {
    static uint64_t last;
    static uint8_t was[200 * 960];
    uint64_t h = last;
    bool same = shown != 0;
    for (int y = 0; same && y < 200; y++) same = !memcmp(was + y * 960, rgb + y * pitch, 960);
    if (!same) {
        h = 1469598103934665603ull;
        for (int y = 0; y < 200; y++) {
            memcpy(was + y * 960, rgb + y * pitch, 960);
            for (int x = 0; x < 960; x++) h = (h ^ was[y * 960 + x]) * 1099511628211ull;
        }
    }
    shown++;
    if (h != last) {
        last = h;
        fprintf(frames, "%u %u %016llx\n", (unsigned)(host_us / 1000), different, (unsigned long long)h);
        for (int i = 0; i < ndump; i++)
            if (dump[i] == (int)different) save(rgb, pitch, "d", different);
        different++;
    }
    if (png_every && host_us >= png_next) {
        png_next = host_us + png_every;
        save(rgb, pitch, "f", (unsigned)(host_us / 1000));
    }
}
