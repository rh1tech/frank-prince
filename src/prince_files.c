/*
 * frank-prince — the C library's files on the SD card: open, read, stat and
 * so fopen work on FatFs (frank-sdk), for the engine as it is. Its names are
 * relative: data/... is /prince/..., all others are in /prince too.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ff.h"
#include "frank/platform.h"
#include "pico/stdio.h"

#define FIRST 3
#define FILES 8
static FIL files[FILES];
static bool used[FILES];

static FIL *file_of(int fd) {
    if (fd >= FIRST && fd < FIRST + FILES && used[fd - FIRST]) return &files[fd - FIRST];
    errno = EBADF;
    return NULL;
}
static int fail(FRESULT r) {
    errno = r == FR_NO_FILE || r == FR_NO_PATH ? ENOENT : r == FR_EXIST ? EEXIST : EIO;
    return -1;
}

/* FatFs's name for the engine's */
#define PATH_MAX_ 192
static const char *on_card(const char *path, char out[PATH_MAX_]) {
    if (path[0] == '/') return path;
    if (path[0] == '.' && path[1] == '/') path += 2;
    if (!strncmp(path, "data/", 5)) path += 5;
    else if (!strcmp(path, "data") || !strcmp(path, ".")) path = "";
    snprintf(out, PATH_MAX_, path[0] ? "/prince/%s" : "/prince", path);
    return out;
}

int _open(const char *path, int flags, ...) {
    char name[PATH_MAX_];
    int k = 0;
    while (k < FILES && used[k]) k++;
    if (k == FILES) return errno = EMFILE, -1;
    const int acc = flags & O_ACCMODE;
    BYTE m = acc == O_RDONLY ? FA_READ : acc == O_WRONLY ? FA_WRITE : FA_READ | FA_WRITE;
    if (flags & O_CREAT) m |= flags & O_TRUNC ? FA_CREATE_ALWAYS : FA_OPEN_ALWAYS;
    const FRESULT r = f_open(&files[k], on_card(path, name), m);
    if (r != FR_OK) return fail(r);
    if (flags & O_APPEND) f_lseek(&files[k], f_size(&files[k]));
    used[k] = true;
    return FIRST + k;
}

int _close(int fd) {
    FIL *f = file_of(fd);
    if (!f) return -1;
    used[fd - FIRST] = false;
    const FRESULT r = f_close(f);
    return r == FR_OK ? 0 : fail(r);
}

int _read(int fd, char *buf, int n) {
    if (fd == 0) return 0;
    FIL *f = file_of(fd);
    if (!f) return -1;
    UINT got;
    frank_watchdog_feed();
    const FRESULT r = f_read(f, buf, (UINT)n, &got);
    return r == FR_OK ? (int)got : fail(r);
}

int _write(int fd, char *buf, int n) {
    if (fd == 1 || fd == 2) {
        stdio_put_string(buf, n, false, true);
        return n;
    }
    FIL *f = file_of(fd);
    if (!f) return -1;
    UINT put;
    const FRESULT r = f_write(f, buf, (UINT)n, &put);
    return r == FR_OK ? (int)put : fail(r);
}

off_t _lseek(int fd, off_t pos, int whence) {
    FIL *f = file_of(fd);
    if (!f) return -1;
    if (whence == SEEK_CUR) pos += (off_t)f_tell(f);
    if (whence == SEEK_END) pos += (off_t)f_size(f);
    const FRESULT r = f_lseek(f, (FSIZE_t)pos);
    return r == FR_OK ? pos : fail(r);
}

int _fstat(int fd, struct stat *st) {
    memset(st, 0, sizeof *st);
    if (fd < FIRST) return st->st_mode = S_IFCHR, 0;
    FIL *f = file_of(fd);
    if (!f) return -1;
    st->st_mode = S_IFREG;
    st->st_size = (off_t)f_size(f);
    st->st_blksize = 512;
    return 0;
}

int _stat(const char *path, struct stat *st) {
    FILINFO fi;
    char name[PATH_MAX_];
    memset(st, 0, sizeof *st);
    path = on_card(path, name);
    if (!strcmp(path, "/prince")) return st->st_mode = S_IFDIR, 0;   /* f_stat has no root, this no need */
    const FRESULT r = f_stat(path, &fi);
    if (r != FR_OK) return fail(r);
    st->st_mode = fi.fattrib & AM_DIR ? S_IFDIR : S_IFREG;
    st->st_size = (off_t)fi.fsize;
    return 0;
}

int _isatty(int fd) { return fd < FIRST; }

int mkdir(const char *path, mode_t mode) {
    (void)mode;
    char name[PATH_MAX_];
    const FRESULT r = f_mkdir(on_card(path, name));
    return r == FR_OK ? 0 : fail(r);
}

int _unlink(const char *path) {
    char name[PATH_MAX_];
    const FRESULT r = f_unlink(on_card(path, name));
    return r == FR_OK ? 0 : fail(r);
}

int chdir(const char *path) { (void)path; return errno = ENOENT, -1; }   /* nowhere to go */

int access(const char *path, int mode) {
    (void)mode;
    struct stat st;
    return _stat(path, &st);
}

/* ---- directories ---- */

struct dirent { char d_name[256]; };   /* sdl/dirent.h, whose DIR is not FatFs's */
struct prince_dir {
    FFDIR d;
    struct dirent e;
};

struct prince_dir *opendir(const char *path) {
    char name[PATH_MAX_];
    struct prince_dir *d = malloc(sizeof *d);
    if (!d) return NULL;
    const FRESULT r = f_opendir(&d->d, on_card(path, name));
    if (r == FR_OK) return d;
    free(d);
    fail(r);
    return NULL;
}

struct dirent *readdir(struct prince_dir *d) {
    FILINFO fi;
    if (f_readdir(&d->d, &fi) != FR_OK || !fi.fname[0]) return NULL;
    snprintf(d->e.d_name, sizeof d->e.d_name, "%s", fi.fname);
    return &d->e;
}

int closedir(struct prince_dir *d) {
    f_closedir(&d->d);
    free(d);
    return 0;
}
