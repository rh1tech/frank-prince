/* frank-prince — tools/host_render: FatFs on stdio, rooted at $SD (default .) */
#pragma once
#include <stdio.h>
#include <stdint.h>
#include <dirent.h>
typedef unsigned int UINT;
typedef uint32_t FSIZE_t;
typedef enum { FR_OK = 0, FR_NO_FILE = 4 } FRESULT;
typedef struct { FILE *fp; } FIL;
typedef struct { FSIZE_t fsize; char fname[256]; int fattrib; } FILINFO;
typedef struct { DIR *d; } FFDIR;
#define AM_DIR 16
#define FA_READ 1
FRESULT f_open(FIL *f, const char *path, int mode);
FRESULT f_read(FIL *f, void *buf, UINT n, UINT *got);
FRESULT f_lseek(FIL *f, FSIZE_t pos);
FRESULT f_close(FIL *f);
FRESULT f_stat(const char *path, FILINFO *fi);
FRESULT f_opendir(FFDIR *d, const char *path);
FRESULT f_readdir(FFDIR *d, FILINFO *fi);
FRESULT f_closedir(FFDIR *d);
