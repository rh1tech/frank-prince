/*
 * frank-prince — directories for the engine (newlib has none here):
 * prince_files.c.
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
struct dirent { char d_name[256]; };
typedef struct prince_dir DIR;
DIR *opendir(const char *path);
struct dirent *readdir(DIR *d);
int closedir(DIR *d);
