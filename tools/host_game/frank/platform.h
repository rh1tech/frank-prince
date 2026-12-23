#pragma once
#include <stdbool.h>
#include <stdint.h>
static inline void frank_watchdog_feed(void) {}
static inline void frank_crumb_tick(void) {}
static inline void frank_console_add(const char *n, void (*fn)(const char *), const char *h) { (void)n, (void)fn, (void)h; }
