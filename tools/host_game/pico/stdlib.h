#pragma once
#include <stdint.h>
#include <stdio.h>
#include "../clock.h"
typedef uint64_t absolute_time_t;
static inline absolute_time_t get_absolute_time(void) { return host_us; }
static inline uint32_t to_ms_since_boot(absolute_time_t t) { return (uint32_t)(t / 1000); }
static inline uint32_t time_us_32(void) { return (uint32_t)host_us; }
static inline uint64_t time_us_64(void) { return host_us; }
static inline void sleep_ms(uint32_t ms) { host_sleep(ms * 1000); }
static inline int getchar_timeout_us(uint32_t us) { return (void)us, -1; }
#define __not_in_flash_func(f) f
