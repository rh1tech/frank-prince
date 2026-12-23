#pragma once
#define auto_init_recursive_mutex(m) static int m
#define recursive_mutex_enter_blocking(m) ((void)*(m))
#define recursive_mutex_exit(m) ((void)*(m))
