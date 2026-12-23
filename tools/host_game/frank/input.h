#pragma once
#include <stdbool.h>
#include <stdint.h>
#define FRANK_PAD_UP     0x00001u
#define FRANK_PAD_DOWN   0x00002u
#define FRANK_PAD_LEFT   0x00004u
#define FRANK_PAD_RIGHT  0x00008u
#define FRANK_PAD_SOUTH  0x00010u   /* A on Xbox, B on Nintendo, cross */
#define FRANK_PAD_EAST   0x00020u
#define FRANK_PAD_WEST   0x00040u
#define FRANK_PAD_NORTH  0x00080u
#define FRANK_PAD_L1     0x00100u
#define FRANK_PAD_R1     0x00200u
#define FRANK_PAD_L2     0x00400u
#define FRANK_PAD_R2     0x00800u
#define FRANK_PAD_START  0x01000u
#define FRANK_PAD_SELECT 0x02000u
#define FRANK_PAD_L3     0x04000u
#define FRANK_PAD_R3     0x08000u
#define FRANK_PAD_HOME   0x10000u

typedef struct {
    uint8_t key;        /* HID usage code */
    bool down;
    uint8_t modifiers;  /* HID modifier bits after this event */
} frank_key_t;
#ifdef __cplusplus
extern "C" {
#endif
void frank_input_poll(void);
bool frank_input_key(frank_key_t *);
static inline bool frank_input_mouse(int *, int *, int *, uint8_t *) { return false; }
static inline uint32_t frank_input_pad_usb(void) { return 0; }
static inline bool frank_input_pad_connected(void) { return false; }
static inline void frank_input_pad_axes(int, int8_t *) {}
#ifdef __cplusplus
}
#endif
