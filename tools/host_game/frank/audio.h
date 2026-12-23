#pragma once
#include <stdbool.h>
#include <stdint.h>
/* the parts of frank-sdk the game uses, for tools/host_game.sh */
typedef enum { FRANK_AUDIO_AUTO, FRANK_AUDIO_I2S, FRANK_AUDIO_PWM, FRANK_AUDIO_HDMI, FRANK_AUDIO_SPEAKER, FRANK_AUDIO_HEADPHONES, FRANK_AUDIO_HAT } frank_audio_out_t;
#ifdef __cplusplus
extern "C" {
#endif
bool frank_audio_available(frank_audio_out_t);
int frank_audio_init(frank_audio_out_t, uint32_t), frank_audio_switch(frank_audio_out_t, uint32_t);
const char *frank_audio_name(void);
unsigned frank_audio_write(const uint32_t *, unsigned), frank_audio_free(void);
#ifdef __cplusplus
}
#endif
