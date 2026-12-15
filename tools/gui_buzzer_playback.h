/* SPSC host presentation of timestamped public PUP buzzer controls. */
#ifndef DCT3_GUI_BUZZER_PLAYBACK_H
#define DCT3_GUI_BUZZER_PLAYBACK_H

#include "host/buzzer.h"
#include <stdatomic.h>

enum { GUI_BUZZER_CONTROL_CAP = 1024 };
typedef struct GuiBuzzerPlayback {
    BuzzerControl controls[GUI_BUZZER_CONTROL_CAP];
    _Atomic uint64_t write, read, completed;
    _Atomic unsigned overflow, muted;
    uint64_t producer_cycle;
    uint64_t cursor;
    unsigned remainder;
    uint16_t divider;
    uint8_t enabled;
    BuzzerVoice voice;
} GuiBuzzerPlayback;

/* Reset only while the producer is stopped and audio callback is excluded. */
void gui_buzzer_playback_reset(GuiBuzzerPlayback *playback, uint64_t cycle);
int gui_buzzer_playback_push(GuiBuzzerPlayback *playback, BuzzerControl control);
void gui_buzzer_playback_commit(GuiBuzzerPlayback *playback, uint64_t cycle, int muted);
int gui_buzzer_playback_overflow(const GuiBuzzerPlayback *playback);
/* Audio callback only. It never reads a machine, firmware, or DSP object. */
void gui_buzzer_playback_align(GuiBuzzerPlayback *playback, uint64_t cycle);
/* The returned peak is the sounder's own signal, before summing and gain. */
unsigned gui_buzzer_playback_mix(GuiBuzzerPlayback *playback, int16_t *out, unsigned count);

#endif
