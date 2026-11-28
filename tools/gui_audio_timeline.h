#ifndef DCT3_GUI_AUDIO_TIMELINE_H
#define DCT3_GUI_AUDIO_TIMELINE_H

#include <stdatomic.h>
#include <stdint.h>

enum {
    GUI_TIMELINE_CODEC_CAP = 8192,
    GUI_TIMELINE_BUZZ_CAP = 1024
};

typedef struct {
    uint64_t cycle;
    uint32_t rate;
    int16_t sample;
} GuiTimelineCodec;

typedef struct {
    uint64_t cycle;
    uint16_t divider;
    uint8_t enabled;
} GuiTimelineBuzz;

typedef struct {
    GuiTimelineCodec codec[GUI_TIMELINE_CODEC_CAP];
    GuiTimelineBuzz buzz[GUI_TIMELINE_BUZZ_CAP];
    _Atomic uint64_t codec_write, codec_read, codec_done;
    _Atomic uint64_t buzz_write, buzz_read, buzz_done;
    uint64_t next_cycle;
    uint32_t next_remainder;
    uint32_t rate;
    uint32_t square_phase;
    int32_t filter_first, filter_second;
    unsigned envelope;
    uint16_t divider;
    uint16_t ringing_divider;
    uint8_t enabled;
    uint8_t codec_seen;
    /* Presentation-only: the host mixes the independent 48-kHz ringer. */
    uint8_t external_buzzer;
} GuiAudioTimeline;

/* Rebase only while both producers and the consumer are stopped. */
void gui_audio_timeline_reset(GuiAudioTimeline *timeline, uint64_t cycle);
int gui_audio_timeline_codec(GuiAudioTimeline *timeline, GuiTimelineCodec sample);
int gui_audio_timeline_buzz(GuiAudioTimeline *timeline, GuiTimelineBuzz change);
/* Every event before the exclusive source frontier must be published. */
void gui_audio_timeline_commit_codec(GuiAudioTimeline *timeline, uint64_t cycle);
void gui_audio_timeline_commit_buzz(GuiAudioTimeline *timeline, uint64_t cycle);
/* Return one saturated sample and its mix rate, or zero at the common frontier. */
int gui_audio_timeline_sample(GuiAudioTimeline *timeline, int16_t *sample,
                              uint32_t *rate, int *codec_seen);

#endif
