#include "machine/dsp_rom6_voice_capture.h"

#include <string.h>

#include "dsp/mdi/mdi.h"
#include "gsm/radio/clocks.h"
#include "hw/cobba/cobba_audio.h"
#include "machine/dsp_boot_mdi.h"

enum { CODEC_PERIOD_RTC = GSM_MCU_HZ / 8000 };

bool dsp_rom6_voice_push(DspRom6VoiceCapture *capture, uint16_t adc_word)
{
    if (capture->pcm_count == DSP_ROM6_VOICE_PCM_RING)
        return false;
    unsigned tail = (capture->pcm_head + (unsigned)capture->pcm_count) % DSP_ROM6_VOICE_PCM_RING;
    capture->pcm[tail] = cobba_audio_dac_sample(adc_word);
    ++capture->pcm_count;
    return true;
}

bool dsp_rom6_voice_analyze(DspRom6VoiceCapture *capture)
{
    if (capture->pcm_count < DSP_ROM6_VOICE_WINDOW_STEP)
        return false;

    const unsigned history = DSP_ROM6_VOICE_WINDOW - DSP_ROM6_VOICE_WINDOW_STEP;
    memmove(capture->window, capture->window + DSP_ROM6_VOICE_WINDOW_STEP,
            history * sizeof capture->window[0]);
    unsigned head = capture->pcm_head;
    int16_t previous = capture->previous_sample;
    for (unsigned i = 0; i < DSP_ROM6_VOICE_WINDOW_STEP; ++i) {
        const int16_t current = capture->pcm[head];
        head = (head + 1) % DSP_ROM6_VOICE_PCM_RING;
        capture->window[history + i] = dsp_rom6_voice_preemphasis(current, previous);
        previous = current;
    }
    capture->pcm_head = (uint16_t)head;
    capture->pcm_count -= DSP_ROM6_VOICE_WINDOW_STEP;
    capture->previous_sample = previous;
    dsp_rom6_voice_features(capture->window, capture->features[capture->feature_head]);
    capture->feature_head = (uint16_t)((capture->feature_head + 1u) % DSP_ROM6_VOICE_FEATURE_RING);
    if (capture->feature_count < DSP_ROM6_VOICE_FEATURE_RING)
        ++capture->feature_count;
    return true;
}

bool dsp_rom6_voice_capture_valid(const DspRom6VoiceCapture *capture)
{
    return capture->pcm_head < DSP_ROM6_VOICE_PCM_RING &&
           capture->pcm_count <= DSP_ROM6_VOICE_PCM_RING &&
           capture->feature_head < DSP_ROM6_VOICE_FEATURE_RING &&
           capture->feature_count <= DSP_ROM6_VOICE_FEATURE_RING &&
           (capture->feature_count == DSP_ROM6_VOICE_FEATURE_RING ||
            capture->feature_count == capture->feature_head);
}

static bool start_capture(DspRom6VoiceRecording *recording, uint16_t *shared,
                          DspRom6VoicePhase previous, uint16_t command,
                          DspRom6VoicePhase pending)
{
    enum { REQUEST_WORDS = 2 + DSP_ROM6_VOICE_TRAINING_PARAMETERS };
    const uint16_t head = shared[BOOT_MDI_SEND_HEAD];
    const uint16_t tail = shared[BOOT_MDI_SEND_TAIL];
    if (recording->phase != previous ||
        head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < REQUEST_WORDS ||
        shared[head] != mdi_frame_word(0x53, 16) ||
        shared[(head + 1u) % BOOT_MDI_SEND_TAIL] != command ||
        shared[(head + REQUEST_WORDS - 1u) % BOOT_MDI_SEND_TAIL] !=
            DSP_ROM6_VOICE_WINDOW_STEP)
        return false;
    *recording = (DspRom6VoiceRecording){
        .phase = pending, .floor = INT16_MAX, .peak = INT16_MIN,
    };
    for (unsigned i = 0; i < DSP_ROM6_VOICE_TRAINING_PARAMETERS; ++i)
        recording->parameters[i] = shared[(head + 2u + i) % BOOT_MDI_SEND_TAIL];
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + REQUEST_WORDS) % BOOT_MDI_SEND_TAIL);
    return true;
}

bool dsp_rom6_voice_setup(DspRom6VoiceRecording *recording, uint16_t *shared)
{
    return start_capture(recording, shared, DSP_ROM6_VOICE_IDLE, 1, DSP_ROM6_VOICE_ACK_PENDING);
}

bool dsp_rom6_voice_recognition_start(DspRom6VoiceRecording *recording, uint16_t *shared)
{
    return start_capture(recording, shared, DSP_ROM6_VOICE_RECOGNITION_CONFIGURED, 6,
                         DSP_ROM6_VOICE_RECOGNITION_START_PENDING);
}

static bool capturing(DspRom6VoicePhase phase)
{
    return phase == DSP_ROM6_VOICE_RECORDING || phase == DSP_ROM6_VOICE_RECOGNIZING;
}

void dsp_rom6_voice_route(DspRom6VoiceRecording *recording, bool microphone, uint64_t now)
{
    if (!capturing(recording->phase) || !microphone ||
        recording->frames == DSP_ROM6_VOICE_RECORDING_LIMIT) {
        recording->next_sample = 0;
    } else if (!recording->next_sample) {
        recording->next_sample = now + CODEC_PERIOD_RTC - now % CODEC_PERIOD_RTC;
    }
}

bool dsp_rom6_voice_control(DspRom6VoiceRecording *recording, uint16_t *shared)
{
    static const struct {
        DspRom6VoicePhase phase, next;
        uint16_t command;
    } commands[] = {
        {DSP_ROM6_VOICE_TEMPLATE_READY, DSP_ROM6_VOICE_TRAINING_DONE, 0x0003},
        {DSP_ROM6_VOICE_TRAINING_DONE, DSP_ROM6_VOICE_PLAYBACK, 0x000c},
        {DSP_ROM6_VOICE_IDLE, DSP_ROM6_VOICE_PLAYBACK, 0x000c},
        {DSP_ROM6_VOICE_RECOGNITION_RESULT, DSP_ROM6_VOICE_PLAYBACK, 0x000c},
        {DSP_ROM6_VOICE_RECOGNITION_RESULT, DSP_ROM6_VOICE_IDLE, 0x0009},
        {DSP_ROM6_VOICE_PLAYBACK, DSP_ROM6_VOICE_PLAYBACK_DONE, 0x000d},
        {DSP_ROM6_VOICE_PLAYBACK_DONE, DSP_ROM6_VOICE_IDLE, 0x0009},
        {DSP_ROM6_VOICE_RECORDING, DSP_ROM6_VOICE_CANCELED, 0x000a},
        {DSP_ROM6_VOICE_STOP_PENDING, DSP_ROM6_VOICE_CANCELED, 0x000a},
        {DSP_ROM6_VOICE_RECOGNIZING, DSP_ROM6_VOICE_CANCELED, 0x000a},
        {DSP_ROM6_VOICE_RECOGNITION_CAPTURED, DSP_ROM6_VOICE_CANCELED, 0x000a},
        {DSP_ROM6_VOICE_CANCELED, DSP_ROM6_VOICE_IDLE, 0x0009},
    };
    const uint16_t head = shared[BOOT_MDI_SEND_HEAD], tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 2 ||
        shared[head] != mdi_frame_word(0x53, 2))
        return false;

    const uint16_t command = shared[(head + 1u) % BOOT_MDI_SEND_TAIL];
    for (unsigned i = 0; i < sizeof commands / sizeof commands[0]; ++i) {
        if (recording->phase == commands[i].phase && command == commands[i].command) {
            recording->phase = commands[i].next;
            if (recording->phase == DSP_ROM6_VOICE_CANCELED) {
                recording->next_sample = 0;
                recording->completion_due = 0;
            }
            shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 2u) % BOOT_MDI_SEND_TAIL);
            return true;
        }
    }
    return false;
}

static int32_t clip_accumulator(int64_t value)
{
    if (value > INT32_MAX)
        return INT32_MAX;
    if (value < INT32_MIN)
        return INT32_MIN;
    return (int32_t)value;
}

static void recording_energy(DspRom6VoiceRecording *recording, int32_t sample)
{
    const int64_t older = recording->energy_delay[0];
    const int64_t recent = recording->energy_delay[1];
    const int32_t filtered = clip_accumulator(8192 * (int64_t)sample -
        49740 * older + 107460 * recent) >> 16;
    const int32_t output = clip_accumulator(8 * (-4930 * (int64_t)filtered +
        9850 * recent - 4930 * older)) >> 16;
    recording->energy = clip_accumulator(recording->energy + 2 * (int64_t)output * output);
    if ((output < 0) != (recording->previous_energy_sample < 0))
        ++recording->crossings;
    recording->previous_energy_sample = (int16_t)output;
    recording->energy_delay[0] = (int16_t)recent;
    recording->energy_delay[1] = (int16_t)filtered;
}

static int32_t recording_margin(const DspRom6VoiceRecording *recording)
{
    const int32_t low_threshold = (int16_t)recording->parameters[0];
    const int32_t high_threshold = (int16_t)recording->parameters[1];
    const int32_t high_margin = (int16_t)recording->parameters[2];
    const int32_t low_margin = (int16_t)recording->parameters[3];
    const int32_t floor = recording->floor;
    if (floor >= high_threshold)
        return high_margin;
    if (floor <= low_threshold)
        return low_margin;
    const int64_t slope = ((int64_t)(high_margin - low_margin) * 32768) /
                           (high_threshold - low_threshold);
    return low_margin + (int32_t)(((floor - low_threshold) * slope) >> 15);
}

static bool recording_endpoint(DspRom6VoiceRecording *recording, int16_t level)
{
    const unsigned frame = recording->frames;
    if (frame <= 10)
        return false;
    int16_t stable_level = level;
    for (unsigned i = 0; i < 4; ++i) {
        if (recording->energy_history[i] < stable_level)
            stable_level = recording->energy_history[i];
    }
    memmove(recording->energy_history + 1, recording->energy_history,
            3 * sizeof recording->energy_history[0]);
    recording->energy_history[0] = level;
    if (frame < 14)
        return false;
    if (stable_level > recording->peak) {
        recording->peak = stable_level;
        recording->quiet_frames = 0;
        return false;
    }
    if (stable_level < recording->floor)
        recording->floor = stable_level;
    if (frame <= 30)
        return false;
    if (stable_level >= ((recording->floor + recording->peak) >> 1)) {
        recording->quiet_frames = 0;
        return false;
    }
    return frame > 70 && ++recording->quiet_frames >= 80 &&
           recording->floor + recording_margin(recording) < recording->peak;
}

void dsp_rom6_voice_input(DspRom6VoiceRecording *recording, uint16_t adc_word)
{
    DspRom6VoiceCapture *capture = &recording->capture;
    const uint64_t sample_rtc = recording->next_sample;
    recording->next_sample = sample_rtc + CODEC_PERIOD_RTC;
    if (!dsp_rom6_voice_push(capture, adc_word))
        return;
    recording_energy(recording, cobba_audio_dac_sample(adc_word));
    const unsigned slot = capture->feature_head;
    if (!dsp_rom6_voice_analyze(capture))
        return;
    const int16_t level = dsp_rom6_voice_log_energy(recording->energy);
    recording->energy_word[slot] = (uint16_t)((uint16_t)level * 128u | recording->crossings);
    recording->energy = 0;
    recording->crossings = 0;
    const bool stopped = recording_endpoint(recording, level);
    if (++recording->frames == DSP_ROM6_VOICE_RECORDING_LIMIT || stopped) {
        recording->next_sample = 0;
        recording->completion_due = sample_rtc + 1;
        if (recording->phase == DSP_ROM6_VOICE_RECOGNIZING) {
            recording->phase = DSP_ROM6_VOICE_RECOGNITION_CAPTURED;
        } else {
            recording->phase = DSP_ROM6_VOICE_STOP_PENDING;
        }
    }
}

bool dsp_rom6_voice_recording_valid(const DspRom6VoiceRecording *recording)
{
    return (unsigned)recording->phase <= DSP_ROM6_VOICE_CANCELED &&
           recording->frames <= DSP_ROM6_VOICE_RECORDING_LIMIT &&
           recording->crossings <= DSP_ROM6_VOICE_WINDOW_STEP &&
           (!recording->completion_due || recording->phase == DSP_ROM6_VOICE_STOP_PENDING ||
            recording->phase == DSP_ROM6_VOICE_RECOGNITION_CAPTURED) &&
           recording->capture.feature_count == (recording->frames < DSP_ROM6_VOICE_FEATURE_RING
               ? recording->frames : DSP_ROM6_VOICE_FEATURE_RING) &&
           (!recording->next_sample || (capturing(recording->phase) &&
             recording->frames < DSP_ROM6_VOICE_RECORDING_LIMIT &&
             recording->next_sample % CODEC_PERIOD_RTC == 0)) &&
           dsp_rom6_voice_capture_valid(&recording->capture);
}
