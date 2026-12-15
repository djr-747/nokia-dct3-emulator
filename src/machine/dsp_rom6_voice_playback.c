#include "machine/dsp_rom6_voice_playback.h"

#include <string.h>

enum { SPEECH_FRAME_RTC = GSM_FR_PCM_SAMPLES * DSP_ROM6_VOICE_CODEC_PERIOD };

enum {
    ROM6_VOICE_FORMAT_FR = 0x4090,
    ROM6_VOICE_RECORD_READY = 1,
    ROM6_VOICE_PLAYBACK_REQUEST = 2,
    ROM6_VOICE_FULL_FRAME = (1u << DSP_ROM6_VOICE_SPEECH_WORDS) - 1u,
};

/* ROM6's local audio slot puts GSM FR bits in DSP order. Each entry
 * names the bit in the packed GSM FR frame, including the four sync
 * bits at the beginning. Zero identifies the twelve unused slot bits. */
static const uint16_t local_speech_bits[] = {
    210,  98, 209,  97,  30,  12, 164,  52, 152,  40,  17,   6,  10, 219, 107,   4,
    161,  49, 158,  46, 159,  47,  27, 157,  45,  22, 221, 109, 212, 100, 211,  99,
    119, 113,  90,  84,  78,  72,  66,  60, 222, 110, 216, 104,  35,  23,  18,   8,
    249, 243, 237, 231, 225, 202, 196, 190, 184, 178, 172, 149, 143, 137, 131, 125,
    132, 126, 120, 114,  91,  85,  79,  73,  67,  61, 223, 111, 218, 106, 261, 255,
    229, 235,   0,   0,   0, 232, 226, 203, 197, 191, 185, 179, 173, 150, 144, 138,
     82,  88,  94, 117, 123, 129, 135, 141, 147, 170, 176, 182, 188, 194, 200, 206,
    199, 205, 228, 234, 240, 246, 252, 258,  50, 162,  55, 167,  58,  64,  70,  76,
     69,  75,  81,  87,  93, 116, 122, 128, 134, 140, 146, 169, 175, 181, 187, 193,
     31, 103, 215, 102, 214, 105, 217,  13,  37,  28,  48, 160,  54, 166,  57,  63,
    220,  26,  41, 153,  42, 154,  43, 155,  44, 156,  53, 165,   7,  34, 101, 213,
      0,   0,   0,   0,   0,   0,   0,  51, 163,   5,  16,  11,  21,  96, 208, 108,
     39,  38,  36,  32,  19,  14,   9, 262, 259, 256, 253, 250, 247, 244, 241, 238,
     80,  77,  74,  71,  68,  65,  62,  59, 224, 168, 112,  56,  29,  25,  24,  20,
    145, 142, 139, 136, 133, 130, 127, 124, 121, 118, 115,  95,  92,  89,  86,  83,
    227, 207, 204, 201, 198, 195, 192, 189, 186, 183, 180, 177, 174, 171, 151, 148,
      0,   0,  33,  15, 263, 260, 257, 254, 251, 248, 245, 242, 239, 236, 233, 230,
};
_Static_assert(sizeof local_speech_bits / sizeof local_speech_bits[0] ==
               DSP_ROM6_VOICE_SPEECH_WORDS * 16u, "speech slot size");

void dsp_rom6_voice_pack_frame(const uint8_t frame[GSM_FR_FRAME_BYTES],
                               uint16_t words[DSP_ROM6_VOICE_SPEECH_WORDS])
{
    for (unsigned i = 0; i < DSP_ROM6_VOICE_SPEECH_WORDS; ++i) {
        uint16_t word = 0;
        for (unsigned j = 0; j < 16; ++j) {
            const unsigned bit = local_speech_bits[i * 16u + j];
            const unsigned value = ((unsigned)frame[bit / 8u] >> (7u - bit % 8u)) & 1u;
            word = (uint16_t)(((unsigned)word << 1) | (bit ? value : 0));
        }
        words[i] = word;
    }
}

void dsp_rom6_voice_unpack_frame(const uint16_t words[DSP_ROM6_VOICE_SPEECH_WORDS],
                                 uint8_t frame[GSM_FR_FRAME_BYTES])
{
    memset(frame, 0, GSM_FR_FRAME_BYTES);
    frame[0] = 0xd0;
    for (unsigned i = 0; i < DSP_ROM6_VOICE_SPEECH_WORDS; ++i) {
        for (unsigned j = 0; j < 16; ++j) {
            const unsigned bit = local_speech_bits[i * 16u + j];
            if (bit && (words[i] & (0x8000u >> j)))
                frame[bit / 8u] |= (uint8_t)(0x80u >> (bit % 8u));
        }
    }
}

void dsp_rom6_voice_record_edge(DspRom6VoiceTransport *transport,
                                const DspRom6VoicePlayback *playback, uint64_t rtc)
{
    if (!transport->record_due &&
        (unsigned)transport->exported + GSM_FR_PCM_SAMPLES <= playback->recorded) {
        /* Allow the recurring speech task to encode and publish this block. */
        transport->record_due = rtc + 28000u;
    }
}

bool dsp_rom6_voice_export(DspRom6VoiceTransport *transport,
                           const DspRom6VoicePlayback *playback, uint16_t *shared, uint64_t rtc)
{
    if (!transport->record_due || transport->record_due > rtc ||
        shared[DSP_ROM6_VOICE_HOST_EVENT] || shared[DSP_ROM6_VOICE_HOST_STATUS])
        return false;
    /* Apply the firmware's recording gain to the local speech encoder input. */
    const int16_t gain = (int16_t)shared[DSP_ROM6_VOICE_CODEC_GAIN];
    const int16_t *recording = playback->recording + transport->exported;
    int16_t pcm[GSM_FR_PCM_SAMPLES];
    for (unsigned i = 0; i < GSM_FR_PCM_SAMPLES; ++i)
        pcm[i] = (int16_t)((gain * (int32_t)recording[i]) >> 15);
    uint8_t frame[GSM_FR_FRAME_BYTES];
    if (!gsm_fr_encode(&transport->encoder, pcm, frame))
        return false;
    dsp_rom6_voice_pack_frame(frame, shared + DSP_ROM6_VOICE_HOST_FRAME);
    shared[DSP_ROM6_VOICE_HOST_FORMAT] = ROM6_VOICE_FORMAT_FR;
    shared[DSP_ROM6_VOICE_HOST_STATUS] = ROM6_VOICE_RECORD_READY;
    shared[DSP_ROM6_VOICE_HOST_EVENT] = ROM6_VOICE_RECORD_READY;
    transport->exported += GSM_FR_PCM_SAMPLES;
    transport->record_due = 0;
    dsp_rom6_voice_record_edge(transport, playback, rtc);
    return true;
}

void dsp_rom6_voice_replay_open(DspRom6VoiceReplay *replay,
                                DspRom6VoicePlayback *playback, uint16_t *shared)
{
    *replay = (DspRom6VoiceReplay){0};
    playback->decoder = (GsmFrDecoder){0};
    playback->cursor = 0;
    playback->next_sample = 0;
    memset(playback->filter_delay, 0, sizeof playback->filter_delay);
    shared[DSP_ROM6_VOICE_HOST_FORMAT] = ROM6_VOICE_FORMAT_FR;
    shared[DSP_ROM6_VOICE_HOST_STATUS] = 0;
}

void dsp_rom6_voice_replay_write(DspRom6VoiceReplay *replay, unsigned index)
{
    const unsigned word = index - DSP_ROM6_VOICE_HOST_FRAME;
    if (word < DSP_ROM6_VOICE_SPEECH_WORDS)
        replay->written |= 1u << word;
}

bool dsp_rom6_voice_replay_ready(const DspRom6VoiceReplay *replay, const uint16_t *shared)
{
    return replay->written == ROM6_VOICE_FULL_FRAME && replay->count < DSP_ROM6_VOICE_BUFFER_FRAMES &&
           !shared[DSP_ROM6_VOICE_HOST_EVENT] && !shared[DSP_ROM6_VOICE_HOST_STATUS];
}

bool dsp_rom6_voice_replay_service(DspRom6VoiceReplay *replay, uint16_t *shared,
                                   bool routed, uint64_t rtc)
{
    if (!routed) {
        replay->request_due = 0;
        return false;
    }
    if (replay->ended || replay->from_recording)
        return false;
    if (!replay->request_due)
        replay->request_due = rtc + 320000u;
    if (replay->request_due > rtc || !dsp_rom6_voice_replay_ready(replay, shared))
        return false;

    /* The MCU primes the slot before enabling the route, then refills it
     * after each request. A complete zero block ends the stream. */
    unsigned tail = (replay->head + (unsigned)replay->count) % DSP_ROM6_VOICE_BUFFER_FRAMES;
    uint16_t nonzero = 0;
    for (unsigned i = 0; i < DSP_ROM6_VOICE_SPEECH_WORDS; ++i) {
        const uint16_t word = shared[DSP_ROM6_VOICE_HOST_FRAME + i];
        replay->frames[tail][i] = word;
        nonzero |= word;
    }
    replay->written = 0;
    if (!nonzero) {
        replay->ended = true;
        replay->request_due = 0;
        return false;
    }
    ++replay->count;
    shared[DSP_ROM6_VOICE_HOST_STATUS] = ROM6_VOICE_PLAYBACK_REQUEST;
    shared[DSP_ROM6_VOICE_HOST_EVENT] = ROM6_VOICE_PLAYBACK_REQUEST;
    replay->request_due = rtc + (replay->cadence == 2u ? 300000u : 240000u);
    replay->cadence = (uint8_t)((replay->cadence + 1u) % 3u);
    return true;
}

static int64_t filter_shift(int64_t value, int shift)
{
    if (shift < 0)
        return value >> -shift;
    const uint64_t sign = UINT64_C(1) << 39;
    const int64_t shifted = (int64_t)(((uint64_t)value << shift) & ((sign << 1) - 1));
    return shifted >= (int64_t)sign ? shifted - (int64_t)(sign << 1) : shifted;
}

/* The ROM6 output filter uses four sections with 32-bit delay cells.
 * C54x MAC and MACSU accumulate the high and low halves separately. */
static int16_t filter_sample(DspRom6VoicePlayback *playback, int16_t sample)
{
    static const struct {
        int16_t feedback[2], forward[3];
        int intermediate_shift, output_shift;
    } sections[] = {
        {{ 4438, 11425}, {10880,   -191, -16473},  0,  0},
        {{-2554, -2258}, {17218, -28069,  28378},  0, -2},
        {{-9021,-20276}, { 7913,  17536,  13298},  1, -1},
        {{-13924,29857}, { 9358, -19130,  10062},  1,  7},
    };
    int64_t value = (int64_t)sample * 32768;
    for (unsigned i = 0; i < sizeof sections / sizeof sections[0]; ++i) {
        int32_t *delay = playback->filter_delay[i];
        value += (2 * ((int64_t)delay[0] * sections[i].feedback[0] +
                       (int64_t)delay[1] * sections[i].feedback[1])) >> 16;
        const int32_t next = (int32_t)filter_shift(value, sections[i].intermediate_shift);
        value = (2 * ((int64_t)delay[0] * sections[i].forward[0] +
                      (int64_t)delay[1] * sections[i].forward[1] +
                      (int64_t)next * sections[i].forward[2])) >> 16;
        value = filter_shift(value, sections[i].output_shift);
        delay[0] = delay[1];
        delay[1] = next;
    }
    const int64_t result = (value + 32768) >> 16;
    return result < INT16_MIN ? INT16_MIN : result > INT16_MAX ? INT16_MAX : (int16_t)result;
}

void dsp_rom6_voice_playback_window(DspRom6VoicePlayback *playback, const uint8_t *reply)
{
    const unsigned start = (reply[4] * 256u + reply[5]) * DSP_ROM6_VOICE_WINDOW_STEP;
    const unsigned length = (reply[6] * 256u + reply[7]) * DSP_ROM6_VOICE_WINDOW_STEP;
    if (!reply[2] && !reply[3] && start >= playback->recorded_origin &&
        start + length <= (unsigned)playback->recorded_origin + playback->recorded) {
        playback->start = (uint16_t)(start - playback->recorded_origin);
        playback->length = (uint16_t)length;
    }
}

static unsigned padded_length(const DspRom6VoicePlayback *playback)
{
    return (playback->length + GSM_FR_PCM_SAMPLES - 1u) / GSM_FR_PCM_SAMPLES * GSM_FR_PCM_SAMPLES;
}

void dsp_rom6_voice_playback_route(DspRom6VoicePlayback *playback,
                                   const DspRom6VoiceReplay *replay, bool enabled, uint64_t now)
{
    if (!enabled) {
        playback->next_sample = 0;
    } else if (!playback->next_sample && (replay->from_recording
                ? playback->cursor < padded_length(playback) : !replay->ended || replay->count)) {
        /* The first speech block enters a two-frame codec buffer. */
        /* TODO: Re-check route-to-first-sample latency against cycle-based
         * stock C54x while preserving the hardware codec sample period. */
        playback->next_sample = now - now % DSP_ROM6_VOICE_CODEC_PERIOD +
                                DSP_ROM6_VOICE_CODEC_PERIOD + 2u * SPEECH_FRAME_RTC;
    }
}

uint16_t dsp_rom6_voice_playback_sample(DspRom6VoicePlayback *playback,
                                        DspRom6VoiceReplay *replay, int16_t gain)
{
    const unsigned frame_offset = playback->cursor % GSM_FR_PCM_SAMPLES;
    if (!frame_offset && replay->from_recording) {
        int16_t input[GSM_FR_PCM_SAMPLES] = {0};
        const unsigned remaining = playback->length - playback->cursor;
        for (unsigned i = 0; i < GSM_FR_PCM_SAMPLES && i < remaining; ++i)
            input[i] = playback->recording[playback->start + playback->cursor + i];
        uint8_t frame[GSM_FR_FRAME_BYTES];
        (void)gsm_fr_encode(&playback->encoder, input, frame);
        (void)gsm_fr_decode(&playback->decoder, frame, playback->frame);
    } else if (!frame_offset && replay->count) {
        uint8_t frame[GSM_FR_FRAME_BYTES];
        dsp_rom6_voice_unpack_frame(replay->frames[replay->head], frame);
        (void)gsm_fr_decode(&playback->decoder, frame, playback->frame);
        replay->head = (uint8_t)((replay->head + 1u) % DSP_ROM6_VOICE_BUFFER_FRAMES);
        --replay->count;
    } else if (!frame_offset) {
        memset(playback->frame, 0, sizeof playback->frame);
    }
    const int32_t scaled = (gain * (int32_t)playback->frame[frame_offset]) >> 15;
    const int16_t filtered = filter_sample(playback, (int16_t)scaled);
    ++playback->cursor;
    if (!replay->from_recording)
        playback->cursor %= GSM_FR_PCM_SAMPLES;
    if (replay->from_recording ? playback->cursor < padded_length(playback) :
        !replay->ended || replay->count || playback->cursor)
        playback->next_sample += DSP_ROM6_VOICE_CODEC_PERIOD;
    else
        playback->next_sample = 0;
    return (uint16_t)(filtered >> 3);
}

bool dsp_rom6_voice_playback_valid(const DspRom6VoicePlayback *playback, const DspRom6VoiceReplay *replay)
{
    return (unsigned)playback->recorded_origin + playback->recorded <= DSP_ROM6_VOICE_MAX_SAMPLES &&
           (unsigned)playback->start + playback->length <= playback->recorded &&
           (replay->from_recording ? playback->cursor <= padded_length(playback) :
            playback->cursor < GSM_FR_PCM_SAMPLES) &&
           playback->next_sample % DSP_ROM6_VOICE_CODEC_PERIOD == 0 &&
           replay->written <= ROM6_VOICE_FULL_FRAME && replay->cadence < 3 &&
           replay->head < DSP_ROM6_VOICE_BUFFER_FRAMES && replay->count <= DSP_ROM6_VOICE_BUFFER_FRAMES &&
           (!replay->ended || !replay->request_due) &&
           playback->encoder.reflection_bank < 2 && gsm_fr_decoder_valid(&playback->decoder);
}
