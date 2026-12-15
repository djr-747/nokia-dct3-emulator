/* Nokia 5510 NPM-5 v3.50. Exercise the stock R060/R061 resident with
 * factory NAND or play a temporary, locally generated Stereo Test volume. */
#include "dsp/c54x/mu4/board.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    double re, im, energy;
} Tone;

typedef struct {
    unsigned listed, played, volume, stopped, stop_frames, stop_acks;
    unsigned frames;
    Tone left, right;
    uint64_t first_title, next_title;
    uint16_t stop[MU4_MCBSP_FRAME_WORDS];
    bool audio;
} Playback;

static void serial(void *opaque, bool from_dsp, uint64_t rtc, uint64_t cycles,
                   uint16_t clkmd, const uint16_t *words, unsigned count)
{
    Playback *state = opaque;
    (void)rtc;
    (void)cycles;
    (void)clkmd;
    if (!from_dsp && count == 12 && words[3] == 10 && words[4] == 0x30 && words[5] == 4) {
        if (state->stop_frames++)
            assert(!memcmp(state->stop, words, count * sizeof *words));
        else
            memcpy(state->stop, words, count * sizeof *words);
    } else if (from_dsp && state->stop_frames && count == 3 &&
               words[0] == 0x7f && words[1] == state->stop[9]) {
        ++state->stop_acks;
    }
}

static void project(Tone *tone, double value, double phase)
{
    tone->re += value * cos(phase);
    tone->im += value * sin(phase);
    tone->energy += value * value;
}

static double tone_fraction(Tone tone)
{
    assert(tone.energy > 0);
    return 2 * (tone.re * tone.re + tone.im * tone.im) / (MU4_AUDIO_SAMPLE_HZ * tone.energy);
}

static void audio(void *opaque, uint64_t cycle, int16_t left, int16_t right)
{
    if (!cycle) assert(!left && !right);
    Playback *state = opaque;
    if (abs(left) > 100 && abs(right) > 100 && left != right)
        state->audio = true;
    /* mu4_demo.py encodes 330 Hz left and 550 Hz right. Project one
     * second of actual headphone output onto those two frequencies. */
    if (state->played && state->audio && state->frames < MU4_AUDIO_SAMPLE_HZ) {
        double phase = 6.283185307179586 * state->frames++ / MU4_AUDIO_SAMPLE_HZ;
        project(&state->left, left, phase * 330);
        project(&state->right, right, phase * 550);
    }
}

static void advance(Mu4Board *board, Playback *state, uint64_t *now, uint64_t until)
{
    while (*now < until) {
        *now += until - *now > 13000 ? 13000 : until - *now;
        assert(mu4_board_advance(board, *now));
        Mu4Packet packet;
        while (mu4_board_take_packet(board, &packet)) {
            if (packet.mode_accepted || packet.length < 4)
                continue;
            const uint16_t *p = packet.words;
            if (!p[0] && p[1] == 3 && p[2] == 1 && p[3] == 1) {
                if (!state->first_title)
                    state->first_title = *now;
                else if (!state->next_title)
                    state->next_title = *now;
            }
            if (p[0] == 6 && p[1] == 0x65) {
                /* 3D requests the first page of the Track list. A count
                 * alone still gives the handset an empty highlighted row. */
                static const char title[] = "Stereo Test";
                assert(packet.length >= 8);
                assert(p[2] == 1 && p[3] == 6 && p[5] == 1 && p[6] == 1);
                /* R061 includes the NUL. R060 ends at the last letter. */
                assert(p[7] == sizeof title || p[7] == sizeof title - 1);
                assert(packet.length > 8 + p[7]);
                for (unsigned i = 0; i < p[7]; ++i)
                    assert(p[8 + i] == (uint8_t)title[i]);
                assert(p[8 + p[7]] == 1);
                ++state->listed;
            }
            if (p[0] == 8 && p[1] == 0x58 && p[2] == 1 && p[3] == 2)
                ++state->played;
            if (p[0] == 9 && p[1] == 0x54 && p[2] == 1 && p[3] == 10)
                ++state->volume;
            if (p[0] == 10 && p[1] == 0x58 && p[2] == 1 && p[3] == 4)
                ++state->stopped;
        }
    }
}

static void count_frames(void *opaque, uint64_t cycle, int16_t left, int16_t right)
{
    assert(!cycle && !left && !right);
    ++*(unsigned *)opaque;
}

/* The resident loads the player from NAND before it can answer this
 * request. Check the DSP reply on the public handset link. */
static void check_resident(Mu4Board *board)
{
    const uint8_t request[] = { 3, 0x47, 2 };
    unsigned frames = 0, initial = 0;
    mu4_board_set_audio_sink(board, count_frames, &frames);
    for (unsigned ms = 1; ms <= 1500; ++ms) {
        uint64_t tick = ms * 13000u;
        assert(mu4_board_advance(board, tick));
        if (ms == 800) {
            assert(frames);
            initial = frames;
            assert(mu4_board_submit(board, tick, request, sizeof request));
        }
        Mu4Packet packet;
        while (mu4_board_take_packet(board, &packet)) {
            if (!packet.mode_accepted && packet.length == 9 &&
                packet.words[0] == request[0] && packet.words[1] == 0x6f) {
                assert(ms > 800 && packet.words[2] == 1 && packet.words[3] == 5);
                /* Endpoints may each fall between two stereo frames. */
                unsigned expected = (ms - 800) * MU4_AUDIO_SAMPLE_HZ / 1000;
                unsigned elapsed = frames - initial;
                assert(elapsed + 1 >= expected && elapsed <= expected + 1);
                printf("MU4 resident replied at %u ms, %u frames during request\n", ms, elapsed);
                mu4_board_set_audio_sink(board, NULL, NULL);
                return;
            }
        }
    }
    assert(0 && "no MU4 resident response");
}

static uint8_t *read_image(const char *path, size_t *size)
{
    FILE *file = fopen(path, "rb");
    assert(file && !fseek(file, 0, SEEK_END));
    long length = ftell(file);
    assert(length > 0 && !fseek(file, 0, SEEK_SET));
    *size = (size_t)length;
    uint8_t *data = malloc(*size);
    assert(data && fread(data, 1, *size, file) == *size);
    assert(!fclose(file));
    return data;
}

int main(int argc, char **argv)
{
    const bool quick = argc == 4 && !strcmp(argv[3], "--stereo");
    assert(argc == 3 || quick || (argc == 4 && !strcmp(argv[3], "--resident")));
    size_t resident_size, nand_size;
    uint8_t *resident = read_image(argv[1], &resident_size);
    uint8_t *nand = read_image(argv[2], &nand_size);
    Mu4Board *board = mu4_board_create(resident, resident_size, nand, nand_size, 13000000);
    free(resident);
    free(nand);
    assert(board);
    if (argc == 4 && !quick) {
        check_resident(board);
        mu4_board_destroy(board);
        return 0;
    }
    Playback state = {0};
    uint64_t now = 0;
    mu4_board_set_serial_sink(board, serial, &state);
    mu4_board_set_audio_sink(board, audio, &state);
#define SEND(tick, ...) do { \
        const uint8_t payload[] = {__VA_ARGS__}; \
        advance(board, &state, &now, tick); \
        assert(mu4_board_submit(board, now, payload, sizeof payload)); \
    } while (0)
    /* Short intervals for the audio check. Preserve the original
     * handset timestamps for the track loop and unplug replay. */
    SEND(quick ? 13000000 : 34542864, 3, 0x47, 2);
    SEND(quick ? 17290000 : 36940608, 4, 0x4f);
    advance(board, &state, &now, quick ? 26000000 : 200000000);
    mu4_board_set_stereo(board, true);
    SEND(quick ? 28600000 : 215500607, 5, 0x2a);
    SEND(quick ? 31200000 : 217785122, 6, 0x3d, 6, 0, 0);
    SEND(quick ? 39000000 : 278622864, 7, 0x2b, 1);
    assert(state.listed == 1);
    SEND(quick ? 40820000 : 280245122, 8, 0x30, 2, 1, 1, 0x0c);
    SEND(quick ? 45500000 : 285045125, 9, 0x2c, 10, 4, 3);
    /* Unplug near a track loop. R061 may read the entire request but
     * omit its ACK during this interval. No reply is injected here. */
    advance(board, &state, &now, quick ? 65000000 : 340545000);
    assert(state.played == 1 && state.volume == 1 && state.audio);
    assert(state.frames == MU4_AUDIO_SAMPLE_HZ);
    double left = tone_fraction(state.left), right = tone_fraction(state.right);
    assert(left > 0.85 && right > 0.85);
    printf("MU4 stereo energy at 330 Hz left %.1f%%, 550 Hz right %.1f%%\n",
           100 * left, 100 * right);
    if (quick) {
        mu4_board_destroy(board);
        return 0;
    }
    /* The two-second file spans two clusters. A broken FAT link repeats
     * the title after only the first 16 KiB. */
    assert(state.first_title && state.next_title >= state.first_title + 2 * 13000000u);
    mu4_board_set_stereo(board, false);
    state.audio = false;
    SEND(340845000, 10, 0x30, 4, 1, 0, 0x0c);
#undef SEND
    advance(board, &state, &now, 352845000);
    mu4_board_destroy(board);
    assert(!state.audio && state.stopped == 1 && state.stop_acks == 1);
    assert(state.stop_frames >= 1 && state.stop_frames <= 3);
    printf("MU4 playback, volume and unplug passed (%u Stop frames, one ACK, one reply)\n",
           state.stop_frames);
    return 0;
}
