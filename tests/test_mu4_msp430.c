/* NPM-5 v3.50 with a local R060/R061 Stereo Test volume. Drive only
 * public board contacts and the handset link, including link ACKs.
 * Elapsed times are host CPU seconds per emulated second of MU4 alone. */
#include "dsp/c54x/dsp54_accif.h"
#include "dsp/c54x/mu4/board.h"
#include "models/5510/mu4.h"
#include <assert.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

enum { MS = 13000, IDLE = 2100, INTERACT = 3100, PLAYING = 5000, UNPLUG = 6400 };

typedef struct {
    Dsp54Mu4Controller controller;
    uint64_t rtc;
    unsigned ms, seq, ack_at, ack_seq, keys[2], jacks[8], replies[16];
    unsigned expected_key, hz[2];
    unsigned samples, active, last_sample, plug_state, serial[2], line_frames;
    uint64_t trace;
    double energy[2], re[2], im[2];
    bool firmware, unplugged, busy;
} Session;

/* Compare the inline and threaded board at the same publication points.
 * Include sample times, both channels and the unmodified UART frames. */
static void observe(Session *s, uint64_t value)
{
    s->trace = (s->trace ^ value) * UINT64_C(1099511628211);
}

static void send(Session *s, const uint8_t *bytes, size_t length)
{
    uint8_t wire[2 * MU4_WIRE_WORDS] = {0};
    size_t pad = length + (length & 1u);
    assert(pad + 2 <= sizeof wire);
    for (size_t i = 0; i < length; ++i) {
        wire[i] = bytes[i];
        wire[pad + (i & 1)] ^= bytes[i];
    }
    assert(mu4_board_receive(s->controller.board, s->rtc, wire, pad + 2));
}

static void request(Session *s, const uint8_t *body, unsigned length)
{
    uint8_t frame[MU4_FBUS_APP_FRAME_MAX] = {0x1e, 0x28, 0, 0, 0, length + 4, 0x42, 0xd2};
    assert(length <= MU4_FBUS_APP_MAX);
    memcpy(frame + 8, body, length);
    frame[length + 8] = 1;
    s->seq = (s->seq + 1) & 7;
    frame[length + 9] = 0x40 | s->seq;
    if (s->firmware) {
        send(s, frame, length + 10);
    } else {
        uint8_t ack[MU4_FBUS_ACK_SIZE];
        assert(dsp54_mu4_controller_request(&s->controller, s->rtc, frame, length + 10, ack));
        assert(ack[3] == 0x7f && ack[7] == s->seq);
    }
}

static void receive(Session *s)
{
    Dsp54Mu4Controller *c = &s->controller;
    if (!c->count || c->reply_due > s->rtc)
        return;
    const uint16_t *w = c->reply;
    unsigned n = c->count;
    assert(w[0] == 0x1e00 && n == 4u + (w[2] + 1u) / 2u);
    uint16_t checksum = 0;
    observe(s, s->ms);
    for (unsigned i = 0; i < n; ++i) {
        checksum ^= w[i];
        observe(s, w[i]);
    }
    assert(!checksum);
    c->count = c->next = 0;
    c->processing = false;
    if (w[1] != 0x2800)
        return;
    assert(w[3] == 0xd242 && w[2] >= 6);
    if (s->firmware) {
        assert(!s->ack_at);
        s->ack_seq = (w[n - 2] >> ((w[2] & 1) * 8)) & 7;
        s->ack_at = s->ms + 5;
    }
    const unsigned id = w[4] >> 8, command = w[4] & 255;
    if (id && id < 16 && (w[5] >> 8) == 1)
        s->replies[id] = command;
    if (command == 1) {
        assert(w[2] == 9 && (w[6] >> 8) == s->expected_key && w[5] <= 0x100);
        assert(!s->keys[w[5] >> 8]);
        s->keys[w[5] >> 8] = s->ms;
    }
    if (command == 2 || command == 0x52) {
        assert(w[2] == 14 && (w[5] >> 8) == 1 && !(w[7] & 255));
        unsigned state = (w[6] >> 8) | ((w[6] & 255) << 1) | ((w[7] >> 8) << 2);
        assert(state < 8);
        if (command == 2 && state != s->plug_state)
            s->jacks[state] = s->ms;
        s->plug_state = state;
    }
}

static void serial(void *opaque, bool from_dsp, uint64_t rtc, uint64_t cycles,
                   uint16_t clkmd, const uint16_t *words, unsigned count)
{
    Session *s = opaque;
    observe(s, rtc);
    observe(s, cycles);
    observe(s, clkmd);
    observe(s, from_dsp);
    for (unsigned i = 0; i < count; ++i)
        observe(s, words[i]);
    if (words[0] == 0x7f) {
        assert(count == 2u + from_dsp);
        assert(s->serial[!from_dsp]); /* no apparent ACKs in the boot table */
        return;
    }
    assert(words[0] == 0x1e && words[2] == 0xaa && count == words[1] + 5u + from_dsp);
    if (!from_dsp) {
        /* PLUG_SCAN handles the 2A query entirely within U301. */
        assert(words[4] != 0x2a);
        if (words[4] == 0x47)
            assert(words[6] == 0);
    }
    ++s->serial[from_dsp];
}

static void line_input(void *opaque, int16_t pair[2])
{
    Session *s = opaque;
    assert(s->ms > UNPLUG + 500 && s->ms <= UNPLUG + 800);
    ++s->line_frames;
    pair[0] = 2000;
    pair[1] = -1000;
}

static void sample(void *opaque, uint64_t rtc, int16_t left, int16_t right)
{
    Session *s = opaque;
    observe(s, rtc);
    observe(s, ((uint32_t)(uint16_t)left << 16) | (uint16_t)right);
    if (!rtc || s->unplugged)
        assert(!left && !right);
    if (abs(left) > 100 && abs(right) > 100 && left != right) {
        if (!s->active)
            s->active = s->ms;
        s->last_sample = s->ms;
    }
    if (!s->active || s->samples >= MU4_AUDIO_SAMPLE_HZ)
        return;
    const double signal[2] = {left, right};
    double phase = 6.283185307179586 * s->samples++ / MU4_AUDIO_SAMPLE_HZ;
    for (unsigned i = 0; i < 2; ++i) {
        double angle = phase * s->hz[i];
        s->energy[i] += signal[i] * signal[i];
        s->re[i] += signal[i] * cos(angle);
        s->im[i] += signal[i] * sin(angle);
    }
}

/* Advance both boards to a common handset tick and finish the wire exchange
 * before applying an input. Firmware sends its own key and plug events. */
static void tick(Session *s, unsigned ms)
{
    Mu4Board *b = s->controller.board;
    s->rtc = ms * (uint64_t)MS;
    s->ms = ms;
    dsp54_mu4_controller_tick(&s->controller, s->rtc, false, 0);
    dsp54_mu4_controller_sync(&s->controller);
    assert(mu4_board_next_service(b) == s->rtc + MS);
    if (s->ack_at && ms == s->ack_at) {
        const uint8_t ack[] = {0x1e, 0x28, 0, 0x7f, 0, 2, 0, s->ack_seq};
        send(s, ack, sizeof ack);
        s->ack_at = 0;
    }
    receive(s);
}

#define COMMAND(...) do { \
        const uint8_t body[] = {__VA_ARGS__}; \
        request(s, body, sizeof body); \
    } while (0)

static void service(Session *s, unsigned ms)
{
    Mu4Board *b = s->controller.board;
    tick(s, ms);
    if (s->firmware && ms == 100) {
        const uint8_t registration[] = {0x1e, 0x28, 0, 0x7f, 0, 2, 0xd0, 0};
        send(s, registration, sizeof registration);
    }
    if (s->firmware && ms == 104) {
        const uint8_t ready[] = {0x1e, 0x28, 0, 0xd0, 0, 3, 5, 1, 0x40};
        send(s, ready, sizeof ready);
    }
    if (ms == (s->firmware ? 145u : 1000u)) {
        const uint8_t test[] = {3, 0x47, 2};
        request(s, test, sizeof test);
    }
    if (s->firmware && (ms == INTERACT || ms == INTERACT + 70))
        assert(mu4_board_key(b, 17, ms == INTERACT));
    switch (ms) {
    case 1950: COMMAND(4, 0x4f); break;
    case 3220: assert(mu4_board_set_jack(b, MU4_JACK_STEREO, true)); break;
    case 3500: COMMAND(5, 0x2a); break;
    case 3800: COMMAND(6, 0x3d, 6, 0, 0); break;
    case 4150: COMMAND(7, 0x2b, 1); break;
    case 4450: COMMAND(8, 0x30, 2, 1, 1, 0x0c); break;
    case 4800: COMMAND(9, 0x2c, 10, 4, 3); break;
    case UNPLUG:
        s->unplugged = true;
        assert(mu4_board_set_jack(b, MU4_JACK_STEREO, false));
        break;
    case UNPLUG + 100:
        /* Leave playback running in the busy-receiver test. */
        if (!s->busy)
            COMMAND(10, 0x30, 4, 1, 0, 0x0c);
        break;
    case UNPLUG + 200: assert(mu4_board_set_jack(b, MU4_JACK_MONO, true)); break;
    case UNPLUG + 400: assert(mu4_board_set_jack(b, MU4_JACK_LINE, true)); break;
    /* Keep the plug connected for 100 ms before selecting line-in. */
    case UNPLUG + 500:
        if (s->busy)
            COMMAND(11, 0x39, 0);
        else
            COMMAND(11, 0x42, 0);
        break;
    case UNPLUG + 600: assert(mu4_board_set_jack(b, MU4_JACK_MONO, false)); break;
    case UNPLUG + 800:
        /* The 6A result releases U602 while the cable is still in. */
        assert(mu4_board_input(b) == (s->busy ? MU4_LINE : MU4_DISCONNECTED));
        assert(mu4_board_set_jack(b, MU4_JACK_LINE, false));
        break;
    }
}

static void check_stereo(const Session *s)
{
    assert(s->samples == MU4_AUDIO_SAMPLE_HZ);
    for (unsigned i = 0; i < 2; ++i) {
        double power = s->re[i]*s->re[i] + s->im[i]*s->im[i];
        assert(2 * power > 0.85 * s->samples * s->energy[i]);
    }
}

static double elapsed(clock_t begin, clock_t end, unsigned duration)
{
    return 1000.0 * (end - begin) / CLOCKS_PER_SEC / duration;
}

static uint64_t exercise(const Mu4Firmware *images, const uint8_t *nand, size_t size,
                         bool worker, bool busy)
{
    Mu4Board *b = mu4_board_create_profile(&mu4_npm5, images, nand, size, MS * 1000);
    assert(b);
    Session s = {.firmware = mu4_board_has_u301(b), .busy = busy,
                 .expected_key = 17, .hz = {330, 550}};
    dsp54_mu4_controller_bind(&s.controller, b);
    mu4_board_set_audio_sink(b, sample, &s);
    mu4_board_set_serial_sink(b, serial, &s);
    mu4_board_set_line_source(b, line_input, &s);
#ifdef DCT3_MU4_WORKER
    if (worker)
        assert(mu4_board_start_worker(b));
#else
    assert(!worker);
#endif
    clock_t begin = clock(), init = 0, idle = 0, play = 0, end = 0;
    for (unsigned ms = 1; ms <= UNPLUG + 1000; ++ms) {
        service(&s, ms);
        if (ms == IDLE) init = clock();
        if (ms == INTERACT) idle = clock();
        if (ms == PLAYING) play = clock();
        if (ms == UNPLUG) end = clock();
    }
    const char *mode = busy ? "busy" : worker ? "worker" : images->maskrom ? "mask"
                       : s.firmware ? "serial" : "hle";
    printf("MU4 %s CPU s/s boot=%.5f idle=%.5f playing=%.5f first_audio=%ums stereo=%ums",
           mode, elapsed(begin, init, IDLE), elapsed(init, idle, INTERACT - IDLE),
           elapsed(play, end, UNPLUG - PLAYING), s.active, s.jacks[2] - 3220);
    if (s.firmware) {
        Mu4U301Status state;
        assert(mu4_board_u301_status(b, &state));
        printf(" down=%ums up=%ums instructions=%" PRIu64 " irq=%" PRIu64 " overruns=%u",
               s.keys[1] - INTERACT, s.keys[0] - INTERACT - 70,
               state.instructions, state.interrupts, state.overruns);
        assert(!state.overruns && !state.resets && !state.failed && state.released);
        assert(state.to_dsp > 528 && state.from_dsp);
        assert(s.keys[1] >= INTERACT && s.keys[1] < INTERACT + 70);
        assert(s.keys[0] >= INTERACT + 70 && s.keys[0] < 3220);
    }
    puts("");
    printf("MU4 %s replies", mode);
    for (unsigned i = 3; i <= (busy ? 9u : 11u); ++i)
        printf(" %02x", s.replies[i]);
    printf(" jacks %u %u %u %u %u frames %u last %u\n", s.jacks[2], s.jacks[1],
           s.jacks[5], s.jacks[4], s.jacks[0], s.samples, s.last_sample);
    fflush(stdout);
    const unsigned expected[] = {0x6f, 0x77, 0x52, 0x65, 0x53, 0x58, 0x54};
    assert(!memcmp(s.replies + 3, expected, sizeof expected));
    assert(s.jacks[2] >= 3240 && s.jacks[2] < 3270 && s.jacks[1] && s.jacks[5] && s.jacks[4]);
    assert(s.jacks[0] > UNPLUG + 800 && s.plug_state == 0);
    assert(s.active && s.active < PLAYING && s.last_sample >= UNPLUG - 2);
    printf("MU4 %s line-in %u frames, trace %016" PRIx64 "\n", mode, s.line_frames, s.trace);
    if (busy) {
        assert(s.line_frames > MU4_AUDIO_SAMPLE_HZ / 4);
    } else {
        assert(s.replies[10] == 0x58 && s.replies[11] == 0x6a);
        assert(s.line_frames && s.line_frames < MU4_AUDIO_SAMPLE_HZ / 4);
    }
    assert(s.serial[0] >= 6 && s.serial[1] >= 5);
    check_stereo(&s);
    mu4_board_destroy(b);
    return s.trace;
}

/* Start from the same handset requests as the player, through 4F. */
static Mu4Board *start(Session *s, const Mu4Firmware *images, const uint8_t *nand, size_t size)
{
    Mu4Board *b = mu4_board_create_profile(&mu4_npm5, images, nand, size, MS * 1000);
    assert(b);
    s->firmware = mu4_board_has_u301(b);
    dsp54_mu4_controller_bind(&s->controller, b);
    for (unsigned ms = 1; ms <= 3000; ++ms)
        service(s, ms);
    assert(s->replies[3] == 0x6f && s->replies[4] == 0x77);
    return b;
}

static void edge(Session *s, unsigned key, bool down)
{
    /* Three matrix positions have no assigned key in NPM-5 v3.50.
     * Drive them as well. The actual scanner reports neither edge. */
    const bool fitted = key != 47 && key != 48 && key != 55;
    s->expected_key = key;
    s->keys[0] = s->keys[1] = 0;
    assert(mu4_board_key(s->controller.board, key, down));
    for (unsigned end = s->ms + 100; s->ms < end; )
        tick(s, s->ms + 1);
    assert(!s->keys[!down] && !!s->keys[down] == fitted);
}

static void keyboard(const Mu4Firmware *images, const uint8_t *nand, size_t size)
{
    Session s = {0};
    Mu4Board *b = start(&s, images, nand, size);
    assert(s.firmware);
    for (unsigned key = 1; key <= MU4_KEY_CONTACTS; ++key) {
        edge(&s, key, true);
        edge(&s, key, false);
    }
    /* Shift remains closed while the second contact changes. */
    edge(&s, 49, true);
    edge(&s, 17, true);
    edge(&s, 17, false);
    edge(&s, 49, false);
    Mu4U301Status state;
    assert(mu4_board_u301_status(b, &state));
    assert(!state.resets && !state.failed && !state.overruns);
    puts("MU4 U301 scanned 53 keys, three unused contacts and Shift chord");
    mu4_board_destroy(b);
}

static void calibration(void *opaque, int16_t pair[2])
{
    Session *s = opaque;
    double phase = 6.283185307179586 * (s->line_frames++ % MU4_AUDIO_SAMPLE_HZ) / MU4_AUDIO_SAMPLE_HZ;
    pair[0] = (int16_t)(11000 * sin(phase * s->hz[0]));
    pair[1] = (int16_t)(7750 * sin(phase * s->hz[1]));
}

static Mu4Board *begin_recording(Session *s, const Mu4Firmware *images,
                                 const uint8_t *nand, size_t size)
{
    Mu4Board *b = start(s, images, nand, size);
    mu4_board_set_audio_sink(b, sample, s);
    mu4_board_set_line_source(b, calibration, s);
    /* Menu 8-3. Connect the two plugs before asking U301 to switch
     * sources. U101 then assigns transmit to DMA2 and receive to DMA3. */
    for (unsigned ms = 3001; ms <= UNPLUG; ++ms) {
        tick(s, ms);
        switch (ms) {
        case 3120: assert(mu4_board_set_jack(b, MU4_JACK_STEREO, true)); break;
        case 3300: assert(mu4_board_set_jack(b, MU4_JACK_LINE, true)); break;
        case 3560: COMMAND(5, 0x2a); break;
        case 3720: COMMAND(6, 0x3d, 6, 0, 0); break;
        case 4200: COMMAND(7, 0x2b, 1); break;
        case 4230: COMMAND(8, 0x39, 3, 0x40, 1, 0); break;
        case 4340: COMMAND(9, 0x36, 5, 0, 0, 0, 0x0c); break;
        }
    }
    assert(s->plug_state == 6 && mu4_board_input(b) == MU4_LINE);
    assert(s->replies[8] == 0x61 && s->replies[9] == 0x5e);
    assert(s->line_frames > 2 * MU4_AUDIO_SAMPLE_HZ);
    check_stereo(s);
    return b;
}

static void recorder(const Mu4Firmware *images, const uint8_t *nand, size_t size)
{
    Session session = {.hz = {426, 787}}, *s = &session;
    Mu4Board *b = begin_recording(s, images, nand, size);
    const unsigned frames = s->line_frames;
    assert(mu4_board_set_jack(b, MU4_JACK_LINE, false));
    for (unsigned ms = UNPLUG + 1; ms <= UNPLUG + 200; ++ms)
        tick(s, ms);
    assert(s->line_frames == frames && s->plug_state == 2);
    assert(s->last_sample >= UNPLUG - 2 && s->last_sample < UNPLUG + 100);
    printf("MU4 %s monitored 426/787 Hz from line-in and stopped on unplug\n",
           s->firmware ? "U301" : "HLE");
    mu4_board_destroy(b);
}

/* Start with an empty music directory so the recording becomes track 1.
 * Stop, name the track and leave the recorder through the handset link.
 * Reopen the resulting NAND on a fresh board with no line source at all. */
static void saved_recording(const Mu4Firmware *images, const uint8_t *nand, size_t size)
{
    Session rec = {.hz = {426, 787}}, *s = &rec;
    Mu4Board *b = begin_recording(s, images, nand, size);
    for (unsigned ms = UNPLUG + 1; ms <= 19200; ++ms) {
        tick(s, ms);
        switch (ms) {
        case 12380: COMMAND(10, 0x36, 4, 0, 0, 0, 0x0c); break;
        case 13390: COMMAND(11, 0x39, 1, 0x40, 1, 0); break;
        case 13800: COMMAND(12, 0x36, 7, 0, 2, '4', '5', 3, '1', '2', '3', 0x0c); break;
        case 18400: COMMAND(13, 0x2b, 2); break;
        case 18500: COMMAND(14, 0x3d, 6, 0, 0); break;
        case 18800: assert(mu4_board_set_jack(b, MU4_JACK_LINE, false)); break;
        }
    }
    const unsigned expected[] = {0x5e, 0x61, 0x5e, 0x53, 0x65};
    assert(!memcmp(s->replies + 10, expected, sizeof expected));
    assert(s->plug_state == 2 && mu4_board_nand_dirty(b));
    size_t length = mu4_board_nand_size(b);
    uint8_t *saved = malloc(length);
    assert(saved && mu4_board_nand_save(b, saved, length));
    mu4_board_destroy(b);

    Session play = {.hz = {426, 787}, .expected_key = 17};
    b = start(&play, images, saved, length);
    free(saved);
    mu4_board_set_audio_sink(b, sample, &play);
    for (unsigned ms = 3001; ms < UNPLUG; ++ms)
        service(&play, ms);
    assert(play.replies[8] == 0x58 && play.plug_state == 2);
    check_stereo(&play);
    printf("MU4 %s replayed the saved 426/787 Hz recording after a cold boot\n",
           play.firmware ? "U301" : "HLE");
    mu4_board_destroy(b);
}
#undef COMMAND

static uint8_t *load(const char *path, size_t *length)
{
    FILE *fp = fopen(path, "rb");
    assert(fp && !fseek(fp, 0, SEEK_END));
    long size = ftell(fp);
    assert(size > 0 && !fseek(fp, 0, SEEK_SET));
    uint8_t *data = malloc(size);
    assert(data && fread(data, 1, size, fp) == (size_t)size && !fclose(fp));
    *length = size;
    return data;
}

int main(int argc, char **argv)
{
    assert(argc >= 4 && argc <= 6);
    setvbuf(stdout, NULL, _IONBF, 0);
    Mu4Firmware images = {0};
    size_t size;
    uint8_t *nand = load(argv[2], &size);
    size_t factory_size = 0;
    uint8_t *factory = argc == 6 ? load(argv[5], &factory_size) : NULL;
    images.resident = load(argv[1], &images.resident_size);
    exercise(&images, nand, size, false, false);
    recorder(&images, nand, size);
    if (factory)
        saved_recording(&images, factory, factory_size);
    images.u301 = load(argv[3], &images.u301_size);
    exercise(&images, nand, size, false, true);
    uint64_t trace = exercise(&images, nand, size, false, false);
    if (argc >= 5 && argv[4][0]) {
        images.maskrom = load(argv[4], &images.maskrom_size);
        trace = exercise(&images, nand, size, false, false);
    }
#ifdef DCT3_MU4_WORKER
    assert(exercise(&images, nand, size, true, false) == trace);
#else
    (void)trace;
#endif
    keyboard(&images, nand, size);
    recorder(&images, nand, size);
    if (factory)
        saved_recording(&images, factory, factory_size);
    free(factory);
    free((void *)images.maskrom);
    free((void *)images.u301);
    free((void *)images.resident);
    free(nand);
    return 0;
}
