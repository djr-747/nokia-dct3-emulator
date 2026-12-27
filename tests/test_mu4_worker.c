/* Interleave the same NPM-5 v3.50 controls with inline and asynchronous
 * board execution. Compare the U101 serial stream, U301 FBUS replies,
 * stereo samples, NAND contents and clock boundaries independently. */
#include "dsp/c54x/dsp54_accif.h"
#include "dsp/c54x/mu4/board.h"

#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint64_t serial, pcm, fbus, deadlines, nand;
    uint64_t last_cycle, sample_times;
    unsigned replies, samples, frames, signal;
    unsigned phone, fades, completions, fade_down, fade_up;
} Result;

static uint64_t add(uint64_t sum, uint64_t value)
{
    return (sum ^ value) * UINT64_C(1099511628211);
}

static void audio(void *opaque, uint64_t cycle, int16_t left, int16_t right)
{
    Result *r = opaque;
    if (cycle) {
        assert(cycle > r->last_cycle);
        r->last_cycle = cycle;
    } else {
        assert(!left && !right);
    }
    r->sample_times = add(r->sample_times, cycle);
    ++r->samples;
    r->signal += left != right;
    r->phone += left == right && abs(left) > 100;
    r->pcm = add(add(r->pcm, (uint16_t)left), (uint16_t)right);
}

static void serial(void *opaque, bool from_dsp, uint64_t rtc, uint64_t cycles,
                   uint16_t clkmd, const uint16_t *words, unsigned count)
{
    Result *r = opaque;
    ++r->frames;
    if (count == (from_dsp ? 11u : 10u) && words[0] == 0x1e && (words[3] & 0x7f) == 16) {
        if (!from_dsp && words[4] == 0x2c) {
            assert(words[3] == (r->fades ? 0x90 : 16));
            assert(words[5] == 6 && words[6] == 4 && words[7] == 2);
            ++r->fades;
        }
        if (from_dsp && words[4] == 0x54 && words[5] == 1 && words[6] == 6) {
            assert(words[3] == 0x90);
            ++r->completions;
        }
    }
    r->serial = add(add(add(add(r->serial, from_dsp), rtc), cycles), clkmd);
    for (unsigned i = 0; i < count; ++i)
        r->serial = add(r->serial, words[i]);
}

static void step(Dsp54Mu4Controller *c, Result *r, uint64_t *now, uint64_t end)
{
    while (*now < end) {
        const uint64_t service = mu4_board_next_service(c->board);
        uint64_t due = service;
        if (c->count && c->reply_due < due)
            due = c->reply_due;
        assert(due > *now);
        *now = due > end ? end : due;
        r->deadlines = add(r->deadlines, *now);
        dsp54_mu4_controller_tick(c, *now, false, 0);
        if (*now == service)
            assert(mu4_board_next_service(c->board) == service + 13000u);
        if (c->count && c->reply_due <= *now) {
            dsp54_mu4_controller_sync(c);
            assert(c->reply_due == *now);
            /* The interrupted fade has a new ID on McBSP but still
             * completes the handset's original FBUS transaction. */
            if (c->count == 9 && c->reply[4] == 0x0a54 && c->reply[5] == 0x0100)
                ++r->fade_down;
            if (c->count == 9 && c->reply[4] == 0x1054 && c->reply[5] == 0x0106)
                ++r->fade_up;
            r->fbus = add(r->fbus, c->reply_due);
            for (unsigned i = 0; i < c->count; ++i)
                r->fbus = add(r->fbus, c->reply[i]);
            ++r->replies;
            c->count = 0;
            c->reply_due = 0;
        }
    }
}

static void phone_tone(Dsp54Mu4Controller *c, Result *r, uint64_t *now, uint64_t start)
{
    /* Exercise the separate 8 kHz XEAR input while U101's codec runs
     * at 44.1 kHz. Each edge is delivered at the same guest RTC
     * whether U101 has already retired its previous grant or not. */
    for (unsigned i = 0; i < 4000; ++i) {
        const uint64_t edge = start + 1625u * i;
        step(c, r, now, edge);
        mu4_board_xear(c->board, edge, i & 4u ? 4000 : -4000);
    }
    step(c, r, now, start + 6600000u);
    dsp54_mu4_controller_sync(c);
}

static Result play(Mu4Board *board, bool threaded)
{
    assert(board);
    Result r = {0};
    Dsp54Mu4Controller c;
    dsp54_mu4_controller_bind(&c, board);
    mu4_board_set_audio_sink(board, audio, &r);
    mu4_board_set_serial_sink(board, serial, &r);
    if (threaded)
        assert(mu4_board_start_worker(board));
    /* Publication follows guest time even if the worker has already
     * finished. The serial peer must see a joined board at startup. */
    uint64_t now = mu4_board_next_service(board);
    assert(now > 0 && now < MU4_REGISTRATION_RTC);
    dsp54_mu4_controller_tick(&c, now, false, MU4_REGISTRATION_RTC);
    assert((mu4_board_pins(board)->issued_due != 0) == threaded);
    step(&c, &r, &now, MU4_REGISTRATION_RTC - 1);
    now = MU4_REGISTRATION_RTC;
    dsp54_mu4_controller_tick(&c, now, false, now);
    assert(!mu4_board_pins(board)->issued_due);

#define SEND(tick, ...) do { \
        const uint8_t payload[] = {__VA_ARGS__}; \
        step(&c, &r, &now, tick); \
        uint8_t ack[MU4_FBUS_ACK_SIZE]; \
        uint8_t frame[10 + sizeof payload] = {0x1e, 0x28, 0, 0, 0, 4 + sizeof payload, 0x42, 0xd2}; \
        memcpy(frame + 8, payload, sizeof payload); \
        frame[sizeof frame - 2] = 1; \
        frame[sizeof frame - 1] = 0x40 | (payload[0] & 7u); \
        assert(dsp54_mu4_controller_request(&c, now, frame, sizeof frame, ack)); \
    } while (0)
    SEND(34542864, 3, 0x47, 2);
    SEND(36940608, 4, 0x4f);
    step(&c, &r, &now, 200000000);
    assert(dsp54_mu4_controller_set_stereo(&c, true));
    assert(c.ready);
    SEND(215500607, 5, 0x2a);
    SEND(217785122, 6, 0x3d, 6, 0, 0);
    SEND(278622864, 7, 0x2b, 1);
    SEND(280245122, 8, 0x30, 2, 1, 1, 0x0c);
    SEND(285045125, 9, 0x2c, 10, 4, 3);
    step(&c, &r, &now, 307945357);
    dsp54_mu4_controller_sync(&c);
    assert(r.signal > 36000);
    /* Stock NPM-5 fades out, pauses, selects the phone input, then
     * switches back to music and requests an absolute fade up. */
    SEND(432014000, 10, 0x2c, 0, 4, 2);
    SEND(447262000, 11, 0x30, 3, 1, 0, 0x0c);
    SEND(449479000, 12, 0x2b, 0);
    step(&c, &r, &now, 490000000);
    dsp54_mu4_controller_sync(&c);
    const unsigned before = r.phone;
    phone_tone(&c, &r, &now, 490000000);
    assert(r.phone > before + 20000);
    const unsigned plugged = r.phone;
    assert(dsp54_mu4_controller_set_stereo(&c, false));
    phone_tone(&c, &r, &now, 500000000);
    assert(r.phone == plugged);
    assert(dsp54_mu4_controller_set_stereo(&c, true));
    phone_tone(&c, &r, &now, 510000000);
    assert(r.phone > plugged + 20000);
    const unsigned paused = r.signal;
    SEND(694203000, 13, 0x2b, 1);
    SEND(695839000, 14, 0x30, 2, 0, 0, 0x0c);
    SEND(698116000, 15, 0x30, 0x10, 1, 0, 0);
    SEND(700389000, 16, 0x2c, 6, 4, 2);
    step(&c, &r, &now, 765000000);
    dsp54_mu4_controller_sync(&c);
    assert(r.fades == 2 && r.completions == 1);
    assert(r.fade_down == 1 && r.fade_up == 1);
    assert(r.signal > paused + 36000);
    assert(dsp54_mu4_controller_set_stereo(&c, false));
    SEND(766000000, 17, 0x30, 4, 1, 0, 0x0c);
#undef SEND
    step(&c, &r, &now, 779000000);
    dsp54_mu4_controller_tick(&c, now, true, 0);
    assert(r.replies > 6 && r.frames > 10);
    /* A warm baseband reset retains the music board but starts a new
     * FBUS session. A late publication must not resurrect the old one. */
    assert(c.ready);
    dsp54_mu4_controller_tick(&c, mu4_board_next_service(board), false, 0);
    dsp54_mu4_controller_bind(&c, board);
    dsp54_mu4_controller_sync(&c);
    assert(c.board == board && c.sequence == 1 && !c.ready && !c.count);
    /* Stop with work still queued, as happens when the GUI closes. */
    dsp54_mu4_controller_tick(&c, mu4_board_next_service(board), false, 0);
    mu4_board_stop_worker(board);
    size_t size = mu4_board_nand_size(board);
    uint8_t *nand = malloc(size);
    assert(nand && mu4_board_nand_save(board, nand, size));
    for (size_t i = 0; i < size; ++i)
        r.nand = add(r.nand, nand[i]);
    free(nand);
    mu4_board_destroy(board);
    printf("%s: %u phone samples, %u fades, %u completions, %u frames, %u replies, %u samples, %016" PRIx64 " %016" PRIx64
           " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n",
           threaded ? "worker" : "inline", r.phone, r.fades, r.completions, r.frames, r.replies, r.samples,
           r.serial, r.fbus, r.pcm, r.deadlines, r.nand);
    return r;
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
    assert(argc == 3);
    size_t resident_size, nand_size;
    uint8_t *resident = read_image(argv[1], &resident_size);
    uint8_t *nand = read_image(argv[2], &nand_size);
    Result a = play(mu4_board_create(resident, resident_size, nand, nand_size, 13000000), false);
    Result b = play(mu4_board_create(resident, resident_size, nand, nand_size, 13000000), true);
    free(nand);
    free(resident);
    assert(a.pcm == b.pcm && a.samples == b.samples && a.signal == b.signal);
    assert(a.last_cycle && a.last_cycle == b.last_cycle && a.sample_times == b.sample_times);
    assert(a.phone == b.phone && a.fades == b.fades);
    assert(a.frames == b.frames && a.serial == b.serial);
    assert(a.replies == b.replies && a.fbus == b.fbus);
    assert(a.deadlines == b.deadlines && a.nand == b.nand);
    return 0;
}
