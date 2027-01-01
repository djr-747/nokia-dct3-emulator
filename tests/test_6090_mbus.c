/* Standalone MBUS peer checks. Optional arguments name private WIRE
 * captures. Their radio frames are the inputs and every handset reply
 * must match the saved bytes, including sequence and checksum. */
#include "hw/mbus/mbus.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    MbusState bus;
    uint8_t fiq;
    uint64_t now;
} Bench;

static void radio(Bench *b, const uint8_t *p, unsigned n)
{
    mbus_ctrl_write(&b->bus, 0x20, &b->fiq);
    for (unsigned i = 0; i < n; ++i) {
        mbus_tx_latch(&b->bus, p[i], b->now, &b->fiq);
        b->now += MBUS_CHAR_9600_RTC;
        mbus_tick(&b->bus, b->now, &b->fiq, false);
        assert(!rte2hj_tick(&b->bus, b->now, &b->fiq, true));
        assert(rte2hj_snapshot_valid(&b->bus.handset));
    }
    mbus_ctrl_write(&b->bus, 0x40, &b->fiq);
}

static unsigned response(Bench *b, uint8_t *out)
{
    const uint32_t before = b->bus.handset.sent;
    unsigned n = 0;
    while (b->bus.handset.sent == before) {
        assert(n < RTE2HJ_PACKET && b->bus.deadline_cyc > b->now);
        if (n)
            assert(b->bus.deadline_cyc == b->now + MBUS_CHAR_9600_RTC);
        b->now = b->bus.deadline_cyc;
        mbus_tick(&b->bus, b->now, &b->fiq, false);
        assert(rte2hj_tick(&b->bus, b->now, &b->fiq, false));
        assert((b->fiq & 4) && mbus_rx_count(&b->bus) == 1);
        out[n++] = mbus_rx_pop(&b->bus, &b->fiq);
        assert(rte2hj_snapshot_valid(&b->bus.handset));
    }
    return n;
}

static const uint8_t beacon[] = {0x1f,0xff,0,0xd0,0,1,1,1,0x31};
static const uint8_t confirm[] = {0x1f,0x34,0,0xd0,0,1,5,2,0xfd};

static void unit(void)
{
    Bench b = {0};
    uint8_t reply[RTE2HJ_PACKET];
    uint8_t clear[] = {0x1f,0x34,0,0x0d,0,8,0x36,0x0c,0,0x74,0,0,84,48,7,3};
    radio(&b, confirm, sizeof confirm);
    assert(b.bus.handset.phase == RTE2HJ_OFF && !b.bus.deadline_cyc);
    radio(&b, (const uint8_t[]){0x1f,0x34,0,0x0d,0xff,0xff}, 6);
    radio(&b, beacon, 3);
    b.now = b.bus.deadline_cyc;
    mbus_tick(&b.bus, b.now, &b.fiq, false);
    assert(!rte2hj_tick(&b.bus, b.now, &b.fiq, false));
    assert(b.bus.handset.bad == 2 && !b.bus.deadline_cyc);
    radio(&b, beacon, sizeof beacon);
    assert(b.bus.deadline_cyc == b.now + 1250000);
    uint64_t wake = b.bus.deadline_cyc;
    radio(&b, beacon, sizeof beacon);
    assert(b.bus.deadline_cyc == wake);
    assert(response(&b, reply) == 9 && reply[6] == 4 && reply[8] == 0xff);
    radio(&b, confirm, sizeof confirm);
    assert(response(&b, reply) == 12 && reply[3] == 0x39 && reply[10] == 2);
    clear[15] ^= 1;
    radio(&b, clear, sizeof clear);
    assert(b.bus.handset.bad == 3 && !b.bus.handset.displays && !b.bus.deadline_cyc);
    clear[15] ^= 1;
    b.bus.handset.service_tap = true;
    radio(&b, clear, sizeof clear);
    assert(b.bus.handset.display_len == 8 && b.bus.handset.displays == 1);
    MbusServicePeer tool = {0};
    for (unsigned i = 0; i < sizeof clear; ++i)
        assert(mbus_service_read(&tool, &b.bus, b.now) == clear[i]);
    assert(!mbus_service_write(&tool, &b.bus, b.bus.deadline_cyc, &b.fiq, 0x1f));
    Bench copy = b;
    assert(response(&b, reply) == 6 && reply[4] == 7);
    assert(copy.bus.handset.count == 1 && response(&copy, reply) == 6);
    const uint64_t free_at = b.bus.handset.next;
    assert(free_at > b.now && b.now >= tool.send_after && !b.bus.handset.count);
    assert(!mbus_service_write(&tool, &b.bus, free_at - 1, &b.fiq, 0x1f));
    assert(!mbus_rx_count(&b.bus));
    b.now = free_at;
    assert(mbus_service_write(&tool, &b.bus, b.now, &b.fiq, 0x1f));
    assert(mbus_rx_pop(&b.bus, &b.fiq) == 0x1f);
    b.bus.handset.service_tap = false;
    radio(&b, clear, sizeof clear);
    assert(!b.bus.handset.display_len && b.bus.handset.duplicates == 1);
    assert(response(&b, reply) == 6 && reply[4] == 7);
    for (unsigned i = 0; i < RTE2HJ_QUEUE + 2; ++i)
        radio(&b, clear, sizeof clear);
    assert(b.bus.handset.dropped == 2 && b.bus.handset.count == RTE2HJ_QUEUE);
    assert(copy.bus.handset.displays == 1 && !copy.bus.handset.dropped);
}

static void request(Bench *b, uint8_t type, const uint8_t *data, unsigned len, uint8_t seq)
{
    uint8_t p[RTE2HJ_PACKET] = {0x1f,0x34,0,type,0,(uint8_t)len};
    assert(len + 8 <= sizeof p);
    memcpy(p + 6, data, len);
    p[6 + len] = seq;
    for (unsigned i = 0; i < len + 7; ++i)
        p[7 + len] ^= p[i];
    radio(b, p, 8 + len);
}

static unsigned exchange(Bench *b, uint8_t type, const uint8_t *data, unsigned len,
                         uint8_t seq, uint8_t *reply)
{
    request(b, type, data, len, seq);
    assert(response(b, reply) == 6 && reply[3] == 0x7f && reply[4] == seq);
    if (!b->bus.handset.count)
        return 0;
    unsigned size = response(b, reply);
    uint8_t check = 0;
    for (unsigned i = 0; i < size; ++i)
        check ^= reply[i];
    assert(!check && size == 8u + reply[5] && reply[3] == 0x4b);
    assert(reply[6] == 0xc8 && reply[7] == 0xc8);
    return reply[5];
}

static void restart(void)
{
    Bench b = {0};
    Rte2hjState *hs = &b.bus.handset;
    hs->phase = RTE2HJ_ATTACHED;
    hs->powered = true;
    hs->configured = 1;
    Rte2hjReader *r = &hs->reader;
    assert(sim_init(&r->card, SIM_PROFILE_DEFAULT));
    r->present = r->announced = r->selected = true;
    r->remaining = 32;
    uint8_t out[RTE2HJ_PACKET];
    const uint8_t reset[] = {0x48,0x48,0x10,1};
    assert(!exchange(&b, 0x39, reset, sizeof reset - 1, 4, out));
    assert(hs->configured && r->selected && r->remaining);
    request(&b, 0x39, reset, sizeof reset, 5);
    assert(response(&b, out) == 6 && out[3] == 0x7f && out[4] == 5);
    assert(response(&b, out) == 12 && out[3] == 0x39 &&
           !memcmp(out + 6, (uint8_t[]){0x48,0x48,1,0}, 4));
    assert(!hs->configured && hs->powered && !r->selected);
    assert(r->present && !r->announced && !r->remaining);
    assert(!exchange(&b, 0x39, reset, sizeof reset, 5, out));
    assert(hs->duplicates == 1);

    /* The peer is present in both cases. Only a power cycle boots
     * the controller again after discovery. */
    for (unsigned warm = 0; warm < 2; ++warm) {
        Bench next = {0};
        Rte2hjRetained saved;
        rte2hj_save(hs, &saved, b.now, warm);
        rte2hj_restore(&next.bus, &saved);
        radio(&next, beacon, sizeof beacon);
        assert(response(&next, out) == 9 && out[6] == 4);
        radio(&next, confirm, sizeof confirm);
        if (!warm)
            assert(response(&next, out) == 12 && out[3] == 0x39 && out[8] == 1);
        assert(next.bus.handset.phase == RTE2HJ_ATTACHED);
        assert(next.bus.handset.powered && !next.bus.deadline_cyc);
        assert(next.bus.handset.reader.present);
    }
}

static void key_report(Bench *b, uint8_t code, bool down)
{
    uint8_t out[RTE2HJ_PACKET];
    assert(response(b, out) == 14);
    assert(!memcmp(out, (uint8_t[]){0x1f,0,0x34,0x0c,0,6,0,0x37}, 8));
    assert(out[9] == 0x42 && out[10] == down && out[11] == code);
    uint8_t check = 0;
    for (unsigned i = 0; i < 14; ++i)
        check ^= out[i];
    assert(!check);
}

static void cradle_at_start(void)
{
    for (unsigned lifted = 0; lifted <= 1; ++lifted) {
        Bench b = {0};
        b.bus.handset.phase = RTE2HJ_ATTACHED;
        rte2hj_set_hook(&b.bus, b.now, lifted);
        assert(!b.bus.deadline_cyc);
        uint8_t setup[] = {0x37,0x48,0x11,0x11,10,150,50};
        uint8_t out[RTE2HJ_PACKET];
        for (unsigned i = 0; i < 2; ++i) {
            /* Changing timing on a running scanner must not send another
             * hook event. Keep a switch change behind the first sample. */
            ++setup[4];
            request(&b, 0x0c, setup, sizeof setup, 5 + i);
            assert(response(&b, out) == 6 && out[3] == 0x7f);
            if (!i)
                rte2hj_set_hook(&b.bus, b.now, !lifted);
            assert(response(&b, out) == 12 && out[3] == 0x0c && out[9] == 0x12);
            if (!i) {
                key_report(&b, 0x33, !lifted);
                key_report(&b, 0x33, lifted);
            }
            assert(!b.bus.deadline_cyc && b.bus.handset.input.reports == 2);
        }
    }
}

static void keyboard(void)
{
    const uint8_t codes[4][4] = {
        {0x18, 0x12, 0x19, 0x17}, {4,3,2,1}, {8,7,6,5}, {11,10,12,9},
    };
    Bench b = {0};
    Rte2hjState *hs = &b.bus.handset;
    assert(!rte2hj_key(&b.bus, 1, 0, 4, true));
    assert(!rte2hj_key(&b.bus, 1, 4, 0, true));
    assert(rte2hj_key(&b.bus, 1, 0, 2, true));
    assert(!b.bus.deadline_cyc);
    hs->phase = RTE2HJ_ATTACHED;
    uint8_t setup[] = {0x1f,0x34,0,0x0c,0,7,0x37,0x48,0x11,0x11,10,150,50,5,0xf4};
    uint8_t out[RTE2HJ_PACKET];
    radio(&b, setup, sizeof setup);
    assert(response(&b, out) == 6 && out[3] == 0x7f);
    assert(response(&b, out) == 12 && out[3] == 0x0c && out[9] == 0x12);
    key_report(&b, 0x33, true);
    key_report(&b, 0x19, true);
    assert(!b.bus.deadline_cyc);
    rte2hj_key(&b.bus, b.now, 0, 2, false);
    key_report(&b, 0x19, false);

    /* A short tap while another key is queued survives the UART wait.
     * Repeated host keydown events do not duplicate a contact edge. */
    for (unsigned row = 0; row < 4; ++row) {
        for (unsigned col = 0; col < 4; ++col) {
            assert(rte2hj_key(&b.bus, b.now, row, col, true));
            assert(rte2hj_key(&b.bus, b.now, row, col, true));
            assert(rte2hj_key(&b.bus, b.now, row, col, false));
        }
        for (unsigned col = 0; col < 4; ++col) {
            key_report(&b, codes[row][col], true);
            key_report(&b, codes[row][col], false);
        }
        assert(!hs->input.held && !hs->input.queued && !b.bus.deadline_cyc);
    }
    rte2hj_set_hook(&b.bus, b.now, true);
    Bench saved = b;
    assert(rte2hj_lifted(hs));
    key_report(&b, 0x33, false);
    rte2hj_set_hook(&b.bus, b.now, false);
    key_report(&b, 0x33, true);
    assert(!rte2hj_lifted(hs) && rte2hj_lifted(&saved.bus.handset));
    key_report(&saved, 0x33, false);

    /* The last release must reach the radio even on FIFO exhaustion. */
    rte2hj_key(&b.bus, b.now, 1, 3, true);
    for (unsigned i = 1; i < RTE2HJ_EDGES; ++i)
        rte2hj_key(&b.bus, b.now, 1, 2, i & 1u);
    rte2hj_key(&b.bus, b.now, 1, 3, false);
    rte2hj_key(&b.bus, b.now, 1, 2, false);
    assert(hs->input.overflows == 2 && !hs->input.held);
    key_report(&b, 1, true);
    for (unsigned i = 1; i < RTE2HJ_EDGES; ++i)
        key_report(&b, 2, i & 1u);
    key_report(&b, 2, false);
    key_report(&b, 1, false);
    assert(!b.bus.deadline_cyc && !hs->input.queued && !hs->dropped);
}

static void snapshot(void)
{
    Bench b = {0};
    Rte2hjState *hs = &b.bus.handset;
    hs->phase = RTE2HJ_ATTACHED;
    hs->configured = 1;
    mbus_ctrl_write(&b.bus, 0x40, &b.fiq);
    assert(rte2hj_key(&b.bus, 0, 0, 2, true));
    assert(rte2hj_key(&b.bus, 0, 0, 2, false));
    for (unsigned i = 0; i < 7; ++i) {
        b.now = b.bus.deadline_cyc;
        mbus_tick(&b.bus, b.now, &b.fiq, false);
        assert(rte2hj_tick(&b.bus, b.now, &b.fiq, false));
        mbus_rx_pop(&b.bus, &b.fiq);
    }
    assert(hs->pos == 7 && hs->input.count == 1 && rte2hj_snapshot_valid(hs));
    Bench copy = b;
    uint8_t a[RTE2HJ_PACKET], c[RTE2HJ_PACKET];
    assert(response(&b, a) == 7 && response(&copy, c) == 7 && !memcmp(a, c, 7));
    key_report(&b, 0x19, false);
    key_report(&copy, 0x19, false);
    assert(b.now == copy.now && !copy.bus.deadline_cyc);

    radio(&b, beacon, 6);
    assert(rte2hj_snapshot_valid(hs));
    hs->in[3] = 0x7f;  /* An ACK must already have left the parser. */
    assert(!rte2hj_snapshot_valid(hs));
    hs->used = 0;
    hs->phase = RTE2HJ_OFF;
    radio(&b, beacon, sizeof beacon);
    assert(rte2hj_snapshot_valid(hs));
#define REJECT(change) do {             \
    Rte2hjState bad = *hs;              \
    bad.change;                         \
    assert(!rte2hj_snapshot_valid(&bad)); \
} while (0)
    REJECT(count = RTE2HJ_QUEUE + 1);
    REJECT(head = RTE2HJ_QUEUE);
    REJECT(pos = 9);
    REJECT(out[hs->head].data[6] ^= 1);
    REJECT(out[hs->head].size = 8);
    REJECT(input.held = 1u << 17);
    REJECT(input.first = RTE2HJ_EDGES);
    REJECT(input.count = RTE2HJ_EDGES + 1);
    hs->input.count = 1;
    REJECT(input.edge[hs->input.first] = 0x91);
    REJECT(reader.present = true);
    assert(sim_init(&hs->reader.card, SIM_PROFILE_OPTUS));
    hs->reader.present = true;
    assert(rte2hj_snapshot_valid(hs));
    REJECT(reader.offset = RTE2HJ_FRAGMENT + 1);
    REJECT(reader.remaining = RTE2HJ_FRAGMENT + 1);
    REJECT(reader.card.session.df = 0xffff);
    REJECT(reader.card.media.used = SIM_STORAGE + 1);
#undef REJECT
    memset(&hs->reader.present, 0xaa, sizeof hs->reader.present);
    assert(!rte2hj_snapshot_valid(hs));
}

static void lights(void)
{
    Bench b = {0};
    Rte2hjState *hs = &b.bus.handset;
    hs->phase = RTE2HJ_ATTACHED;
    uint8_t out[RTE2HJ_PACKET];
    uint8_t drive[] = {0x37,0x0c,0,5,52,5,12,91};
    assert(!exchange(&b, 0x0c, drive, sizeof drive, 1, out));
    assert(hs->key_light == 52 && !hs->configured && !hs->displays);
    drive[4] = 101;
    assert(!exchange(&b, 0x0c, drive, sizeof drive, 2, out));
    assert(hs->key_light == 52);
    drive[4] = 0;
    assert(!exchange(&b, 0x0c, drive, sizeof drive - 1, 3, out));
    assert(hs->key_light == 52);
    drive[3] = 3;
    assert(!exchange(&b, 0x0c, drive, sizeof drive, 4, out));
    assert(!hs->key_light);
}

static void tray(void)
{
    Bench b = {0};
    Rte2hjState *hs = &b.bus.handset;
    Rte2hjReader *r = &hs->reader;
    uint8_t out[RTE2HJ_PACKET];
    hs->phase = RTE2HJ_ATTACHED;
    const uint8_t level[] = {0x48,0x48,0x14,100};
    assert(!exchange(&b, 0x39, level, sizeof level, 1, out));
    assert(r->monitoring && !r->announced);
    assert(!rte2hj_card_present(&b.bus, b.now, true));
    assert(sim_init(&r->card, SIM_PROFILE_DEFAULT));
    assert(rte2hj_card_present(&b.bus, b.now, true));
    assert(response(&b, out) == 12 && out[3] == 0x4b && out[8] == 0x4a && out[9] == 0x41);
    assert(r->announced && !r->selected && !b.bus.deadline_cyc);
    assert(rte2hj_card_present(&b.bus, b.now, true) && !b.bus.deadline_cyc);
    r->selected = true;
    const uint8_t check[] = {0xc8,0,0x48,0x37};
    request(&b, 0x4b, check, sizeof check, 2);
    r->remaining = 3;
    r->offset = 12;
    assert(!rte2hj_snapshot_valid(hs));
    uint64_t queued = b.bus.deadline_cyc;
    assert(rte2hj_card_present(&b.bus, b.now, false));
    assert(!r->selected && !r->remaining && !r->offset && b.bus.deadline_cyc == queued);
    assert(response(&b, out) == 6 && out[3] == 0x7f && out[4] == 2);
    assert(response(&b, out) == 12 && out[8] == 0x20);
    assert(response(&b, out) == 12 && out[8] == 0x4a && out[9] == 0x42);
    assert(!r->announced && !b.bus.deadline_cyc);
    assert(!exchange(&b, 0x4b, check, sizeof check, 3, out));
    r->insert_cyc = b.now + 173;
    Rte2hjRetained saved;
    rte2hj_save(hs, &saved, b.now, true);
    Bench reboot = {0};
    rte2hj_restore(&reboot.bus, &saved);
    r = &reboot.bus.handset.reader;
    assert(!r->present && r->insert_cyc == 173 && !r->monitoring);
    assert(sim_image_size(&r->card) && rte2hj_card_present(&reboot.bus, 173, true));
    assert(!r->insert_cyc && !reboot.bus.deadline_cyc);
    assert(!memcmp(&r->card.media, &hs->reader.card.media, sizeof r->card.media));
}

static void card(void)
{
    Bench b = {0};
    Rte2hjState *hs = &b.bus.handset;
    hs->phase = RTE2HJ_ATTACHED;
    Rte2hjReader *r = &hs->reader;
    assert(sim_init(&r->card, SIM_PROFILE_DEFAULT));
    r->present = true;
    uint8_t out[RTE2HJ_PACKET];
    const uint8_t level[] = {0x48,0x48,0x14,100};
    assert(exchange(&b, 0x39, level, sizeof level, 1, out) == 4);
    assert(r->announced && out[8] == 0x4a && out[9] == 0x41);
    assert(!exchange(&b, 0x39, level, sizeof level, 2, out));
    uint8_t select[] = {0xc8,0,0x49,2,0,0xa0,0xa4,0,0,2,0x7f,0x20};
    assert(exchange(&b, 0x4b, select, sizeof select, 3, out) == 7);
    assert(!memcmp(out + 8, (uint8_t[]){0x4b,0x43,0,0x9f,23}, 5));
    const uint8_t status[] = {0xc8,0,0x49,23,0,0xa0,0xf2,0,0,23};
    assert(exchange(&b, 0x4b, status, sizeof status, 4, out) == 31);
    assert(out[11] == 0xf2 && out[16] == 0x7f && out[17] == 0x20);
    assert(out[35] == 0x90 && !out[36]);
    uint8_t req[] = {0xc8,0,0x48,0x37};
    assert(exchange(&b, 0x4b, req, sizeof req, 5, out) == 4 && out[8] == 0x20);
    select[11] = 0x10;
    assert(exchange(&b, 0x4b, select, sizeof select, 6, out) == 7 && out[11] == 0x9f);
    select[10] = 0x6f;
    select[11] = 0x3c;
    assert(exchange(&b, 0x4b, select, sizeof select, 7, out) == 7 && out[11] == 0x9f);

    /* One 176-byte SMS record. Split the command and its readback at
     * different offsets. Only the complete command mutates this card. */
    uint8_t write[5 + 5 + 176] = {0xc8,0,0x49,176,0,0xa0,0xdc,2,4,176};
    for (unsigned i = 0; i < 176; ++i)
        write[10 + i] = (uint8_t)(3 + 37*i);
    uint8_t tail[125] = {0xc8,0,0x49,176,61};
    memcpy(tail + 5, write + 5 + 61, 120);
    assert(exchange(&b, 0x4b, tail, sizeof tail, 8, out) == 4);
    assert(out[8] == 0x4a && out[9] == 0x46 && !r->card.writes);
    Bench before = b;
    assert(exchange(&b, 0x4b, write, 5 + 61, 9, out) == 7);
    assert(out[11] == 0x90 && !out[12] && r->card.writes == 1);
    /* A display list arrives after the radio flushed the start of a
     * card reply. The reply must restart as one complete frame, carrying
     * the same status and sequence without another UPDATE RECORD. */
    for (unsigned sent = 1; sent < 15; ++sent) {
        Bench busy = before;
        request(&busy, 0x4b, write, 5 + 61, 9);
        uint8_t frame[RTE2HJ_PACKET];
        assert(response(&busy, frame) == 6 && frame[4] == 9);
        for (unsigned j = 0; j < sent; ++j) {
            busy.now = busy.bus.deadline_cyc;
            mbus_tick(&busy.bus, busy.now, &busy.fiq, false);
            assert(rte2hj_tick(&busy.bus, busy.now, &busy.fiq, false));
            assert(mbus_rx_pop(&busy.bus, &busy.fiq) == out[j]);
        }
        const uint8_t clear[] = {0x36,0x0c,0,0x74,0,0,84,48};
        request(&busy, 0x0d, clear, sizeof clear, 10);
        assert(response(&busy, frame) == 15 && !memcmp(out, frame, 15));
        assert(response(&busy, frame) == 6 && frame[4] == 10);
        assert(busy.bus.handset.collisions == 1 && busy.bus.handset.displays == 1);
        assert(busy.bus.handset.reader.card.writes == 1 && busy.bus.handset.reader.apdus == 5);
    }
    assert(!exchange(&b, 0x4b, write, 5 + 61, 9, out));
    assert(r->card.writes == 1 && hs->duplicates == 1 && r->apdus == 5);
    const uint8_t read[] = {0xc8,0,0x49,176,0,0xa0,0xb2,2,4,176};
    assert(exchange(&b, 0x4b, read, sizeof read, 10, out) == 5 + RTE2HJ_FRAGMENT);
    unsigned offset = out[10];
    assert(offset == 179 - RTE2HJ_FRAGMENT);
    assert(!memcmp(out + 11, write + 9 + offset, 177 - offset));
    assert(out[11 + 177 - offset] == 0x90 && out[11 + 178 - offset] == 0);
    req[3] = 0x3f;
    assert(exchange(&b, 0x4b, req, sizeof req, 11, out) == 5 + offset);
    assert(!out[10] && out[11] == 0xb2 && !memcmp(out + 12, write + 10, offset - 1));
    assert(!r->errors && !r->remaining && !r->offset);
    assert(exchange(&before, 0x4b, write, 5 + 60, 9, out) == 4);
    assert(out[9] == 0x45 && before.bus.handset.reader.errors == 1);
    assert(before.bus.handset.reader.card.writes == 0);
    assert(exchange(&before, 0x4b, tail, 6, 10, out) == 4);
    assert(before.bus.handset.reader.errors == 2);
    rte2hj_set_hook(&b.bus, b.now, true);
    Rte2hjRetained saved;
    rte2hj_save(hs, &saved, b.now, false);
    Bench reboot = {0};
    reboot.bus.handset.service_tap = true;
    rte2hj_restore(&reboot.bus, &saved);
    const Rte2hjState *cold = &reboot.bus.handset;
    assert(cold->service_tap && rte2hj_lifted(cold));
    assert(!cold->configured && !cold->input.count && !cold->count);
    assert(cold->reader.present && !cold->reader.announced);
    assert(!cold->reader.apdus && !cold->reader.offset && !cold->reader.remaining);
    assert(!cold->reader.card.session.ef && cold->reader.card.writes == 1);
    assert(!memcmp(&cold->reader.card.media, &r->card.media, sizeof r->card.media));

    req[3] = 0x38;
    assert(exchange(&b, 0x4b, req, sizeof req, 12, out) == 4);
    assert(!r->card.session.ef && r->card.writes == 1);
}

static void replay(const char *path)
{
    Bench b = {0};
    FILE *file = fopen(path, "r");
    assert(file);
    char line[1300], source[3], text[2 * RTE2HJ_INCOMING + 1];
    unsigned frames = 0;
    while (fgets(line, sizeof line, file)) {
        assert(sscanf(line, "WIRE %*s %*s %2s %1088s", source, text) == 2);
        size_t size = strlen(text) / 2;
        uint8_t bytes[RTE2HJ_INCOMING], out[RTE2HJ_PACKET];
        assert(strlen(text) == 2 * size && size >= 6 && size <= sizeof bytes);
        for (size_t i = 0; i < size; ++i)
            assert(sscanf(text + 2 * i, "%2hhx", bytes + i) == 1);
        if (!strcmp(source, "RU")) {
            radio(&b, bytes, (unsigned)size);
        } else {
            assert(!strcmp(source, "HS") && response(&b, out) == size);
            assert(!memcmp(out, bytes, size));
        }
        ++frames;
    }
    assert(!ferror(file) && feof(file));
    fclose(file);
    const Rte2hjState *hs = &b.bus.handset;
    assert(hs->configured && hs->displays && !hs->count && !hs->used);
    assert(!hs->bad && !hs->dropped && frames == hs->sent + hs->received);
    printf("Matched %u frames, %u display lists\n", frames, hs->displays);
}

int main(int argc, char **argv)
{
    unit();
    restart();
    cradle_at_start();
    keyboard();
    snapshot();
    lights();
    tray();
    card();
    for (int i = 1; i < argc; ++i)
        replay(argv[i]);
    puts("6090 MBUS checks passed");
    return 0;
}
