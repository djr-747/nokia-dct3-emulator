/* RTE-2HJ handset controller, reconstructed from NME-3 5.13 A traffic.
 * The radio drives discovery, link negotiation and all display content.
 * All times are MCU clock ticks. The initial delay and line turnaround
 * reproduce the archived lab peer and are still to be measured on hardware. */
#include "hw/mbus/mbus.h"

#include <string.h>

enum {
    HANDSET = 0x34, RADIO = 0, BROADCAST = 0xff,
    LINK = 0xd0, ACK = 0x7f, CONTROL = 0x39, KEYS = 0x0c, DISPLAY = 0x0d, CARD = 0x4b,
    START_DELAY = 1250000, TURN = 52000, TIMEOUT = 4 * MBUS_TIMER_RTC,
};

static uint8_t packet_xor(const uint8_t *p, unsigned size)
{
    uint8_t check = 0;
    for (unsigned i = 0; i < size; ++i)
        check ^= p[i];
    return check;
}

static bool queue(Rte2hjState *hs, uint8_t type, const uint8_t *data, unsigned len)
{
    if (hs->count == RTE2HJ_QUEUE || len > RTE2HJ_PACKET - 8) {
        ++hs->dropped;
        return false;
    }
    Rte2hjPacket *packet = &hs->out[(hs->head + hs->count) % RTE2HJ_QUEUE];
    uint8_t *p = packet->data;
    p[0] = 0x1f;
    p[1] = RADIO;
    p[2] = HANDSET;
    p[3] = type;
    if (type == ACK) {
        p[4] = data[0];
        packet->size = 6;
    } else {
        p[4] = 0;
        p[5] = (uint8_t)len;
        memcpy(p + 6, data, len);
        p[6 + len] = ++hs->seq;
        packet->size = (uint8_t)(8 + len);
    }
    p[packet->size - 1] = packet_xor(p, packet->size - 1);
    ++hs->count;
    return true;
}

/* The key object at 37 reports switch changes via 0C/42. The
 * transceiver's resource dispatcher delivers these to its UI task.
 * A Hall switch on the same controller reports the cradle separately. */
enum { HOOK = 16, EDGE_DOWN = 0x80 };
static const uint8_t key_codes[HOOK + 1] = {
    0x18, 0x12, 0x19, 0x17,  /* Down, Clear, Navi, Up */
    4, 3, 2, 1, 8, 7, 6, 5,
    0x0b, 0x0a, 0x0c, 9,     /* #, 0, *, 9 */
    0x33,
};

static void record_edge(Rte2hjInput *in, unsigned contact)
{
    uint32_t bit = 1u << contact;
    in->edge[(in->first + in->count) % RTE2HJ_EDGES] =
        (uint8_t)(contact | (in->held & bit ? EDGE_DOWN : 0));
    ++in->count;
    in->queued = (in->queued & ~bit) | (in->held & bit);
}

static void wake_wire(MbusState *bus, uint64_t now)
{
    Rte2hjState *hs = &bus->handset;
    if (!bus->deadline_cyc) {
        if (hs->next < now + MBUS_CHAR_9600_RTC)
            hs->next = now + MBUS_CHAR_9600_RTC;
        bus->deadline_cyc = hs->next;
    }
}

static void set_contact(MbusState *bus, uint64_t now, unsigned contact, bool down)
{
    Rte2hjState *hs = &bus->handset;
    Rte2hjInput *in = &hs->input;
    uint32_t bit = 1u << contact;
    if (!!(in->held & bit) == down)
        return;
    in->held ^= bit;
    if (!hs->configured)
        return;  /* Sample held switches when the controller is enabled. */
    if (in->count == RTE2HJ_EDGES)
        ++in->overflows;
    else if ((in->held ^ in->queued) & bit)
        record_edge(in, contact);
    wake_wire(bus, now);
}

bool rte2hj_key(MbusState *bus, uint64_t now, unsigned row, unsigned col, bool down)
{
    if (row >= 4 || col >= 4)
        return false;
    set_contact(bus, now, row * 4 + col, down);
    return true;
}

void rte2hj_set_hook(MbusState *bus, uint64_t now, bool lifted)
{
    set_contact(bus, now, HOOK, lifted);
}

bool rte2hj_lifted(const Rte2hjState *hs)
{
    return !!(hs->input.held & (1u << HOOK));
}

bool rte2hj_card_present(MbusState *bus, uint64_t now, bool present)
{
    Rte2hjReader *r = &bus->handset.reader;
    if (present && !sim_image_size(&r->card))
        return false;
    r->insert_cyc = 0;
    if (r->present == present)
        return true;
    r->present = present;
    r->selected = false;
    r->remaining = r->offset = 0;
    sim_reset(&r->card);
    if (r->monitoring)
        wake_wire(bus, now);
    return true;
}

void rte2hj_save(const Rte2hjState *hs, Rte2hjRetained *save, uint64_t now, bool keep_power)
{
    save->powered = keep_power && hs->powered;
    save->present = hs->reader.present;
    save->lifted = rte2hj_lifted(hs);
    const uint64_t due = hs->reader.insert_cyc;
    save->insert_after = !due ? 0 : due > now ? due - now : 1;
    /* The user can save or reinsert a removed card after a reboot. */
    save->card = hs->reader.card;
    if (sim_image_size(&save->card))
        sim_reset(&save->card);
}

void rte2hj_restore(MbusState *bus, const Rte2hjRetained *save)
{
    /* The new bus already owns its service tap. Leave the old wire,
     * keys, pending acknowledgements and APDU fragments behind. */
    bus->handset.powered = save->powered;
    bus->handset.reader.present = save->present;
    bus->handset.reader.insert_cyc = save->insert_after;
    bus->handset.reader.card = save->card;
    rte2hj_set_hook(bus, 0, save->lifted);
}

/* At most one unsolicited event at a time. A display or card reply
 * already waiting on the half-duplex link always goes out first. */
static void send_indication(Rte2hjState *hs)
{
    if (hs->count || hs->used)
        return;
    Rte2hjReader *r = &hs->reader;
    if (r->monitoring && r->announced != r->present) {
        const uint8_t status[] = {0xc8, 0xc8, 0x4a, r->present ? 0x41 : 0x42};
        if (queue(hs, CARD, status, sizeof status))
            r->announced = r->present;
        return;
    }
    Rte2hjInput *in = &hs->input;
    if (!hs->configured)
        return;
    if (!in->count) {
        uint32_t changed = in->held ^ in->queued;
        if (!changed)
            return;
        for (unsigned i = 0; i <= HOOK; ++i)
            if (changed & (1u << i))
                record_edge(in, i);
    }
    const uint8_t edge = in->edge[in->first];
    const unsigned contact = edge & ~EDGE_DOWN;
    /* The internal hook bit tracks a lifted handset. Over MBUS the
     * closed contact means on hook, so lifting sends a release. */
    const bool down = !!(edge & EDGE_DOWN) != (contact == HOOK);
    const uint8_t body[] = {0, 0x37, ++in->transaction, 0x42, down, key_codes[contact]};
    if (queue(hs, KEYS, body, sizeof body)) {
        in->first = (in->first + 1) % RTE2HJ_EDGES;
        --in->count;
        ++in->reports;
    }
}

/* NME-3 carries T=0 over resource 4B. The upper segment goes first,
 * then the receiver explicitly requests offset zero. Only a complete
 * command reaches the card. Never replay a write on a link retry. */
static void card_reply(Rte2hjState *hs, unsigned offset, unsigned n)
{
    uint8_t data[5 + RTE2HJ_FRAGMENT] = {0xc8, 0xc8, 0x4b, 0x43, (uint8_t)offset};
    memcpy(data + 5, hs->reader.response + offset, n);
    queue(hs, CARD, data, 5 + n);
}

static void card_request(Rte2hjState *hs, const uint8_t *p, unsigned len)
{
    Rte2hjReader *r = &hs->reader;
    if (!r->present || len < 4 || p[0] != 0xc8 || p[1] != 0)
        return;
    if (p[2] == 0x48 && len == 4) {
        /* The radio checks the supply after STATUS (37) or requests
         * a fresh activation (38). Our test cards run on the existing
         * 3 V supply. A ready indication carries no APDU status. */
        if (p[3] == 0x37 || p[3] == 0x38) {
            if (p[3] == 0x38)
                sim_reset(&r->card);
            r->remaining = r->offset = 0;
            queue(hs, CARD, (const uint8_t[]){0xc8, 0xc8, 0x20, 0}, 4);
        } else if (p[3] == 0x3f && r->remaining) {
            card_reply(hs, 0, r->remaining);
            r->remaining = 0;
        }
        return;
    }
    if (p[2] != 0x49 || len <= 5 || len > 5 + RTE2HJ_FRAGMENT)
        goto malformed;
    unsigned n = len - 5;
    r->remaining = 0;
    if (p[4]) {
        /* The final 120 bytes arrive first, with their absolute offset. */
        if (n != 120 || p[4] > RTE2HJ_FRAGMENT)
            goto malformed;
        memcpy(r->command + p[4], p + 5, n);
        r->offset = p[4];
        r->p3 = p[3];
        queue(hs, CARD, (const uint8_t[]){0xc8, 0xc8, 0x4a, 0x46}, 4);
        return;
    }
    if (r->offset && (n != r->offset || p[3] != r->p3))
        goto malformed;
    memcpy(r->command, p + 5, n);
    if (r->offset)
        n += 120;
    r->offset = 0;
    if (n < 5 || r->command[4] != p[3] ||
        n != 5u + (sim_command_takes_data(r->command[1]) ? p[3] : 0))
        goto malformed;

    int size = sim_transceive(&r->card, r->command, n, r->response + 1, SIM_RESPONSE_MAX);
    if (size < 2)
        goto malformed;
    ++r->apdus;
    r->selected = true;
    /* A read begins with the procedure byte. Status-only responses
     * start directly with SW1. */
    if (size > 2) {
        r->response[0] = r->command[1];
        ++size;
    } else {
        memmove(r->response, r->response + 1, 2);
    }
    if (size > 2 * RTE2HJ_FRAGMENT)
        goto malformed;
    if (size > RTE2HJ_FRAGMENT)
        r->remaining = (uint8_t)(size - RTE2HJ_FRAGMENT);
    card_reply(hs, r->remaining, size - r->remaining);
    return;

malformed:
    r->remaining = r->offset = 0;
    ++r->errors;
    queue(hs, CARD, (const uint8_t[]){0xc8, 0xc8, 0x4b, 0x45}, 4);
}

static void startup(Rte2hjState *hs)
{
    hs->powered = queue(hs, CONTROL, (const uint8_t[]){0x48, 0x48, 1, 0}, 4);
}

static void receive(Rte2hjState *hs, uint64_t now, unsigned size)
{
    const uint8_t *p = hs->in;
    if (packet_xor(p, size)) {
        ++hs->bad;
        return;
    }
    if (p[2] != RADIO || (p[1] != HANDSET && p[1] != BROADCAST))
        return;
    ++hs->received;
    const uint8_t *body = p + 6;
    if (p[1] == BROADCAST) {
        if (hs->phase == RTE2HJ_OFF && p[3] == LINK && size == 9 && body[0] == 1) {
            hs->phase = RTE2HJ_DISCOVERY;
            queue(hs, LINK, (const uint8_t[]){4}, 1);
            hs->next = now + START_DELAY;
        }
        return;
    }
    if (p[3] == LINK) {
        if (hs->phase == RTE2HJ_DISCOVERY && size == 9 && body[0] == 5) {
            hs->phase = RTE2HJ_ATTACHED;
            if (!hs->powered)
                startup(hs);
        }
        return;
    }
    if (p[3] == ACK || hs->phase != RTE2HJ_ATTACHED)
        return;

    /* A lost link acknowledgement can cause retransmission. An ACK is
     * still owed, but a duplicate must never paint the display twice. */
    uint8_t seq = p[size - 2];
    if (!queue(hs, ACK, &seq, 1))
        return;
    if (hs->have_seq && hs->last_seq == seq) {
        ++hs->duplicates;
        return;
    }
    hs->have_seq = true;
    hs->last_seq = seq;
    unsigned len = size - 8;
    if (p[3] == CONTROL && len >= 3 && body[0] == 0x48 && body[1] == 0x48) {
        if (body[2] == 0x10 && len == 4 && body[3] == 1) {
            /* On a reader change the radio requests a handset restart.
             * The node still owns its link address. It must repeat the
             * power-up indication before the radio can reset in turn. */
            hs->configured = 0;
            hs->reader.monitoring = hs->reader.announced = hs->reader.selected = false;
            hs->reader.remaining = hs->reader.offset = 0;
            if (hs->reader.present)
                sim_reset(&hs->reader.card);
            startup(hs);
        } else if (body[2] == 0x12 && len == 3) {
            static const uint8_t version[] = {
                0x48, 0x48, 0x13, 0, 1, 'H', 'S', '-', 'E', 'M', 'U', ' ', '0', '.', '1',
            };
            queue(hs, CONTROL, version, sizeof version);
        } else if (body[2] == 2 && len == 4) {
            hs->setting = body[3];
            queue(hs, CONTROL, (const uint8_t[]){0x48, 0x48, 3}, 3);
        } else if (body[2] == 0x14 && len == 4) {
            hs->level = body[3];
            hs->reader.monitoring = true;
        }
    } else if (p[3] == KEYS && len == 7 && body[0] == 0x37 && body[1] == 0x48 &&
               body[3] == 0x11) {
        memcpy(hs->key_times, body + 4, sizeof hs->key_times);
        if (queue(hs, KEYS, (const uint8_t[]){0x48, 0x37, body[2], 0x12}, 4) &&
            !hs->configured) {
            /* The Hall switch has a maintained position. Report it once
             * when the scanner starts, even if the handset has never been
             * lifted. The radio needs this first sample for hands-free use.
             * A later timing change must not look like another replacement. */
            hs->configured = 1;
            hs->input.first = hs->input.count = 0;
            hs->input.queued = 0;
            record_edge(&hs->input, HOOK);
        }
    } else if (p[3] == KEYS && len == 8 && body[0] == 0x37 && body[1] == 0x0c &&
               (body[3] == 5 || body[3] == 3) && body[4] <= 100) {
        /* Independent of the display's 36 0C light commands. */
        hs->key_light = body[3] == 5 ? body[4] : 0;
    } else if (p[3] == CARD) {
        card_request(hs, body, len);
    } else if (p[3] == DISPLAY && len >= 4 && body[0] == 0x36 && body[1] == 0x0c) {
        hs->display_len = (uint16_t)len;
        ++hs->displays;
    }
}

static unsigned packet_size(const uint8_t *p)
{
    return p[3] == ACK ? 6 : 8 + 256u * p[4] + p[5];
}

/* The handset's second SIM travels inside MBUS state. Check its active
 * session with the same codec used for the radio card before resuming. */
static bool reader_valid(const Rte2hjReader *r)
{
    if (r->offset > RTE2HJ_FRAGMENT || r->remaining > RTE2HJ_FRAGMENT ||
        (r->offset && r->remaining) || (r->present && r->insert_cyc) ||
        (!r->present && (r->selected || r->offset || r->remaining)) ||
        r->imsi[15] || (r->mnc_digits && r->mnc_digits != 2 && r->mnc_digits != 3))
        return false;
    if (!r->card.media.count)
        return !r->present && !r->insert_cyc && !r->card.media.used && !r->imsi[0];
    uint8_t image[SIM_IMAGE_MAX];
    SimCard card;
    size_t n = sim_snapshot_save(&r->card, image, sizeof image);
    if (!n || !sim_snapshot_restore(&card, image, n))
        return false;
    if (r->imsi[0]) {
        char imsi[16];
        const uint8_t *id = sim_file_data(&card, 0x7f20, 0x6f07, &n);
        if (!sim_decode_imsi(id, n, imsi) || strcmp(imsi, r->imsi))
            return false;
    }
    return true;
}

/* Check the raw representation before evaluating a switch in a saved pod. */
static bool valid_switch(const bool *value)
{
    return !memcmp(value, &(bool){false}, sizeof *value) ||
           !memcmp(value, &(bool){true}, sizeof *value);
}

bool rte2hj_snapshot_valid(const Rte2hjState *hs)
{
    const Rte2hjReader *r = &hs->reader;
    if (!valid_switch(&hs->powered) || !valid_switch(&hs->service_tap) ||
        !valid_switch(&r->present) || !valid_switch(&r->announced) ||
        !valid_switch(&r->monitoring) || !valid_switch(&r->selected))
        return false;
    if (hs->phase > RTE2HJ_ATTACHED || hs->head >= RTE2HJ_QUEUE ||
        hs->count > RTE2HJ_QUEUE || (hs->pos && (!hs->count || hs->used)) ||
        hs->used >= sizeof hs->in || (hs->used && hs->in[0] != 0x1f) ||
        hs->display_len > sizeof hs->in - 8)
        return false;
    if (hs->used >= 6) {
        unsigned size = packet_size(hs->in);
        if (size <= hs->used || size > sizeof hs->in)
            return false;
    }
    /* Inactive slots can contain old frames. Only the head can have
     * crossed the wire in part when the machine stopped. */
    for (unsigned i = 0; i < hs->count; ++i) {
        const Rte2hjPacket *p = &hs->out[(hs->head + i) % RTE2HJ_QUEUE];
        if (p->size > sizeof p->data || p->size < 6 || (!i && hs->pos >= p->size) ||
            p->data[0] != 0x1f || p->data[1] != RADIO || p->data[2] != HANDSET ||
            packet_size(p->data) != p->size || packet_xor(p->data, p->size))
            return false;
    }
    const Rte2hjInput *in = &hs->input;
    if (in->first >= RTE2HJ_EDGES || in->count > RTE2HJ_EDGES ||
        (in->held | in->queued) >> (HOOK + 1))
        return false;
    for (unsigned i = 0; i < in->count; ++i)
        if ((in->edge[(in->first + i) % RTE2HJ_EDGES] & ~EDGE_DOWN) > HOOK)
            return false;
    return reader_valid(r);
}

static void incoming(Rte2hjState *hs, uint64_t now, uint8_t byte)
{
    if (!hs->used && byte != 0x1f)
        return;
    hs->in[hs->used++] = byte;
    hs->last_rx = now;
    if (hs->used < 6)
        return;
    unsigned size = packet_size(hs->in);
    if (size > sizeof hs->in) {
        ++hs->bad;
        hs->used = 0;
    } else if (hs->used == size) {
        if (hs->next < now + TURN)
            hs->next = now + TURN;
        receive(hs, now, size);
        hs->used = 0;
    }
}

bool rte2hj_tick(MbusState *bus, uint64_t now, uint8_t *fiq_pending, bool shifted)
{
    Rte2hjState *hs = &bus->handset;
    hs->display_len = 0;
    if (hs->used && now - hs->last_rx >= TIMEOUT) {
        hs->used = 0;
        ++hs->bad;
    }
    if (shifted) {
        /* The radio can turn the shared wire around while we are still
         * sending, flushing even the first 1F in its receive FIFO. Retry
         * the same queued packet with its sequence intact. Executing the
         * command again could duplicate a write to the handset SIM. */
        if (hs->pos) {
            hs->pos = 0;
            ++hs->collisions;
        }
        incoming(hs, now, bus->tx_byte);
        if (!hs->service_tap)
            mbus_tx_out_pop(bus);
    }

    send_indication(hs);
    bool pushed = false;
    if (hs->count && !hs->used && now >= hs->next) {
        Rte2hjPacket *packet = &hs->out[hs->head];
        hs->next = now + MBUS_CHAR_9600_RTC;
        if (mbus_rx_enabled(bus) && !mbus_tx_enabled(bus) && !mbus_rx_count(bus) &&
            mbus_rx_push(bus, fiq_pending, packet->data[hs->pos])) {
            pushed = true;
            if (++hs->pos == packet->size) {
                hs->pos = 0;
                hs->head = (hs->head + 1) % RTE2HJ_QUEUE;
                --hs->count;
                ++hs->sent;
                hs->next = now + TURN;
                send_indication(hs);
            }
        }
    }
    /* A subsequent TX load supersedes this deadline. Its completion will
     * return here and re-evaluate the line before the peer can answer. */
    if (!bus->tx_pending)
        bus->deadline_cyc = hs->used ? hs->last_rx + TIMEOUT : hs->count ? hs->next : 0;
    return pushed;
}
