#include "dsp54_accif.h"
#include "dsp/host/dsp_fbus.h"
#include "mu4/board.h"
#include "mu4/worker.h"

uint64_t dsp54_accif_deadline(const Dsp54Accif *serial)
{
    uint64_t tx = serial->tx_due ? serial->tx_due : UINT64_MAX;
    uint64_t rx = serial->rx_due ? serial->rx_due : UINT64_MAX;
    return tx < rx ? tx : rx;
}

uint64_t dsp54_mu4_link_deadline(const Dsp54Mu4Link *link,
                                 const Dsp54Accif *serial)
{
    if (link->reply_next != link->reply_end || serial->rx_due || serial->rx_full)
        return UINT64_MAX;
    if (link->powerup_due)
        return link->powerup_next ? UINT64_MAX : link->powerup_due;
    return link->keys.count ? link->keys.due : UINT64_MAX;
}

bool dsp54_accif_transmit(Dsp54Accif *serial, uint64_t now,
                         uint32_t word_clocks, uint16_t word)
{
    if (serial->tx_due || !word_clocks || now >= UINT64_MAX - word_clocks)
        return false;
    serial->tx_shift = word;
    serial->tx_due = now + word_clocks;
    return true;
}

bool dsp54_accif_receive(Dsp54Accif *serial, uint64_t now,
                        uint32_t word_clocks, uint16_t word)
{
    if (serial->rx_due || serial->rx_full ||
        !word_clocks || now >= UINT64_MAX - word_clocks)
        return false;
    serial->rx_shift = word;
    serial->rx_due = now + word_clocks;
    return true;
}

bool dsp54_accif_read(Dsp54Accif *serial, uint16_t *word)
{
    if (!serial->rx_full)
        return false;
    *word = serial->rx_data;
    serial->rx_full = false;
    return true;
}

Dsp54AccifEvents dsp54_accif_service(Dsp54Accif *serial, uint64_t now)
{
    Dsp54AccifEvents events = {0};
    if (serial->tx_due && now >= serial->tx_due) {
        events.requests |= DSP54_ACCIF_P1_TX;
        events.transmitted = serial->tx_shift;
        serial->tx_due = 0;
    }
    if (serial->rx_due && now >= serial->rx_due) {
        events.requests |= DSP54_ACCIF_P1_RX;
        serial->rx_data = serial->rx_shift;
        serial->rx_full = true;
        serial->rx_due = 0;
    }
    return events;
}

static void schedule_powerup(Dsp54Mu4Link *link, uint64_t now)
{
    link->startup_phase = MU4_STARTUP_POWERUP;
    link->powerup_due = now < MU4_POWERUP_RTC ? MU4_POWERUP_RTC : now;
    link->finish_registration = false;
}

bool dsp54_mu4_link_queue_key(Dsp54Mu4Link *link, uint64_t now, uint8_t raw, bool down)
{
    return mu4_fbus_queue_key(&link->keys, now, raw, down);
}

static uint8_t mu4_next_sequence(Dsp54Mu4Controller *controller)
{
    controller->sequence = (controller->sequence + 1u) & 7u;
    return controller->sequence;
}

uint8_t dsp54_mu4_key_sequence(const Dsp54Mu4Controller *c, const Mu4FbusKeys *keys)
{
    if (!c || !c->board)
        return (keys->edge + 2u) & 7u;
    if (keys->next_word)
        return c->key_sequence; /* A retransmission keeps its original number. */
    return c->count ? c->sequence : (c->sequence + 1u) & 7u;
}

void dsp54_mu4_key_started(Dsp54Mu4Controller *c, uint8_t sequence)
{
    if (!c || !c->board)
        return;
    c->key_sequence = sequence;
    const uint8_t next = mu4_next_sequence(c);
    if (c->count) {
        /* The key took the sequence reserved by the unstarted reply.
         * Its sequence byte precedes optional padding. Apply the same
         * change to the two interleaved FBUS XOR checksums. */
        const uint16_t delta = (sequence ^ next) << ((c->reply[2] & 1u) ? 8 : 0);
        c->reply[c->count - 2u] ^= delta;
        c->reply[c->count - 1u] ^= delta;
    }
}

static void mu4_send_key_word(Mu4FbusKeys *keys, Dsp54Mu4Controller *controller,
                             Dsp54Accif *serial, uint64_t now, uint32_t word_clocks)
{
    if (!keys->count || now < keys->due || serial->rx_due || serial->rx_full)
        return;
    const uint8_t sequence = dsp54_mu4_key_sequence(controller, keys);
    unsigned index = keys->next_word == MU4_FBUS_KEY_WORDS ? 0 : keys->next_word;

    uint8_t frame[2u * (MU4_FBUS_KEY_WORDS - 1u)] = {0};
    mu4_fbus_key(frame, keys->raw[keys->head], keys->down[keys->head], sequence);
    uint16_t wire[MU4_FBUS_KEY_WORDS] = {0};
    for (unsigned i = 0; i + 1u < MU4_FBUS_KEY_WORDS; ++i) {
        wire[i] = (uint16_t)((frame[2u * i] << 8) | frame[2u * i + 1u]);
        wire[MU4_FBUS_KEY_WORDS - 1u] ^= wire[i];
    }
    if (!dsp54_accif_receive(serial, now, word_clocks, wire[index]))
        return;
    if (!keys->next_word)
        dsp54_mu4_key_started(controller, sequence);
    keys->next_word = (uint8_t)(index + 1u);
    if (keys->next_word == MU4_FBUS_KEY_WORDS)
        keys->due = now + word_clocks + MU4_FBUS_KEY_RETRY_RTC;
}

static void mu4_controller_frame(Dsp54Mu4Controller *controller, const uint8_t *payload,
                                 size_t length, uint64_t due)
{
    uint8_t response[90] = {0x1e, 0, 0x28, 0, 0, (uint8_t)(length + 4), 0xd2, 0x42};
    for (size_t i = 0; i < length; ++i)
        response[8 + i] = payload[i];
    response[length + 8] = 1;
    response[length + 9] = 0x40u | mu4_next_sequence(controller);
    const size_t words = (length + 11u) / 2u;
    uint16_t checksum = 0;
    for (size_t i = 0; i < words; ++i) {
        const uint16_t word = (uint16_t)((response[2u * i] << 8) | response[2u * i + 1u]);
        controller->reply[i] = word;
        checksum ^= word;
    }
    controller->reply[words] = checksum;
    controller->next = 0;
    controller->count = (uint8_t)(words + 1u);
    controller->reply_due = due;
    controller->processing = false;
}

static void mu4_link_ack(Dsp54Mu4Link *link, const uint8_t ack[MU4_FBUS_ACK_SIZE])
{
    uint16_t checksum = 0;
    for (size_t i = 0; i < MU4_FBUS_ACK_SIZE / 2u; ++i) {
        const uint16_t word = (uint16_t)((ack[2u * i] << 8) | ack[2u * i + 1u]);
        link->reply[i] = word;
        checksum ^= word;
    }
    link->reply[MU4_FBUS_ACK_SIZE / 2u] = checksum;
    link->reply_next = 0;
    link->reply_end = MU4_FBUS_ACK_WORDS;
}

static uint8_t mu4_reported_media_route(uint8_t route, bool stereo)
{
    /* The stereo plug supplies the FM antenna. Report loss of the radio
     * route so the handset asks the DSP to switch off the tuner. */
    return route == 1u && !stereo ? 0 : route;
}

static size_t mu4_controller_payload(const Dsp54Mu4Controller *controller,
                                     const Mu4Packet *packet, uint8_t *response)
{
    const size_t words = packet->length;
    const uint16_t *payload = packet->words;
    if (packet->mode_accepted) {
        /* In modes 0 and 1 the DSP acknowledges 2B at McBSP and applies
         * its local mode without an application reply. The handset takes
         * its request semaphore for 2B and releases it on an application
         * reply. The controller reports accepted mode using the 53 shape
         * present in the DSP's mode-2 path. */
        response[0] = (uint8_t)payload[0];
        response[1] = 0x53;
        response[2] = 1;
        response[3] = (uint8_t)payload[1];
        return 4;
    }
    if (payload[1] == 0x52u || payload[1] == 0x02u) {
        if (words != 10 || payload[0] > UINT8_MAX || payload[2] > UINT8_MAX ||
            payload[8] > UINT8_MAX || (payload[9] > UINT8_MAX && payload[9] != 0xbeefu))
            return 0;
        /* R060/R061 leave middle words of these status packets uninitialized.
         * The CMT reads FBUS bytes 12–13 as connector states and 14–15
         * as media states. This mapping is inferred from the two handlers.
         * An untouched second media word carries the resident's BEEF fill. */
        const bool stereo = mu4_board_stereo_inserted(controller->board);
        const uint8_t status[] = {
            (uint8_t)payload[0], (uint8_t)payload[1], (uint8_t)payload[2], 0,
            mu4_board_mono_inserted(controller->board), stereo,
            mu4_reported_media_route((uint8_t)payload[8], stereo),
            payload[9] == 0xbeefu ? 0 : (uint8_t)payload[9],
        };
        for (size_t i = 0; i < sizeof status; ++i)
            response[i] = status[i];
        return sizeof status;
    }

    return mu4_fbus_copy_octets(controller->last_request_valid,
                                controller->last_request_transaction,
                                controller->last_request_command, payload, words, response);
}

void dsp54_mu4_controller_bind(Dsp54Mu4Controller *controller, Mu4Board *board)
{
#ifdef DCT3_MU4_WORKER
    /* A baseband reset can retain U101. Finish any elapsed clocks without
     * copying the previous controller's pending replies into the new link. */
    mu4_worker_sync(mu4_board_worker(board), NULL);
#endif
    *controller = (Dsp54Mu4Controller){.board = board, .sequence = 1};
}

uint64_t dsp54_mu4_rejoin_deadline(const DspFbus *bus)
{
    if (!bus || !bus->cable_activity || bus->rx_due || dsp_fbus_input(bus) ||
        bus->cable_activity >= UINT64_MAX - MU4_REGISTRATION_RETRY_RTC)
        return UINT64_MAX;
    return bus->cable_activity + MU4_REGISTRATION_RETRY_RTC;
}

/* Stock NPM-5 keeps one active FBUS peer. On the shared virtual cable,
 * let U301 announce itself once after an idle registration interval.
 * This interval is estimated. A normal key or board frame already has
 * the same effect. Never replay POWER_UP_IND or restart the music DSP. */
void dsp54_mu4_rejoin(Dsp54Mu4Controller *controller, DspFbus *bus,
                      uint64_t now, bool busy, uint32_t wire_delay)
{
    if (!bus || !bus->cable_activity)
        return;
    if (busy || controller->count || !controller->ready) {
        bus->cable_activity = 0;
        return;
    }
    if (now >= UINT64_MAX - wire_delay || dsp54_mu4_rejoin_deadline(bus) > now)
        return;
    dsp54_mu4_controller_sync(controller);
    bus->cable_activity = 0;
    if (controller->count || dsp54_mu4_controller_jack_pending(controller))
        return;
    for (unsigned i = 0; i < MU4_FBUS_REGISTRATION_WORDS; ++i)
        controller->reply[i] = mu4_fbus_registration_word(i);
    controller->next = 0;
    controller->count = MU4_FBUS_REGISTRATION_WORDS;
    controller->processing = false;
    controller->sequence = 0; /* D0/04 starts a new sequence at 60. */
    controller->reply_due = now + wire_delay;
}

void dsp54_mu4_controller_sync(Dsp54Mu4Controller *controller)
{
#ifdef DCT3_MU4_WORKER
    mu4_worker_sync(mu4_board_worker(controller->board), controller);
#else
    (void)controller;
#endif
}

bool dsp54_mu4_controller_set_stereo(Dsp54Mu4Controller *controller, bool inserted)
{
    if (!controller->board)
        return false;
    dsp54_mu4_controller_sync(controller);
    mu4_board_set_stereo(controller->board, inserted);
    return true;
}

void dsp54_mu4_controller_set_mono(Dsp54Mu4Controller *controller, bool inserted)
{
    if (controller->board) {
        dsp54_mu4_controller_sync(controller);
        mu4_board_set_mono(controller->board, inserted);
    }
}

void dsp54_mu4_controller_tick(Dsp54Mu4Controller *controller, uint64_t now,
                               bool wire_busy, uint64_t startup_due)
{
    Mu4Board *board = controller->board;
    if (!board)
        return;
#ifdef DCT3_MU4_WORKER
    Mu4Worker *worker = mu4_board_worker(board);
    /* A future U301 registration or power-up deadline leaves the wire idle.
     * Join the board at the first due tick, before any word can be sent. */
    if (worker && !wire_busy && (!startup_due || now < startup_due) &&
        !dsp54_mu4_controller_jack_pending(controller) &&
        mu4_worker_schedule(worker, controller, now))
        return;
    mu4_worker_sync(worker, controller);
#else
    (void)wire_busy;
    (void)startup_due;
#endif
    if (mu4_board_next_service(board) <= now)
        mu4_board_advance(board, now);
    dsp54_mu4_controller_service(controller, now);
}

void dsp54_mu4_controller_service(Dsp54Mu4Controller *controller, uint64_t now)
{
    if (!controller->board)
        return;
    dsp54_mu4_controller_queue_jacks(controller, now);
    Mu4Packet packet;
    while (!controller->count && mu4_board_take_packet(controller->board, &packet)) {
        uint8_t response[MU4_FBUS_APP_MAX];
        const size_t length = mu4_controller_payload(controller, &packet, response);
        if (length) {
            if (response[0] == 0 && response[1] == 0x02u) {
                const Mu4MediaStatus media = {
                    .status = response[2],
                    .media = {response[6], response[7]},
                };
                const bool changed = mu4_board_update_media_status(controller->board, media);
                /* Report changes to U301's FBUS peer. Forwarding repeated DSP
                 * polls re-arms headset classification in the stock handset. */
                if (!changed)
                    continue;
            }
            /* Controller processing delay estimated from the diagnostic FBUS replay. */
            mu4_controller_frame(controller, response, length, now + 1300000u);
            controller->processing = true;
            if (length == 3 && response[1] == 0x77u && response[2] == 1u)
                controller->ready = true;
            /* U301 drives the source-select pins. Use the DSP's confirmed
             * radio state to model that GPIO change. */
            if (length == 5 && response[1] == 0x62u && response[2] == 1u && response[3] <= 1u)
                mu4_board_select_fm(controller->board, response[3] != 0);
            /* U602 selects UI_EAR on both channels with ADC_SEL2 high
             * and ADC_SEL1 low. Infer U301's pins from accepted mode 0.
             * The DSP still programs bypass, mute and headphone gain. */
            if (length == 4 && response[1] == 0x53u && response[2] == 1u)
                mu4_board_select_phone(controller->board, response[3] == 0);
        }
    }
}

bool dsp54_mu4_controller_jack_pending(const Dsp54Mu4Controller *controller)
{
    return controller && controller->ready &&
           (mu4_board_mono_inserted(controller->board) != controller->mono_reported ||
            mu4_board_stereo_inserted(controller->board) != controller->stereo_reported);
}

void dsp54_mu4_controller_queue_jacks(Dsp54Mu4Controller *controller, uint64_t now)
{
    if (!dsp54_mu4_controller_jack_pending(controller) || controller->count)
        return;
    const bool mono = mu4_board_mono_inserted(controller->board);
    const bool stereo = mu4_board_stereo_inserted(controller->board);
    Mu4MediaStatus media = mu4_board_media_status(controller->board);
    media.media[0] = mu4_reported_media_route(media.media[0], stereo);
    /* U301 reports HDC5_INT and ST_DET at bytes 12 and 13. Byte 10 is
     * zero for this local indication, with no DSP result to forward. */
    const uint8_t indication[] = {
        0, 2, 0, 0, mono, stereo, media.media[0], media.media[1],
    };
    mu4_controller_frame(controller, indication, sizeof indication, now);
    mu4_board_update_media_status(controller->board, media);
    controller->mono_reported = mono;
    controller->stereo_reported = stereo;
}

bool dsp54_mu4_controller_request(Dsp54Mu4Controller *controller, uint64_t now,
                                  const uint8_t *frame, size_t length, uint8_t *ack)
{
    const size_t request_size = mu4_fbus_application_request(frame, length);
    if (!request_size)
        return false;
    const uint8_t sequence = frame[length - 1u] & 7u;
    dsp54_mu4_controller_sync(controller);
    const uint8_t transaction = frame[8];
    const bool retry = controller->last_request_valid &&
        controller->last_request_seq == sequence &&
        controller->last_request_transaction == transaction &&
        controller->last_request_command == frame[9];
    if (!retry && !mu4_board_submit(controller->board, now, frame + 8, request_size))
        return false;
    controller->last_request_valid = true;
    controller->last_request_seq = sequence;
    controller->last_request_transaction = transaction;
    controller->last_request_command = frame[9];
    /* U301 terminates handset FBUS. McBSP has its own ACK. */
    const uint8_t body[] = {0x1e, 0, 0x28, 0x7f, 0, 2, 0, sequence};
    for (size_t i = 0; i < sizeof body; ++i)
        ack[i] = body[i];
    return true;
}

void dsp54_mu4_controller_transmitted(Dsp54Mu4Link *link, Dsp54Mu4Controller *controller,
                                      uint64_t now, uint16_t word)
{
    uint16_t index = link->frame_words;
    if (index == 0u && word >> 8 != 0x1eu)
        return;

    const bool has_board = controller && controller->board;
    uint8_t *frame = has_board ? controller->frame : link->frame;
    const size_t capacity = has_board ? sizeof controller->frame : sizeof link->frame;
    size_t pos = (size_t)index * 2u;
    if (pos < capacity)
        frame[pos] = (uint8_t)(word >> 8);
    if (pos + 1u < capacity)
        frame[pos + 1u] = (uint8_t)word;
    if (index == 2u) {
        /* The ROM6 receiver rejects declared payload lengths >= 492. */
        if (word >= 492u) {
            link->frame_words = 0;
            link->frame_xor = 0;
            return;
        }
        link->wire_words = (uint16_t)(4u + (word + 1u) / 2u);
    }
    link->frame_xor ^= word;
    if (++link->frame_words < 3u || link->frame_words < link->wire_words)
        return;

    uint8_t ack[MU4_FBUS_ACK_SIZE];
    size_t length = 6u + ((unsigned)frame[4] << 8) + frame[5];
    const bool valid = link->frame_xor == 0u;
    link->frame_xor = 0;
    link->frame_words = 0;
    if (!valid || length > capacity)
        return;
    Mu4FbusKeys *keys = &link->keys;
    const uint8_t key_sequence = has_board
        ? controller->key_sequence : keys->edge + 2u;
    if (keys->count && keys->next_word == MU4_FBUS_KEY_WORDS &&
        mu4_fbus_key_ack(frame, length, key_sequence)) {
        mu4_fbus_key_acked(keys, now);
        return;
    }
    const bool registration = mu4_fbus_registration_ack(frame, length, ack);
    if (!registration) {
        if (has_board) {
            if (link->reply_next == link->reply_end &&
                dsp54_mu4_controller_request(controller, now, frame, length, ack))
                mu4_link_ack(link, ack);
            return;
        }
        if (!mu4_fbus_request_ack(frame, length, ack))
            return;
    }
    if (link->reply_next != link->reply_end)
        return;
    if (registration && link->startup_phase == MU4_STARTUP_REGISTRATION) {
        if (link->powerup_next)
            link->finish_registration = true;
        else
            schedule_powerup(link, now);
    }

    mu4_link_ack(link, ack);
}

void dsp54_mu4_link_transmitted(Dsp54Mu4Link *link, uint64_t now, uint16_t word)
{
    dsp54_mu4_controller_transmitted(link, NULL, now, word);
}

void dsp54_mu4_controller_receive_next(Dsp54Mu4Link *link, Dsp54Mu4Controller *controller,
                                      Dsp54Accif *serial, uint64_t now, uint32_t word_clocks)
{
    const bool key_transmitting = link->keys.next_word && link->keys.next_word != MU4_FBUS_KEY_WORDS;
    const bool reply_transmitting = controller && controller->next;
    if (!link->powerup_next && !key_transmitting && !reply_transmitting &&
        link->reply_next < link->reply_end) {
        if (dsp54_accif_receive(serial, now, word_clocks, link->reply[link->reply_next]))
            ++link->reply_next;
        return;
    }
    if (!link->powerup_next && !key_transmitting)
        dsp54_mu4_controller_queue_jacks(controller, now);
    if (controller && controller->count && now >= controller->reply_due &&
        !link->powerup_next && !key_transmitting) {
        controller->processing = false;
        if (dsp54_accif_receive(serial, now, word_clocks, controller->reply[controller->next]) &&
            ++controller->next == controller->count) {
            controller->count = 0;
            controller->next = 0;
            controller->reply_due = 0;
        }
        return;
    }
    if (!link->powerup_due) {
        if (key_transmitting || dsp54_mu4_key_turn(controller, now))
            mu4_send_key_word(&link->keys, controller, serial, now, word_clocks);
        return;
    }
    if (now < link->powerup_due)
        return;
    const bool registration = link->startup_phase == MU4_STARTUP_REGISTRATION;
    const unsigned count = registration ? MU4_FBUS_REGISTRATION_WORDS : MU4_FBUS_POWERUP_WORDS;
    if (link->powerup_next >= count)
        return;
    const uint16_t word = registration ? mu4_fbus_registration_word(link->powerup_next)
                                       : mu4_fbus_powerup_word(link->powerup_next);
    if (dsp54_accif_receive(serial, now, word_clocks, word) && ++link->powerup_next == count) {
        link->powerup_next = 0;
        if (link->finish_registration)
            schedule_powerup(link, now + word_clocks);
        else
            link->powerup_due = registration ? now + word_clocks + MU4_REGISTRATION_RETRY_RTC : 0;
    }
}

void dsp54_mu4_link_receive_next(Dsp54Mu4Link *link, Dsp54Accif *serial,
                                uint64_t now, uint32_t word_clocks)
{
    dsp54_mu4_controller_receive_next(link, NULL, serial, now, word_clocks);
}
