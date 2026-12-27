/* U301 high-level emulation. This is the sole McBSP2 peer when no
 * controller ROM is installed. U101 always runs its own program. */
#include "board_internal.h"

#include <string.h>

static bool host_publish(Mu4Serial *host, const uint16_t *words, unsigned length, bool local)
{
    if (host->packet_count == PACKET_QUEUE_SIZE)
        return false;
    const unsigned tail = (host->packet_head + host->packet_count) % PACKET_QUEUE_SIZE;
    Mu4Packet *packet = &host->packets[tail];
    memcpy(packet->words, words, length * sizeof *words);
    /* Translate only the transaction number of a real U101 result.
     * The serial observer above this layer sees the original words. */
    if (!local && length == 5 && words[1] == 0x54 && host->fade.pending &&
        words[0] == host->fade.dsp_id) {
        packet->words[0] = host->fade.handset_id;
        host->fade.pending = false;
    }
    packet->length = (uint8_t)length;
    packet->local = local;
    ++host->packet_count;
    return true;
}

static void host_finish_request(Mu4Serial *host)
{
    host->request_head = (host->request_head + 1u) % REQUEST_QUEUE_SIZE;
    --host->request_count;
    host->attempts = 0;
    host->request_deadline = 0;
}

static void host_receive_word(Mu4Board *board, uint16_t word)
{
    Mu4Serial *host = &board->host;
    unsigned count = mu4_mcbsp_accept(&host->outgoing, true, word);
    if (!count)
        return;
    const uint16_t *packet = host->outgoing.words;
    if (packet[0] == HOST_ACK) {
        if (host->request_deadline && packet[1] == host->sequence) {
            mu4_observe_serial(board, true, packet, count);
            const Mu4HostRequest *request = &host->requests[host->request_head];
            if (!host->fade.pending && request->length == 5 && request->bytes[1] == 0x2c &&
                request->bytes[3] == 4 && request->bytes[4] == 2) {
                const uint8_t id = request->bytes[0];
                host->fade = (Mu4Fade){id, id, request->bytes[2], true};
            }
            host_finish_request(host);
        }
        return;
    }

    const unsigned length = packet[1];
    mu4_observe_serial(board, true, packet, count);
    if (host->ack_pending) {
        host->failed = true;
        return;
    }
    if (!host_publish(host, packet + 3, length, false))
        return;
    /* AUDIO_MSG releases the line input on both completion records,
     * including an unsuccessful 40 result. */
    if (packet[4] == 0x68 || packet[4] == 0x6a)
        board->input = MU4_DISCONNECTED;
    /* R060/R061 restart the playback overlay at a new title. This can
     * cancel a timed fade after the serial ACK and before its 54 result.
     * U301 recovery is inferred. Resubmit only that absolute target
     * once. U101 discards a repeated application ID even with a fresh
     * McBSP sequence. Leave the next handset ID available. */
    if (!packet[3] && packet[4] == 0x03 && !host->request_count &&
        host->fade.pending && host->fade.handset_id == host->fade.dsp_id) {
        Mu4Fade fade = host->fade;
        fade.dsp_id = fade.handset_id == 0x80 ? 0x40 : fade.handset_id ^ 0x80;
        const uint8_t retry[] = {fade.dsp_id, 0x2c, fade.level, 4, 2};
        if (mu4_board_submit(board, board->rtc_fixed >> RTC_SHIFT, retry, sizeof retry))
            host->fade = fade;
    }
    host->ack_sequence = packet[length + 3];
    host->ack_pending = true;
}

static void host_start_request(Mu4Serial *host, const Mu4HostRequest *request)
{
    unsigned count = 0;
    host->incoming[count++] = HOST_FRAME;
    host->incoming[count++] = request->length;
    host->incoming[count++] = HOST_SYNC;
    for (unsigned i = 0; i < request->length; ++i)
        host->incoming[count++] = request->bytes[i];
    /* Keep this queue entry and its sequence until U101 acknowledges it.
     * The receiver can consume every word but lose the packet while the
     * playback overlay restarts. The U301 retry budget is inferred. */
    if (!host->attempts)
        host->sequence = (host->sequence + 1u) & 7u;
    ++host->attempts;
    host->incoming[count++] = host->sequence;
    uint16_t checksum = 0;
    for (unsigned i = 0; i < count; ++i)
        checksum ^= host->incoming[i];
    /* Only U101 appends 55. The U301 transfer ends at the XOR byte. */
    host->incoming[count++] = checksum;
    host->count = count;
    host->sent = 0;
    host->request_deadline = 0;
}

void mu4_hle_step(Mu4Board *board)
{
    C54 *dsp = &board->chip.cpu;
    Mu4Serial *host = &board->host;
    if (dsp->cycles < host->next_word || board->samples < 256)
        return;
    if (host->tx_pending && (board->chip.data[GPIOSR] & HOST_TX_REQUEST)) {
        host_receive_word(board, host->tx_word);
        host->tx_pending = false;
        vc5416_transmitted(&board->chip, HOST_PORT);
        c54_interrupt(dsp, 1u << (HOST_XINT - 16u));
    } else {
        if (host->ack_pending && host->sent == host->count) {
            host->incoming[0] = HOST_ACK;
            host->incoming[1] = host->ack_sequence;
            host->sent = 0;
            host->count = 2;
            host->ack_pending = false;
        } else if (host->request_count && dsp->cycles >= host->request_deadline &&
                   !host->outgoing.used && host->sent == host->count) {
            if (host->attempts == HOST_MAX_ATTEMPTS) {
                host_finish_request(host);
                return;
            }
            const Mu4HostRequest *request = &host->requests[host->request_head];
            if (board->rtc_fixed >= request->rtc_fixed) {
                /* U301 P4.6 drives UC_DSP_INT into U101 INT2. Wake the
                 * DSP before clocking McBSP2 words after IDLE3. */
                if (dsp->idle == 3u) {
                    c54_interrupt(dsp, 1u << (HOST_WAKE - 16u));
                    host->next_word = dsp->cycles + HOST_WORD_CLOCKS;
                    return;
                }
                host_start_request(host, request);
            }
        }
        if (host->sent == host->count || !vc5416_rx_enabled(&board->chip, HOST_PORT) ||
            !(dsp->imr & (1u << (HOST_RINT - 16u))) || (dsp->ifr & (1u << (HOST_RINT - 16u))))
            return;
        if (!vc5416_receive_irq(&board->chip, HOST_PORT, host->incoming[host->sent++],
                                1u << (HOST_RINT - 16u))) {
            host->failed = true;
            return;
        }
        if (host->sent == host->count) {
            if (host->incoming[0] == HOST_FRAME)
                host->request_deadline = dsp->cycles + HOST_ACK_TIMEOUT_CLOCKS;
            mu4_observe_serial(board, false, host->incoming, host->count);
        }
    }
    host->next_word = dsp->cycles + HOST_WORD_CLOCKS;
}

static uint8_t jack_contacts(const Mu4BoardPins *pins)
{
    return pins->mono_inserted | (pins->stereo_inserted << 1) | (pins->line_inserted << 2);
}

bool mu4_board_jacks_pending(const Mu4Board *board)
{
    return board && !board->u301 && jack_contacts(&board->pins) != board->pins.jack_reported;
}

bool mu4_board_scan_jacks(Mu4Board *board, uint64_t now, bool busy)
{
    if (!mu4_board_jacks_pending(board))
        return false;
    /* The analogue path follows the switch immediately. R060/R061 took
     * 29–34 ms to report it. Restart on every edge, even between polls. */
    enum { PLUG_SCAN_MS = 30 };
    Mu4BoardPins *pins = &board->pins;
    if (!pins->jack_due) {
        uint64_t delay = ((uint64_t)board->rtc_hz * PLUG_SCAN_MS + 999u) / 1000u;
        pins->jack_due = now > UINT64_MAX - delay ? UINT64_MAX : now + delay;
        return false;
    }
    if (busy || now < pins->jack_due)
        return false;
    pins->jack_reported = jack_contacts(pins);
    pins->jack_due = 0;
    return true;
}

uint8_t mu4_board_audio_mode(const Mu4Board *board)
{
    return board->audio_mode;
}

Mu4MediaStatus mu4_board_media_status(const Mu4Board *board)
{
    return board->media_status;
}

bool mu4_board_update_media_status(Mu4Board *board, Mu4MediaStatus status)
{
    const Mu4MediaStatus old = board->media_status;
    if (board->media_status_known && old.status == status.status &&
        old.media[0] == status.media[0] && old.media[1] == status.media[1])
        return false;
    board->media_status = status;
    board->media_status_known = true;
    return true;
}

/* AUDIO_MSG drives the two analogue select lines as the command arrives.
 * A connected plug only supplies a signal to the corresponding input.
 * In mode 1 the last media status determines whether to restore FM. */
static void select_input(Mu4Board *board, const uint8_t *request, size_t length)
{
    switch (request[1]) {
    case 0x2b:
        if (length != 3 || request[2] > 2)
            return;
        board->audio_mode = request[2];
        if (request[2] == 0)
            board->input = MU4_PHONE;
        else if (request[2] == 2 || board->media_status.media[0] == 2)
            board->input = MU4_DISCONNECTED;
        else if (board->media_status.media[0] == 1)
            board->input = MU4_FM;
        break;
    case 0x39:
    case 0x3a:
        if (length < 3)
            return;
        if (request[2] == 1)
            board->input = MU4_FM;
        else
            board->input = request[1] == 0x39 ? MU4_LINE : MU4_DISCONNECTED;
        break;
    case 0x40:
    case 0x42:
        board->input = MU4_LINE;
        break;
    }
}

bool mu4_board_submit(Mu4Board *board, uint64_t rtc, const uint8_t *request, size_t length)
{
    if (!board || board->u301 || board->clock_failed || rtc > (UINT64_MAX >> RTC_SHIFT) ||
        !request || length < 2 || length > MU4_MCBSP_PAYLOAD_WORDS)
        return false;
    Mu4Serial *host = &board->host;
    /* PLUG_SCAN answers 2A from the four contacts and cached media.
     * AUDIO_MSG accepts modes 0/1 locally and also forwards 2B to U101.
     * Mode 2 waits for the DSP's own application result. */
    if (length == 2 && request[1] == 0x2a) {
        const uint16_t status[] = {request[0], 0x52};
        return host_publish(host, status, 2, true);
    }
    if (host->request_count == REQUEST_QUEUE_SIZE)
        return false;
    if (length == 3 && request[1] == 0x2b && request[2] <= 2) {
        const uint16_t mode[] = {request[0], 0x53, 1, request[2]};
        if (request[2] != 2 && !host_publish(host, mode, 4, true))
            return false;
    }
    select_input(board, request, length);
    host->fade.pending = false;
    const unsigned tail = (host->request_head + host->request_count) % REQUEST_QUEUE_SIZE;
    Mu4HostRequest *queued = &host->requests[tail];
    queued->rtc_fixed = rtc << RTC_SHIFT;
    queued->length = (uint8_t)length;
    memcpy(queued->bytes, request, length);
    ++host->request_count;
    return true;
}

bool mu4_board_take_packet(Mu4Board *board, Mu4Packet *packet)
{
    Mu4Serial *host = &board->host;
    if (!host->packet_count)
        return false;
    *packet = host->packets[host->packet_head];
    host->packet_head = (host->packet_head + 1u) % PACKET_QUEUE_SIZE;
    --host->packet_count;
    return true;
}
