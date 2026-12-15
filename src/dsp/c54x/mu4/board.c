#include "board.h"

#include "dsp/c54x/chips/vc5416/vc5416.h"
#include "codec.h"
#include "nand.h"
#include "phone.h"
#include "tuner.h"
#include "worker.h"

#include <stdlib.h>
#include <string.h>

enum {
    GPIOCR = 0x3c, GPIOSR = 0x3d,
    USB_ADDRESS_MASK = 0xe000, USB_ADDRESS = 0xc000, USB_COMMAND_PIN = 1,
    USB_SET_DMA = 0xfb, USB_DMA_ENABLE = 4, USB_DMA_AUTORELOAD = 0x10,
    CODEC_PORT = 1, HOST_PORT = 2,
    HOST_WAKE = 18, HOST_RINT = 22, HOST_XINT = 23, HOST_TX_REQUEST = 1u << 4,
    HOST_FRAME = 0x1e, HOST_ACK = 0x7f, HOST_SYNC = 0xaa, HOST_END = 0x55,
    HOST_WORD_CLOCKS = 768, MU4_CRYSTAL_HZ = 11995200, RTC_SHIFT = 16,
    PACKET_QUEUE_SIZE = 8, REQUEST_QUEUE_SIZE = 8,
    HOST_ACK_TIMEOUT_CLOCKS = 25000000, HOST_MAX_ATTEMPTS = 3,
    MAX_CATCHUP_CLOCKS = 450000000,
};

typedef struct Mu4HostRequest {
    uint64_t rtc_fixed;
    uint8_t bytes[MU4_MCBSP_PAYLOAD_WORDS];
    uint8_t length;
} Mu4HostRequest;

typedef struct {
    uint8_t handset_id, dsp_id, level;
    bool pending;
} Mu4Fade;

typedef struct Mu4Serial {
    uint16_t incoming[MU4_MCBSP_FRAME_WORDS], outgoing[MU4_MCBSP_FRAME_WORDS];
    Mu4Packet packets[PACKET_QUEUE_SIZE];
    Mu4HostRequest requests[REQUEST_QUEUE_SIZE];
    Mu4Fade fade;
    uint16_t tx_word, ack_sequence;
    unsigned count, sent, received;
    uint64_t next_word, request_deadline;
    uint8_t sequence, request_head, request_count, packet_head, packet_count;
    uint8_t attempts;
    bool tx_pending, ack_pending, failed;
} Mu4Serial;

struct Mu4Board {
    Mu4BoardPins pins;
#ifdef DCT3_MU4_WORKER
    Mu4Worker *worker;
#endif
    /* Keep the host's jack and deadline reads out of the worker's hot
     * register cache line. The ROM is read-only after initialization. */
    uint16_t rom[0x4000];
    Vc5416 chip;
    Mu4Nand nand;
    Mu4Tuner tuner;
    Mu4Codec codec;
    Mu4Serial host;
    Mu4MediaStatus media_status;
    uint16_t gpio_outputs;
    uint64_t codec_ready;
    Mu4SerialSink serial_sink;
    void *serial_opaque;
    Mu4AudioSink audio_sink;
    void *audio_opaque;
    uint64_t audio_at;
    unsigned audio_phase, word_in_frame, samples;
    int16_t line_input[2], headphone[2];
    uint8_t usb_command, usb_dma_config;
    Mu4Xear xear;
    enum { MU4_LINE, MU4_FM, MU4_PHONE } input;
    bool media_status_known;
    bool clock_failed;
    uint64_t rtc_fixed;
    uint32_t rtc_service_ticks;
    /* Eight extra fraction bits keep the accumulated RTC precise across
     * short and split grants. CLKMD supports rates up to 15 x CLKIN. */
    uint8_t rtc_fraction;
    uint64_t rtc_step[4 * 15 + 1];
};

static bool nand_selected(const Mu4Board *board, uint16_t address)
{
    return mu4_nand_selected(address, board->chip.data[GPIOCR], board->chip.data[GPIOSR]);
}

static void port_write(void *opaque, uint16_t address, uint16_t value, uint16_t pc)
{
    (void)pc;
    Mu4Board *board = opaque;
    if (nand_selected(board, address)) {
        mu4_nand_write(&board->nand, board->chip.data[GPIOSR] & MU4_NAND_CLE_ALE, (uint8_t)value);
    } else if ((address & USB_ADDRESS_MASK) == USB_ADDRESS) {
        if (address & USB_COMMAND_PIN) {
            board->usb_command = (uint8_t)value;
        } else if (board->usb_command == USB_SET_DMA && !(board->usb_dma_config & value & USB_DMA_ENABLE)) {
            /* The R060/R061 board test expects the enabled DMA setup to hold
             * while DMACK is inactive. A write with enable clear releases it. */
            board->usb_dma_config = (uint8_t)(value & ~USB_DMA_AUTORELOAD);
        }
    }
}

static uint16_t port_read(void *opaque, uint16_t address, uint16_t pc)
{
    (void)pc;
    Mu4Board *board = opaque;
    if (nand_selected(board, address))
        return mu4_nand_read(&board->nand);
    if ((address & (USB_ADDRESS_MASK | USB_COMMAND_PIN)) == USB_ADDRESS && board->usb_command == USB_SET_DMA)
        return board->usb_dma_config;
    return 0xff;
}

static uint16_t read_pcr(void *opaque, unsigned port, uint16_t value)
{
    Mu4Board *board = opaque;
    return port == CODEC_PORT ? mu4_tuner_read(&board->tuner, value, board->chip.cpu.cycles)
                              : value;
}

static void reg_write(void *opaque, uint16_t address, uint16_t old, uint16_t value)
{
    (void)old;
    Mu4Board *board = opaque;
    C54 *dsp = &board->chip.cpu;
    Mu4Serial *host = &board->host;
    if (address == GPIOSR)
        board->gpio_outputs = value & board->chip.data[GPIOCR];
    if (address == GPIOSR || address == GPIOCR)
        mu4_tuner_gpio(&board->tuner, board->gpio_outputs & board->chip.data[GPIOCR], dsp->cycles);

    switch (address) {
    case VC5416_DXR12:
        if (vc5416_tx_enabled(&board->chip, HOST_PORT)) {
            host->failed |= host->tx_pending;
            host->tx_word = value;
            host->tx_pending = true;
        }
        break;
    case VC5416_SPSD1:
        if ((board->chip.data[VC5416_SPSA1] & 31u) == VC5416_PCR)
            mu4_tuner_clock(&board->tuner, value, vc5416_rx_enabled(&board->chip, CODEC_PORT),
                            dsp->cycles);
        break;
    case VC5416_DXR11:
        if (vc5416_tx_enabled(&board->chip, CODEC_PORT)) {
            board->codec_ready = dsp->cycles + 128;
            mu4_codec_write(&board->codec, value);
        }
        break;
    default:
        break;
    }
}

static bool host_publish(Mu4Serial *host, const uint16_t *words, unsigned length, bool mode_accepted)
{
    if (host->packet_count == PACKET_QUEUE_SIZE)
        return false;
    const unsigned tail = (host->packet_head + host->packet_count) % PACKET_QUEUE_SIZE;
    Mu4Packet *packet = &host->packets[tail];
    memcpy(packet->words, words, length * sizeof *words);
    /* Translate only the transaction number of a real U101 result.
     * The serial observer above this layer sees the original words. */
    if (!mode_accepted && length == 5 && words[1] == 0x54 && host->fade.pending &&
        words[0] == host->fade.dsp_id) {
        packet->words[0] = host->fade.handset_id;
        host->fade.pending = false;
    }
    packet->length = (uint8_t)length;
    packet->mode_accepted = mode_accepted;
    ++host->packet_count;
    return true;
}

static void observe_serial(const Mu4Board *board, bool from_dsp, const uint16_t *words, unsigned count)
{
    if (board->serial_sink)
        board->serial_sink(board->serial_opaque, from_dsp, board->rtc_fixed >> RTC_SHIFT,
                           board->chip.cpu.cycles,
                           dsp_pll_read(&board->chip.pll, board->chip.cpu.cycles), words, count);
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
    uint16_t *packet = host->outgoing;
    if (!host->received && word != HOST_FRAME && word != HOST_ACK)
        return;
    packet[host->received++] = word;

    if (packet[0] == HOST_ACK) {
        if (host->received == 3) {
            if (host->request_deadline && packet[1] == host->sequence && word == HOST_END) {
                observe_serial(board, true, packet, 3);
                const Mu4HostRequest *request = &host->requests[host->request_head];
                if (request->length == 3u && request->bytes[1] == 0x2bu && request->bytes[2] <= 1u) {
                    const uint16_t mode[] = {request->bytes[0], request->bytes[2]};
                    host->failed |= !host_publish(host, mode, 2, true);
                }
                if (!host->fade.pending && request->length == 5 && request->bytes[1] == 0x2c &&
                    request->bytes[3] == 4 && request->bytes[4] == 2) {
                    const uint8_t id = request->bytes[0];
                    host->fade = (Mu4Fade){id, id, request->bytes[2], true};
                }
                host_finish_request(host);
            }
            host->received = 0;
        }
        return;
    }
    if (host->received < 2)
        return;
    const unsigned length = packet[1];
    if (length < 2 || length > MU4_MCBSP_PAYLOAD_WORDS ||
        (host->received == 3 && word != HOST_SYNC)) {
        host->received = 0;
        return;
    }
    if (host->received < length + 6)
        return;
    host->received = 0;
    uint16_t checksum = 0;
    for (unsigned i = 0; i < length + 5; ++i)
        checksum ^= packet[i];
    if (word != HOST_END || checksum)
        return;

    observe_serial(board, true, packet, length + 6);
    if (host->ack_pending) {
        host->failed = true;
        return;
    }
    if (!host_publish(host, packet + 3, length, false))
        return;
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
    host->incoming[count++] = checksum;
    host->incoming[count++] = HOST_END;
    host->count = count;
    host->sent = 0;
    host->request_deadline = 0;
}

static void host_step(Mu4Board *board)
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
            host->incoming[2] = HOST_END;
            host->sent = 0;
            host->count = 3;
            host->ack_pending = false;
        } else if (host->request_count && dsp->cycles >= host->request_deadline &&
                   !host->received && host->sent == host->count) {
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
        vc5416_receive(&board->chip, HOST_PORT, host->incoming[host->sent++]);
        c54_interrupt(dsp, 1u << (HOST_RINT - 16u));
        if (host->sent == host->count) {
            if (host->incoming[0] == HOST_FRAME)
                host->request_deadline = dsp->cycles + HOST_ACK_TIMEOUT_CLOCKS;
            observe_serial(board, false, host->incoming, host->count);
        }
    }
    host->next_word = dsp->cycles + HOST_WORD_CLOCKS;
}

static int16_t fm_tone(unsigned sample, unsigned frequency)
{
    const unsigned phase = sample * frequency % MU4_AUDIO_SAMPLE_HZ;
    const unsigned ramp = phase < MU4_AUDIO_SAMPLE_HZ / 2u ? phase : MU4_AUDIO_SAMPLE_HZ - phase;
    return (int16_t)((int)(ramp * 24000u / MU4_AUDIO_SAMPLE_HZ) - 6000);
}

static void board_audio_word(Mu4Board *board)
{
    const unsigned channel = board->word_in_frame;
    if (!channel) {
        const Mu4Tuner *tuner = &board->tuner;
        board->line_input[0] = board->line_input[1] = 0;
        const int16_t phone = mu4_xear_read(&board->xear, board->rtc_fixed >> RTC_SHIFT);
        if (board->input == MU4_PHONE) {
            board->line_input[0] = board->line_input[1] = phone;
        } else if (board->input == MU4_FM && board->pins.stereo_inserted && tuner->powered && !tuner->writing &&
            tuner->station && board->chip.cpu.cycles >= tuner->lock_at) {
            /* Synthetic programmes at the tuner's decoded AFLO and AFRO pins. */
            const unsigned station = (unsigned)(tuner->station - mu4_fm_stations);
            const int16_t left = fm_tone(board->audio_phase, 330u + 55u * station);
            const int16_t right = fm_tone(board->audio_phase, 515u + 55u * station);
            board->line_input[0] = left;
            board->line_input[1] = right;
            if (!tuner->station->stereo || (tuner->command & MU4_TUNER_FORCE_MONO))
                board->line_input[0] = board->line_input[1] = (int16_t)((left + right) / 2);
        }
        if (++board->audio_phase == MU4_AUDIO_SAMPLE_HZ)
            board->audio_phase = 0;
    }
    const int16_t line = board->line_input[channel];
    const int16_t adc = mu4_codec_adc(&board->codec, channel, line);
    int16_t dac;
    if (vc5416_mcbsp0_clock(&board->chip, adc, &dac))
        ++board->samples;
    board->headphone[channel] = board->pins.stereo_inserted
        ? mu4_codec_headphone(&board->codec, channel, line, dac) : 0;
    if (channel && board->audio_sink)
        board->audio_sink(board->audio_opaque,
                          board->pins.stereo_inserted ? board->rtc_fixed >> RTC_SHIFT : 0,
                          board->pins.stereo_inserted ? board->headphone[0] : 0,
                          board->headphone[1]);
}

static bool audio_clock_enabled(const Mu4Board *board)
{
    return board->codec.regs[MU4_CODEC_INTERFACE] == 0x53 &&
           board->codec.regs[MU4_CODEC_RATE] == 0x23;
}

static unsigned service_clocks(const Mu4Board *board, uint64_t rtc_limit, unsigned rate,
                               unsigned clock_budget)
{
    const C54 *dsp = &board->chip.cpu;
    const Mu4Serial *host = &board->host;
    /* The running interpreter checks interrupt eligibility before every
     * instruction, including through INTM changes. Only an idle grant
     * can span that check. A latched, masked request can last millions
     * of clocks while the player switches overlays. */
    if (dsp->nmi ||
        (dsp->idle && (dsp->ifr & dsp->imr)) || host->tx_pending ||
        (host->request_count && dsp->cycles >= host->request_deadline) || host->ack_pending ||
        host->sent != host->count)
        return 1;

    uint64_t distance = rtc_limit - board->rtc_fixed;
    uint64_t clocks = clock_budget;
    if (distance <= UINT64_MAX >> 8)
        clocks = 1 + ((distance << 8) - board->rtc_fraction - 1) / board->rtc_step[rate];
    /* During an ACK wait, a write to DXR1 will end the grant early.
     * Otherwise the host has nothing to send until the retry clock. */
    if (host->request_deadline > dsp->cycles && host->request_deadline - dsp->cycles < clocks)
        clocks = host->request_deadline - dsp->cycles;
    if (board->codec_ready > dsp->cycles && board->codec_ready - dsp->cycles < clocks)
        clocks = board->codec_ready - dsp->cycles;
    if (board->tuner.lock_at > dsp->cycles && board->tuner.lock_at - dsp->cycles < clocks)
        clocks = board->tuner.lock_at - dsp->cycles;
    if (audio_clock_enabled(board)) {
        const uint64_t deadline = board->audio_at;
        if (deadline <= dsp->cycles)
            return 1;
        if (deadline - dsp->cycles < clocks)
            clocks = deadline - dsp->cycles;
    }
    return clocks > clock_budget ? clock_budget : (unsigned)clocks;
}

static bool board_step(Mu4Board *board, uint64_t rtc_limit, unsigned clock_budget)
{
    C54 *dsp = &board->chip.cpu;
    const uint64_t before = dsp->cycles;
    const unsigned rate = vc5416_rate_quarters(&board->chip);
    const unsigned clocks = service_clocks(board, rtc_limit, rate, clock_budget);
    host_step(board);
    if (board->codec_ready && dsp->cycles >= board->codec_ready) {
        vc5416_transmitted(&board->chip, CODEC_PORT);
        board->codec_ready = 0;
    }
    if (!(board->chip.data[GPIOCR] & MU4_TUNER_STEREO)) {
        if (mu4_tuner_status_high(&board->tuner, dsp->cycles))
            board->chip.data[GPIOSR] |= MU4_TUNER_STEREO;
        else
            board->chip.data[GPIOSR] &= (uint16_t)~MU4_TUNER_STEREO;
    }

    C54Stop stop = vc5416_run_until(&board->chip, before + clocks);
    if (stop == C54_STOP_UNSUPPORTED || stop == C54_STOP_UNMAPPED || dsp->cycles == before)
        return false;
    /* The codec emits two words 16 crystal ticks apart every 272 ticks.
     * Rate is in quarters of CLKIN. Preserve the pending edge across a
     * DSP clock change, including the gap between stereo channels. */
    if (audio_clock_enabled(board)) {
        unsigned next_rate = vc5416_rate_quarters(&board->chip);
        if (!board->audio_at)
            board->audio_at = dsp->cycles + 68u * next_rate;
        else if (dsp->cycles >= board->audio_at) {
            board_audio_word(board);
            board->audio_at += (board->word_in_frame ? 64u : 4u) * next_rate;
            board->word_in_frame ^= 1;
        } else if (rate != next_rate) {
            uint64_t left = board->audio_at - dsp->cycles;
            board->audio_at = dsp->cycles + (left * next_rate + rate - 1) / rate;
        }
    } else {
        board->audio_at = 0;
        board->word_in_frame = 0;
    }
    uint64_t elapsed = (dsp->cycles - before) * board->rtc_step[rate] + board->rtc_fraction;
    board->rtc_fraction = (uint8_t)elapsed;
    board->rtc_fixed += elapsed >> 8;
    return !board->nand.failed && !board->chip.dma.failed && !board->host.failed;
}

Mu4Board *mu4_board_create(const uint8_t *resident, size_t resident_size,
                           const uint8_t *nand, size_t nand_size, uint32_t rtc_hz)
{
    if (rtc_hz < 1000)
        return NULL;
    Mu4Board *board = calloc(1, sizeof *board);
    if (!board)
        return NULL;
    Vc5416Pins pins = {
        .context = board, .read = port_read, .write = port_write,
        .register_write = reg_write, .read_pcr = read_pcr
    };
    if (!vc5416_boot_serial(&board->chip, pins, board->rom, resident, resident_size) ||
        !mu4_nand_load(&board->nand, nand, nand_size)) {
        mu4_board_destroy(board);
        return NULL;
    }
    /* The resident polls BIO after NAND commands. */
    board->chip.cpu.bio = mu4_nand_ready(&board->nand);
    mu4_codec_reset(&board->codec);
    mu4_xear_init(&board->xear, rtc_hz);
    board->rtc_service_ticks = rtc_hz / 1000u;
    board->pins.device_due = board->rtc_service_ticks;
    for (unsigned rate = 1; rate <= 4 * 15; ++rate)
        board->rtc_step[rate] = ((uint64_t)rtc_hz << (RTC_SHIFT + 8 + 2)) / (MU4_CRYSTAL_HZ * rate);
    return board;
}

#ifdef DCT3_MU4_WORKER
void mu4_board_set_issued_due(Mu4Board *board, uint64_t due)
{
    board->pins.issued_due = due;
}

Mu4Worker *mu4_board_worker(const Mu4Board *board)
{
    return board ? board->worker : NULL;
}

bool mu4_board_start_worker(Mu4Board *board)
{
    if (board && !board->worker)
        board->worker = mu4_worker_create(board->rtc_service_ticks);
    return mu4_board_worker(board) != NULL;
}

void mu4_board_stop_worker(Mu4Board *board)
{
    if (board) {
        mu4_worker_destroy(board->worker);
        board->worker = NULL;
    }
}
#endif

void mu4_board_destroy(Mu4Board *board)
{
    if (!board)
        return;
#ifdef DCT3_MU4_WORKER
    mu4_board_stop_worker(board);
#endif
    mu4_nand_destroy(&board->nand);
    free(board);
}

void mu4_board_set_stereo(Mu4Board *board, bool inserted)
{
    board->pins.stereo_inserted = inserted;
}

void mu4_board_set_mono(Mu4Board *board, bool inserted)
{
    board->pins.mono_inserted = inserted;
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

void mu4_board_select_fm(Mu4Board *board, bool selected)
{
    board->input = selected ? MU4_FM : MU4_LINE;
}

void mu4_board_select_phone(Mu4Board *board, bool selected)
{
    if (selected || board->input == MU4_PHONE)
        board->input = selected ? MU4_PHONE : MU4_LINE;
}

void mu4_board_xear(Mu4Board *board, uint64_t rtc, int16_t sample)
{
    mu4_xear_write(&board->xear, rtc, sample);
}

void mu4_board_set_serial_sink(Mu4Board *board, Mu4SerialSink sink, void *opaque)
{
    if (board) {
        board->serial_sink = sink;
        board->serial_opaque = opaque;
    }
}

void mu4_board_set_audio_sink(Mu4Board *board, Mu4AudioSink sink, void *opaque)
{
    if (board) {
        board->audio_sink = sink;
        board->audio_opaque = opaque;
    }
}

bool mu4_board_advance(Mu4Board *board, uint64_t rtc)
{
    if (!board || board->clock_failed || rtc > (UINT64_MAX >> RTC_SHIFT))
        return false;
    const uint64_t start = board->chip.cpu.cycles;
    const uint64_t limit = rtc << RTC_SHIFT;
    while (board->rtc_fixed < limit) {
        const uint64_t elapsed = board->chip.cpu.cycles - start;
        if (elapsed >= MAX_CATCHUP_CLOCKS)
            break;
        if (!board_step(board, limit, (unsigned)(MAX_CATCHUP_CLOCKS - elapsed))) {
            board->clock_failed = true;
            board->pins.device_due = UINT64_MAX;
            return false;
        }
    }
    /* U301 polls on the handset clock. The last U101 instruction may
     * cross that clock edge. Keep the overshoot on the DSP timeline,
     * without feeding it back into the next controller deadline. */
    const bool reached = board->rtc_fixed >= limit;
    const uint64_t serviced = reached ? rtc : board->rtc_fixed >> RTC_SHIFT;
    board->pins.device_due = serviced + board->rtc_service_ticks;
    return reached;
}

bool mu4_board_submit(Mu4Board *board, uint64_t rtc, const uint8_t *request, size_t length)
{
    if (!board || board->clock_failed || rtc > (UINT64_MAX >> RTC_SHIFT) ||
        !request || length < 2 || length > MU4_MCBSP_PAYLOAD_WORDS)
        return false;
    Mu4Serial *host = &board->host;
    if (host->request_count == REQUEST_QUEUE_SIZE)
        return false;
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

bool mu4_board_nand_dirty(const Mu4Board *board)
{
    return board && board->nand.dirty && !board->nand.failed;
}

size_t mu4_board_nand_size(const Mu4Board *board)
{
    return board ? mu4_nand_image_size(&board->nand) : 0;
}

bool mu4_board_nand_save(const Mu4Board *board, uint8_t *image, size_t length)
{
    return board && image && mu4_nand_save(&board->nand, image, length);
}
