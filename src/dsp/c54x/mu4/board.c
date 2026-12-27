#include "board_internal.h"

#include <stdlib.h>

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

/* McBSP2 records are asymmetric. Only the DSP appends 55 to its data
 * and ACK records. The length excludes sync, sequence and checksum.
 * The HLE consumes validated records. In firmware mode this same parser
 * is a passive monitor, never a gate on actual pin transfers. */
unsigned mu4_mcbsp_accept(Mu4McbspFrame *frame, bool from_dsp, uint16_t word)
{
    if (!frame->used && word != HOST_FRAME && word != HOST_ACK)
        return 0;
    uint16_t *packet = frame->words;
    packet[frame->used++] = word;
    if (frame->used < 2)
        return 0;
    const bool ack = packet[0] == HOST_ACK;
    unsigned length = packet[1];
    if (!ack && (length < 2 || length > MU4_MCBSP_PAYLOAD_WORDS ||
                 (frame->used == 3 && word != HOST_SYNC))) {
        frame->used = 0;
        return 0;
    }
    const unsigned count = (ack ? 2 : length + 5) + from_dsp;
    if (frame->used < count)
        return 0;
    frame->used = 0;
    if (from_dsp && word != HOST_END)
        return 0;
    if (!ack) {
        uint16_t checksum = 0;
        for (unsigned i = 0; i < length + 5; ++i)
            checksum ^= packet[i];
        if (checksum)
            return 0;
    }
    return count;
}

void mu4_observe_serial(const Mu4Board *board, bool from_dsp, const uint16_t *words, unsigned count)
{
    if (board->serial_sink)
        board->serial_sink(board->serial_opaque, from_dsp, board->rtc_fixed >> RTC_SHIFT,
                           board->chip.cpu.cycles,
                           dsp_pll_read(&board->chip.pll, board->chip.cpu.cycles), words, count);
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
        } else if (board->input == MU4_LINE && board->pins.line_inserted && board->line_source) {
            board->line_source(board->line_opaque, board->line_input);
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
        (dsp->idle && (dsp->ifr & dsp->imr)) || (host->tx_pending && !board->u301) ||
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
    if (!board->u301)
        mu4_hle_step(board);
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
    const Mu4Firmware images = {.resident = resident, .resident_size = resident_size};
    return mu4_board_create_profile(NULL, &images, nand, nand_size, rtc_hz);
}

bool mu4_dsp_start(Mu4Board *board, const uint8_t *table, size_t length)
{
    Vc5416Pins pins = {
        .context = board, .read = port_read, .write = port_write,
        .register_write = reg_write, .read_pcr = read_pcr
    };
    if (!table)
        vc5416_init(&board->chip, board->rom, pins);
    else if (!vc5416_boot_serial(&board->chip, pins, board->rom, table, length))
        return false;
    board->host = (Mu4Serial){.sequence = 7}; /* first request uses sequence zero */
    board->chip.cpu.bio = mu4_nand_ready(&board->nand);
    board->gpio_outputs = 0;
    board->samples = board->word_in_frame = 0;
    board->audio_at = board->codec_ready = 0;
    board->rtc_fraction = 0;
    mu4_codec_reset(&board->codec);
    return true;
}

Mu4Board *mu4_board_create_profile(const Mu4Profile *profile, const Mu4Firmware *images,
                                   const uint8_t *nand, size_t nand_size, uint32_t rtc_hz)
{
    if (!images || rtc_hz < 1000 || (!!images->u301 != !!images->u301_size) ||
        (!!images->maskrom != !!images->maskrom_size) || (images->maskrom && !images->u301))
        return NULL;
    Mu4Board *board = calloc(1, sizeof *board);
    if (!board)
        return NULL;
    board->rtc_hz = rtc_hz;
    board->audio_mode = 2;
    board->input = MU4_PHONE; /* U301 powers up with ADC_SEL2 high. */
    if (!mu4_nand_load(&board->nand, nand, nand_size) ||
        !(images->u301 ? mu4_u301_init(board, profile, images)
                       : images->resident && mu4_dsp_start(board, images->resident, images->resident_size))) {
        mu4_board_destroy(board);
        return NULL;
    }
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
    free(board->u301);
    mu4_nand_destroy(&board->nand);
    free(board);
}

Mu4Input mu4_board_input(const Mu4Board *board)
{
    return board->input;
}

bool mu4_board_jack(const Mu4Board *board, Mu4Jack jack, bool *inserted)
{
    if (!board || !inserted)
        return false;
    switch (jack) {
    case MU4_JACK_STEREO: *inserted = board->pins.stereo_inserted; break;
    case MU4_JACK_MONO: *inserted = board->pins.mono_inserted; break;
    case MU4_JACK_LINE: *inserted = board->pins.line_inserted; break;
    default: return false;
    }
    return true;
}

bool mu4_board_set_jack(Mu4Board *board, Mu4Jack jack, bool inserted)
{
    if (!board)
        return false;
    bool *contact;
    switch (jack) {
    case MU4_JACK_STEREO: contact = &board->pins.stereo_inserted; break;
    case MU4_JACK_MONO: contact = &board->pins.mono_inserted; break;
    case MU4_JACK_LINE: contact = &board->pins.line_inserted; break;
    default: return false;
    }
    if (*contact == inserted)
        return true;
    *contact = inserted;
    board->pins.jack_due = 0;
    if (board->u301)
        mu4_u301_jacks(board);
    return true;
}

void mu4_board_set_stereo(Mu4Board *board, bool inserted)
{
    mu4_board_set_jack(board, MU4_JACK_STEREO, inserted);
}

void mu4_board_set_mono(Mu4Board *board, bool inserted)
{
    mu4_board_set_jack(board, MU4_JACK_MONO, inserted);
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

void mu4_board_set_line_source(Mu4Board *board, Mu4LineSource source, void *opaque)
{
    if (board) {
        board->line_source = source;
        board->line_opaque = opaque;
    }
}

void mu4_board_set_audio_sink(Mu4Board *board, Mu4AudioSink sink, void *opaque)
{
    if (board) {
        board->audio_sink = sink;
        board->audio_opaque = opaque;
    }
}

bool mu4_dsp_advance(Mu4Board *board, uint64_t rtc)
{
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
    return board->rtc_fixed >= limit;
}

bool mu4_board_advance(Mu4Board *board, uint64_t rtc)
{
    if (!board || board->clock_failed || rtc > (UINT64_MAX >> RTC_SHIFT))
        return false;
    const bool reached = board->u301 ? mu4_u301_advance(board, rtc) : mu4_dsp_advance(board, rtc);
    if (board->clock_failed) {
        board->pins.device_due = UINT64_MAX;
        return false;
    }
    /* U301 polls on the handset clock. The last U101 instruction may
     * cross that clock edge. Keep the overshoot on the DSP timeline,
     * without feeding it back into the next controller deadline. */
    const uint64_t serviced = reached ? rtc : board->rtc_fixed >> RTC_SHIFT;
    board->pins.device_due = serviced + board->rtc_service_ticks;
    return reached;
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
