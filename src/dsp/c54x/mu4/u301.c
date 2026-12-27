/* NPM-5 MU4 interconnect. U301 owns the keypad, jack sense, source
 * select, DSP reset, its bit-clocked McBSP2 peer and the handset UART. */
#include "board_internal.h"
#include "hw/msp430/f135.h"
#include "dsp/host/dsp_mu4_fbus.h"

#include <stdlib.h>
#include <string.h>

enum {
    ST_DET = 1, LINE_DET = 2, HDC5_INT = 8, DSP_HD4 = 0x40, DSP_XF = 0x40,
    DSP_RESET_N = 8, DSP_INT_N = 0x40, DSP_DR = 8, DSP_DX = 0x80,
    TB_CLOCK_IRQ = 0x10, UART_BAUD = 115200, RX_SIZE = 512, FRAMES = 8
};

typedef struct {
    uint16_t words[MU4_WIRE_WORDS];
    unsigned count;
} Frame;

typedef struct Mu4U301 {
    Msp430F135 chip;
    Mu4Profile profile;
    uint8_t program[MU4_U301_BYTES], rows[8];
    uint8_t rx[RX_SIZE], outgoing[2 * MU4_WIRE_WORDS];
    unsigned head, count, used, frame_head, frame_count;
    uint64_t rx_due, rtc;
    Frame frames[FRAMES];
    Mu4McbspFrame monitor[2];
    /* Track the boundary between the TI boot stream and framed messages. */
    uint8_t table[MU4_U301_BYTES];
    unsigned length, next_count;
    uint8_t in_bits, out_bits, shift;
    bool maskrom, running, released;
    uint32_t tx_bytes, rx_bytes, to_dsp, from_dsp, overruns;
} Mu4U301;

_Static_assert((int)MU4_U301_BYTES == (int)F135_PROGRAM_SIZE, "F135 flash size");

static uint64_t scale(uint64_t t, unsigned from, unsigned to)
{
    return (t / from) * to + (t % from) * to / from;
}

static uint64_t rtc_now(const Mu4Board *board)
{
    const Msp430F135 *m = &board->u301->chip;
    return scale(m->now, m->mclk_hz, board->rtc_hz);
}

/* A DSP pin may be sampled well inside a handset service grant. Run
 * through all preceding U101 edges before reading or changing that pin. */
static void sync_dsp(Mu4Board *board)
{
    if (board->u301->running && !board->clock_failed && !mu4_dsp_advance(board, rtc_now(board)))
        board->clock_failed = true;
}

static void reset_pin(Mu4Board *board, bool release)
{
    Mu4U301 *m = board->u301;
    sync_dsp(board);
    m->monitor[0].used = m->monitor[1].used = 0;
    m->released = release;
    m->running = false;
    m->length = m->in_bits = m->out_bits = 0;
    m->next_count = release ? 14 : 0;
    board->rtc_fixed = rtc_now(board) << RTC_SHIFT;
    if (release && m->maskrom) {
        m->running = mu4_dsp_start(board, NULL, 0);
        board->clock_failed |= !m->running;
    }
}

static bool boot_byte(Mu4Board *board, uint8_t value)
{
    Mu4U301 *m = board->u301;
    if (!m->released || m->length == sizeof m->table)
        return false;
    m->table[m->length++] = value;
    if (m->length != m->next_count + 2)
        return true;
    unsigned words = (m->table[m->next_count] << 8) | value;
    if (words) {
        m->next_count += 6 + 2 * words;
        return m->next_count + 2 <= sizeof m->table;
    }
    m->next_count = 0;
    if (m->maskrom)
        return true;
    board->rtc_fixed = rtc_now(board) << RTC_SHIFT;
    m->running = mu4_dsp_start(board, m->table, m->length);
    return m->running;
}

static void observe(Mu4Board *board, bool from_dsp, uint16_t word)
{
    if (!board->serial_sink)
        return;
    Mu4McbspFrame *frame = &board->u301->monitor[from_dsp];
    unsigned count = mu4_mcbsp_accept(frame, from_dsp, word);
    if (count)
        mu4_observe_serial(board, from_dsp, frame->words, count);
}

static void dsp_input(Mu4Board *board, uint8_t value)
{
    Mu4U301 *m = board->u301;
    ++m->to_dsp;
    const bool booting = m->next_count != 0;
    if (booting) {
        /* With a mask ROM the table parser is a passive observer. Raw
         * code words can resemble ACKs. Clock every byte into the real
         * receiver even when the table is malformed. */
        bool ok = boot_byte(board, value);
        if (!m->maskrom) {
            board->clock_failed |= !ok;
            return;
        }
        if (!ok)
            m->next_count = 0;
    }
    if (!m->running)
        return;
    sync_dsp(board);
    if (!vc5416_receive_irq(&board->chip, HOST_PORT, value, 1u << (HOST_RINT - 16)))
        ++m->overruns;
    if (!booting)
        observe(board, false, value);
}

static bool dsp_output(Mu4Board *board)
{
    Mu4U301 *m = board->u301;
    if (!m->running)
        return false;
    if (!m->in_bits)
        sync_dsp(board);
    if (!board->host.tx_pending)
        return false;
    bool bit = (board->host.tx_word >> (7 - m->in_bits)) & 1;
    if (++m->in_bits == 8) {
        sync_dsp(board);
        m->in_bits = 0;
        ++m->from_dsp;
        observe(board, true, board->host.tx_word);
        board->host.tx_pending = false;
        vc5416_transmitted(&board->chip, HOST_PORT);
        c54_interrupt(&board->chip.cpu, 1u << (HOST_XINT - 16));
    }
    return bit;
}

static uint8_t read_port(void *opaque, const Msp430F135 *chip, unsigned port, uint8_t pins)
{
    Mu4Board *board = opaque;
    Mu4U301 *m = board->u301;
    switch (port) {
    case 1: {
        uint8_t driven = chip->port[4].dir & chip->port[4].out;
        for (unsigned col = 0; driven; ++col, driven >>= 1)
            if (driven & 1)
                pins |= m->rows[col];
        break;
    }
    case 2:
        sync_dsp(board);
        if (m->running && (board->gpio_outputs & HOST_TX_REQUEST))
            pins |= DSP_HD4;
        break;
    case 3:
        sync_dsp(board);
        if (!m->released || (m->running && (board->chip.cpu.st1 & C54_XF)))
            pins |= DSP_XF;
        break;
    case 4:
        if ((chip->timer[F135_TB].cctl[0] & TB_CLOCK_IRQ) && dsp_output(board))
            pins |= DSP_DX;
        break;
    }
    return pins;
}

static void write_port(void *opaque, const Msp430F135 *chip, unsigned port, uint8_t old)
{
    Mu4Board *board = opaque;
    Mu4U301 *m = board->u301;
    uint8_t value = chip->port[port - 1].out;
    if (port == 6) {
        if ((old ^ value) & DSP_RESET_N)
            reset_pin(board, value & DSP_RESET_N);
        if ((old ^ value) & 3) {
            sync_dsp(board);
            board->input = value & 3;
        }
    } else if (port == 4) {
        if (m->running && (old & DSP_INT_N) && !(value & DSP_INT_N)) {
            sync_dsp(board);
            c54_interrupt(&board->chip.cpu, 1u << (HOST_WAKE - 16));
        }
        /* Each Timer_B service writes one data bit, including repeats.
         * P4.1 and P4.2 provide the frame sync and bit clock. */
        if ((chip->timer[F135_TB].cctl[0] & TB_CLOCK_IRQ) &&
            (chip->port[3].dir & DSP_DR) && (chip->port[3].sel & 6) == 6) {
            m->shift = (uint8_t)((m->shift << 1) | !!(value & DSP_DR));
            if (++m->out_bits == 8) {
                m->out_bits = 0;
                dsp_input(board, m->shift);
            }
        }
    }
}

/* Collect complete UART frames. Include the original checksums on AccIF,
 * and discard invalid frames before they could reach the MDI adapter. */
static void transmit(void *opaque, const Msp430F135 *chip, uint8_t value)
{
    (void)chip;
    Mu4U301 *m = ((Mu4Board *)opaque)->u301;
    ++m->tx_bytes;
    uint8_t *p = m->outgoing;
    if (!m->used && value != 0x1e)
        return;
    p[m->used++] = value;
    if (m->used < 6)
        return;
    unsigned payload = ((unsigned)p[4] << 8) | p[5];
    unsigned total = 8 + payload + (payload & 1);
    if (6 + payload > MU4_FBUS_APP_FRAME_MAX || total > sizeof m->outgoing) {
        m->used = 0;
        return;
    }
    if (m->used < total)
        return;
    m->used = 0;
    if (m->frame_count == FRAMES) {
        ++m->overruns;
        return;
    }
    Frame *frame = &m->frames[(m->frame_head + m->frame_count) % FRAMES];
    frame->count = total / 2;
    uint16_t checksum = 0;
    for (unsigned i = 0; i < frame->count; ++i) {
        frame->words[i] = (uint16_t)((p[2*i] << 8) | p[2*i+1]);
        checksum ^= frame->words[i];
    }
    if (!checksum)
        ++m->frame_count;
}

bool mu4_u301_init(Mu4Board *board, const Mu4Profile *profile, const Mu4Firmware *images)
{
    if (!profile || images->u301_size != MU4_U301_BYTES ||
        (images->maskrom && images->maskrom_size != MU4_MASKROM_BYTES))
        return false;
    const uint8_t *reset = images->u301 + MU4_U301_BYTES - 2;
    if ((reset[0] & 1) || ((reset[1] << 8) | reset[0]) < F135_PROGRAM_BASE)
        return false;
    Mu4U301 *m = calloc(1, sizeof *m);
    if (!m)
        return false;
    board->u301 = m;
    m->profile = *profile;
    memcpy(m->program, images->u301, sizeof m->program);
    m->maskrom = images->maskrom != NULL;
    if (m->maskrom)
        for (unsigned i = 0; i < MU4_MASKROM_BYTES / 2; ++i)
            board->rom[i] = (uint16_t)((images->maskrom[2*i] << 8) | images->maskrom[2*i+1]);
    F135Pins pins = {board, read_port, write_port, transmit};
    if (!f135_init(&m->chip, m->program, sizeof m->program, profile->mclk_hz, profile->crystal_hz, pins))
        return false;
    board->pins.firmware = true;
    f135_input(&m->chip, 2, 0x80, 0x80);
    f135_input(&m->chip, 3, 0x08, 0x08);
    return true;
}

void mu4_u301_jacks(Mu4Board *board)
{
    uint8_t pins = (board->pins.stereo_inserted ? ST_DET : 0) |
                   (board->pins.line_inserted ? LINE_DET : 0) |
                   (board->pins.mono_inserted ? HDC5_INT : 0);
    f135_input(&board->u301->chip, 2, ST_DET | LINE_DET | HDC5_INT, pins);
}

bool mu4_board_key(Mu4Board *board, uint8_t raw, bool down)
{
    if (!mu4_board_has_u301(board) || !raw || raw > MU4_KEY_CONTACTS)
        return false;
    Mu4U301 *m = board->u301;
    uint8_t col = m->profile.key[raw].column;
    uint8_t mask = m->profile.key[raw].row_mask;
    if (!mask || col >= 8)
        return false;
    if (down)
        m->rows[col] |= mask;
    else
        m->rows[col] &= ~mask;
    return true;
}

static unsigned character_clocks(const Mu4U301 *m)
{
    return (10 * m->chip.mclk_hz + UART_BAUD - 1) / UART_BAUD;
}

bool mu4_board_receive(Mu4Board *board, uint64_t rtc, const uint8_t *bytes, size_t count)
{
    if (!mu4_board_has_u301(board) || !bytes || !count || count > RX_SIZE ||
        !mu4_board_advance(board, rtc))
        return false;
    Mu4U301 *m = board->u301;
    if (count > RX_SIZE - m->count) {
        ++m->overruns;
        return false;
    }
    if (!m->count)
        m->rx_due = m->chip.now + character_clocks(m);
    for (size_t i = 0; i < count; ++i)
        m->rx[(m->head + m->count++) % RX_SIZE] = bytes[i];
    return true;
}

unsigned mu4_board_take_wire(Mu4Board *board, uint16_t words[MU4_WIRE_WORDS])
{
    if (!words || !mu4_board_has_u301(board) || !board->u301->frame_count)
        return 0;
    Mu4U301 *m = board->u301;
    Frame *f = &m->frames[m->frame_head];
    memcpy(words, f->words, f->count * sizeof *words);
    m->frame_head = (m->frame_head + 1) % FRAMES;
    --m->frame_count;
    return f->count;
}

bool mu4_u301_advance(Mu4Board *board, uint64_t rtc)
{
    Mu4U301 *m = board->u301;
    if (rtc <= m->rtc)
        return true;
    /* Bound a single catch-up even if U101 is held in reset. */
    uint64_t limit = m->rtc + 2u * (uint64_t)board->rtc_hz;
    if (limit > rtc)
        limit = rtc;
    uint64_t target = scale(limit, board->rtc_hz, m->chip.mclk_hz);
    while (m->chip.now < target && !board->clock_failed) {
        uint64_t next = m->count && m->rx_due < target ? m->rx_due : target;
        if (f135_run_until(&m->chip, next) != MSP430_OK) {
            board->clock_failed = true;
            return false;
        }
        if (m->count && next == m->rx_due) {
            if (m->chip.uart.unread)
                ++m->overruns;
            if (f135_receive(&m->chip, m->rx[m->head]))
                ++m->rx_bytes;
            m->head = (m->head + 1) % RX_SIZE;
            --m->count;
            m->rx_due += character_clocks(m);
        }
    }
    m->rtc = limit;
    if (!m->running)
        board->rtc_fixed = limit << RTC_SHIFT;
    else if (!board->clock_failed && !mu4_dsp_advance(board, limit))
        board->clock_failed = true;
    return limit == rtc && !board->clock_failed;
}

bool mu4_board_u301_status(const Mu4Board *board, Mu4U301Status *status)
{
    if (!mu4_board_has_u301(board) || !status)
        return false;
    const Mu4U301 *m = board->u301;
    *status = (Mu4U301Status){
        .clocks = m->chip.now, .instructions = m->chip.instructions,
        .interrupts = m->chip.interrupts, .resets = m->chip.resets,
        .pc = m->chip.cpu.r[0], .opcode = m->chip.cpu.opcode, .address = m->chip.cpu.address,
        .failed = board->clock_failed, .released = m->released,
        .booting = m->next_count != 0, .tx_bytes = m->tx_bytes,
        .rx_bytes = m->rx_bytes, .to_dsp = m->to_dsp,
        .from_dsp = m->from_dsp, .overruns = m->overruns
    };
    return true;
}
