/* Native DCT3 host interface. The board supplies I/O, grants and images. */
#include "dsp54_device_internal.h"
#include "dsp/host/dsp_hpi.h"
#include "models/sha1.h"
#include "lib/c54/mmr.h"

#include <stdlib.h>
#include <string.h>

Dsp54 *dsp54_open_image(const Dsp54ImageSpec *spec, const uint8_t *program,
                        size_t bytes, const Dsp54StagedDrom *drom)
{
    if (!spec || !program || spec->status != DSP54_IMAGE_STATUS_SELECTABLE)
        return NULL;
    const Dsp54ImageGeometry *g = &spec->geometry;
    if (g->word_bits != 16 || g->word_order != DSP54_IMAGE_WORD_BE16 ||
        g->address_base || !g->loaded_words || g->loaded_words > g->address_words ||
        g->address_words > 131072 || bytes != g->file_bytes || bytes != 2u * g->loaded_words)
        return NULL;
    if (drom && (!drom->values || !drom->address_words ||
                 drom->address_words > 65536u - drom->address_base))
        return NULL;
    unsigned tables = drom ? drom->address_words : 0;
    Dsp54 *d = calloc(1, sizeof *d + (g->address_words + tables) * sizeof *d->rom);
    if (!d)
        return NULL;
    for (unsigned i = 0; i < g->loaded_words; ++i)
        d->rom[i] = (uint16_t)((program[2*i] << 8) | program[2*i + 1]);
    Mad2DspImage image = {
        .die = g->c542 ? MAD2_DSP_ROM6 : MAD2_DSP_ROM4,
        .overlay_end = g->ovly_end ? g->ovly_end : 0x2800,
        .program = d->rom, .program_words = g->address_words,
    };
    if (drom) {
        uint16_t *target = d->rom + g->address_words;
        memcpy(target, drom->values, tables * sizeof *target);
        image.drom = target;
        image.drom_first = drom->address_base;
        image.drom_words = tables;
    }
    if (!mad2_dsp_init(&d->chip, &image)) {
        free(d);
        return NULL;
    }
    Dct3Sha1 id;
    dct3_sha1_init(&id);
    dct3_sha1_update(&id, d->rom, (g->address_words + tables) * sizeof *d->rom);
    dct3_sha1_update(&id, &image.program_words, sizeof image.program_words);
    dct3_sha1_update(&id, &image.drom_first, sizeof image.drom_first);
    dct3_sha1_update(&id, &image.overlay_end, sizeof image.overlay_end);
    dct3_sha1_update(&id, &image.die, sizeof image.die);
    dct3_sha1_final(&id, d->image_id);
    d->mdi_pending = true;
    return d;
}

void dsp54_set_data_write_interest(Dsp54 *d, const uint64_t *bitmap)
{
    d->chip.stores.mask = bitmap;
    mad2_dsp_rebind(&d->chip);
}

void dsp54_set_data_write_cb(Dsp54 *d, Dsp54DataWriteCb cb, void *opaque)
{
    d->chip.stores.write = cb;
    d->chip.stores.opaque = opaque;
    mad2_dsp_rebind(&d->chip);
}

void dsp54_status(const Dsp54 *d, Dsp54Status *out)
{
    const C54 *c = &d->chip.cpu;
    *out = (Dsp54Status){
        .pc = c->pc, .xpc = c->xpc, .sp = c->sp,
        .st0 = c->st0, .st1 = c->st1, .pmst = c->pmst,
        .imr = c->imr, .ifr = c->ifr, .ifr_known = (uint16_t)~d->chip.uncertain_lines,
        .idle = c->idle, .acc_a = (uint32_t)c->acc[0],
    };
    memcpy(out->ar, c->ar, sizeof out->ar);
}

uint32_t dsp54_insn_count(const Dsp54 *d)
{
    return d ? (uint32_t)d->chip.cpu.retired : 0;
}

void dsp54_destroy(Dsp54 *d)
{
    free(d);
}

void dsp54_power_cycle(Dsp54 *d)
{
    mad2_dsp_power_cycle(&d->chip);
    d->stop = C54_STOP_DEADLINE;
    dsp54_invalidate_ring(d);
    d->mdi_trace = (MdiCursorSnapshot){0};
    d->mdi_pending = true;
}

void dsp54_warm_reset(Dsp54 *d, uint16_t pc)
{
    mad2_dsp_reset(&d->chip);
    d->chip.cpu.pc = pc;
    d->chip.hint_edges = 0;
    d->stop = C54_STOP_DEADLINE;
    dsp54_invalidate_ring(d);
}

void dsp54_cold_release(Dsp54 *d, uint16_t pc)
{
    /* Cold DARAM was initialized at power-on. The MCU can have already
     * written a complete loader while holding the DSP in reset. */
    dsp54_warm_reset(d, pc);
}

void dsp54_enable_mad2_clock(Dsp54 *d)
{
    d->clocked = true;
}

Dsp54ClockState dsp54_clock_state(const Dsp54 *d)
{
    const Mad2Dsp *m = &d->chip;
    return (Dsp54ClockState){
        .elapsed = m->cpu.cycles, .edge = dsp_pll_edge(&m->pll),
        .pll_rate = mad2_dsp_pll_rate(m), .enabled = d->clocked,
    };
}

bool dsp54_clock_edge_due(const Dsp54 *d)
{
    const Mad2Dsp *m = &d->chip;
    const uint64_t edge = dsp_pll_edge(&m->pll);
    return d->clocked && edge && edge == m->cpu.cycles;
}

uint64_t dsp54_elapsed_cycles(const Dsp54 *d)
{
    return d ? d->chip.cpu.cycles : 0;
}

bool dsp54_port_transfer_clock(const Dsp54 *d, bool write, uint64_t *clock)
{
    if (!d || !d->running || !d->clocked)
        return false;
    const Mad2Dsp *chip = &d->chip;
    *clock = write ? chip->bus.io_write_at : chip->cpu.cycles + chip->cpu.remaining;
    return true;
}

unsigned dsp54_quiet_clocks(const Dsp54 *d, uint64_t host_clocks)
{
    if (!d || !d->clocked || d->running || dsp54_halted(d))
        return 0;
    return mad2_dsp_quiet_clocks(&d->chip, host_clocks);
}

int dsp54_halted(const Dsp54 *d)
{
    return d && (d->stop == C54_STOP_UNSUPPORTED || d->stop == C54_STOP_UNMAPPED);
}

int dsp54_step_cycles_until_port_deadline(Dsp54 *d, int clocks,
                                          const uint64_t *port_deadline)
{
    if (clocks <= 0 || dsp54_halted(d))
        return 0;
    Mad2Dsp *m = &d->chip;
    uint64_t before = m->cpu.retired;
    uint64_t end = m->cpu.cycles + (unsigned)clocks;
    m->port_deadline = port_deadline;
    d->running = true;
    do {
        d->stop = mad2_dsp_run_until(m, end);
        if (d->stop != C54_STOP_EVENT || dsp54_clock_edge_due(d))
            break;
        if (port_deadline && *port_deadline && m->cpu.cycles >= *port_deadline)
            break;
    } while (m->cpu.cycles < end);
    d->running = false;
    m->port_deadline = NULL;
    return (int)(m->cpu.retired - before);
}

int dsp54_step_cycles(Dsp54 *d, int clocks)
{
    return dsp54_step_cycles_until_port_deadline(d, clocks, NULL);
}

void dsp54_stall_cycles(Dsp54 *d, int clocks)
{
    if (clocks > 0)
        mad2_dsp_stall(&d->chip, (unsigned)clocks);
}

/* Each grant may temporarily bind the scheduler's precise port clock. */
static uint16_t read_port(void *context, uint16_t port, uint16_t pc)
{
    (void)pc;
    Dsp54 *d = context;
    return d->read ? d->read(d->opaque, port) : 0;
}

static void write_port(void *context, uint16_t port, uint16_t word, uint16_t pc)
{
    Dsp54 *d = context;
    if (d->write)
        d->write(d->opaque, port, word, pc);
}

void dsp54_set_port_io_with_pc(Dsp54 *d, uint16_t (*read)(void *, uint16_t),
                               void (*write)(void *, uint16_t, uint16_t, uint16_t),
                               void *opaque)
{
    d->read = read;
    d->write = write;
    d->opaque = opaque;
    d->chip.ports = (Mad2DspPorts){ read_port, write_port, d };
}

void *dsp54_port_opaque(const Dsp54 *d)
{
    return d ? d->opaque : NULL;
}

Dsp54GrantPortHooks dsp54_exchange_grant_port_hooks(Dsp54 *d, Dsp54GrantPortHooks hooks)
{
    Mad2DspPorts prev = d->chip.ports;
    d->chip.ports = (Mad2DspPorts){ hooks.read, hooks.write, hooks.opaque };
    return (Dsp54GrantPortHooks){ prev.read, prev.write, prev.opaque };
}

uint16_t dsp54_hpi_read(Dsp54 *d, uint32_t address)
{
    return d ? mad2_dsp_host_read(&d->chip, address) : 0;
}

void dsp54_hpi_write_origin(Dsp54 *d, uint32_t address, uint16_t value, int origin)
{
    if (!d || !dsp_hpi_host_contains(address))
        return;
    dsp54_invalidate_ring(d);
    dsp54_note_mdi_write(d, DSP_HPI_DATA_BASE + dsp_hpi_host_index(address));
    mad2_dsp_host_write(&d->chip, address, value, origin == DSP54_HPI_ORIGIN_HOST);
}

void dsp54_hpi_write(Dsp54 *d, uint32_t address, uint16_t value)
{
    dsp54_hpi_write_origin(d, address, value, DSP54_HPI_ORIGIN_HOST);
}

int dsp54_hpi_shared_dsp_addr(uint16_t address)
{
    return dsp_hpi_data_contains(address);
}

int dsp54_hpi_shared_read(const Dsp54 *d, uint16_t address, uint16_t *value)
{
    if (!d || !value || !dsp_hpi_data_contains(address))
        return 0;
    *value = d->chip.data[address];
    return 1;
}

void dsp54_daram_set_bits(Dsp54 *d, uint16_t address, uint16_t bits)
{
    d->chip.data[address] |= bits;
    dsp54_note_mdi_write(d, address);
}

uint16_t dsp54_data_peek(const Dsp54 *d, uint16_t address)
{
    const Mad2Dsp *m = &d->chip;
    uint16_t value;
    if (c54_mmr_read(&m->cpu, address, &value))
        return value;
    if (mad2_serial_address(address)) {
        Mad2Serial port = m->serial[address >= MAD2_SP1];
        return mad2_serial_read(&port, address & 3);
    }
    if (address >= DSP_TIM && address <= DSP_TCR)
        return dsp_timer_read(&m->timer.counter, address);
    if (address == 0x58)
        return dsp_pll_read(&m->pll, m->cpu.cycles);
    unsigned offset = (unsigned)address - m->image.drom_first;
    if ((m->cpu.pmst & C54_DROM) && offset < m->image.drom_words)
        return m->image.drom[offset];
    return m->data[address];
}

void dsp54_hpi_resolve(Dsp54 *d)
{
    mad2_hpi_resolve(&d->chip.hpi, d->chip.cpu.cycles);
}

int dsp54_hpi_take_stall(Dsp54 *d, int budget)
{
    return d && budget > 0 ? (int)mad2_hpi_take(&d->chip.hpi, budget) : 0;
}

void dsp54_hpi_drop_stall(Dsp54 *d)
{
    if (d)
        d->chip.hpi = (Mad2Hpi){ 0 };
}

int dsp54_hint_asserted(const Dsp54 *d)
{
    return d && mad2_dsp_hint(&d->chip);
}

unsigned long long dsp54_hint_edges(const Dsp54 *d)
{
    return d ? d->chip.hint_edges : 0;
}

static uint16_t irq_line(int vec)
{
    return vec >= 16 && vec < 32 ? 1u << (vec - 16) : 0;
}

void dsp54_host_interrupt(Dsp54 *d, int vec)
{
    if (!d)
        return;
    C54 *c = &d->chip.cpu;
    if (vec == 1) {
        if (d->running)
            c->nmi = 1;
        else
            c54_nmi(c);
        return;
    }
    uint16_t line = irq_line(vec);
    if (!line)
        return;
    if (d->running) {
        /* Port callbacks run during instruction issue. Latch the input
         * now and arbitrate when the instruction has completed. */
        d->chip.uncertain_lines &= ~line;
        c->ifr |= line;
    } else {
        mad2_dsp_interrupt(&d->chip, line);
    }
}

void dsp54_host_interrupt_native(Dsp54 *d, int vec)
{
    dsp54_host_interrupt(d, vec);
}

void dsp54_host_interrupt_evidence(Dsp54 *d, int vec, Dsp54BridgeRequestEdge edge)
{
    if (edge == DSP54_REQUEST_EDGE_DEFINITE)
        dsp54_host_interrupt(d, vec);
    else if (d && edge == DSP54_REQUEST_EDGE_POSSIBLE)
        d->chip.uncertain_lines |= irq_line(vec) & ~d->chip.cpu.ifr;
}

int dsp54_interrupt_busy(const Dsp54 *d, int vec)
{
    uint16_t line = irq_line(vec);
    return !d || !line || (d->chip.cpu.st1 & C54_INTM) ||
           ((d->chip.cpu.ifr | d->chip.uncertain_lines) & line);
}

void dsp54_interrupt_clear(Dsp54 *d, int vec)
{
    if (!d)
        return;
    uint16_t line = irq_line(vec);
    d->chip.cpu.ifr &= ~line;
    d->chip.uncertain_lines &= ~line;
}

uint16_t dsp54_serial_control(const Dsp54 *d, unsigned port)
{
    return d && port < 2 ? d->chip.serial[port].control : 0;
}

int dsp54_bsp0_8bit(const Dsp54 *d)
{
    return d && mad2_serial_byte(&d->chip.serial[0]);
}

int dsp54_serial_rx_enabled(const Dsp54 *d, unsigned port)
{
    return !!(dsp54_serial_control(d, port) & MAD2_RRST);
}

uint16_t dsp54_serial_rx_word(const Dsp54 *d, unsigned port)
{
    return d && port < 2 ? d->chip.serial[port].rx : 0;
}

uint16_t dsp54_serial_tx_word(const Dsp54 *d, unsigned port)
{
    return d && port < 2 ? d->chip.serial[port].tx : 0;
}

void dsp54_serial_receive_word(Dsp54 *d, unsigned port, uint16_t word)
{
    if (d && port < 2)
        mad2_serial_frame(&d->chip.serial[port], word);
}
