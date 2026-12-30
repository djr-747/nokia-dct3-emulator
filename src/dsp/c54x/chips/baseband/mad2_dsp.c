#include "mad2_dsp.h"
#include "lib/c54/mmr.h"
#include "dsp/host/dsp_hpi.h"

#include <string.h>

enum { SWWSR = 0x28, BSCR = 0x29, HINT = 8, CLKMD = 0x58 };
enum { OVERLAY_FIRST = 0x80, BANK_START = 0x8000, BANK_END = 0xe000 };

bool mad2_dsp_hint(const Mad2Dsp *chip)
{
    return (chip->data[BSCR] & HINT) != 0;
}

uint16_t *mad2_dsp_host_window(Mad2Dsp *chip)
{
    return chip->data + DSP_HPI_DATA_BASE;
}

uint16_t mad2_dsp_host_read(const Mad2Dsp *chip, uint32_t address)
{
    if (!dsp_hpi_host_contains(address))
        return 0;
    return chip->data[DSP_HPI_DATA_BASE + dsp_hpi_host_index(address)];
}

void mad2_dsp_host_write(Mad2Dsp *chip, uint32_t address, uint16_t value, bool async)
{
    if (!dsp_hpi_host_contains(address))
        return;
    mad2_dsp_host_window(chip)[dsp_hpi_host_index(address)] = value;
    if (async && !chip->cpu.idle)
        mad2_hpi_host_access(&chip->hpi, chip->cpu.cycles);
}

/* Off-chip reads observed on the ROM6 part with OVLY clear. See
 * off_chip_reads in tests/c54/chips/test_mad2.c for the measured pattern. */
static uint16_t floating_program(uint16_t pc)
{
    if (pc >= 0x2000)
        return 0xffff;
    unsigned phase = pc & 63u;
    if (phase < 28 || (phase >= 46 && phase < 48))
        return 1;
    return phase >= 48 && phase < 52 ? 0xbb : 0;
}

static C54Fetch rom_span(const Mad2Dsp *chip, uint32_t address, unsigned bank,
                         unsigned first, unsigned end)
{
    unsigned pc = (uint16_t)address;
    const Mad2DspImage *image = &chip->image;
    if (bank + pc >= image->program_words)
        return (C54Fetch){ 0 };
    if (bank + end > image->program_words)
        end = image->program_words - bank;
    return (C54Fetch){ .first = address - pc + first, .count = end - first,
                       .words = image->program + bank + first };
}

static C54Fetch overlay_span(const Mad2Dsp *chip, uint32_t address)
{
    return (C54Fetch){ .first = (address & ~0xffffu) + OVERLAY_FIRST,
                       .count = chip->image.overlay_end - OVERLAY_FIRST,
                       .words = chip->data + OVERLAY_FIRST };
}

/* ROM4 has a switchable middle bank. Both the lower ROM and vectors
 * decode independently of XPC. */
static C54Fetch rom4_window(Mad2Dsp *chip, uint32_t address)
{
    uint16_t pc = (uint16_t)address;
    if (pc >= BANK_END)
        return rom_span(chip, address, 0, BANK_END, 65536);
    if (pc >= BANK_START) {
        /* A single-page device has no bank selects. READA can supply a
         * sign-extended 16-bit table pointer on the single-page part. */
        unsigned bank = chip->image.program_words == 65536 ? 0 : address & 0x30000u;
        return rom_span(chip, address, bank, BANK_START, BANK_END);
    }
    if (pc < OVERLAY_FIRST)
        return rom_span(chip, address, 0, 0, OVERLAY_FIRST);
    unsigned low = (chip->cpu.pmst & C54_OVLY) ? chip->image.overlay_end : OVERLAY_FIRST;
    if (pc < low)
        return overlay_span(chip, address);
    if (pc < MAD2_PRAM_FIRST)
        return rom_span(chip, address, 0, low, MAD2_PRAM_FIRST);
    if (pc < MAD2_PRAM_END)
        return (C54Fetch){ .first = address - pc + MAD2_PRAM_FIRST,
                           .count = MAD2_PRAM_WORDS, .words = chip->pram };
    return rom_span(chip, address, 0, MAD2_PRAM_END, BANK_START);
}

/* ROM6 selects a whole physical page. A single-page image aliases the
 * upper page. With OVLY clear the off-chip window floats below the vectors. */
static C54Fetch rom6_window(Mad2Dsp *chip, uint32_t address, uint16_t *floating)
{
    uint16_t pc = (uint16_t)address;
    unsigned page = address & (chip->image.program_words - 1) & 0x10000u;
    if (pc < OVERLAY_FIRST)
        return rom_span(chip, address, page, 0, OVERLAY_FIRST);
    if (chip->cpu.pmst & C54_OVLY) {
        if (pc < chip->image.overlay_end)
            return overlay_span(chip, address);
        return rom_span(chip, address, page, chip->image.overlay_end, 65536);
    }
    if (pc >= BANK_END)
        return rom_span(chip, address, page, BANK_END, 65536);
    *floating = floating_program(pc);
    return (C54Fetch){ .first = address, .count = 1, .words = floating };
}

static void rom4_fetch(void *context, uint32_t address)
{
    Mad2Dsp *chip = context;
    chip->bus.fetch = rom4_window(chip, address);
}

static void rom6_fetch(void *context, uint32_t address)
{
    Mad2Dsp *chip = context;
    chip->bus.fetch = rom6_window(chip, address, &chip->open_word);
}

static uint16_t rom4_read(void *context, C54 *cpu, uint32_t address)
{
    (void)cpu;
    C54Fetch view = rom4_window(context, address);
    return view.count ? view.words[address - view.first] : 0xffff;
}

static uint16_t rom6_read(void *context, C54 *cpu, uint32_t address)
{
    (void)cpu;
    uint16_t floating;
    C54Fetch view = rom6_window(context, address, &floating);
    return view.words[address - view.first];
}

/* The 7110 loader writes program space past the DARAM overlay. Keep
 * the recovered power-on contents up to the resident ROM at 3000h.
 * Warm reset retains uploads and the borrowed image stays immutable. */
static void rom4_power_on(Mad2Dsp *chip)
{
    memcpy(chip->pram, chip->image.program + MAD2_PRAM_FIRST, sizeof chip->pram);
}

/* The cold DARAM contents follow the external boot-copy contract in
 * tests/c54/chips/test_mad2.c. A reset release never repeats the copy. */
static void rom6_power_on(Mad2Dsp *chip)
{
    memcpy(chip->data + OVERLAY_FIRST, chip->image.program + 0x7000 + OVERLAY_FIRST,
           (0x2800 - OVERLAY_FIRST) * sizeof *chip->data);
}

/* A callback can schedule a same-clock peripheral. The transfer has
 * issued, so account for its first clock before returning to the host. */
static void port_limit(Mad2Dsp *chip, C54 *cpu)
{
    if (chip->port_deadline && *chip->port_deadline) {
        uint64_t end = *chip->port_deadline;
        c54_end_grant(cpu, end > cpu->cycles ? end : cpu->cycles + 1);
    }
}

/* The 6110 and 8210 agree on SWWSR timing. Only the 8210 has
 * measured low-byte port aliases. Keep full addresses on ROM4. */
static uint16_t port_address(const Mad2Dsp *chip, uint16_t address)
{
    return chip->image.die == MAD2_DSP_ROM6 ? (uint8_t)address : address;
}

static unsigned port_wait(const Mad2Dsp *chip)
{
    return (chip->data[SWWSR] >> 12) & 7;
}

static uint16_t port_read(void *context, C54 *cpu, uint16_t address)
{
    Mad2Dsp *chip = context;
    Mad2DspPorts *ports = &chip->ports;
    c54_wait(cpu, 1 + port_wait(chip));
    address = port_address(chip, address);
    uint16_t value = ports->read ? ports->read(ports->opaque, address, cpu->pc)
                                 : chip->bus.open_io;
    port_limit(chip, cpu);
    return value;
}

static void port_write(void *context, C54 *cpu, uint16_t address, uint16_t value)
{
    Mad2Dsp *chip = context;
    Mad2DspPorts *ports = &chip->ports;
    c54_wait(cpu, 1);
    /* A posted write holds the bus one clock longer for a read. */
    chip->bus.io_write_at = cpu->cycles + 2 + port_wait(chip);
    chip->bus.io_read_at = chip->bus.io_write_at + 1;
    if (ports->write)
        ports->write(ports->opaque, port_address(chip, address), value, cpu->pc);
    port_limit(chip, cpu);
}

static uint16_t rom6_final_read(void *context, C54 *cpu, uint16_t address);
static void write_overlay(void *, C54 *, uint32_t, uint16_t);
static void rom4_write(void *, C54 *, uint32_t, uint16_t);

static const struct {
    void (*fetch)(void *, uint32_t);
    uint16_t (*read)(void *, C54 *, uint32_t);
    void (*write)(void *, C54 *, uint32_t, uint16_t);
    uint16_t (*final_read)(void *, C54 *, uint16_t);
    void (*power_on)(Mad2Dsp *);
    unsigned max_words, overlay_limit;
} dies[] = {
    [MAD2_DSP_ROM4] = {
        .fetch = rom4_fetch, .read = rom4_read, .write = rom4_write,
        .power_on = rom4_power_on,
        .max_words = 4 * 65536, .overlay_limit = MAD2_PRAM_FIRST,
    },
    [MAD2_DSP_ROM6] = {
        .fetch = rom6_fetch, .read = rom6_read, .write = write_overlay,
        .final_read = rom6_final_read,
        .power_on = rom6_power_on, .max_words = 2 * 65536, .overlay_limit = BANK_START,
    },
};

static inline void write_ram(Mad2Dsp *chip, uint16_t address, uint16_t value)
{
    uint16_t previous = chip->data[address];
    chip->data[address] = value;
    const Mad2DspStores *stores = &chip->stores;
    if (stores->write && address >= 0x80 &&
        (!stores->mask || (stores->mask[address >> 6] >> (address & 63) & 1)))
        stores->write(stores->opaque, address, previous, value);
}

static void write_overlay(void *context, C54 *cpu, uint32_t address, uint16_t value)
{
    Mad2Dsp *chip = context;
    uint16_t pc = (uint16_t)address;
    if ((cpu->pmst & C54_OVLY) && pc >= OVERLAY_FIRST && pc < chip->image.overlay_end)
        write_ram(chip, pc, value);
}

static void rom4_write(void *context, C54 *cpu, uint32_t address, uint16_t value)
{
    Mad2Dsp *chip = context;
    uint16_t pc = (uint16_t)address;
    if (pc >= MAD2_PRAM_FIRST && pc < MAD2_PRAM_END)
        chip->pram[pc - MAD2_PRAM_FIRST] = value;
    else
        write_overlay(context, cpu, address, value);
}

/* A selected DROM overlays reads only. Writes reach the underlying RAM.
 * Incomplete edge pages stay on the slow path. */
static void map_data(Mad2Dsp *chip)
{
    C54Bus *bus = &chip->bus;
    const Mad2DspImage *image = &chip->image;
    uint32_t first = image->drom_first, end = first + image->drom_words;
    bool overlay = (chip->cpu.pmst & C54_DROM) != 0;
    for (unsigned i = 1; i < 256; ++i) {
        unsigned base = i << 8;
        bus->read[i] = bus->write[i] = chip->data + base;
        if (dsp_hpi_data_contains(base)) {
            bus->read[i] = NULL;
            bus->write[i] = NULL;
            continue;
        }
        if (chip->stores.write) {
            const uint64_t *mask = chip->stores.mask;
            unsigned j = i * 4;
            if (!mask || (mask[j] | mask[j+1] | mask[j+2] | mask[j+3]))
                bus->write[i] = NULL;
        }
        if (overlay && image->drom && base < end && base + 256 > first)
            bus->read[i] = base >= first && base + 256 <= end
                         ? image->drom + (base - first) : NULL;
        if (overlay && !image->drom && base >= 0xa000)
            bus->write[i] = NULL;
    }
}

static uint16_t read_data(void *context, C54 *cpu, uint16_t address)
{
    Mad2Dsp *chip = context;
    if (dsp_hpi_data_contains(address)) {
        mad2_hpi_dsp_access(&chip->hpi, cpu->cycles);
        return chip->data[address];
    }
    uint16_t value;
    if (c54_mmr_read(cpu, address, &value))
        return value;
    if (mad2_serial_address(address))
        return mad2_serial_read(&chip->serial[address >= MAD2_SP1], address & 3);
    if (address == SWWSR && chip->image.die == MAD2_DSP_ROM4)
        c54_wait(cpu, 1);
    if (address == CLKMD) {
        uint64_t sample = cpu->cycles;
        if (chip->image.die == MAD2_DSP_ROM4) {
            /* NSE-3 rx_ramp. A read costs one extra clock and returns
             * the count before the current countdown edge. */
            c54_wait(cpu, 1);
            if (sample)
                --sample;
        }
        return dsp_pll_read(&chip->pll, sample);
    }
    if (address >= DSP_TIM && address <= DSP_TCR)
        return dsp_timer_port_read(&chip->timer, cpu, address);
    uint32_t offset = (uint32_t)address - chip->image.drom_first;
    if ((cpu->pmst & C54_DROM) && offset < chip->image.drom_words)
        return chip->image.drom[offset];
    return chip->data[address];
}

/* The 8210 placement probes measure one drain clock, separate from
 * arbitration against an actual MCU write. Stores have no drain. */
static uint16_t rom6_final_read(void *context, C54 *cpu, uint16_t address)
{
    if (dsp_hpi_data_contains(address))
        c54_wait(cpu, 1);
    return read_data(context, cpu, address);
}

static void write_clock(Mad2Dsp *chip, uint16_t value)
{
    /* The 8210 captures show a four-clock status lag after deselection.
     * Switch rates on the issuing MCU clock boundary. The lock edge is
     * the origin for counting whole MCU clocks while running on the PLL. */
    DspPll *pll = &chip->pll;
    uint64_t now = chip->cpu.cycles;
    unsigned rate = mad2_dsp_pll_rate(chip);
    unsigned mux = rate ? rate - (now - pll->lock_at) % rate : 0;
    dsp_pll_write(pll, now, value, mux, 4, false);
    c54_end_grant(&chip->cpu, dsp_pll_next(pll, now));
}

static void write_data(void *context, C54 *cpu, uint16_t address, uint16_t value)
{
    Mad2Dsp *chip = context;
    if (dsp_hpi_data_contains(address)) {
        mad2_hpi_dsp_access(&chip->hpi, cpu->cycles);
        write_ram(chip, address, value);
        return;
    }
    if (address == SWWSR && chip->image.die == MAD2_DSP_ROM4)
        c54_wait(cpu, 1);
    if (address == CLKMD) {
        write_clock(chip, value);
        return;
    }
    if (address >= DSP_TIM && address <= DSP_TCR) {
        dsp_timer_port_write(&chip->timer, cpu, address, value);
        return;
    }
    if (mad2_serial_address(address)) {
        mad2_serial_write(&chip->serial[address >= MAD2_SP1], address & 3, value);
        return;
    }
    /* The baseband exposes XPC for reads. Far transfers change the page. */
    if (address == 0x1e)
        return;
    uint16_t old = cpu->pmst;
    if (c54_mmr_write(cpu, address, value)) {
        if (address == 1)
            chip->uncertain_lines &= ~value;
        uint16_t change = cpu->pmst ^ old;
        if (change & C54_OVLY)
            chip->bus.fetch.count = 0;
        if (change & C54_DROM)
            map_data(chip);
    } else if (address < 0xa000 || chip->image.drom || !(cpu->pmst & C54_DROM)) {
        if (address == BSCR && (value & ~chip->data[BSCR] & HINT))
            ++chip->hint_edges;
        write_ram(chip, address, value);
    }
}

void mad2_dsp_rebind(Mad2Dsp *chip)
{
    chip->cpu.bus = &chip->bus;
    chip->bus.context = chip;
    chip->bus.fetch.count = 0;
    chip->bus.map_fetch = dies[chip->image.die].fetch;
    chip->bus.read_program = dies[chip->image.die].read;
    chip->bus.read_io = port_read;
    chip->bus.write_io = port_write;
    chip->bus.write_program = dies[chip->image.die].write;
    chip->bus.read_data = read_data;
    chip->bus.read_final = dies[chip->image.die].final_read;
    chip->bus.write_data = write_data;
    chip->bus.stop_on_deep_idle = 1;
    chip->bus.read[0] = NULL;
    chip->bus.write[0] = NULL;
    map_data(chip);
}

void mad2_dsp_reset(Mad2Dsp *chip)
{
    c54_reset(&chip->cpu, &chip->bus, 0xff80);
    /* The handset signals over HPI and interrupts. BIO is pulled high. */
    chip->cpu.bio = 1;
    chip->cpu.st0 = C54_C | C54_TC;
    chip->cpu.st1 = C54_SXM | C54_INTM | C54_XF;
    chip->cpu.pmst = C54_IPTR | C54_OVLY | C54_DROM;
    chip->cpu.sp = 0x1100;
    chip->pll = (DspPll){ 0 };
    dsp_timer_port_reset(&chip->timer, 0);
    chip->hpi = (Mad2Hpi){ 0 };
    chip->serial[0] = chip->serial[1] = (Mad2Serial){ .status = MAD2_XRDY };
    chip->data[SWWSR] = 0x7fff;
    chip->data[BSCR] = 0;
    chip->bus.io_read_at = chip->bus.io_write_at = 0;
    chip->bus.deferred = 0;
    chip->uncertain_lines = 0;
    mad2_dsp_rebind(chip);
}

/* Both the first insertion and a restart after removing the supply
 * begin with the die's cold memory, before any MCU loader writes. */
static void power_on(Mad2Dsp *chip, Mad2DspImage image,
                     Mad2DspPorts ports, Mad2DspStores stores)
{
    memset(chip, 0, sizeof *chip);
    chip->image = image;
    chip->ports = ports;
    chip->stores = stores;
    if (dies[image.die].power_on)
        dies[image.die].power_on(chip);
    mad2_dsp_reset(chip);
}

void mad2_dsp_power_cycle(Mad2Dsp *chip)
{
    power_on(chip, chip->image, chip->ports, chip->stores);
}

bool mad2_dsp_init(Mad2Dsp *chip, const Mad2DspImage *image)
{
    if (!chip || !image || !image->program || (unsigned)image->die >= sizeof dies / sizeof dies[0] ||
        image->overlay_end <= OVERLAY_FIRST || image->overlay_end > dies[image->die].overlay_limit ||
        !image->program_words || (image->program_words & 0xffffu) ||
        image->program_words > dies[image->die].max_words ||
        image->drom_first > 65536u || image->drom_words > 65536u - image->drom_first ||
        (!!image->drom != !!image->drom_words))
        return false;
    power_on(chip, *image, (Mad2DspPorts){0}, (Mad2DspStores){0});
    return true;
}

/* The timer continues through IDLE entry and stalls. Only the retired
 * deep-sleep modes gate it, until a wake source becomes visible. */
static bool timer_gated(const C54 *cpu)
{
    return cpu->idle >= 2 && !cpu->remaining && !cpu->nmi && !(cpu->imr & cpu->ifr);
}

/* The 8210 TINT captures distinguish an IFR read from the point at
 * which foreground execution can be interrupted three clocks later. */
static void sync_timer(Mad2Dsp *chip, bool stopped)
{
    C54 *cpu = &chip->cpu;
    DspTimerPort *t = &chip->timer;
    uint64_t when = dsp_timer_sync(t, cpu->cycles, stopped);
    if (when && !(cpu->ifr & DSP_TINT)) {
        cpu->ifr |= DSP_TINT;
        t->accept_at = when + 3;
        chip->bus.deferred |= DSP_TINT;
    }
    if (t->accept_at && (cpu->cycles >= t->accept_at || !(cpu->ifr & DSP_TINT))) {
        t->accept_at = 0;
        chip->bus.deferred &= ~DSP_TINT;
    }
}

void mad2_dsp_interrupt(Mad2Dsp *chip, uint16_t lines)
{
    chip->uncertain_lines &= ~lines;
    /* A frame source on the same line has no timer propagation delay. */
    if (lines & DSP_TINT) {
        chip->timer.accept_at = 0;
        chip->bus.deferred &= ~DSP_TINT;
    }
    c54_interrupt(&chip->cpu, lines);
}

void mad2_dsp_stall(Mad2Dsp *chip, uint64_t clocks)
{
    bool stopped = timer_gated(&chip->cpu);
    c54_stall(&chip->cpu, clocks);
    sync_timer(chip, stopped);
}

C54Stop mad2_dsp_run_until(Mad2Dsp *chip, uint64_t deadline)
{
    C54 *cpu = &chip->cpu;
    DspTimerPort *t = &chip->timer;
    while (cpu->cycles < deadline) {
        bool stopped = timer_gated(cpu);
        uint64_t edge = dsp_pll_next(&chip->pll, cpu->cycles);
        uint64_t until = dsp_timer_deadline(t, stopped);
        if (edge < until)
            until = edge;
        if (deadline < until)
            until = deadline;
        if (chip->port_deadline && *chip->port_deadline && *chip->port_deadline < until) {
            if (*chip->port_deadline <= cpu->cycles)
                return C54_STOP_EVENT;
            until = *chip->port_deadline;
        }
        if (cpu->idle >= 2 && cpu->remaining && cpu->remaining < until - cpu->cycles)
            until = cpu->cycles + cpu->remaining;
        C54Stop reason = c54_run_until(cpu, until);
        bool internal = (t->count && t->writes[0].at == cpu->cycles) || cpu->idle >= 2;
        sync_timer(chip, stopped);
        if (reason != C54_STOP_DEADLINE && !(internal && reason == C54_STOP_EVENT))
            return reason;
        /* CLKMD may have moved the edge during this grant. A coincident
         * timer or deep-idle stop must still return to the host clock. */
        if (cpu->cycles < deadline && cpu->cycles == dsp_pll_edge(&chip->pll))
            return C54_STOP_EVENT;
    }
    return C54_STOP_DEADLINE;
}
