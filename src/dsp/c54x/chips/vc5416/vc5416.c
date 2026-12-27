#include "vc5416.h"
#include "dma.h"
#include "lib/c54/mmr.h"

#include <string.h>

enum { DARAM_FIRST = 0x80, HIGH_HALF = 0x8000, ROM_FIRST = 0xc000 };

/* TI SPRS095P figures 3-2 and 3-3. All program pages can see DARAM0-3
 * below 8000h. Only pages 1, 2 and 3 have internal RAM above it. */
static uint16_t *ram_half(Vc5416 *chip, uint32_t address)
{
    unsigned page = address >> 16;
    uint16_t pc = (uint16_t)address;
    if (page > 127)
        return NULL;
    if (pc < HIGH_HALF)
        return (chip->cpu.pmst & C54_OVLY) && pc >= DARAM_FIRST ? chip->data : NULL;
    if (chip->cpu.pmst & C54_MP_MC)
        return NULL;
    switch (page) {
    case 1: return chip->data + HIGH_HALF;
    case 2: return chip->saram;
    case 3: return chip->saram + HIGH_HALF;
    default: return NULL;
    }
}

static C54Fetch window(Vc5416 *chip, uint32_t address)
{
    uint16_t *half = ram_half(chip, address);
    if (half) {
        unsigned offset = (address & HIGH_HALF) ? 0 : DARAM_FIRST;
        return (C54Fetch){ .words = half + offset, .count = HIGH_HALF - offset,
                           .first = (address & ~0x7fffu) + offset };
    }
    if (address >= ROM_FIRST && address <= 0xffffu &&
        !(chip->cpu.pmst & C54_MP_MC) && chip->rom)
        return (C54Fetch){ .words = chip->rom, .count = 0x4000, .first = ROM_FIRST };
    return (C54Fetch){ 0 };
}

static void map_fetch(void *context, uint32_t address)
{
    Vc5416 *chip = context;
    chip->bus.fetch = window(chip, address);
}

static uint16_t read_program(void *context, C54 *cpu, uint32_t address)
{
    (void)cpu;
    C54Fetch view = window(context, address);
    return view.count ? view.words[address - view.first] : 0xffff;
}

bool vc5416_program_store(Vc5416 *chip, uint32_t address, uint16_t word)
{
    uint16_t *ram = ram_half(chip, address);
    if (!ram)
        return false;
    ram[address & 0x7fffu] = word;
    return true;
}

static void write_program(void *context, C54 *cpu, uint32_t address, uint16_t value)
{
    (void)cpu;
    vc5416_program_store(context, address, value);
}

static void bind_upper_data(Vc5416 *chip)
{
    /* On this die DROM exposes upper DARAM as read/write data. */
    bool mapped = (chip->cpu.pmst & C54_DROM) != 0;
    for (unsigned i = 128; i < 256; ++i)
        chip->bus.read[i] = chip->bus.write[i] = mapped ? chip->data + (i << 8) : NULL;
}

void vc5416_set_mode(Vc5416 *chip, uint16_t pmst)
{
    uint16_t changed = chip->cpu.pmst ^ pmst;
    chip->cpu.pmst = pmst;
    if (changed & C54_DROM)
        bind_upper_data(chip);
    if (changed & (C54_OVLY | C54_MP_MC))
        chip->bus.fetch.count = 0;
}

/* SPRU131G table 8-11. Each McBSP has its own selector and bank.
 * RRDY and XRDY follow transfers, irrespective of the selected subaddress. */
static unsigned serial_port(uint16_t address)
{
    return address == VC5416_SPSD0 ? 0 : address == VC5416_SPSD1 ? 1 : 2;
}

/* SPRU302B 2.3.2 and 2.3.7.1. The unread DRR and the RBR can hold
 * consecutive words. Only the next completed shift sets RFULL. */
bool vc5416_receive_irq(Vc5416 *chip, unsigned port, uint16_t word, uint16_t rint)
{
    static const uint8_t drr[] = { VC5416_DRR10, VC5416_DRR11, VC5416_DRR12 };
    if (!vc5416_rx_enabled(chip, port))
        return false;
    uint16_t *control = &chip->mcbsp[port][VC5416_SPCR1];
    if (!(*control & VC5416_READY)) {
        chip->data[drr[port]] = word;
        *control |= VC5416_READY;
        if (rint)
            c54_interrupt(&chip->cpu, rint);
    } else if (!chip->rbr[port].full) {
        chip->rbr[port].word = word;
        chip->rbr[port].rint = rint;
        chip->rbr[port].full = true;
    } else {
        *control |= VC5416_RFULL;
        return false;
    }
    return true;
}

static uint16_t read_receiver(Vc5416 *chip, unsigned port, uint16_t address)
{
    uint16_t value = chip->data[address];
    uint16_t *control = &chip->mcbsp[port][VC5416_SPCR1];
    *control &= ~VC5416_RFULL;
    if (chip->rbr[port].full) {
        chip->data[address] = chip->rbr[port].word;
        chip->rbr[port].full = false;
        /* A read may be inside an instruction. Latch the next ready
         * interrupt for arbitration at the instruction boundary. */
        chip->cpu.ifr |= chip->rbr[port].rint;
    } else {
        *control &= ~VC5416_READY;
    }
    return value;
}

void vc5416_transmitted(Vc5416 *chip, unsigned port)
{
    if (vc5416_tx_enabled(chip, port))
        chip->mcbsp[port][VC5416_SPCR2] |= VC5416_READY;
}

uint16_t vc5416_data_read(Vc5416 *chip, uint16_t address)
{
    uint16_t value;
    if (address < 32 && c54_mmr_read(&chip->cpu, address, &value))
        return value;
    switch (address) {
    case VC5416_CLKMD:
        return dsp_pll_read(&chip->pll, chip->cpu.cycles);
    case VC5416_SPSD0: case VC5416_SPSD1: case VC5416_SPSD2: {
        unsigned port = serial_port(address), sub = chip->data[address - 1] & 31;
        value = chip->mcbsp[port][sub];
        if (sub == VC5416_PCR && chip->pins.read_pcr)
            value = chip->pins.read_pcr(chip->pins.context, port, value);
        return value;
    }
    case VC5416_DRR10: return read_receiver(chip, 0, address);
    case VC5416_DRR11: return read_receiver(chip, 1, address);
    case VC5416_DRR12: return read_receiver(chip, 2, address);
    case VC5416_DMSDI: case VC5416_DMSDN:
        return vc5416_dma_read(chip, address);
    }
    if (address >= HIGH_HALF && !(chip->cpu.pmst & C54_DROM))
        return chip->bus.open_data;
    return chip->data[address];
}

bool vc5416_data_store(Vc5416 *chip, uint16_t address, uint16_t word)
{
    if (address >= HIGH_HALF && !(chip->cpu.pmst & C54_DROM))
        return false;
    if (address == 0x1d) {
        vc5416_set_mode(chip, word);
        return true;
    }
    if (address < 32 && c54_mmr_write(&chip->cpu, address, word))
        return true;
    uint16_t old = chip->data[address];
    switch (address) {
    case VC5416_CLKMD: {
        /* SPRU131G 8-33. A switch to DIV takes 6 or 12 input clocks
         * plus 3.5 PLL clocks, measured here at the outgoing rate. */
        bool div4 = (word >> 12) == 15;
        unsigned input = div4 ? 12 : 6;
        unsigned delay = (input * vc5416_rate_quarters(chip) + 14 + 3) / 4;
        dsp_pll_write(&chip->pll, chip->cpu.cycles, word, delay, delay, div4);
        return true;
    }
    case VC5416_SPSD0: case VC5416_SPSD1: case VC5416_SPSD2: {
        unsigned port = serial_port(address), sub = chip->data[address - 1] & 31;
        old = chip->mcbsp[port][sub];
        if (sub <= VC5416_SPCR2) {
            uint16_t status = VC5416_READY;
            if (sub == VC5416_SPCR1) {
                status |= VC5416_RFULL;
                if (!(word & VC5416_RELEASE))
                    chip->rbr[port].full = false;
            }
            word &= ~status;
            if (word & VC5416_RELEASE) {
                word |= old & status;
                if (sub == VC5416_SPCR2 && !(old & VC5416_RELEASE))
                    word |= VC5416_READY;
            }
        }
        chip->mcbsp[port][sub] = word;
        break;
    }
    case VC5416_DXR10: chip->mcbsp[0][VC5416_SPCR2] &= ~VC5416_READY; break;
    case VC5416_DXR11: chip->mcbsp[1][VC5416_SPCR2] &= ~VC5416_READY; break;
    case VC5416_DXR12: chip->mcbsp[2][VC5416_SPCR2] &= ~VC5416_READY; break;
    }
    chip->data[address] = word;
    if (address >= VC5416_DMPREC && address <= VC5416_DMSDN)
        vc5416_dma_write(chip, address, old, word);
    else if (address >= 0x20 && address < 0x60 && chip->pins.register_write)
        chip->pins.register_write(chip->pins.context, address, old, word);
    return true;
}

static uint16_t read_data(void *context, C54 *cpu, uint16_t address)
{
    (void)cpu;
    return vc5416_data_read(context, address);
}

static void write_data(void *context, C54 *cpu, uint16_t address, uint16_t value)
{
    vc5416_data_store(context, address, value);
    /* Unmasking a receiver may let a waiting board clock the next word. */
    if (address == 0 || (address >= 0x20 && address < 0x60))
        c54_end_grant(cpu, cpu->cycles + 1);
}

static uint16_t read_io(void *context, C54 *cpu, uint16_t port)
{
    Vc5416 *chip = context;
    return chip->pins.read ? chip->pins.read(chip->pins.context, port, cpu->pc)
                           : chip->bus.open_io;
}

static void write_io(void *context, C54 *cpu, uint16_t port, uint16_t value)
{
    Vc5416 *chip = context;
    if (chip->pins.write)
        chip->pins.write(chip->pins.context, port, value, cpu->pc);
}

void vc5416_rebind(Vc5416 *chip)
{
    chip->cpu.bus = &chip->bus;
    chip->bus.context = chip;
    chip->bus.fetch.count = 0;
    chip->bus.map_fetch = map_fetch;
    chip->bus.read_program = read_program;
    chip->bus.write_program = write_program;
    chip->bus.read_data = read_data;
    chip->bus.write_data = write_data;
    chip->bus.read_io = read_io;
    chip->bus.write_io = write_io;
    chip->bus.read[0] = NULL;
    chip->bus.write[0] = NULL;
    for (unsigned i = 1; i < 128; ++i)
        chip->bus.read[i] = chip->bus.write[i] = chip->data + (i << 8);
    bind_upper_data(chip);
}

void vc5416_reset(Vc5416 *chip)
{
    c54_reset(&chip->cpu, &chip->bus, 0xff80);
    chip->cpu.st0 = C54_C | C54_TC;
    chip->cpu.st1 = C54_SXM | C54_INTM | C54_XF;
    chip->cpu.pmst = C54_IPTR;
    chip->bus.deferred = 0;
    /* Default CLKMD pins are 000 (divider by two), SPRS095P table 3-8. */
    chip->pll = (DspPll){ 0 };
    chip->dma = (Vc5416Dma){ 0 };
    memset(chip->mcbsp, 0, sizeof chip->mcbsp);
    memset(chip->rbr, 0, sizeof chip->rbr);
    chip->data[VC5416_SPSA0] = chip->data[VC5416_SPSA1] = chip->data[VC5416_SPSA2] = 0;
    chip->data[VC5416_DMPREC] = chip->data[VC5416_DMSA] = 0;
    vc5416_rebind(chip);
}

void vc5416_init(Vc5416 *chip, const uint16_t *rom, Vc5416Pins pins)
{
    memset(chip, 0, sizeof(*chip));
    chip->pins = pins;
    chip->rom = rom;
    chip->bus.open_io = chip->bus.open_data = 0xffff;
    vc5416_reset(chip);
}

C54Stop vc5416_run_until(Vc5416 *chip, uint64_t deadline)
{
    C54 *cpu = &chip->cpu;
    if (deadline <= cpu->cycles)
        return C54_STOP_DEADLINE;
    uint64_t edge = dsp_pll_next(&chip->pll, cpu->cycles);
    if (chip->dma.deadline && chip->dma.deadline < edge)
        edge = chip->dma.deadline;
    C54Stop reason = c54_run_until(cpu, edge < deadline ? edge : deadline);
    if (chip->dma.deadline)
        vc5416_dma_service(chip);
    return reason == C54_STOP_DEADLINE && edge < deadline ? C54_STOP_EVENT : reason;
}
