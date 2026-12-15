#include "dma.h"

/* SPRU131G table 8-12. Channel 0 performs memory transfers. The current
 * McBSP wiring synchronizes channels 2 and 3 on receive and transmit. */
enum {
    SRC, DST, COUNT, SYNC, MODE, STRIDE,
    DST_PAGE = 0x1f, ELEMENT_INDEX = 0x20, FRAME_INDEX = 0x22,
    RELOAD = 0x24, MULTI_RELOAD = 0x26, AUTO_INIT = 0x4000,
    RX = 2, TX = 3,
    DATA_TO_PROGRAM = 0x144, TO_DATA = 1
};

static unsigned subaddress(Vc5416 *chip, uint16_t address)
{
    uint16_t index = chip->data[VC5416_DMSA];
    if (address == VC5416_DMSDI)
        ++chip->data[VC5416_DMSA];
    return index;
}

uint16_t vc5416_dma_read(Vc5416 *chip, uint16_t address)
{
    unsigned index = subaddress(chip, address);
    return index < 64 ? chip->dma.regs[index] : chip->bus.open_data;
}

void vc5416_dma_write(Vc5416 *chip, uint16_t address, uint16_t old, uint16_t value)
{
    Vc5416Dma *dma = &chip->dma;
    if (address == VC5416_DMSA)
        return;
    if (address != VC5416_DMPREC) {
        unsigned index = subaddress(chip, address);
        if (index < 64)
            dma->regs[index] = value;
        return;
    }

    unsigned active = value & 0x3f;
    if (active & 1u) {
        if (active != 1 || dma->regs[SYNC] ||
            (dma->regs[MODE] & ~TO_DATA) != DATA_TO_PROGRAM || dma->regs[DST_PAGE] > 3) {
            dma->failed = true;
            return;
        }
        dma->reading = true;
        dma->deadline = chip->cpu.cycles + 2;
        return;
    }
    dma->deadline = 0;
    if (active & ~((1u << RX) | (1u << TX)))
        dma->failed = true;
    for (unsigned ch = RX; ch <= TX; ++ch)
        if ((active & ~old) & (1u << ch))
            dma->frame_count[ch - RX] = dma->regs[ch * STRIDE + COUNT];
}

static bool write_word(Vc5416 *chip, uint16_t addr)
{
    Vc5416Dma *dma = &chip->dma;
    /* The top 32 words of page zero's MMR area are scratch RAM. */
    if ((dma->regs[MODE] & TO_DATA) || (addr >= 0x60 && addr < 0x80))
        return vc5416_data_store(chip, addr, dma->word);
    uint32_t target = ((uint32_t)dma->regs[DST_PAGE] << 16) | addr;
    return vc5416_program_store(chip, target, dma->word);
}

void vc5416_dma_service(Vc5416 *chip)
{
    Vc5416Dma *dma = &chip->dma;
    while (dma->deadline && chip->cpu.cycles >= dma->deadline) {
        if (dma->reading) {
            dma->word = vc5416_data_read(chip, dma->regs[SRC]++);
        } else {
            if (!write_word(chip, dma->regs[DST]++)) {
                dma->failed = true;
                dma->deadline = 0;
                return;
            }
            if (!dma->regs[COUNT]--) {
                chip->data[VC5416_DMPREC] &= (uint16_t)~1u;
                dma->deadline = 0;
                return;
            }
        }
        dma->reading = !dma->reading;
        dma->deadline += 2;
    }
}

static void serial_transfer(Vc5416 *chip, unsigned channel)
{
    Vc5416Dma *dma = &chip->dma;
    uint16_t *reg = &dma->regs[channel * STRIDE];
    bool tx = channel == TX;
    if ((tx && (reg[DST] != VC5416_DXR10 || reg[MODE] != 0xc541 || (reg[SYNC] >> 12) != 2)) ||
        (!tx && (reg[SRC] != VC5416_DRR10 || reg[MODE] != 0xc055 || (reg[SYNC] >> 12) != 1))) {
        dma->failed = true;
        return;
    }
    bool end = !reg[COUNT];
    if (tx) {
        vc5416_data_store(chip, VC5416_DXR10, vc5416_data_read(chip, reg[SRC]));
        reg[SRC] += dma->regs[end ? FRAME_INDEX : ELEMENT_INDEX];
    } else if (!vc5416_data_store(chip, reg[DST], vc5416_data_read(chip, VC5416_DRR10))) {
        dma->failed = true;
        return;
    }

    if (!end) {
        --reg[COUNT];
    } else if (reg[SYNC] & 0xff) {
        reg[COUNT] = dma->frame_count[channel - RX];
        --reg[SYNC];
    } else {
        unsigned reload = (chip->data[VC5416_DMPREC] & AUTO_INIT)
                          ? MULTI_RELOAD + 4 * channel : RELOAD;
        reg[SRC] = dma->regs[reload];
        reg[DST] = dma->regs[reload + 1];
        reg[COUNT] = dma->frame_count[channel - RX] = dma->regs[reload + 2];
        reg[SYNC] = (reg[SYNC] & 0xff00) | (dma->regs[reload + 3] & 0xff);
        chip->cpu.ifr |= (uint16_t)(1u << (8 + channel));
    }
}

bool vc5416_mcbsp0_clock(Vc5416 *chip, int16_t input, int16_t *output)
{
    unsigned channels = chip->data[VC5416_DMPREC];
    if (vc5416_rx_enabled(chip, 0)) {
        vc5416_receive(chip, 0, (uint16_t)input);
        if (channels & (1u << RX))
            serial_transfer(chip, RX);
    }
    if (vc5416_tx_enabled(chip, 0) && (channels & (1u << TX))) {
        serial_transfer(chip, TX);
        *output = (int16_t)chip->data[VC5416_DXR10];
        vc5416_transmitted(chip, 0);
        return true;
    }
    *output = 0;
    return false;
}
