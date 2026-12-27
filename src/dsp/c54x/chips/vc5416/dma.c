#include "dma.h"

/* SPRU131G table 8-12. Channel 0 performs memory transfers. The current
 * serial channels select receive or transmit with the DMSFC event. */
enum {
    SRC, DST, COUNT, SYNC, MODE, STRIDE,
    DST_PAGE = 0x1f, ELEMENT_INDEX = 0x20, FRAME_INDEX = 0x22,
    RELOAD = 0x24, MULTI_RELOAD = 0x26, AUTOIX = 0x4000,
    SPACE_MASK = 0x00c3, DATA_TO_DATA = 0x0041, ABU = 0x1000,
    FRAME_IRQ = 0x2000, DMA_IRQ = 0x4000, AUTO_INIT = 0x8000,
    FIRST_SERIAL = 2, LAST_SERIAL = 3, RECV0 = 1, XMIT0 = 2,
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
    if (active & ~((1u << FIRST_SERIAL) | (1u << LAST_SERIAL)))
        dma->failed = true;
    for (unsigned ch = FIRST_SERIAL; ch <= LAST_SERIAL; ++ch)
        if ((active & ~old) & (1u << ch))
            dma->frame_count[ch - FIRST_SERIAL] = dma->regs[ch * STRIDE + COUNT];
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

/* SPRU302B table 3-10. McBSP0 occupies one fixed register. The other
 * end of the transfer uses the channel's source or destination index.
 * The frame stride replaces the element stride on the final word. */
static uint16_t data_stride(const Vc5416Dma *dma, unsigned index, bool end)
{
    switch (index) {
    case 0: return 0;
    case 1: return 1;
    case 2: return UINT16_MAX;
    case 3: case 4: return dma->regs[ELEMENT_INDEX + index - 3];
    default: return dma->regs[(end ? FRAME_INDEX : ELEMENT_INDEX) + index - 5];
    }
}

static void serial_transfer(Vc5416 *chip, unsigned channel, bool tx)
{
    Vc5416Dma *dma = &chip->dma;
    uint16_t *reg = &dma->regs[channel * STRIDE];
    const unsigned mode = reg[MODE];
    const unsigned source = (mode >> 8) & 7, destination = (mode >> 2) & 7;
    const unsigned index = tx ? source : destination;
    /* McBSP0 is mapped in data space. ABU uses a different counter
     * format. Address index 7 is reserved for both directions. */
    if ((mode & (ABU | SPACE_MASK)) != DATA_TO_DATA || index == 7 ||
        (tx && (reg[DST] != VC5416_DXR10 || destination)) ||
        (!tx && (reg[SRC] != VC5416_DRR10 || source))) {
        dma->failed = true;
        return;
    }
    if (!vc5416_data_store(chip, reg[DST], vc5416_data_read(chip, reg[SRC]))) {
        dma->failed = true;
        return;
    }
    const bool end = !reg[COUNT];
    reg[tx ? SRC : DST] += data_stride(dma, index, end);
    if (!end) {
        --reg[COUNT];
        return;
    }
    const bool last = !(reg[SYNC] & 0xff);
    if ((mode & DMA_IRQ) && (last || (mode & FRAME_IRQ)))
        chip->cpu.ifr |= (uint16_t)(1u << (8 + channel));
    if (!last) {
        reg[COUNT] = dma->frame_count[channel - FIRST_SERIAL];
        --reg[SYNC];
    } else if (mode & AUTO_INIT) {
        unsigned reload = (chip->data[VC5416_DMPREC] & AUTOIX)
                          ? MULTI_RELOAD + 4 * channel : RELOAD;
        reg[SRC] = dma->regs[reload];
        reg[DST] = dma->regs[reload + 1];
        reg[COUNT] = dma->frame_count[channel - FIRST_SERIAL] = dma->regs[reload + 2];
        reg[SYNC] = (reg[SYNC] & 0xff00) | (dma->regs[reload + 3] & 0xff);
    } else {
        chip->data[VC5416_DMPREC] &= (uint16_t)~(1u << channel);
    }
}

bool vc5416_mcbsp0_clock(Vc5416 *chip, int16_t input, int16_t *output)
{
    const unsigned channels = chip->data[VC5416_DMPREC];
    const bool rx = vc5416_rx_enabled(chip, 0);
    const bool tx = vc5416_tx_enabled(chip, 0);
    if (rx)
        vc5416_receive(chip, 0, (uint16_t)input);

    /* The player and recorder exchange the channel assignments. Only
     * the selected event clocks a channel. Its reload and IRQ number
     * always belong to the channel, independent of direction. */
    bool sent = false;
    for (unsigned ch = FIRST_SERIAL; ch <= LAST_SERIAL; ++ch) {
        if (!(channels & (1u << ch)))
            continue;
        unsigned event = chip->dma.regs[ch * STRIDE + SYNC] >> 12;
        if (event == RECV0) {
            if (rx)
                serial_transfer(chip, ch, false);
        } else if (event == XMIT0) {
            if (tx) {
                serial_transfer(chip, ch, true);
                sent = !chip->dma.failed;
            }
        } else {
            chip->dma.failed = true;
        }
    }
    *output = sent ? (int16_t)chip->data[VC5416_DXR10] : 0;
    if (sent)
        vc5416_transmitted(chip, 0);
    return sent;
}
