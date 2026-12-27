#include "internal.h"

/* SLAS272H, peripheral file map. Byte peripherals and word peripherals
 * are separate bus targets. No transfer spans two byte peripheral registers. */
enum {
    IE1 = 0, IFG1 = 2, ME1 = 4, P3IN = 0x18, P4IN = 0x1c,
    P1IN = 0x20, P2IN = 0x28, P5IN = 0x30, P6IN = 0x34,
    DCOCTL = 0x56, BCSCTL1 = 0x57, BCSCTL2 = 0x58,
    U0CTL = 0x70, U0TCTL, U0RCTL, U0MCTL, U0BR0, U0BR1, U0RXBUF, U0TXBUF,
    WDTCTL = 0x120
};

void f135_input(Msp430F135 *chip, unsigned port, uint8_t mask, uint8_t levels)
{
    if (!port || port > 6)
        return;
    F135Port *p = &chip->port[port - 1];
    uint8_t previous = p->in;
    p->in = (previous & ~mask) | (levels & mask);
    if (port <= 2) {
        p->ifg |= (previous ^ p->in) & (p->in ^ p->ies) & ~p->sel;
        chip->irq_check = true;
    }
}

static bool port_io(Msp430F135 *chip, unsigned at, bool write, uint16_t *value)
{
    static const uint8_t ports[] = {3, 4, 1, 1, 2, 2, 5, 6};
    unsigned port = ports[(at - P3IN) / 4];
    unsigned offset = at & (port <= 2 ? 7 : 3);
    F135Port *p = &chip->port[port - 1];
    uint8_t *reg;
    switch (offset) {
    case 0: {
        if (write)
            return false;
        uint8_t inputs = chip->pins.read_port
            ? chip->pins.read_port(chip->pins.context, chip, port, p->in) : p->in;
        *value = (inputs & ~p->dir) | (p->out & p->dir);
        return true;
    }
    case 1: reg = &p->out; break;
    case 2: reg = &p->dir; break;
    case 3: reg = port <= 2 ? &p->ifg : &p->sel; break;
    case 4: reg = &p->ies; break;
    case 5: reg = &p->ie; break;
    case 6: reg = &p->sel; break;
    default: return false;
    }
    if (write) {
        uint8_t previous = *reg;
        *reg = (uint8_t)*value;
        if (offset == 1 && chip->pins.write_port)
            chip->pins.write_port(chip->pins.context, chip, port, previous);
        if (port <= 2)
            chip->irq_check = true;
    } else {
        *value = *reg;
    }
    return true;
}

bool f135_receive(Msp430F135 *chip, uint8_t byte)
{
    F135Uart *uart = &chip->uart;
    if (!(chip->me1 & F135_URX) || (uart->ctl & F135_SWRST))
        return false;
    if (uart->unread)
        uart->rctl |= 0x22; /* OE, RXERR */
    uart->rxbuf = uart->ctl & 0x10 ? byte : byte & 0x7f;
    uart->unread = true;
    chip->ifg1 |= F135_URX;
    chip->irq_check = true;
    return true;
}

static bool byte_io(Msp430F135 *chip, unsigned at, bool write, uint16_t *value)
{
    F135Uart *uart = &chip->uart;
    uint8_t *reg;
    switch (at) {
    case IE1: reg = &chip->ie1; break;
    case IFG1: reg = &chip->ifg1; break;
    case ME1: reg = &chip->me1; break;
    case DCOCTL: reg = &chip->dcoctl; break;
    case BCSCTL1: reg = &chip->bcsctl1; break;
    case BCSCTL2: reg = &chip->bcsctl2; break;
    case U0CTL: reg = &uart->ctl; break;
    case U0TCTL: reg = &uart->tctl; break;
    case U0RCTL: reg = &uart->rctl; break;
    case U0MCTL: reg = &uart->mctl; break;
    case U0BR0: case U0BR1: {
        unsigned shift = (at - U0BR0) * 8;
        if (write)
            uart->divisor = (uart->divisor & ~(0xffu << shift)) | ((*value & 255) << shift);
        else
            *value = (uart->divisor >> shift) & 255;
        return true;
    }
    case U0RXBUF:
        if (write)
            return false;
        *value = uart->rxbuf;
        uart->unread = false;
        uart->rctl &= 0x0c;
        chip->ifg1 &= ~F135_URX;
        return true;
    case U0TXBUF: reg = &uart->txbuf; break;
    default: return false;
    }
    if (!write) {
        *value = *reg;
        return true;
    }
    uint8_t old = *reg;
    *reg = (uint8_t)*value;
    if (at == U0CTL && (*reg & F135_SWRST)) {
        chip->ie1 &= ~(F135_UTX | F135_URX);
        chip->ifg1 = (chip->ifg1 & ~F135_URX) | F135_UTX;
        uart->buffered = uart->unread = false;
        uart->remaining = 0;
        uart->tctl |= F135_TXEPT;
    } else if (at == U0TCTL) {
        *reg = (*reg & ~F135_TXEPT) | (old & F135_TXEPT);
    } else if (at == U0TXBUF) {
        chip->ifg1 &= ~F135_UTX;
        uart->buffered = true;
    } else if (at == BCSCTL1 && ((old ^ *reg) & 0x30)) {
        chip->crystal_phase = 0;
    } else if (at == BCSCTL2 && ((old ^ *reg) & 6)) {
        chip->smclk_phase = 0;
    }
    f135_uart_start(chip);
    return true;
}

static bool watchdog_io(Msp430F135 *chip, bool write, uint16_t *value)
{
    if (!write) {
        *value = 0x6900 | chip->watchdog;
    } else if ((*value >> 8) != 0x5a) {
        chip->reset_pending = true;
    } else {
        if (*value & F135_WDTCNTCL)
            chip->watchdog_count = 0;
        chip->watchdog = (uint8_t)*value & ~F135_WDTCNTCL;
    }
    return true;
}

bool f135_transfer(void *context, Msp430Access access, uint16_t at, uint16_t *value)
{
    Msp430F135 *chip = context;
    const bool byte = access == MSP430_READ8 || access == MSP430_WRITE8;
    const bool write = access == MSP430_WRITE8 || access == MSP430_WRITE16;
    if (!byte)
        at &= 0xfffe;
    if (at >= F135_PROGRAM_BASE) {
        if (write)
            return false;
        const uint8_t *p = chip->program + (at - F135_PROGRAM_BASE);
        *value = byte ? *p : p[0] | (uint16_t)(p[1] << 8);
        return true;
    }
    if (at >= F135_RAM_BASE) {
        if (at >= F135_RAM_BASE + F135_RAM_SIZE)
            return false;
        uint8_t *p = chip->ram + (at - F135_RAM_BASE);
        if (write) {
            p[0] = (uint8_t)*value;
            if (!byte)
                p[1] = (uint8_t)(*value >> 8);
        } else {
            *value = byte ? *p : p[0] | (uint16_t)(p[1] << 8);
        }
        return true;
    }
    if (access == MSP430_FETCH)
        return false;
    if (at >= P3IN && at <= P6IN + 3)
        return port_io(chip, at, write, value);
    f135_sync(chip);
    bool ok;
    if (at < 0x100)
        ok = byte_io(chip, at, write, value);
    else if (byte)
        return false;
    else if (at == WDTCTL)
        ok = watchdog_io(chip, write, value);
    else
        ok = f135_timer_io(chip, at, write, value);
    f135_schedule(chip);
    return ok;
}
