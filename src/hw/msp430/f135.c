#include "internal.h"

/* The F13x interrupt priority is the vector address, highest first.
 * Only dedicated sources clear on entry. Reading a timer's IV register
 * or clearing a port's IFG bits acknowledges shared sources. */
enum {
    TB0 = 0xfffa, TBX = 0xfff8, WDT = 0xfff4, RX0 = 0xfff2, TX0 = 0xfff0,
    TA0 = 0xffec, TAX = 0xffea, PORT1 = 0xffe8, PORT2 = 0xffe2
};

static bool compare_irq(const F135Timer *t)
{
    return (t->cctl[0] & (F135_CCIE | F135_CCIFG)) == (F135_CCIE | F135_CCIFG);
}

static uint16_t pending(Msp430F135 *chip)
{
    uint8_t requests = chip->ie1 & chip->ifg1;
    if (compare_irq(&chip->timer[F135_TB]))
        return TB0;
    if (f135_timer_vector(&chip->timer[F135_TB], F135_TB, false))
        return TBX;
    if (requests & F135_WDTIFG)
        return WDT;
    if (requests & F135_URX)
        return RX0;
    if (requests & F135_UTX)
        return TX0;
    if (compare_irq(&chip->timer[F135_TA]))
        return TA0;
    if (f135_timer_vector(&chip->timer[F135_TA], F135_TA, false))
        return TAX;
    if (chip->port[0].ifg & chip->port[0].ie)
        return PORT1;
    if (chip->port[1].ifg & chip->port[1].ie)
        return PORT2;
    chip->irq_check = false;
    return 0;
}

static void acknowledge(Msp430F135 *chip, uint16_t vector)
{
    switch (vector) {
    case TB0: case TA0:
        f135_sync(chip);
        chip->timer[vector == TB0 ? F135_TB : F135_TA].cctl[0] &= ~F135_CCIFG;
        f135_schedule(chip);
        break;
    case WDT: chip->ifg1 &= ~F135_WDTIFG; break;
    case RX0: chip->ifg1 &= ~F135_URX; break;
    case TX0: chip->ifg1 &= ~F135_UTX; break;
    }
}

static Msp430Result power_up(Msp430F135 *chip, const Msp430Bus *bus)
{
    /* A watchdog power-up clear retains RAM, external levels and board time. */
    for (unsigned i = 0; i < 6; ++i)
        chip->port[i] = (F135Port){.in = chip->port[i].in};
    chip->timer[0] = chip->timer[1] = (F135Timer){0};
    chip->uart = (F135Uart){.ctl = F135_SWRST, .tctl = F135_TXEPT};
    chip->ie1 = chip->me1 = 0;
    chip->ifg1 = F135_UTX | (chip->resets ? F135_WDTIFG : 0);
    chip->dcoctl = 0x60;
    chip->bcsctl1 = 0x84;
    chip->clock_sr = chip->bcsctl2 = chip->smclk_phase = 0;
    chip->watchdog = chip->watchdog_count = 0;
    chip->reset_pending = false;
    chip->last_sync = chip->now;
    chip->crystal_phase = 0;
    f135_schedule(chip);
    Msp430Result result = msp430_reset(&chip->cpu, bus);
    chip->boundary = chip->now + chip->cpu.cycles;
    return result;
}

bool f135_init(Msp430F135 *chip, const uint8_t *program, size_t length,
               uint32_t mclk_hz, uint32_t crystal_hz, F135Pins pins)
{
    if (!chip || !program || length != F135_PROGRAM_SIZE || !crystal_hz ||
        crystal_hz > mclk_hz || mclk_hz > 16000000)
        return false;
    *chip = (Msp430F135){
        .program = program, .mclk_hz = mclk_hz, .crystal_hz = crystal_hz, .pins = pins
    };
    const Msp430Bus bus = {.context = chip, .transfer = f135_transfer};
    return power_up(chip, &bus) == MSP430_OK;
}

Msp430Result f135_run_until(Msp430F135 *chip, uint64_t deadline)
{
    const Msp430Bus bus = {
        .context = chip, .transfer = f135_transfer, .cache = &chip->cache,
        .rom = chip->program, .rom_base = F135_PROGRAM_BASE, .rom_size = F135_PROGRAM_SIZE,
        .ram = chip->ram, .ram_base = F135_RAM_BASE, .ram_size = F135_RAM_SIZE
    };
    Msp430 *cpu = &chip->cpu;
    for (;;) {
        if (chip->now >= chip->next_event) {
            f135_sync(chip);
            f135_schedule(chip);
        }
        if (chip->reset_pending) {
            ++chip->resets;
            power_up(chip, &bus);
        }
        if (cpu->fault || chip->now >= deadline)
            return cpu->fault;

        if (chip->now >= chip->boundary) {
            uint16_t vector = chip->irq_check && (cpu->r[MSP430_SR] & MSP430_GIE)
                              ? pending(chip) : 0;
            uint64_t before = cpu->cycles;
            if (vector) {
                if (msp430_interrupt(cpu, &bus, vector) != MSP430_OK)
                    return cpu->fault;
                acknowledge(chip, vector);
                ++chip->interrupts;
            } else if (!(cpu->r[MSP430_SR] & MSP430_CPUOFF)) {
                if (msp430_step(cpu, &bus) != MSP430_OK)
                    return cpu->fault;
                ++chip->instructions;
            }
            chip->boundary = chip->now + (cpu->cycles - before);
            uint16_t clocks = cpu->r[MSP430_SR] & (MSP430_SCG1 | MSP430_OSCOFF);
            if (chip->clock_sr != clocks) {
                f135_sync(chip);
                chip->clock_sr = clocks;
                f135_schedule(chip);
            }
            if (chip->reset_pending)
                continue;
        }
        /* A sleeping core skips straight to the next peripheral edge. */
        uint64_t next = chip->next_event < deadline ? chip->next_event : deadline;
        if (chip->boundary > chip->now && chip->boundary < next)
            next = chip->boundary;
        chip->now = next;
    }
}
