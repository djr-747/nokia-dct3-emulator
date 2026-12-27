#include "internal.h"
#include <limits.h>

/* One deadline across Timer_A, Timer_B, the watchdog and USART0.
 * Carry clock fractions across grants. Never poll once per oscillator tick. */
static unsigned watchdog_period(const Msp430F135 *chip)
{
    static const unsigned clocks[] = {32768, 8192, 512, 64};
    return clocks[chip->watchdog & 3];
}

static void earlier(unsigned *due, unsigned clocks)
{
    if (clocks < *due)
        *due = clocks;
}

static unsigned smclk_divisor(const Msp430F135 *chip)
{
    return 1u << ((chip->bcsctl2 >> 1) & 3);
}

static uint64_t aclk_period(const Msp430F135 *chip)
{
    return (uint64_t)chip->mclk_hz << ((chip->bcsctl1 >> 4) & 3);
}

void f135_schedule(Msp430F135 *chip)
{
    unsigned sm = UINT_MAX, ac = UINT_MAX;
    for (unsigned i = 0; i < 2; ++i) {
        F135Timer *t = &chip->timer[i];
        unsigned source = (t->ctl >> 8) & 3;
        if (source == 2)
            earlier(&sm, f135_timer_due(t));
        if (source == 1)
            earlier(&ac, f135_timer_due(t));
        /* Only an armed ACLK capture needs individual crystal edges. */
        if (i == F135_TA && (t->cctl[2] & 0x7100) == 0x5100)
            ac = 1;
    }
    if (!(chip->watchdog & F135_WDTHOLD)) {
        unsigned period = watchdog_period(chip);
        earlier(chip->watchdog & F135_WDTSSEL ? &ac : &sm, period - chip->watchdog_count % period);
    }
    if (chip->uart.remaining)
        earlier((chip->uart.tctl & 0x30) == 0x10 ? &ac : &sm, chip->uart.remaining);
    /* Bound the interval even for a completely stopped peripheral domain. */
    unsigned delay = 1u << 26;
    if (sm != UINT_MAX && !(chip->clock_sr & MSP430_SCG1))
        earlier(&delay, sm * smclk_divisor(chip) - chip->smclk_phase);
    if (ac != UINT_MAX && !(chip->clock_sr & MSP430_OSCOFF)) {
        uint64_t left = ac * aclk_period(chip) - chip->crystal_phase;
        uint64_t clocks = (left + chip->crystal_hz - 1) / chip->crystal_hz;
        if (clocks < delay)
            delay = (unsigned)clocks;
    }
    chip->next_event = chip->now + delay;
    chip->irq_check = true;
}

void f135_uart_start(Msp430F135 *chip)
{
    F135Uart *uart = &chip->uart;
    if (!uart->buffered || uart->remaining || !uart->divisor ||
        !(chip->me1 & F135_UTX) || (uart->ctl & F135_SWRST))
        return;
    unsigned bits = 9u + !!(uart->ctl & 0x10) + !!(uart->ctl & 0x20) + !!(uart->ctl & 0x80);
    unsigned clocks = bits * uart->divisor;
    for (unsigned i = 0; i < bits; ++i)
        clocks += (uart->mctl >> (i & 7)) & 1;
    uart->remaining = clocks;
    uart->shift = uart->txbuf;
    uart->buffered = false;
    uart->tctl &= ~F135_TXEPT;
    chip->ifg1 |= F135_UTX;
}

static void tick_uart(Msp430F135 *chip, unsigned smclk, unsigned aclk)
{
    F135Uart *uart = &chip->uart;
    if (!uart->remaining)
        return;
    const unsigned ticks = (uart->tctl & 0x30) == 0x10 ? aclk : smclk;
    if (ticks < uart->remaining) {
        uart->remaining -= ticks;
        return;
    }
    uint8_t byte = uart->shift;
    uart->remaining = 0;
    uart->tctl |= F135_TXEPT;
    f135_uart_start(chip);
    if (chip->pins.transmit)
        chip->pins.transmit(chip->pins.context, chip, byte);
}

void f135_sync(Msp430F135 *chip)
{
    const unsigned elapsed = (unsigned)(chip->now - chip->last_sync);
    if (!elapsed)
        return;
    chip->last_sync = chip->now;
    unsigned smclk = 0, aclk = 0;
    if (!(chip->clock_sr & MSP430_SCG1)) {
        const unsigned divisor = smclk_divisor(chip);
        unsigned ticks = elapsed + chip->smclk_phase;
        smclk = ticks / divisor;
        chip->smclk_phase = (uint8_t)(ticks % divisor);
    }
    if (!(chip->clock_sr & MSP430_OSCOFF)) {
        chip->crystal_phase += (uint64_t)elapsed * chip->crystal_hz;
        const uint64_t period = aclk_period(chip);
        if (chip->crystal_phase >= period) {
            aclk = (unsigned)(chip->crystal_phase / period);
            chip->crystal_phase %= period;
        }
    }
    f135_timer_tick(&chip->timer[F135_TA], F135_TA, smclk, aclk);
    f135_timer_tick(&chip->timer[F135_TB], F135_TB, smclk, aclk);
    tick_uart(chip, smclk, aclk);
    if (!(chip->watchdog & F135_WDTHOLD)) {
        chip->watchdog_count %= watchdog_period(chip);
        chip->watchdog_count += chip->watchdog & F135_WDTSSEL ? aclk : smclk;
        if (chip->watchdog_count >= watchdog_period(chip)) {
            chip->watchdog_count = 0;
            if (chip->watchdog & F135_WDTTMSEL)
                chip->ifg1 |= F135_WDTIFG;
            else
                chip->reset_pending = true;
        }
    }
}
