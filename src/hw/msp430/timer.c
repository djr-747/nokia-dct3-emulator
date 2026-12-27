#include "internal.h"
#include <limits.h>

/* Timer_A3 and Timer_B3 share the count/compare model. A phase around
 * the up/down triangle avoids iterating over individual SMCLK edges. */
static unsigned period(const F135Timer *t)
{
    switch ((t->ctl >> 4) & 3) {
    case 1: return t->ccr[0] ? t->ccr[0] + 1u : 0;
    case 2: {
        /* Timer_B CNTL selects the continuous-mode wrap. Timer_A
         * reserves these bits and always counts to FFFF. */
        static const unsigned lengths[] = {65536, 4096, 1024, 256};
        return lengths[(t->ctl >> 11) & 3];
    }
    case 3: return 2u * t->ccr[0];
    default: return 0;
    }
}

static unsigned position(const F135Timer *t, unsigned cycle)
{
    if (t->counter >= cycle)
        return cycle - 1;
    return t->down && t->counter ? cycle - t->counter : t->counter;
}

static unsigned distance(unsigned cycle, unsigned from, unsigned to)
{
    return to > from ? to - from : cycle - from + to;
}

static unsigned compare_due(const F135Timer *t, unsigned channel, unsigned cycle, unsigned pos)
{
    unsigned at = t->ccr[channel];
    if (at >= cycle || (t->cctl[channel] & F135_CAP))
        return UINT_MAX;
    unsigned clocks = distance(cycle, pos, at);
    if ((t->ctl & 0x30) == 0x30) {
        if (at > t->ccr[0])
            return UINT_MAX;
        if (at) {
            unsigned back = distance(cycle, pos, cycle - at);
            if (back < clocks)
                clocks = back;
        }
    }
    return clocks;
}

unsigned f135_timer_due(const F135Timer *t)
{
    const unsigned cycle = period(t);
    if (!cycle)
        return UINT_MAX;
    unsigned pos = position(t, cycle);
    unsigned next = (t->ctl & F135_TIFG) ? UINT_MAX : cycle - pos;
    for (unsigned i = 0; i < 3; ++i) {
        if (t->cctl[i] & F135_CCIFG)
            continue;
        unsigned due = compare_due(t, i, cycle, pos);
        if (due < next)
            next = due;
    }
    if (next == UINT_MAX)
        return next;
    return (next << ((t->ctl >> 6) & 3)) - t->prescale;
}

void f135_timer_tick(F135Timer *t, unsigned index, unsigned smclk, unsigned aclk)
{
    const unsigned source = (t->ctl >> 8) & 3;
    const unsigned div = (t->ctl >> 6) & 3;
    const unsigned cycle = period(t);
    if (!cycle)
        return;
    unsigned input = source == 2 ? smclk : source == 1 ? aclk : 0;
    const unsigned count = (input + t->prescale) >> div;
    t->prescale = (uint8_t)((input + t->prescale) & ((1u << div) - 1));
    if (count) {
        unsigned pos = position(t, cycle);
        if (pos + count >= cycle)
            t->ctl |= F135_TIFG;
        for (unsigned i = 0; i < 3; ++i)
            if (count >= compare_due(t, i, cycle, pos))
                t->cctl[i] |= F135_CCIFG;
        pos = (pos + count) % cycle;
        t->down = (t->ctl & 0x30) == 0x30 && pos > t->ccr[0];
        t->counter = (uint16_t)(t->down ? cycle - pos : pos);
    }
    /* F135 CCI2B on Timer_A is internally connected to ACLK. The
     * scheduler visits each rising edge when this capture is armed. */
    if (index == F135_TA && aclk && (t->cctl[2] & 0x7100) == 0x5100) {
        if (t->unread & 4)
            t->cctl[2] |= F135_COV;
        t->ccr[2] = t->counter;
        t->cctl[2] |= F135_CCIFG;
        t->unread |= 4;
    }
}

unsigned f135_timer_vector(F135Timer *t, unsigned index, bool clear)
{
    for (unsigned i = 1; i < 3; ++i) {
        if ((t->cctl[i] & (F135_CCIE | F135_CCIFG)) == (F135_CCIE | F135_CCIFG)) {
            if (clear)
                t->cctl[i] &= ~F135_CCIFG;
            return i * 2;
        }
    }
    if ((t->ctl & (F135_TIE | F135_TIFG)) == (F135_TIE | F135_TIFG)) {
        if (clear)
            t->ctl &= ~F135_TIFG;
        return index == F135_TB ? 14 : 10;
    }
    return 0;
}

bool f135_timer_io(Msp430F135 *chip, uint16_t at, bool write, uint16_t *value)
{
    unsigned index = (at == F135_TBIV || at >= F135_TBCTL) ? F135_TB : F135_TA;
    F135Timer *t = &chip->timer[index];
    if (at == F135_TAIV || at == F135_TBIV) {
        unsigned code = f135_timer_vector(t, index, true);
        if (!write)
            *value = (uint16_t)code;
        return true;
    }
    unsigned offset = at - (index == F135_TA ? F135_TACTL : F135_TBCTL);
    uint16_t *reg;
    if (!offset) {
        reg = &t->ctl;
        if (write) {
            if (*value & F135_TCLR) {
                t->counter = 0;
                t->prescale = 0;
                t->down = false;
            }
            if (((t->ctl ^ *value) & 0x30) != 0)
                t->down = false;
            t->prescale &= (1u << ((*value >> 6) & 3)) - 1;
            *reg = *value & ~F135_TCLR;
            if (index == F135_TA)
                *reg &= 0x03ff;
            return true;
        }
    } else if (offset >= 2 && offset <= 6) {
        reg = &t->cctl[(offset - 2) / 2];
    } else if (offset == 0x10) {
        reg = &t->counter;
    } else if (offset >= 0x12 && offset <= 0x16) {
        unsigned channel = (offset - 0x12) / 2;
        reg = &t->ccr[channel];
        if (!write)
            t->unread &= ~(1u << channel);
    } else {
        return false;
    }
    if (write)
        *reg = *value;
    else
        *value = *reg;
    return true;
}
