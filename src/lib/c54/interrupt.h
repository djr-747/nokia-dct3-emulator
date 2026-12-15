#ifndef C54_INTERRUPT_H
#define C54_INTERRUPT_H

#include "memory.h"

static inline unsigned vector_for(const C54 *cpu, unsigned line)
{
    return cpu->bus->vectors ? cpu->bus->vectors[line] : 16u + line;
}

static inline uint16_t vector_pc(const C54 *cpu, unsigned vector)
{
    return (uint16_t)((cpu->pmst & C54_IPTR) | ((vector & 31u) << 2));
}

/* SPRU131G 6.10. Hardware stacks PC only. XPC is saved by software. */
static inline void enter_isr(C54 *cpu, uint16_t resume)
{
    cpu->rtn = resume;
    c54_push(cpu, resume);
}

/* Run on the slow path only. A latched IMR-enabled request can wake IDLE
 * even with global masking. Delay words and single repeats are indivisible. */
static inline void arbitrate(C54 *cpu)
{
    if (cpu->remaining || cpu->repeat || cpu->xc || cpu->delay || cpu->intm_guard || cpu->io_wait)
        return;
    uint16_t enabled = cpu->ifr & cpu->imr;
    if (!cpu->nmi && !enabled)
        return;

    bool sleeping = cpu->idle != 0;
    cpu->idle = 0;
    unsigned vector = 1;
    if (cpu->nmi) {
        cpu->nmi = 0;
    } else {
        if (cpu->st1 & C54_INTM)
            return;
        if (!sleeping)
            enabled &= ~cpu->bus->deferred;
        if (!enabled)
            return;
        unsigned line = 0;
        while (!(enabled & (1u << line)))
            ++line;
        vector = vector_for(cpu, line);
        cpu->ifr &= ~(1u << line);
    }
    cpu->st1 |= C54_INTM;
    enter_isr(cpu, cpu->pc);
    cpu->pc = vector_pc(cpu, vector);
    cpu->entering = 1;
    cpu->remaining += sleeping ? 6u : 3u;
}

#endif
