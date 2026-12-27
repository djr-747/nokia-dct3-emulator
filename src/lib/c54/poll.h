#ifndef C54_POLL_H
#define C54_POLL_H

#include "alu.h"

/* A steady SUB *ARn,acc / BCD top,accEQ / LD *(addr),acc has no stores.
 * The LD occupies both delay words. Recognise all three issue positions
 * from the current fetch view, including code uploaded to writable RAM.
 * Only direct pages are stable for a grant. Never sample a device here. */
static inline const uint16_t *poll_match(const C54 *cpu, int64_t *reload)
{
    const C54Fetch *f = &cpu->bus->fetch;
    uint32_t pos = (((uint32_t)cpu->xpc << 16) | cpu->pc) - f->first;
    if (pos >= f->count)
        return 0;

    uint16_t word = f->words[pos];
    unsigned offset;
    if ((word & 0xfef8u) == 0x0880u)
        offset = 0;
    else if ((word & 0xfff7u) == 0xfa45u)
        offset = 1;
    else if ((word & 0xfeffu) == 0x10f8u)
        offset = 3;
    else
        return 0;

    if (pos < offset || f->count - (pos - offset) < 5 ||
        cpu->pc < offset || cpu->pc - offset > 0xfffbu ||
        cpu->idle || cpu->nmi || (cpu->imr & cpu->ifr) || cpu->entering ||
        cpu->repeat || cpu->repeat_cached || cpu->intm_guard || cpu->xc ||
        cpu->io_wait || (cpu->st1 & (C54_BRAF | C54_CMPT)))
        return 0;
    const uint16_t *w = f->words + (pos - offset);
    unsigned d = (w[0] >> 8) & 1u;
    if ((w[0] & 0xfef8u) != 0x0880u || w[1] != (0xfa45u | (d << 3)) ||
        w[2] != cpu->pc - offset || w[3] != (0x10f8u | (d << 8)))
        return 0;
    if (offset == 3) {
        if (cpu->delay != 2 || cpu->target != w[2] || cpu->target_page != cpu->xpc)
            return 0;
    } else if (cpu->delay) {
        return 0;
    }

    uint16_t x = cpu->ar[w[0] & 7u], y = w[4];
    const uint16_t *a = cpu->bus->read[x >> 8], *b = cpu->bus->read[y >> 8];
    if (!a || !b || a[(uint8_t)x] != b[(uint8_t)y])
        return 0;
    *reload = c54_extend(cpu, a[(uint8_t)x]);
    if (offset ? cpu->acc[d] != 0 || !(cpu->st0 & C54_C) : cpu->acc[d] != *reload)
        return 0;
    return w;
}

/* One turn takes 1 + 3 + 2 clocks. The two history slots hold the
 * latest SUB or LD (even phase), and BCD (odd phase). After a complete
 * turn both slots have been replaced, regardless of the entry phase. */
static inline void poll_advance(C54 *cpu, uint64_t budget)
{
    int64_t reload;
    const uint16_t *w = poll_match(cpu, &reload);
    if (!w)
        return;
    static const struct {
        uint8_t offset, owed, retired, even_age, odd_age;
    } phase[6] = {
        { 0, 0, 0, 2, 5 },  /* SUB */
        { 1, 0, 1, 1, 6 },  /* BCD */
        { 3, 2, 1, 2, 1 },
        { 3, 1, 1, 3, 2 },
        { 3, 0, 2, 4, 3 },  /* LD */
        { 0, 1, 2, 1, 4 },
    };
    unsigned d = (w[0] >> 8) & 1u;
    unsigned begin = cpu->delay ? 4u : (unsigned)cpu->pc - w[2];
    unsigned end = begin + budget % 6;
    uint64_t turns = budget / 6;
    if (end >= 6) {
        end -= 6;
        ++turns;
    }
    cpu->retired += 3 * turns + phase[end].retired - phase[begin].retired;
    cpu->cycles += budget;
    cpu->remaining = phase[end].owed;
    cpu->pc = w[2] + phase[end].offset;
    cpu->target = w[2];
    cpu->target_page = cpu->xpc;
    cpu->delay = phase[end].offset == 3 ? 2 : 0;
    cpu->st0 |= C54_C;
    cpu->acc[d] = 0;

    cpu->direct_sp = cpu->sp;
    C54Sample sample = {
        .acc = { cpu->acc[0], cpu->acc[1] }, .st0 = cpu->st0, .bio = cpu->bio
    };
    uint64_t odd = cpu->cycles - phase[end].odd_age;
    sample.tag = odd + 1;
    cpu->history[odd & 1u] = sample;
    uint64_t even = cpu->cycles - phase[end].even_age;
    sample.tag = even + 1;
    sample.acc[d] = phase[end].offset ? reload : 0;
    cpu->history[even & 1u] = sample;
    if (!phase[end].offset)
        cpu->acc[d] = reload;
}

#endif
