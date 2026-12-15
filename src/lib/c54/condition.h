#ifndef C54_CONDITION_H
#define C54_CONDITION_H

#include "c54.h"
#include <stdbool.h>

/* Oldest issue within the preceding one or two clocks. A stall can leave
 * either or both slots unused. Consume the old slot before replacing it. */
static inline const C54Sample *c54_earlier(const C54 *cpu, unsigned age,
                                          const C54Sample *current)
{
    uint64_t now = cpu->cycles;
    const C54Sample *one = &cpu->history[(now ^ 1u) & 1u];
    const C54Sample *two = &cpu->history[now & 1u];
    if (age == 2 && now >= 2 && two->tag == now - 1)
        return two;
    return now && one->tag == now ? one : current;
}

/* SPRU172C Appendix A. The two groups have independent, combinable tests.
 * Testing OV/NOV consumes the chosen accumulator's sticky overflow. */
static inline bool c54_condition(C54 *cpu, uint8_t code, const C54Sample *sample)
{
    if (!(code & 0x40)) {
        unsigned bits = ((sample->st0 & C54_TC) ? 16u : 0u)
                      | ((sample->st0 & C54_C) ? 4u : 0u)
                      | !sample->bio;
        return !((bits ^ code) & (code >> 1) & 0x15u);
    }
    unsigned which = (code >> 3) & 1u;
    if (code & 0x20) {
        uint16_t mask = which ? C54_OVB : C54_OVA;
        cpu->st0 &= ~mask;
        if (!!(sample->st0 & mask) != !!(code & 0x10))
            return false;
    }
    int64_t value = sample->acc[which];
    switch (code & 7u) {
    /* Both comparison-enable bits clear leaves only the OV test.
     * Bit zero alone does not select an accumulator comparison. */
    case 0: case 1: return true;
    case 2: return value >= 0;
    case 3: return value < 0;
    case 4: return value != 0;
    case 5: return value == 0;
    case 6: return value > 0;
    case 7: return value <= 0;
    default: return false;
    }
}

/* Delays cover two instruction words. Far transfers must fetch those
 * words under the original XPC before selecting the target page. */
static inline uint16_t c54_branch(C54 *cpu, uint16_t next, uint16_t target,
                                  uint8_t page, bool delayed)
{
    if (delayed) {
        cpu->target = target;
        cpu->target_page = page;
        cpu->delay = 2;
        return next;
    }
    cpu->xpc = page;
    return target;
}

#endif
