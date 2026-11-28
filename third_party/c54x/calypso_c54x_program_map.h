#ifndef CALYPSO_C54X_PROGRAM_MAP_H
#define CALYPSO_C54X_PROGRAM_MAP_H
/* Program-address selection only: no memory, I/O, decode or observation.
 * Legacy geometry remains unchanged until the selected image supplies page1.
 * The opt-in window models the verified bit16 domain; higher bits are not
 * hardware claims. DARAM aliases are handled by the memory accessors;
 * immutable program words come from their acquired page, including holes. */
#include "calypso_c54x.h"

static inline uint32_t c54x_prog_xlate(const C54xState *s, uint16_t addr)
{
    if (s->program_page1) {
        uint8_t page = s->delay_slots ? s->delay_xpc : s->xpc;
        return (((uint32_t)page << 16) | addr) & 0x1FFFFu;
    }
    if (s->c542) return addr;
    /* Preserve the historical ROM4 upper fixed window and banked middle. */
    if (addr >= 0x8000u && addr < 0xE000u)
        return (((uint32_t)s->xpc << 16) | addr) & (C54X_PROG_SIZE - 1u);
    return addr;
}

static inline uint32_t c54x_prog_accumulator_xlate(uint32_t addr)
{
    /* SPRU172C4-136: A supplies the address independently of XPC. */
    return addr & 0x1FFFFu;
}
#endif
