#include "vc5416.h"

#include <string.h>

static uint16_t word(const uint8_t *p)
{
    return (uint16_t)((p[0] << 8) | p[1]);
}

static uint32_t address(const uint8_t *p)
{
    return ((uint32_t)word(p) << 16) | word(p + 2);
}

/* TI SPRA602F figure 11. Four legacy header words are ignored in serial
 * mode. The application starts at the supplied XPC:PC after the zero count.
 * This models the loader handoff, not the wire protocol or ROM execution. */
bool vc5416_boot_serial(Vc5416 *chip, Vc5416Pins pins, uint16_t *rom,
                        const uint8_t *image, size_t length)
{
    if (!image || length < 16 || word(image) != 0x08aa)
        return false;
    const uint32_t entry = address(image + 10);
    bool loaded = false;
    vc5416_init(chip, rom, pins);
    if (rom)
        memset(rom, 0xff, 0x4000 * sizeof(*rom));
    vc5416_set_mode(chip, C54_IPTR | C54_OVLY | C54_DROM);
    chip->cpu.st1 &= ~C54_XF;
    size_t offset = 14;
    while (length - offset >= 2) {
        unsigned count = word(image + offset);
        offset += 2;
        if (!count) {
            if (!loaded || offset != length)
                return false;
            chip->cpu.xpc = (uint16_t)(entry >> 16);
            chip->cpu.pc = (uint16_t)entry;
            return true;
        }
        if (length - offset < 4 + count * 2)
            return false;
        uint32_t dest = address(image + offset);
        offset += 4;
        if (dest >= 0x800000u || count > 0x800000u - dest)
            return false;
        loaded |= entry >= dest && entry < dest + count;
        for (unsigned i = 0; i < count; ++i, ++dest, offset += 2) {
            uint16_t value = word(image + offset);
            if (rom && dest >= 0xc000 && dest < 0x10000)
                rom[dest - 0xc000] = value;
            else if (!vc5416_program_store(chip, dest, value))
                return false;
        }
    }
    return false;
}
