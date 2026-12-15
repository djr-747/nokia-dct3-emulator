#include <assert.h>
#include "dsp/c54x/chips/vc5416/vc5416.h"

static Vc5416 chip;
static uint16_t rom[0x4000];

int main(void)
{
    uint8_t table[] = {
        8, 0xaa, 0, 0x18, 0, 3, 8, 0, 0, 16, 0, 0, 4, 0,
        0, 2, 0, 0, 4, 0, 0xf8, 0x82, 0x80, 0,
        0, 1, 0, 2, 0x80, 0, 0xe8, 0x2a,
        0, 1, 0, 0, 0xff, 0x80, 0xe9, 0x37,
        0, 0, 0
    };
    size_t end = sizeof(table) - 1;
    Vc5416Pins pins = { 0 };
    assert(vc5416_boot_serial(&chip, pins, rom, table, end));
    assert(chip.cpu.pc == 0x400 && chip.data[0x400] == 0xf882);
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE && chip.cpu.xpc == 2);
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE && chip.cpu.acc[0] == 42);
    assert(!vc5416_program_store(&chip, 0xff80, 0));
    vc5416_reset(&chip);
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE && chip.cpu.acc[1] == 55);
    assert(!vc5416_boot_serial(&chip, pins, NULL, table, end));
    assert(!vc5416_boot_serial(&chip, pins, rom, table, end + 1));
    for (size_t n = 0; n < end; ++n)
        assert(!vc5416_boot_serial(&chip, pins, rom, table, n));
    table[13] = 2; /* Entry immediately outside the first block. */
    assert(!vc5416_boot_serial(&chip, pins, rom, table, end));
    table[13] = 0;
    table[26] = 0x80; /* XPC exceeds seven bits. */
    assert(!vc5416_boot_serial(&chip, pins, rom, table, end));
    return 0;
}
