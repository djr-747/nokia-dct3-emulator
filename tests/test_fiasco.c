/* Sparse, out-of-order WinTesla records. No firmware files required. */
#include "fiasco.h"
#include <assert.h>

int main(void)
{
    const uint8_t records[] = {
        0x0b, 0, 0, 12, 0xfa, 0, 0, 3, 0xf6, 1, 2, 3,
        0x0b, 0, 0,  5, 0xf7, 0, 0, 2, 0x01, 4, 5,
    };
    const uint8_t mcu[] = {0, 0, 0, 0, 0xff, 4, 5, 0xff, 0xff, 0xff, 0xff, 0xff, 1, 2, 3, 0};
    uint8_t memory[sizeof mcu] = {0};
    FiascoSpan span;
    assert(fiasco_load(memory, sizeof memory, 4, records, sizeof records, true, &span));
    assert(span.blocks == 2 && span.lo == 5 && span.hi == 15 && span.offset == sizeof records);
    assert(!memcmp(memory, mcu, sizeof mcu));

    memset(memory, 0x77, sizeof memory);
    assert(fiasco_load(memory, sizeof memory, 4, records, sizeof records, false, &span));
    assert(memory[4] == 0x77 && memory[5] == 4 && memory[11] == 0x77 && memory[14] == 3);
    assert(!fiasco_load(memory, 14, 4, records, sizeof records, true, &span));
    assert(!fiasco_load(memory, sizeof memory, 6, records, sizeof records, true, &span));
    for (size_t n = 0; n < sizeof records; ++n) {
        if (n == FIASCO_HEADER_SIZE + 3) continue;  /* one complete record */
        assert(!fiasco_load(memory, sizeof memory, 4, records, n, true, &span));
    }

    static const uint8_t large[FIASCO_HEADER_SIZE + 0x10001] = {
        0x0b, 0x20, 0, 0, 0, 1, 0, 1, 0xdd
    };
    uint32_t addr, len;
    assert(fiasco_block(large, sizeof large, &addr, &len));
    assert(addr == 0x200000 && len == 0x10001);
    assert(!fiasco_block(large, sizeof large - 1, &addr, &len));
    return 0;
}
