/* Exercise the compiled switches without running a CPU or touching memory. */
#include <stdint.h>
#include <stdio.h>
#include "generated/decode.inc"

static unsigned decode(uint16_t word)
{
#define ISSUE(handler, mode) return (D_##handler << 3) | (mode)
    switch (word >> 8) {
#include "generated/dispatch.inc"
    default:
    unsupported:
        return D_UNSUPPORTED;
    }
#undef ISSUE
}

int main(void)
{
    for (unsigned word = 0; word < 65536; ++word)
        printf("%u\n", decode((uint16_t)word));
    return ferror(stdout) != 0;
}
