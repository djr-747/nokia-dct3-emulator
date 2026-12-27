/* Independent arithmetic oracles exercise fetch, decode and writeback. */
#include "fixture.h"

enum { C = MSP430_C, N = MSP430_N, Z = MSP430_Z, V = MSP430_V };

static void bytes(TestMachine *m)
{
    /* Exhaust the two possible carry inputs even for instructions ignoring C. */
    static const unsigned ops[] = {5, 6, 7, 8, 9, 11, 14, 15};
    uint16_t *r = m->cpu.r;
    for (unsigned k = 0; k < sizeof ops / sizeof *ops; ++k) {
        unsigned op = ops[k];
        for (int a = 0; a <= 255; ++a) {
            for (int b = 0; b <= 255; ++b) {
                for (int c = 0; c <= 1; ++c) {
                    prepare(m, (op << 12) | 0x445, MSP430_GIE | V | N | Z | c);
                    r[4] = 0xa500 | a;
                    r[5] = 0xb600 | b;
                    step(m, 1);
                    const int sa = a < 128 ? a : a - 256;
                    const int sb = b < 128 ? b : b - 256;
                    int value, signed_value = 0;
                    bool carry, overflow;
                    if (op == 5 || op == 6) {
                        value = a + b + (op == 6 ? c : 0);
                        signed_value = sa + sb + (op == 6 ? c : 0);
                        carry = value > 255;
                    } else if (op < 10) {
                        value = b - a - (op == 7 ? 1 - c : 0);
                        signed_value = sb - sa - (op == 7 ? 1 - c : 0);
                        carry = value >= 0;
                    } else {
                        value = op == 14 ? a ^ b : a & b;
                        carry = value != 0;
                    }
                    overflow = (signed_value < -128 || signed_value > 127) ||
                               (op == 14 && sa < 0 && sb < 0);
                    unsigned result = (uint8_t)value;
                    unsigned expected = MSP430_GIE | (carry ? C : 0) | (!result ? Z : 0) |
                                        (result & 128 ? N : 0) | (overflow ? V : 0);
                    assert(r[2] == expected && r[4] == (0xa500 | a));
                    assert(r[5] == (op == 9 || op == 11 ? (unsigned)(0xb600 | b) : result));
                }
            }
        }
    }
}

static void decimal(TestMachine *m, bool byte, bool exhaustive)
{
    uint16_t bcd[10000];
    const unsigned base = byte ? 100 : 10000;
    const unsigned sign = byte ? 0x80 : 0x8000;
    for (unsigned n = 0; n < base; ++n)
        bcd[n] = ((n / 1000) << 12) | ((n / 100 % 10) << 8) | ((n / 10 % 10) << 4) | (n % 10);
    unsigned checked = 0;
    uint16_t *r = m->cpu.r;
    put(m, CODE, byte ? 0xa445 : 0xa405);
    for (unsigned x = 0; x < base; ++x) {
        /* Sweep every source in the fast suite. The optional run also
         * sweeps every possible word destination for each source. */
        for (unsigned y = 0; y < base; y += byte || exhaustive ? 1 : 999) {
            for (unsigned c = 0; c < 2; ++c) {
                const unsigned sum = x + y + c;
                const unsigned value = bcd[sum % base];
                const unsigned control = MSP430_GIE | MSP430_SCG0 | (x & 1 ? V : 0);
                r[0] = CODE;
                r[2] = control | c | N | Z;
                r[4] = bcd[x] | (byte ? 0xea00 : 0);
                r[5] = bcd[y] | (byte ? 0xbc00 : 0);
                step(m, 1);
                assert(r[0] == CODE + 2 && r[4] == (bcd[x] | (byte ? 0xea00 : 0)));
                assert(r[5] == value && r[2] == (control | ((value & sign) ? N : 0) |
                        (!value ? Z : 0) | (sum >= base ? C : 0)));
                ++checked;
            }
        }
    }
    printf("DADD.%c passed %u cases\n", byte ? 'B' : 'W', checked);
}

int main(int argc, char **argv)
{
    TestMachine m;
    init(&m);
    bytes(&m);
    decimal(&m, true, true);
    decimal(&m, false, argc == 2 && !strcmp(argv[1], "--exhaustive"));
    puts("MSP430 arithmetic passed");
}
