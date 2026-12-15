#include <assert.h>
#include "c54.h"

static void status_and_carry(void)
{
    uint16_t code[] = { 0xf7b8, 0xf5bb, 0x0682, 0x0e82, 0xf6b8 };
    const C54Bus bus = { .fetch = { .words = code, .count = 5 }, .open_data = 0xffff };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x100;
    cpu.acc[0] = -1;
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.st1 == C54_SXM && cpu.st0 == C54_C);
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 65535 && cpu.st0 == C54_C);
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0 && cpu.st0 == C54_C && !cpu.st1);
}

static void high_and_cross(void)
{
    uint16_t code[] = { 0x3d82, 0x4182, 0xf110, 1, 0xf400 };
    const C54Bus bus = { .fetch = { .words = code, .count = 5 }, .open_data = 1 };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x100;
    cpu.acc[0] = INT32_MAX;
    cpu.st1 = C54_OVM;
    cpu.st0 = C54_C;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == INT32_MAX && cpu.st0 == (C54_C | C54_OVB));
    cpu.st0 = 0;
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == INT32_MAX - 65536 && !cpu.st0);
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == INT32_MAX - 1 && cpu.st0 == C54_C);
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == INT32_MAX && (cpu.st0 & C54_OVA));
}

/* SUB Smem,16,src,dst only clears carry on a borrow at bit 32.
 * The guard byte participates in the result but cannot pay that borrow. */
static void high_borrow(void)
{
    static const struct {
        int64_t src, expected;
        uint16_t word, borrow;
    } cases[] = {
        { 0x10000, -0x10000, 2, 1 }, { 0x30000, 0x10000, 2, 0 },
        { 0x20000, 0, 2, 0 }, { 0, 0x10000, 0xffff, 1 },
        { 0x100000000LL, 0xfffe0000LL, 2, 1 }
    };
    uint16_t op, data[256] = { 0 };
    const C54Bus bus = { .fetch = { .words = &op, .count = 1 }, .read[2] = data };
    for (unsigned form = 0; form < 4; ++form) {
        unsigned src = form >> 1, dst = form & 1;
        op = 0x40ce | (form << 8);
        for (unsigned i = 0; i < sizeof cases / sizeof *cases; ++i) {
            for (unsigned carry = 0; carry < 2; ++carry) {
                C54 c;
                c54_reset(&c, &bus, 0);
                c.ar[6] = 0x200;
                c.st1 = C54_SXM;
                c.st0 = carry ? C54_C : 0;
                data[0] = cases[i].word;
                c.acc[src] = cases[i].src;
                int64_t other = c.acc[dst ^ 1];
                assert(c54_step(&c) == C54_STOP_DEADLINE);
                assert(c.acc[dst] == cases[i].expected && c.acc[dst ^ 1] == other);
                assert(!!(c.st0 & C54_C) == (carry && !cases[i].borrow));
            }
        }
    }
}

static void unsigned_add(void)
{
    static const struct {
        int64_t src, expected;
        uint16_t word, mode, carry, ov;
    } cases[] = {
        { 3, 0xf009, 0xf006, 0, 0, 0 },
        { -1, 0, 1, 0, 1, 0 },
        { INT32_MAX, INT32_MAX, 1, C54_OVM, 0, 1 },
        { INT32_MAX, 0x80000000LL, 1, 0, 0, 1 },
        { 0x96000000LL, INT32_MAX, 0x8000, C54_OVM, 0, 1 },
        { -0x96000000LL, INT32_MIN, 0x8000, C54_OVM, 0, 1 },
        { INT32_MIN, -0x7fff0001LL, 0xffff, C54_OVM, 0, 0 }
    };
    uint16_t op;
    C54Bus bus = { .fetch = { .words = &op, .count = 1 } };
    for (unsigned bits = 0; bits < 4; ++bits) {
        unsigned dst = bits & 1;
        op = 0x0285 | (dst << 8);
        for (unsigned i = 0; i < sizeof cases / sizeof *cases; ++i) {
            C54 c;
            c54_reset(&c, &bus, 0);
            c.ar[5] = 0x200;
            bus.open_data = cases[i].word;
            c.st0 = cases[i].carry ? 0 : C54_C;
            c.st1 = cases[i].mode | (bits & 2 ? C54_SXM : 0);
            c.acc[dst] = cases[i].src;
            assert(c54_step(&c) == C54_STOP_DEADLINE);
            assert(c.acc[dst] == cases[i].expected);
            assert(!!(c.st0 & C54_C) == cases[i].carry);
            assert(!!(c.st0 & (dst ? C54_OVB : C54_OVA)) == cases[i].ov);
        }
    }
}

static void round_samples(void)
{
    /* LD *AR2+0,TS,A / ADDS @42h,A / STH A,*AR3+ */
    const uint16_t code[] = { 0x14b2, 0x0242, 0x8293 };
    const int input[] = { 300, -300, 127, -127 };
    const uint16_t expected[] = { 0x7fff, 0x8000, 0x3f80, 0xc080 };
    uint16_t x[256] = { 0 }, y[256] = { 0 }, bias[256] = { [0x42] = 0x8000 };
    const C54Bus bus = { .fetch = { .words = code, .count = 3 },
                         .read = { [2] = x, [0x31] = bias }, .write[3] = y };
    for (unsigned i = 0; i < 4; ++i) {
        C54 c;
        c54_reset(&c, &bus, 0);
        c.ar[0] = 2;
        c.ar[2] = 0x200;
        c.ar[3] = 0x300;
        c.t = 23;
        c.st0 = 0x62;
        c.st1 = C54_SXM | C54_OVM;
        x[0] = (uint16_t)input[i];
        for (unsigned j = 0; j < 3; ++j)
            assert(c54_step(&c) == C54_STOP_DEADLINE);
        assert(y[0] == expected[i] && c.ar[2] == 0x202 && c.ar[3] == 0x301);
    }
}

static void memory_add(void)
{
    /* SPRU172C ADDM example 2 and the signed and unsigned limits. */
    static const struct {
        uint16_t value, addend, mode, expected, flags;
    } cases[] = {
        { 0x8007, 0xfff8, C54_SXM | C54_OVM, 0x8000, C54_C | C54_OVA },
        { 0x8007, 0xfff8, C54_SXM, 0x7fff, C54_C | C54_OVA },
        { 0x7fff, 1, C54_OVM | C54_SXM, 0x7fff, C54_OVA },
        { 0x7fff, 1, C54_OVM, 0x8000, 0 },
        { 0xffff, 1, C54_OVM, 0xffff, C54_C | C54_OVA },
        { 0xffff, 1, C54_SXM, 0, C54_C },
    };
    uint16_t code[] = { 0x6bf8, 0x300, 0 };
    uint16_t data[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 3 },
                   .read[3] = data, .write[3] = data };
    for (unsigned i = 0; i < sizeof cases / sizeof *cases; ++i) {
        C54 cpu;
        c54_reset(&cpu, &bus, 0);
        data[0] = cases[i].value;
        code[2] = cases[i].addend;
        cpu.st0 = C54_OVB | C54_C;
        cpu.st1 = cases[i].mode;
        assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
        assert(data[0] == cases[i].expected && cpu.remaining == 2);
        assert(cpu.st0 == (C54_OVB | cases[i].flags));
        assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
        assert(data[0] == cases[i].expected && cpu.retired == 1);
    }
}

static void compare_page_offset(void)
{
    /* SPRU172C SUB syntax 7. Comparing an unsigned word against 8000h
     * separates the shared low half from the high half of a program page.
     * Check the following BGEQ as well as the 40-bit result. */
    const uint16_t code[] = { 0xf310, 0x8000, 0xf84a, 6 };
    const C54Bus bus = { .fetch = { .words = code, .count = 4 } };
    const uint16_t offsets[] = { 0, 0x2000, 0x7fff, 0x8000, 0xffff };
    for (unsigned sxm = 0; sxm <= 1; ++sxm) {
        for (unsigned i = 0; i < sizeof offsets / sizeof *offsets; ++i) {
            C54 cpu;
            c54_reset(&cpu, &bus, 0);
            cpu.st1 = sxm ? C54_SXM : 0;
            cpu.acc[1] = offsets[i];
            int32_t result = offsets[i] + (sxm ? 32768 : -32768);
            assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.acc[1] == result);
            assert(c54_step(&cpu) == C54_STOP_DEADLINE);
            assert(cpu.pc == (result < 0 ? 4 : 6));
            assert(cpu.cycles == (result < 0 ? 5u : 7u));
        }
    }
}

static void division(void)
{
    const uint16_t code[] = { 0xec0f, 0x1e81 };
    C54Bus bus = { .fetch = { .words = code, .count = 2 } };
    C54 shifted;
    c54_reset(&shifted, &bus, 1);
    shifted.ar[1] = 0x100;
    shifted.acc[0] = 0x40000000;
    shifted.st1 = C54_OVM;
    assert(c54_step(&shifted) == C54_STOP_DEADLINE);
    assert(shifted.acc[0] == 0x80000001 && shifted.st0 == (C54_C | C54_OVA));
    for (unsigned divisor = 1; divisor <= 19; ++divisor) {
        bus.open_data = (uint16_t)divisor;
        for (unsigned n = 0; n <= 60; ++n) {
            C54 cpu;
            c54_reset(&cpu, &bus, 0);
            cpu.ar[1] = 0x100;
            cpu.acc[0] = n;
            assert(c54_run_until(&cpu, 17) == C54_STOP_DEADLINE);
            assert(cpu.acc[0] == (n % divisor) * 65536u + n / divisor);
            assert(cpu.pc == 2 && cpu.retired == 17);
        }
    }
}

static uint16_t receive(void *context, C54 *cpu, uint16_t addr)
{
    unsigned *reads = context;
    assert(addr == 0x500 && cpu->cycles == *reads * 6u);
    ++*reads;
    return cpu->cycles < 12;
}

static void delayed_receive_poll(void)
{
    /* SUB, BCD on zero, LD #1 in the two delay words, then leave the poll. */
    const uint16_t code[] = { 0x0882, 0xfa45, 0, 0xf020, 1, 0xe92a };
    unsigned reads;
    C54Bus bus = { .fetch = { .words = code, .count = 6 },
                   .read_data = receive, .context = &reads };
    for (unsigned chunk = 1; chunk <= 19; ++chunk) {
        C54 cpu;
        c54_reset(&cpu, &bus, 0);
        cpu.ar[2] = 0x500;
        cpu.acc[0] = 1;
        reads = 0;
        for (unsigned until = chunk; until < 19; until += chunk)
            assert(c54_run_until(&cpu, until) == C54_STOP_DEADLINE);
        assert(c54_run_until(&cpu, 19) == C54_STOP_DEADLINE);
        assert(cpu.acc[1] == 42 && cpu.pc == 6 && reads == 3);
        assert(cpu.cycles == 19 && cpu.retired == 10 && !cpu.delay);
    }
}

int main(void)
{
    status_and_carry();
    high_and_cross();
    high_borrow();
    unsigned_add();
    round_samples();
    memory_add();
    compare_page_offset();
    division();
    delayed_receive_poll();
    return 0;
}
