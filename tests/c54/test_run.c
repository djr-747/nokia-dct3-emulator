#include <assert.h>
#include <stdint.h>

#include "c54.h"

static void test_deadlines(void)
{
    uint16_t words[] = { 0xf495, 0xf495 };
    const C54Bus bus = {
        .fetch = { .words = words, .first = 0x1000, .count = 2 },
    };
    C54 cpu;

    c54_reset(&cpu, &bus, 0x1000);
    assert(c54_run_until(&cpu, 0) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0x1000);
    assert(cpu.cycles == 0);
    assert(cpu.retired == 0);

    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0x1001);
    assert(cpu.cycles == 1);
    assert(cpu.retired == 1);

    /* A deadline at or behind the current clock does no further work. */
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(c54_run_until(&cpu, 0) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0x1001);
    assert(cpu.cycles == 1);
    assert(cpu.retired == 1);
}

static void test_split_matches_whole_run(void)
{
    uint16_t words[] = { 0xe8ff, 0xe9ff, 0xf495 };
    const C54Bus bus = {
        .fetch = { .words = words, .first = 0x2000, .count = 3 },
    };
    C54 whole;
    C54 split;

    c54_reset(&whole, &bus, 0x2000);
    c54_reset(&split, &bus, 0x2000);
    whole.st0 = split.st0 = 0xa55a;
    whole.st1 = split.st1 = 0x5aa5;

    assert(c54_run_until(&whole, 3) == C54_STOP_DEADLINE);
    assert(c54_run_until(&split, 1) == C54_STOP_DEADLINE);
    assert(c54_run_until(&split, 2) == C54_STOP_DEADLINE);
    assert(c54_run_until(&split, 3) == C54_STOP_DEADLINE);

    assert(split.pc == whole.pc);
    assert(split.acc[0] == whole.acc[0]);
    assert(split.acc[1] == whole.acc[1]);
    assert(split.st0 == whole.st0);
    assert(split.st1 == whole.st1);
    assert(split.cycles == whole.cycles);
    assert(split.retired == whole.retired);
}

static void test_unsigned_immediate_and_flag_preservation(void)
{
    uint16_t words[] = { 0xe8ff, 0xe9ff };
    const C54Bus bus = {
        .fetch = { .words = words, .first = 0x3000, .count = 2 },
    };
    C54 cpu;

    c54_reset(&cpu, &bus, 0x3000);
    cpu.st0 = 0xa55a;
    cpu.st1 = 0x5aa5;
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);

    assert(cpu.acc[0] == 0xff);
    assert(cpu.acc[1] == 0xff);
    assert(cpu.st0 == 0xa55a);
    assert(cpu.st1 == 0x5aa5);
}

static void test_unmapped_fetch(void)
{
    uint16_t words[] = { 0xf495 };
    const C54Bus bus = {
        .fetch = { .words = words, .first = 0x4000, .count = 1 },
    };
    C54 cpu;

    c54_reset(&cpu, &bus, 0x3fff);
    assert(c54_run_until(&cpu, 1) == C54_STOP_UNMAPPED);
    assert(cpu.pc == 0x3fff && !cpu.cycles && !cpu.retired);
    c54_reset(&cpu, &bus, 0x4001);
    assert(c54_run_until(&cpu, 1) == C54_STOP_UNMAPPED);
    assert(cpu.pc == 0x4001);
    assert(cpu.cycles == 0);
    assert(cpu.retired == 0);
}

static void test_unsupported_instruction(void)
{
    uint16_t words[] = { 0xf7e1 };
    const C54Bus bus = {
        .fetch = { .words = words, .first = 0x5000, .count = 1 },
    };
    C54 cpu;

    c54_reset(&cpu, &bus, 0x5000);
    assert(c54_run_until(&cpu, 1) == C54_STOP_UNSUPPORTED);
    assert(cpu.pc == 0x5000);
    assert(cpu.cycles == 0);
    assert(cpu.retired == 0);
}

static void reserved_words(void)
{
    /* A reserved word cannot consume a literal, store into RAM or
     * postmodify an address register. ED00..ED1F are valid LD ASM. */
    uint16_t data[256] = { 0 }, code[] = { 0, 0xbf95 };
    const C54Bus bus = { .fetch = { code, 2, 0 }, .write[0] = data, .write[9] = data };
    for (unsigned i = 0; i < 512; ++i) {
        code[0] = i < 256 ? 0x9700 + i : 0xed00 + (i & 255);
        C54 c;
        c54_reset(&c, &bus, 0);
        c.st0 = 1;
        c.st1 = C54_SXM | 5;
        c.ar[7] = 0x900;
        c.acc[0] = 0x1234;
        c.acc[1] = 0x5678;
        c.trn = 0x4444;
        data[0] = data[0x80 | (i & 127)] = 0xa5a5;
        if (i >= 256 && i < 288) {
            assert(c54_step(&c) == C54_STOP_DEADLINE);
            assert(c.pc == 1 && c.st1 == (C54_SXM | (i & 31)));
        } else {
            assert(c54_step(&c) == C54_STOP_UNSUPPORTED);
            assert(!c.pc && !c.retired && !c.cycles && c.st1 == (C54_SXM | 5));
        }
        assert(c.ar[7] == 0x900 && c.st0 == 1 && c.trn == 0x4444);
        assert(c.acc[0] == 0x1234 && c.acc[1] == 0x5678);
        assert(data[0] == 0xa5a5 && data[0x80 | (i & 127)] == 0xa5a5);
    }
}

static void test_cpu_state_isolation(void)
{
    uint16_t words_a[] = { 0xe8ff };
    uint16_t words_b[] = { 0xe983 };
    const C54Bus bus_a = {
        .fetch = { .words = words_a, .first = 0x6000, .count = 1 },
    };
    const C54Bus bus_b = {
        .fetch = { .words = words_b, .first = 0x6000, .count = 1 },
    };
    C54 cpu_a;
    C54 cpu_b;

    c54_reset(&cpu_a, &bus_a, 0x6000);
    c54_reset(&cpu_b, &bus_b, 0x6000);
    assert(c54_run_until(&cpu_a, 1) == C54_STOP_DEADLINE);
    assert(cpu_a.acc[0] == 0xff);
    assert(cpu_b.acc[0] == 0);
    assert(cpu_b.pc == 0x6000);
    assert(cpu_b.cycles == 0);
    assert(cpu_b.retired == 0);

    assert(c54_run_until(&cpu_b, 1) == C54_STOP_DEADLINE);
    assert(cpu_b.acc[1] == 0x83);
    assert(cpu_a.acc[0] == 0xff);
    assert(cpu_a.pc == 0x6001);
    assert(cpu_a.cycles == 1);
    assert(cpu_a.retired == 1);
}

static void test_pc_wraps_at_16_bits(void)
{
    uint16_t words[] = { 0xf495 };
    const C54Bus bus = {
        .fetch = { .words = words, .first = 0xffff, .count = 1 },
    };
    C54 cpu;

    c54_reset(&cpu, &bus, 0xffff);
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0);
    assert(cpu.cycles == 1);
    assert(cpu.retired == 1);
}

static void test_split_long_load(void)
{
    uint16_t words[] = { 0xf121, 0xff80, 0xf062, 0x8001 };
    C54Bus bus = { .fetch = { .words = words, .count = 4 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.st1 = C54_SXM;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == -256 && cpu.pc == 2);
    assert(cpu.cycles == 1 && cpu.retired == 0 && cpu.remaining == 1);
    words[1] = 1;
    assert(c54_run_until(&cpu, 0) == C54_STOP_DEADLINE);
    assert(cpu.remaining == 1 && cpu.cycles == 1);
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == -256 && cpu.retired == 1 && cpu.remaining == 0);
    cpu.st1 = 0;
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == INT64_C(0x80010000) && cpu.pc == 4);
    assert(cpu.cycles == 4 && cpu.retired == 2);

    bus.fetch.count = 3;
    c54_reset(&cpu, &bus, 2);
    assert(c54_run_until(&cpu, 2) == C54_STOP_UNMAPPED);
    assert(cpu.pc == 2 && !cpu.cycles && !cpu.retired && !cpu.remaining);
}

int main(void)
{
    test_split_long_load();
    test_deadlines();
    test_split_matches_whole_run();
    test_unsigned_immediate_and_flag_preservation();
    test_unmapped_fetch();
    test_unsupported_instruction();
    reserved_words();
    test_cpu_state_isolation();
    test_pc_wraps_at_16_bits();
    return 0;
}
