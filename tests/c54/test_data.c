#include <assert.h>
#include <stdint.h>

#include "c54.h"

static void test_direct_dp_load_signed_and_unsigned(void)
{
    static const uint16_t code[] = { 0x1005, 0x1305 }; /* LD/LDU 5,A/B */
    uint16_t page[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .first = 0, .count = 2 } };
    C54 cpu;

    page[5] = 0x8001;
    bus.read[0x09] = page; /* DP=0x12 => (0x12 << 7) + 5 = 0x0905. */
    c54_reset(&cpu, &bus, 0);
    cpu.st0 = 0x12;
    cpu.st1 = C54_SXM;

    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == -32767);
    assert(cpu.acc[1] == 0x8001);
    assert(cpu.pc == 2);
    assert(cpu.cycles == 2);
    assert(cpu.retired == 2);
}

static void test_direct_cpl_uses_sp(void)
{
    static const uint16_t code[] = { 0x1005 }; /* LD 5,A */
    uint16_t page[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .first = 0, .count = 1 } };
    C54 cpu;

    page[0x25] = 0x3141;
    bus.read[0xa1] = page;
    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0xa120;
    cpu.st0 = 0x12; /* A different DP makes the CPL selection observable. */
    cpu.st1 = C54_CPL;

    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x3141);
    assert(cpu.cycles == 1);
    assert(cpu.retired == 1);
}

static void test_long_load_store_word_order_and_cost(void)
{
    static const uint16_t code[] = {
        0x5693, /* DLD *AR3+, A */
        0x4e94, /* DST A, *AR4+ */
    };
    uint16_t page[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .first = 0, .count = 2 } };
    C54 cpu;

    /* High at the requested word. The other half flips only bit zero. */
    page[0x50] = 0x1234;
    page[0x51] = 0x5678;
    bus.read[0x01] = page;
    bus.write[0x01] = page;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[3] = 0x0150;
    cpu.ar[4] = 0x0161;

    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x12345678);
    assert(cpu.ar[3] == 0x0152);
    assert(cpu.cycles == 1);
    assert(cpu.retired == 1);

    /* DST takes the normal one-cycle word cost plus one extra cycle. */
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(page[0x61] == 0x1234);
    assert(page[0x60] == 0x5678);
    assert(cpu.ar[4] == 0x0163);
    assert(cpu.cycles == 2);
    assert(cpu.retired == 1);

    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.cycles == 3);
    assert(cpu.retired == 2);
}

static void test_incomplete_store_does_not_premodify_ar(void)
{
    static const uint16_t truncated[] = {
        0x76ea, /* ST #lk, *+AR2(lk): premodify, address word, literal absent */
        0xfffe,
    };
    C54Bus bus = { .fetch = { .words = truncated, .first = 0, .count = 2 } };
    C54 cpu;

    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x2200;
    assert(c54_run_until(&cpu, 1) == C54_STOP_UNMAPPED);
    assert(cpu.pc == 0);
    assert(cpu.ar[2] == 0x2200);
    assert(cpu.cycles == 0);
    assert(cpu.retired == 0);
}

typedef struct {
    unsigned calls;
    uint16_t address;
    uint16_t value;
} WriteLog;

static void record_write(void *context, C54 *cpu, uint16_t address,
                         uint16_t value)
{
    WriteLog *log = context;
    (void)cpu;
    ++log->calls;
    log->address = address;
    log->value = value;
}

static void test_split_store_writes_once_at_issue(void)
{
    static const uint16_t code[] = { 0x7683, 0xa55a }; /* ST #a55a, *AR3 */
    WriteLog log = { 0 };
    C54Bus bus = {
        .fetch = { .words = code, .first = 0, .count = 2 },
        .context = &log,
        .write_data = record_write,
    };
    C54 cpu;

    c54_reset(&cpu, &bus, 0);
    cpu.ar[3] = 0x0240;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(log.calls == 1);
    assert(log.address == 0x0240);
    assert(log.value == 0xa55a);
    assert(cpu.pc == 2);
    assert(cpu.cycles == 1);
    assert(cpu.retired == 0);

    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(log.calls == 1);
    assert(cpu.cycles == 2);
    assert(cpu.retired == 1);
}

static void test_circular_addressing(void)
{
    static const uint16_t code[] = { 0x10d3 }; /* LD *AR3+%, A */
    uint16_t page[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .first = 0, .count = 1 } };
    C54 cpu;

    bus.read[0x01] = page;
    page[0x24] = 0x1111;

    c54_reset(&cpu, &bus, 0);
    cpu.ar[3] = 0x0124;
    cpu.bk = 0; /* Circular modification is disabled when BK is zero. */
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x1111);
    assert(cpu.ar[3] == 0x0125);

    c54_reset(&cpu, &bus, 0);
    cpu.ar[3] = 0x0124;
    cpu.bk = 5; /* Buffer base 0x0120, length 5: index 4 wraps to zero. */
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x1111);
    assert(cpu.ar[3] == 0x0120);
}

static void indexed_circular(void)
{
    const uint16_t code[] = { 0x6ddc, 0x6ddc, 0x6ddc, 0x6ddc, 0x6ddc };
    const C54Bus bus = { .fetch = { code, 5, 0 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[0] = 1;
    cpu.ar[4] = 0x1520;
    cpu.bk = 32;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.ar[4] == 0x1521);
    cpu.ar[4] = 0x153f;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.ar[4] == 0x1520);
    cpu.ar[0] = 0xffff;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.ar[4] == 0x153f);
    cpu.bk = 22;
    cpu.ar[4] = 0x2460;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.ar[4] == 0x2475);
    cpu.ar[0] = 1;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.ar[4] == 0x2460);
}

static void test_reverse_carry_addressing(void)
{
    static const uint16_t code[] = {
        0x10ba, /* LD *AR2+0B, A */
        0x10ba,
    };
    uint16_t page[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .first = 0, .count = 2 } };
    C54 cpu;

    bus.read[0x00] = page;
    page[0x60] = 0x6000;
    page[0x68] = 0x6800;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[0] = 8;
    cpu.ar[2] = 0x0060;

    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.ar[2] == 0x0068 && cpu.acc[0] == 0x6000);
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.ar[2] == 0x0064 && cpu.acc[0] == 0x6800);
    assert(cpu.cycles == 2);
    assert(cpu.retired == 2);
}

static void test_store_saturation(void)
{
    const uint16_t code[] = { 0x8201, 0x8102, 0x8203 };
    uint16_t page[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 3 } };
    C54 cpu;
    bus.write[1] = page;
    c54_reset(&cpu, &bus, 0);
    cpu.pmst = C54_SST;
    cpu.st0 = 2;
    cpu.st1 = C54_SXM;
    cpu.acc[0] = INT64_C(0x100000001);
    cpu.acc[1] = -INT64_C(0x80001234);
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(page[1] == 0x7fff && page[2] == 0);
    cpu.st1 = 0;
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(page[3] == 0xffff && cpu.acc[0] == INT64_C(0x100000001));
    assert(cpu.st0 == 2 && !cpu.st1);
}

static void store_literal(void)
{
    const uint16_t code[] = { 0x7600, 0x1234, 0x76f8, 0x0190, 0x55aa };
    uint16_t data[256] = { 0 };
    const C54Bus bus = { .fetch = { code, 5, 0 }, .write[1] = data };
    C54 c;
    c54_reset(&c, &bus, 0);
    c.st0 = 2;
    assert(c54_step(&c) == C54_STOP_DEADLINE);
    assert(c.pc == 2 && data[0] == 0x1234);
    assert(c54_step(&c) == C54_STOP_DEADLINE);
    assert(c.pc == 5 && data[0x90] == 0x55aa);
}

int main(void)
{
    store_literal();
    test_store_saturation();
    test_direct_dp_load_signed_and_unsigned();
    test_direct_cpl_uses_sp();
    test_long_load_store_word_order_and_cost();
    test_incomplete_store_does_not_premodify_ar();
    test_split_store_writes_once_at_issue();
    test_circular_addressing();
    indexed_circular();
    test_reverse_carry_addressing();
    return 0;
}
