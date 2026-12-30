#include <assert.h>
#include "c54.h"

static void mac_loop(void)
{
    uint16_t code[] = { 0xf071, 2, 0xb089, 0x8094 };
    uint16_t data[] = { 1, 2, 0xfffd, 4, 5, 6, 0 };
    const C54Bus bus = { .fetch = { .words = code, .count = 4 },
                         .read = { [1] = data }, .write = { [1] = data } };
    C54 whole, split;
    c54_reset(&whole, &bus, 0);
    whole.ar[2] = 0x100;
    whole.ar[3] = 0x103;
    whole.ar[4] = 0x106;
    whole.acc[0] = 42;
    split = whole;
    assert(c54_run_until(&whole, 6) == C54_STOP_DEADLINE);
    assert(whole.acc[0] == -4 && data[6] == 0xfffc);
    data[6] = 0;
    for (unsigned i = 1; i <= 6; ++i) {
        assert(c54_run_until(&split, i) == C54_STOP_DEADLINE);
        assert(split.cycles == i && split.retired == i - 1);
        if (i == 1)
            assert(split.remaining == 1 && split.acc[0] == 0);
        if (i == 3) {
            assert(split.pc == 2 && split.acc[0] == 4);
            /* The repeat unit retains the fetched instruction. */
            code[2] = 0xf495;
        }
    }
    assert(split.acc[0] == whole.acc[0] && split.t == whole.t);
    assert(split.ar[2] == 0x103 && split.ar[3] == 0x106 && split.ar[4] == 0x107);
    assert(data[6] == 0xfffc);
    assert(split.pc == 4 && !split.repeat && !split.repeat_cached);
}

static void immediate_loop(void)
{
    uint16_t code[] = { 0xec02, 0xf067, 3 };
    const C54Bus bus = { .fetch = { .words = code, .count = 3 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.t = 2;
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 6 && cpu.repeat == 2 && cpu.remaining == 1);
    code[2] = 4;
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 18 && cpu.retired == 4 && cpu.pc == 3);
    code[0] = 0xf070;
    code[1] = 0xffff;
    code[2] = 0xf495;
    c54_reset(&cpu, &bus, 0);
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.repeat == 65536 && cpu.pc == 2);
    assert(c54_run_until(&cpu, 65538) == C54_STOP_DEADLINE);
    assert(cpu.retired == 65537 && !cpu.repeat && cpu.pc == 3);
}

static void block_end(void)
{
    /* RPTBD runs two NOPs once and the two-word MAC three times. */
    uint16_t code[] = { 0xf272, 5, 0xf495, 0xf495, 0xf067, 3 };
    const C54Bus bus = { .fetch = { .words = code, .count = 6 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.brc = 2;
    cpu.t = 2;
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.rsa == 4 && cpu.rea == 5 && cpu.pc == 4);
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.brc == 1 && (cpu.st1 & C54_BRAF) && cpu.pc == 4);
    assert(c54_run_until(&cpu, 10) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 18 && cpu.pc == 6 && cpu.retired == 6);
    assert(cpu.brc == 0xffff && !(cpu.st1 & C54_BRAF));

    code[0] = 0xf072;
    c54_reset(&cpu, &bus, 0);
    cpu.brc = 1;
    cpu.t = 2;
    assert(c54_run_until(&cpu, 12) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 12 && cpu.pc == 6 && cpu.retired == 7);
    assert(cpu.rsa == 2 && !(cpu.st1 & C54_BRAF));
}

static void single_issue_only(void)
{
    uint16_t code[] = { 0xec07, 0x00ea, 1, 0xf495, 0xf495 };
    uint16_t page[256] = { [1] = 3 };
    C54Bus bus = { .fetch = { code, 2, 0 } };
    bus.read[2] = bus.write[2] = page;
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x200;
    assert(c54_run_until(&cpu, 3) == C54_STOP_UNMAPPED);
    assert(cpu.pc == 1 && cpu.repeat == 8 && cpu.ar[2] == 0x200);
    /* A missing extension cannot publish a sample. The retry must
     * see the issue inputs, including an updated BIO pin. */
    assert(cpu.history[0].tag == 1 && !cpu.history[1].tag);
    cpu.bio = 1;
    bus.fetch.count = 5;
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.pc == 3 && !cpu.repeat && cpu.ar[2] == 0x201 && cpu.acc[0] == 3);
    assert(cpu.history[1].tag == 2 && cpu.history[1].bio == 1);
    assert(cpu.history[1].acc[0] == 0);

    for (unsigned taken = 0; taken < 2; ++taken) {
        code[1] = 0xf84d; /* BC 4, BEQ */
        code[2] = 4;
        c54_reset(&cpu, &bus, 0);
        cpu.acc[1] = !taken;
        assert(c54_run_until(&cpu, taken ? 6 : 4) == C54_STOP_DEADLINE);
        assert(cpu.retired == 2 && cpu.pc == 3 + taken && !cpu.repeat);
    }
    code[1] = 0xf980; /* FCALL */
    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0x204;
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x202 && page[3] == 3 && !page[2]);
    assert(cpu.pc == 4 && !cpu.repeat && cpu.retired == 2);

    code[1] = 0xec01; /* A new RPT replaces the old count. */
    code[2] = 0x0082;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x201;
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.retired == 4 && cpu.acc[0] == 6 && !cpu.repeat && cpu.pc == 3);
}

static void batch_equivalence(void)
{
    /* RPTB includes the RPT/NOP pair. A pending interrupt must observe
     * the correct resume PC when the last inner iteration completes. */
    const uint16_t code[] = { 0xf072, 3, 0xec40, 0xf495, 0xf495, 0xf495 };
    const C54Bus bus = { .fetch = { code, 6, 0 } };
    for (unsigned split = 5; split <= 70; ++split) {
        C54 batch, single;
        c54_reset(&batch, &bus, 0);
        batch.brc = 1;
        batch.imr = 1;
        batch.sp = 0x200;
        batch.acc[1] = -77;
        batch.st0 = C54_C;
        single = batch;
        assert(c54_run_until(&batch, split) == C54_STOP_DEADLINE);
        while (single.cycles < split)
            assert(c54_step(&single) == C54_STOP_DEADLINE);
        assert(single.pc == batch.pc && single.brc == batch.brc);
        assert(single.repeat == batch.repeat && single.repeat_cached == batch.repeat_cached);
        assert(single.retired == batch.retired && single.cycles == batch.cycles);
        for (unsigned n = 0; n < 2; ++n) {
            assert(single.history[n].tag == batch.history[n].tag);
            assert(single.history[n].st0 == batch.history[n].st0);
            assert(single.history[n].acc[1] == batch.history[n].acc[1]);
        }
        c54_interrupt(&batch, 1);
        assert(c54_run_until(&batch, 73) == C54_STOP_DEADLINE);
        assert(batch.retired == 67 && batch.pc == 64 && batch.rtn == 2);
        assert(batch.brc == 0 && !batch.repeat && !batch.entering && !batch.remaining);
    }
}

static void block_ending_in_call(void)
{
    /* REA names the operand of CALL. Returning to the word after
     * it repeats the call, without repeating a stack push alone. */
    const uint16_t code[] = { 0xf072, 3, 0xf074, 5, 0xf4e1, 0x6d94, 0xfc00 };
    for (unsigned grant = 1; grant <= 128; grant *= 2) {
        uint16_t stack[256] = { 0 };
        C54Bus bus = { .fetch = { .words = code, .count = 7 },
                       .read = { [3] = stack }, .write = { [3] = stack } };
        C54 cpu;
        c54_reset(&cpu, &bus, 0);
        cpu.brc = 5;
        cpu.sp = 0x400;
        for (unsigned until = grant; until <= 128; until += grant)
            assert(c54_run_until(&cpu, until) == C54_STOP_DEADLINE);
        assert(cpu.idle == 1 && cpu.pc == 5 && cpu.retired == 20);
        assert(cpu.ar[4] == 6 && cpu.sp == 0x400 && stack[255] == 4);
        assert(!(cpu.st1 & C54_BRAF));
    }
}

int main(void)
{
    batch_equivalence();
    single_issue_only();
    mac_loop();
    block_ending_in_call();
    immediate_loop();
    block_end();
    return 0;
}
