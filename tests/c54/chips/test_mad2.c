#include <assert.h>
#include <stddef.h>
#include "dsp/c54x/chips/baseband/mad2_dsp.h"

static uint16_t program[2 * 65536];
static Mad2Dsp chip;

static void cold_daram(void)
{
    Mad2DspImage image = { .program = program, .program_words = 65536,
                           .die = MAD2_DSP_ROM4, .overlay_end = 0x2800 };
    for (unsigned i = 0; i <= 0x2800; i++)
        program[0x7000 + i] = 1 + i;
    assert(mad2_dsp_init(&chip, &image));
    for (unsigned i = 0x80; i <= 0x2800; i++)
        assert(!chip.data[i]);
    image.die = MAD2_DSP_ROM6;
    image.overlay_end = 0x2000;
    assert(mad2_dsp_init(&chip, &image));
    assert(!chip.data[0x7f] && !chip.data[0x2800]);
    for (unsigned i = 0x80; i < 0x2800; i++)
        assert(chip.data[i] == 1 + i);
    assert(chip.bus.read_program(&chip, &chip.cpu, 0x17080) == 0x81);
    chip.data[0xfa] = 0x3456;
    mad2_dsp_reset(&chip);
    assert(chip.data[0xfa] == 0x3456);
    mad2_dsp_power_cycle(&chip);
    assert(chip.data[0xfa] == 0xfb);
    assert(chip.bus.read_program(&chip, &chip.cpu, 0x170fa) == 0xfb);
    image.program_words = 65537;
    assert(!mad2_dsp_init(&chip, &image));
    image.program_words = 65536;
    image.die = (Mad2DspDie)-1;
    assert(!mad2_dsp_init(&chip, &image));
}

static void bio_pin(void)
{
    for (unsigned die = MAD2_DSP_ROM4; die <= MAD2_DSP_ROM6; ++die) {
        Mad2DspImage rom = { .program = program, .program_words = 65536,
                             .die = (Mad2DspDie)die, .overlay_end = 0x2000 };
        assert(mad2_dsp_init(&chip, &rom));
        chip.data[0x400] = 0xfe03; /* RCD BIO */
        chip.data[0x401] = 0xfe02; /* RCD NBIO */
        chip.data[0x402] = chip.data[0x403] = 0xf495;
        chip.data[0x500] = 0x620;
        chip.cpu.pc = 0x400;
        chip.cpu.sp = 0x500;
        assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
        assert(!chip.cpu.delay && chip.cpu.sp == 0x500);
        assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
        assert(chip.cpu.delay == 2 && chip.cpu.sp == 0x501);
        assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
        assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE && chip.cpu.pc == 0x620);
    }
}

static void overlay_and_host(void)
{
    Mad2DspImage rom = { .program = program, .program_words = 131072,
                         .die = MAD2_DSP_ROM6, .overlay_end = 0x2000 };
    assert(mad2_dsp_init(&chip, &rom));
    uint16_t *host = mad2_dsp_host_window(&chip);
    host[0] = 0xe811;
    host[1] = 0x80f8; /* STL A, *(0803h) */
    host[2] = 0x0803;
    chip.cpu.pc = 0x800;
    assert(c54_run_until(&chip.cpu, 3) == C54_STOP_DEADLINE);
    assert(host[3] == 17);
    mad2_dsp_reset(&chip);
    assert(chip.cpu.pc == 0xff80 && host[3] == 17);

    /* The store replaces the next instruction in the live fetch view. */
    chip.cpu.pc = 0x801;
    chip.cpu.acc[0] = 0xe925;
    host[3] = 0xf495;
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
    assert(host[3] == 0xe925 && chip.cpu.acc[1] == 0x25);
    mad2_dsp_reset(&chip);

    /* An extension crosses the precise DARAM edge into page-one ROM. */
    chip.data[0x1fff] = 0xf120;
    program[0x2000] = 2;
    program[0x12000] = 5;
    chip.cpu.xpc = 1;
    chip.cpu.pc = 0x1fff;
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
    assert(chip.cpu.acc[1] == 5);
    program[0x12001] = 0x771e;
    program[0x12002] = 0;
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
    assert(chip.cpu.xpc == 1);

    rom.die = MAD2_DSP_ROM4;
    rom.overlay_end = 0x2800;
    assert(mad2_dsp_init(&chip, &rom));
    chip.data[0x2000] = 0xe812;
    chip.cpu.pc = 0x2000;
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE && chip.cpu.acc[0] == 18);
    program[0x19000] = 0xe813;
    program[0xff80] = 0xe814;
    chip.cpu.xpc = 1;
    chip.cpu.pc = 0x9000;
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE && chip.cpu.acc[0] == 19);
    chip.cpu.pc = 0xff80;
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE && chip.cpu.acc[0] == 20);
}

static void table_address(void)
{
    /* SPRU172C 4-136. Sign extension of a high table address must
     * not select a phantom bank on a part with a 16-bit program bus. */
    Mad2DspImage rom = { .program = program, .program_words = 65536,
                         .die = MAD2_DSP_ROM4, .overlay_end = 0x2800 };
    assert(mad2_dsp_init(&chip, &rom));
    program[0xff80] = 0x7e82; /* READA *AR2 */
    program[0x9876] = 0xabcd;
    chip.cpu.acc[0] = 0x9876 - 65536;
    chip.cpu.ar[2] = 0x145;
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
    assert(chip.data[0x145] == 0xabcd);
}

static void program_upload(void)
{
    Mad2DspImage rom = { .program = program, .program_words = 65536,
                         .die = MAD2_DSP_ROM4, .overlay_end = 0x2800 };
    program[0x2800] = 0xf495;
    program[0x3000] = 0xe907;
    assert(mad2_dsp_init(&chip, &rom));
    C54 *c = &chip.cpu;
    C54Bus *b = &chip.bus;
    assert(b->read_program(&chip, c, 0x2800) == 0xf495);

    /* Repeat a program upload from DARAM through the overlay boundary. */
    chip.data[0x400] = 0xec02;
    chip.data[0x401] = 0x7d92; /* MVDP *AR2+, 27ffh */
    chip.data[0x402] = 0x27ff;
    chip.data[0x500] = 0xf020;
    chip.data[0x501] = 0x0032;
    chip.data[0x502] = 0xe917;
    c->ar[2] = 0x500;
    c->pc = 0x400;
    while (c->pc != 0x403 || c->repeat) {
        assert(c->retired < 4);
        assert(c54_step(c) == C54_STOP_DEADLINE);
    }
    assert(chip.data[0x27ff] == 0xf020 && !chip.data[0x2800]);
    assert(program[0x2800] == 0xf495 && b->read_program(&chip, c, 0x12800) == 0x32);
    mad2_dsp_reset(&chip);
    c->pc = 0x27ff;
    assert(c54_step(c) == C54_STOP_DEADLINE && c->acc[0] == 0x32);
    assert(c54_step(c) == C54_STOP_DEADLINE && c->acc[1] == 0x17);

    b->write_program(&chip, c, 0x2fff, 0xe826);
    b->write_program(&chip, c, 0x3000, 0xe988);
    c->pc = 0x2fff;
    assert(c54_step(c) == C54_STOP_DEADLINE && c->acc[0] == 0x26);
    assert(c54_step(c) == C54_STOP_DEADLINE && c->acc[1] == 7);
    mad2_dsp_power_cycle(&chip);
    assert(!chip.data[0x27ff]);
    assert(b->read_program(&chip, c, 0x2800) == 0xf495);

    rom.die = MAD2_DSP_ROM6;
    rom.overlay_end = 0x2000;
    assert(mad2_dsp_init(&chip, &rom));
    b->write_program(&chip, c, 0x2800, 0x1234);
    assert(b->read_program(&chip, c, 0x2800) == 0xf495);
}

static void data_overlay(void)
{
    const uint16_t table[] = { 0x1234, 0x5678 };
    Mad2DspImage rom = { .program = program, .program_words = 65536,
                         .die = MAD2_DSP_ROM6, .overlay_end = 0x2000,
                         .drom = table, .drom_first = 0xb0ff, .drom_words = 2 };
    assert(mad2_dsp_init(&chip, &rom));
    program[0xff80] = 0x7692; /* ST #7, *AR2+ */
    program[0xff81] = 7;
    program[0xff82] = 0x1283;
    program[0xff83] = 0x771d; /* turn off DROM */
    program[0xff84] = C54_OVLY | C54_IPTR;
    program[0xff85] = 0x1383;
    chip.cpu.ar[2] = chip.cpu.ar[3] = 0xb0ff;
    assert(c54_run_until(&chip.cpu, 6) == C54_STOP_DEADLINE);
    assert(chip.cpu.acc[0] == 0x1234 && chip.cpu.acc[1] == 7);
    assert(table[0] == 0x1234 && chip.data[0xb0ff] == 7);

    rom.drom_first = 0xffff;
    assert(!mad2_dsp_init(&chip, &rom));
    assert(chip.cpu.cycles == 6);
}

static void mode_change(void)
{
    Mad2DspImage rom = { .program = program, .program_words = 65536,
                         .die = MAD2_DSP_ROM6, .overlay_end = 0x2000 };
    assert(mad2_dsp_init(&chip, &rom));
    chip.cpu.pc = 0x10ae;
    chip.data[0x10ae] = 0x771d; /* STM #0,PMST */
    chip.data[0x10af] = 0;
    chip.data[0x10b0] = 0xe811;
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
    assert(!chip.bus.fetch.count);
    /* The low off-chip window has a measured 64-word period. */
    assert(chip.bus.read_program(&chip, &chip.cpu, 0x10b0) == 0xbb);
    assert(chip.bus.read_program(&chip, &chip.cpu, 0x10f0) == 0xbb);
    assert(chip.bus.read_program(&chip, &chip.cpu, 0x2000) == 0xffff);
    chip.bus.write_program(&chip, &chip.cpu, 0x10b0, 0xdead);
    assert(chip.data[0x10b0] == 0xe811);
}

/* ROM6 bench R1 in measured a 64-word period
 * with OVLY clear. The bus reads all ones from 2000h up to the high ROM. */
static void off_chip_reads(void)
{
    static const uint16_t phase[64] = {
        1,1,1,1,1,1,1,1, 1,1,1,1,1,1,1,1,
        1,1,1,1,1,1,1,1, 1,1,1,1,0,0,0,0,
        0,0,0,0,0,0,0,0, 0,0,0,0,0,0,1,1,
        0xbb,0xbb,0xbb,0xbb
    };
    Mad2DspImage rom = { .program = program, .program_words = 131072,
                         .die = MAD2_DSP_ROM6, .overlay_end = 0x2000 };
    assert(mad2_dsp_init(&chip, &rom));
    chip.cpu.pmst &= ~C54_OVLY;
    for (unsigned bank = 0; bank < rom.program_words; bank += 65536) {
        program[bank + 0x7f] = bank ? 4 : 3;
        program[bank + 0xe000] = bank ? 8 : 7;
        for (unsigned pc = 0x7f; pc <= 0xe000; ++pc) {
            uint16_t expected = pc == 0x7f || pc == 0xe000 ? program[bank + pc]
                              : pc < 0x2000 ? phase[pc % 64] : 0xffff;
            assert(chip.bus.read_program(&chip, &chip.cpu, bank + pc) == expected);
        }
    }
}

static void protected_program_stores(void)
{
    Mad2DspImage rom = { .program = program, .program_words = 131072,
                         .die = MAD2_DSP_ROM6, .overlay_end = 0x2000 };
    /* Issue both program-store forms from high ROM on page one.
     * Only the DARAM alias may change, and only with OVLY set. */
    const uint16_t targets[] = { 0x7f, 0x80, 0x800, 0x1fff, 0x2000, 0xfffe };
    for (unsigned i = 0; i < sizeof targets / sizeof *targets; ++i) {
        unsigned dst = targets[i];
        for (unsigned overlay = 0; overlay < 2; ++overlay) {
            program[dst] = 0x2345;
            program[0x10000 + dst] = 0x3456;
            program[0x1ff80] = 0x7d92; /* MVDP *AR2+, pmad */
            program[0x1ff81] = dst;
            program[0x1ff82] = 0x7f82; /* WRITA *AR2 */
            assert(mad2_dsp_init(&chip, &rom));
            chip.cpu.xpc = 1;
            if (!overlay)
                chip.cpu.pmst &= ~C54_OVLY;
            chip.cpu.ar[2] = 0x300;
            chip.cpu.acc[0] = 0x10000 + dst;
            chip.data[dst] = 0x1234;
            chip.data[0x300] = 0x4567;
            chip.data[0x301] = 0x5678;
            int mapped = overlay && dst >= 0x80 && dst < 0x2000;
            assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
            assert(chip.data[dst] == (mapped ? 0x4567 : 0x1234));
            assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE);
            assert(chip.data[dst] == (mapped ? 0x5678 : 0x1234));
            assert(program[dst] == 0x2345 && program[0x10000 + dst] == 0x3456);
        }
    }
}

static unsigned stores;

static void write_lane(void *context, uint16_t address, uint16_t old, uint16_t value)
{
    assert(context == &chip && address == 0x284);
    assert(chip.data[address] == value && old + 1 == value);
    ++stores;
}

static void radio_lane(void)
{
    Mad2DspImage rom = { .program = program, .program_words = 65536,
                         .die = MAD2_DSP_ROM4, .overlay_end = 0x2800 };
    static const uint64_t mask[1024] = { [0x284 >> 6] = 16 };
    assert(mad2_dsp_init(&chip, &rom));
    assert(chip.bus.write[2]);
    chip.stores = (Mad2DspStores){ write_lane, &chip, mask };
    mad2_dsp_reset(&chip);
    assert(!chip.bus.write[2] && chip.bus.read[2] && chip.bus.write[3]);
    chip.bus.write_data(&chip, &chip.cpu, 0x285, 9);
    chip.bus.write_data(&chip, &chip.cpu, 0x284, 1);
    chip.bus.write_program(&chip, &chip.cpu, 0x284, 2);
    assert(stores == 2 && chip.data[0x285] == 9);
    chip.stores.write = NULL;
    mad2_dsp_rebind(&chip);
    assert(chip.bus.write[2]);
}

int main(void)
{
    radio_lane();
    cold_daram();
    bio_pin();
    overlay_and_host();
    table_address();
    program_upload();
    data_overlay();
    mode_change();
    off_chip_reads();
    protected_program_stores();
    return 0;
}
