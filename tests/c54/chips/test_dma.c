#include <assert.h>
#include <stddef.h>
#include "dsp/c54x/chips/vc5416/vc5416.h"

static Vc5416 chip;

static void write_regs(unsigned first, const uint16_t *words, unsigned count)
{
    assert(vc5416_data_store(&chip, VC5416_DMSA, first));
    for (unsigned i = 0; i < count; ++i)
        assert(vc5416_data_store(&chip, VC5416_DMSDI, words[i]));
    assert(vc5416_data_read(&chip, VC5416_DMSA) == first + count);
}

static void overlay(void)
{
    vc5416_init(&chip, NULL, (Vc5416Pins){ 0 });
    vc5416_set_mode(&chip, C54_OVLY | C54_DROM);
    chip.cpu.xpc = 3;
    chip.cpu.pc = 0x9000;
    chip.data[0xa007] = 0xe821;
    chip.data[0xa008] = 0xe922;
    write_regs(0, (uint16_t[]){ 0xa007, 0x9000, 1, 0, 0x144 }, 5);
    write_regs(0x1f, (uint16_t[]){ 3 }, 1);
    assert(vc5416_data_store(&chip, VC5416_DMPREC, 1));
    c54_stall(&chip.cpu, 2);
    vc5416_dma_service(&chip);
    assert(chip.dma.word == 0xe821 && chip.dma.deadline == 4);
    chip.data[0xa007] = 0;
    c54_stall(&chip.cpu, 2);
    vc5416_dma_service(&chip);
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE && chip.cpu.acc[0] == 33);
    c54_stall(&chip.cpu, 3);
    vc5416_dma_service(&chip);
    assert(!chip.dma.failed && !chip.dma.deadline && !chip.data[VC5416_DMPREC]);
    assert(c54_step(&chip.cpu) == C54_STOP_DEADLINE && chip.cpu.acc[1] == 34);
    assert(vc5416_data_store(&chip, VC5416_DMSA, 0));
    assert(vc5416_data_read(&chip, VC5416_DMSDI) == 0xa009);
    assert(vc5416_data_read(&chip, VC5416_DMSDN) == 0x9002);
    assert(vc5416_data_read(&chip, VC5416_DMSA) == 1);
}

static void serial(void)
{
    vc5416_reset(&chip);
    write_regs(10, (uint16_t[]){ 0x21, 0x300, 0, 0x1000, 0xc055 }, 5);
    write_regs(15, (uint16_t[]){ 0x400, 0x23, 1, 0x2000, 0xc541 }, 5);
    write_regs(0x20, (uint16_t[]){ 1 }, 1);
    write_regs(0x2e, (uint16_t[]){ 0x21, 0x301, 0, 0 }, 4);
    write_regs(0x32, (uint16_t[]){ 0x400, 0x23, 1, 0 }, 4);
    assert(vc5416_data_store(&chip, VC5416_DMPREC, 0x400c));
    assert(vc5416_data_store(&chip, VC5416_SPSA0, VC5416_SPCR1));
    assert(vc5416_data_store(&chip, VC5416_SPSD0, VC5416_RELEASE));
    assert(vc5416_data_store(&chip, VC5416_SPSA0, VC5416_SPCR2));
    assert(vc5416_data_store(&chip, VC5416_SPSD0, VC5416_RELEASE));
    chip.data[0x400] = 0xfff1;
    chip.data[0x401] = 0x55;
    int16_t out;
    assert(vc5416_mcbsp0_clock(&chip, 13, &out) && out == -15);
    assert(vc5416_data_read(&chip, VC5416_SPSD0) == (VC5416_RELEASE | VC5416_READY));
    assert(vc5416_data_store(&chip, VC5416_SPSA0, VC5416_SPCR1));
    assert(vc5416_data_read(&chip, VC5416_SPSD0) == VC5416_RELEASE);
    assert(chip.data[0x300] == 13 && chip.cpu.ifr == 0x400);
    assert(vc5416_mcbsp0_clock(&chip, 15, &out) && out == 0x55);
    assert(chip.data[0x301] == 15 && chip.cpu.ifr == 0xc00);
    assert(vc5416_data_store(&chip, VC5416_SPSD0, 0));
    assert(vc5416_mcbsp0_clock(&chip, 0, &out) && out == -15);
    assert(!chip.dma.failed && chip.data[0x301] == 15);
}

static void capture(void)
{
    vc5416_reset(&chip);
    /* Deinterleave two stereo frames into separate left/right buffers.
     * The frame stride is applied after each right sample. */
    write_regs(10, (uint16_t[]){ VC5416_DRR10, 0x300, 1, 0x1001, 0xc055 }, 5);
    write_regs(0x20, (uint16_t[]){ 0x20, 0, 0xffe1 }, 3);
    write_regs(0x2e, (uint16_t[]){ VC5416_DRR10, 0x400, 1, 1 }, 4);
    assert(vc5416_data_store(&chip, VC5416_DMPREC, 0x4004));
    assert(vc5416_data_store(&chip, VC5416_SPSA0, VC5416_SPCR1));
    assert(vc5416_data_store(&chip, VC5416_SPSD0, VC5416_RELEASE));
    int16_t out;
    for (unsigned i = 0; i < 4; ++i) {
        assert(!vc5416_mcbsp0_clock(&chip, 11 + i, &out) && !out);
        assert(!chip.dma.failed && chip.cpu.ifr == (i == 3 ? 0x400 : 0));
    }
    assert(chip.data[0x300] == 11 && chip.data[0x320] == 12);
    assert(chip.data[0x301] == 13 && chip.data[0x321] == 14);
    assert(chip.dma.regs[11] == 0x400 && chip.dma.regs[13] == 0x1001);
    assert(!vc5416_mcbsp0_clock(&chip, -23, &out) && chip.data[0x400] == (uint16_t)-23);
}

static void recorder(void)
{
    vc5416_reset(&chip);
    /* The recorder puts DXR0 on channel 2 and DRR0 on channel 3.
     * Feed one stereo frame in each direction then check that only
     * channel 2 reloaded and only its IRQ was raised. */
    write_regs(10, (uint16_t[]){ 0x440, VC5416_DXR10, 1, 0x2000, 0xc541 }, 5);
    write_regs(15, (uint16_t[]){ VC5416_DRR10, 0x600, 1, 0x1001, 0xc055 }, 5);
    write_regs(0x20, (uint16_t[]){ 0x40, 0, 0xffc1 }, 3);
    write_regs(0x2e, (uint16_t[]){ 0x500, VC5416_DXR10, 1, 0 }, 4);
    write_regs(0x32, (uint16_t[]){ VC5416_DRR10, 0x700, 1, 1 }, 4);
    chip.data[0x440] = 31;
    chip.data[0x480] = 47;
    chip.data[0x500] = 63;
    assert(vc5416_data_store(&chip, VC5416_DMPREC, 0x4c4c));
    assert(vc5416_data_store(&chip, VC5416_SPSA0, VC5416_SPCR1));
    assert(vc5416_data_store(&chip, VC5416_SPSD0, VC5416_RELEASE));
    assert(vc5416_data_store(&chip, VC5416_SPSA0, VC5416_SPCR2));
    assert(vc5416_data_store(&chip, VC5416_SPSD0, VC5416_RELEASE));
    int16_t out;
    assert(vc5416_mcbsp0_clock(&chip, 1, &out) && out == 31);
    assert(vc5416_mcbsp0_clock(&chip, 2, &out) && out == 47);
    assert(!chip.dma.failed && chip.cpu.ifr == 0x400);
    assert(chip.data[0x600] == 1 && chip.data[0x640] == 2);
    assert(vc5416_mcbsp0_clock(&chip, 3, &out) && out == 63);
    assert(vc5416_mcbsp0_clock(&chip, 4, &out));
    assert(!chip.dma.failed && chip.cpu.ifr == 0xc00);
    assert(chip.data[0x601] == 3 && chip.data[0x641] == 4);
    assert(chip.dma.regs[16] == 0x700);
}

static void one_shot(void)
{
    vc5416_reset(&chip);
    /* A single two-frame block. Only the destination advances.
     * Generate an interrupt for each frame and disable on end. */
    write_regs(10, (uint16_t[]){ VC5416_DRR10, 0x400, 1, 0x1001, 0x6045 }, 5);
    assert(vc5416_data_store(&chip, VC5416_SPSA0, VC5416_SPCR1));
    assert(vc5416_data_store(&chip, VC5416_SPSD0, VC5416_RELEASE));
    assert(vc5416_data_store(&chip, VC5416_DMPREC, 4));
    int16_t out;
    for (unsigned i = 0; i < 4; ++i) {
        chip.cpu.ifr = 0;
        assert(!vc5416_mcbsp0_clock(&chip, 20 + i, &out) && !out);
        assert(!chip.dma.failed && chip.data[0x400 + i] == 20 + i);
        assert(chip.cpu.ifr == ((i & 1) ? 0x400 : 0));
    }
    assert(!chip.data[VC5416_DMPREC]);
    assert(chip.dma.regs[11] == 0x404);
}

static void shared_reload(void)
{
    vc5416_reset(&chip);
    /* AUTOIX clear selects channel 0's global reload words. Decrement
     * the memory address on every receive and leave interrupts masked. */
    write_regs(15, (uint16_t[]){ VC5416_DRR10, 0x411, 1, 0x1000, 0x8049 }, 5);
    write_regs(0x24, (uint16_t[]){ VC5416_DRR10, 0x510, 0, 0 }, 4);
    assert(vc5416_data_store(&chip, VC5416_DMPREC, 8));
    assert(vc5416_data_store(&chip, VC5416_SPSA0, VC5416_SPCR1));
    assert(vc5416_data_store(&chip, VC5416_SPSD0, VC5416_RELEASE));
    int16_t out;
    for (unsigned i = 0; i < 3; ++i)
        assert(!vc5416_mcbsp0_clock(&chip, 7 + i, &out));
    assert(chip.data[0x411] == 7 && chip.data[0x410] == 8 && chip.data[0x510] == 9);
    assert(!chip.cpu.ifr && !chip.dma.failed && chip.dma.regs[16] == 0x510);

    /* Never perform a partial transfer with a reserved index. */
    write_regs(19, (uint16_t[]){ 0x805d }, 1);
    assert(!vc5416_mcbsp0_clock(&chip, 10, &out));
    assert(chip.dma.failed && chip.data[0x510] == 9);
}

int main(void)
{
    overlay();
    serial();
    capture();
    recorder();
    one_shot();
    shared_reload();
    return 0;
}
