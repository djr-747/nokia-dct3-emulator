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

int main(void)
{
    overlay();
    serial();
    return 0;
}
