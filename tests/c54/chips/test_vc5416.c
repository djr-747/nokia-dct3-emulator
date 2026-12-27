#include <assert.h>
#include <stddef.h>
#include "dsp/c54x/chips/vc5416/vc5416.h"

static Vc5416 dsp;
static uint16_t rom[0x4000];

static void banks(void)
{
    vc5416_init(&dsp, rom, (Vc5416Pins){ 0 });
    assert(!vc5416_data_store(&dsp, 0xa007, 1));
    vc5416_set_mode(&dsp, C54_IPTR | C54_OVLY | C54_DROM);
    assert(vc5416_data_store(&dsp, 0xa007, 0x1234));
    assert(vc5416_data_store(&dsp, 0xa087, 0x4321));
    assert(vc5416_data_read(&dsp, 0xa007) == 0x1234);
    assert(dsp.bus.read_program(&dsp, &dsp.cpu, 0x1a087) == 0x4321);
    assert(vc5416_program_store(&dsp, 0x1a007, 0xe82a));
    assert(vc5416_data_read(&dsp, 0xa007) == 0xe82a);
    assert(vc5416_program_store(&dsp, 0x2a007, 0xe82b));
    assert(vc5416_program_store(&dsp, 0x3a007, 0xe82c));
    assert(vc5416_program_store(&dsp, 0x3ffff, 0xe82d));
    assert(!vc5416_program_store(&dsp, 0x4a007, 5));
    for (unsigned page = 1; page <= 3; ++page) {
        dsp.cpu.pc = 0xa007;
        dsp.cpu.xpc = (uint16_t)page;
        assert(c54_step(&dsp.cpu) == C54_STOP_DEADLINE);
        assert(dsp.cpu.acc[0] == 41 + page);
    }
    /* A DMA overwrite of already mapped code must reach the next fetch. */
    assert(vc5416_program_store(&dsp, 0x3a008, 0xe80a));
    assert(c54_step(&dsp.cpu) == C54_STOP_DEADLINE && dsp.cpu.acc[0] == 10);
    vc5416_set_mode(&dsp, C54_OVLY);
    assert(vc5416_data_read(&dsp, 0xa007) == 0xffff);
    assert(dsp.bus.read_program(&dsp, &dsp.cpu, 0x1a007) == 0xe82a);
    vc5416_set_mode(&dsp, C54_MP_MC | C54_OVLY | C54_DROM);
    assert(!dsp.bus.fetch.count && !vc5416_program_store(&dsp, 0x3a007, 0x55));
    assert(vc5416_data_read(&dsp, 0xa007) == 0xe82a);
    assert(vc5416_program_store(&dsp, 0x7f4000, 0x7788));
    assert(dsp.data[0x4000] == 0x7788);
}

static void pins(void *context, uint16_t address, uint16_t old, uint16_t value)
{
    assert(address == 0x3c && !old && value == 0x55);
    ++*(unsigned *)context;
}

static void boot_and_pins(void)
{
    unsigned writes = 0;
    rom[0x3f80] = 0x771d;
    rom[0x3f81] = C54_OVLY | C54_DROM | C54_IPTR;
    rom[0x3f82] = 0x773c;
    rom[0x3f83] = 0x55;
    vc5416_init(&dsp, rom, (Vc5416Pins){ .context = &writes, .register_write = pins });
    assert(!vc5416_program_store(&dsp, 0xff80, 0xffff));
    assert(c54_run_to_boundary(&dsp.cpu, 50) == C54_STOP_EVENT);
    assert(writes == 1 && dsp.cpu.retired == 2 && dsp.cpu.cycles == 4);
    assert(dsp.cpu.pc == 0xff84 && dsp.data[0x3c] == 0x55);
    assert(vc5416_program_store(&dsp, 0x28000, 0x4567));
    vc5416_reset(&dsp);
    assert(dsp.cpu.pc == 0xff80 && dsp.cpu.xpc == 0);
    assert(dsp.bus.read_program(&dsp, &dsp.cpu, 0x28000) == 0x4567);
}

static void receiver_unmask(void)
{
    rom[0x3f80] = 0x7700; /* STM #RINT2, IMR */
    rom[0x3f81] = 1u << 6;
    rom[0x3f82] = 0xf495;
    vc5416_init(&dsp, rom, (Vc5416Pins){ 0 });
    assert(vc5416_run_until(&dsp, 1000) == C54_STOP_EVENT);
    assert(dsp.cpu.imr == (1u << 6) && dsp.cpu.remaining == 1);
    assert(dsp.cpu.cycles == 1 && !dsp.cpu.retired);
    assert(vc5416_run_until(&dsp, 3) == C54_STOP_DEADLINE);
    assert(dsp.cpu.retired == 2 && dsp.cpu.pc == 0xff83);
}

static void clock_edges(void)
{
    rom[0x3f80] = 0x7758; /* STM selects PLL x8 with a four-count delay. */
    rom[0x3f81] = 0x7027;
    rom[0x3f82] = 0xf4e1; /* IDLE 1 */
    vc5416_init(&dsp, rom, (Vc5416Pins){ 0 });
    assert(vc5416_rate_quarters(&dsp) == 2);
    assert(vc5416_run_until(&dsp, 100) == C54_STOP_EVENT);
    assert(dsp.cpu.cycles == 1 && dsp.cpu.remaining == 1);
    assert(vc5416_data_read(&dsp, VC5416_CLKMD) == 0x7026);
    assert(vc5416_run_until(&dsp, 16) == C54_STOP_DEADLINE);
    assert(dsp.cpu.idle && vc5416_data_read(&dsp, VC5416_CLKMD) == 0x7016);
    assert(vc5416_run_until(&dsp, 35) == C54_STOP_DEADLINE);
    assert(vc5416_rate_quarters(&dsp) == 2);
    assert(vc5416_run_until(&dsp, 100) == C54_STOP_EVENT);
    assert(dsp.cpu.cycles == 36 && vc5416_rate_quarters(&dsp) == 32);
    assert(vc5416_data_read(&dsp, VC5416_CLKMD) == 0x7007);
    assert(vc5416_data_store(&dsp, VC5416_CLKMD, 0));
    assert(vc5416_data_read(&dsp, VC5416_CLKMD) == 0x7005);
    assert(vc5416_run_until(&dsp, 100) == C54_STOP_EVENT);
    assert(dsp.cpu.cycles == 88 && vc5416_rate_quarters(&dsp) == 2);
    assert(vc5416_data_store(&dsp, VC5416_CLKMD, 0));
    assert(!vc5416_data_read(&dsp, VC5416_CLKMD));
}

static void serial_registers(void)
{
    vc5416_init(&dsp, rom, (Vc5416Pins){ 0 });
    assert(vc5416_data_store(&dsp, VC5416_SPSA1, VC5416_PCR));
    assert(vc5416_data_store(&dsp, VC5416_SPSD1, 0x3456));
    assert(vc5416_data_store(&dsp, VC5416_SPSA2, VC5416_PCR));
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == 0);
    assert(vc5416_data_store(&dsp, VC5416_SPSA2, VC5416_SPCR1));
    vc5416_receive(&dsp, 2, 123);
    assert(vc5416_data_read(&dsp, VC5416_DRR12) == 0);
    assert(vc5416_data_store(&dsp, VC5416_SPSD2, 3));
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == 1);
    vc5416_receive(&dsp, 2, 456);
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == 3);
    assert(vc5416_data_read(&dsp, VC5416_DRR12) == 456);
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == 1);
    assert(vc5416_data_store(&dsp, VC5416_SPSA2, VC5416_SPCR2));
    assert(vc5416_data_store(&dsp, VC5416_SPSD2, 1));
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == 3);
    assert(vc5416_data_store(&dsp, VC5416_DXR12, 789));
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == 1);
    assert(vc5416_data_read(&dsp, VC5416_SPSD1) == 0x3456);
    vc5416_transmitted(&dsp, 2);
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == 3);
    vc5416_reset(&dsp);
    assert(!vc5416_rx_enabled(&dsp, 2) && !vc5416_tx_enabled(&dsp, 2));
}

static void buffered_receive(void)
{
    const uint16_t rint = 1u << 6;
    const uint16_t ready = VC5416_RELEASE | VC5416_READY;
    vc5416_init(&dsp, rom, (Vc5416Pins){0});
    assert(vc5416_data_store(&dsp, VC5416_SPSA2, VC5416_SPCR1));
    assert(!vc5416_receive_irq(&dsp, 2, 0x11, rint));
    assert(!dsp.cpu.ifr);
    /* RRDY and RFULL are read-only. Latch RINT only at DRR transfer. */
    assert(vc5416_data_store(&dsp, VC5416_SPSD2, ready | VC5416_RFULL));
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == VC5416_RELEASE);
    assert(vc5416_receive_irq(&dsp, 2, 0x22, rint) && dsp.cpu.ifr == rint);
    dsp.cpu.ifr = 0;
    assert(vc5416_receive_irq(&dsp, 2, 0x33, rint));
    assert(!dsp.cpu.ifr && vc5416_data_read(&dsp, VC5416_SPSD2) == ready);
    assert(!vc5416_receive_irq(&dsp, 2, 0x44, rint));
    assert(vc5416_data_store(&dsp, VC5416_SPSD2, VC5416_RELEASE));
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == (ready | VC5416_RFULL));
    assert(vc5416_data_read(&dsp, VC5416_DRR12) == 0x22 && dsp.cpu.ifr == rint);
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == ready);
    assert(vc5416_data_read(&dsp, VC5416_DRR12) == 0x33);
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == VC5416_RELEASE);
    /* A receiver reset discards a pending RBR word. */
    assert(vc5416_receive(&dsp, 2, 0x55));
    assert(vc5416_receive(&dsp, 2, 0x66));
    assert(vc5416_data_store(&dsp, VC5416_SPSD2, 0));
    assert(vc5416_data_store(&dsp, VC5416_SPSD2, VC5416_RELEASE));
    assert(vc5416_receive(&dsp, 2, 0x77));
    assert(vc5416_data_read(&dsp, VC5416_DRR12) == 0x77);
    assert(vc5416_data_read(&dsp, VC5416_SPSD2) == VC5416_RELEASE);
}

int main(void)
{
    banks();
    boot_and_pins();
    receiver_unmask();
    clock_edges();
    serial_registers();
    buffered_receive();
    return 0;
}
