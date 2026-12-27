/* No device ROM required. Use an interruptible sleep loop and short ISRs. */
#include "hw/msp430/f135.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t rom[F135_PROGRAM_SIZE];

static void word(unsigned address, unsigned value)
{
    unsigned off = address - F135_PROGRAM_BASE;
    rom[off] = (uint8_t)value;
    rom[off + 1] = (uint8_t)(value >> 8);
}

static void start(Msp430F135 *m, F135Pins pins)
{
    word(0xfffe, 0xc000);
    word(0xc000, 0x4031); word(0xc002, 0x0400); /* MOV #0x400,SP */
    word(0xc004, 0x40b2); word(0xc006, 0x5a80); word(0xc008, 0x120); /* stop WDT */
    word(0xc00a, 0xd032); word(0xc00c, 0x18); /* BIS #GIE|CPUOFF,SR */
    word(0xc00e, 0x3ffd);                     /* JMP back */
    word(0xfffa, 0xc100); word(0xc100, 0x5314); word(0xc102, 0x1300); /* INC R4, RETI */
    word(0xffea, 0xc200); word(0xc200, 0x4215); word(0xc202, 0x012e); /* MOV &TAIV,R5 */
    word(0xc204, 0x1300);
    word(0xffe8, 0xc300); word(0xc300, 0x43c2); word(0xc302, 0x23); /* CLR.B &P1IFG */
    word(0xc304, 0x1300);
    word(0xfff2, 0xc400); word(0xc400, 0x4256); word(0xc402, 0x76); /* MOV.B &RXBUF,R6 */
    word(0xc404, 0x1300);
    word(0xfff4, 0xc500); word(0xc500, 0x5317); word(0xc502, 0x1300);
    assert(f135_init(m, rom, sizeof rom, 1024000, 32000, pins));
    assert(f135_run_until(m, 20) == MSP430_OK);
    assert(m->instructions == 3 && m->cpu.r[2] == 0x18 && m->cpu.r[1] == 0x400);
}

static void grant(Msp430F135 *m, unsigned clocks)
{
    uint64_t until = m->now + clocks;
    assert(f135_run_until(m, until) == MSP430_OK);
    assert(m->now == until);
}

static uint16_t read_io(Msp430F135 *m, unsigned at)
{
    uint16_t value = 0;
    assert(f135_transfer(m, at < 256 ? MSP430_READ8 : MSP430_READ16, at, &value));
    return value;
}

static void write_io(Msp430F135 *m, unsigned at, uint16_t value)
{
    assert(f135_transfer(m, at < 256 ? MSP430_WRITE8 : MSP430_WRITE16, at, &value));
}

static void test_memory(void)
{
    Msp430F135 m;
    assert(!f135_init(&m, rom, sizeof rom - 1, 32, 32, (F135Pins){0}));
    assert(!f135_init(&m, rom, sizeof rom, 32, 0, (F135Pins){0}));
    start(&m, (F135Pins){0});
    uint16_t v = 0x1234;
    assert(!f135_transfer(&m, MSP430_WRITE16, 0xc000, &v));
    assert(!f135_transfer(&m, MSP430_FETCH, 0x120, &v));
    assert(!f135_transfer(&m, MSP430_READ16, 0x400, &v));
    assert(!f135_transfer(&m, MSP430_READ16, 0x11c, &v));
    write_io(&m, 0x3fe, v);
    assert(read_io(&m, 0x3fe) == v);
    assert(f135_transfer(&m, MSP430_READ8, 0x3ff, &v) && v == 0x12);
    m.cpu.r[0] = 0x400;
    m.cpu.r[2] = 0;
    assert(f135_run_until(&m, 80) == MSP430_BUS_FAULT);
    assert(m.cpu.address == 0x400 && m.cpu.access == MSP430_FETCH);
}

static void test_timers(void)
{
    Msp430F135 m;
    start(&m, (F135Pins){0});
    write_io(&m, 0x192, 67);
    write_io(&m, 0x182, 0x10);
    write_io(&m, 0x180, 0x214);
    grant(&m, 66);
    assert(read_io(&m, 0x190) == 66 && !m.interrupts);
    grant(&m, 1);
    assert(read_io(&m, 0x182) & 1);
    grant(&m, 1);
    assert(m.cpu.r[0] == 0xc100 && m.cpu.r[1] == 0x3fc);
    assert(read_io(&m, 0x3fc) == 0x18 && read_io(&m, 0x3fe) == 0xc00e);
    assert(!(read_io(&m, 0x182) & 1) && read_io(&m, 0x190) == 0);
    Msp430F135 split = m;
    grant(&m, 6800);
    for (unsigned i = 0; i < 6800; ++i)
        grant(&split, 1);
    assert(m.interrupts == 101 && m.cpu.r[4] == 100);
    assert(split.interrupts == m.interrupts && split.instructions == m.instructions);
    assert(split.cpu.cycles == m.cpu.cycles && split.boundary == m.boundary);
    assert(!memcmp(split.cpu.r, m.cpu.r, sizeof m.cpu.r));
    assert(!memcmp(split.ram, m.ram, sizeof m.ram));
    assert(read_io(&m, 0x190) == read_io(&split, 0x190));
    assert(read_io(&m, 0x11e) == 0); /* disabled sources are not in TBIV */
    write_io(&m, 0x184, 0x11);
    write_io(&m, 0x186, 0x11);
    write_io(&m, 0x180, 3);
    assert(read_io(&m, 0x11e) == 2);
    assert(read_io(&m, 0x11e) == 4);
    assert(read_io(&m, 0x11e) == 14);
    assert(read_io(&m, 0x11e) == 0);
}

static void test_counter_modes(void)
{
    Msp430F135 m;
    start(&m, (F135Pins){0});
    const unsigned wraps[] = {65536, 4096, 1024, 256};
    for (unsigned i = 0; i < 4; ++i) {
        write_io(&m, 0x180, 0x224 | (i << 11));
        grant(&m, wraps[i] - 1);
        assert(read_io(&m, 0x190) == wraps[i] - 1);
        assert(!(read_io(&m, 0x180) & 1));
        grant(&m, 1);
        assert(read_io(&m, 0x190) == 0 && (read_io(&m, 0x180) & 1));
    }
    write_io(&m, 0x180, 0);
    write_io(&m, 0x160, 0x1a24); /* Timer_A ignores CNTL */
    grant(&m, 256);
    assert(read_io(&m, 0x170) == 256);
    write_io(&m, 0x172, 7);
    write_io(&m, 0x174, 5);
    write_io(&m, 0x164, 0);
    write_io(&m, 0x160, 0x234); /* SMCLK, up/down */
    grant(&m, 5);
    assert(read_io(&m, 0x164) & 1);
    write_io(&m, 0x164, 0);
    grant(&m, 3);
    assert(read_io(&m, 0x170) == 6 && !(read_io(&m, 0x164) & 1));
    grant(&m, 1);
    assert(read_io(&m, 0x170) == 5 && (read_io(&m, 0x164) & 1));
    grant(&m, 5);
    assert(read_io(&m, 0x170) == 0 && (read_io(&m, 0x160) & 1));
}

static void test_crystal_deadline(void)
{
    Msp430F135 m;
    start(&m, (F135Pins){0});
    write_io(&m, 0x192, 1000);
    write_io(&m, 0x182, 0x10);
    write_io(&m, 0x180, 0x114); /* ACLK, up, clear */
    assert(m.next_event == 32000); /* 1000 edges in a single sleeping grant */
    grant(&m, 31979);
    assert(!m.interrupts && read_io(&m, 0x190) == 999);
    grant(&m, 2);
    assert(m.interrupts == 1 && m.cpu.r[0] == 0xc100);
}

static void test_capture(void)
{
    Msp430F135 m;
    start(&m, (F135Pins){0});
    write_io(&m, 0x160, 0x224);
    write_io(&m, 0x166, 0x5900);
    grant(&m, 12); /* first ACLK edge at 32 */
    assert(read_io(&m, 0x176) == 12);
    assert((read_io(&m, 0x166) & 3) == 1);
    grant(&m, 64);
    assert((read_io(&m, 0x166) & 3) == 3); /* capture overwritten */
    assert(read_io(&m, 0x176) == 76);
    write_io(&m, 0x166, 0x5910);
    write_io(&m, 0x57, 0xb4);
    grant(&m, 255);
    assert(!m.interrupts);
    grant(&m, 20);
    assert(m.interrupts == 1 && m.cpu.r[5] == 4);
    assert(read_io(&m, 0x176) == 332 && !(read_io(&m, 0x166) & 1));
    write_io(&m, 0x166, 0);
    write_io(&m, 0x160, 0x2e4); /* continuous / 8 */
    write_io(&m, 0x58, 2);    /* SMCLK / 2 */
    grant(&m, 64);
    assert(read_io(&m, 0x170) == 4);
    m.cpu.r[2] |= MSP430_SCG1;
    grant(&m, 128);
    assert(read_io(&m, 0x170) == 4);
}

typedef struct {
    uint8_t bytes[2];
    uint64_t clocks[2];
    unsigned count;
} Wire;

static void sent(void *ctx, const Msp430F135 *m, uint8_t byte)
{
    Wire *wire = ctx;
    assert(wire->count < 2);
    wire->bytes[wire->count] = byte;
    wire->clocks[wire->count++] = m->now;
}

static void test_uart_and_ports(void)
{
    Msp430F135 m;
    Wire wire = {0};
    start(&m, (F135Pins){.context = &wire, .transmit = sent});
    assert(!f135_receive(&m, 42));
    write_io(&m, 4, 0xc0);
    write_io(&m, 0x74, 68);
    write_io(&m, 0x71, 0x30);
    write_io(&m, 0x70, 0x10);
    write_io(&m, 0x77, 0x11);
    assert((read_io(&m, 2) & 0x80) && !(read_io(&m, 0x71) & 1));
    write_io(&m, 0x77, 0x22);
    assert(!(read_io(&m, 2) & 0x80));
    grant(&m, 679);
    assert(!wire.count);
    grant(&m, 681);
    assert(wire.count == 2 && wire.clocks[0] == 700 && wire.clocks[1] == 1380);
    assert(wire.bytes[0] == 0x11 && wire.bytes[1] == 0x22);
    assert(read_io(&m, 0x71) & 1);
    assert(f135_receive(&m, 0xa0));
    assert(f135_receive(&m, 0xa1));
    assert((read_io(&m, 0x72) & 0x22) == 0x22);
    write_io(&m, 0x24, 1); /* falling */
    write_io(&m, 0x25, 1);
    f135_input(&m, 1, 1, 1);
    assert(read_io(&m, 0x20) == 1 && !read_io(&m, 0x23));
    f135_input(&m, 1, 1, 0);
    write_io(&m, 0, 0x40); /* Rx wins over port 1 */
    grant(&m, 1);
    assert(m.cpu.r[0] == 0xc400 && !(read_io(&m, 2) & 0x40));
    assert(read_io(&m, 0x23) == 1);
    grant(&m, 36);
    assert(m.interrupts == 2 && !read_io(&m, 0x23) && m.cpu.r[6] == 0xa1);
    assert(!(read_io(&m, 0x72) & 0x22));
    write_io(&m, 0x2a, 0x80);
    write_io(&m, 0x29, 0x80);
    f135_input(&m, 2, 0xff, 0x09);
    assert(read_io(&m, 0x28) == 0x89);
}

static void test_watchdog(void)
{
    Msp430F135 m;
    start(&m, (F135Pins){0});
    write_io(&m, 0x120, 0x5a1b);
    write_io(&m, 0, 1);
    grant(&m, 92);
    assert(m.cpu.r[7] == 1 && !m.resets);
    f135_input(&m, 2, 9, 9);
    write_io(&m, 0x200, 0xaaaa);
    write_io(&m, 0x120, 0x5a0b);
    assert(read_io(&m, 0x120) == 0x6903);
    grant(&m, 64);
    assert(m.resets == 1 && m.cpu.r[0] == 0xc000);
    assert(read_io(&m, 0x28) == 9 && read_io(&m, 0x200) == 0xaaaa);
    assert(read_io(&m, 2) & 1);
    write_io(&m, 0x120, 0);
    grant(&m, 1);
    assert(m.resets == 2);
}

int main(void)
{
    test_memory();
    test_timers();
    test_counter_modes();
    test_crystal_deadline();
    test_capture();
    test_uart_and_ports();
    test_watchdog();
    puts("MSP430F135 memory, interrupt priority, timers, ports, USART and watchdog passed");
    return 0;
}
