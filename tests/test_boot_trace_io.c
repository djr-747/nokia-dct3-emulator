/* Check the native dispatch table without booting a phone. */
#include "boot_trace_io.h"
#include "boot_trace_config.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static BootTraceHarness h;
static DCT3Core core;
static uint8_t ram[64];
static unsigned reads, writes, events;
static bool histogram;

void provenance_out(const char *fmt, ...)
{
    (void)fmt;
    ++events;
}

void provenance_err(const char *fmt, ...)
{
    (void)fmt;
    assert(0);
}

void dct3_set_io_hooks(DCT3Core *c, void *ctx, uint32_t lo, uint32_t hi,
                       dct3_io_read_fn rd, dct3_io_write_fn wr)
{
    assert(c == &core && ctx == &h.mach);
    assert(lo == 0x10000 && hi == 0x100000);
    c->io_ctx = ctx;
    c->io_read = rd;
    c->io_write = wr;
}

uint32_t mad2_read(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t raw)
{
    assert(ctx == &h.mach && pc == 12 && addr && size == 1);
    ++reads;
    return raw + 1;
}

void mad2_write(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t value)
{
    assert(ctx == &h.mach && pc == 12 && addr && size == 1 && value == 0x90);
    ++writes;
}

static void rd(uint32_t addr)
{
    assert(core.io_read(core.io_ctx, 12, addr, 1, 34) == 35);
}

static void wr(uint32_t addr)
{
    core.io_write(core.io_ctx, 12, addr, 1, 0x90);
}

static void attach(BootTraceConfig cfg)
{
    boot_trace_io_close(&h.io);
    h.io = (BootTraceIo){0};
    assert(boot_trace_io_attach(&h, &core, &cfg, histogram));
}

static void direct(void)
{
    assert(core.io_read == mad2_read && core.io_write == mad2_write);
}

int main(void)
{
    core.ram = ram;
    h.mach.bus = (MachineBus){.read = mad2_read, .write = mad2_write};
    h.mach.mad2.flash.geo.base = 0x200000;
    h.mach.mad2.flash.geo.size = 0x200000;

    attach((BootTraceConfig){0});
    direct();
    attach((BootTraceConfig){.wrwatch="0x20018", .wrwatch_max="0", .mbuslog="0",
                             .flashlog="0", .sread="0x20018", .sreadlen="0"});
    direct();
    attach((BootTraceConfig){.wrwatch="0x20018", .wrwatch_max="2"});
    assert(core.io_read == mad2_read && core.io_write != mad2_write);
    wr(0x20019);
    wr(0x20018);
    assert(events == 1 && writes == 2);
    /* A reset restores the direct pair. Keep the remaining budget. */
    core.io_write = mad2_write;
    boot_trace_io_bind(&h);
    assert(core.io_write != mad2_write);
    wr(0x20018);
    direct();
    assert(events == 2 && writes == 3);

    attach((BootTraceConfig){.sread="0x20018"});
    assert(core.io_write == mad2_write && core.io_read != mad2_read);
    rd(0x20017);
    assert(events == 2);
    for (int i = 0; i < 6; ++i) rd(0x20018);
    direct();
    assert(reads == 7 && h.io.reads_left == 0);

    /* The same access can be the last event for several subscribers. */
    attach((BootTraceConfig){.mbuslog="2", .wrwatch="0x20018", .wrwatch_max="1",
                             .flashlog="1"});
    rd(0x20019);
    wr(0x20018);
    assert(core.io_read == mad2_read && core.io_write != mad2_write);
    assert(h.io.write_count == 1 && h.io.mbus_left == 0);
    wr(0x200000);
    direct();
    assert(h.io.flash_count == 1 && reads == 8 && writes == 5);

    histogram = true;
    attach((BootTraceConfig){.verbose="1", .mbuslog="1", .wrwatch="0x20018", .wrwatch_max="1",
                             .flashlog="1", .sread="0x20018"});
    assert(h.io.nread == 2 && h.io.nwrite == 3 && h.io.nafter == 2);
    for (int i = 0; i < 120; ++i) rd(0x20018);
    wr(0x20018);
    wr(0x200000);
    assert(h.io.nafter == 1 && !h.io.nread && !h.io.nwrite);
    assert(core.io_read != mad2_read && core.io_write != mad2_write);
    assert(reads == 128 && writes == 7);
    boot_trace_io_close(&h.io);
    puts("native IO dispatch, warm rebind and budget expiry PASS");
    return 0;
}
