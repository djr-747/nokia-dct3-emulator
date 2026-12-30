/* Native MAD2 bus hooks and optional address probes. Counters span one
 * run, including its warm reboots. The probes observe actual bus traffic. */
#include "boot_trace_io.h"
#include "boot_trace_config.h"
#include "harness/provenance/provenance.h"

#include <stdio.h>
#include <stdlib.h>

#define IO_LO 0x00010000u
#define IO_HI 0x00100000u

struct BootTraceIoCount {
    uint32_t reads, writes, last;
};

static const char *access_size(int size)
{
    return size == 4 ? "w" : size == 2 ? "h" : "b";
}

typedef struct BootTraceAccess {
    uint32_t pc, addr, value;
    int size;
    bool writing;
} BootTraceAccess;

/* Each subscriber returns true when the callback list needs rebuilding.
 * Only bounded probes can expire. The last event still reaches all peers. */
static bool trace_mbus(BootTraceHarness *h, const BootTraceAccess *a)
{
    if (a->addr - 0x20018u >= 3u) return false;
    provenance_out("[mbus] %s [%05X]=%02X  pc=%06X\n",
                   a->writing ? "WR" : "RD", a->addr, a->value & 0xff, a->pc);
    return --h->io.mbus_left == 0;
}

static bool trace_verbose(BootTraceHarness *h, const BootTraceAccess *a)
{
    provenance_out("  %08X  %s%s [%08X] = %08X\n", a->pc,
                   a->writing ? "WR" : "RD", access_size(a->size), a->addr, a->value);
    return --h->io.verbose_left == 0;
}

static bool count_access(BootTraceHarness *h, const BootTraceAccess *a)
{
    if (a->addr - IO_LO < IO_HI - IO_LO) {
        struct BootTraceIoCount *entry = &h->io.histogram[a->addr - IO_LO];
        if (a->writing) ++entry->writes;
        else ++entry->reads;
        entry->last = a->value;
    }
    return false;
}

/* The first few reads of a string or resource include potential MCU
 * return addresses on the stack. */
static bool trace_read(BootTraceHarness *h, const BootTraceAccess *a)
{
    BootTraceIo *io = &h->io;
    if (a->addr - io->read_start >= io->read_length) return false;
    provenance_out("[sread] RD%s [%06X]=%0*X pc=%06X  stack:",
                   access_size(a->size), a->addr, a->size * 2, a->value, a->pc);
    uint32_t sp = (uint32_t)io->core->cpu.gprs[13];
    for (unsigned k = 0; k < 16; ++k) {
        uint32_t word = boot_trace_ram_word(io->core, sp + k * 4);
        if (word >= 0x200000 && word < 0x500000)
            provenance_out(" %06X", word & ~1u);
    }
    provenance_out("\n");
    return --io->reads_left == 0;
}

static bool trace_write(BootTraceHarness *h, const BootTraceAccess *a)
{
    if (a->addr != (uint32_t)h->io.write_address) return false;
    /* Sample the interrupt-control latch before a partial write can change it. */
    provenance_out("[wrw] WR [%05X] %02X->%02X  pc=%06X (#%ld)\n",
                   a->addr, h->mach.mad2.int_ctrl, a->value & 0xff, a->pc, h->io.write_count);
    return ++h->io.write_count == h->io.write_limit;
}

static const char *flash_command(uint8_t value)
{
    switch (value) {
    case 0x40:
    case 0x10: return "PROG-SET";
    case 0x20: return "ERASE-SET";
    case 0xD0: return "CONFIRM";
    case 0x50: return "CLR-STAT";
    case 0x70: return "RD-STAT";
    case 0x90: return "RD-ID";
    case 0xFF:
    case 0xF0: return "RD-ARR";
    default:   return "?";
    }
}

static bool trace_flash(BootTraceHarness *h, const BootTraceAccess *a)
{
    /* Record the CPU address even above the NOR A21 transition. */
    const FlashState *flash = &h->mach.mad2.flash;
    if (a->addr - flash->geo.base >= flash->geo.size) return false;
    const char *kind = flash->prog ? "PROGDATA" : flash_command(a->value);
    provenance_out("[flash] WR%s [%06X]=%04X %-9s pc=%06X (#%ld)\n",
                   access_size(a->size), a->addr, a->value & 0xffff, kind, a->pc, h->io.flash_count);
    fflush(stdout);
    return ++h->io.flash_count == h->io.flash_limit;
}

static bool notify(BootTraceHarness *h, const BootTraceAccess *a,
                   const BootTraceIoProbe *list, unsigned count)
{
    bool expired = false;
    for (unsigned i = 0; i < count; ++i)
        expired |= list[i](h, a);
    return expired;
}

static uint32_t on_read(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t ram_value)
{
    BootTraceHarness *h = ctx;
    uint32_t value = h->mach.bus.read(&h->mach, pc, addr, size, ram_value);
    BootTraceAccess a = {pc, addr, value, size, false};
    bool expired = notify(h, &a, h->io.read, h->io.nread);
    expired |= notify(h, &a, h->io.after, h->io.nafter);
    if (expired) boot_trace_io_bind(h);
    return value;
}

static void on_write(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t value)
{
    BootTraceHarness *h = ctx;
    BootTraceAccess a = {pc, addr, value, size, true};
    bool expired = notify(h, &a, h->io.write, h->io.nwrite);
    h->mach.bus.write(&h->mach, pc, addr, size, value);
    expired |= notify(h, &a, h->io.after, h->io.nafter);
    if (expired) boot_trace_io_bind(h);
}

void boot_trace_io_bind(BootTraceHarness *h)
{
    /* Both directions share one context. The machine is the first member,
     * so either direction can use its direct callback independently. */
    _Static_assert(offsetof(BootTraceHarness, mach) == 0, "bus context must start with machine");
    BootTraceIo *io = &h->io;
    io->nread = io->nwrite = io->nafter = 0;
    if (io->reads_left && io->read_length)
        io->read[io->nread++] = trace_read;
    if (io->write_address >= 0 && io->write_count < io->write_limit)
        io->write[io->nwrite++] = trace_write;
    if (io->mbus_left > 0) {
        io->read[io->nread++] = trace_mbus;
        io->write[io->nwrite++] = trace_mbus;
    }
    if (io->flash_count < io->flash_limit)
        io->write[io->nwrite++] = trace_flash;
    if (io->histogram)
        io->after[io->nafter++] = count_access;
    if (io->verbose_left > 0)
        io->after[io->nafter++] = trace_verbose;

    dct3_set_io_hooks(io->core, &h->mach, IO_LO, IO_HI,
                      io->nread || io->nafter ? on_read : h->mach.bus.read,
                      io->nwrite || io->nafter ? on_write : h->mach.bus.write);
}

bool boot_trace_io_attach(BootTraceHarness *h, DCT3Core *core,
                          const BootTraceConfig *cfg, bool histogram)
{
    BootTraceIo *io = &h->io;
    if (histogram) {
        io->histogram = calloc(IO_HI - IO_LO, sizeof *io->histogram);
        if (!io->histogram) {
            provenance_err("[iohist] cannot allocate peripheral histogram\n");
            return false;
        }
    }
    io->verbose_left = cfg->verbose ? 120 : 0;
    io->write_address = cfg->wrwatch ? (long)strtoul(cfg->wrwatch, NULL, 0) : -1;
    io->write_limit = cfg->wrwatch_max ? atol(cfg->wrwatch_max) : 24;
    io->flash_limit = cfg->flashlog ? atol(cfg->flashlog) : 0;
    io->mbus_left = cfg->mbuslog ? atol(cfg->mbuslog) : 0;
    io->read_start = cfg->sread ? (uint32_t)strtoul(cfg->sread, NULL, 0) : 0;
    io->read_length = cfg->sreadlen ? (uint32_t)strtoul(cfg->sreadlen, NULL, 0) : 8;
    io->reads_left = io->read_start ? 6 : 0;
    io->core = core;
    boot_trace_io_bind(h);
    return true;
}

void boot_trace_io_report(const BootTraceIo *io)
{
    if (!io->histogram)
        return;
    provenance_out("\n=== peripheral histogram ===\n");
    long distinct = 0;
    for (uint32_t addr = IO_LO; addr < IO_HI; ++addr) {
        const struct BootTraceIoCount *entry = &io->histogram[addr - IO_LO];
        if (entry->reads || entry->writes) {
            provenance_out("  %08X : r=%-7u w=%-7u last=%08X\n",
                           addr, entry->reads, entry->writes, entry->last);
            ++distinct;
        }
    }
    provenance_out("  (%ld distinct)\n", distinct);
}

void boot_trace_io_close(BootTraceIo *io)
{
    free(io->histogram);
    io->histogram = NULL;
}
