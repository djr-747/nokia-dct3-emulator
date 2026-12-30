#ifndef BOOT_TRACE_IO_H
#define BOOT_TRACE_IO_H

#include <stdbool.h>
#include <stdint.h>

#include "core/dct3_core.h"
#include "machine/machine.h"

struct BootTraceConfig;
struct BootTraceIoCount;
struct BootTraceHarness;
struct BootTraceAccess;

typedef bool (*BootTraceIoProbe)(struct BootTraceHarness*, const struct BootTraceAccess*);

typedef struct {
    DCT3Core *core;
    struct BootTraceIoCount *histogram;
    BootTraceIoProbe read[2], write[3], after[2];
    unsigned nread, nwrite, nafter;
    long verbose_left;
    long mbus_left;
    uint32_t read_start, read_length;
    unsigned reads_left;
    long write_address, write_count, write_limit;
    long flash_count, flash_limit;
} BootTraceIo;

typedef struct BootTraceHarness {
    Dct3Machine mach;   // whole handset; device model at h.mach.mad2
    BootTraceIo io;
} BootTraceHarness;

/* Read the flat backing store, including unaligned addresses. Diagnostic
 * probes must neither issue a bus transaction nor see the ROM overlay. */
static inline uint32_t boot_trace_ram_word(const DCT3Core *core, uint32_t addr)
{
    const uint8_t *p = core->ram;
    return ((uint32_t)p[addr & DCT3_RAM_MASK] << 24) |
           ((uint32_t)p[(addr + 1u) & DCT3_RAM_MASK] << 16) |
           ((uint32_t)p[(addr + 2u) & DCT3_RAM_MASK] << 8) |
           p[(addr + 3u) & DCT3_RAM_MASK];
}

bool boot_trace_io_attach(BootTraceHarness *h, DCT3Core *core,
                          const struct BootTraceConfig *cfg, bool histogram);
/* Reinstall active subscriptions after a machine reset replaces the bus. */
void boot_trace_io_bind(struct BootTraceHarness *h);
void boot_trace_io_report(const BootTraceIo *io);
void boot_trace_io_close(BootTraceIo *io);

#endif
