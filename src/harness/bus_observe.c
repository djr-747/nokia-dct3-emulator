/* Address filters belong to an active capture. Ordinary execution goes
 * from the ARM memory handlers directly to the machine's bus. */
#include "harness/bus_observe.h"
#include "machine/machine.h"
#include "machine/dsp_domain.h"
#include "dsp/host/dsp_hpi.h"
#include "dsp/mdi/mdi_trace.h"

#include <stdio.h>

static void doorbell(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t value)
{
    (void)size;
    if (addr != 0x00020002u && addr != 0x000100e0u) return;
    Dct3Machine *mach = ctx;
    char origin[DSP_MDI_TRACE_ORIGIN_MAX];
    mdi_trace_origin_fields(&mach->mad2, mach->dsp_composition == DSP_COMPOSITION_C54X,
                            origin, sizeof origin);
    printf("[mdi] mcu doorbell %s addr=0x%05X val=0x%04X pc=0x%06X step=%llu mcu=%llu %s\n",
           addr == 0x00020002u ? "DSPINT" : "AUDIOPATH", addr,
           value & 0xffffu, pc & 0xffffffu, (unsigned long long)dsp_domain_issued_step(mach),
           (unsigned long long)mach->mad2.mcu_steps, origin);
}

static unsigned ring_byte(const Dct3Machine *mach, uint32_t addr)
{
    const uint8_t *mem = mach->mad2.mem;
    const uint32_t mask = mach->mad2.mem_mask;
    if (!mem) return 0;
    /* The index occupies the low byte of the big-endian mailbox word. */
    return mem[(addr + 1u) & mask];
}

static void dspif_strobe(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t value)
{
    if (addr - 0x00030000u > 1u) return;
    Dct3Machine *mach = ctx;
    MachineBus *bus = &mach->bus;
    const unsigned long long n = bus->strobes++;
    const int interrupt = dsp_hpi_dspint_asserted(addr, size, value);
    if (interrupt) ++bus->interrupts;
    if (n >= 60 && (n & 0xffu)) return;
    const uint16_t port = size == 1 ? (uint8_t)value : (uint16_t)value;
    printf("[dspif] wr#%llu DSPINT-edges=%llu  [%05X]=%04X API=%d INT=%d  "
           "mdircv head=0x%02X tail=0x%02X @mono=%llu pc=%06X\n",
           n, (unsigned long long)bus->interrupts, addr, port, (port >> 1) & 1, interrupt,
           ring_byte(mach, mach->mad2.fw.mdircv_head),
           ring_byte(mach, mach->mad2.fw.mdircv_tail),
           (unsigned long long)mach->mad2.rtc_mono, pc & 0xffffffu);
}

/* Copy just the ARM scalar. Access to DSP state still goes through the
 * device's normal crossing, after the worker has joined. The cold service
 * projection reads cur_io_pc if this access invalidates the old cache. */
static void record_dsp_pc(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t value)
{
    (void)addr; (void)size; (void)value;
    Dct3Machine *machine = ctx;
    machine->mad2.cur_io_pc = pc;
    machine->dsp_svc_cache.observer.mcu_pc = pc;
}

static uint32_t observed_read(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t ram)
{
    record_dsp_pc(ctx, pc, addr, size, ram);
    return mad2_read(ctx, pc, addr, size, ram);
}

static void observed_write(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t value)
{
    Dct3Machine *mach = ctx;
    for (unsigned i = 0; i < mach->bus.write_count; ++i)
        mach->bus.before_write[i](ctx, pc, addr, size, value);
    mad2_write(ctx, pc, addr, size, value);
}

/* These handlers receive only offsets that no device claimed. */
static uint32_t audit_read(RegisterAudit *audit, uint32_t pc, uint32_t addr, uint32_t value)
{
    const uint8_t offset = (uint8_t)addr;
    if (++audit->r[offset] == 1)
        audit->first_pc[offset] = pc & 0xffffffu;
    return value;
}

static void audit_write(RegisterAudit *audit, uint32_t pc, uint32_t addr, uint32_t value)
{
    const uint8_t offset = (uint8_t)addr;
    if (++audit->w[offset] == 1) {
        audit->first_pc_w[offset] = pc & 0xffffffu;
        audit->first_val_w[offset] = (uint8_t)value;
    }
}

static uint8_t log_ccont_read(CcontState *cc, const RtcState *rtc, const GensioState *port)
{
    uint8_t value = gensio_read_register(cc, rtc, port);
    if (cc->addr == 0x0e)
        printf("[cclog] RD  reg0E -> %02X  pc=%06X mono=%llu\n",
               value, port->command_pc & 0xffffffu, (unsigned long long)port->deadline);
    return value;
}

/* Address bytes, reads and aborted transfers never commit a write. */
static bool ccont_commit(Dct3Machine *mach, uint32_t pc, uint8_t value)
{
    const uint64_t before = mach->mad2.ccont.writes;
    machine_ccont_serial.write(mach, pc, value);
    return before != mach->mad2.ccont.writes;
}

static void record_ccont_write(Dct3Machine *mach, uint8_t value)
{
    uint32_t *entry = &mach->bus.ccont_writes[mach->mad2.ccont.addr & 15u];
    *entry = ((*entry & ~0xffu) + 0x100u) | value;
}

static void print_ccont_write(Dct3Machine *mach, uint32_t pc, uint8_t value)
{
    if (mach->mad2.ccont.addr == 0x0e)
        printf("[cclog] ACK reg0E &= ~%02X  pc=%06X mono=%llu\n",
               value, pc & 0xffffffu, (unsigned long long)mach->mad2.rtc_mono);
    printf("[cclog] WR  reg%02X = %02X  pc=%06X step=%llu\n",
           mach->mad2.ccont.addr, value, pc, (unsigned long long)mach->mad2.dsp_steps);
}

static void count_ccont_byte(Dct3Machine *mach, uint32_t pc, uint8_t value)
{
    if (ccont_commit(mach, pc, value))
        record_ccont_write(mach, value);
}

static void log_ccont_byte(Dct3Machine *mach, uint32_t pc, uint8_t value)
{
    if (ccont_commit(mach, pc, value))
        print_ccont_write(mach, pc, value);
}

static void log_and_count_ccont_byte(Dct3Machine *mach, uint32_t pc, uint8_t value)
{
    if (!ccont_commit(mach, pc, value)) return;
    record_ccont_write(mach, value);
    print_ccont_write(mach, pc, value);
}

static const CcontSerialOps *ccont_observer(const ObservationRequest *request)
{
    static const CcontSerialOps counted = { gensio_read_register, count_ccont_byte };
    static const CcontSerialOps logged = { log_ccont_read, log_ccont_byte };
    static const CcontSerialOps both = { log_ccont_read, log_and_count_ccont_byte };
    bool count = observation_wants(request, OBS_FEATURE_CCONT_WRITES);
    if (observation_wants(request, OBS_FEATURE_CCONT))
        return count ? &both : &logged;
    return count ? &counted : &machine_ccont_serial;
}

void harness_bind_bus(Dct3Machine *machine, const ObservationRequest *request)
{
    machine->mad2.ccont_serial = ccont_observer(request);
    machine->mad2.ports = mad2_register_ports();
    if (observation_wants(request, OBS_FEATURE_MMIO_AUDIT)) {
        machine->mad2.ports.read_ram = audit_read;
        machine->mad2.ports.write_ram = audit_write;
    }
    MachineBus *bus = &machine->bus;
    *bus = (MachineBus){ .read = mad2_read, .write = mad2_write };
    if (observation_wants(request, OBS_FEATURE_MDI_TRACE) && mdi_trace_level())
        bus->before_write[bus->write_count++] = doorbell;
    if (observation_wants(request, OBS_FEATURE_DSPIF_LOG))
        bus->before_write[bus->write_count++] = dspif_strobe;
    if (observation_wants(request, OBS_FEATURE_DSP_BUS)) {
        bus->read = observed_read;
        bus->before_write[bus->write_count++] = record_dsp_pc;
    }
    if (bus->write_count) bus->write = observed_write;
}

// Print the audit counters recorded by the MMIO router.
void harness_mmio_audit_dump(const Dct3Machine* mach) {
    if (mach->mad2.ports.read_ram != audit_read) return;
    const RegisterAudit *audit = &mach->bus.audit;
    printf("\n=== MMIO_AUDIT — fall-through (unhandled) MMIO accesses ===\n");
    printf("  offset   reads first_pc   writes first_pc  first_val\n");
    for (int i = 0; i < 0x100; i++) {
        if (audit->r[i] || audit->w[i]) {
            printf("  0x%02X   %6u   0x%06X   %6u   0x%06X   0x%02X\n",
                   i,
                   audit->r[i], audit->first_pc[i],
                   audit->w[i], audit->first_pc_w[i],
                   audit->first_val_w[i]);
        }
    }
    printf("===\n");
}
