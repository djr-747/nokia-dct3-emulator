// DCT3 core — a thin wrapper around the vendored mGBA ARM7TDMI.
//
// Phase 1 goal: bring the CPU to life over a flat RAM model, decoupled from any
// notion of "phone". The core reaches memory only through the ARMMemory vtable
// (see third_party/mgba-arm/.../arm.h); this file implements that vtable over a
// single contiguous buffer. Phase 2 swaps the flat buffer for the MAD2 MMIO
// router without the CPU core noticing.

#ifndef DCT3_CORE_H
#define DCT3_CORE_H

#include <stdint.h>
#include <stddef.h>

#include <mgba/internal/arm/arm.h>
#include "core/dct3_bus.h"

// Flat address space for bring-up. 16 MiB comfortably covers the 3310's 2 MB
// flash plus RAM, and the power-of-two size makes masking a single AND.
#define DCT3_RAM_SIZE 0x01000000u          // 16 MiB
#define DCT3_RAM_MASK (DCT3_RAM_SIZE - 1u)  // 0x00FFFFFF

// One on-chip MAD ARM page repeats across the low 64 KiB at reset.
#define DCT3_ARM_BOOT_BYTES 256u
#define DCT3_ARM_BOOT_WINDOW 0x10000u
#define DCT3_ARM_SRAM_BASE (1u << 20)  // external RAMSelX bank

// Phase 2 I/O hooks. Accesses with io_lo <= addr < io_hi are routed through
// these while memory stays RAM-backed: io_read returns the value delivered to
// the CPU (given the RAM-backed value, so it can override status registers);
// io_write observes stores. Both may be NULL. `pc` is the faulting instruction.
typedef uint32_t (*dct3_io_read_fn)(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t ram_value);
typedef void     (*dct3_io_write_fn)(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t value);
/* Optional direct fetch image for the device-owned second range. NULL uses
 * the array. A supplied image is word aligned, big-endian, and repeats under
 * a power-of-two mask >=3 and a word-aligned range. Its contents may change
 * at owner event boundaries. */
/* A reader handles sparse modes such as per-block identifier registers.
 * It is called only inside an active device override. */
typedef uint32_t (*dct3_io2_fetch_read_fn)(void* ctx, uint32_t address, int size);
typedef const uint32_t* (*dct3_io2_fetch_fn)(void* ctx, uint32_t* mask,
                                           dct3_io2_fetch_read_fn* read);

typedef struct DCT3Core {
    struct ARMCore cpu;   // MUST be first: vtable callbacks cast ARMCore* -> DCT3Core*
    uint8_t* ram;         // DCT3_RAM_SIZE bytes, big-endian (BE-32 target)
    bool boot_rom_mapped; // Reset overlay. Independent of the external flash mode.
    bool sram_mapped;     // Low 64 KiB and its repeat select the start of RAMSelX.
    bool bus_active;      // Measured setup matches the current BusC word.
    bool timed_fetch;     // This code region has a calibrated memory path.
    const Dct3BusTiming *bus_timing; // Immutable board data. Never serialized.

    // Bring-up instrumentation, written by the interrupt-handler vtable.
    uint32_t last_swi;      // immediate of the most recent SWI
    uint32_t last_stub;     // opcode of the most recent unimplemented instruction
    uint32_t last_illegal;  // opcode of the most recent illegal instruction
    int swi_count;
    int stub_count;
    int illegal_count;

    // I/O trace/intercept (see typedefs above). Zero-initialised = disabled.
    void* io_ctx;
    uint32_t io_lo, io_hi;
    dct3_io_read_fn  io_read;
    dct3_io_write_fn io_write;

    // Second I/O range, *device-owned*: stores in [io2_lo,io2_hi) are NOT written
    // to RAM by the core — the handler owns the backing (used for the flash chip,
    // whose command writes must not hit the array). Reads are still RAM-backed and
    // passed to io_read so the handler can override (e.g. status-register reads).
    uint32_t io2_lo, io2_hi;
    void* io2_fetch_ctx;
    dct3_io2_fetch_fn io2_fetch;
    // Cached device view while the boot window shares the ARM fetch hook.
    struct {
        const uint32_t* words;
        uint32_t mask;
        dct3_io2_fetch_read_fn read;
    } boot_flash;

    // Memory access trace hook (harness/debug; zero-initialised = disabled). Fired on
    // every store with the pre-write value (old) and the stored value (new); also on
    // loads when mem_trace_reads != 0. Lets a tool keep a rolling read/write log
    // (addr, old->new, pc) for a forensic window before a snapshot. NULL = no overhead.
    void*  mem_trace_ctx;
    void (*mem_trace)(void* ctx, uint32_t pc, uint32_t addr, int size,
                      uint32_t oldv, uint32_t newv, int is_write);
    uint8_t mem_trace_reads;     // also fire on loads (default 0 = writes only)
    // Each CPU owns its page. No host file or pointer survives selection.
    union {
        uint8_t bytes[DCT3_ARM_BOOT_BYTES];
        uint32_t words[DCT3_ARM_BOOT_BYTES / 4u];
    } arm_boot;
} DCT3Core;

// Lifecycle.
DCT3Core* dct3_core_create(void);
void     dct3_core_destroy(DCT3Core* core);
void     dct3_core_reset(DCT3Core* core);   // ARMReset: PC=0, ARM/SYSTEM mode
// Call after binding the flash window and after restoring RAM. NULL
// retains the original, uniform timing for unmeasured hardware.
void dct3_set_bus_timing(DCT3Core* core, const Dct3BusTiming* timing);

// Host-side memory access (big-endian, bounds-masked, no LDR rotation).
void     dct3_write_bytes(DCT3Core* core, uint32_t addr, const void* data, size_t len);
void     dct3_write32(DCT3Core* core, uint32_t addr, uint32_t value);
void     dct3_write16(DCT3Core* core, uint32_t addr, uint16_t value);
uint32_t dct3_read32(DCT3Core* core, uint32_t addr);
// Repair the MCU flash-region checksum after a file-level firmware patch so the
// boot integrity check passes (else reset reason 4). No-op on an unpatched image.
// Returns 1 if it repaired a mismatch, 0 otherwise.
int dct3_fix_mcu_checksum(DCT3Core* core);

// Execution.
void     dct3_step(DCT3Core* core);        // execute one instruction
void     dct3_run(DCT3Core* core, int n);  // execute n instructions

/* Keep the original MCU clocks and DSP/interrupt sample at each Thumb
 * instruction. Derive the loop and RAM operand from the live code. */
typedef struct {
    uint32_t spin;
    uint32_t gate; /* physical RAM index of the byte read by the loop */
    unsigned value_register;
    uint16_t ops[4];
} Dct3ThumbWait;

static inline unsigned dct3_thumb_wait_phase(uint16_t opcode)
{
    if ((opcode & 0xf800u) == 0x7800u)  /* LDRB Rd, [Rn, #imm5] */
        return 0u;
    if ((opcode & 0xf8ffu) == 0x2800u)  /* CMP Rd, #0 */
        return 2u;
    if ((opcode & 0xff00u) == 0xd000u)  /* BEQ exit */
        return 4u;
    if (opcode == 0xe7fbu)              /* B back three instructions */
        return 6u;
    return 8u;
}

bool dct3_thumb_wait_decode(DCT3Core *core, unsigned phase, Dct3ThumbWait *wait);

// Phase 2 bring-up helpers.
void dct3_set_io_hooks(DCT3Core* core, void* ctx, uint32_t lo, uint32_t hi,
                       dct3_io_read_fn read, dct3_io_write_fn write);
// Set the device-owned second range (e.g. flash). Uses the same io_read/io_write.
void dct3_set_io_range2(DCT3Core* core, uint32_t lo, uint32_t hi);
void dct3_set_io2_fetch_hook(DCT3Core* core, void* ctx, dct3_io2_fetch_fn fetch);
/* Cold mode/lifecycle change; does not discard already prefetched words. */
void dct3_refresh_io2_fetch(DCT3Core* core);
// Select the data handlers between instructions, outside any active access.
// A non-NULL callback observes stores and optionally loads. NULL restores
// the plain handlers. Always use this setter to change the subscription.
void dct3_set_mem_trace(DCT3Core* core, void* ctx,
                        void (*cb)(void*, uint32_t, uint32_t, int, uint32_t, uint32_t, int),
                        int reads);
// Install an exact page before reset. NULL, 0 restores the built-in program.
// A live mapping cannot change underneath an executing CPU.
bool dct3_set_arm_boot_rom(DCT3Core* core, const uint8_t* page, size_t size);
// The standard handset entry starts in the on-chip bootstrap.
// Other entry points retain the direct ARM branch used by diagnostics.
void dct3_boot_at(DCT3Core* core, uint32_t entry);
// Rebind the vector overlay without disturbing an already prefetched pipeline.
void dct3_map_arm_boot_rom(DCT3Core* core, bool mapped);

// Register / status helpers (gpr index 0..15; r15 == PC).
static inline uint32_t dct3_reg(const DCT3Core* core, int i) { return (uint32_t)core->cpu.gprs[i]; }
static inline uint32_t dct3_cpsr(const DCT3Core* core) { return (uint32_t)core->cpu.cpsr.packed; }
static inline int      dct3_mode(const DCT3Core* core) { return core->cpu.privilegeMode; }

// Force PC + CPSR — the resume primitive used to recover from a firmware-self-reset
// (mad2's reset-reason discriminator). `cpsr` encodes
// privilege mode (low 5 bits) and Thumb (bit5 .t) of the resume context. ARM/Thumb is
// switched correctly and the prefetch pipeline is refilled, so execution continues at
// `pc` exactly as if the exception or panic never happened.
//
// `pc` may have bit0 set to request Thumb (a function-pointer / saved-LR convention);
// if `cpsr.t` is already set bit0 is ignored. The PC is masked to the instruction width.
// If `sp` is non-zero, it's written to gprs[13] of the resume mode AFTER the CPSR/mode
// switch — used by multi-frame stack-pop recovery to skip teardown fns. Pass 0 to keep
// the current SP (the common case for plain exception-return).
void dct3_core_force_pc_cpsr(DCT3Core* core, uint32_t pc, uint32_t cpsr, uint32_t sp);

#endif // DCT3_CORE_H
