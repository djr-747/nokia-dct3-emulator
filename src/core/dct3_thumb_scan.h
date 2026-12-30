#ifndef DCT3_THUMB_SCAN_H
#define DCT3_THUMB_SCAN_H

#include "core/dct3_core.h"
#include <mgba/internal/arm/isa-inlines.h>

/* Group only taken turns on a flat two-clock fetch path. Both the
 * non-taken turn and a turn containing an event run in the interpreter.
 * Each table gives the cumulative clock at every instruction boundary. */
enum { THUMB_SCAN_STEPS = 5, THUMB_BYTE_SCAN_STEPS = 7 };
static const uint8_t thumb_scan_stamps[] = {2, 4, 6, 8, 13};
static const uint8_t thumb_byte_scan_stamps[] = {2, 5, 7, 9, 12, 14, 19};

typedef struct {
    uint32_t start;
    unsigned reg;
    unsigned turns;
    unsigned steps;
    const uint8_t *stamps;
    unsigned temp;
    uint8_t byte;
} Dct3ThumbScan;

/* MOV r8,r8 is a two-clock delay on the flat Thumb fetch path. It
 * leaves CPSR alone. Require a pair so an isolated NOP stays cheap. */
static inline bool dct3_thumb_nop_entry(const struct ARMCore *cpu)
{
    return cpu->prefetch[0] == 0x46c0u && cpu->prefetch[1] == 0x46c0u;
}

/* The caller checks the bus and scheduled events. Include space for
 * the final two prefetch words and reject stale or callback fetches. */
static inline unsigned dct3_thumb_nop_count(struct ARMCore *cpu, unsigned limit)
{
    const uint32_t start = (uint32_t)cpu->gprs[ARM_PC] - 2u;
    if (!dct3_thumb_nop_entry(cpu) || cpu->memory.fetchOverrideRead ||
        cpu->memory.activeSeqCycles16 != 1 || (start & 1u) ||
        start < 2u || start > DCT3_RAM_SIZE - 8u)
        return 0;
    const unsigned room = (DCT3_RAM_SIZE - start) / 2u - 2u;
    if (limit > room)
        limit = room;
    unsigned n = 0;
    while (n < limit && ARMFetch16(cpu, start + 2u * n) == 0x46c0u)
        ++n;
    return n >= 2u ? n : 0;
}

static inline void dct3_thumb_nop_retire(struct ARMCore *cpu, unsigned n)
{
    const uint32_t pc = (uint32_t)cpu->gprs[ARM_PC] + 2u * n;
    cpu->gprs[ARM_PC] = (int32_t)pc;
    cpu->prefetch[0] = ARMFetch16(cpu, pc - 2u);
    cpu->prefetch[1] = ARMFetch16(cpu, pc);
    cpu->cycles += 2u * n;
}

static inline bool dct3_thumb_scan_entry(const struct ARMCore *cpu)
{
    return (cpu->prefetch[0] & 0xffc0u) == 0x0840u &&
           (cpu->prefetch[1] & 0xffc0u) == 0x0400u;
}

static inline bool dct3_thumb_byte_scan_entry(const struct ARMCore *cpu)
{
    return (cpu->prefetch[0] & 0xf8ffu) == 0x3001u &&
           (cpu->prefetch[1] & 0xf800u) == 0x4800u;
}

/* LSR #1, zero-extend to 16 bits, TST, BNE back. */
static inline bool dct3_thumb_scan_decode(struct ARMCore *cpu, Dct3ThumbScan *scan)
{
    const uint32_t start = (uint32_t)cpu->gprs[ARM_PC] - 2u;
    if ((start & 1u) || start < 2u || start > DCT3_RAM_SIZE - 12u)
        return false;
    const unsigned reg = cpu->prefetch[0] & 7u;
    const unsigned pair = reg | (reg << 3);
    const uint16_t test = ARMFetch16(cpu, start + 6u);
    const unsigned mask = (test >> 3) & 7u;
    if (cpu->prefetch[0] != (0x0840u | pair) || cpu->prefetch[1] != (0x0400u | pair) ||
        ARMFetch16(cpu, start) != cpu->prefetch[0] ||
        ARMFetch16(cpu, start + 2u) != cpu->prefetch[1] ||
        ARMFetch16(cpu, start + 4u) != (0x0c00u | pair) ||
        (test & 0xffc7u) != (0x4200u | reg) || mask == reg ||
        ARMFetch16(cpu, start + 8u) != 0xd1fau)
        return false;

    uint32_t value = (uint16_t)((uint32_t)cpu->gprs[reg] >> 1);
    unsigned turns = 0;
    while (value & (uint32_t)cpu->gprs[mask]) {
        ++turns;
        value >>= 1;
    }
    *scan = (Dct3ThumbScan){
        .start = start, .reg = reg, .turns = turns,
        .steps = THUMB_SCAN_STEPS, .stamps = thumb_scan_stamps,
    };
    return turns != 0;
}

/* ADD #1, LDR limit, CMP, BCS out, LDRB, CMP #byte, BEQ back.
 * The caller verifies the device is returning plain array data. Restrict
 * instruction, literal and data reads to this same unaliased mapping.
 * Only the original one-clock data path has the load stamps above. */
static inline bool dct3_thumb_byte_scan_decode(DCT3Core *core, unsigned max_turns,
                                               Dct3ThumbScan *scan)
{
    struct ARMCore *cpu = &core->cpu;
    const uint32_t start = (uint32_t)cpu->gprs[ARM_PC] - 2u;
    const uint32_t lo = core->io2_lo, hi = core->io2_hi;
    /* Include both speculatively fetched halfwords after the branch. */
    const unsigned span = (THUMB_BYTE_SCAN_STEPS + 2u) * 2u;
    if (!dct3_thumb_byte_scan_entry(cpu) || core->timed_fetch ||
        lo < DCT3_ARM_SRAM_BASE || hi > DCT3_RAM_SIZE ||
        (start & 1u) || start < lo || start > DCT3_RAM_SIZE - span || start + span > hi)
        return false;
    const unsigned ptr = (cpu->prefetch[0] >> 8) & 7u;
    const unsigned tmp = (cpu->prefetch[1] >> 8) & 7u;
    const uint16_t cmp = ARMFetch16(cpu, start + 10u);
    if (ptr == tmp || ARMFetch16(cpu, start) != cpu->prefetch[0] ||
        ARMFetch16(cpu, start + 2u) != cpu->prefetch[1] ||
        ARMFetch16(cpu, start + 4u) != (0x4280u | tmp << 3 | ptr) ||
        (ARMFetch16(cpu, start + 6u) & 0xff00u) != 0xd200u ||
        ARMFetch16(cpu, start + 8u) != (0x7800u | ptr << 3 | tmp) ||
        (cmp >> 8) != (0x28u | tmp) || ARMFetch16(cpu, start + 12u) != 0xd0f8u)
        return false;
    const uint32_t literal = ((start + 6u) & ~3u) + (cpu->prefetch[1] & 255u) * 4u;
    if (literal + 4u > hi)
        return false;
    const uint32_t end = dct3_read32(core, literal);
    const uint32_t ptr_value = (uint32_t)cpu->gprs[ptr];
    if (ptr_value < lo || ptr_value >= end || end > hi)
        return false;
    const uint32_t next = ptr_value + 1u;
    if (max_turns > end - next)
        max_turns = end - next;
    const uint8_t byte = (uint8_t)cmp;
    unsigned turns = 0;
    while (turns < max_turns && core->ram[next + turns] == byte)
        ++turns;
    *scan = (Dct3ThumbScan){
        .start = start, .reg = ptr, .turns = turns, .temp = tmp, .byte = byte,
        .steps = THUMB_BYTE_SCAN_STEPS, .stamps = thumb_byte_scan_stamps,
    };
    return turns != 0;
}

/* The taken branch restores the same PC and prefetched pair. */
static inline void dct3_thumb_scan_retire(struct ARMCore *cpu, const Dct3ThumbScan *scan,
                                          unsigned turns)
{
    if (!turns)
        return;
    if (scan->steps == THUMB_BYTE_SCAN_STEPS) {
        /* The final CMP compared equal bytes. */
        cpu->gprs[scan->reg] += (int32_t)turns;
        cpu->gprs[scan->temp] = scan->byte;
        cpu->cpsr.flags = 0;
        cpu->cpsr.z = cpu->cpsr.c = 1;
    } else {
        /* LSR shifts out a zero, TST is positive and nonzero, V is untouched. */
        uint32_t value = (uint16_t)((uint32_t)cpu->gprs[scan->reg] >> 1);
        cpu->gprs[scan->reg] = (int32_t)(value >> (turns - 1u));
        cpu->cpsr.n = cpu->cpsr.z = cpu->cpsr.c = 0;
    }
    cpu->cycles += turns * scan->stamps[scan->steps - 1u];
}

#endif
