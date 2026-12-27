#ifndef C54_H
#define C54_H

#include <stdint.h>

/* TI SPRU131G, section 4.1. Architectural fields only. */
enum {
    C54_DP = 0x01ff, C54_OVB = 1u << 9, C54_OVA = 1u << 10,
    C54_C = 1u << 11, C54_TC = 1u << 12, C54_ARP = 7u << 13
};

enum {
    C54_ASM = 31, C54_CMPT = 1u << 5, C54_FRCT = 1u << 6,
    C54_C16 = 1u << 7, C54_SXM = 1u << 8, C54_OVM = 1u << 9,
    C54_INTM = 1u << 11, C54_HM = 1u << 12, C54_XF = 1u << 13,
    C54_CPL = 1u << 14, C54_BRAF = 1u << 15
};

enum {
    C54_SST = 1, C54_SMUL = 2, C54_CLKOFF = 4, C54_DROM = 8,
    C54_AVIS = 16, C54_OVLY = 32, C54_MP_MC = 64, C54_IPTR = 0xff80
};

typedef struct C54 C54;

/* A contiguous program window, in 23-bit word addresses.
 * Both the map and its backing are borrowed from the chip. */

typedef struct {
    const uint16_t *words;
    uint32_t count, first;
} C54Fetch;

typedef struct {
    C54Fetch fetch;
    void *context;
    /* On a miss the chip can replace fetch with the addressed window. */
    void (*map_fetch)(void *, uint32_t);
    uint16_t (*read_program)(void *, C54 *, uint32_t);
    void (*write_program)(void *, C54 *, uint32_t, uint16_t);
    /* Page pointers address word zero of each 256-word block. Null pages
     * use the chip handler. The default slow path provides CPU registers
     * and open data. Chips can route CPU addresses via mmr.h. */
    const uint16_t *read[256];
    uint16_t *write[256];
    uint16_t (*read_data)(void *, C54 *, uint16_t);
    /* Optional slow-page endpoint for the final scalar pipeline read. */
    uint16_t (*read_final)(void *, C54 *, uint16_t);
    void (*write_data)(void *, C54 *, uint16_t, uint16_t);
    uint16_t (*read_io)(void *, C54 *, uint16_t);
    void (*write_io)(void *, C54 *, uint16_t, uint16_t);
    /* A posted transfer can prevent the next I/O operation from issuing. */
    uint64_t io_read_at, io_write_at;
    uint16_t open_data, open_io;
    /* Optional 16-entry line-to-vector map. The default is vectors 16..31.
     * A chip may defer acceptance while a latched request propagates. */
    const uint8_t *vectors;
    uint16_t deferred;
    /* Let clock owners gate peripherals exactly at IDLE 2/3 retirement. */
    uint8_t stop_on_deep_idle;
} C54Bus;

/* The XC access phase precedes issue by two clocks. CMPS reads one
 * clock early. The time tag is one past the cycle, with zero invalid. */
typedef struct {
    int64_t acc[2];
    uint64_t tag;
    uint16_t st0;
    uint8_t bio;
} C54Sample;

struct C54 {
    int64_t acc[2];             /* signed 40-bit A and B */
    uint16_t ar[8];
    uint16_t pc, xpc, sp, t, trn, bk, st0, st1, pmst;
    uint16_t imr, ifr, brc, rsa, rea;
    uint32_t par;
    uint32_t repeat;            /* remaining issues, including the next one */
    uint16_t repeat_word, repeat_literal;
    uint8_t repeat_cached, bio;
    uint16_t target, rtn;
    uint8_t target_page, delay, xc;
    uint8_t idle, nmi, entering, intm_guard;
    uint8_t io_wait;
    uint32_t remaining;         /* clocks owed by an already issued instruction */
    uint64_t cycles, retired;
    uint64_t limit;             /* current grant only, set at run entry */
    const C54Bus *bus;
    C54Sample history[2];
    uint16_t direct_sp;        /* SP sampled at the most recent issue */
};

typedef enum {
    C54_STOP_DEADLINE,
    C54_STOP_EVENT,
    C54_STOP_UNMAPPED,
    C54_STOP_UNSUPPORTED
} C54Stop;

/* Reset only the CPU. The chip supplies the entry point and register defaults. */
void c54_reset(C54 *cpu, const C54Bus *bus, uint16_t pc);

/* Signal at a scheduling boundary. Device callbacks during an instruction
 * latch IFR directly and let the next instruction boundary arbitrate. */
void c54_interrupt(C54 *cpu, uint16_t lines);
void c54_nmi(C54 *cpu);
void c54_stall(C54 *cpu, uint64_t clocks);

/* True while a side-effect-free memory poll will repeat. The caller
 * must bound any grant by the first event that could change its inputs.
 * Inspecting a poll has no bus effects and returns false on a map miss. */
int c54_in_stable_poll(const C54 *cpu);

/* Run up to, but never issue at, an absolute DSP clock. An unsuccessful
 * fetch or decode leaves the PC at the unissued instruction. */
C54Stop c54_run_until(C54 *cpu, uint64_t deadline);

/* Finish an instruction that straddles the requested limit. */
C54Stop c54_run_to_boundary(C54 *cpu, uint64_t deadline);
C54Stop c54_step(C54 *cpu);

/* A device may add wait states or shorten the current grant synchronously
 * in its bus callback. The CPU's PC and cycles still denote the issue. */
static inline void c54_wait(C54 *cpu, uint16_t clocks)
{
    cpu->remaining += clocks;
}

static inline void c54_end_grant(C54 *cpu, uint64_t clock)
{
    if (clock < cpu->limit)
        cpu->limit = clock > cpu->cycles ? clock : cpu->cycles;
}

#endif
