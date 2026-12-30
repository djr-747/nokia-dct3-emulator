/* Handset interface to the MAD2 DSP. The board owns the ROM selection,
 * reset line, shared RAM endpoints and the clock conversion. */
#ifndef DCT3_DSP54_H
#define DCT3_DSP54_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "dsp/host/dsp54_drom_contract.h"
#include "dsp54_bridge_requests.h"

typedef struct Dsp54 Dsp54;

/* A board endpoint can subscribe to selected DSP RAM stores. */
typedef void (*Dsp54DataWriteCb)(void *opaque, uint16_t addr,
                                 uint16_t old_val, uint16_t new_val);

void   dsp54_destroy(Dsp54 *d);

/* Grants count DSP clocks and return retired instructions. A clocked
 * device also yields at the PLL mux edge so the host can convert the
 * remainder of its MCU grant. */
int    dsp54_step_cycles(Dsp54 *d, int clocks);
/* The port callback may shorten the grant by writing the absolute DSP
 * clock into port_deadline, initially zero. Returns the retirement count. */
int    dsp54_step_cycles_until_port_deadline(Dsp54 *d, int clocks,
                                             const uint64_t *port_deadline);
void   dsp54_stall_cycles(Dsp54 *d, int clocks);
uint64_t dsp54_elapsed_cycles(const Dsp54 *d);
typedef struct {
    uint64_t elapsed;
    uint64_t edge;  /* Clock mux boundary in absolute DSP clocks. */
    unsigned pll_rate;
    bool enabled;
} Dsp54ClockState;

Dsp54ClockState dsp54_clock_state(const Dsp54 *d);
bool dsp54_clock_edge_due(const Dsp54 *d);

/* A threaded grant may temporarily route port I/O through its own deadline
 * service. Restore the returned hooks before releasing the DSP owner. */
typedef struct {
    uint16_t (*read)(void *opaque, uint16_t port, uint16_t pc);
    void (*write)(void *opaque, uint16_t port, uint16_t value, uint16_t pc);
    void *opaque;
} Dsp54GrantPortHooks;

Dsp54GrantPortHooks dsp54_exchange_grant_port_hooks(Dsp54 *d,
                                                   Dsp54GrantPortHooks hooks);

void   dsp54_enable_mad2_clock(Dsp54 *d);
int  dsp54_halted(const Dsp54 *d);

/* DSPIF reports the current HINT level. Only rising edges set IRQ4. */
int dsp54_hint_asserted(const Dsp54 *d);
unsigned long long dsp54_hint_edges(const Dsp54 *d);

uint16_t dsp54_serial_control(const Dsp54 *d, unsigned port);
int dsp54_bsp0_8bit(const Dsp54 *d);
int      dsp54_serial_rx_enabled(const Dsp54 *d, unsigned port);
uint16_t dsp54_serial_rx_word(const Dsp54 *d, unsigned port);
uint16_t dsp54_serial_tx_word(const Dsp54 *d, unsigned port);
void     dsp54_serial_receive_word(Dsp54 *d, unsigned port, uint16_t word);

/* Empirically correlated on the handset, DSP words 0x0800..0x0FFF
 * share MCU bytes 0x10000..0x10FFF. No exact MAD2/LEAD HPI specification
 * establishes the physical extent of shared RAM outside this window.
 * Only asynchronous MCU writes contend with DSP accesses here. */
uint16_t dsp54_hpi_read (Dsp54 *d, uint32_t mcu_addr);
void     dsp54_hpi_write(Dsp54 *d, uint32_t mcu_addr, uint16_t val);
#define DSP54_HPI_ORIGIN_HOST 0
#define DSP54_HPI_ORIGIN_DSP  1
void     dsp54_hpi_write_origin(Dsp54 *d, uint32_t mcu_addr, uint16_t val,
                                int origin);

int dsp54_hpi_take_stall(Dsp54 *d, int budget);
void dsp54_hpi_drop_stall(Dsp54 *d);
int dsp54_hpi_shared_dsp_addr(uint16_t dsp_addr);
int dsp54_hpi_shared_read(const Dsp54 *d, uint16_t dsp_addr, uint16_t *out);

/* Pulse an input using guest vector placement. vec = C54x interrupt #. */
void   dsp54_host_interrupt(Dsp54 *d, int vec);
/* Concrete hardware input using the live firmware vector placement. */
void dsp54_host_interrupt_native(Dsp54 *d, int vec);
/* Native hardware evidence path: preserves firmware PMST/vector placement. */
void dsp54_host_interrupt_evidence(Dsp54 *d, int vec,
                                   Dsp54BridgeRequestEdge edge);
/* True while this source is pending or the CPU is already servicing an interrupt. */
int    dsp54_interrupt_busy(const Dsp54 *d, int vec);
/* Withdraw a level-triggered external interrupt request. */
void   dsp54_interrupt_clear(Dsp54 *d, int vec);

/* Restore power before the MCU can write a new loader. */
void dsp54_power_cycle(Dsp54 *d);
/* Both reset paths preserve the loader written by the MCU. */
void dsp54_cold_release(Dsp54 *d, uint16_t pc);
void dsp54_warm_reset(Dsp54 *d, uint16_t pc);

/* A selected DROM is a complete typed table, not a best-effort RAM overlay.
 * The address range is supplied by the selected image catalog entry. */
typedef struct Dsp54DromGeometry {
    uint16_t address_base;
    uint32_t address_words;
} Dsp54DromGeometry;

typedef struct Dsp54DromLoadResult {
    Dsp54DromLoadError error;
    uint32_t loaded_words;
} Dsp54DromLoadResult;

/* A selected DROM is parsed, hashed, and staged before core creation, then
 * copied into the device at creation. It never reopens its source. */
typedef struct Dsp54StagedDrom {
    uint16_t address_base;
    uint32_t address_words;
    uint16_t *values;
} Dsp54StagedDrom;

Dsp54DromLoadResult dsp54_stage_drom(const char *path,
                                     Dsp54DromGeometry geometry,
                                     const char *expected_sha1,
                                     Dsp54StagedDrom *staged);
void dsp54_staged_drom_free(Dsp54StagedDrom *staged);

/* Validate a DROM dump without mutating a core.  A valid file must contain
 * exactly one 16-bit value for every address in geometry, with no malformed,
 * duplicate, or out-of-range records. */
Dsp54DromLoadResult dsp54_validate_drom(const char *path,
                                        Dsp54DromGeometry geometry);

void   dsp54_set_data_write_cb(Dsp54 *d, Dsp54DataWriteCb cb, void *opaque);
/* Install an optional caller-owned 65536-bit data-store admission bitmap
 * (1024 uint64_t words).  NULL restores callback-on-every-store semantics. */
void   dsp54_set_data_write_interest(Dsp54 *d, const uint64_t *bitmap);

/* The issuing PC is available to the peripheral at PORTW time. */
void dsp54_set_port_io_with_pc(
                       Dsp54 *d,
                       uint16_t (*port_read)(void *opaque, uint16_t pa),
                       void (*port_write)(void *opaque, uint16_t pa,
                                          uint16_t val, uint16_t pc),
                       void *opaque);
void *dsp54_port_opaque(const Dsp54 *d);

typedef struct Dsp54Status {
    uint16_t pc;     /* current program counter */
    uint16_t imr;    /* interrupt mask register  */
    uint16_t ifr;    /* definite-one interrupt flags */
    uint16_t ifr_known; /* bit=1 iff corresponding IFR value is known */
    uint16_t st1;    /* status reg 1 (bit11 = INTM global mask) */
    uint16_t pmst;   /* PMST (bits 7-15 = IPTR interrupt-vector base / 0x80) */
    uint16_t sp;     /* stack pointer (data addr) — watch for runaway stack into DARAM */
    int      idle;   /* nonzero if the DSP is in IDLE (awaiting interrupt) */
    uint16_t ar[8];  /* AR0..AR7 (auxiliary/address registers) */
    uint16_t st0;    /* status reg 0 (bits 0-8 = DP data-page pointer) */
    uint32_t acc_a;  /* accumulator A (low 32 bits) */
    uint16_t xpc;    /* extended program counter (program-bank select; linear PC = xpc<<16 | pc) */
} Dsp54Status;
void dsp54_status(const Dsp54 *d, Dsp54Status *out);

/* Peek a live DSP data-memory word (full data space, beyond the HPI window). */
uint16_t dsp54_data_peek(const Dsp54 *d, uint16_t addr);

/* A board-side RAM update does not execute a DSP store. */
void dsp54_daram_set_bits(Dsp54 *d, uint16_t address, uint16_t bits);

/* Diagnostic retirement count. Device scheduling uses elapsed DSP clocks. */
uint32_t dsp54_insn_count(const Dsp54 *d);

/* Resolve the co-simulation default and an explicit environment override. */
int dsp54_faithful(const char *name);

#endif
