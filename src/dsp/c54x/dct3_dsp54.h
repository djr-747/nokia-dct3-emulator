/* dct3_dsp54 — integration contract for the DCT3 (MAD2/MAD2) DSP core.
 *
 * Wraps the lifted TMS320C54x interpreter + the Nokia HPI/port bridge behind a
 * small API that the platform model (mad2) drives. This is the surface the
 * co-simulation is built on:
 *
 *   mad2 per-step tick:        dsp54_step(d, n)
 *   MCU reads DSP shared RAM:  dsp54_hpi_read(d, mcu_addr)
 *   MCU writes DSP shared RAM: dsp54_hpi_write(d, mcu_addr, val)
 *   MCU pulses DSPINT:         dsp54_host_interrupt(d, vec)
 *
 * Empirically correlated HPI window: the MCU accesses DSP data words
 * 0x0800..0x0FFF through MCU 0x10000..0x10FFF, i.e.
 * MCU_addr = 0x10000 + 2*(DSP_word-0x0800).  No exact MAD2/LEAD HPI
 * programmer documentation is available; this is the currently observed
 * host-address/DSP-address correlation, not a claim about every address
 * decoded by silicon or independent proof of the physical aperture.
 * (Mailbox: cobba=0x0870/0x100E0,
 * req=0x0871/0x100E2, reply=0x0872/0x100E4,
 * mbox0=0x087F/0x100FE, mbox1=0x0880/0x10100,
 * boot_status=0x802/0x10004.)
 *
 * The I/O-port mailbox (PORTR/PORTW ports 1/2/3, used by the host-command ISR
 * 0x35B9) is routed through the port callbacks — the host side decides how those
 * alias onto the MCU shared RAM (still being pinned in co-sim).
 */
#ifndef DCT3_DSP54_H
#define DCT3_DSP54_H

#include <stdint.h>
#include <stddef.h>

#include "dsp/host/dsp54_drom_contract.h"
#include "calypso_c54x_irq_contract.h"

typedef struct Dsp54 Dsp54;

/* Optional hosted tape event sink. The event carrier is owned by the
 * hosted ti-c54x formatter; this forward declaration keeps the native DSP
 * API independent of its file/CLI adapter. */
struct ti_c54x_tape_event;
typedef void (*Dsp54TapeSink)(void *opaque,
                              const struct ti_c54x_tape_event *event);

/* Address-level DSP data-store observer.  The core supplies the logical
 * address plus old/new 16-bit words after each CPU store; the bridge or a
 * peripheral model decides whether that address belongs to its contract. */
typedef void (*Dsp54DataWriteCb)(void *opaque, uint16_t addr,
                                 uint16_t old_val, uint16_t new_val);

/* Create from a flat big-endian C54x program image (e.g. dsp_full.bin).
 * Performs reset (PMST=0xFFA8) and sets PC to the real reset entry 0x0F00. */
Dsp54 *dsp54_create(const uint8_t *image, size_t nbytes);
/* Selected-image lifecycle bypasses the standalone env-selected DROM preload. */
Dsp54 *dsp54_create_selected(const uint8_t *image, size_t nbytes);
void   dsp54_destroy(Dsp54 *d);

/* Advance the DSP by n instructions (returns #executed). */
int    dsp54_step(Dsp54 *d, int n_insns);
/* Enable the on-chip timer (TIM/PRD counting + TINT vec 19) — the run-mode RTOS-tick heartbeat. */
void   dsp54_set_timer(Dsp54 *d, int on);
/* Register a 0x10000-entry per-instruction PC histogram (NULL=off). Reliable at any DSP:MCU ratio. */
void   dsp54_set_pc_histogram(Dsp54 *d, uint32_t *h);

/* Cumulative count of DSP->host HINT doorbell pulses (BSCR 0x29 bit3 rising edge). The MCU
 * side latches IRQ4 (DSP mailbox handler 0x2BCEF0) when this advances. See mad2_dsp_c54x. */
unsigned long long dsp54_hint_edges(const Dsp54 *d);

/* Read the on-chip serial-port control register.  This is a typed peripheral
 * observation, not a DSP-DARAM peek: port 0 is SPC0/data[0x22], port 1 is
 * SPC1/data[0x32].  RRST/XRST are bits 7/6 per the C54x SPC contract. */
uint16_t dsp54_serial_control(const Dsp54 *d, unsigned port);
int      dsp54_serial_rx_enabled(const Dsp54 *d, unsigned port);
uint16_t dsp54_serial_rx_word(const Dsp54 *d, unsigned port);
uint16_t dsp54_serial_tx_word(const Dsp54 *d, unsigned port);
void     dsp54_serial_receive_word(Dsp54 *d, unsigned port, uint16_t word);

/* Conditional halt on a DSP PC: freeze the run loop BEFORE executing (PC&0xFFFF)==pc for the
 * `after`-th time. dsp54_halted() returns nonzero once frozen. pc=0xFFFF + after=0 disables. */
void dsp54_set_halt(Dsp54 *d, uint16_t pc, uint32_t after);
void dsp54_set_halt_sp(Dsp54 *d, uint16_t floor);   /* freeze when SP drops below floor (over-pop) */
int  dsp54_halted(const Dsp54 *d);

/* Dump the full live DSP memory map (BE words) + regs to <prefix>.{prog,api,data,regs} for
 * offline disassembly (tools/dsp/disasm_dump.py). Returns 0 on success. */
int  dsp54_dump_full(const Dsp54 *d, const char *prefix);

/* Load a DSP code block (flat BE words) into program memory at word addr `dest`. */
void   dsp54_load_block(Dsp54 *d, uint16_t dest, const uint8_t *bytes, size_t nbytes);

/* HPI shared-RAM window access from the MCU side (mcu_addr in 0x10000..0x10FFF). */
uint16_t dsp54_hpi_read (Dsp54 *d, uint32_t mcu_addr);
void     dsp54_hpi_write(Dsp54 *d, uint32_t mcu_addr, uint16_t val);
/* Write ORIGIN (call-site flag): only an ASYNCHRONOUS host access can
 * conflict with the DSP (SPRS039C HPI SAM). A write the DSP performs
 * itself — synchronously inside its own instruction (PORTW mailbox
 * landings + ack-clears in dsp54_bridge_ports.c) — is same-clock-domain
 * by construction and can never async-conflict, so it must not record
 * a stall. dsp54_hpi_write() is ORIGIN_HOST (stamp-iff-collision, the
 * historic behavior for MCU firmware + every non-annotated caller);
 * model-internal same-domain sites pass ORIGIN_DSP explicitly. The
 * store itself is bit-identical for both origins (single api_ram
 * cell); only the resolve-time stall record differs. */
#define DSP54_HPI_ORIGIN_HOST 0
#define DSP54_HPI_ORIGIN_DSP  1
void     dsp54_hpi_write_origin(Dsp54 *d, uint32_t mcu_addr, uint16_t val,
                                int origin);

/* HPI conflict-stall (doc-derived, NOT a knob — the count is exact, not tunable).
 * TI SPRS039C (TMS320C54x datasheet), "host-port interface" section, HPI modes:
 * "The HPI has two modes of operation, shared-access mode (SAM) and host-only
 *  mode (HOM). In SAM, the normal mode of operation, both the DSP device and
 *  the host can access HPI memory. In this mode, asynchronous host accesses are
 *  resynchronized internally and, in case of conflict, the host has access
 *  priority and the DSP device waits one cycle."
 * EXACT TRUE-only detector (default ON, lean+diag — HW truth, no knob): an
 * in-window host write while the DSP is an active contender (running, not
 * IDLE) is STAMPED with the DSP-cycle boundary B it lands on (insn_count);
 * dsp54_hpi_observe_slice_end(), called once per bridge tick after the DSP
 * slice, resolves each stamp against the DSP-side HPI-RAM touch ring and
 * records exactly 1 DSP wait cycle iff TRUE (DSP touched HPI RAM during
 * insn B-1 or B — the resynchronized host access can only coincide with a
 * DSP cycle adjacent to its landing boundary). The host write itself
 * completes immediately with bit-identical value/routing (host priority).
 * Resolution is retrospective, so a TRUE stall debits from the NEXT tick's
 * DSP slice (lag <= 1 tick, ~3.5 DSP insns — the tick budget debits via
 * dsp54_hpi_take_stall at the tick.c slice site; remainder carries).
 * Unproven stamps (unknown/evicted ring window, still-pending at end of
 * run) record NOTHING — fail-closed toward no stall. HOM corollary from
 * the same section (host may access HPI RAM while the DSP is in IDLE2/
 * reset): with no DSP contender there is no conflict — writes while IDLE
 * record nothing, and pending cycles are dropped while the DSP is held.
 * READS are deliberately uncounted: genuine MCU reads are ~6 per 3M steps
 * (rom4boot L3) while dsp54_hpi_read's live callers are overwhelmingly
 * bridge-internal sampling (cmdlevel, ring snapshot) plus tracer re-reads
 * — none of which are HPI bus cycles — so counting reads would inject
 * phantom stalls (e.g. a 256-read diag sweep). The retired SUPERSET rule
 * (stall on every in-window contender write: 16x/1279x overcount) survives
 * only as the alongside side-counter dsp54_hpi_obs_sup_recorded, for
 * exact-vs-superset proof. */
uint64_t dsp54_hpi_conflicts_total(const Dsp54 *d); /* exact TRUE stalls applied, cumulative */
uint64_t dsp54_hpi_stall_pending(const Dsp54 *d);   /* recorded, not yet debited */
int      dsp54_hpi_take_stall(Dsp54 *d, int budget);/* debit vs one slice: returns cycles applied (<= budget, >= 0) */
void     dsp54_hpi_drop_stall(Dsp54 *d);            /* HOM: discard pending (DSP held, no contender) */

/* HPI conflict OBSERVER (default ON — it IS the exact detector's
 * stamp/resolve pipeline now; counters/buffers only, never memory or
 * registers).  Each in-window host write is stamped with the DSP-cycle
 * boundary B it lands on (insn_count, strictly between DSP insns B-1
 * and B) and the DSP core records every DATA-space access to
 * HPI-shared words (c54x_hpi_observe_enable);
 * dsp54_hpi_observe_slice_end(), called once per bridge tick after the
 * DSP slice, declares a TRUE conflict iff the DSP touched HPI RAM
 * during insn B-1 or insn B — and records exactly 1 DSP wait cycle for
 * it (see the stall section above).  Rule provenance: TI SPRS039C HPI
 * shared-access mode — "in case of conflict, the host has access
 * priority and the DSP device waits one cycle" — a conflict is a host
 * HPI access + DSP HPI-memory access in the same DSP cycle, and the
 * resynchronized host access can only coincide with a DSP cycle
 * adjacent to its landing boundary.  Timing distribution: TRUE +
 * superset counts are attributed to 256 host-cycle buckets (bucket =
 * host_cycle>>shift, saturating; attribution lag <= 1 tick;
 * DSP54_HPI_OBS_SHIFT overrides the shift, default 17).
 * DSP54_HPI_OBSERVE=1 (bridge lifecycle) keeps its call sites: the
 * enable(1) is a harmless init-time re-arm (counters still zero) and
 * the autoreport registers the exact end-of-run stderr summary.  No
 * knob disables the exact pipeline in production; dsp54_hpi_observe_
 * enable(d, 0) exists for unit-test OFF pins only. */
#define DSP54_HPI_OBS_NBUCKETS 256u
#define DSP54_HPI_OBS_BUCKET_SHIFT 17u   /* 131072 host steps/bucket: 33.5M covered */
void     dsp54_hpi_observe_enable(Dsp54 *d, int on); /* arm/disarm; 0->1 resets counters+core ring, redundant calls no-op */
void     dsp54_hpi_reporting_enable(Dsp54 *d, int on); /* W4: reporting subscription (counters/buckets/atexit); record path unaffected */
void     dsp54_hpi_observe_slice_end(Dsp54 *d, uint64_t host_cycle); /* resolve + bucketize */
void     dsp54_hpi_observe_drop(Dsp54 *d);           /* HOM analog: discard stamped, count as discarded */
void     dsp54_hpi_observe_autoreport(Dsp54 *d);     /* prod only: exact atexit summary to stderr */
uint64_t dsp54_hpi_obs_true_total(const Dsp54 *d);   /* resolved TRUE same-cycle conflicts */
uint64_t dsp54_hpi_obs_true_prev(const Dsp54 *d);    /* ...with the B-1 neighbor touching */
uint64_t dsp54_hpi_obs_true_next(const Dsp54 *d);    /* ...with the B neighbor touching */
uint64_t dsp54_hpi_obs_true_host(const Dsp54 *d);    /* ...from HOST-origin stamps (origin-exact: the stalls) */
uint64_t dsp54_hpi_obs_true_internal(const Dsp54 *d);/* ...from DSP-origin stamps (same-domain: counted, never stalled) */
uint64_t dsp54_hpi_obs_nonconf(const Dsp54 *d);      /* resolved, neither neighbor touched */
uint64_t dsp54_hpi_obs_pending(const Dsp54 *d);      /* stamped, awaiting the B neighbor */
uint64_t dsp54_hpi_obs_unknown(const Dsp54 *d);      /* resolved against an evicted ring window */
uint64_t dsp54_hpi_obs_dropped(const Dsp54 *d);      /* stamped while the pending queue was full */
uint64_t dsp54_hpi_obs_discarded(const Dsp54 *d);    /* dropped while held (HOM analog) */
uint64_t dsp54_hpi_obs_sup_recorded(const Dsp54 *d); /* superset record events (write-time) */
uint64_t dsp54_hpi_obs_touches(const Dsp54 *d);      /* DSP-side HPI-RAM accesses recorded */
uint64_t dsp54_hpi_obs_touch_cycles(const Dsp54 *d); /* distinct DSP cycles with >=1 touch */
uint64_t dsp54_hpi_obs_true_bucket(const Dsp54 *d, unsigned i);
uint64_t dsp54_hpi_obs_sup_bucket(const Dsp54 *d, unsigned i);

/* Typed DSP-side view of the empirically correlated host-address range.
 * These helpers reject every address outside 0x0800..0x0FFF; the larger
 * api_ram allocation does not by itself prove that 0x1000+ is host-visible. */
int dsp54_hpi_shared_dsp_addr(uint16_t dsp_addr);
int dsp54_hpi_shared_read(const Dsp54 *d, uint16_t dsp_addr, uint16_t *out);

/* Pulse an input using guest vector placement. vec = C54x interrupt #. */
void   dsp54_host_interrupt(Dsp54 *d, int vec);
/* Concrete hardware input using the live firmware vector placement. */
void dsp54_host_interrupt_native(Dsp54 *d, int vec);
/* Native hardware evidence path: preserves firmware PMST/vector placement. */
void dsp54_host_interrupt_evidence(Dsp54 *d, int vec,
                                   C54xIrqEdgeEvidence evidence);
/* Enable the IMR source selected by vec. Used when an external MAD timing
 * source remains armed across a DSP service-mode mask rewrite. */
void   dsp54_interrupt_unmask(Dsp54 *d, int vec);
/* True while this source is pending or the CPU is already servicing an interrupt. */
int    dsp54_interrupt_busy(const Dsp54 *d, int vec);
/* Withdraw a level-triggered external interrupt request. */
void   dsp54_interrupt_clear(Dsp54 *d, int vec);

/* DIAGNOSTIC: force the DSP program counter (e.g. jump into the superloop head 0x3000 to
 * A/B whether the frame chain runs once reached — not a faithful path; bring-up probe only). */
void   dsp54_set_pc(Dsp54 *d, uint16_t pc);
void   dsp54_cold_release(Dsp54 *d, uint16_t pc);
/* Warm boot: faithful C54x register/status reset (PC=0xFF80, INTM=1, OVLY=1, ...) PRESERVING DARAM
 * [0x80,0x2800). Used for the MCU's post-upload reset cycle so the verified code survives. */
void   dsp54_warm_reset(Dsp54 *d, uint16_t pc);
void   dsp54_set_ovly_unified(Dsp54 *d, int on);
/* Per-mask OVLY program-window end (window [0x80, end); 0 = legacy 0x2800).
 * Wired from the model profile at DSP create (model_dsp_ovly_end): 5110/ROM4
 * keeps 0x2800, 8210/ROM6 uses 0x2000. Program-space routing only. */
void   dsp54_set_ovly_end(Dsp54 *d, uint16_t end);
/* C542-class single-page mode (fetch ignores XPC; far CALLs push PC-only).
 * Wired from the model profile at DSP create (model_dsp_c542): ROM6 sets it,
 * ROM4 leaves it off (legacy banked behavior). */
void   dsp54_set_c542(Dsp54 *d, int on);
/* Cold image geometry: enable the recovered second program page. */
void   dsp54_set_program_page1(Dsp54 *d, int on);
/* Legacy DSP data-ROM dump (ROM4 mask). dsp54_create loads this when
 * DSP54_DROM and DSP54_NODROM are both unset. The selected-image lifecycle
 * replaces it with the catalog DROM after validating that image. */
#define DSP54_DROM_DEFAULT "re/dsp-5110/raw/dsp_drom.txt"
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
 * applied from this owned value after create. It never reopens its source. */
typedef struct Dsp54StagedDrom {
    uint16_t address_base;
    uint32_t address_words;
    uint16_t *values;
} Dsp54StagedDrom;

Dsp54DromLoadResult dsp54_stage_drom(const char *path,
                                     Dsp54DromGeometry geometry,
                                     const char *expected_sha1,
                                     Dsp54StagedDrom *staged);
int dsp54_apply_staged_drom(Dsp54 *d, const Dsp54StagedDrom *staged);
void dsp54_staged_drom_free(Dsp54StagedDrom *staged);

/* Validate a DROM dump without mutating a core.  A valid file must contain
 * exactly one 16-bit value for every address in geometry, with no malformed,
 * duplicate, or out-of-range records. */
Dsp54DromLoadResult dsp54_validate_drom(const char *path,
                                        Dsp54DromGeometry geometry);

/* Load a validated DROM atomically into data space [0xB000+].  On failure,
 * no data word is changed and the structured error identifies the reason. */
Dsp54DromLoadResult dsp54_load_drom_checked(Dsp54 *d, const char *path,
                                            Dsp54DromGeometry geometry);

/* Legacy best-effort loader retained for standalone diagnostic callers. The
 * lifecycle path uses dsp54_validate_drom()/dsp54_load_drom_checked() and
 * therefore never treats a partial table as a selected image. */
unsigned long dsp54_load_drom(Dsp54 *d, const char *path);
/* Standalone compatibility DROM selection. An explicit DSP54_DROM always
 * wins, and DSP54_NODROM disables every load; the production lifecycle uses
 * the selected image catalog directly. */
void   dsp54_select_model_drom(Dsp54 *d, const char *model_path);
void   dsp54_set_data_write_cb(Dsp54 *d, Dsp54DataWriteCb cb, void *opaque);
/* Install an optional caller-owned 65536-bit data-store admission bitmap
 * (1024 uint64_t words).  NULL restores callback-on-every-store semantics. */
void   dsp54_set_data_write_interest(Dsp54 *d, const uint64_t *bitmap);
/* Core-image snapshot to/from a file (Unit 10 envelope transport). */
int dsp54_core_snapshot_save(Dsp54 *d, const char *path);
int dsp54_core_snapshot_load(Dsp54 *d, const char *path);

#ifdef DSP54_TEST_HOOKS
void   dsp54_test_data_store(Dsp54 *d, uint16_t addr, uint16_t val);
int    dsp54_test_snapshot_roundtrip(Dsp54 *d, const char *path);
#endif

/* Host-side I/O-port mailbox callbacks (PORTR/PORTW, PA < 0x100). The host
 * provides the command on read and consumes the reply on write. */
void dsp54_set_port_io(Dsp54 *d,
                       uint16_t (*port_read)(void *opaque, uint16_t pa),
                       void     (*port_write)(void *opaque, uint16_t pa, uint16_t val),
                       void *opaque);
/* PC-aware counterpart for adapters that need the exact C54x PORTW
 * instruction address. The legacy setter above keeps its original callback
 * signature and behavior for existing callers. */
void dsp54_set_port_io_with_pc(
                       Dsp54 *d,
                       uint16_t (*port_read)(void *opaque, uint16_t pa),
                       void (*port_write)(void *opaque, uint16_t pa,
                                          uint16_t val, uint16_t pc),
                       void *opaque);
/* Read the live host opaque token without exposing the C54x core layout.
 * Native diagnostics use this to recover a caller-owned port sidecar; the
 * token is never copied into a machine snapshot. */
void *dsp54_port_opaque(const Dsp54 *d);

/* Bind the optional structured tape sink. Returns nonzero when the sink was
 * armed; a NULL sink, DSP, or already-armed recorder leaves it inert. The
 * host edge owns formatting and output policy. */
int  dsp54_tape_attach(Dsp54 *d, Dsp54TapeSink sink, void *opaque,
                       uint64_t bus_cap);
void dsp54_tape_close(void);

/* Diagnostic peek at the DSP core state (for co-sim bring-up — where is the DSP parked,
 * is INT2 unmasked, is it IDLE). Read-only snapshot. */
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

/* Poke a word into the shared API-RAM window at offset woff (= MCU word index). */
void dsp54_api_poke(Dsp54 *d, uint16_t woff, uint16_t val);

/* Poke a word into DSP DARAM data space (fetch store); mirrors into api_ram for [0x800,0x2800)
 * so fetch and data-read views stay coherent. Used to scatter uploaded code blocks to dest. */
void dsp54_data_poke(Dsp54 *d, uint16_t addr, uint16_t val);

/* Live core instruction counter (NULL-safe, 0 when no core). Time base for
 * the pa4 measurement-engine dwell, which is a few DSP instructions — far
 * below the scheduler's per-tick dsp_steps granularity. */
uint32_t dsp54_insn_count(const Dsp54 *d);

/* Dump live DSP memory (BE words) for offline disassembly. */
void dsp54_dump_mem(const Dsp54 *d, const char *prog_path, const char *data_path,
                    uint32_t data_words);

/* Save the DSP core state for standalone replay. Returns 0 on success. */
int dsp54_snapshot(const Dsp54 *d, const char *path);

/* Resolve the co-simulation default and an explicit environment override. */
int dsp54_faithful(const char *name);

/* TEST-ONLY INT2-matrix gate (see dct3_dsp54.c). */
int dsp54_cmdlevel_dspedge_only(void);

/* TEST-ONLY bit1-latch model gates (see dct3_dsp54.c). */
int dsp54_bit1latch_mode(void);
int dsp54_p2clrbit1(void);
int dsp54_pulsesafe(void);
int dsp54_p1clrbit1(void);

#endif /* DCT3_DSP54_H */
