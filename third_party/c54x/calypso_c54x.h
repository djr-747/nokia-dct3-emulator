/*
 * calypso_c54x.h — TMS320C54x DSP emulator for Calypso
 *
 * Emulates the C54x DSP core found in the TI Calypso baseband chip.
 * Loads ROM dump, executes instructions, shares API RAM with ARM.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef CALYPSO_C54X_H
#define CALYPSO_C54X_H

#include <stdint.h>
#include <stdbool.h>

/* Memory sizes (in 16-bit words) */
#define C54X_PROG_SIZE   0x40000  /* 256K words program space */
#define C54X_DATA_SIZE   0x10000  /* 64K words data space */
#define C54X_IO_SIZE     0x10000  /* 64K words I/O space */

/* API RAM: shared between ARM and DSP */
#define C54X_API_BASE    0x0800   /* DSP data address of API RAM */
#define C54X_API_SIZE    0x2000   /* 8K words */

/* DSP start address (after boot) */
#define C54X_DSP_START   0x7000

#include "calypso_c54x_host_diag.h"

/* MMR addresses (data memory 0x00-0x1F) */
#define MMR_IMR   0x00
#define MMR_IFR   0x01
#define MMR_ST0   0x06
#define MMR_ST1   0x07
#define MMR_AL    0x08
#define MMR_AH    0x09
#define MMR_AG    0x0A
#define MMR_BL    0x0B
#define MMR_BH    0x0C
#define MMR_BG    0x0D
#define MMR_T     0x0E
#define MMR_TRN   0x0F
#define MMR_AR0   0x10
#define MMR_AR1   0x11
#define MMR_AR2   0x12
#define MMR_AR3   0x13
#define MMR_AR4   0x14
#define MMR_AR5   0x15
#define MMR_AR6   0x16
#define MMR_AR7   0x17
#define MMR_SP    0x18
#define MMR_BK    0x19
#define MMR_BRC   0x1A
#define MMR_RSA   0x1B
#define MMR_REA   0x1C
#define MMR_PMST  0x1D
#define MMR_XPC   0x1E

/* Timer registers (memory-mapped at 0x0024-0x0026) */
#define TIM_ADDR  0x0024   /* Timer counter */
#define PRD_ADDR  0x0025   /* Timer period */
#define TCR_ADDR  0x0026   /* Timer control */

/* TCR bit positions (TMS320C54x hardware spec) */
#define TCR_TDDR_MASK  0x000F   /* bits 3:0 — prescaler reload value */
#define TCR_TSS        (1 << 4) /* bit 4 — Timer Stop Status (1=stopped) */
#define TCR_TRB        (1 << 5) /* bit 5 — Timer Reload (write 1 reloads) */
#define TCR_PSC_SHIFT  6        /* bits 9:6 — prescale counter */
#define TCR_PSC_MASK   (0xF << TCR_PSC_SHIFT)
#define TCR_SOFT       (1 << 10)
#define TCR_FREE       (1 << 11)

/* Standard C54x serial-port control registers. */
#define SPC0_ADDR 0x0022
#define SPC1_ADDR 0x0032
#define SPC_XRST  (1u << 6)
#define SPC_RRST  (1u << 7)

/* ST0 bit positions */
#define ST0_DP_MASK  0x01FF  /* bits 8-0: data page pointer */
#define ST0_OVB      (1 << 9)
#define ST0_OVA      (1 << 10)
#define ST0_C        (1 << 11)
#define ST0_TC       (1 << 12)
#define ST0_ARP_SHIFT 13
#define ST0_ARP_MASK (7 << ST0_ARP_SHIFT)

/* ST1 bit positions */
#define ST1_ASM_MASK 0x001F  /* bits 4-0: accumulator shift mode */
#define ST1_CMPT     (1 << 5)
#define ST1_FRCT     (1 << 6)
#define ST1_C16      (1 << 7)
#define ST1_SXM      (1 << 8)
#define ST1_OVM      (1 << 9)
#define ST1_INTM     (1 << 11)
#define ST1_HM       (1 << 12)
#define ST1_XF       (1 << 13)
#define ST1_CPL      (1 << 14)
#define ST1_BRAF     (1 << 15)

/* PMST bit positions (per SPRU131: SST=0 SMUL=1 CLKOFF=2 DROM=3 APTS=4 OVLY=5 MP/MC=6) */
#define PMST_SST     (1 << 0)
#define PMST_SMUL    (1 << 1)
#define PMST_CLKOFF  (1 << 2)
#define PMST_DROM    (1 << 3)
#define PMST_APTS    (1 << 4)
#define PMST_OVLY    (1 << 5)
#define PMST_MP_MC   (1 << 6)
#define PMST_IPTR_SHIFT 7
#define PMST_IPTR_MASK (0x1FF << PMST_IPTR_SHIFT)

/* Interrupt vectors */
#define C54X_INT_RESET   0
#define C54X_INT_NMI     1
/* TMS320C54x interrupt mapping: vector = IMR_bit + 2
 * IMR bit 0 → INT0 → vec 2    IMR bit 5 → BRINT0 → vec 7
 * IMR bit 1 → INT1 → vec 3    IMR bit 6 → BXINT0 → vec 8
 * IMR bit 2 → INT2 → vec 4    IMR bit 7 → DMAC0  → vec 9
 * IMR bit 3 → INT3 → vec 5    IMR bit 8 → DMAC1  → vec 10
 * IMR bit 4 → TINT0→ vec 6    IMR bit 9 → INT4   → vec 11
 *                              IMR bit 10→ INT5   → vec 12 */
/* TMS320C54x interrupt vector mapping (SPRU131):
 * Vec 0: RESET     Vec 16: INT0 (IMR bit 0)
 * Vec 1: NMI       Vec 17: INT1 (IMR bit 1)
 * Vec 2: SINT17    Vec 18: INT2 (IMR bit 2)
 * Vec 3: SINT18    Vec 19: INT3 (IMR bit 3)
 * Vec 4: SINT19    Vec 20: TINT0 (IMR bit 4)
 * Vec 5: SINT20    Vec 21: BRINT0 (IMR bit 5)
 * ...              Vec 22: BXINT0 (IMR bit 6)
 *                  Vec 23: DMAC0 (IMR bit 7)
 *                  Vec 24: DMAC1 (IMR bit 8)
 * Formula: vec = imr_bit + 16 */
/* Calypso DSP firmware enables IMR bits 3 + 7 + upper (observed IMR=0xFF88).
 * Bit 3 = INT3 = vec 19 — this is the external frame-sync line from the TPU,
 * the only "frame" interrupt the firmware actually unmasks. Use it. */
#define C54X_INT_FRAME_VEC   19  /* INT3 = vec (3+16) */
#define C54X_INT_FRAME_BIT   3   /* IMR bit 3 */
#define C54X_NUM_INTS        16

/* Default-off DSP-edge observation hook (tape capture scaffold). The core
 * calls it after each committed program-fetch, data-read, or data-store
 * edge; space/access name the address space and direction. */
enum {
    C54X_EDGE_SPACE_PROG = 0,
    C54X_EDGE_SPACE_DATA = 1
};
enum {
    C54X_EDGE_ACCESS_READ = 0,
    C54X_EDGE_ACCESS_WRITE = 1
};
typedef void (*C54xEdgeHook)(void *opaque, int space, int access,
                             uint32_t addr, uint16_t value);
/* Optional observer for interrupts raised by core peripherals (for example
 * the on-chip timer).  NULL is inert and leaves the architectural path
 * unchanged. */
typedef void (*C54xCoreIntHook)(void *opaque, int vec);
/* Per-instance Nokia port hooks (T2): preferred over the legacy global
 * nokia_port_*_hook pair, which remains as the fallback for users that
 * never install instance hooks. */
typedef uint16_t (*C54xPortReadHook)(void *opaque, uint16_t pa, uint16_t pc);
typedef void (*C54xPortWriteHook)(void *opaque, uint16_t pa, uint16_t val,
                                  uint16_t pc);

#include "calypso_c54x_irq_contract.h"

typedef struct C54xState {
    /* Accumulators (40-bit) stored as int64 for convenience */
    int64_t a;   /* A accumulator: bits 39-0 */
    int64_t b;   /* B accumulator: bits 39-0 */

    /* Auxiliary registers */
    uint16_t ar[8];

    /* Other registers */
    uint16_t t;      /* Temporary register */
    uint16_t trn;    /* Transition register (Viterbi) */
    uint16_t sp;
    uint16_t bk;     /* Circular buffer size */
    uint16_t brc;    /* Block repeat counter */
    uint16_t rsa;    /* Block repeat start address */
    uint16_t rea;    /* Block repeat end address */

    /* Status registers */
    uint16_t st0;
    uint16_t st1;
    uint16_t pmst;

    /* Interrupt registers */
    uint16_t imr;
    uint16_t ifr;          /* definite-one interrupt flags */
    uint16_t ifr_unknown;  /* possible flags; disjoint from ifr */

    /* Optional reset-state override loaded from calypso_dsp.Registers.bin via
     * `-M calypso,dsp-registers=<path>` (default-wired by run.sh, like the
     * other ROM sections). reg_init[i] = value for MMR index i (0x00..0x1F).
     * When reg_init_valid, c54x_reset() applies these AFTER its silicon
     * hardcode defaults, so the .bin snapshot is authoritative. */
    uint16_t reg_init[0x20];
    bool     reg_init_valid;

    /* Program counter */
    uint32_t pc;     /* 16-bit (or 23-bit with XPC) */
    uint16_t xpc;

    /* Timer0 prescale counter (PSC) — not memory-mapped directly */
    uint16_t timer_psc;
    /* On-chip timer COUNTING enable (SPRU131G §8.8). Off by default so legacy
     * users (Calypso spike) keep the inert register-file-only model; when on,
     * TIM/PSC count per executed insn (and per idle-1 budget — IDLE1 keeps
     * peripheral clocks running), underflow reloads from PRD/TDDR and raises
     * TINT (vec 19 / IMR bit 3), and reset starts the timer (TSS=0) with
     * TIM=PRD=0xFFFF per spec. */
    bool     timer_enabled;
    /* C542-class chip mode: NO extended program memory / XPC. Interrupt entry
     * pushes ONLY the 16-bit PC (1 word) and RETE pops only PC — unlike the
     * C548/549 2-word {PC,XPC} frames the lift was built around. Firmware for
     * these chips legitimately uses `call ...; rete` as a task-level
     * return-and-enable-interrupts idiom; 2-word frames desync the stack by
     * one word there and "return" into a zero page. Off by default (legacy
     * Calypso behavior); the 5110 MAD1 LEAD sets it. */
    bool     no_xpc;
    /* Legacy ROM6 profile: ROM protections, low-vector restoration and the
     * historical flat fetch map. Far calls still use two-word frames.
     * program_page1 independently enables the recovered extended domain;
     * c542 remains set so selecting that domain cannot remove ROM protection. */
    bool     c542;
    /* Selected image contains both captured program pages. Default false;
     * preserved by CPU reset. This is image geometry, not an environment knob.
     * Only pages 0/1 are supported by this opt-in map. */
    bool     program_page1;
    /* Pre-plant stash of prog[0..0x80): c54x_reset (c542 clear) saves the
     * live words here before planting the RET/FRET stub, and c54x_set_c542
     * restores them on the 0->1 transition (the bridge sets c542 AFTER
     * dsp54_create's internal reset, so the gate alone cannot save the
     * image's TRUE low bytes). Bootcopy-precedent shape, ROM4 untouched. */
    uint16_t prog_low_stash[0x80];
    bool     prog_low_stash_valid;

    /* DMA sub-register bank (6 channels × 4 regs) */
    uint16_t dma_subaddr;
    uint16_t dma_subregs[24];
    /* McBSP sub-register bank */
    uint16_t spsa;

    /* RPT state */
    uint16_t rpt_count;  /* remaining RPT iterations */
    uint16_t rpt_pc;     /* PC of repeated instruction */
    bool     rpt_active;
    bool     rpt_arming;  /* set by the RPT arm handlers; the run loop skips the
                             repeat-decrement on the arming pass so RPT N executes
                             the target N+1 times (silicon semantics, SPRU131) */
    uint16_t par;        /* Program Address Register (for READA/WRITA/MACD/MACP) */
    bool     par_set;
    bool     lk_used;    /* resolve_smem consumed extra word for lk */
    uint32_t mvpd_src;   /* PAR: current-page MVPD or absolute READA RPT source */
    bool     dmad_set;   /* MVDK/MVKD/MVDM/MVMD: dmad already seeded this repeat */
    uint16_t mvdk_dmad;  /* ...and its auto-incrementing dmad during RPT */

    /* RPTB state */
    bool     rptb_active;

    /* Delayed-branch state (CALLD/RETD/BD/CCD/...): when set, the next
     * `delay_slots` program words execute normally, then PC is forced to
     * `delayed_pc`. */
    uint16_t delayed_pc;
    uint8_t  delay_slots;
    uint8_t  delay_xpc; /* caller fetch page retained through delayed transfers */
    /* XC n,cond: program words still under the XC's control. Per SPRU172C an
     * interrupt arriving between XC and the instruction word(s) it controls is
     * NOT processed until after them — same rule as branch delay slots. The
     * counter is in program words, not decoded-instruction count: XC 2 covers
     * either one two-word instruction or two one-word instructions. */
    uint8_t  xc_guard;
    /* RSBX/SSBX INTM plus the following instruction are interrupt-atomic. */
    uint8_t  intm_guard;
    /* Last two post-instruction snapshots for the optional XC pipeline audit.
     * C54x conditions are sampled two full cycles before XC executes; keeping
     * the snapshots in state makes the diagnostic deterministic across
     * c54x_run() chunk boundaries without changing the default execution path. */
    struct {
        int64_t a, b;
        uint16_t st0, st1, pc, op;
        uint32_t insn;
    } xc_hist[2];
    uint8_t xc_hist_valid;
    /* Optional cycle-aware XC condition audit.  The TI manual defines the
     * condition sample as two full instruction cycles before XC executes;
     * this separate history is diagnostic-only and does not affect the live
     * condition path. */
    uint64_t xc_cycle_cursor;
    struct {
        uint64_t end_cycle;
        int64_t a, b;
        uint16_t st0, st1, pc, op;
    } xc_cycle_hist[8];
    uint8_t xc_cycle_hist_valid;

    /* Memory */
    uint16_t prog[C54X_PROG_SIZE];   /* Program memory */
    uint16_t data[C54X_DATA_SIZE];   /* Data memory */
    /* Mask ROM's optional data-space view is an overlay, not writable
     * DARAM.  Keep its bytes separate so a DATA store to the same numeric
     * address updates the underlying backing without corrupting the ROM
     * word selected by PMST.DROM. */
    uint16_t drom[C54X_DATA_SIZE];
    uint16_t drom_base;
    uint32_t drom_words;

    /* API RAM pointer (shared with ARM calypso_trx.c) */
    uint16_t *api_ram;  /* points into ARM's dsp_ram[] */

    /* OVLY single-store: when set, program-space accesses (fetch / MVPD / MVDP) to the
     * api_ram window [C54X_API_BASE, +SIZE) route to api_ram[] — the SAME cells the DSP's
     * data accesses use. Models the C54x OVLY bit faithfully (DARAM is ONE dual-mapped
     * memory; program addr == data addr == same cell). Without it, fetch reads data[] while
     * data reads api_ram[] = two stores for one OVLY cell (uploaded code never executes).
     * See docs/dsp-c54x-memory-model.md. Set by DSP54_UNIDARAM via c54x_set_ovly_unified(). */
    int ovly_unified;

    /* OVLY program-window end (exclusive upper bound; window is [0x80, ovly_end)).
     * Per-mask silicon geometry: the ROM4 LEAD maps DARAM to 0x2800, the ROM6 DSP
     * only to 0x2000 ([0x2000,0x2800) is mask ROM there — bench-verified). Applies
     * to PROGRAM-space routing only (prog_fetch/prog_read/prog_write + the fetch-
     * mirroring diagnostics); DATA-space routing is untouched. Set by the model
     * profile via c54x_set_ovly_end(); c54x_init() defaults it to
     * C54X_OVLY_END_DEFAULT so models without the field keep legacy behavior. */
    uint16_t ovly_end;

    /* DSP → ARM notify hook: called whenever the DSP writes to api_ram. */
    void (*api_write_cb)(void *opaque, uint16_t woff, uint16_t val);
    void  *api_write_cb_opaque;

    /* Read-only data-store observation seam.  This is deliberately below the
     * API-specific hook: consumers can filter the complete logical DSP data
     * write stream by address and retain the old/new words without inspecting
     * the executing PC, opcode, or firmware payload. */
    void (*data_write_cb)(void *opaque, uint16_t addr,
                          uint16_t old_val, uint16_t new_val);
    void  *data_write_cb_opaque;
    /* Per-instance Nokia port hooks; see the typedefs above. */
    C54xPortReadHook  port_read_hook;
    C54xPortWriteHook port_write_hook;
    void *port_hook_opaque;
    /* State */
    bool     running;
    bool     idle;       /* IDLE instruction executed */
    bool     blob_loaded; /* Test fixture: set by c54x_set_initial_pc().
                           * Suppresses the secondary c54x_reset() that
                           * normally fires when ARM writes DSP_DL_STATUS_READY,
                           * which would otherwise clobber the user's blob
                           * via the reset-time PROM→DARAM auto-copy. */
    uint64_t cycles;
    uint32_t insn_count;

    /* BSP (Baseband Serial Port) — burst sample buffer */
    uint16_t bsp_buf[2048]; /* burst I/Q samples from radio */
    int      bsp_len;       /* number of samples */
    int      bsp_pos;       /* read position */

    /* Debug */
    uint32_t unimpl_count;
    uint16_t last_unimpl;
    /* Last executed instruction snapshot — captured at end of each
     * c54x_run iteration. Used by the INTM-TRANS tracer (and others)
     * to attribute post-instruction state changes to the actual cause
     * PC/opcode rather than the post-advance PC. */
    uint16_t last_exec_pc;
    uint16_t last_exec_op;

    /* writer_kind : set by each opcode handler / external writer before
     * calling data_write. Logged in DATA-W-MMR trace to disambiguate
     * which path is responsible for stray writes to MMR (addr<=0x1F).
     * Reset to WK_UNKNOWN at the top of c54x_exec_one. */
    uint8_t  writer_kind;

    /* Optional exact address admission bitmap for data_write_cb.  Keep this
     * append-only field at the end so the immediately preceding core-snapshot
     * layout remains a compatible prefix.  The caller owns the 1024-word
     * table and must keep it immutable while this state is live.  NULL
     * preserves the historical generic contract: every logical data store
     * reaches data_write_cb. */
    const uint64_t *data_write_interest;
    /* Default-off edge hook (NULL = inert). Installed via
     * c54x_set_edge_hook; kept last so the snapshot prefix above is
     * undisturbed. */
    C54xEdgeHook edge_hook;
    void *edge_opaque;
    /* Default-off core-peripheral interrupt observer.  Like edge_hook this
     * is runtime wiring, not architectural state. */
    C54xCoreIntHook core_int_hook;
    void *core_int_opaque;
    /* HPI conflict-observer gate (0 = off, nonzero = recording).  Per-state
     * runtime wiring like edge_hook: the touch ring + counters are
     * file-static in calypso_c54x.c (single DSP instance) and reset on
     * enable.  When 0 the data_read/data_write taps cost one predictable
     * branch and write nothing. */
    int hpi_obs_on;
    /* A2: detailed HPI recording (ring address/direction + per-address
     * histograms) is gated separately from the timing record.  The
     * stall detector needs only cycle presence (c54x_hpi_obs_touched);
     * address/direction detail is collected only while a reporting
     * subscription is active.  Hardware stall behavior is identical
     * either way. */
    int hpi_obs_detail;
    C54xIrqContractFaultHook irq_contract_fault_hook;
    void *irq_contract_fault_opaque;
} C54xState;

/* Replay any interrupt that fired while INTM=1.
 * c54x_interrupt_ex sets IFR but does nothing else when INTM=1;
 * the real C54x re-evaluates pending interrupts every cycle, so
 * as soon as INTM clears (via RETE or RSBX INTM) a pending
 * BRINT0/TINT0/... must dispatch. Without this, a BRINT0 that
 * arrived inside another ISR is lost and the FB correlator never
 * receives its I/Q samples (d_fb_det stays 0). */
/* ...but only at an instruction boundary the ISA allows: NOT between a
 * delayed branch and its slots, not inside a repeat, not between XC and
 * the instructions it controls. This replay runs every instruction, so
 * deferring costs nothing — the interrupt is taken as soon as the atomic
 * sequence finishes. Without the guard this path vectored mid-delay-window
 * and the vector's own prologue (`BD isr; pshm st0; pshm st1`) armed AND
 * committed in one iteration: the word-countdown saw ds_before=2, consumed
 * the BD's 2 words immediately and jumped with ZERO slots executed, so the
 * ST0/ST1 context save never happened and the ISR's matching pops corrupted
 * the return frame. MEASURED on the 5110: vec20 (COBBA codec frame) at
 * 0xFFD0 committing to 0x3416 with ds_before=2, leading to RETE -> PC=2. */
static inline bool c54x_maskable_interrupt_ready(const C54xState *s)
{
    return !(s->st1 & ST1_INTM) && !s->delay_slots && !s->xc_guard &&
           !s->intm_guard && !s->rpt_active && !s->rpt_arming;
}

static inline void c54x_retire_intm_guard(C54xState *s)
{
    /* SPRU131G 6.10.7 protects RSBX/SSBX INTM and the next instruction.
     * An already-pending enabled request must also wake a just-retired
     * IDLE (6.11); it needs no second edge. INTM controls vectoring, not
     * wakeup, so normal pending replay handles service on the next turn. */
    if (s->intm_guard)
        --s->intm_guard;
    if (!s->intm_guard && s->idle)
        c54x_irq_require_known(s, s->imr, C54X_IRQ_CONTRACT_IDLE);
    if (!s->intm_guard && s->idle && (s->ifr & s->imr)) {
        s->idle = false;
        s->pc = (s->pc + 1u) & 0xFFFFu;
    }
}


/* writer_kind enum — keep small, extend as needed */
enum {
    WK_UNKNOWN     = 0,
    WK_OPCODE_F3   = 1,   /* 0xF3xx family (SFTL/AND/OR/XOR/INTR/etc.) */
    WK_OPCODE_8x   = 2,   /* 0x80xx-0x8Fxx (STL/STH/STLM/STM/LD-Smem) */
    WK_OPCODE_77   = 3,   /* 0x77xx STM #lk, MMR */
    WK_OPCODE_76   = 4,   /* 0x76xx ST #lk, Smem */
    WK_OPCODE_PSHM = 5,   /* PSHM/POPM stack ops */
    WK_OPCODE_RET  = 6,   /* RET/RETI/RETD frame restore */
    WK_IRQ_ACK     = 7,   /* IRQ acknowledge / vector dispatch */
    WK_ARM_MMIO    = 8,   /* ARM-side write through shared region */
    WK_RESOLVE_AR  = 9,   /* resolve_smem AR-modify side effect */
    WK_OPCODE_OTHER= 10,  /* anything else inside an opcode handler */
};

/* Feed burst samples to BSP (called by calypso_trx) */
void c54x_bsp_load(C54xState *s, const uint16_t *samples, int n);

/* Create and initialize C54x state */
C54xState *c54x_init(void);

/* Link API RAM (shared memory with ARM) */
void c54x_set_api_ram(C54xState *s, uint16_t *api_ram);
int c54x_install_drom(C54xState *s, uint16_t base, uint32_t words,
                      const uint16_t *values);
uint16_t c54x_data_peek(const C54xState *s, uint16_t addr);
void c54x_set_ovly_unified(C54xState *s, int on);
/* Legacy OVLY program-window end (models without a per-mask bound). */
#define C54X_OVLY_END_DEFAULT 0x2800u
/* OVLY=0 program-space law, bench-measured on ROM6/MAD2 silicon (MVPD
 * program-bus probe, 896/896 dense + span spots, 0 deviations): [0x80,
 * C54X_OVLY0_LAW_END) is an EXACT 64-word periodic function of (a&0x3F)
 * (00-1B:0001, 1C-2D:0000, 2E-2F:0001, 30-33:00BB, 34-3F:0000) — driven
 * folded structure, NOT flat open-bus; [C54X_OVLY0_LAW_END,
 * C54X_OVLY0_ROM_BASE) reads C54X_OVLY0_UPPER_BUS (pullup-or-denied,
 * OVLY-gated: the PROM0 window is NOT visible with OVLY=0); [0xE000, +)
 * stays mask ROM. Served ONLY on C542-class cores (the measured mask);
 * non-C542 serves its prog[] image across [0x80, 0xE000) (legacy —
 * external program memory / unit-test plant). No ROM4 OVLY=0 read has
 * been bench-probed; the old both-masks reading of the upper window was
 * analogy. ROM4 ground truth needs its own bench round before any
 * re-extension (cf. the ED20-EDFF reserved precedent). */
#define C54X_OVLY0_LAW_END  0x2000u
#define C54X_OVLY0_ROM_BASE 0xE000u
#define C54X_OVLY0_UPPER_BUS 0xFFFFu
/* Cumulative count of OVLY=0 off-chip program-space reads served the bus
 * law above (fetch + READA, both regions). Always compiled (lean
 * included) so a full-boot run can prove a zero count. Never reset by
 * c54x_reset. */
uint64_t c54x_ovly0_bus_count(void);
void c54x_set_ovly_end(C54xState *s, uint16_t end);
void c54x_set_data_write_cb(C54xState *s,
                            void (*cb)(void *opaque, uint16_t addr,
                                       uint16_t old_val, uint16_t new_val),
                            void *opaque);
void c54x_set_edge_hook(C54xState *s, C54xEdgeHook fn, void *opaque);
void c54x_set_core_int_hook(C54xState *s, C54xCoreIntHook fn, void *opaque);
void c54x_set_port_hooks(C54xState *s, C54xPortReadHook rd,
                         C54xPortWriteHook wr, void *opaque);
/* HPI conflict observer (measurement only, default off).  Records every
 * DSP-side DATA-space access (read or write) to the HPI-shared window as
 * seen DSP-side — DSP data words 0x0800..0x0FFF, the empirically correlated
 * host-visible range (dct3_dsp54.h: "the MCU accesses DSP data words
 * 0x0800..0x0FFF through MCU 0x10000..0x10FFF"; dsp54_hpi_shared_dsp_addr).
 * Each record carries the executing instruction's DSP cycle stamp
 * (s->insn_count, which retires at instruction end, so the stamp read
 * inside data_read/data_write IS the executing cycle) + addr + R/W.
 * Coverage = the edge_hook funnels (one event per committed access on
 * every fast/slow path); all architectural data accesses route through
 * data_read/data_write (verified: direct s->data[] uses are diagnostics,
 * MMR internals, or host-side pokes).  The observer writes only its own
 * ring/counters — never timing, memory, or registers.
 * Cross-reference rule (applied by the Dsp54 wrapper, not here): a host
 * HPI write lands at DSP-cycle boundary B (insn_count with no instruction
 * executing, strictly between insns B-1 and B); TI SPRS039C HPI
 * shared-access mode: "in case of conflict, the host has access priority
 * and the DSP device waits one cycle" — a conflict is a host HPI access +
 * DSP HPI-memory access in the same DSP cycle, so the boundary write is a
 * TRUE conflict iff the DSP touched HPI RAM during insn B-1 or insn B. */
#define C54X_HPI_OBS_LO 0x0800u
#define C54X_HPI_OBS_HI 0x0FFFu
void c54x_hpi_observe_enable(C54xState *s, int on); /* on: reset ring+counters, arm this state */
void c54x_hpi_obs_detail_enable(C54xState *s, int on); /* A2: gate addr/dir + histogram detail (timing record unaffected) */
int  c54x_hpi_obs_touched(uint32_t cycle); /* 1=touched during cycle, 0=not, -1=evicted(unknown) */
uint64_t c54x_hpi_obs_touches_total(void); /* DSP-side HPI-RAM accesses recorded */
uint64_t c54x_hpi_obs_touch_cycles(void);  /* distinct DSP cycles with >=1 touch */
uint64_t c54x_hpi_obs_reads_at(unsigned k);  /* read touches of DSP word 0x800+k (k<0x800) */
uint64_t c54x_hpi_obs_writes_at(unsigned k); /* write touches of DSP word 0x800+k */
int  c54x_hpi_obs_last(uint32_t *cycle, uint16_t *addr, int *is_write); /* newest record, 0 if empty */
int  c54x_hpi_obs_at(unsigned idx, uint32_t *cycle, uint16_t *addr, int *is_write); /* idx 0=oldest */
/* Install an optional caller-owned 65536-bit data-store admission bitmap
 * (1024 uint64_t words).  Passing NULL restores callback-on-every-store. */
void c54x_set_data_write_interest(C54xState *s, const uint64_t *bitmap);

/* Snapshot the whole core (regs + prog[] + data[] + api_ram window) to a flat
 * file and reload it for fast standalone replay (see tools/dsp/dsp_replay.c). */
int c54x_snapshot_save(const C54xState *s, const uint16_t *api_ram, const char *path);
int c54x_snapshot_load(C54xState *s, uint16_t *api_ram_buf, const char *path);
int c54x_sch_preprocess_active(void);

/* Reset the DSP */
void c54x_reset(C54xState *s);

/* Execute N instructions (returns actual count executed) */
int c54x_run(C54xState *s, int n_insns);
/* Slice 2c: try one JIT block at the state's current pc.  Returns 1
 * after retiring records (caller `continue`s its loop), 0 when the
 * interpreter must take this iteration (caller falls through to
 * c54x_exec_one with its fresh fetch — zero records retired), and -1
 * when the run must end now (caller returns *executed). */
int c54x_jit_try_block(C54xState *s, int *executed, int n_insns,
                       int timer_idle_cycles);
/* Register a 0x10000-entry PC histogram filled per executed instruction (NULL=off, default).
 * Reliable at any DSP:MCU ratio (counts inside the run loop, not once per MCU tick). */
void c54x_set_pc_histogram(uint32_t *h);
uint32_t *c54x_get_pc_histogram(void);
/* Zero the registered histogram in place (keeps the buffer). Called at the
 * loader1->run-mode warm reset so a dump shows run-mode, not the cold-upload CRC. */
void c54x_reset_pc_histogram(void);

/* Conditional halt: freeze the run loop BEFORE executing (PC&0xFFFF)==pc for the `after`-th time.
 * c54x_halted() returns nonzero once frozen. pc=0xFFFFFFFF disables. */
void c54x_set_halt(uint32_t pc, uint32_t after);
int  c54x_halted(void);
/* SP-floor halt: freeze right after SP drops below `floor` (catches the over-pop). 0 = off. */
void c54x_set_halt_sp(uint16_t floor);
/* Dump the SP-event ring (last 64 push/pop events with PC/op/delta) to a FILE* (passed as void*). */
void c54x_dump_sp_ring(void *f);

void c54x_set_no_xpc(C54xState *s, int on);
void c54x_set_c542(C54xState *s, int on);
void c54x_set_program_page1(C54xState *s, int on);

/* Mark the core as past a warm-boot (post-upload release #2). Gates the
 * SPUNDER stack-underflow probe so it only watches run-mode, not phase-1. */
void c54x_mark_warm(int on);

/* Test fixture: override PC after reset.
 * Used by `-M calypso,dsp-blob=<path>` to start execution at a custom
 * address instead of the silicon-default reset vector (IPTR * 0x80). */
void c54x_set_initial_pc(C54xState *s, uint32_t pc);

/* Test fixture: load a raw binary blob into DARAM starting at daram_addr.
 * File bytes are read pairwise as little-endian DSP words.
 * Returns number of words loaded, or -1 on error. */
int  c54x_load_blob_daram(C54xState *s, const char *path, uint16_t daram_addr);

/* Explicit per-section ROM load: write raw LE 16-bit words from `path`
 * into either prog[] (when is_program=true) or data[] (when false),
 * starting at DSP word address `start_addr`. Used by the per-section
 * machine properties (dsp-prom0/prom1/prom2/prom3/drom/pdrom) to load
 * each ROM section at its silicon-correct DSP address.
 * Returns number of words loaded, or -1 on error. */
int  c54x_load_section(C54xState *s, const char *path,
                       uint32_t start_addr, bool is_program);

/* Load the DSP register snapshot (calypso_dsp.Registers.bin: raw LE 16-bit
 * words, MMR page 0x00..0x1F first) into reg_init[] so c54x_reset() applies
 * it as the reset state. Words >= 0x20 are written into data[] (low scratch).
 * Used by the `-M calypso,dsp-registers=<path>` machine property.
 * Returns number of words loaded, or -1 on error. */
int  c54x_load_registers(C54xState *s, const char *path);

#endif /* CALYPSO_C54X_H */
