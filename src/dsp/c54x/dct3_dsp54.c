/* dct3_dsp54 — wraps the lifted C54x core + Nokia HPI/port bridge. See header. */
#include "dct3_dsp54.h"
#include "dsp54_backend_internal.h"
#ifdef DSP54_TEST_HOOKS
#include "calypso_c54x_inspect.h"
#endif
#include "hw/arm/calypso/calypso_debug.h"
#include "dsp/host/dsp54_irq_contract_trace.h"
#include "dsp/host/dsp54_rf_edge_trace.h"
#include "harness/rf_trace.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>   /* DSP54_PORTPC diagnostic */

/* Bridge policy probes are process-stable.  Use the native memoized lookup so
 * dsp54_faithful() and port diagnostics cannot scan the environment from a
 * per-instruction/port callback. */
#define getenv cdbg_env

/* Bridge hooks live at file scope in calypso_c54x.c (the core is single-instance
 * here, which is exactly the DCT3 case — one DSP per phone). */
extern uint16_t (*nokia_port_read_hook)(uint16_t pa, uint16_t pc);
extern void     (*nokia_port_write_hook)(uint16_t pa, uint16_t val, uint16_t pc);

/* Tape recorder (dsp54_tape.c) is default-off and is not linked into every
 * binary (unit-test binaries, some tools). Declare its entry points weak so
 * those binaries link with the recorder inert; wherever the recorder IS
 * linked its strong definitions win. Call sites NULL-check. */
#ifdef __APPLE__
#define DSP54_WEAK_HOOK __attribute__((weak_import))
#else
#define DSP54_WEAK_HOOK __attribute__((weak))
#endif
extern void dsp54_tape_install(Dsp54 *d) DSP54_WEAK_HOOK;
extern void dsp54_tape_mark_int(Dsp54 *d, int vec) DSP54_WEAK_HOOK;
extern void dsp54_tape_mark_reset(Dsp54 *d) DSP54_WEAK_HOOK;
extern void dsp54_tape_mark_irq_evidence(Dsp54 *d, int vec,
                                          C54xIrqEdgeEvidence evidence)
    DSP54_WEAK_HOOK;
extern void dsp54_diag_irq_contract_fault(const Dsp54IrqContractFault *fault)
    DSP54_WEAK_HOOK;
extern void dsp54_rf_edge_fault_terminate(void) DSP54_WEAK_HOOK;
#undef DSP54_WEAK_HOOK

static void bridge_irq_contract_fault(void *opaque,
                                       const C54xIrqContractFault *fault)
{
    (void)opaque;
    if (dsp54_diag_irq_contract_fault) {
        const Dsp54IrqContractFault event = {
            fault->pc, fault->xpc, fault->unknown_bits, fault->imr, fault->st1,
            (unsigned)fault->reason, fault->irq_vector, fault->imr_bit
        };
        dsp54_diag_irq_contract_fault(&event);
    }
    if (dsp54_rf_edge_fault_terminate)
        dsp54_rf_edge_fault_terminate();
    /* The core terminates unconditionally if a test reporting sink returns. */
}

static Dsp54 *g_active;   /* single active instance for the global bridge hooks */

int dsp54_faithful(const char *name) {
    const char *e = name ? getenv(name) : 0;
    if (e && *e) return atoi(e) != 0;       // explicit value wins (DSP54_X=0 opts a knob out)
    static int cosim = -1;                   // else default ON under the cosim master switch
    if (cosim < 0) cosim = getenv("DSP54_COSIM") ? 1 : 0;
    return cosim;
}

/* TEST-ONLY INT2-matrix gate (DSP54_CMDLEVEL_DSPEDGE; NOT branch quality): when set,
 * the host-cmd INT2 (vec18) level comparator still evaluates on DSP-side events
 * (DSP port1/port2 writes, CTSI slot-timer expiry, hold-release) but skips the two
 * MCU-synchronous evaluation points (MCU HPI window stores to k 0x52-0x55 and the
 * per-tick sample). The per-tick sample would otherwise re-sync the edge within ~1
 * MCU step of the post and defeat the deferral under test. Level state between
 * DSP-side evaluations is intentionally stale-low; that window IS the deferral. */
int dsp54_cmdlevel_dspedge_only(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("DSP54_CMDLEVEL_DSPEDGE");
        cached = (e && *e && atoi(e) != 0) ? 1 : 0;
    }
    return cached;
}

/* TEST-ONLY port1-bit1 latch model (DSP54_BIT1LATCH / DSP54_P2CLRBIT1; NOT branch
 * quality): bit1 is a LATCH — SET by the HPINT (vec25) doorbell strobe, CLEARED by
 * the vec18 ISR's port-2 accept write; NO ring-byte watching. 0 = off (ring-state
 * bit1, current glue comparator). 1 = ARM-A (latch drives pin: doorbell sets the
 * latch and evaluates, edge on latch 0->1). 2 = ARM-B half (doorbell sets the latch
 * but never evaluates; pair with DSP54_CMDLEVEL_DSPEDGE=1 so vec18 comes only from
 * DSP-side sources). DSP54_P2CLRBIT1=1 (port2-clears-only cell): keep ring synthesis
 * and drop ONLY the `& ~0x0002u` exclusion in the port-2 ack-clear path. */
int dsp54_bit1latch_mode(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("DSP54_BIT1LATCH");
        cached = (e && *e) ? atoi(e) : 0;
        if (cached < 0 || cached > 2) cached = 0;
    }
    return cached;
}

int dsp54_p2clrbit1(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("DSP54_P2CLRBIT1");
        cached = (e && *e && atoi(e) != 0) ? 1 : 0;
    }
    return cached;
}

/* TEST-ONLY pulse-safe latch refinement (DSP54_PULSESAFE; NOT branch quality):
 * rides on DSP54_BIT1LATCH — the port-2 ack-clear path skips the bit1 EOI iff
 * val==0xFFFF (the ISR's global exit pulse), so a sticky bit1 survives the exit
 * pulse exactly like the ring-state self-restore it replaces; all other bits
 * ack-clear as now, and bit1 still clears on a targeted single-bit accept
 * (val==0x0002 path / any non-0xFFFF dispatch ack carrying bit1). */
int dsp54_pulsesafe(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("DSP54_PULSESAFE");
        cached = (e && *e && atoi(e) != 0) ? 1 : 0;
    }
    return cached;
}

/* TEST-ONLY drain-complete-clear (DSP54_P1CLRBIT1, v6m §5; NOT branch quality):
 * rides on DSP54_BIT1LATCH — the ROM disarm path (0x395B port(1)=2, AL=2,
 * INTM=1, armed-AND-empty gated) W1C-clears the HPINT-set bit1 latch via the
 * port-1 STATUS write, and the port-2 accept path KEEPS its `& ~0x0002u`
 * exclusion (mask/exit-pulse writes never EOI the latch). */
int dsp54_p1clrbit1(void) {
    static int cached = -1;
    if (cached < 0) {
        const char *e = getenv("DSP54_P1CLRBIT1");
        cached = (e && *e && atoi(e) != 0) ? 1 : 0;
    }
    return cached;
}

/* DSP54_PORTPC=1 (diagnostic): log every host-port access with the DSP PC issuing it, so
 * the co-sim can pin which PROM site polls which port (the codec/serial boot wait). */
static int g_portpc = -1;
/* T2: per-instance port routing. The core prefers these (installed via
 * c54x_set_port_hooks at create) so two instances route to their own
 * hosts; the legacy globals below remain for users on the global pair. */
static uint16_t bridge_port_read_inst(void *op, uint16_t pa, uint16_t pc) {
    Dsp54 *d = op;
    if (g_portpc < 0) g_portpc = getenv("DSP54_PORTPC") ? 1 : 0;
    uint16_t v = (d && d->port_read)
               ? d->port_read(d->opaque, pa) : 0;
    if (g_portpc) fprintf(stderr, "[dsp54-port] RD pa=0x%02X -> 0x%04X @dsp_pc=0x%04X\n", pa, v, pc);
    return v;
}
static void bridge_port_write_inst(void *op, uint16_t pa, uint16_t val, uint16_t pc) {
    Dsp54 *d = op;
    if (g_portpc < 0) g_portpc = getenv("DSP54_PORTPC") ? 1 : 0;
    if (g_portpc) fprintf(stderr, "[dsp54-port] WR pa=0x%02X = 0x%04X @dsp_pc=0x%04X\n", pa, val, pc);
    if (d && d->port_write_with_pc)
        d->port_write_with_pc(d->opaque, pa, val, pc);
    else if (d && d->port_write)
        d->port_write(d->opaque, pa, val);
}
static uint16_t bridge_port_read(uint16_t pa, uint16_t pc) {
    return bridge_port_read_inst(g_active, pa, pc);
}
static void bridge_port_write(uint16_t pa, uint16_t val, uint16_t pc) {
    bridge_port_write_inst(g_active, pa, val, pc);
}

static Dsp54 *dsp54_create_impl(const uint8_t *image, size_t nbytes,
                                int legacy_drom)
{
    Dsp54 *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    d->s = c54x_init();
    c54x_set_irq_contract_fault_hook(d->s, bridge_irq_contract_fault, d);
    /* DSP54_NOXPC (faithful default ON under cosim): the MAD2 LEAD is C542-class — single 64K
     * program page, NO XPC. Interrupt frames are the 16-bit PC alone and RETE pops only PC, so
     * the firmware's task-level `call ...; rete` (return-and-enable-ints, e.g. the sleep/wake
     * sequencer tail 0x90BE) stays stack-balanced. The lift's C548/549-style 2-word {PC,XPC}
     * frames desynced it by one word -> "return" into the empty page 1 -> zero-walk -> MMR/IMR
     * spray (the post-vec25 strand). */
    if (dsp54_faithful("DSP54_NOXPC")) {
        c54x_set_no_xpc(d->s, 1);
        /* c54x_init() already ran its (Calypso-only) boot-ROM prog[0x7080+]->DARAM copy
         * before this flag could gate it — undo: MAD2 DARAM powers up clean and is
         * populated only by the MCU upload + the DSP's own stores. Kills the ghost
         * data[] words the api_ram fetch can never see. */
        for (uint32_t a = 0x80; a < 0x2800; a++) d->s->data[a] = 0;
    }
    size_t nw = nbytes / 2;
    if (nw > C54X_PROG_SIZE) nw = C54X_PROG_SIZE;
    /* UNFAITHFULL: flat program preloading bypasses the MCU's staged HPI
     * upload; the faithful replacement is loader execution after reset. */
    for (size_t i = 0; i < nw; i++)
        d->s->prog[i] = (uint16_t)((image[2*i] << 8) | image[2*i + 1]);
    /* Load the on-chip DATA ROM (DROM) into data space. With PMST.DROM=1 the C54x maps its
     * on-chip ROM into data space (the recovered dump is at data 0xB000-0xEFFF); the resident
     * boot copies coefficient/dispatch tables FROM the DROM INTO DARAM. The core never loaded
     * it (only prog[]), so data[0xB000+] was zero and those copies produced garbage. Format:
     * "   addr:   value" hex per line. DSP54_DROM overrides the path; DSP54_NODROM disables. */
    if (legacy_drom && !getenv("DSP54_NODROM")) {
        const char *dp = getenv("DSP54_DROM");
        if (!dp || !*dp) dp = DSP54_DROM_DEFAULT;
        dsp54_load_drom(d, dp);
    }
    c54x_set_api_ram(d->s, d->api_ram);
    c54x_reset(d->s);                          /* running=1, PMST=0xFFA8, sane defaults */
    /* DSP54_RESET=<hex> overrides the reset entry (default 0x0F00 = the dump's relocated
     * reset target; 0x3000 = the resident PROM cold-init entry — used to bring up the
     * "boot to await-upload" cold model). */
    uint16_t rpc = DSP_RESET_ENTRY;
    const char *rp = getenv("DSP54_RESET");
    if (rp && *rp) rpc = (uint16_t)strtol(rp, 0, 0);
    c54x_set_initial_pc(d->s, rpc);
    g_active = d;
    nokia_port_read_hook  = bridge_port_read;
    nokia_port_write_hook = bridge_port_write;
    /* T2: this instance routes its own ports from here on; the globals
     * above stay only as the legacy fallback for other core users. */
    c54x_set_port_hooks(d->s, bridge_port_read_inst,
                        bridge_port_write_inst, d);
    if (dsp54_tape_install)
        dsp54_tape_install(d);
    /* EXACT HPI detector default-ON (HW truth, lean+diag, no knob): arm
     * the stamp/resolve pipeline + DSP-side touch taps from birth.  The
     * bridge lifecycle's DSP54_HPI_OBSERVE re-arm is a harmless no-op
     * (transition-guarded, counters still zero); it only adds the
     * end-of-run stderr summary. */
    dsp54_hpi_observe_enable(d, 1);
    return d;
}

Dsp54 *dsp54_create(const uint8_t *image, size_t nbytes)
{
    return dsp54_create_impl(image, nbytes, 1);
}

Dsp54 *dsp54_create_selected(const uint8_t *image, size_t nbytes)
{
    return dsp54_create_impl(image, nbytes, 0);
}

void dsp54_destroy(Dsp54 *d) {
    if (!d) return;
    if (g_active == d) { g_active = NULL; nokia_port_read_hook = NULL; nokia_port_write_hook = NULL; }
    dsp54_hpi_observe_forget(d);   /* never report a freed instance */
    free(d->s);
    free(d);
}

int dsp54_step(Dsp54 *d, int n_insns) { return c54x_run(d->s, n_insns); }

uint16_t dsp54_serial_control(const Dsp54 *d, unsigned port) {
    if (!d || !d->s || port > 1u) return 0;
    return d->s->data[port ? SPC1_ADDR : SPC0_ADDR];
}

int dsp54_serial_rx_enabled(const Dsp54 *d, unsigned port) {
    return (dsp54_serial_control(d, port) & SPC_RRST) != 0;
}

uint16_t dsp54_serial_rx_word(const Dsp54 *d, unsigned port) {
    if (!d || !d->s || port > 1u) return 0;
    return d->s->data[port ? 0x0030u : 0x0020u];
}

uint16_t dsp54_serial_tx_word(const Dsp54 *d, unsigned port) {
    if (!d || !d->s || port > 1u) return 0;
    return d->s->data[port ? 0x0031u : 0x0021u];
}

void dsp54_serial_receive_word(Dsp54 *d, unsigned port, uint16_t word) {
    if (!d || !d->s || port > 1u) return;
    d->s->data[port ? 0x0030u : 0x0020u] = word;
}

/* Enable the C54x on-chip timer (TIM/PRD/TCR counting + TINT vec 19, SPRU131G §8.8). The 5110
 * run-mode firmware enables IMR bit3 and its IVT routes vec 19 (0xFFCC) -> the DARAM RTOS-tick
 * dispatcher 0x241A: the on-chip timer IS the steady-state heartbeat that wakes `idle 1`. */
void dsp54_set_timer(Dsp54 *d, int on) { if (d && d->s) c54x_set_timer_enabled(d->s, on); }

/* Register a per-instruction PC histogram (see c54x_set_pc_histogram) — reliable at any RATIO. */
void dsp54_set_pc_histogram(Dsp54 *d, uint32_t *h) { (void)d; if (!c54x_get_pc_histogram()) c54x_set_pc_histogram(h); }

/* DSP->host HINT doorbell: cumulative count of BSCR(0x29) bit3 rising edges (loader2's
 * "run-mode ready" pulse). The host side latches IRQ4 when this advances. */
extern unsigned long long g_c54x_bscr_hint_edges;
unsigned long long dsp54_hint_edges(const Dsp54 *d) { (void)d; return g_c54x_bscr_hint_edges; }

/* Conditional halt on a DSP PC (freeze BEFORE the `after`-th hit) — see c54x_set_halt. */
void dsp54_set_halt(Dsp54 *d, uint16_t pc, uint32_t after) { (void)d; c54x_set_halt(pc, after); }
void dsp54_set_halt_sp(Dsp54 *d, uint16_t floor) { (void)d; c54x_set_halt_sp(floor); }
int  dsp54_halted(const Dsp54 *d) { (void)d; return c54x_halted(); }

/* Dump the full LIVE DSP memory map (BE words) + a register snapshot for offline disassembly:
 *   <prefix>.prog  256K words program memory (prog[]) — resident PROM, vectors, 0x3000 superloop
 *   <prefix>.api     8K words OVLY/HPI DARAM (api_ram, [0x800,0x2800)) — the REAL fetch source there
 *   <prefix>.data   64K words logical data view (including PMST.DROM)
 *   <prefix>.regs   text register snapshot (pc/sp/st/pmst/ar/acc)
 * Disassemble with tools/dsp/disasm_dump.py. Returns 0 on success. */
int dsp54_dump_full(const Dsp54 *d, const char *prefix) {
    const C54xState *s = d->s;
    char p[1024]; FILE *f;
    snprintf(p, sizeof p, "%s.prog", prefix);
    if (!(f = fopen(p, "wb"))) return -1;
    for (uint32_t i = 0; i < C54X_PROG_SIZE; i++) {
        uint8_t b[2] = { (uint8_t)(s->prog[i] >> 8), (uint8_t)s->prog[i] }; fwrite(b, 1, 2, f); }
    fclose(f);
    snprintf(p, sizeof p, "%s.api", prefix);
    if ((f = fopen(p, "wb"))) {
        for (uint32_t i = 0; i < C54X_API_SIZE; i++) {
            uint16_t w = d->api_ram[i];
            uint8_t b[2] = { (uint8_t)(w >> 8), (uint8_t)w }; fwrite(b, 1, 2, f); }
        fclose(f); }
    snprintf(p, sizeof p, "%s.data", prefix);
    if ((f = fopen(p, "wb"))) {
        for (uint32_t i = 0; i < C54X_DATA_SIZE; i++) {
            uint16_t w = c54x_data_peek(s, (uint16_t)i);
            uint8_t b[2] = { (uint8_t)(w >> 8), (uint8_t)w }; fwrite(b, 1, 2, f); }
        fclose(f); }
    snprintf(p, sizeof p, "%s.regs", prefix);
    if ((f = fopen(p, "w"))) {
        fprintf(f, "pc=0x%04X xpc=%u sp=0x%04X st0=0x%04X st1=0x%04X pmst=0x%04X imr=0x%04X ifr=0x%04X idle=%d ifr_known=%04x\n",
                (uint16_t)s->pc, s->xpc & 3, s->sp, s->st0, s->st1, s->pmst, s->imr, s->ifr, s->idle ? 1 : 0, (uint16_t)~s->ifr_unknown);
        for (int i = 0; i < 8; i++) fprintf(f, "ar%d=0x%04X ", i, s->ar[i]);
        fprintf(f, "\na=0x%010llX b=0x%010llX\n",
                (unsigned long long)(s->a & 0xFFFFFFFFFFLL), (unsigned long long)(s->b & 0xFFFFFFFFFFLL));
        fclose(f); }
    /* PC ring (path into the halt PC) — oldest->newest, consecutive identical PCs collapsed with a
     * run count so the control-flow transitions (the jump that lands in a wrong region) stand out. */
    extern uint16_t g_pcring_pc[]; extern uint8_t g_pcring_xpc[]; extern uint32_t g_pcring_idx;
    extern int c54x_pcring_size(void);
    int N = c54x_pcring_size();
    uint32_t total = g_pcring_idx, count = total < (uint32_t)N ? total : (uint32_t)N;
    snprintf(p, sizeof p, "%s.pcring", prefix);
    if (count && (f = fopen(p, "w"))) {
        fprintf(f, "# last %u executed PCs (oldest->newest), consecutive repeats collapsed\n", count);
        uint32_t start = total - count;
        int run = 0; uint16_t lpc = 0; uint8_t lx = 0;
        for (uint32_t k = 0; k < count; k++) {
            uint32_t i = (start + k) & ((uint32_t)N - 1);
            uint16_t pc = g_pcring_pc[i]; uint8_t x = g_pcring_xpc[i];
            if (run && pc == lpc && x == lx) { run++; continue; }
            if (run) fprintf(f, "  xpc=%u pc=0x%04X  x%d\n", lx, lpc, run);
            lpc = pc; lx = x; run = 1;
        }
        if (run) fprintf(f, "  xpc=%u pc=0x%04X  x%d\n", lx, lpc, run);
        fclose(f); }
    /* SP-event ring — the exact push/pop instructions (PC/op/delta) behind a stack imbalance. */
    snprintf(p, sizeof p, "%s.spring", prefix);
    if ((f = fopen(p, "w"))) { c54x_dump_sp_ring(f); fclose(f); }
    return 0;
}

/* Load a code block (flat BE words) into DSP program memory at `dest` (word addr).
 * Models the MCU uploading a DSP code block to its mem map (block descriptor dest). */
void dsp54_load_block(Dsp54 *d, uint16_t dest, const uint8_t *bytes, size_t nbytes) {
    size_t nw = nbytes / 2;
    for (size_t i = 0; i < nw && (dest + i) < C54X_PROG_SIZE; i++)
        d->s->prog[dest + i] = (uint16_t)((bytes[2*i] << 8) | bytes[2*i + 1]);
}

/* Empirically correlated NSE-1 host-visible window:
 * MCU 0x10000 + 2k <-> DSP data 0x800 + k.  No exact MAD2/LEAD HPI programmer
 * documentation is available, so this is a fail-closed observed contract for
 * 0x800..0xFFF, not a claim about the complete silicon aperture.  Within that
 * range the host and DSP must resolve to the same backing cell; the retired
 * data[]/api_ram[] split made real uploads invisible to DSP execution. */
uint16_t dsp54_hpi_read(Dsp54 *d, uint32_t mcu_addr) {
    if (!d || mcu_addr < 0x10000u || mcu_addr > 0x10fffu)
        return 0;
    uint32_t k = (mcu_addr - 0x10000u) >> 1;
    return d->api_ram[k];                    // single store (= DSP 0x800+k)
}

void dsp54_hpi_write(Dsp54 *d, uint32_t mcu_addr, uint16_t val) {
    dsp54_hpi_write_origin(d, mcu_addr, val, DSP54_HPI_ORIGIN_HOST);
}

void dsp54_hpi_write_origin(Dsp54 *d, uint32_t mcu_addr, uint16_t val,
                            int origin) {
    if (!d || mcu_addr < 0x10000u || mcu_addr > 0x10fffu)
        return;                        /* out-of-window: no HPI RAM cycle, no conflict */
    /* EXACT detector stage 1 — stamp (SPRS039C HPI SAM: host priority +
     * DSP waits one cycle per conflict): an in-window host write while
     * the DSP is an active contender records the DSP-cycle boundary B
     * it lands on (insn_count, strictly between DSP insns B-1 and B).
     * Stage 2 (dsp54_hpi_observe_slice_end) resolves each stamp against
     * the DSP-side HPI-RAM touch ring and records a wait cycle iff
     * TRUE.  The store below is bit-identical (host priority — the host
     * cycle is unaffected).  No contender (DSP in IDLE, or not running)
     * => HOM-like => no conflict.  The sup side-counter keeps the
     * retired SUPERSET tally (every stamped write) alongside the exact
     * TRUE count for proof.  When the pipeline is off (unit-test OFF
     * pins only — production is always on) this is one predictable
     * branch writing nothing.
     * ORIGIN: every stamped write also records its call-site origin in
     * the lockstep ring; DSP-origin stamps (same-clock-domain stores
     * the DSP performs inside its own instruction) resolve to the
     * internal counter and never record a stall (stage 2).  The sup
     * tally stays all-origins so it remains comparable across runs. */
    if (d->hpi_obs_on && d->s && d->s->running && !d->s->idle) {
        if (d->hpi_obs_pend_count < DSP54_HPI_OBS_PENDCAP) {
            uint32_t slot = (d->hpi_obs_pend_head + d->hpi_obs_pend_count++) &
                            DSP54_HPI_OBS_PENDMASK;
            d->hpi_obs_pending[slot] = d->s->insn_count;
            d->hpi_obs_pending_origin[slot] =
                (origin == DSP54_HPI_ORIGIN_DSP) ? DSP54_HPI_ORIGIN_DSP
                                                 : DSP54_HPI_ORIGIN_HOST;
        } else if (d->hpi_report_on) {
            d->hpi_obs_dropped++;
        }
        if (d->hpi_report_on)
            d->hpi_obs_sup_recorded++;
    }
    uint32_t k = (mcu_addr - 0x10000u) >> 1;
    /* DSP54_CELLWATCH=0xLO:0xHI (DSP data addrs) — MCU-side window writes into the range. */
    { static int cw = -1; static unsigned lo, hi, n = 0;
      if (cw < 0) { const char *e = getenv("DSP54_CELLWATCH");
          if (e && *e && sscanf(e, "%x:%x", &lo, &hi) == 2) cw = 1; else cw = 0; }
      if (cw) { uint32_t da = 0x800u + k;
          if (da >= lo && da <= hi && n < 200000) { n++;
              fprintf(stderr, "[dsp54] CELLWATCH MCU->win [0x%04X] <- 0x%04X (mcu 0x%05X)\n",
                      da, val, mcu_addr); } } }
    d->api_ram[k] = val;
}

int dsp54_hpi_shared_dsp_addr(uint16_t dsp_addr) {
    return dsp_addr >= 0x0800u && dsp_addr <= 0x0fffu;
}

int dsp54_hpi_shared_read(const Dsp54 *d, uint16_t dsp_addr, uint16_t *out) {
    if (!d || !out || !dsp54_hpi_shared_dsp_addr(dsp_addr))
        return 0;
    *out = d->api_ram[dsp_addr - 0x0800u];
    return 1;
}

/* HPI conflict-stall debit: apply up to `budget` recorded wait cycles against one
 * DSP slice. Remainder carries to the next slice (a block upload posts hundreds of
 * words between slices; dropping the carry would under-count). The conflicts
 * total counts APPLIED exact-TRUE cycles only, so held/IDLE windows and
 * non-conflicting writes contribute exactly 0. */
uint64_t dsp54_hpi_conflicts_total(const Dsp54 *d) { return d ? d->hpi_conflicts_total : 0; }
uint64_t dsp54_hpi_stall_pending(const Dsp54 *d) { return d ? d->hpi_stall_pending : 0; }
int dsp54_hpi_take_stall(Dsp54 *d, int budget) {
    uint64_t take;
    if (!d || budget <= 0 || !d->hpi_stall_pending)
        return 0;
    take = d->hpi_stall_pending < (uint64_t)budget ? d->hpi_stall_pending : (uint64_t)budget;
    d->hpi_stall_pending -= take;
    d->hpi_conflicts_total += take;
    /* DSP54_HPI_REPORT=1 (diag-gated observer readout): threshold-sampled cumulative
     * applied-stall total. Default off; the counter itself is always maintained. */
    { static int rep = -1; static uint64_t next_at = 4096;
      if (rep < 0) rep = getenv("DSP54_HPI_REPORT") ? 1 : 0;
      if (rep && d->hpi_conflicts_total >= next_at) {
          fprintf(stderr, "[dsp54] HPI-REPORT conflicts-stalled=%llu pending=%llu\n",
                  (unsigned long long)d->hpi_conflicts_total,
                  (unsigned long long)d->hpi_stall_pending);
          next_at = d->hpi_conflicts_total + 4096; } }
    return (int)take;
}
void dsp54_hpi_drop_stall(Dsp54 *d) { if (d) d->hpi_stall_pending = 0; }

void dsp54_set_pc(Dsp54 *d, uint16_t pc) { if (d && d->s) c54x_set_initial_pc(d->s, pc); }

/* Warm boot — faithful C54x reset of the CPU registers/status (PC=0xFF80, INTM=1, IFR=0, IPTR=0x1FF,
 * PMST=0xFFA8/OVLY=1, sane ST0/ST1/SP/AR) but PRESERVING DARAM [0x80,0x2800). Models the MCU's
 * post-upload reset cycle (0x20002 0->0->1, ~120M): TI C54x reset forces PC->0xFF80 and resets the
 * CPU state, but does NOT clear RAM — so the verified/uploaded code in DARAM survives and loader1's
 * 2nd pass runs on it. c54x_reset() does the register reset but ALSO copies prog[0x7080+] into DARAM
 * (the bootloader ROM->DARAM step), clobbering it — so snapshot+restore both OVLY stores (data[] and
 * api_ram) around it. Without this the warm boot only set PC and re-entered 0xFF80 carrying stale
 * mid-execution registers -> PMST/OVLY wrong -> DSP ran DROM garbage (0xDExx) / wedged at 0xFFC0. */
void dsp54_warm_reset(Dsp54 *d, uint16_t pc) {
    if (!d || !d->s) return;
    static uint16_t save_data[0x2800u - 0x80u];
    static uint16_t save_api[C54X_API_SIZE];
    for (uint32_t k = 0x80u; k < 0x2800u; k++) save_data[k - 0x80u] = d->s->data[k];
    for (uint32_t k = 0; k < C54X_API_SIZE; k++) save_api[k] = d->api_ram[k];
    c54x_reset(d->s);                                  /* clean regs: PMST=0xFFA8(OVLY=1), INTM=1, ... */
    for (uint32_t k = 0x80u; k < 0x2800u; k++) d->s->data[k] = save_data[k - 0x80u];
    for (uint32_t k = 0; k < C54X_API_SIZE; k++) d->api_ram[k] = save_api[k];
    c54x_set_api_ram(d->s, d->api_ram);                /* re-point (c54x_reset may have dropped it) */
    c54x_set_initial_pc(d->s, pc);
    c54x_mark_warm(1);                                 /* arm the SPUNDER run-mode stack-underflow probe */
    /* Clear the PC histogram at the loader1->run-mode transition so a PCHIST dump
     * reflects RUN-MODE activity only. The cold-boot loader1 CRC verification
     * (~524k hits at 0x8031, dsp_steps 37k-865k) otherwise dominates the cumulative
     * top-30 and masks the real run-mode hot loops (it misled a 2026-06-12 analysis).
     * Default ON; DSP54_PCHIST_KEEPBOOT=1 keeps the old cumulative-from-cold behaviour. */
    { static int keepboot = -1;
      if (keepboot < 0) keepboot = getenv("DSP54_PCHIST_KEEPBOOT") ? 1 : 0;
      if (!keepboot) c54x_reset_pc_histogram(); }
    /* The reboot restarts the CPU: notify the tape layer last so the RESET
     * marker is stamped after every bus event the reset produced. c54x_reset
     * also exits IDLE, so a parked core wakes here. */
    if (dsp54_tape_mark_reset)
        dsp54_tape_mark_reset(d);
}

/* Cold release (first MCU reset release): enter the reset vector without a
 * CPU register reset — the upload runs on entry — notifying the tape layer.
 * Split out of the mad2 release edge so the reset-marker contract is
 * unit-testable without the full machine. */
void dsp54_cold_release(Dsp54 *d, uint16_t pc)
{
    if (!d)
        return;
    dsp54_set_pc(d, pc);
    if (dsp54_tape_mark_reset)
        dsp54_tape_mark_reset(d);
}

/* DSP54_UNIDARAM: collapse the OVLY window [0x800,0x2800) to a single store (api_ram) shared by
 * program-fetch, DSP data access, and the MCU HPI window — the faithful C54x OVLY + HPI dual-port
 * model. */
void dsp54_set_ovly_unified(Dsp54 *d, int on) { if (d && d->s) c54x_set_ovly_unified(d->s, on); }
void dsp54_set_ovly_end(Dsp54 *d, uint16_t end) { if (d && d->s) c54x_set_ovly_end(d->s, end); }
void dsp54_set_program_page1(Dsp54 *d, int on) { if (d && d->s) c54x_set_program_page1(d->s, on); }
void dsp54_set_c542(Dsp54 *d, int on) {
    if (!d || !d->s) return;
    /* ROM6 cold-boot PROM0[0x7080..]->DARAM[0x80..] copy (the c54x_reset step,
     * scoped back ON for ROM6 by the c542 gate there): the lifecycle sets c542
     * AFTER dsp54_create's internal reset — which therefore skipped under
     * NOXPC — so populate here on the 0->1 transition, before any MCU upload
     * or DSP store can exist. Exact same range + api_ram mirror as c54x_reset.
     * Transition-guarded so a repeat set can never clobber live DARAM. ROM4
     * (c542 never set) is untouched: still skips, still powers up clean. */
    int was = d->s->c542;
    c54x_set_c542(d->s, on);
    if (on && !was) {
        for (int i = 0; i < 0x2780; i++) {
            uint16_t addr = (uint16_t)(0x0080 + i);
            uint16_t val = d->s->prog[0x7080 + i];
            d->s->data[addr] = val;
            if (addr >= C54X_API_BASE && addr < C54X_API_BASE + C54X_API_SIZE)
                d->api_ram[addr - C54X_API_BASE] = val;
        }
    }
}

void dsp54_set_data_write_cb(Dsp54 *d, Dsp54DataWriteCb cb, void *opaque)
{
    if (d && d->s)
        c54x_set_data_write_cb(d->s, cb, opaque);
}

void dsp54_set_data_write_interest(Dsp54 *d, const uint64_t *bitmap)
{
    if (d && d->s)
        c54x_set_data_write_interest(d->s, bitmap);
}

int dsp54_core_snapshot_save(Dsp54 *d, const char *path) {
    if (!d || !d->s || !path) return -1;
    return c54x_snapshot_save(d->s, d->api_ram, path);
}

int dsp54_core_snapshot_load(Dsp54 *d, const char *path) {
    if (!d || !d->s || !path) return -1;
    return c54x_snapshot_load(d->s, d->api_ram, path);
}

#ifdef DSP54_TEST_HOOKS
void dsp54_test_data_store(Dsp54 *d, uint16_t addr, uint16_t val)
{
    if (d && d->s)
        c54x_test_data_store(d->s, addr, val);
}

int dsp54_test_snapshot_roundtrip(Dsp54 *d, const char *path)
{
    if (!d || !d->s || !path)
        return -1;
    if (c54x_snapshot_save(d->s, d->api_ram, path) != 0)
        return -1;
    return c54x_snapshot_load(d->s, d->api_ram, path);
}
#endif

void dsp54_host_interrupt_evidence(Dsp54 *d, int vec,
                                   C54xIrqEdgeEvidence evidence)
{
    if (!d || !d->s || vec < 16 || vec >= 32)
        return;
    if (dsp54_tape_mark_irq_evidence)
        dsp54_tape_mark_irq_evidence(d, vec, evidence);
    c54x_interrupt_evidence(d->s, vec, vec - 16, evidence);
}

void dsp54_host_interrupt_native(Dsp54 *d, int vec)
{
    if (!d || !d->s || vec < 0 || vec >= 32)
        return;
    if (dsp54_tape_mark_int)
        dsp54_tape_mark_int(d, vec);
    int imr_bit = (vec >= 16 && vec < 32) ? (vec - 16) : 0;
    c54x_interrupt_ex(d->s, vec, imr_bit);
}

void dsp54_host_interrupt(Dsp54 *d, int vec) {
    /* Host input never changes the guest-selected vector placement. */
    dsp54_host_interrupt_native(d, vec);
}

void dsp54_interrupt_unmask(Dsp54 *d, int vec) {
    if (!d || !d->s || vec < 16 || vec >= 32) return;
    d->s->imr |= (uint16_t)(1u << (vec - 16));
}

int dsp54_interrupt_busy(const Dsp54 *d, int vec) {
    if (!d || !d->s || vec < 16 || vec >= 32) return 1;
    int imr_bit = vec - 16;
    if (d->s->st1 & ST1_INTM) return 1;
    c54x_irq_require_known(d->s, (uint16_t)(1u << imr_bit),
                           C54X_IRQ_CONTRACT_ACCEPT);
    return !!(d->s->ifr & (1u << imr_bit));
}

void dsp54_interrupt_clear(Dsp54 *d, int vec) {
    if (!d || !d->s || vec < 16 || vec >= 32) return;
    c54x_ifr_clear_known(d->s, (uint16_t)(1u << (vec - 16)));
}

void dsp54_set_port_io(Dsp54 *d,
                       uint16_t (*port_read)(void *, uint16_t),
                       void     (*port_write)(void *, uint16_t, uint16_t),
                       void *opaque) {
    d->port_read  = port_read;
    d->port_write = port_write;
    d->port_write_with_pc = NULL;
    d->opaque     = opaque;
}

void dsp54_set_port_io_with_pc(
    Dsp54 *d, uint16_t (*port_read)(void *, uint16_t),
    void (*port_write)(void *, uint16_t, uint16_t, uint16_t), void *opaque)
{
    d->port_read = port_read;
    d->port_write = NULL;
    d->port_write_with_pc = port_write;
    d->opaque = opaque;
}

void *dsp54_port_opaque(const Dsp54 *d)
{
    return d ? d->opaque : NULL;
}

/* Dump live DSP memory (BE words) for offline disassembly. prog[]=program space,
 * data[]=data space (the OVLY DARAM [0x80,0x2800) where the scheduler/handlers run). */
void dsp54_dump_mem(const Dsp54 *d, const char *prog_path, const char *data_path,
                    uint32_t data_words) {
    if (prog_path) {
        FILE *f = fopen(prog_path, "wb");
        if (f) { for (uint32_t i = 0; i < C54X_PROG_SIZE; i++) {
                     uint8_t b[2] = { (uint8_t)(d->s->prog[i] >> 8), (uint8_t)d->s->prog[i] };
                     fwrite(b, 1, 2, f); } fclose(f); }
    }
    if (data_path) {
        if (data_words == 0 || data_words > C54X_DATA_SIZE) data_words = C54X_DATA_SIZE;
        FILE *f = fopen(data_path, "wb");
        if (f) { for (uint32_t i = 0; i < data_words; i++) {
                     uint8_t b[2] = { (uint8_t)(d->s->data[i] >> 8), (uint8_t)d->s->data[i] };
                     fwrite(b, 1, 2, f); } fclose(f); }
    }
}

/* Snapshot the whole DSP core (regs + prog + data + the api_ram OVLY window)
 * for fast standalone replay via tools/dsp/dsp_replay.c. */
int dsp54_snapshot(const Dsp54 *d, const char *path) {
    return c54x_snapshot_save(d->s, d->api_ram, path);
}

void dsp54_status(const Dsp54 *d, Dsp54Status *out) {
    if (!out) return;
    if (!d || !d->s) { memset(out, 0, sizeof *out); return; }
    const C54xState *s = d->s;
    out->pc   = (uint16_t)s->pc;
    out->imr  = s->imr;
    out->ifr  = s->ifr;
    out->ifr_known = (uint16_t)~s->ifr_unknown;
    out->st1  = s->st1;
    out->pmst = s->pmst;
    out->sp   = s->sp;
    out->idle = s->idle ? 1 : 0;
    for (int i = 0; i < 8; i++) out->ar[i] = s->ar[i];
    out->st0   = s->st0;
    out->acc_a = (uint32_t)(s->a & 0xFFFFFFFF);
    out->xpc   = s->xpc;
}

uint32_t dsp54_insn_count(const Dsp54 *d) {
    if (!d || !d->s)
        return 0u;
    return d->s->insn_count;
}

uint16_t dsp54_data_peek(const Dsp54 *d, uint16_t addr) {
    // The DSP core executes window accesses [0x800,0x2800) against api_ram[] (OVLY/HPI), NOT
    // data[]. Reading data[] here returned a PHANTOM copy that diverges from what the DSP uses —
    // so window-cell diagnostics (ring ptrs 0x8E4/0x8E5, gates 0x866/0x195C/0x12C8) were wrong.
    // Read the SAME store the DSP does. (Diagnostic helper only — no effect on execution.)
    return d && d->s ? c54x_data_peek(d->s, addr) : 0u;
}

/* Poke a word into the DSP's API-RAM (the shared MCU<->DSP window backing store) at
 * window offset woff (= MCU word index = DSP addr - 0x800). Lets the bridge deliver the
 * MCU's mailbox/command writes to the exact cells the DSP dequeues from (api_ram), which
 * the default data[]-only write path does not. See mad2_dsp_c54x.c DSP54_CMDBRIDGE. */
void dsp54_api_poke(Dsp54 *d, uint16_t woff, uint16_t val) {
    if (woff < C54X_API_SIZE) {
        d->api_ram[woff] = val;
    }
}

/* Poke a word into the DSP's DARAM data space (the OVLY FETCH source). For [0x800,0x2800) also
 * mirror it into api_ram, because the core routes DSP *fetches* to data[] but DSP *data-reads*
 * of that range to api_ram[] — on silicon both are the same OVLY DARAM, so keeping them coherent
 * models the single physical memory. Used to scatter the MCU's uploaded code blocks to their
 * dest (see the 0x20002 reset-release handler in mad2_dsp_c54x.c). */
void dsp54_data_poke(Dsp54 *d, uint16_t addr, uint16_t val) {
    if (!d || !d->s) return;
    // DSP54_PLACELOG=1: tag GLUE writes to the block run-homes. If our code (data_poke) ever
    // writes loader2(0xD80)/IVT(0xD00)/scheduler(0x926)/loader1(0xF00), the EMULATOR is arranging
    // blocks — NOT the real DSP. The DSP core's own stores do NOT go through here, so silence at a
    // home that nonetheless gets populated = the real loader1 scattered it. (Settles "who moved the
    // uploaded blocks?")
    { static int pl = -1; if (pl < 0) pl = getenv("DSP54_PLACELOG") ? 1 : 0;
      if (pl && (addr==0xD00u||addr==0xD80u||addr==0x926u||addr==0xF00u)) {
          static int n = 0; if (n++ < 64)
              fprintf(stderr, "[dsp54] PLACELOG: GLUE data_poke DSP[0x%04X]=0x%04X (emulator arranged this, not the DSP)\n", addr, val); } }
    d->s->data[addr] = val;
    if (addr >= 0x0800u && (uint32_t)(addr - 0x0800u) < C54X_API_SIZE) {   /* api_ram is an inline array (always present) */
        d->api_ram[addr - 0x0800u] = val;
    }
}
