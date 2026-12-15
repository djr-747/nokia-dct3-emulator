/* dsp54_bridge_cobba: RF port-0x27 / codec-port adapters (Unit 11 item 3).
 * Extracted verbatim from the bridge body; all adapter state is context-owned
 * (Dsp54CobbaRegs / Dsp54CobbaPar).  GSM/BTS time, synthetic I/Q generation,
 * RF FIFOs and PCM ownership remain in src/mad2/cobba.c; this TU only adapts
 * DSP ports to those services. */
#include "dsp54_bridge_internal.h"
#include "dsp54_bridge_diag.h"
#include "hw/mad2/mad2.h"
#include "hw/cobba/cobba_audio.h"
#include "mad2/cobba.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_hpi.h"
#include "services/cobba_serial.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);
#include "dsp54_bridge_prelude.h"

// === COBBA serial protocol (RE'd 2026-06-11, dsp_prom.s54 0x465C/0x4610/0x4604) ===========
// The DSP↔COBBA serial link is a register-addressed transfer over I/O ports 0x2C (select) and
// 0x2D (data + bit12 busy/ready flag). Decoded from the silicon:
//
//   0x465C  READ primitive   : poll port 0x2D until bit12 CLEAR (ready); write port 0x2C =
//                              (reg | 0x10)  [bit4 SET = READ]; delay 14; read port 0x2D until
//                              bit12 CLEAR -> A = 12-bit data (bit12 = valid flag).
//   0x4604  WRITE primitive  : write port 0x2D = data; clear bit4 of the select word; write
//                              port 0x2C = (reg & ~0x10)  [bit4 CLEAR = WRITE].
//   0x4610  reader           : sets port0 |= 0x0C (COBBA chip-enable); [0x21A1]&2 picks SINGLE
//                              (0x462A: one 0x465C) vs MULTI (0x462E: handshake via STATUS reg
//                              0x0D — wait (reg0xD & 3)==0, send, wait (reg0xD & 0x0C)==0x0C,
//                              then read reg); 0x4650 sign-extends the 12-bit value (bit11).
//
// So: port 0x2C low nibble = register address, bit4 = R/W (1 read / 0 write). The 12-bit ADC
// value comes back on port 0x2D with bit12 always reading 0 here (instant ready -> the bring-up
// spin 0x45F8 and the 0x465C/0x466F polls all exit immediately). The self-test measurement
// (0x4AE1) reads regs 0 (enable), 5, 6 (the 12-bit AGC/AFC/reference ADC values), 0 (disable).
// The MULTI path also transfers STATUS reg 0x0D, which must read (b&3)==0 and (b&0x0C)==0x0C
// to clear the handshake -> reg[0x0D] = 0x0C (idle: ready to accept + done).
//
// LD #k8u,B is right-justified. At 0x4AE9 the register number must land
// in BL for port 0x2C at 0x465C. Registers 5 and 6 supply the nominal ADC
// values 0x160 and 0x010 in the subcommand 0x13 measurement (header 0x340E,
// MCU validator 0x258968).
//
// LIMITATION (un-paged overlay): COBBA's reg5/reg6 feed only the 0x13/0x258968 report. The
// *subcmd-0x16* 52-byte report (header 0x3532, validator 0x258B60) is not covered: its builder
// 0x4B73 copies 11 words from AR2 = the MDISND command ring, which `call 0x250b` should repoint to
// a real measurement buffer — but 0x250b is a RESIDENT NO-OP STUB in our image (the acquisition
// overlay is never demand-paged in), so the 0x16 report reads ring garbage (verified C9F4 CD44 …
// at 0x4B86). Modelling it properly needs the 0x250b acquisition overlay block (not on hand).
// Do NOT close the gap by staging the report's wire bytes: that buffer (0x1202..0x1207) is the one
// the ROM's own SIMlock decode writes, so patching the output destroys the genuine local-security
// record and holds the phone on the lock screen.

void cobba_lazy(void) {
    if (g_cobba.init) return;
    g_cobba.init = 1;
    // Nominal no-signal self-test ADC defaults. The cmd-0x70 self-test reads reg5 then reg6 and
    // packs them (0x4AEA/0x4AF5) into the measurement report; the MCU validator (0x258B60) range-
    // checks the resulting buf[12,13]/buf[20,21] -> the low-band accept needs the *builder source*
    // word[0]=0x0010, word[4]=0x0160. Default reg
    // values + STATUS reg 0x0D = 0x0C (handshake idle). Override any reg via DSP54_COBBA_REG<n>.
    // These are MODELED defaults shared with offline provisioning (cobba_serial.h) — not a
    // serial baked into the mask ROM. The resident 4AC7 handler packs them as
    // w0=(reg5&0xFFF)>>4, w1=reg6&0xFFF into data 1F0C/1F0D (serial 00160010).
    g_cobba.reg[5] = COBBA_REG5_DEFAULT; g_cobba.reg[6] = COBBA_REG6_DEFAULT;
    g_cobba.reg[0x0D] = 0x000C;
    for (int i = 0; i < COBBA_NREG; i++) {
        char k[24]; snprintf(k, sizeof k, "DSP54_COBBA_REG%d", i);
        const char *v = getenv(k);
        if (v && *v)
            __atomic_store_n(&g_cobba.reg[i], (uint16_t)strtol(v, NULL, 0), __ATOMIC_RELAXED);
    }
    { const char *v = getenv("DSP54_COBBA_REG5"); g_cobba.pin_reg5 = (uint8_t)((v && *v) ? 1 : 0); }
    { const char *v = getenv("DSP54_COBBA_REG6"); g_cobba.pin_reg6 = (uint8_t)((v && *v) ? 1 : 0); }
    /* ROM4's identity reader sets reg0 bit 2, reads regs 5/6, then clears the
     * bit.  Capture those words once after overrides so later normal-register
     * writes (including the observed runtime reg6=2) cannot alter the identity
     * bank exposed during that firmware-selected window. */
    g_cobba.identity_reg5 = g_cobba.reg[5] & 0x0FFFu;
    g_cobba.identity_reg6 = g_cobba.reg[6] & 0x0FFFu;
    const uint8_t *board_msid = model_board_cobba_msid(
        g_bc->owner ? g_bc->owner->model : NULL);
    if (board_msid && !g_cobba.pin_reg5 && !g_cobba.pin_reg6) {
        uint8_t serial[4];
        if (cobba_serial_resolve_msid(board_msid, serial))
            cobba_serial_regs(serial, &g_cobba.identity_reg5, &g_cobba.identity_reg6);
    }
    if (g_cobbalog < 0) g_cobbalog = getenv("DSP54_COBBALOG") ? 1 : 0;
}

uint16_t cobba_serial_read_value(const Dsp54CobbaRegs *state)
{
    unsigned reg = state->addr & (COBBA_NREG - 1u);
    uint16_t value;
    if ((state->reg[0] & 0x0004u) && reg == 5u)
        value = state->identity_reg5;
    else if ((state->reg[0] & 0x0004u) && reg == 6u)
        value = state->identity_reg6;
    else
        value = (uint16_t)(state->reg[reg] & 0x0FFFu);
    return value;
}

void cobba_parallel_latch_write(Dsp54CobbaPar *state, uint16_t port,
                                uint16_t value)
{
    if (port >= 0x30u && port <= 0x3fu) {
        state->latch[port - 0x30u] = value;
        ++state->nwr_port;
    }
}

void cobba_serial_select(Dsp54CobbaRegs *state, uint16_t select,
                         uint16_t write_data)
{
    state->addr = (uint16_t)(select & 0x0Fu);
    state->rw = (select & 0x10u) ? 1 : 0;
    if (!state->rw)
        __atomic_store_n(&state->reg[state->addr], write_data, __ATOMIC_RELAXED);
    /* Complete ordinary reads; polling the status latch cannot create a
     * fresh transaction after firmware clears its completion bits. */
    else if (state->addr != 0x0Du)
        state->reg[0x0D] = (uint16_t)((state->reg[0x0D] & ~0x0003u) | 0x000Cu);
}

void dsp54_bridge_cobba_select(Dsp54BridgeCtx *ctx, uint16_t select)
{
    Dsp54CobbaRegs *regs = &ctx->cobba_regs;
    const uint16_t data = ctx->sem.cobba_p2d_last;
    const bool bias_edge = (select & 0x1fu) == 8u &&
        cobba_audio_auxout_on(regs->reg[8]) != cobba_audio_auxout_on(data);
    cobba_serial_select(regs, select, data);
    /* The MA4 HookDet comparator follows AUXOUT while the button is held.
     * Host plug and button changes join the DSP domain before updating it. */
    if (bias_edge && ctx->tick_svc.irq.raise_irq && ctx->owner && ctx->owner->model &&
        ctx->owner->model->audio_connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET &&
        (ctx->owner->audio_accessory & MAD2_ACCESSORY_HOOK_PRESSED))
        ctx->tick_svc.irq.raise_irq(ctx->tick_svc.irq.ctx, 5);
}

/* Tuned-power carrier→measurement join (v2: gated on tuned, not locked).
 * The DSP-visible measurement cells (PAR meas_a/b, status-done bit;
 * serial reg5/6) otherwise hold static model defaults with no
 * carrier-derived writer: synth_tune() updates RF lock/handset state
 * only.  The looser 3210 ROM discipline passes on the defaults; the
 * gated 6150 discipline (AR3-commit/0x195D-bit8) needs carrier-derived
 * values that never arrive, so its ROM posts op83 7F7F and the MCU never
 * arms op4A.  v1 gated on the SCH-proven lock, but locks arrive
 * off-serving while the scan measures unlocked, so the serving window
 * never latched on the original variant.
 *
 * Real COBBA RSSI is pre-detection energy: it reflects the tuned carrier
 * whether or not sync lock holds.  The DSP ROM's own gating (the
 * AR3-commit check, 0x195D-bit8) decides validity — the bridge models the
 * REGISTER, not the verdict.  So latch carrier-derived codes whenever the
 * tuned carrier is in the cell table above the noise floor, locked or
 * not.  A dead-air tune (the tuned carrier itself unknown or at/below
 * the floor) presents floor/unknown instead of a stale-strong hold, so
 * the ROM's neighbor-excursion scan reads the dead carrier as dead and
 * tunes back.  An off-tune probe (a channel argument other than the
 * tuned carrier) HOLDS the last latched conversion once one has latched
 * (meas_latched): real COBBA result registers never self-clear on
 * retune.  With no valid latch ever, the static defaults stand as
 * before.  Called in/after synth_tune (every tune surfaces its own
 * carrier power) and at the bridge-visible SCH-handoff lock edges
 * (idempotent recompute of the same tune).
 *
 * DONE-bit authority: the pa4 measurement engine alone publishes the
 * 0x195D done bits on dwell completion — for a valid tuned carrier and
 * for dead air alike (dead air completes with DONE plus floor codes) —
 * and the ROM's own commit clears the consumed bit.  Neither the latch
 * nor the hold path touches 0x195D; the hold path additionally leaves
 * par->status untouched (the latched result-available state persists)
 * rather than re-arming or clearing it.
 *
 * The 14-bit AGC cell (port 0x0D) is deliberately NOT joined: it feeds the
 * closed-loop TX power control ahead of every TXC/AFC DAC update, and that
 * loop is characterized around the 0x160 nominal — surfacing carrier power
 * there vetoes uplink emission entirely (3210: RACH never fires, no IA/LU;
 * pinning AGC back to 0x160 restores baseline-exact registration).
 * Codes stay in the nominal scale family (base 0x160, the no-signal
 * self-test vector): 8 ADC codes per dB above the floor for the 12-bit
 * meas cells, and a 1/16-dB trim above the 0x010 reference for reg6.
 * Explicit env overrides pin their field and are never overwritten. */
#define COBBA_MEAS_JOIN_BASE 0x0160u
#define COBBA_MEAS_JOIN_DB_STEP 8

/* Dead-air presentation shared by the meas join and the pa4 engine
 * drain: the tuned carrier has no valid conversion, so the DSP-visible
 * cells read floor/unknown — exactly the state a fresh context shows
 * before any latch (meas 0, status 0x40, nominal AGC, default reg5/6) —
 * instead of a stale-strong hold. Explicit env pins still win. */
static void cobba_meas_present_floor(struct Dsp54BridgeCtx *ctx)
{
    Dsp54CobbaPar *par;
    Dsp54CobbaRegs *regs;

    cobba_par_lazy();
    cobba_lazy();
    par = &ctx->cobba_par;
    regs = &ctx->cobba_regs;
    if (!par->pin_meas_a)
        par->meas_a = 0u;
    if (!par->pin_meas_b)
        par->meas_b = 0u;
    if (!par->pin_agc)
        par->agc = 0x0160u;
    if (!par->pin_status)
        par->status = 0x0040u;
    if (!regs->pin_reg5)
        regs->reg[5] = COBBA_REG5_DEFAULT;
    if (!regs->pin_reg6)
        regs->reg[6] = COBBA_REG6_DEFAULT;
}

/* Tuned-carrier validity predicate shared by the meas join and the pa4
 * measurement engine: the channel must be the currently tuned carrier,
 * present in the cell table, and above the noise floor. Out-only `dbm`
 * carries the carrier power on success. Takes the owning radio port —
 * never a bare RF-state reference (radio-ownership gate). */
static int cobba_tuned_carrier_dbm(const DspRadioPort *radio,
                                   uint16_t channel, int *dbm_out)
{
    int i;

    if (!radio || !radio->rf ||
        channel != radio->rf->handset.synth_arfcn)
        return 0;
    for (i = 0; i < radio->rf->radio.ncells; i++) {
        if (radio->rf->radio.cell_arfcn[i] == channel) {
            int dbm = radio->rf->radio.cell_dbm[i];
            if (dbm > radio->rf->observer.noise_dbm) {
                if (dbm_out)
                    *dbm_out = dbm;
                return 1;
            }
            return 0;
        }
    }
    return 0;
}

void cobba_meas_join_update(struct Dsp54BridgeCtx *ctx, uint16_t channel)
{
    Dsp54CobbaPar *par;
    Dsp54CobbaRegs *regs;
    int dbm = 0, delta;
    uint16_t meas12, reg6;

    if (!ctx)
        return;
    if (!ctx->tick_svc.radio.rf)
        return;
    cobba_par_lazy();
    cobba_lazy();
    par = &ctx->cobba_par;
    regs = &ctx->cobba_regs;
    if (cobba_tuned_carrier_dbm(&ctx->tick_svc.radio, channel, &dbm)) {
        {
            int code;
            delta = dbm - ctx->tick_svc.radio.rf->observer.noise_dbm;
            code = (int)COBBA_MEAS_JOIN_BASE + delta * COBBA_MEAS_JOIN_DB_STEP;
            if (code > 0x0FFF)
                code = 0x0FFF;
            meas12 = (uint16_t)code;
            code = 0x0010 + (delta >> 4);
            if (code > 0x0FFF)
                code = 0x0FFF;
            reg6 = (uint16_t)code;
            if (!par->pin_meas_a)
                par->meas_a = meas12;
            if (!par->pin_meas_b)
                par->meas_b = meas12;
            if (!par->pin_status)
                par->status |= 0x0040u;
            if (!regs->pin_reg5)
                regs->reg[5] = meas12;
            if (!regs->pin_reg6)
                regs->reg[6] = reg6;
            par->meas_latched = 1;
            return;
        }
    }
    if (channel == ctx->tick_svc.radio.rf->handset.synth_arfcn) {
        /* Dead-air tune: the excursion target itself has no valid
         * conversion, so present floor/unknown instead of holding a
         * stale-strong latch — the ROM's neighbor scan would otherwise
         * read the serving cell's codes for a dead carrier and never
         * tune back. */
        cobba_meas_present_floor(ctx);
        return;
    }
    if (par->meas_latched) {
        /* Off-tune probe hold: a query about a channel other than the
         * tuned one leaves the last latched conversion in place (real
         * hardware never self-clears result registers on retune). The
         * AGC restore below remains the RF-independent `0x0160` placeholder
         * noted at initialization; actual PA13 acquisition is unmodeled. */
        if (!par->pin_agc)
            par->agc = 0x0160u;
        return;
    }
    if (!par->pin_meas_a)
        par->meas_a = 0u;
    if (!par->pin_meas_b)
        par->meas_b = 0u;
    if (!par->pin_agc)
        par->agc = 0x0160u;
    if (!par->pin_status)
        par->status = 0x0040u;
    if (!regs->pin_reg5)
        regs->reg[5] = COBBA_REG5_DEFAULT;
    if (!regs->pin_reg6)
        regs->reg[6] = COBBA_REG6_DEFAULT;
}

/* ---- pa4-strobed measurement-engine completion (device state) ----
 * Strobe signature: setup words 0x31 -> 0x32 -> pa4 as consecutive port
 * writes with small instruction gaps. (Note on units: older notes write
 * this as "pa49/50/4" — that is the disassembler's DECIMAL print of the
 * same hex ports 0x31/0x32/0x04; always verify against the raw PA words.)
 * Shapes sharing it: the resident-ROM paths (0x36F6/0x3706: PORTW 0x31,
 * PORTW 0x32, PORTW 0x04 — read back from firmware/dsp/rom4/program.be16)
 * and the 3210 uploaded split-handler poke (same 0x31/0x32/0x04 ports —
 * see the NSE-8 op02-handler block disassembly in re/dsp/block01.asm
 * around 0x16f0, and). Synth
 * PLL programming ends in pa0C and recurrent pa4 churn lacks the setup
 * prefix, so neither arms the engine. The ROM links have two NOPs
 * between posts, inside the 16-clock gap bound. */
void cobba_meas_engine_on_write(struct Dsp54BridgeCtx *ctx, uint16_t pa,
                                uint32_t clock)
{
    Dsp54MeasEngine *eng;

    if (!ctx)
        return;
    eng = &ctx->meas_engine;
    if (eng->stage == 1 && pa == 0x32u &&
        clock - eng->seq_clock <= COBBA_MEAS_ENGINE_SEQ_GAP) {
        eng->stage = 2;
    } else if (eng->stage == 2 && pa == 0x04u &&
               clock - eng->seq_clock <= COBBA_MEAS_ENGINE_SEQ_GAP) {
        /* Complete strobe: a re-strobe while armed supersedes the pending
         * measurement with a fresh deadline. */
        eng->stage = 0;
        eng->armed = 1;
        eng->deadline_clock = clock + COBBA_MEAS_ENGINE_DWELL_CLOCKS;
    } else if (pa == 0x31u) {
        eng->stage = 1;
    } else {
        /* Any other write — including a stale prefix link or the synth
         * path's pa0C tail — breaks the chain. */
        eng->stage = 0;
    }
    eng->seq_pa = pa;
    eng->seq_clock = clock;
}

void cobba_meas_engine_drain(struct Dsp54BridgeCtx *ctx, uint32_t clock)
{
    Dsp54MeasEngine *eng;

    if (!ctx)
        return;
    eng = &ctx->meas_engine;
    if (!eng->armed || (int32_t)(clock - eng->deadline_clock) < 0)
        return;
    eng->armed = 0;
    /* Completion is independent of signal strength. The RAM flag shares
     * the word with ROM-owned state and the radio supplies floor data
     * when no carrier is present. */
    if (ctx->dsp && ctx->tick_svc.radio.rf) {
        dsp54_daram_set_bits(ctx->dsp, 0x195Du, COBBA_MEAS_ENGINE_DONE_BITS);
        if (!cobba_tuned_carrier_dbm(&ctx->tick_svc.radio,
                                     ctx->tick_svc.radio.rf->handset.synth_arfcn, NULL))
            cobba_meas_present_floor(ctx);
    }
}

// === COBBA PARALLEL (the MAD "MFI" block — Interface to COBBA AD/DA) =======================
// RE: docs/research/cobba-parallel-interface.md.  The MFI datapath is exposed
// through DSP I/O ports 0x30-0x3C plus the 14-bit AGC ADC on port(0Dh):
//     0x38 R = bus status/handshake (bit7 = busy/data-available; the poll 0x41AD spins while
//              bit7 SET -> model returns READY, bit7 clear)
//     0x39 R = RX I/Q burst samples (no RF -> silence; DSP54_COBBA_IQ=<hex> injects a constant)
//     0x3A/0x3B R = AGC/measurement readback A/B (0x4150 bias-folds them; nominal defaults)
//     0x0D R = 14-bit AGC ADC (0x44DC double-read, mask 0x3FFF @0x44DF; read by the closed-loop
//              power control before every TXC/AFC DAC pair and by self-test sub-0x14 0x4B1F)
//     0x30-0x3C W = latched (TXC/AFC DAC pair 0x31/0x32, strobes 0x3C, mode 0x30/0x34) for
//              logging/inspection. Write-sinks at no-RF standby (canonical doc peripheral map).
// MMR 0x22/0x32 are C54x SPC0/SPC1, not MFI frames. Their passive observer
// copies share this snapshot-compatible adapter but never drive MFI behavior.
// Enable: DSP54_COBBAPAR=1, or implied by DSP54_COBBA (one chip; =0 opts the parallel half out).
// Default OFF -> behaviour identical to the historical write-sink model.

void cobba_par_lazy(void) {
    if (g_cobba_par.init) return;
    g_cobba_par.init = 1;
    const char *p = getenv("DSP54_COBBAPAR");
    g_cobba_par.on = (p && *p) ? atoi(p) : dsp54_faithful("DSP54_COBBA");
    // UNFAITHFULL: RF-independent nominal AGC default `0x0160`. The real COBBA
    // AGC/PA13 value and conversion timing are not modeled; ROM6 reads PA13 during
    // acquisition. `cobba_meas_join_update()` restores this default in both no-pin
    // RF-refresh paths. Treat it as a placeholder, not a physical sample.
    // Override with DSP54_COBBA_AGC for explicit experiments.
    g_cobba_par.agc = 0x0160;
    // An enabled, zero-latency COBBA has a completed measurement/result available.
    // ROM4's wait helper masks 0x60 and the xCCH builder requires a non-zero result;
    // returning the historical literal zero incorrectly labels serving BCCH as a
    // duplicate-context report. Bit 4 is a DSP-written path selector and is composed
    // from the port latch at read time below.
    g_cobba_par.status = 0x0040;
    { const char *v = getenv("DSP54_COBBA_AGC");   g_cobba_par.pin_agc = (uint8_t)((v && *v) ? 1 : 0); if (v && *v) g_cobba_par.agc    = (uint16_t)(strtol(v,0,0) & 0x3FFF); }
    { const char *v = getenv("DSP54_COBBA_STATUS"); g_cobba_par.pin_status = (uint8_t)((v && *v) ? 1 : 0); if (v && *v) g_cobba_par.status = (uint16_t)(strtol(v,0,0) & 0x00E0); }
    { const char *v = getenv("DSP54_COBBA_MEASA"); g_cobba_par.pin_meas_a = (uint8_t)((v && *v) ? 1 : 0); if (v && *v) g_cobba_par.meas_a = (uint16_t)(strtol(v,0,0) & 0x0FFF); }
    { const char *v = getenv("DSP54_COBBA_MEASB"); g_cobba_par.pin_meas_b = (uint8_t)((v && *v) ? 1 : 0); if (v && *v) g_cobba_par.meas_b = (uint16_t)(strtol(v,0,0) & 0x0FFF); }
    { const char *v = getenv("DSP54_COBBA_IQ");    if (v && *v) g_cobba_par.iq     = (uint16_t)strtol(v,0,0); }
    if (g_cobbalog < 0) g_cobbalog = getenv("DSP54_COBBALOG") ? 1 : 0;
}

/* p3C phases used by the resident block transfer:
 *   3 -> 5, twelve p39 writes, FFFC -> 2     (write/check)
 *   3 -> 7, three p39 reads, 2                (readback)
 * The same ports carry the six-word A5 request and its 15-word result. */
static void p39trace_emit(const char *kind, uint16_t val)
{
    uint16_t local[4];
    uint16_t pc;
    Mad2 *m;

    if (!g_hot_env.p39trace_on || !g_hot_env.p39trace_left || !g_dsp)
        return;
    if (!dsp54_diag_p39_local_observe(g_dsp, local, &pc))
        return;
    if (local[0] < g_hot_env.p39trace_lo ||
        local[0] > g_hot_env.p39trace_hi)
        return;
    if (g_hot_env.p39trace_host_on &&
        (g_host_cycle < g_hot_env.p39trace_host_lo ||
         g_host_cycle > g_hot_env.p39trace_host_hi))
        return;
    m = g_bc ? g_bc->owner : NULL;
    --g_hot_env.p39trace_left;
    fprintf(stderr,
            "[dsp54] P39TRACE kind=%s val=%04x phase=%u writes=%u "
            "valid=%u local=%04x/%04x/%04x/%04x "
            "host=%llu dsp=%llu pc=%04x\n",
            kind, val, (unsigned)g_bc->p39.phase,
            g_bc->p39.write_count, g_bc->p39.result_words != 0,
            local[0], local[1], local[2], local[3],
            (unsigned long long)g_host_cycle,
            (unsigned long long)(m ? m->dsp_steps : 0u), pc);
}

void cobba_p39_control(uint16_t val)
{
    cobba_p39_control_core(&g_bc->p39, val, g_cobbalog != 0);
    p39trace_emit("ctrl", val);
}

void cobba_p39_write(uint16_t val)
{
    cobba_p39_write_core(&g_bc->p39, val);
    p39trace_emit("data", val);
}

int cobba_p39_read(uint16_t *value)
{
    CobbaP39State *p39 = &g_bc->p39;
    unsigned words = p39->result_words;
    int handled = cobba_p39_read_core(p39, value);
    if (handled && words == 15u && p39->result_words == 0u)
        p39->cipher_read_cycle = g_host_cycle;
    return handled;
}
uint8_t c54x_cobba_pdata(const void *ctx)
{
    const Dsp54BridgeCtx *bridge = ctx;
    return (uint8_t)__atomic_load_n(&bridge->cobba_regs.reg[7], __ATOMIC_RELAXED);
}

uint16_t c54x_cobba_audio_control(const void *ctx)
{
    const Dsp54BridgeCtx *bridge = ctx;
    return __atomic_load_n(&bridge->cobba_regs.reg[8], __ATOMIC_RELAXED);
}

/* Keep host PCM signed-16 and quantize only at the physical serial ADC
 * boundary. A firmware LD shift alone does not determine the wire width. */
static uint16_t c54x_codec_adc_word(int16_t sample)
{
    return cobba_audio_adc_word(sample);
}

uint16_t mad2_dsp_c54x_test_codec_adc_word(int16_t sample)
{
    return c54x_codec_adc_word(sample);
}

/* One fired codec frame always completes a McBSP0 RX transfer.  The physical
 * COBBA shifts an ADC conversion into BDRR0 every serial frame whether or not
 * a host PCM source feeds the microphone path; with no source the conversion
 * is of a silent line, i.e. the zero code — the same idle word the ADC
 * presents for a zero sample.  The transfer must still complete: skipping it
 * would freeze a live peripheral register at stale residue. */
uint16_t c54x_codec_frame_rx_word(int have_pcm, int16_t pcm_input)
{
    return c54x_codec_adc_word(have_pcm ? pcm_input : 0);
}

uint16_t mad2_dsp_c54x_test_codec_frame_rx_word(int have_pcm, int16_t sample)
{
    return c54x_codec_frame_rx_word(have_pcm, sample);
}

/* Codec re-arm edge. The free-running codec grid is anchored at rtc=0
 * (power-on); enabling the receiver catches the next grid edge. */
uint64_t c54x_cobba_arm_next(uint64_t rtc_now, uint64_t period)
{
    return ctsi_frame_roll_strict(0u, rtc_now, period);
}

uint64_t mad2_dsp_c54x_test_cobba_arm_next(uint64_t rtc_now, uint64_t period)
{
    return c54x_cobba_arm_next(rtc_now, period);
}
