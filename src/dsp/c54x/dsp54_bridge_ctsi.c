/* dsp54_bridge_ctsi: TDMA epoch/counter/compare machinery (Unit 11).
 * Extracted from the bridge body; all state is context-owned.  Reads
 * g_hot_env (shared immutable env config) and comm/diag seams via the
 * internal header. */
#include "dsp54_bridge_prelude.h"
#include "lib/c54/c54.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp54_rf_edge_contract.h"
#include "hw/mad2/mad2.h"
#include "dsp54_bridge_cobba.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_hpi.h"
#include "dsp54_rf_refill_trace.h"
#include "gsm/radio/clocks.h"
#include "gsm/l1/gsm_dl.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mad2/cobba.h"
#include "dct3_dsp54.h"

Dsp54MachineStamp dsp54_machine_stamp(const struct Mad2 *m)
{
    Dsp54MachineStamp stamp = { 0u, 0u };
    if (m) {
        stamp.mono_cycles = m->rtc_mono;
        stamp.dsp_steps = m->dsp_steps;
    }
    return stamp;
}

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
/* Read-only commit-edge discriminator.  PC 0x58E0 is the earliest resident
 * instruction after CHCFG that can commit the channel timing tuple.  Keep the
 * observer at the instruction boundary (rather than a port-write callback),
 * because the question is whether the inherited p0F compare is still live at
 * the commit and what the very next DSP instruction does to that ownership.
 * This records no state and is intentionally separate from every CTSI model. */
void ctsi_58e0_trace(Dsp54MachineStamp now, const Dsp54Status *st, const char *edge)
{
    CobbaRfContractState rf;

    if (!g_hot_env.ctsi_58e0_trace || !g_dsp || !st ||
        g_ctsi_58e0_trace_n >= 256u)
        return;
    dsp54_diag_rf_contract_state(&rf);
    if (rf.frame < g_hot_env.ctsi_58e0_frame_lo ||
        rf.frame > g_hot_env.ctsi_58e0_frame_hi)
        return;
    fprintf(stderr,
            "[dsp54] CTSI-58E0 #%u edge=%s rtc=%llu host=%llu dsp=%llu "
            "pc=%04x next=%04x p0f=%04x gen=%llu deadline=%llu "
            "19fe=%04x 19ff=%04x mode=%04x desc=%04x p03=%u "
            "local=%04x/%04x/%04x/%04x air=fn:%u/t3:%u/pos:%u/%c "
            "master_qs=%llu phase=%u lock=%u\n",
            ++g_ctsi_58e0_trace_n, edge,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)g_host_cycle,
            (unsigned long long)now.dsp_steps,
            st->pc, dsp54_diag_pc(), g_bc->rf_frame_counter.compare,
            (unsigned long long)g_ctsi_port0f_generation,
            (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
            dsp54_diag_data_peek(g_dsp, 0x19FEu), dsp54_diag_data_peek(g_dsp, 0x19FFu),
            dsp54_diag_data_peek(g_dsp, 0x00ACu), dsp54_diag_data_peek(g_dsp, 0x194Cu),
            (unsigned)g_rxstream_on,
            dsp54_diag_data_peek(g_dsp, 0x0913u), dsp54_diag_data_peek(g_dsp, 0x0914u),
            dsp54_diag_data_peek(g_dsp, 0x0915u), dsp54_diag_data_peek(g_dsp, 0x0916u),
            rf.frame, rf.frame % 51u, rf.pos, rf.burst ? rf.burst : '-',
            (unsigned long long)rf.master_qs, rf.bts_phase_qs, rf.bts_locked);
}
#endif

const char *ctsi_trace_compare_action(uint64_t old_deadline,
                                             uint64_t new_deadline,
                                             uint64_t now)
{
    if (!old_deadline)
        return new_deadline ? "arm" : "none";
    if (old_deadline > now) {
        if (!new_deadline)
            return "cancel";
        return new_deadline == old_deadline ? "preserve" : "replace";
    }
    return new_deadline ? "rearm_after_expiry" : "stale_expiry";
}

static void ctsi_frame_ledger(const char *event, Dsp54MachineStamp now,
                              uint64_t old_deadline, uint64_t new_deadline)
{
    CobbaRfContractState rf;
    Dsp54Status st;
    uint16_t desc;
    unsigned *ledger_n;
    unsigned ledger_cap;

    /* Frame re-arms are frequent in capture mode.  Keep this strictly
     * opt-in, bounded, and off until the independent BTS is locked; no new
     * environment lookup or RF work is added to the sample path. */
    if (!g_hot_env.ctsi_ledger || !g_dsp || !dsp54_diag_rf_bts_timeline())
        return;
    dsp54_diag_rf_contract_state(&rf);
    if (!rf.bts_locked)
        return;
    desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
    /* Most pre-serving mode-2 churn is not the acceptance frontier.  Keep a
     * small prefix for context, while reserving a full quota for descriptor
     * 0x0050 so the frame re-arm immediately surrounding PC 0x44AD cannot be
     * hidden by earlier search windows. */
    if (desc == 0x0050u) {
        ledger_n = &g_ctsi_frame_xcch_ledger_n;
        ledger_cap = 256u;
    } else {
        ledger_n = &g_ctsi_frame_ledger_n;
        ledger_cap = 32u;
    }
    if (*ledger_n >= ledger_cap)
        return;
    dsp54_diag_status(g_dsp, &st);
    fprintf(stderr,
            "[dsp54] CTSI-FRAME #%u event=%s rtc=%llu host=%llu "
            "old_deadline=%llu new_deadline=%llu p0d=%04x p10=%04x "
            "epoch_gen=%llu p0f_gen=%llu "
            "p0f_deadline=%llu p0e=%04x mode=%04x desc=%04x "
            "local=%04x/%04x/%04x/%04x event_idx=%04x event_limit=%04x "
            "state=%04x ifr=%04x imr=%04x air=%u/t3=%u/pos=%u/%c "
            "master_qs=%llu emit_qs=%llu st_ifr_known=%04x\n",
            ++g_ctsi_frame_sequence_n, event,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)g_host_cycle,
            (unsigned long long)old_deadline,
            (unsigned long long)new_deadline,
            ctsi_fine_sample(now), ctsi_port10_return_value(now),
            (unsigned long long)g_rf_sync_generation,
            (unsigned long long)g_ctsi_port0f_generation,
            (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
            g_bc->rf_frame_counter.counter.top,
            dsp54_diag_data_peek(g_dsp, 0x00ACu),
            dsp54_diag_data_peek(g_dsp, 0x194Cu),
            dsp54_diag_data_peek(g_dsp, 0x0913u),
            dsp54_diag_data_peek(g_dsp, 0x0914u),
            dsp54_diag_data_peek(g_dsp, 0x0915u),
            dsp54_diag_data_peek(g_dsp, 0x0916u),
            dsp54_diag_data_peek(g_dsp, 0x19FEu),
            dsp54_diag_data_peek(g_dsp, 0x19FFu),
            dsp54_diag_data_peek(g_dsp, 0x195Bu), st.ifr, st.imr,
            rf.frame, rf.frame % 51u, rf.pos, rf.burst ? rf.burst : '-',
            (unsigned long long)rf.master_qs,
            (unsigned long long)rf.emitted_qs, st.ifr_known);
}

/* Traces sample the same fine phase as P0D without touching the bus. */
uint16_t ctsi_fine_sample(Dsp54MachineStamp now)
{
    uint16_t fine = 0;
    dsp54_bridge_rf_counter_read(&g_bc->rf_frame_counter, now.mono_cycles, &fine);
    return fine;
}

/* P10 is the nine-bit rollover count of the running P0D. */
uint16_t ctsi_port10_return_value(Dsp54MachineStamp now)
{
    uint16_t rollovers = 0u;
    if (g_bc)
        dsp54_rf_counter_read_rollovers(&g_bc->rf_frame_counter.counter,
            now.mono_cycles / GSM_QS_PER_MCU_CYCLE, &rollovers);
    return rollovers;
}

/* Ports 0x13..0x15 are an unresolved ROM timing tuple.  This observer is
 * deliberately exact about provenance but deliberately inert: it neither
 * retains a write nor changes the historical zero read.  The separate quotas
 * leave a small boot prefix and retain the post-SCH lifecycle, where the
 * proposed CTSI relationship is actually tested. */
void ctsi_port1315_trace(Dsp54MachineStamp now, int is_write, uint16_t pa,
                                uint16_t value)
{
    CobbaRfContractState rf;
    Dsp54Status st;
    unsigned *quota;
    unsigned cap;
    uint16_t mode, desc, found, idx, limit, state;

    hot_env_lazy();
    if (!g_hot_env.ctsi_port1315_trace || !g_dsp)
        return;

    dsp54_diag_rf_contract_state(&rf);
    if (g_hot_env.ctsi_int2_window_on &&
        (rf.frame < g_hot_env.ctsi_int2_window_lo ||
         rf.frame > g_hot_env.ctsi_int2_window_hi))
        return;
    if (is_write)
        quota = rf.bts_locked ? &g_ctsi_port1315_write_n
                              : &g_ctsi_port1315_write_prelock_n;
    else
        quota = rf.bts_locked ? &g_ctsi_port1315_trace_n
                              : &g_ctsi_port1315_prelock_n;
    cap = rf.bts_locked ? 256u : 16u;
    if (*quota >= cap)
        return;

    memset(&st, 0, sizeof st);
    dsp54_diag_status(g_dsp, &st);
    mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
    desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
    found = dsp54_diag_data_peek(g_dsp, 0x1949u);
    idx = dsp54_diag_data_peek(g_dsp, 0x19FEu);
    limit = dsp54_diag_data_peek(g_dsp, 0x19FFu);
    state = dsp54_diag_data_peek(g_dsp, 0x195Bu);

    fprintf(stderr,
            "[dsp54] CTSI-PORT1315-%s #%u p%02x=%04x rtc=%llu host=%llu "
            "dsp=%llu pc=%04x image=live mode=%04x desc=%04x "
            "found=%04x idx=%04x/%04x state=%04x local=%04x/%04x/%04x/%04x "
            "op02_17ad=%04x p0d=%04x p10=%04x "
            "p0e_last=%04x p0f_last=%04x p0f_gen=%llu p0f_deadline=%llu "
            "fcch=%u/%u det=%u scharm=%u lock=%u "
            "air=%u/t3=%u/pos=%u/%c master_qs=%llu emit_qs=%llu\n",
            is_write ? "WR" : "RD", ++*quota, pa, value,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)g_host_cycle,
            (unsigned long long)now.dsp_steps, st.pc,
            mode, desc, found, idx, limit, state,
            dsp54_diag_data_peek(g_dsp, 0x0913u),
            dsp54_diag_data_peek(g_dsp, 0x0914u),
            dsp54_diag_data_peek(g_dsp, 0x0915u),
            dsp54_diag_data_peek(g_dsp, 0x0916u),
            dsp54_diag_data_peek(g_dsp, 0x17ADu),
            ctsi_fine_sample(now), ctsi_port10_return_value(now),
            g_bc->rf_frame_counter.counter.top, g_bc->rf_frame_counter.compare,
            (unsigned long long)g_ctsi_port0f_generation,
            (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
            rf.last_fcch_valid, rf.fcch_reference_valid,
            rf.detector_synced, rf.sch_capture_armed, rf.bts_locked,
            rf.frame, rf.frame % 51u, rf.pos, rf.burst ? rf.burst : '-',
            (unsigned long long)rf.master_qs,
            (unsigned long long)rf.emitted_qs);
}

void ctsi_set_frame_deadline(Dsp54MachineStamp now, uint64_t deadline,
                             const char *event)
{
    const uint64_t previous = g_frame_tick_next;
    g_frame_tick_next = deadline;
    ctsi_frame_ledger(event, now, previous, deadline);
}

void ctsi_epoch_reset(void)
{
    g_bc->ctsi_rx_capture_selected = 0;
    dsp54_rf_refill_trace_reset();
    g_rf_sync_generation = 0;
    g_bc->sch_frame_origin = 0u;
    g_bc->rx_frame_next = 0u;
}

/* Stay on the original grid even when service spans several edges.
 * UINT64_MAX means no representable future edge. */
uint64_t ctsi_frame_roll_strict(uint64_t deadline, uint64_t now, uint64_t period)
{
    if (!period || deadline > now)
        return deadline;
    const uint64_t delta = period - (now - deadline) % period;
    return delta > UINT64_MAX - now ? UINT64_MAX : now + delta;
}


/* P0E is a reload-period register: changing one long CTSI period to another
 * does not restart the active count.  Crossing between the long CTSI compare
 * and the 32-qs COBBA FIFO producer is a real clock-source change and does
 * require a fresh producer deadline. */
int ctsi_frame_clock_domain_changed(uint64_t old_period,
                                    uint64_t new_period,
                                    uint64_t cycles_per_qs)
{
    uint64_t block_period;

    if (!old_period || !new_period || !cycles_per_qs)
        return 0;
    block_period = 32u * cycles_per_qs;
    return (old_period <= block_period) != (new_period <= block_period);
}

/* Long-frame INT0 delivery (settled 2026-10-08; supersedes F1's RX gate).
 * The compare ticks for L1 timekeeping with RX closed: the fw scheduler is
 * calibrated on it (clean pre/post-F1 A/B on one tree: post-F1 suppresses a
 * 702-long rx=0 run from boot@144k host, drifts RX phase 656 qs by 60M
 * steps, and the fw misses call/cipher SDCCH blocks -- 6x identical SABM,
 * zero native D2M, MT-SMS stuck at wait-cipher-complete; pre-F1 progresses
 * to TRAFFIC-SVC/sms-complete). RX-window timing cannot fix it: the fw
 * itself closes RX per burst (DSP 44be, both runs identical), so no
 * faithful RX-open signal exists through SDCCH gaps. Delivery-side
 * run-length/recency discrimination is likewise impossible (MT-early needs
 * 702-run longs; the 3210 wedge is 38 -- the runs overlap with no
 * bridge-observable separator).
 * The wedge's actual separator is McBSP ownership: vec16 (0x3204) and vec20
 * (0x3416, the McBSP0 codec frame) share the 33B4 FIR engine, which has no
 * ownership check; the 38 strays re-enter it while tone-armed (vec20 runs
 * 47x around one stray; SPC0 RRST=1 frozen from 250678233 DSP steps) and
 * march cursor [0xB1] 0x1ca2->0x1f02 into the ISR stack (tones dead,
 * serving 80->02). The tick therefore withholds only longs with RX closed
 * AND a McBSP0 codec transfer in flight (ctsi_frame_serial_hold, SPC0
 * RRST); idle-serial longs always tick. P03 gates the FIFO producer and
 * the short 32-qs edge only. */
int ctsi_frame_terminal_deliverable(uint64_t period,
                                    int rx_enabled,
                                    uint64_t cycles_per_qs)
{
    if (!period || !cycles_per_qs)
        return 0;
    return period > 32u * cycles_per_qs || rx_enabled;
}

/* A falling P03 edge completes the finite 0834 receive profile.  When the
 * active compare is the selected 01F4 receive terminal, the frame-source
 * interrupt remains masked until the next P03 rising edge. */
int ctsi_rx_frame_hold_begin(uint16_t port4_latch,
                             uint16_t active_port0f_value,
                             int rx_selected)
{
    return port4_latch == 0x0834u &&
           active_port0f_value == 0x01F4u && rx_selected;
}

/* RX stream/producer state is declared before the INT0 ownership helper so
 * the helper can report the physical gate without touching the sample path. */

/* Deliver one INT0 edge with an explicit producer label.  The default path
 * remains a direct host interrupt; the bounded ledger records host-side
 * producer and timing metadata only.  same_host_edge marks another producer
 * delivery at the same host cycle; this trace does not inspect DSP IFR or
 * infer interrupt coalescing. */
void ctsi_int0_deliver(Dsp54MachineStamp now, const char *source,
                              uint64_t events)
{
    static uint64_t last_host;
    static unsigned same_host;
    static unsigned trace_n;
    int same_host_edge;
    const char *trace_source;

    hot_env_lazy();
    if (!g_hot_env.ctsi_int0_source_trace || !g_dsp || trace_n >= 4096u) {
        dsp54_bridge_interrupt(g_bc, 16);
        return;
    }
    if (g_host_cycle < g_hot_env.ctsi_int0_source_trace_after) {
        dsp54_bridge_interrupt(g_bc, 16);
        return;
    }
    /* Keep the source label visible even when multiple producers deliver on
     * the same host edge; this observer cannot tell whether C54x IFR coalesced
     * an earlier request. */
    trace_source = source && *source ? source : "unknown";
    same_host_edge = last_host == g_host_cycle && same_host != 0;
    if (same_host_edge)
        ++same_host;
    else {
        last_host = g_host_cycle;
        same_host = 1;
    }

    /* Count before entering the core because interrupt service can re-enter
     * the bridge; counting afterward would not bound recursive source rows. */
    ++trace_n;
    dsp54_bridge_interrupt(g_bc, 16);
    fprintf(stderr,
            "[dsp54] INT0-SOURCE source=%s same_host_edge=%u events=%llu "
            "host=%llu rtc=%llu rx=%u "
            "rf_block_next=%llu frame_next=%llu\n",
            trace_source, (unsigned)same_host_edge,
            (unsigned long long)events,
            (unsigned long long)g_host_cycle,
            (unsigned long long)now.mono_cycles,
            (unsigned)g_rxstream_on,
            (unsigned long long)g_rf_block_next,
            (unsigned long long)g_frame_tick_next);
}

/* P04=0032 is the repeatedly observed measurement-scan profile. Those P03
 * windows advance on the programmed shared CTSI cadence; treating every open
 * P03 as a 32-qs capture compressed a full scan from about 134M to 19M MCU
 * steps. Initial hunt/capture runs before the first P04 write, and the known
 * 0834/0299 capture profiles retain a 32-qs terminal after the active shared
 * deadline matures. The acquisition P29 transaction remains on the shared
 * compare until its shadow-bank commit below. */
static int ctsi_rx_short_block_profile(uint16_t port4_latch,
                                       int p29_transaction_pending)
{
    return port4_latch != 0x0032u && !p29_transaction_pending;
}

/* The completed scan-to-hunt transaction is externally unique: P04=3A98,
 * P0F=3A98 without receive selection, then P03 assertion.  It first waits
 * on that programmed long compare; expiry transfers the still-open hunt to
 * the independent 32-qs producer.  P04 alone is deliberately insufficient. */
static int ctsi_rx_deferred_block_profile(uint16_t port4_latch,
                                          uint16_t active_port0f_value,
                                          int rx_selected,
                                          int p29_transaction_pending)
{
    return port4_latch == 0x3A98u &&
           active_port0f_value == 0x3A98u &&
           !rx_selected && !p29_transaction_pending;
}

/* P04=0834 opens the independent producer on a serving 01F4 compare or a
 * selected 0ED8 compare. The 0ED8 arm lets the receiver fill the DSP's
 * sample ring before the measurement starts. The absolute 3A98 acquisition
 * compare retains the shared deadline for its first SCH block. */
static int ctsi_rx_immediate_block_profile(uint16_t port4_latch,
                                           int p29_transaction_pending,
                                           uint16_t active_port0f_value,
                                           int rx_selected)
{
    if (p29_transaction_pending)
        return 0;
    if (port4_latch == 0u || port4_latch == 0x0299u)
        return 1;
    return port4_latch == 0x0834u &&
           rx_selected &&
           (active_port0f_value == 0x01F4u || active_port0f_value == 0x0ED8u);
}

int ctsi_rx_short_block_profile_active(void)
{
    return ctsi_rx_short_block_profile(
        g_port4_latch, g_bc->fcch_epoch_p29_stage != 0u);
}

int ctsi_rx_deferred_block_profile_active(void)
{
    return ctsi_rx_deferred_block_profile(
        g_port4_latch, g_bc->rf_frame_counter.compare,
        g_bc->ctsi_rx_compare_selected != 0u,
        g_bc->fcch_epoch_p29_stage != 0u);
}

int ctsi_rx_immediate_block_profile_active(void)
{
    /* The 0299 gain updates consume samples before the final P29
     * write. Waiting for that write would stall the gain loop. */
    if (g_bc->fcch_epoch_p29_stage && g_port4_latch == 0x0299u)
        return (g_port3_latch & 1u) && g_bc->fcch_epoch_stage == FCCH_EPOCH_READY;
    return ctsi_rx_immediate_block_profile(
        g_port4_latch, g_bc->fcch_epoch_p29_stage != 0u,
        g_bc->rf_frame_counter.compare,
        g_bc->ctsi_rx_compare_selected != 0u);
}

/* P04=0032 selects the untimed power-scan producer. Read the live latch so
 * the P03-close reset (which zeroes the latch with no replacing P04 write)
 * ends scan production on the same edge the trace observes. */
int ctsi_rx_scan_block_profile_active(void)
{
    return g_port4_latch == 0x0032u;
}

/* NSK/NSB pre-P04 search dwell: the MCU search tunes each ARFCN with a
 * direct pa31/32 walk and never completes the pa31->32->04 triplet, so the
 * P04 timing latch stays consumed (0) after the first P03 close. Armed only
 * on these models with a programmed, unlocked tune; timing-latch owners
 * (scan/short/deferred/immediate/terminal) keep their nonzero latches. */
static int ctsi_search_dwell_model_gated(void)
{
    unsigned model;
    if (!g_bc)
        return 0;
    model = (unsigned)g_bc->tick_svc.radio.rf_synth_model;
    return model == (unsigned)RF_SYNTH_NSK ||
           model == (unsigned)RF_SYNTH_NSB;
}

int ctsi_rx_search_dwell_profile_active(int bts_locked, uint16_t synth_arfcn)
{
    if (!ctsi_search_dwell_model_gated())
        return 0;
    if (g_port4_latch != 0u)
        return 0;
    if (bts_locked)
        return 0;
    return synth_arfcn != 0xFFFFu;
}

/* Serving-cell audibility: the dwell is on the BTS camped carrier and the
 * cell-table level for it clears the observer noise floor. */
int ctsi_rx_search_audible_dwell_active(uint16_t channel, uint16_t camped_arfcn,
                                        const CobbaRadio *radio, int noise_dbm)
{
    int i;
    if (!ctsi_search_dwell_model_gated())
        return 0;
    if (!radio || channel != camped_arfcn)
        return 0;
    for (i = 0; i < radio->ncells; ++i) {
        if (radio->cell_arfcn[i] == channel)
            return radio->cell_dbm[i] > noise_dbm;
    }
    return 0;
}

/* Search channel walk: consecutive-deduped unlocked tunes, newest at
 * hist_n - 1 modulo the window. The count itself is monotonic. */
void ctsi_search_dwell_record_tune(struct Dsp54BridgeCtx *bc,
                                   uint16_t channel)
{
    uint32_t n;
    if (!bc)
        return;
    n = bc->search_dwell_hist_n;
    if (n > 0u &&
        bc->search_dwell_hist[(n - 1u) % SEARCH_DWELL_HIST_N] == channel)
        return;
    bc->search_dwell_hist[n % SEARCH_DWELL_HIST_N] = channel;
    bc->search_dwell_hist_n = n + 1u;
}

/* Out-of-sequence verify revisit: the current tune already sits in the walk
 * window behind the newest entry, so this dwell re-enters a ranked channel
 * rather than extending the sweep. */
int ctsi_rx_search_verify_dwell_active(uint16_t synth_arfcn)
{
    uint16_t channel;
    uint32_t n, window, k;
    if (!ctsi_search_dwell_model_gated())
        return 0;
    channel = synth_arfcn;
    if (channel == 0xFFFFu)
        return 0;
    n = g_bc->search_dwell_hist_n;
    window = n < SEARCH_DWELL_HIST_N ? n : SEARCH_DWELL_HIST_N;
    for (k = 1u; k < window; ++k) {
        if (g_bc->search_dwell_hist[(n - 1u - k) % SEARCH_DWELL_HIST_N] ==
            channel)
            return 1;
    }
    return 0;
}

/* SCH-capture terminal: P04=0834 with a selected compare while an FCCH P29
 * transaction is in flight (observed: P0F=03e8 with mode=000a/desc=0040).
 * Production is the live 32-qs service the tick already provides; naming it
 * keeps the unknown-profile halt off the hunt's own terminal.  P0F=01F4 under
 * the same latches belongs to the serving-measurement immediate profile once
 * the P29 transaction settles, so it is excluded here. */
static int ctsi_rx_sch_terminal_profile(uint16_t port4_latch,
                                        int p29_transaction_pending,
                                        uint16_t active_port0f_value,
                                        int rx_selected)
{
    if (!p29_transaction_pending)
        return 0;
    if (port4_latch != 0x0834u || !rx_selected)
        return 0;
    return active_port0f_value != 0x01F4u;
}

int ctsi_rx_sch_terminal_profile_active(void)
{
    return ctsi_rx_sch_terminal_profile(
        g_port4_latch, g_bc->fcch_epoch_p29_stage != 0u,
        g_bc->rf_frame_counter.compare,
        g_bc->ctsi_rx_compare_selected != 0u);
}

/* With P03 closed, ROM4 can repeat the 0299 setup over several frame
 * ticks. P04 restarts the finite image, but the first closed P29 still
 * belongs to the acquired FCCH epoch. Recognise that wait only in the
 * diagnostic. The sample clock must stay off until P03 opens. */
static int ctsi_rx_closed_acquisition_setup(void)
{
    return g_bc->tick_svc.radio.dsp_image_protocol == DSP54_RF_PROTOCOL_ROM4 &&
           g_port4_latch == 0x0299u && !(g_port3_latch & 1u) &&
           g_bc->fcch_epoch_stage == FCCH_EPOCH_READY &&
           g_bc->fcch_epoch_p29_stage == 1u && g_bc->fcch_epoch_origin_qs &&
           g_frame_tick_next > g_host_cycle && g_bc->capture_p29_stage <= 1u &&
           !g_bc->ctsi_rx_compare_selected && !g_bc->ctsi_rx_capture_selected &&
           !g_rxstream_on && !g_rf_block_next;
}

/* The receiver profile controls the sample clock independently
 * of the fine timer target programmed by the guest. */
int ctsi_rx_profile_known(void)
{
    if (ctsi_rx_scan_block_profile_active())
        return 1;
    if (ctsi_rx_short_block_profile_active())
        return 1;
    if (ctsi_rx_deferred_block_profile_active())
        return 1;
    if (ctsi_rx_immediate_block_profile_active())
        return 1;
    return ctsi_rx_sch_terminal_profile_active() ||
           ctsi_rx_closed_acquisition_setup();
}

/* Default-off unknown-profile catcher.  When DSP54_UNKNOWN_PROFILE_HALT is
 * set, a P04/P0F programming that matches no known profile dumps the full
 * external transaction plus the resident RF-window intent (mode/descriptor)
 * and stops the run with a fault exit instead of swallowing the edge. */
static int unknown_profile_halt_init;
static int unknown_profile_halt_on;
static int unknown_profile_halt_fired;
#ifdef DSP54_TEST_HOOKS
static int unknown_profile_halt_return_for_test;

void mad2_dsp_c54x_test_unknown_profile_halt(int return_instead_of_exit,
                                             int reset_fired)
{
    unknown_profile_halt_return_for_test = return_instead_of_exit != 0;
    if (reset_fired)
        unknown_profile_halt_fired = 0;
}
#endif

int ctsi_unknown_profile_halt_armed(void)
{
    if (!unknown_profile_halt_init) {
        unknown_profile_halt_init = 1;
        {
            const char *e = getenv("DSP54_UNKNOWN_PROFILE_HALT");
            if (e && *e)
                unknown_profile_halt_on = 1;
        }
    }
    return unknown_profile_halt_on;
}

void ctsi_unknown_profile_halt(Dsp54MachineStamp now, const char *trigger,
                               uint16_t written)
{
    uint16_t mode = 0u, desc = 0u, count = 0u, b1 = 0u;
    int seen = 0;
    if (unknown_profile_halt_fired)
        return;
    unknown_profile_halt_fired = 1;
    seen = rf_window_core_state(&mode, &desc, &count, &b1);
    fprintf(stderr,
            "[dsp54] UNKNOWN-PROFILE-HALT trigger=%s written=%04x "
            "host=%llu rtc=%llu dsp=%llu "
            "p03=%04x p04=%04x p0f=%04x rx=%u/%u "
            "p29=sweep:%04x/image:%04x/capture:%04x "
            "counter=%u/%u deadline=%llu "
            "mode=%04x desc=%04x count=%04x b1=%04x seen=%d\n",
            trigger ? trigger : "-",
            written,
            (unsigned long long)g_host_cycle,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)now.dsp_steps,
            g_port3_latch, g_port4_latch,
            g_bc->rf_frame_counter.compare,
            (unsigned)g_bc->ctsi_rx_compare_selected,
            (unsigned)g_bc->ctsi_rx_capture_selected,
            g_bc->ctsi_p29_sweep_state,
            g_bc->ctsi_p29_image_state,
            g_bc->capture_p29_stage,
            ctsi_fine_sample(now), g_bc->rf_frame_counter.counter.top + 1u,
            (unsigned long long)g_rf_block_next,
            mode, desc, count, b1, seen);
    fflush(stderr);
#ifdef DSP54_TEST_HOOKS
    if (unknown_profile_halt_return_for_test)
        return;
#endif
    exit(1);
}

int ctsi_fcch_sweep_origin(uint64_t close_qs, int sweep_complete,
                           uint64_t *origin_qs)
{
    const uint64_t frame_qs = GSM_QS_PER_FRAME;
    uint64_t origin;

    if (!origin_qs || !close_qs || !sweep_complete)
        return 0;
    origin = close_qs - close_qs % frame_qs;
    /* Use the same TS0 calendar as the SCH deadline. The last frame
     * in a multiframe is idle, ten frames after the final FCCH. */
    while (origin && gsm_ts0_sched((origin / frame_qs) % 51u) != 'F')
        origin -= frame_qs;
    if (!origin)
        return 0;
    *origin_qs = origin;
    return 1;
}

/* P03.8 is the receiver-transfer active latch.  The terminal receive event
 * is the active compare programmed with raw P0F=0ED8; its expiry is the
 * external ASIC completion edge that drops transfer-active before raising
 * the receiver interrupt.  Acquisition reaches this compare before the
 * SCH-derived phase epoch exists, so its relative-bank form is admitted only
 * while the external receiver gate is open.  Closed-gate acquisition scans
 * program the same raw word without owning a receiver transfer. */
uint16_t ctsi_p03_compare_completion(uint16_t port3_latch,
                                     uint16_t active_port0f_value,
                                     int rx_selected)
{
    if (active_port0f_value == 0x0ED8u &&
        (rx_selected || (port3_latch & 0x0001u)))
        port3_latch &= (uint16_t)~0x0100u;
    return port3_latch;
}

/* The P29 gain update can finish while P03 is already sampling TS0.
 * Keep the next block of that stream on its original clock. A receiver
 * with no live block must wait for a future SCH prefix. */
static uint64_t ctsi_fcch_sch_deadline(uint64_t now, uint64_t pending,
                                       Dsp54RfProtocol protocol, uint16_t p04,
                                       Dsp54RfTopology topology, uint64_t *sch_qs)
{
    const Dsp54RfP04Result profile =
        dsp54_rf_p04_result_for_topology(protocol, p04, topology);
    const uint64_t scale = GSM_QS_PER_MCU_CYCLE;
    uint64_t fn = now / scale / GSM_QS_PER_FRAME;
    for (unsigned n = 0; n <= 51u; ++n, ++fn) {
        if (gsm_ts0_sched(fn % 51u) != 'S')
            continue;
        const uint64_t frame = fn * GSM_QS_PER_FRAME;
        const uint64_t first = frame + 32u - profile.capture_geometry.ordinary_lead_qs;
        if (first > UINT64_MAX / scale)
            return 0u;
        uint64_t deadline = first * scale;
        if (deadline <= now) {
            if (pending <= now || pending / scale >= frame + GSM_QS_PER_SLOT)
                continue;
            deadline = pending;
        }
        if (sch_qs)
            *sch_qs = frame;
        return deadline;
    }
    return 0u;
}

/* P29's low bits and bit 12 come from handset calibration arithmetic, not
 * a timer phase or command opcode (6130's hunt continues with bit 12
 * clear), so bit 12 selects nothing on any word. Track the externally
 * visible transaction on order alone: a valid-profile closed-gate setup
 * followed by two open-gate updates. */
static int ctsi_p29_transaction_advance(uint16_t *stage, uint16_t value,
                                 int p03_enabled, int profile_valid)
{
    (void)value;
    if (!stage)
        return 0;
    if (!profile_valid) {
        *stage = 0u;
        return 0;
    }
    if (!p03_enabled) {
        *stage = 1u;
        return 0;
    }
    if (*stage == 1u) {
        *stage = 2u;
        return 0;
    }
    if (*stage == 2u) {
        *stage = 0u;
        return 1;
    }
    return 0;
}

/* A pending FCCH refinement can hand off through either finite receive
 * profile. ROM4 uses P04=0299 for an SCH window during reacquisition.
 * The caller requires completed refinement before accepting this sequence. */
int ctsi_fcch_p29_sequence_advance(uint16_t *sequence_stage,
                                   uint16_t value, int p03_enabled,
                                   uint16_t port4_latch)
{
    return ctsi_capture_p29_sequence_advance(sequence_stage, value,
                                             p03_enabled, port4_latch);
}

/* P04/P29 expose finite receive-image transactions before a dedicated
 * assignment exists. Both receive profiles share the ordering contract;
 * missing setup, scan profiles and low-bit-12 traffic writes fail closed. */
int ctsi_capture_p29_sequence_advance(uint16_t *sequence_stage,
                                      uint16_t value, int p03_enabled,
                                      uint16_t port4_latch)
{
    return ctsi_p29_transaction_advance(sequence_stage, value, p03_enabled,
                                         port4_latch == 0x0299u ||
                                         port4_latch == 0x0834u);
}

/* Called at the receiver-gate falling edge. The retained refinement compare
 * owns completion, not the final numerical gain value written to P29.
 * READY retains the latest completed window until its P29 transaction commits;
 * another completed refinement may replace that pending origin. */
int ctsi_fcch_refinement_complete(uint16_t epoch_stage, uint16_t p04,
                                   uint16_t active_p0f, int rx_selected)
{
    return (epoch_stage == FCCH_EPOCH_REFINEMENT ||
            epoch_stage == FCCH_EPOCH_READY) &&
           p04 != 0x3A98u && p04 != 0x0032u &&
           active_p0f == 0x3A98u && !rx_selected;
}

/* A full measurement sweep is distinct from the short finite-image P29
 * transaction above.  The external words walk a phase window down from
 * 0x13FD to the 5,000-qs frame boundary (0x138D here), then back upward.  A
 * falling P03 edge before the normal trailing 101F/1031 pair commits that
 * sweep and transfers the timer from the receive compare bank to the frame
 * source.  Accepted turns at 138D and reaches 13EC; the de-oracled path turns
 * at 139C and reaches 13FD.  Both are coherent refinement terminals, while an
 * ordinary image continues into the low trailing pair and clears completion
 * before P03 falls.  Pack direction plus the last 14-bit port word in one
 * hardware state cell; no profile label, resident PC/RAM or radio timeline
 * participates. */
#define CTSI_P29_SWEEP_DESC     0x8000u
#define CTSI_P29_SWEEP_ASC      0x4000u
#define CTSI_P29_SWEEP_WORDMASK 0x3FFFu
#define CTSI_P29_SWEEP_COMPLETE 0xFFFFu

int ctsi_measurement_p29_sweep_advance(uint16_t *sequence_state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch)
{
    uint16_t state, last;

    if (!sequence_state)
        return 0;
    (void)port4_latch;
    state = *sequence_state;
    if (!p03_enabled) {
        *sequence_state = 0u;
        return 0;
    }
    if (state == CTSI_P29_SWEEP_COMPLETE) {
        *sequence_state = value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 0u) {
        *sequence_state = value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 1u) {
        *sequence_state = value == 0x100Du ? 2u
                        : value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 2u) {
        *sequence_state = value == 0x13FDu
                        ? (uint16_t)(CTSI_P29_SWEEP_DESC | value) : 0u;
        return 0;
    }
    last = state & CTSI_P29_SWEEP_WORDMASK;
    if (state & CTSI_P29_SWEEP_DESC) {
        if (value >= 0x138Du && value < last) {
            *sequence_state = (uint16_t)(CTSI_P29_SWEEP_DESC | value);
            return 0;
        }
        if (last <= 0x139Cu && value > last && value <= 0x13FDu) {
            *sequence_state = (uint16_t)(CTSI_P29_SWEEP_ASC | value);
            if (value >= 0x13ECu) {
                *sequence_state = CTSI_P29_SWEEP_COMPLETE;
                return 1;
            }
            return 0;
        }
        *sequence_state = 0u;
        return 0;
    }
    if ((state & CTSI_P29_SWEEP_ASC) && value > last && value <= 0x13FDu) {
        if (value >= 0x13ECu) {
            *sequence_state = CTSI_P29_SWEEP_COMPLETE;
            return 1;
        }
        *sequence_state = (uint16_t)(CTSI_P29_SWEEP_ASC | value);
        return 0;
    }
    *sequence_state = 0u;
    return 0;
}

int ctsi_measurement_p29_sweep_complete(uint16_t sequence_state)
{
    return sequence_state == CTSI_P29_SWEEP_COMPLETE;
}

/* The ordinary measurement image is finite even though P03 remains open.
 * Its external script descends toward the frame boundary, returns to 13FD,
 * and closes with 101F/1031.  This classifier records that externally visible
 * boundary, but completion is not itself a clock-disable command: the working
 * trace receives later block edges under the same P03/P04 transaction and
 * begins another P29 sweep without any intervening port reconfiguration. */
#define CTSI_P29_IMAGE_DESC       0x8000u
#define CTSI_P29_IMAGE_ASC        0x4000u
#define CTSI_P29_IMAGE_WORDMASK   0x3FFFu
#define CTSI_P29_IMAGE_TAIL_101F  0xFFFEu
#define CTSI_P29_IMAGE_TAIL_1031  0xFFFDu
#define CTSI_P29_IMAGE_COMPLETE   0xFFFCu

int ctsi_measurement_p29_image_advance(uint16_t *sequence_state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch)
{
    uint16_t state, last;

    if (!sequence_state)
        return 0;
    state = *sequence_state;
    if (!p03_enabled ||
        (port4_latch != 0x0299u && port4_latch != 0x0834u)) {
        *sequence_state = 0u;
        return 0;
    }
    if (state == CTSI_P29_IMAGE_COMPLETE) {
        *sequence_state = value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == CTSI_P29_IMAGE_TAIL_101F) {
        *sequence_state = value == 0x101Fu
                        ? CTSI_P29_IMAGE_TAIL_1031 : 0u;
        return 0;
    }
    if (state == CTSI_P29_IMAGE_TAIL_1031) {
        if (value == 0x1031u) {
            *sequence_state = CTSI_P29_IMAGE_COMPLETE;
            return 1;
        }
        *sequence_state = 0u;
        return 0;
    }
    if (state == 0u) {
        *sequence_state = value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 1u) {
        *sequence_state = value == 0x100Du ? 2u
                        : value == 0x101Fu ? 1u : 0u;
        return 0;
    }
    if (state == 2u) {
        *sequence_state = value == 0x13FDu
                        ? (uint16_t)(CTSI_P29_IMAGE_DESC | value) : 0u;
        return 0;
    }
    last = state & CTSI_P29_IMAGE_WORDMASK;
    if (state & CTSI_P29_IMAGE_DESC) {
        if (value >= 0x138Du && value < last) {
            *sequence_state = (uint16_t)(CTSI_P29_IMAGE_DESC | value);
            return 0;
        }
        if (last <= 0x139Cu && value > last && value <= 0x13FDu) {
            *sequence_state = (uint16_t)(CTSI_P29_IMAGE_ASC | value);
            if (value == 0x13FDu)
                *sequence_state = CTSI_P29_IMAGE_TAIL_101F;
            return 0;
        }
        *sequence_state = 0u;
        return 0;
    }
    if ((state & CTSI_P29_IMAGE_ASC) && value > last && value <= 0x13FDu) {
        *sequence_state = value == 0x13FDu
                        ? CTSI_P29_IMAGE_TAIL_101F
                        : (uint16_t)(CTSI_P29_IMAGE_ASC | value);
        return 0;
    }
    *sequence_state = 0u;
    return 0;
}

int ctsi_measurement_p29_image_complete(uint16_t sequence_state)
{
    return sequence_state == CTSI_P29_IMAGE_COMPLETE;
}

int ctsi_fcch_epoch_commit(Dsp54MachineStamp now, uint64_t origin_qs)
{
    uint64_t scale, now_qs, remaining_qs, predicted_qs, target_qs, delta_qs;

    if (!origin_qs || !g_frame_tick_next)
        return 0;
    scale = GSM_QS_PER_MCU_CYCLE;
    const DspRadioPort *radio = &g_bc->tick_svc.radio;
    now_qs = now.mono_cycles / scale;
    const bool streaming = g_rxstream_on && radio->rf && radio->rf->radio.on;
    const uint64_t deadline = ctsi_fcch_sch_deadline(
        now.mono_cycles, streaming ? g_rf_block_next : 0u,
        (Dsp54RfProtocol)radio->dsp_image_protocol, g_port4_latch,
        (Dsp54RfTopology)radio->rf_topology, &g_bc->fcch_epoch_origin_qs);
    if (!deadline)
        return 0;
    target_qs = deadline / scale;
    remaining_qs = g_frame_tick_next > now.mono_cycles
                 ? (g_frame_tick_next - now.mono_cycles) / scale : 0u;
    predicted_qs = now_qs + remaining_qs;
    delta_qs = target_qs > predicted_qs ? target_qs - predicted_qs : 0;

    if (g_hot_env.ctsi_fcch_epoch_trace)
        fprintf(stderr,
                "[dsp54] CTSI-FCCH-EPOCH origin=%llu now=%llu "
                "predicted=%llu target=%llu delta=%llu host=%llu\n",
                (unsigned long long)origin_qs,
                (unsigned long long)now_qs,
                (unsigned long long)predicted_qs,
                (unsigned long long)target_qs,
                (unsigned long long)delta_qs,
                (unsigned long long)now.mono_cycles);

    ctsi_set_frame_deadline(now, deadline, "fcch-origin");
    if (streaming && g_rf_block_next != deadline) {
        Dsp54RfScheduleSnapshot rf_before =
            dsp54_bridge_rf_schedule_snapshot(g_bc);
        dsp54_bridge_rf_block_deadline_set(g_bc, g_frame_tick_next);
        dsp54_bridge_rf_schedule_edge(g_bc,
            DSP54_RF_SCHEDULE_REASON_FCCH_SEED, rf_before, g_host_cycle,
            now.mono_cycles, now.dsp_steps, 0u, 0u, 0);
    }
    /* Apply the acquired origin to the single handset counter. */
    Dsp54BridgeRfCounter *frame = &g_bc->rf_frame_counter;
    if (frame->counter.valid && origin_qs <= now_qs) {
        /* Use the burst coordinate supplied by the RF front end. */
        const unsigned lead = radio->rf && radio->rf->radio.legacy_rf_rx_window
                            ? 56u : 0u;
        const uint64_t period = frame->counter.top + 1u;
        uint16_t phase = (uint16_t)((now_qs - origin_qs + period -
                                     lead % period) % period);
        Dsp54RfCounterEqualityPolicy policy =
            dsp54_bridge_counter_write_policy(g_bc, now);
        if (dsp54_bridge_rf_counter_write_load(frame, phase, now.mono_cycles)
                == DSP54_RF_COUNTER_OK)
            dsp54_bridge_counter_schedule(g_bc, now, policy,
                DSP54_RF_COUNTER_OP_LOAD, phase);
    }
    ++g_rf_sync_generation;
    /* Acquisition withdraws the old TX reference. The RX compare can
     * continue through the search until the next validated SCH. */
    g_bc->sch_frame_origin = 0u;
    if (g_hot_env.ctsi_fcch_epoch_trace)
        fprintf(stderr,
                "[dsp54] CTSI-FCCH-EPOCH-COMMIT deadline=%llu "
                "counter=%u period=%u\n",
                (unsigned long long)g_frame_tick_next,
                ctsi_fine_sample(now), frame->counter.top + 1u);
    return 1;
}

/* P03 closes one finite FIFO/readout window; it does not deselect the block
 * source established by the deferred P0F terminal.  Keep refinement live
 * across incomplete windows until an external detector sweep supplies the
 * FCCH origin. READY retains that origin across unrelated receive windows
 * while awaiting commit. Pre-terminal scan windows remain idle. */
uint16_t ctsi_fcch_close_stage(uint16_t current_stage,
                               int detector_terminal)
{
    if (detector_terminal)
        return FCCH_EPOCH_READY;
    return current_stage == FCCH_EPOCH_REFINEMENT ||
           current_stage == FCCH_EPOCH_READY
         ? current_stage : FCCH_EPOCH_IDLE;
}

int ctsi_sch_epoch_commit(Dsp54MachineStamp now, struct CobbaRfState *rf,
                          uint64_t origin_qs)
{
    uint64_t scale, now_qs, remaining_qs, predicted_qs, target_qs, delta_qs;

    if (!origin_qs || !g_frame_tick_next)
        return 0;
    scale = GSM_QS_PER_MCU_CYCLE;
    const uint64_t offset = 51u * GSM_QS_PER_FRAME + 32u;
    if (origin_qs > UINT64_MAX / scale - offset)
        return 0;
    target_qs = origin_qs + offset;
    now_qs = now.mono_cycles / scale;
    if (target_qs <= now_qs)
        return 0;
    remaining_qs = g_frame_tick_next > now.mono_cycles
                 ? (g_frame_tick_next - now.mono_cycles) / scale : 0u;
    predicted_qs = now_qs + remaining_qs;
    if (target_qs <= predicted_qs)
        return 0;
    delta_qs = target_qs - predicted_qs;

    /* Closing the armed SCH receive gate commits the validated capture.  The
     * next same-position SCH edge is one 51-frame multiframe later and forms
     * the serving epoch.  Both operands are handset-local CTSI timestamps;
     * no descriptor, DSP PC, private RAM or BTS cursor participates. */
    ctsi_set_frame_deadline(now, target_qs * scale, "sch-origin");
    g_bc->rx_frame_next = g_frame_tick_next;
    g_bc->sch_frame_origin = g_frame_tick_next;
    ++g_rf_sync_generation;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_align_sch(&cobba_owner);
    /* Fresh SCH-handoff lock (if acquired): surface the tuned carrier. */
    cobba_meas_join_update(g_bc, rf->handset.synth_arfcn);
    cobba_rf_ctsi_sync_consume(&cobba_owner);
    if (g_hot_env.ctsi_fcch_epoch_trace)
        fprintf(stderr,
                "[dsp54] CTSI-SCH-EPOCH-COMMIT host=%llu target=%llu "
                "delta=%llu counter=%u period=%u\n",
                (unsigned long long)now.mono_cycles,
                (unsigned long long)g_frame_tick_next,
                (unsigned long long)delta_qs,
                ctsi_fine_sample(now), g_bc->rf_frame_counter.counter.top + 1u);
    return 1;
}

Dsp54RfRxBlockGateVector ctsi_rx_block_gate_vector(int rf_enabled)
{
    Dsp54RfRxBlockGateVector gates = { 0 };
    int p29_pending = g_bc->fcch_epoch_p29_stage != 0u;

    gates.rx_enabled = g_rxstream_on ? 1u : 0u;
    gates.rf_enabled = rf_enabled ? 1u : 0u;
    gates.short_profile = ctsi_rx_short_block_profile(
        g_port4_latch, p29_pending) ? 1u : 0u;
    gates.p04_scan_profile = g_port4_latch == 0x0032u ? 1u : 0u;
    gates.p29_pending = p29_pending ? 1u : 0u;
    /* A completed SCH or active FCCH refinement establishes a local
     * phase. Earlier acquisition uses the shared frame executor. */
    gates.local_epoch_valid =
        g_rf_sync_generation != 0u ||
        g_bc->fcch_epoch_stage == FCCH_EPOCH_REFINEMENT ||
        g_bc->fcch_epoch_stage == FCCH_EPOCH_READY;
    gates.deadline_armed = g_rf_block_next != 0u ? 1u : 0u;
    gates.active = dsp54_rf_rx_block_active(&gates);
    return gates;
}

/* Process-local observer state for the frame-expiry ledger.  It is deliberately
 * not part of D54SNAP: a resumed machine must not gain or lose a hardware edge
 * because a diagnostic remembered the host cycle of an earlier block. */
static uint64_t g_ctsi_rx_block_last_delivery_host;

uint64_t ctsi_rx_block_last_delivery_host(void)
{
    return g_ctsi_rx_block_last_delivery_host;
}

void ctsi_rx_block_note_delivery(uint64_t host)
{
    g_ctsi_rx_block_last_delivery_host = host;
}

/* Deferred RX contract ledger --------------------------------------------
 *
 * This is deliberately an observer, not another timing model.  The fixed
 * process-local ring keeps only externally visible CTSI/port/RF contract
 * facts; there is no fprintf or other I/O on a DSP/port callback.  Records
 * are emitted once by ctsi_rx_edge_ledger_flush(), also registered with
 * atexit for command-line runs.  The state is not part of D54SNAP, so
 * enabling it cannot alter snapshot size or restore ABI.
 *
 * DSP PC, private DARAM, descriptors, modes and BTS cursors are intentionally
 * absent.  The RF fields below are the public COBBA contract (FIFO/sample
 * provenance, serving/assignment epochs and lock state), useful for comparing
 * a registered A5 transaction with a post-release invalid/B6 transaction. */
#define CTSI_RX_EDGE_LEDGER_CAP 8192u
typedef struct {
    uint8_t kind;                 /* 1=p03, 2=port, 3=block, 4/5=p27 */
    uint8_t dir;                  /* 'R'/'W' for port records */
    uint8_t rise;
    uint8_t source_have;
    uint16_t pa, val, old_p03, new_p03;
    uint16_t p03, p04, p0f, p0e, p10;
    uint16_t counter_count, counter_period;
    uint16_t source_pos;
    uint16_t source_block;
    uint32_t counter_generation;
    uint32_t seq;
    uint32_t rf_frame, rf_pos;
    uint32_t rf_config_epoch, rf_assignment_generation;
    uint32_t rf_assignment_config_epoch, rf_assignment_native_config_epoch;
    uint64_t rf_master_qs;
    uint64_t rf_emitted_qs;
    uint64_t capture_source_qs;
    uint32_t source_fn;
    uint32_t source_capture_epoch, source_capture_index;
    uint32_t source_capture_expected_epoch;
    uint64_t source_qs;
    uint64_t host, dsp, rtc;
    uint64_t frame_next, rf_next, deadline, next_deadline;
    uint64_t events;
    uint64_t arm_now, counter_tick;
    unsigned counter_valid:1;
    unsigned p10_valid:1;
    unsigned rf_locked:1;
    unsigned rf_cfg_frozen:1;
    unsigned rf_rx_enabled:1;
    unsigned rf_sample_fifo:1;
    unsigned rf_sample_empty:1;
    unsigned capture_valid:1;
    unsigned capture_active:1;
    unsigned capture_setup:1;
    unsigned capture_token_valid:1;
    unsigned capture_slot_carried:1;
    unsigned capture_source_valid:1;
    unsigned source_capture:1;
    unsigned p27_activated:1;
    unsigned p27_discarded:1;
    unsigned rf_fifo_count:16;
    uint32_t capture_epoch, capture_block_generation, capture_fifo_generation;
    uint32_t capture_arm_generation;
    uint32_t capture_cursor, capture_count, capture_token_config_epoch;
    uint32_t capture_token_assignment_generation;
    uint32_t capture_token_native_config_epoch;
    uint32_t capture_source_fn;
    uint16_t capture_source_pos, capture_first_word;
    char capture_source_burst;
    char source_burst;
    char source_lane;
    char path[16];
} CtsiRxEdgeLedgerRecord;

typedef struct {
    int init, on, flushed;
    uint64_t after;
    /* The bounded ledger is a prefix plus a rotating suffix.  The prefix
     * keeps the first records (the transaction setup), while the suffix is
     * the chronological tail (the final records at shutdown).  Keeping the
     * two cursors separate avoids evicting the useful setup when a long idle
     * run produces a large number of middle records. */
    unsigned max, count, first_count, tail_head, tail_count, dropped, seq;
    int pending, p27_capture_pending;
    uint32_t p27_capture_epoch;
    unsigned port_window;
    uint16_t old_p03, new_p03, p04_latch, p0f_active;
    uint64_t arm_now, edge_host, edge_dsp, frame_next;
    uint64_t old_rf_next, new_rf_next;
    CtsiRxEdgeLedgerRecord records[CTSI_RX_EDGE_LEDGER_CAP];
} CtsiRxEdgeLedger;

static CtsiRxEdgeLedger g_ctsi_rx_edge_ledger;

void ctsi_rx_edge_ledger_flush(void);

static void ctsi_rx_edge_ledger_lazy(void)
{
    const char *v;

    if (g_ctsi_rx_edge_ledger.init)
        return;
    g_ctsi_rx_edge_ledger.init = 1;
    v = getenv("DSP54_RX_EDGE_LEDGER");
    g_ctsi_rx_edge_ledger.on = v && *v && strcmp(v, "0") != 0;
    g_ctsi_rx_edge_ledger.max = CTSI_RX_EDGE_LEDGER_CAP;
    v = getenv("DSP54_RX_EDGE_LEDGER_MAX");
    if (v && *v) {
        unsigned n = (unsigned)strtoul(v, NULL, 0);
        if (n)
            g_ctsi_rx_edge_ledger.max = n > CTSI_RX_EDGE_LEDGER_CAP
                                      ? CTSI_RX_EDGE_LEDGER_CAP : n;
    }
    v = getenv("DSP54_RX_EDGE_LEDGER_AFTER");
    if (v && *v)
        g_ctsi_rx_edge_ledger.after = strtoull(v, NULL, 0);
    if (g_ctsi_rx_edge_ledger.on)
        (void)atexit(ctsi_rx_edge_ledger_flush);
}

static int ctsi_rx_edge_ledger_visible(Dsp54MachineStamp now)
{
    return now.dsp_steps >= g_ctsi_rx_edge_ledger.after;
}

/* Retain at least one record in the permanent prefix, including for the
 * smallest odd override (max=1).  The remaining slots form the rotating
 * chronological tail.  These helpers intentionally take max as an argument
 * so all index math remains safe when an environment override changes the
 * capacity. */
static unsigned ctsi_rx_edge_ledger_first_cap(unsigned max)
{
    return max ? (max + 1u) / 2u : 0u;
}

static unsigned ctsi_rx_edge_ledger_tail_cap(unsigned max)
{
    unsigned first = ctsi_rx_edge_ledger_first_cap(max);
    return max >= first ? max - first : 0u;
}

static unsigned ctsi_rx_edge_ledger_tail_slot(unsigned max,
                                               unsigned tail_head,
                                               unsigned tail_index)
{
    unsigned first = ctsi_rx_edge_ledger_first_cap(max);
    unsigned tail = ctsi_rx_edge_ledger_tail_cap(max);

    /* Callers only request a slot when tail is non-zero.  Keep the helper
     * fail-closed anyway so a malformed diagnostic override cannot divide by
     * zero or index outside records[]. */
    if (!tail)
        return first < max ? first : 0u;
    return first + (tail_head + tail_index) % tail;
}

static void ctsi_rx_edge_ledger_fill(CtsiRxEdgeLedgerRecord *r,
                                     Dsp54MachineStamp now,
                                     struct CobbaRfState *rf_state)
{
    CobbaRfContractState rf;

    memset(r, 0, sizeof *r);
    r->source_lane = '-';
    r->source_capture_index = UINT32_MAX;
    r->host = g_host_cycle;
    r->dsp = now.dsp_steps;
    r->rtc = now.mono_cycles;
    r->p03 = g_port3_latch;
    r->p04 = g_port4_latch;
    r->p0f = g_bc->rf_frame_counter.compare;
    r->p0e = g_bc->rf_frame_counter.counter.top;
    r->p10_valid = dsp54_rf_counter_read_rollovers(
        &g_bc->rf_frame_counter.counter, now.mono_cycles / GSM_QS_PER_MCU_CYCLE,
        &r->p10) == DSP54_RF_COUNTER_OK;
    r->frame_next = g_frame_tick_next;
    r->rf_next = g_rf_block_next;
    const Dsp54RfCounter *counter = &g_bc->rf_frame_counter.counter;
    r->counter_valid = dsp54_bridge_rf_counter_read(
        &g_bc->rf_frame_counter, now.mono_cycles, &r->counter_count)
        == DSP54_RF_COUNTER_OK;
    r->counter_period = counter->top + 1u;
    r->counter_tick = counter->anchor_tick * GSM_QS_PER_MCU_CYCLE;
    r->counter_generation = counter->epoch_generation;
    memset(&rf, 0, sizeof rf);
    /* Host/BTS contract facts are diagnostic authority, even for a deferred
     * observer.  Keep them behind the audited, fail-closed seam; callers that
     * need these fields opt in with DSP54_HOST_OBS=1 alongside the ledger. */
    dsp54_diag_rf_contract_state(&rf);
    r->rf_frame = rf.frame;
    r->rf_pos = rf.pos;
    r->rf_config_epoch = rf.config_epoch;
    r->rf_assignment_generation = rf.assignment_generation;
    r->rf_assignment_config_epoch = rf.assignment_config_epoch;
    r->rf_assignment_native_config_epoch = rf.assignment_native_config_epoch;
    r->rf_master_qs = rf.master_qs;
    r->rf_emitted_qs = rf.emitted_qs;
    r->rf_fifo_count = rf.fifo_count > 0xffffu ? 0xffffu
                                               : (unsigned)rf.fifo_count;
    r->rf_locked = rf.bts_locked ? 1u : 0u;
    r->rf_cfg_frozen = rf.bts_cfg_frozen ? 1u : 0u;
    r->rf_rx_enabled = rf.rx_enabled ? 1u : 0u;
    r->rf_sample_fifo = rf.last_sample_from_fifo ? 1u : 0u;
    r->rf_sample_empty = rf.last_sample_empty ? 1u : 0u;
    r->source_burst = rf.burst ? rf.burst : '-';
    {
        CobbaRfCaptureSetupState cap;
        memset(&cap, 0, sizeof cap);
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf_state);
        cobba_rf_capture_setup_state(&cobba_owner, &cap);
        r->capture_epoch = cap.capture_epoch;
        r->capture_block_generation = cap.capture_block_generation;
        r->capture_fifo_generation = cap.fifo_block_generation;
        r->capture_arm_generation = cap.capture_setup_arm_generation;
        r->capture_cursor = cap.capture_cursor;
        r->capture_count = cap.capture_count;
        r->capture_token_config_epoch = cap.token_config_epoch;
        r->capture_token_assignment_generation =
            cap.token_assignment_generation;
        r->capture_token_native_config_epoch =
            cap.token_native_config_epoch;
        r->capture_valid = cap.capture_valid ? 1u : 0u;
        r->capture_active = cap.capture_active ? 1u : 0u;
        r->capture_setup = cap.setup_pending ? 1u : 0u;
        r->capture_token_valid = cap.token_valid ? 1u : 0u;
        r->capture_slot_carried = cap.assigned_slot_carried ? 1u : 0u;
        r->capture_source_valid = cap.source_valid ? 1u : 0u;
        r->capture_source_qs = cap.source_qs;
        r->capture_source_fn = cap.source_fn;
        r->capture_source_pos = cap.source_pos > 0xffffu ? 0xffffu
                                                           : (uint16_t)cap.source_pos;
        r->capture_source_burst = cap.source_burst ? cap.source_burst : '-';
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf_state);
        r->capture_first_word = cobba_rf_capture_peek_word(&cobba_owner2, 0u);
    }
}

static void ctsi_rx_edge_ledger_push(CtsiRxEdgeLedgerRecord *record)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    unsigned slot, first_cap, tail_cap;

    if (!l->on || !l->max || l->flushed)
        return;
    record->kind = record->kind ? record->kind : 2u;
    first_cap = ctsi_rx_edge_ledger_first_cap(l->max);
    tail_cap = ctsi_rx_edge_ledger_tail_cap(l->max);

    if (l->first_count < first_cap) {
        /* Prefix records occupy [0, first_cap) and are never overwritten. */
        slot = l->first_count++;
    } else if (!tail_cap) {
        /* max=1 has no suffix: retain the first record and count all later
         * records as omitted middle/tail observations. */
        ++l->dropped;
        return;
    } else if (l->tail_count < tail_cap) {
        slot = ctsi_rx_edge_ledger_tail_slot(l->max, l->tail_head,
                                             l->tail_count++);
    } else {
        /* Once the suffix is full, rotate only that suffix. */
        slot = ctsi_rx_edge_ledger_tail_slot(l->max, l->tail_head, 0u);
        l->tail_head = (l->tail_head + 1u) % tail_cap;
        ++l->dropped;
    }
    /* count is the number of records retained, not the number observed.  A
     * full suffix overwrites one retained record, so its rotation must not
     * grow the advertised bounded count. */
    l->count = l->first_count + l->tail_count;
    record->seq = ++l->seq;
    l->records[slot] = *record;
}

void ctsi_rx_edge_ledger_p03(Dsp54MachineStamp now, struct CobbaRfState *rf,
                             uint16_t old_p03,
                             uint16_t new_p03, uint16_t p04_latch,
                             uint16_t p0f_active, uint64_t arm_now,
                             uint64_t old_rf_next, uint64_t new_rf_next)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    CtsiRxEdgeLedgerRecord record;
    int rising, selected;

    ctsi_rx_edge_ledger_lazy();
    if (!l->on || old_p03 == new_p03)
        return;
    selected = old_p03 == 0x0154u || old_p03 == 0x0155u ||
               new_p03 == 0x0154u || new_p03 == 0x0155u;
    if (!selected)
        return;

    rising = (new_p03 & 1u) != 0 && (old_p03 & 1u) == 0;
    l->old_p03 = old_p03;
    l->new_p03 = new_p03;
    l->p04_latch = p04_latch;
    l->p0f_active = p0f_active;
    l->arm_now = arm_now;
    l->edge_host = g_host_cycle;
    l->edge_dsp = now.dsp_steps;
    l->frame_next = g_frame_tick_next;
    l->old_rf_next = old_rf_next;
    l->new_rf_next = new_rf_next;

    /* The first short-block edge after a P03 rising edge is the join point
     * with the RF source.  A falling edge closes the pending transaction. */
    l->pending = rising ? 1 : 0;
    l->port_window = 128u;

    if (!ctsi_rx_edge_ledger_visible(now))
        return;
    ctsi_rx_edge_ledger_fill(&record, now, rf);
    record.kind = 1u;
    record.rise = rising ? 1u : 0u;
    record.old_p03 = old_p03;
    record.new_p03 = new_p03;
    record.p04 = p04_latch;
    record.p0f = p0f_active;
    record.arm_now = arm_now;
    record.rf_next = new_rf_next;
    record.deadline = old_rf_next;
    record.next_deadline = new_rf_next;
    ctsi_rx_edge_ledger_push(&record);
}

void ctsi_rx_edge_ledger_block(Dsp54MachineStamp now, struct CobbaRfState *rf,
                               const char *path,
                               uint64_t deadline, uint64_t next_deadline,
                               uint64_t events)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    CtsiRxEdgeLedgerRecord record;
    uint64_t src_qs = 0u;
    uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
    char src_burst = '-', src_lane = '-';
    int have_source;

    ctsi_rx_edge_ledger_lazy();
    if (!l->on || !l->pending || !ctsi_rx_edge_ledger_visible(now))
        return;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    have_source = cobba_rf_last_sample_source(&cobba_owner,
        &src_qs, &src_fn, &src_pos, &src_burst, &src_lane, &src_block);
    ctsi_rx_edge_ledger_fill(&record, now, rf);
    record.kind = 3u;
    record.p03 = l->new_p03;
    record.p04 = l->p04_latch;
    record.p0f = l->p0f_active;
    record.deadline = deadline;
    record.next_deadline = next_deadline;
    record.events = events;
    record.source_have = have_source ? 1u : 0u;
    record.source_qs = src_qs;
    record.source_fn = src_fn;
    record.source_pos = src_pos > 0xffffu ? 0xffffu : (uint16_t)src_pos;
    record.source_block = src_block > 0xffffu ? 0xffffu : (uint16_t)src_block;
    record.source_burst = src_burst ? src_burst : '-';
    record.source_lane = src_lane ? src_lane : '-';
    if (path)
        snprintf(record.path, sizeof record.path, "%s", path);
    ctsi_rx_edge_ledger_push(&record);
    l->pending = 0;
}

void ctsi_rx_edge_ledger_p27_setup(
    Dsp54MachineStamp now, struct CobbaRfState *rf, uint16_t value,
    const CobbaRfCaptureSetupState *before,
    unsigned activated, unsigned discarded)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    CtsiRxEdgeLedgerRecord record;
    uint64_t src_qs = 0u;
    uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
    uint32_t capture_epoch = 0u, capture_index = UINT32_MAX;
    char src_burst = '-', src_lane = '-';

    ctsi_rx_edge_ledger_lazy();
    if (!l->on || !before || (!activated && !discarded))
        return;
    if (activated) {
        /* Activation flushes the old FIFO before selecting this immutable
         * image.  Keep watching until a later P27 pop actually returns a word
         * tagged with this epoch; the activation read itself can underrun. */
        l->p27_capture_pending = 1;
        l->p27_capture_epoch = before->capture_epoch;
    }
    if (!ctsi_rx_edge_ledger_visible(now))
        return;
    ctsi_rx_edge_ledger_fill(&record, now, rf);
    record.kind = 4u;
    record.dir = 'R';
    record.pa = 0x27u;
    record.val = value;
    record.p27_activated = activated ? 1u : 0u;
    record.p27_discarded = discarded ? 1u : 0u;
    record.source_capture_expected_epoch = before->capture_epoch;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    record.source_have = cobba_rf_last_sample_source(&cobba_owner,
        &src_qs, &src_fn, &src_pos, &src_burst, &src_lane, &src_block)
                             ? 1u : 0u;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
    record.source_capture = cobba_rf_last_sample_capture_source(&cobba_owner2,
        &capture_epoch, &capture_index) ? 1u : 0u;
    record.source_qs = src_qs;
    record.source_fn = src_fn;
    record.source_pos = src_pos > 0xffffu ? 0xffffu : (uint16_t)src_pos;
    record.source_block = src_block > 0xffffu
                            ? 0xffffu : (uint16_t)src_block;
    record.source_burst = src_burst ? src_burst : '-';
    record.source_lane = src_lane ? src_lane : '-';
    record.source_capture_epoch = capture_epoch;
    record.source_capture_index = capture_index;
    snprintf(record.path, sizeof record.path, "p27-activate");
    ctsi_rx_edge_ledger_push(&record);
}

void ctsi_rx_edge_ledger_port(Dsp54MachineStamp now, struct CobbaRfState *rf,
                              int is_write,
                              uint16_t pa, uint16_t value)
{
    CtsiRxEdgeLedgerRecord record;

    ctsi_rx_edge_ledger_lazy();
    if (!g_ctsi_rx_edge_ledger.on)
        return;
    /* An activation read can precede the producer edge and return an empty
     * FIFO.  Wait for the first P27 pop whose transport provenance actually
     * names the activated finite image. */
    if (pa == 0x27u) {
        uint64_t src_qs = 0u;
        uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
        uint32_t capture_epoch = 0u, capture_index = UINT32_MAX;
        char src_burst = '-', src_lane = '-';

        if (is_write || !g_ctsi_rx_edge_ledger.p27_capture_pending)
            return;
        if (!ctsi_rx_edge_ledger_visible(now))
            return;
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
        if (!cobba_rf_last_sample_capture_source(&cobba_owner,
                &capture_epoch, &capture_index))
            return;
        ctsi_rx_edge_ledger_fill(&record, now, rf);
        record.kind = 5u;
        record.dir = 'R';
        record.pa = pa;
        record.val = value;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
    record.source_have = cobba_rf_last_sample_source(&cobba_owner2,
            &src_qs, &src_fn, &src_pos, &src_burst, &src_lane, &src_block)
                                 ? 1u : 0u;
        record.source_capture = 1u;
        record.source_qs = src_qs;
        record.source_fn = src_fn;
        record.source_pos = src_pos > 0xffffu ? 0xffffu : (uint16_t)src_pos;
        record.source_block = src_block > 0xffffu
                                ? 0xffffu : (uint16_t)src_block;
        record.source_burst = src_burst ? src_burst : '-';
        record.source_lane = src_lane ? src_lane : '-';
        record.source_capture_epoch = capture_epoch;
        record.source_capture_index = capture_index;
        record.source_capture_expected_epoch =
            g_ctsi_rx_edge_ledger.p27_capture_epoch;
        snprintf(record.path, sizeof record.path, "p27-capture");
        ctsi_rx_edge_ledger_push(&record);
        g_ctsi_rx_edge_ledger.p27_capture_pending = 0;
        return;
    }
    if (!ctsi_rx_edge_ledger_visible(now))
        return;
    /* P03 edge records carry the full latch transition.  P04 publication is
     * itself an externally visible transaction and is sampled on writes.
     * Timer reads/writes are retained only in the short transition window
     * opened by a P03 edge; this prevents idle P0E/P0F/P10 polling from
     * evicting the pre-call and post-release records we need to compare. */
    if (pa == 0x04u) {
        if (!is_write)
            return;
    } else if (pa != 0x0Eu && pa != 0x0Fu && pa != 0x10u) {
        return;
    } else if (!g_ctsi_rx_edge_ledger.port_window) {
        return;
    }
    ctsi_rx_edge_ledger_fill(&record, now, rf);
    record.kind = 2u;
    record.dir = is_write ? 'W' : 'R';
    record.pa = pa;
    record.val = value;
    ctsi_rx_edge_ledger_push(&record);
    if (pa != 0x04u && g_ctsi_rx_edge_ledger.port_window)
        --g_ctsi_rx_edge_ledger.port_window;
}

static void ctsi_rx_edge_ledger_print_record(
    const CtsiRxEdgeLedgerRecord *r)
{
    fprintf(stderr,
            "[dsp54] RXLEDGER seq=%u kind=%u dir=%c pa=%02x val=%04x "
            "old=%04x new=%04x rise=%u path=%s host=%llu dsp=%llu rtc=%llu "
            "p03=%04x p04=%04x p0f=%04x p0e=%04x p10=%04x/v%u "
            "frame_next=%llu rf_next=%llu "
            "deadline=%llu next=%llu events=%llu "
            "counter=%u/%u/%u/%llu/gen%u "
            "rf=frame:%u/pos:%u/lock:%u/frozen:%u/rx:%u/fifo:%u/sample_fifo:%u/empty:%u/"
            "cfg:%u/asg:%u/acfg:%u/anative:%u/master_qs:%llu/emitted_qs:%llu "
            "cap=e%u/bg%u/fg%u/arm%u/cur%u/%u/v%u/a%u/setup%u/tok%u/%u/%u/%u/slot%u/"
            "src=%u/%llu/%u/%u/%c/word:%04x "
            "source=%u/%llu/%u/%u/%c/%c/%u/cap%u/e%u/i%u "
            "p27=%u/%u/expect%u\n",
            r->seq, r->kind, r->dir ? r->dir : '-', r->pa, r->val,
            r->old_p03, r->new_p03, r->rise, r->path,
            (unsigned long long)r->host, (unsigned long long)r->dsp,
            (unsigned long long)r->rtc, r->p03, r->p04, r->p0f, r->p0e,
            r->p10, r->p10_valid,
            (unsigned long long)r->frame_next,
            (unsigned long long)r->rf_next,
            (unsigned long long)r->deadline,
            (unsigned long long)r->next_deadline,
            (unsigned long long)r->events,
            r->counter_valid, r->counter_count, r->counter_period,
            (unsigned long long)r->counter_tick,
            r->counter_generation,
            r->rf_frame, r->rf_pos, r->rf_locked, r->rf_cfg_frozen,
            r->rf_rx_enabled, r->rf_fifo_count, r->rf_sample_fifo,
            r->rf_sample_empty, r->rf_config_epoch,
            r->rf_assignment_generation, r->rf_assignment_config_epoch,
            r->rf_assignment_native_config_epoch,
            (unsigned long long)r->rf_master_qs,
            (unsigned long long)r->rf_emitted_qs,
            r->capture_epoch, r->capture_block_generation,
            r->capture_fifo_generation, r->capture_arm_generation,
            r->capture_cursor,
            r->capture_count, r->capture_valid, r->capture_active,
            r->capture_setup, r->capture_token_valid,
            r->capture_token_config_epoch,
            r->capture_token_assignment_generation,
            r->capture_token_native_config_epoch,
            r->capture_slot_carried, r->capture_source_valid,
            (unsigned long long)r->capture_source_qs,
            r->capture_source_fn, r->capture_source_pos,
            r->capture_source_burst, r->capture_first_word,
            r->source_have,
            (unsigned long long)r->source_qs,
            r->source_fn, r->source_pos, r->source_burst,
            r->source_lane, r->source_block,
            r->source_capture, r->source_capture_epoch,
            r->source_capture_index, r->p27_activated,
            r->p27_discarded, r->source_capture_expected_epoch);
}

void ctsi_rx_edge_ledger_flush(void)
{
    CtsiRxEdgeLedger *l = &g_ctsi_rx_edge_ledger;
    unsigned i, slot, tail_cap;

    if (!l->on || l->flushed)
        return;
    l->flushed = 1;
    tail_cap = ctsi_rx_edge_ledger_tail_cap(l->max);
    fprintf(stderr, "[dsp54] RXLEDGER-BEGIN records=%u dropped=%u max=%u "
                    "first=%u tail=%u/%u retention=first+last after=%llu\n",
            l->count, l->dropped, l->max, l->first_count, l->tail_count,
            tail_cap,
            (unsigned long long)l->after);
    /* Prefix is already chronological. */
    for (i = 0u; i < l->first_count; ++i) {
        CtsiRxEdgeLedgerRecord *r;
        slot = i;
        r = &l->records[slot];
        ctsi_rx_edge_ledger_print_record(r);
    }
    /* Suffix starts at tail_head (the oldest retained tail record) and is
     * emitted in chronological order, wrapping within the suffix only. */
    for (i = 0u; i < l->tail_count; ++i) {
        CtsiRxEdgeLedgerRecord *r;
        slot = ctsi_rx_edge_ledger_tail_slot(l->max, l->tail_head, i);
        r = &l->records[slot];
        ctsi_rx_edge_ledger_print_record(r);
    }
    fprintf(stderr, "[dsp54] RXLEDGER-END records=%u dropped=%u first=%u tail=%u\n",
            l->count, l->dropped, l->first_count, l->tail_count);
}

/* P04=0x0000 one-window transaction ledger --------------------------------
 *
 * Lean-safe, default-off observer for the pre-epoch hunt cadence question:
 * captures exactly one sustained producer-armed P03-bit0 open window (any
 * P04; the value is recorded per record), reporting P03 edges, every 32-word
 * producer delivery (each block
 * service raises exactly one INT0 with the same event count, so block
 * records give the INT0 cadence), P0F one-shot expiries, FIFO occupancy,
 * and P27 sample reads.  All inputs are external port latches and the
 * public COBBA contract (FIFO count, last-sample provenance); no DSP PC,
 * private DARAM, descriptor, mode, payload, model ID, or BTS cursor
 * participates, and nothing here feeds back into timing or FIFO behavior.
 * Enable with DSP54_P0000_LEDGER=1; DSP54_P0000_LEDGER_AFTER gates the arming
 * host cycle; DSP54_P0000_LEDGER_MAX bounds retained records.  State is
 * process-local and not part of D54SNAP, so enabling it cannot alter
 * snapshot size or restore ABI. */
#define P0000_LEDGER_CAP 512u
#define P0000_LEDGER_MAXCAP 2048u
typedef struct {
    uint8_t kind; /* 1=p03 edge, 2=block, 3=p27, 4=p0f expiry */
    uint8_t rise;
    uint8_t empty;
    uint8_t from_fifo;
    uint8_t p29_fcch;
    uint8_t p29_cap;
    uint16_t srcfn;
    uint16_t p03, p04, p0f;
    uint16_t rv;
    uint16_t fifo;
    uint16_t old_p03, new_p03;
    uint64_t host, dsp, rtc;
    uint64_t deadline, next_deadline;
    uint64_t events;
    uint64_t arm_host;
    char burst, lane;
    char path[16];
} P0000LedgerRecord;
static struct {
    int init, on, armed, done, flushed;
    uint64_t after;
    unsigned max, count, dropped;
    uint64_t arm_host;
    unsigned arm_count;
    P0000LedgerRecord records[P0000_LEDGER_MAXCAP];
} g_p0000_ledger;

void p0000_window_flush(void);

static void p0000_ledger_lazy(void)
{
    const char *v;

    if (g_p0000_ledger.init)
        return;
    g_p0000_ledger.init = 1;
    v = getenv("DSP54_P0000_LEDGER");
    g_p0000_ledger.on = v && *v && strcmp(v, "0") != 0;
    g_p0000_ledger.max = P0000_LEDGER_CAP;
    v = getenv("DSP54_P0000_LEDGER_MAX");
    if (v && *v) {
        unsigned n = (unsigned)strtoul(v, NULL, 0);
        if (n)
            g_p0000_ledger.max = n > P0000_LEDGER_MAXCAP
                                     ? P0000_LEDGER_MAXCAP : n;
    }
    v = getenv("DSP54_P0000_LEDGER_AFTER");
    if (v && *v)
        g_p0000_ledger.after = strtoull(v, NULL, 0);
    if (g_p0000_ledger.on)
        (void)atexit(p0000_window_flush);
}

static void p0000_ledger_fill(P0000LedgerRecord *r, Dsp54MachineStamp now,
                              struct CobbaRfState *rf_state)
{
    memset(r, 0, sizeof *r);
    r->burst = '-';
    r->lane = '-';
    r->host = g_host_cycle;
    r->dsp = now.dsp_steps;
    r->rtc = now.mono_cycles;
    r->p03 = g_port3_latch;
    r->p04 = g_port4_latch;
    r->p0f = g_bc->rf_frame_counter.compare;
    r->p29_fcch = (uint8_t)(g_bc->fcch_epoch_p29_stage & 0xFFu);
    r->p29_cap = (uint8_t)(g_bc->capture_p29_stage & 0xFFu);
    {   /* P0000 ledger is diagnostic: observe the FIFO through the named
         * diag seam (DSP54_PRIVATE_OBS-gated), never the raw RF API. */
        unsigned fifo = dsp54_diag_rf_fifo_count();
        (void)rf_state;
        r->fifo = fifo > 0xffffu ? 0xffffu : (uint16_t)fifo;
    }
    r->arm_host = g_p0000_ledger.arm_host;
}

static void p0000_ledger_push(P0000LedgerRecord *record)
{
    if (!g_p0000_ledger.on || g_p0000_ledger.flushed)
        return;
    if (g_p0000_ledger.count < g_p0000_ledger.max)
        g_p0000_ledger.records[g_p0000_ledger.count++] = *record;
    else
        ++g_p0000_ledger.dropped;
}

static void p0000_ledger_sample_source(P0000LedgerRecord *r,
                                       struct CobbaRfState *rf_state)
{
    uint64_t src_qs = 0u;
    uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
    char src_burst = '-', src_lane = '-';
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf_state);
    if (cobba_rf_last_sample_source(&cobba_owner,
            &src_qs, &src_fn, &src_pos, &src_burst, &src_lane, &src_block)) {
        r->burst = src_burst ? src_burst : '-';
        r->lane = src_lane ? src_lane : '-';
    }
}

void p0000_window_p03(Dsp54MachineStamp now, struct CobbaRfState *rf,
                      uint16_t old_p03, uint16_t new_p03, uint16_t p04_latch,
                      uint16_t p0f_active, uint64_t arm_now,
                      uint64_t old_rf_next, uint64_t new_rf_next)
{
    int rising;
    P0000LedgerRecord record;

    p0000_ledger_lazy();
    if (!g_p0000_ledger.on || g_p0000_ledger.done)
        return;
    if (((old_p03 ^ new_p03) & 1u) == 0u)
        return;
    rising = (new_p03 & 1u) != 0;
    if (rising) {
        if (g_p0000_ledger.armed)
            return;
        /* Require the armed independent deadline so P04=0x0032 scan windows
         * (which leave it zero) never open a transaction.  P04 is recorded
         * per record; the hunt handoff uses 0x3A98, captures 0x0834/0x0299. */
        if (new_rf_next == 0u)
            return;
        if (g_host_cycle < g_p0000_ledger.after)
            return;
        g_p0000_ledger.armed = 1;
        g_p0000_ledger.arm_host = g_host_cycle;
        g_p0000_ledger.arm_count = g_p0000_ledger.count;
    } else if (!g_p0000_ledger.armed) {
        return;
    } else if (g_host_cycle - g_p0000_ledger.arm_host < 128u) {
        /* Latch-write blip, not a receive dwell: a genuine producer window
         * must hold at least a fraction of one 32-qs block period (384 host
         * cycles at scale 12).  Drop the blip's edge records and keep
         * looking; still external host-cycle state only. */
        g_p0000_ledger.count = g_p0000_ledger.arm_count;
        g_p0000_ledger.armed = 0;
        g_p0000_ledger.arm_host = 0u;
        return;
    }
    p0000_ledger_fill(&record, now, rf);
    record.kind = 1u;
    record.rise = rising ? 1u : 0u;
    record.old_p03 = old_p03;
    record.new_p03 = new_p03;
    record.p04 = p04_latch;
    record.p0f = p0f_active;
    record.deadline = old_rf_next;
    record.next_deadline = new_rf_next;
    (void)arm_now;
    p0000_ledger_push(&record);
    if (!rising) {
        g_p0000_ledger.armed = 0;
        g_p0000_ledger.done = 1;
        p0000_window_flush();
    }
}

void p0000_window_block(Dsp54MachineStamp now, struct CobbaRfState *rf,
                        const char *path, uint64_t deadline,
                        uint64_t next_deadline, uint64_t events)
{
    P0000LedgerRecord record;

    p0000_ledger_lazy();
    if (!g_p0000_ledger.on || !g_p0000_ledger.armed ||
        g_p0000_ledger.done)
        return;
    p0000_ledger_fill(&record, now, rf);
    record.kind = 2u;
    record.deadline = deadline;
    record.next_deadline = next_deadline;
    record.events = events;
    /* Provenance of the just-clocked tail word (not last_sample_*, which
     * still reflects the previous P27 read).  Bridge-visible FIFO tags;
     * no DSP state. */
    if (rf->handset.fifo_count > 0u) {
        unsigned tail = (rf->handset.fifo_head +
                         rf->handset.fifo_count - 1u) % RF_FIFO_WORDS;
        uint32_t src_fn = rf->handset.fifo_src_fn[tail];
        record.rv = rf->handset.fifo[tail];
        record.burst = rf->handset.fifo_src_burst[tail] ?
                       rf->handset.fifo_src_burst[tail] : '-';
        record.lane = rf->handset.fifo_src_lane[tail] ?
                      rf->handset.fifo_src_lane[tail] : '-';
        record.srcfn = src_fn > 0xffffu ? 0xffffu : (uint16_t)src_fn;
    } else {
        p0000_ledger_sample_source(&record, rf);
    }
    if (path)
        snprintf(record.path, sizeof record.path, "%s", path);
    p0000_ledger_push(&record);
}

void p0000_window_p27(Dsp54MachineStamp now, struct CobbaRfState *rf,
                      uint16_t rv)
{
    P0000LedgerRecord record;

    p0000_ledger_lazy();
    if (!g_p0000_ledger.on || !g_p0000_ledger.armed ||
        g_p0000_ledger.done)
        return;
    p0000_ledger_fill(&record, now, rf);
    record.kind = 3u;
    record.rv = rv;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    record.empty = cobba_rf_last_sample_empty(&cobba_owner) ? 1u : 0u;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
    record.from_fifo = cobba_rf_last_sample_from_fifo(&cobba_owner2) ? 1u : 0u;
    p0000_ledger_sample_source(&record, rf);
    p0000_ledger_push(&record);
}

void p0000_window_p0f(Dsp54MachineStamp now, struct CobbaRfState *rf,
                      uint64_t deadline)
{
    P0000LedgerRecord record;

    p0000_ledger_lazy();
    if (!g_p0000_ledger.on || !g_p0000_ledger.armed ||
        g_p0000_ledger.done)
        return;
    p0000_ledger_fill(&record, now, rf);
    record.kind = 4u;
    record.deadline = deadline;
    p0000_ledger_push(&record);
}

void p0000_window_flush(void)
{
    unsigned i;
    static const char *const kinds[] = {
        "?", "p03", "block", "p27", "p0f"
    };

    if (!g_p0000_ledger.init || !g_p0000_ledger.on ||
        g_p0000_ledger.flushed)
        return;
    g_p0000_ledger.flushed = 1;
    fprintf(stderr,
            "[p0000] BEGIN records=%u dropped=%u max=%u after=%llu\n",
            g_p0000_ledger.count, g_p0000_ledger.dropped,
            g_p0000_ledger.max,
            (unsigned long long)g_p0000_ledger.after);
    for (i = 0u; i < g_p0000_ledger.count; ++i) {
        P0000LedgerRecord *r = &g_p0000_ledger.records[i];
        fprintf(stderr,
                "[p0000] seq=%u kind=%s host=%llu dsp=%llu rtc=%llu "
                "p03=%04x->%04x p04=%04x p0f=%04x rise=%u "
                "p29f=%u p29c=%u srcfn=%u "
                "fifo=%u empty=%u fdf=%u rv=%04x burst=%c lane=%c "
                "deadline=%llu next=%llu events=%llu arm_host=%llu "
                "path=%s\n",
                i + 1u, kinds[r->kind <= 4u ? r->kind : 0u],
                (unsigned long long)r->host,
                (unsigned long long)r->dsp,
                (unsigned long long)r->rtc,
                r->old_p03, r->new_p03, r->p04, r->p0f, r->rise,
                r->p29_fcch, r->p29_cap, r->srcfn,
                r->fifo, r->empty, r->from_fifo, r->rv, r->burst,
                r->lane,
                (unsigned long long)r->deadline,
                (unsigned long long)r->next_deadline,
                (unsigned long long)r->events,
                (unsigned long long)r->arm_host,
                r->path);
    }
    fprintf(stderr, "[p0000] END records=%u dropped=%u\n",
            g_p0000_ledger.count, g_p0000_ledger.dropped);
}

#ifdef DSP54_TEST_HOOKS
int mad2_dsp_c54x_test_rx_short_block_profile(uint16_t port4_latch,
                                               int p29_transaction_pending)
{
    return ctsi_rx_short_block_profile(port4_latch,
                                       p29_transaction_pending);
}

int mad2_dsp_c54x_test_rx_deferred_block_profile(
    uint16_t port4_latch, uint16_t active_port0f_value,
    int rx_selected, int p29_transaction_pending)
{
    return ctsi_rx_deferred_block_profile(port4_latch, active_port0f_value,
                                          rx_selected,
                                          p29_transaction_pending);
}

int mad2_dsp_c54x_test_rx_immediate_block_profile(
    uint16_t port4_latch, int p29_transaction_pending,
    uint16_t active_port0f_value, int rx_selected)
{
    return ctsi_rx_immediate_block_profile(
        port4_latch, p29_transaction_pending, active_port0f_value,
        rx_selected);
}

uint64_t mad2_dsp_c54x_test_fcch_sch_target_qs(uint64_t origin_qs, Dsp54RfProtocol protocol,
                                               uint16_t p04, Dsp54RfTopology topology)
{
    const uint64_t scale = GSM_QS_PER_MCU_CYCLE;
    return origin_qs > UINT64_MAX / scale ? 0u :
        ctsi_fcch_sch_deadline(origin_qs * scale, 0u, protocol, p04, topology, NULL) / scale;
}

int mad2_dsp_c54x_test_fcch_sweep_origin(uint64_t close_qs,
                                         int sweep_complete,
                                         uint64_t *origin_qs)
{
    return ctsi_fcch_sweep_origin(close_qs, sweep_complete, origin_qs);
}

int mad2_dsp_c54x_test_fcch_refinement_complete(uint16_t epoch_stage,
                                                uint16_t p04,
                                                uint16_t active_p0f,
                                                int rx_selected)
{
    return ctsi_fcch_refinement_complete(epoch_stage, p04, active_p0f, rx_selected);
}

uint16_t mad2_dsp_c54x_test_fcch_close_stage(uint16_t current_stage,
                                             int detector_terminal)
{
    return ctsi_fcch_close_stage(current_stage, detector_terminal);
}

int mad2_dsp_c54x_test_fcch_p29_sequence_advance(
    uint16_t *sequence_stage, uint16_t value, int p03_enabled,
    uint16_t port4_latch)
{
    return ctsi_fcch_p29_sequence_advance(sequence_stage, value,
                                          p03_enabled, port4_latch);
}

int mad2_dsp_c54x_test_capture_p29_sequence_advance(
    uint16_t *sequence_stage, uint16_t value, int p03_enabled,
    uint16_t port4_latch)
{
    return ctsi_capture_p29_sequence_advance(sequence_stage, value,
                                             p03_enabled, port4_latch);
}

int mad2_dsp_c54x_test_measurement_p29_sweep_advance(
    uint16_t *sequence_state, uint16_t value, int p03_enabled,
    uint16_t port4_latch)
{
    return ctsi_measurement_p29_sweep_advance(sequence_state, value,
                                              p03_enabled, port4_latch);
}

int mad2_dsp_c54x_test_measurement_p29_sweep_complete(
    uint16_t sequence_state)
{
    return ctsi_measurement_p29_sweep_complete(sequence_state);
}

int mad2_dsp_c54x_test_measurement_p29_image_advance(
    uint16_t *sequence_state, uint16_t value, int p03_enabled,
    uint16_t port4_latch)
{
    return ctsi_measurement_p29_image_advance(sequence_state, value,
                                              p03_enabled, port4_latch);
}

int mad2_dsp_c54x_test_measurement_p29_image_complete(
    uint16_t sequence_state)
{
    return ctsi_measurement_p29_image_complete(sequence_state);
}

uint16_t mad2_dsp_c54x_test_p03_compare_completion(
    uint16_t port3_latch, uint16_t active_port0f_value,
    int rx_selected)
{
    return ctsi_p03_compare_completion(port3_latch, active_port0f_value,
                                       rx_selected);
}

#endif

/* Inspect the gate on both sides of the DSP slice. Advancing the
 * deadline first lets only one side consume an edge. A late grant
 * retains the original deadline and count through FIFO admission. */
uint64_t ctsi_rx_block_service(Dsp54MachineStamp now, struct CobbaRfState *rf,
                               Dsp54RfBlockService service)
{
    if (!g_rf_block_next || now.mono_cycles < g_rf_block_next)
        return 0u;
    const bool before_slice = service == DSP54_RF_BLOCK_SERVICE_ASYNC;
    Dsp54RfRxBlockGateVector gates = ctsi_rx_block_gate_vector(rf && rf->radio.on);
    Dsp54RfBlockAdvance advance;
    if (!gates.active ||
        !dsp54_bridge_rf_block_deadline_advance_due(
            g_bc, now.mono_cycles, service, &advance))
        return 0u;

    gates.due = 1u;
    const uint64_t deadline = advance.deadline;
    const uint64_t events = advance.events;
    ++g_rf_block_generation;
    dsp54_bridge_rf_schedule_edge(g_bc, advance.reason, advance.before, g_host_cycle,
        now.mono_cycles, now.dsp_steps, deadline, events, 1);

    if (before_slice && g_hot_env.ctsi_fcch_epoch_trace &&
        g_bc->fcch_epoch_stage == FCCH_EPOCH_COMMITTED &&
        deadline == g_frame_tick_next)
        fprintf(stderr,
                "[dsp54] CTSI-SCH-BLOCK edge=%llu now=%llu p03=%04x "
                "p04=%04x mode=%04x desc=%04x win=%04x events=%llu\n",
                (unsigned long long)deadline,
                (unsigned long long)now.mono_cycles,
                g_port3_latch, g_port4_latch,
                g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u,
                g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u,
                g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00AFu) : 0u,
                (unsigned long long)events);

#if C54X_DIAGNOSTIC_BUILD
    int refill_trace_admitted = before_slice && dsp54_rf_refill_trace_admit(now.dsp_steps);
    CobbaRfContractState refill_rf;
    uint32_t refill_fifo_generation;
    if (refill_trace_admitted) {
        refill_fifo_generation = rf->handset.fifo_block_generation;
        bridge_rf_contract_peek(rf, &refill_rf);
        dsp54_rf_refill_trace_begin(&refill_rf, refill_fifo_generation);
    }
#endif
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    Dsp54RfProducerOwnership ownership = dsp54_bridge_rf_produce_window_with_gates(
        &cobba_owner, cobba_rf_receiver_channel(&cobba_owner), advance.elapsed_qs,
        DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE, gates, now, &advance);
#if C54X_DIAGNOSTIC_BUILD
    if (refill_trace_admitted) {
        bridge_rf_contract_peek(rf, &refill_rf);
        dsp54_rf_refill_trace_finish(&refill_rf,
            rf->handset.fifo_block_generation, g_host_cycle,
            now.mono_cycles, now.dsp_steps, deadline, g_rf_block_next,
            events, g_rf_block_generation);
    }
#endif
    /* The diagnostic owner already signalled INT0. Its pre-slice
     * path owns the window accounting as well. */
    if (before_slice && ownership == DSP54_RF_PRODUCER_DIAGNOSTIC_CLAIM)
        return events;
    rf_window_note_block((unsigned)events);
    ctsi_rx_block_note_delivery(now.mono_cycles);
    if (ownership == DSP54_RF_PRODUCER_PHYSICAL && !g_bc->pa09_compare.live_edge_block_hidden)
        ctsi_int0_deliver(now, "rf-block", events);
    const char *where = before_slice ? "async-service" : "frame-executor";
    ctsi_rx_edge_ledger_block(now, rf, where, deadline, g_rf_block_next, events);
    p0000_window_block(now, rf, where, deadline, g_rf_block_next, events);
    return events;
}
