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

void ctsi_set_frame_deadline(Dsp54MachineStamp now, uint64_t deadline,
                             const char *event)
{
    const uint64_t previous = g_frame_tick_next;
    g_frame_tick_next = deadline;
    ctsi_frame_ledger(event, now, previous, deadline);
}

void ctsi_epoch_reset(void)
{
    g_bc->rx.capture_selected = 0;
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
        g_port4_latch, g_bc->rx.acquisition_step != 0u);
}

int ctsi_rx_deferred_block_profile_active(void)
{
    return ctsi_rx_deferred_block_profile(
        g_port4_latch, g_bc->rf_frame_counter.compare,
        g_bc->rx.compare_selected != 0u,
        g_bc->rx.acquisition_step != 0u);
}

int ctsi_rx_immediate_block_profile_active(void)
{
    /* The 0299 gain updates consume samples before the final P29
     * write. Waiting for that write would stall the gain loop. */
    if (g_bc->rx.acquisition_step && g_port4_latch == 0x0299u)
        return (g_port3_latch & 1u) && g_bc->rx.epoch == FCCH_EPOCH_READY;
    return ctsi_rx_immediate_block_profile(
        g_port4_latch, g_bc->rx.acquisition_step != 0u,
        g_bc->rf_frame_counter.compare,
        g_bc->rx.compare_selected != 0u);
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
        g_port4_latch, g_bc->rx.acquisition_step != 0u,
        g_bc->rf_frame_counter.compare,
        g_bc->rx.compare_selected != 0u);
}

/* With P03 closed, ROM4 can repeat the 0299 setup over several frame
 * ticks. P04 restarts the finite image, but the first closed P29 still
 * belongs to the acquired FCCH epoch. Recognise that wait only in the
 * diagnostic. The sample clock must stay off until P03 opens. */
static int ctsi_rx_closed_acquisition_setup(void)
{
    return g_bc->tick_svc.radio.dsp_image_protocol == DSP54_RF_PROTOCOL_ROM4 &&
           g_port4_latch == 0x0299u && !(g_port3_latch & 1u) &&
           g_bc->rx.epoch == FCCH_EPOCH_READY &&
           g_bc->rx.acquisition_step == 1u && g_bc->rx.origin_qs &&
           g_frame_tick_next > g_host_cycle && g_bc->rx.capture_step <= 1u &&
           !g_bc->rx.compare_selected && !g_bc->rx.capture_selected &&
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
            (unsigned)g_bc->rx.compare_selected,
            (unsigned)g_bc->rx.capture_selected,
            g_bc->rx.sweep,
            g_bc->rx.image,
            g_bc->rx.capture_step,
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

int ctsi_fcch_epoch_commit(Dsp54MachineStamp now, uint64_t origin_qs)
{
    uint64_t scale, now_qs, remaining_qs, predicted_qs, target_qs, delta_qs;

    if (!origin_qs || !g_frame_tick_next)
        return 0;
    scale = GSM_QS_PER_MCU_CYCLE;
    const DspRadioPort *radio = &g_bc->tick_svc.radio;
    now_qs = now.mono_cycles / scale;
    DspRadioReceiver rx = {0};
    (void)dsp_radio_read_receiver(radio, &rx);
    const bool streaming = g_rxstream_on && rx.on;
    const bool pa09 = dsp54_bridge_pa09_scheduler_owned(g_bc);
    /* P09 clocks gain samples until the switch to the SCH bank.
     * Once the prefix has passed, wait for the next complete burst. */
    const uint64_t deadline = ctsi_fcch_sch_deadline(
        now.mono_cycles, streaming && !pa09 ? g_rf_block_next : 0u,
        (Dsp54RfProtocol)radio->dsp_image_protocol, g_port4_latch,
        (Dsp54RfTopology)radio->rf_topology, &g_bc->rx.origin_qs);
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
    if (streaming && pa09) {
        if (g_bc->pa09_compare.pending)
            g_bc->pa09_compare.deadline_rtc_mono = deadline;
    } else if (streaming && g_rf_block_next != deadline) {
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
        const unsigned lead = rx.legacy_rf_rx_window ? 56u : 0u;
        const uint64_t period = frame->counter.top + 1u;
        uint16_t phase = (uint16_t)((now_qs - origin_qs + period -
                                     lead % period) % period);
        /* An in-flight TS0 stream keeps its current compare phase. */
        bool future = streaming && g_bc->rx.origin_qs > now_qs &&
                      radio->dsp_image_protocol == DSP54_RF_PROTOCOL_ROM4;
        ctsi_counter_acquire(g_bc, now, phase, future ? deadline : 0u);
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

int ctsi_sch_epoch_commit(Dsp54MachineStamp now, CobbaRfOwner *rf,
                          uint64_t origin_qs)
{
    uint64_t scale, now_qs, remaining_qs, predicted_qs, target_qs, delta_qs;

    if (!rf || !rf->handset || !origin_qs || !g_frame_tick_next)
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
    cobba_rf_align_sch(rf);
    /* Fresh SCH-handoff lock (if acquired): surface the tuned carrier. */
    cobba_meas_join_update(g_bc, rf->handset->synth_arfcn);
    cobba_rf_ctsi_sync_consume(rf);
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
    int p29_pending = g_bc->rx.acquisition_step != 0u;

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
        g_bc->rx.epoch == FCCH_EPOCH_REFINEMENT ||
        g_bc->rx.epoch == FCCH_EPOCH_READY;
    gates.deadline_armed = g_rf_block_next != 0u ? 1u : 0u;
    gates.active = dsp54_rf_rx_block_active(&gates);
    return gates;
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

#endif

/* Inspect the gate on both sides of the DSP slice. Advancing the
 * deadline first lets only one side consume an edge. A late grant
 * retains the original deadline and count through FIFO admission. */
uint64_t ctsi_rx_block_service(Dsp54MachineStamp now, CobbaRfOwner *rf,
                               Dsp54RfBlockService service)
{
    if (!g_rf_block_next || now.mono_cycles < g_rf_block_next || !rf || !rf->radio)
        return 0u;
    const bool before_slice = service == DSP54_RF_BLOCK_SERVICE_ASYNC;
    Dsp54RfRxBlockGateVector gates = ctsi_rx_block_gate_vector(rf->radio->on);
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
        g_bc->rx.epoch == FCCH_EPOCH_COMMITTED &&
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
        refill_fifo_generation = rf->handset->fifo_block_generation;
        bridge_rf_contract_peek(rf, &refill_rf);
        dsp54_rf_refill_trace_begin(&refill_rf, refill_fifo_generation);
    }
#endif
    /* A block may select a sample tap for this transfer only. */
    CobbaRfSampleObserverContext *saved = rf->producer_observer;
    Dsp54RfProducerOwnership ownership = dsp54_bridge_rf_produce_window_with_gates(
        rf, cobba_rf_receiver_channel(rf), advance.elapsed_qs,
        DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE, gates, now, &advance);
    rf->producer_observer = saved;
#if C54X_DIAGNOSTIC_BUILD
    if (refill_trace_admitted) {
        bridge_rf_contract_peek(rf, &refill_rf);
        dsp54_rf_refill_trace_finish(&refill_rf,
            rf->handset->fifo_block_generation, g_host_cycle,
            now.mono_cycles, now.dsp_steps, deadline, g_rf_block_next,
            events, g_rf_block_generation);
    }
#endif
    /* The diagnostic owner already signalled INT0. Its pre-slice
     * path owns the window accounting as well. */
    if (before_slice && ownership == DSP54_RF_PRODUCER_DIAGNOSTIC_CLAIM)
        return events;
    rf_window_note_block((unsigned)events);
    if (ownership == DSP54_RF_PRODUCER_PHYSICAL && !g_bc->pa09_compare.live_edge_block_hidden)
        ctsi_int0_deliver(now, "rf-block", events);
    return events;
}
