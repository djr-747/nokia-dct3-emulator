/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Post-grant CTSI frame clock. P0E programs the long reload. A shared
 * FIFO terminal or a separately armed P03 producer may own block-ready. */
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_frame_trace.h"
#include "dsp54_bridge_diag.h"
#include "dct3_dsp54.h"

enum { BLOCK_QS = 32u };

/* A long-to-long reload leaves the active deadline in place. Crossing
 * the FIFO boundary selects a different clock and requires a new arm. */
bool ctsi_frame_clock_domain_changed(uint32_t old_cycles, uint32_t new_cycles)
{
    const uint32_t block = BLOCK_QS * GSM_QS_PER_MCU_CYCLE;
    return old_cycles && new_cycles && (old_cycles <= block) != (new_cycles <= block);
}

/* The long compare keeps L1 time while RX is closed. The codec and
 * frame handlers share a filter, so defer this edge during a McBSP0
 * transfer. Short sample blocks always require an open receiver. */
bool ctsi_frame_terminal_deliverable(uint32_t period_qs, bool rx_open, bool serial_rx)
{
    return period_qs && (rx_open || (period_qs > BLOCK_QS && !serial_rx));
}

static void frame_reload(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                         uint32_t period_qs, uint32_t cycles, bool nominal_rx)
{
    const bool reselect = bridge->frame_tick_next && bridge->dsp &&
        ctsi_frame_clock_domain_changed(bridge->frame_period_cycles, cycles);
    if (reselect || !bridge->frame_tick_next) {
        bool resume = reselect ? bridge->rx_frame_next && period_qs > BLOCK_QS : nominal_rx;
        if (resume) {
            bridge->rx_frame_next = ctsi_frame_roll_strict(bridge->rx_frame_next,
                bridge->sem.host_cycle, GSM_MCU_CYCLES_PER_FRAME);
            ctsi_set_frame_deadline(now, bridge->rx_frame_next, "frame-restore");
        } else {
            ctsi_set_frame_deadline(now, bridge->sem.host_cycle + cycles,
                                    reselect ? "source-domain-commit" : "frame-arm");
        }
    }
    bridge->frame_period_cycles = cycles;
}

static bool frame_held(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint32_t period_qs)
{
    if (bridge->sem.rxstream_on)
        return false;
    const bool capture = bridge->rx.frame_hold;
    if (!capture && ctsi_frame_terminal_deliverable(period_qs, false,
            bridge->dsp && dsp54_serial_rx_enabled(bridge->dsp, 0u)))
        return false;

    /* P03 close can end the short transaction without discarding its
     * saved long compare. A masked capture stays on its existing grid. */
    if (!capture && bridge->rx_frame_next) {
        ctsi_set_frame_deadline(now, 0u, "freeframe-capture-stop");
    } else {
        const uint64_t next = ctsi_frame_roll_strict(bridge->frame_tick_next,
            bridge->sem.host_cycle, bridge->frame_period_cycles);
        ctsi_set_frame_deadline(now, next, capture ? "p03-capture-hold" : "frame-rx-gate-roll");
    }
    return true;
}

static void handoff_block_clock(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now)
{
    Dsp54RfScheduleSnapshot before = dsp54_bridge_rf_schedule_snapshot(bridge);
    dsp54_bridge_rf_block_deadline_set(bridge, bridge->frame_tick_next);
    dsp54_bridge_rf_schedule_edge(bridge, DSP54_RF_SCHEDULE_REASON_SHARED_FRAME_HANDOFF,
        before, bridge->sem.host_cycle, now.mono_cycles, now.dsp_steps, 0u, 0u, 0);
}

/* A frame compare cannot request a second drain for a block already
 * owned by PA09 or P03. Ownership of a finite capture survives P03 close.
 * The counter and request ports alone did not assert INT0 on the bench. */
static bool frame_owns_int0(const Dsp54BridgeCtx *bridge, bool radio_on,
                            bool shared_block, bool independent_block)
{
    if (!bridge->port3_latch && !bridge->port4_latch)
        return false;
    if (shared_block)
        return true;
    if (independent_block || dsp54_bridge_pa09_scheduler_owned(bridge))
        return false;
    return !(radio_on && !bridge->sem.rxstream_on && bridge->rf_block_irq_owner);
}

static void frame_expire(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                         CobbaRfOwner *rf, Dsp54RfRxBlockGateVector gates,
                         uint32_t period_qs, bool shared_block, bool nominal_rx,
                         bool legacy_rx)
{
    const uint64_t deadline = bridge->frame_tick_next;
    const uint64_t host = bridge->sem.host_cycle;
    const uint32_t cycles = bridge->frame_period_cycles;
    const uint64_t events = 1u + (host - deadline) / cycles;
    const uint64_t next = deadline + events * cycles;
    ctsi_set_frame_deadline(now, next, "frame-expiry");
    if (nominal_rx)
        bridge->rx_frame_next = next;
    if (shared_block)
        handoff_block_clock(bridge, now);

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    Dsp54FrameTrace trace;
    dsp54_frame_trace_begin(&trace, (Dsp54FrameEvent){
        .dsp = bridge->dsp, .now = now, .host = host,
        .deadline = deadline, .next = next, .events = events, .period_qs = period_qs,
    }, rf->radio->on);
#endif

    /* The optional stimulus must precede the actual FIFO edge. */
    if (dsp54_fcch_inject_due(&g_hot_env, now.dsp_steps)) {
        const uint32_t qs = g_hot_env.fcch_inject_qs ? g_hot_env.fcch_inject_qs : 1024u;
        cobba_rf_inject_fcch(rf, qs, g_hot_env.fcch_inject_structured);
        dsp54_fcch_inject_fired(&g_hot_env, now.dsp_steps);
    }
    bool claimed = false;
    if (legacy_rx && !gates.active) {
        const uint64_t elapsed_qs = events * period_qs;
        claimed = dsp54_bridge_rf_produce_window_with_gates(
            rf, cobba_rf_receiver_channel(rf), elapsed_qs, DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE,
            gates, now, NULL) == DSP54_RF_PRODUCER_DIAGNOSTIC_CLAIM;
        rf_window_note_block((unsigned)events);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
        dsp54_frame_trace_block(&trace, elapsed_qs);
#endif
    }

    /* The request is level-latched. Finish the FIFO update first, then
     * assert once even if the previous INT0 handler is still running. */
    if (!claimed && frame_owns_int0(bridge, rf->radio->on, shared_block, gates.active)) {
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
        dsp54_frame_trace_before_int0(&trace);
#endif
        ctsi_int0_deliver(now, shared_block ? "rf-block" : "ctsi-frame", events);
    } else if (g_hot_env.ctsi_int0_source_trace && bridge->dsp) {
        dsp54_frame_trace_suppressed(host, now, events);
    }
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    dsp54_frame_trace_end(&trace, bridge->sem.rf_sync_generation, bridge->sem.ctsi_port0f_generation);
#endif
}

void dsp54_bridge_frame_service(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                                CobbaRfOwner *rf, bool timed_output)
{
    /* A separate sample clock owns both production and its interrupt.
     * PLUSSA has a P09 receiver without the late transmit interface. */
    const bool legacy_rx = !timed_output && bridge->sem.rxstream_on &&
        rf->radio->on && !dsp54_bridge_pa09_scheduler_owned(bridge);
    Dsp54RfRxBlockGateVector gates = {0};
    if (legacy_rx)
        gates = ctsi_rx_block_gate_vector(true);
    const bool shared = legacy_rx && !gates.active &&
        (ctsi_rx_immediate_block_profile_active() || ctsi_rx_sch_terminal_profile_active());
    const uint32_t period_qs = shared ? BLOCK_QS :
        dsp54_bridge_frame_period_qs(&bridge->rf_frame_counter);
    const uint32_t cycles = period_qs * GSM_QS_PER_MCU_CYCLE;
    const bool nominal_rx = bridge->rx_frame_next && cycles == GSM_MCU_CYCLES_PER_FRAME;

    if (!bridge->frame_tick_next || cycles != bridge->frame_period_cycles)
        frame_reload(bridge, now, period_qs, cycles, nominal_rx);

    /* An independent P03 edge may coincide with the frame or may have
     * already run before the grant. Its absolute deadline decides. */
    if (gates.active && now.mono_cycles >= bridge->rf_block_next)
        (void)ctsi_rx_block_service(now, rf, DSP54_RF_BLOCK_SERVICE_TICK);
    if (bridge->sem.host_cycle < bridge->frame_tick_next || frame_held(bridge, now, period_qs))
        return;
    frame_expire(bridge, now, rf, gates, period_qs, shared, nominal_rx, legacy_rx);
}
