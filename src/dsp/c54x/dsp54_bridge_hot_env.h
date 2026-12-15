#ifndef DSP54_BRIDGE_HOT_ENV_H
#define DSP54_BRIDGE_HOT_ENV_H

#include <stdint.h>

/* Shared immutable env config (parsed once per process; never serialized).
 * Definition lives in the bridge body; CTSI TU reads it read-only. */
typedef struct Dsp54HotEnv {
    int init;
    int hiwin;
    int xcchcap;
    int schtask2;
    int rf_reset_bcchphase;
    int eqclear1984;
    int ctsi_ledger;
    int ctsi_ledger_legacy;
    int ctsi_ledger_eventonly;
    /* Independent bounded p0F/INT2 lifecycle ledger.  This is deliberately
     * separate from CTSILEDGER's historical global quota: the window filter
     * is keyed to the immutable BTS frame so a long boot prefix cannot hide
     * the assignment/return interval under audit. */
    int ctsi_int2_window_on;
    uint32_t ctsi_int2_window_lo;
    uint32_t ctsi_int2_window_hi;
    int ctsi_slottrace_on;
    uint32_t ctsi_slottrace_lo, ctsi_slottrace_hi;
    int ctsi_rearm_writebase;
    /* A/B only: keep the mode-4 15000-qs terminal on one true three-frame
     * cadence.  The expiry path clears the active deadline before the ROM's
     * zero/one-tick edge, so carrying old_deadline across that pair is not
     * possible; retain the cadence target explicitly instead. */
    int ctsi_mode4_terminal_anchor;
    /* Diagnostic only: preserve the core's normal IMR/IFR ownership after a
     * port-0x0F expiry.  The historical bridge force-unmasks INT2 below; this
     * opt-in lets a native replay prove whether that policy is causal without
     * changing the expiry latch, deadline, or RF schedule. */
    int ctsi_expiry_no_unmask;
    /* Opt-in ordering A/B: service an already-due P0F compare before DSP
     * instruction stepping in the host tick.  Unset/0 preserves the historic
     * post-slice-only ordering. */
    int ctsi_pre_dsp_expiry;
    int ctsi_port10_trace;
    int ctsi_port10_model;
    /* ROM6 defaults to its bench-verified programming latch; legacy profiles
     * retain zero readback. Explicit diagnostic modes can select a latch or
     * countdown independently of those defaults. */
    int ctsi_port0e_model; /* 0=ROM6 latch/legacy zero, 1=latch, 2=countdown */
    /* Read-only ledger for the p13/p14/p15 capture trio used by the p0E
     * adjustment vector.  These ports must be accounted for before p0E is
     * promoted as a timer formula. */
    int ctsi_port1315_trace;
    int ctsi_port0d_trace;
    int ctsi_port0e_trace;
    /* Diagnostic only: keep the active reload through the pending edge and
     * one complete old-period cycle, then commit the p0E shadow at the next
     * rollover. */
    int ctsi_port0e_shadow_reload;
    int ctsi_counter_block;
    int ctsi_epoch_trace;
    int ctsi_fcch_epoch_trace;
    unsigned ctsi_epoch_trace_max;
    /* Diagnostic only: when the counter block accepts the transient 0x134F
     * reload, move the live frame compare to the next terminal-count edge.
     * The default bridge deliberately preserves the existing deadline until
     * a bounded replay establishes whether p0E owns that edge. */
    int ctsi_counter_immediate_reload;
    int ctsi_counter_shadow_reload;
    unsigned ctsi_counter_shadow_edges;
    unsigned ctsi_counter_249e_shadow_edges;
    int ctsi_counter_log_all;
    int ctsi_p03_close_trace;
    int ctsi_p03_completion_trace;
    int ctsi_p29_sweep_trace;
    int ctsi_p03_capture_hold_trace;
    int rx_admission_trace;
    int rach_tx_timing_trace;
    uint64_t ctsi_p03_close_trace_after;
    unsigned ctsi_p03_close_trace_max;
    int ctsi_counter_p0f_snapshot;
    int ctsi_port0f_trace;
    int ctsi_58e0_trace;
    int collect_grant_stats;
    uint32_t ctsi_58e0_frame_lo, ctsi_58e0_frame_hi;
    /* Read-only ledger for the DSP port-0x12 phase/target writes.  The ROM
     * writes this surface in the same timer helpers that sample port 0x10 and
     * arm port 0x0F; keep it observational until its producer/consumer
     * relationship is joined against the immutable BTS boundary. */
    int ctsi_port12_trace;
    int ctsi_port0f_phased;
    int ctsi_port0f_phased_postsch;
    int ctsi_port0f_absolute;
    /* Diagnostic only: after SCH, interpret port 0x0F against the
     * SCH-rebased handset-local quarter-symbol epoch.  This is deliberately
     * separate from the rejected raw-RTC absolute model: acquisition keeps
     * the historical one-shot, while the compare target and pending compare
     * share the epoch bias established at SCH. */
    int ctsi_port0f_epoch_absolute;
    int ctsi_port0f_frameabs;
    /* Diagnostic only: use the SCH-rebased handset epoch when interpreting
     * sub-frame port-0F values as phase targets.  Unlike FRAMEABS, which
     * uses the host RTC phase, this candidate shares the private epoch
     * rebase with port-0E/port-0F ownership.  Values outside one programmed
     * frame (15000 and adjacent-table words) retain the historical one-shot
     * semantics so this A/B does not guess terminal handling. */
    int ctsi_epoch_compare;
    /* Diagnostic only: after the serving BCCH descriptor is installed, treat
     * the ROM's monotone 0x0F event words as positions in one event script.
     * Reset/FCCH remains the historical relative one-shot; this isolates the
     * mode-scoped compare-position hypothesis without changing acquisition. */
    int ctsi_port0f_script;
    /* Narrow event-script lifecycle discriminator: in the serving BCCH
     * script, 0x3A98 follows the handler that clears [0x195B].bit9.  Treat it
     * as a terminal/disabled compare instead of another relative 15000-qs
     * delay.  It is opt-in and post-SCH only. */
    int ctsi_port0f_script_terminal;
    /* Diagnostic only: interpret the seven active event words (4210 through
     * 3800) as forward targets in the 5000-qs handset epoch.  The 15000
     * terminal/idle write stays on the historical one-shot path. */
    int ctsi_port0f_phasebank;
    /* Diagnostic A/B only: retain the installed fixed-5000 bank state but
     * source P0F compare phase from the visible P10 counter, matching the
     * pre-v19 comparator path.  This isolates phase ownership without
     * disabling the production compare model or install one-shot. */
    int ctsi_p0f_retained_bank_disable;
    /* Narrow ownership discriminator: the 0x994F frame-wait helper selects
     * 0x01F4/0x1072 from p0D, while the 0x25F7 event walker emits the cyclic
     * 4210/500/... script.  Keep those producer families distinct. */
    int ctsi_port0f_phasebank_eventonly;
    /* Diagnostic only: the frame-wait helper at 0x4088 can program a wrapped
     * 16-bit value (for example 0xF2A8, produced by signed ROM arithmetic as
     * -3416).  Test expiry at the 16-bit wrap after 3416 ticks rather than as
     * an unsigned 62120-tick elapsed duration. */
    int ctsi_port0f_negative_preload;
    /* Diagnostic only: extend the phase-bank interpretation to the complete
     * post-SCH port-0F stream, reducing terminal/adjacent-table words modulo
     * the programmed frame period.  This is a timing candidate, not an event
     * index or ROM/RAM repair. */
    int ctsi_port0f_phasebank_full;
    /* Diagnostic only: after SCH, treat sub-frame port-0F words as positions
     * in one persistent local event timeline.  The inherited pre-SCH compare
     * moves with the rebase; 15000 and out-of-period words remain on the
     * historical one-shot path.  This is deliberately opt-in and does not
     * touch the BTS cursor or ROM/RAM state. */
    int ctsi_port0f_persistent;
    /* Diagnostic only: use the SCH-local persistent event target for the
     * complete post-SCH CTSI script, including the terminal 0x3A98 write.
     * Unlike the older descriptor-scoped probes this follows the ROM event
     * lifecycle after it clears descriptor 0x0050, while remaining gated by
     * the real SCH epoch and immutable BTS lock. */
    int ctsi_shared_phase;
    /* Observation-only schedule scaffold.  This must never select a port-0F
     * interpretation or alter the legacy frame/one-shot executors. */
    int ctsi_candidate;
    /* A/B only: make the handset-local frame compare and the post-SCH
     * port-0F event script consume one persistent CTSI epoch.  This is a
     * deliberately opt-in discriminator; the historical relative one-shot
     * and host-anchored frame executor remain the default. */
    int ctsi_unified;
    /* A/B only: keep the unified local frame epoch, but leave non-phase
     * event-script words (the terminal 15000 and adjacent DROM reads) on the
     * ordinary compare path.  This is deliberately separate from the older
     * unified probe, whose stale-word suppression is a diagnostic rejection;
     * no ROM cursor or DROM value is changed by this candidate. */
    int ctsi_unified_raw_events;
    /* A/B only: keep the ROM's 0x994F compare in a shadow bank until the
     * next handset-local frame boundary, then activate it as one complete
     * compare transaction.  This is deliberately off by default and does
     * not edit ROM/RAM state or the BTS clock. */
    int ctsi_shadow_commit;
    /* A/B only: let the physical RF-block producer follow the COBBA RX
     * stream gate (port 0x03), rather than selecting 32-qs cadence from the
     * current DSP software mode.  The long CTSI frame compare remains on its
     * own 5000-qs deadline. */
    int ctsi_rx_block_clock;
    /* Diagnostic only: arm the 32-qs producer on the next absolute
     * handset-local block boundary instead of restarting it at p03+32 qs.
     * This tests whether the COBBA block interrupt is a compare channel on
     * the CTSI epoch rather than a relative timer owned by the RX write. */
    int ctsi_rx_block_align32;
    int ctsi_rx_block_counter_align32;
    int ctsi_rx_block_retain_phase;
    /* Follow-up only: extend the descriptor-0x0050 clock ownership probe to
     * the ROM's post-selector 0x0060 fallback.  This remains separate from
     * acquisition descriptors and is off unless explicitly requested. */
    /* Diagnostic only: extend the p03-owned 32-qs producer and independent
     * 5000-qs frame deadline to acquisition descriptor 0x0040.  The default
     * keeps the historical acquisition cadence; this knob exists to test
     * whether the shared 32-qs executor is advancing the local tuple before
     * SCH/serving installation. */
    int ctsi_rx_block_acq;
    /* Diagnostic only: service the p03-owned 32-qs producer from the host
     * cadence independently of the long CTSI frame-tick branch.  The normal
     * bridge historically checks both deadlines only when ft_next expires,
     * which can turn a nominally independent block clock into frame-spaced
     * source generation during mode-10 setup.  This switch is deliberately
     * opt-in; it does not change the default producer or frame executor. */
    int ctsi_rx_block_async;
    /* Diagnostic only: mode 0x0C's native measurement path uses descriptor
     * 0x0000, so it cannot be admitted by the serving-descriptor predicate.
     * This opt-in gives that mode the same p03-owned 32-qs producer while
     * retaining the independent 5000-qs CTSI frame deadline. */
    int ctsi_rx_block_measure;
    /* Native assigned-channel capture consumes one peripheral-owned 32-word
     * setup block before its 19-block decoder window.  Under COSIM this is
     * faithful behavior by default; DSP54_RF_CAPTURE_SETUP32=0 is an explicit
     * A/B opt-out.  The descriptor/generation admission remains below the
     * bridge, so the acquisition/BCCH/CCCH paths retain offset-32 readout. */
    int rf_capture_setup32;
    /* Observation only: setup behavior must remain quiet unless this separate
     * trace switch is requested. */
    int rf_capture_setup32_trace;
    /* Bounded, read-only setup ledger window.  P04/P29/P27 rows are emitted
     * only after this DSP-step lower bound and are capped independently from
     * the legacy setup trace. */
    uint64_t rf_capture_setup32_trace_after;
    unsigned rf_capture_setup32_trace_max;
    unsigned rf_capture_setup32_trace_n;
    /* Investigation only: on an assigned channel, permit the external P03
     * rising edge to hand the latest valid P04 image to the existing COBBA
     * setup predicate when no P29 terminal was observed.  This never changes
     * the default P29 path and remains off unless explicitly requested. */
    int rf_capture_p03_assigned_handoff;
    /* Investigation only: retain a two-deep P04 image history and hand the
     * immediately preceding image to P27 at P03 through the same guards. */
    int rf_capture_p03_pipeline;
    /* Investigation only: let an unassigned P04=0834 image provide the two
     * pre-terminal P27 setup blocks from offset zero. */
    int rf_capture_p03_setup_image;
    /* Bounded source/ownership ledger for the two producers sharing INT0. */
    int ctsi_int0_source_trace;
    uint64_t ctsi_int0_source_trace_after;
    /* Diagnostic only: when the p03-owned 32-qs producer is active, suppress
     * the separate long-frame edge from the shared vec16 sample ISR.  The
     * frame compare still advances; this tests whether real hardware gates or
     * routes that edge separately instead of making the DSP consume an empty
     * FIFO block. */
    int ctsi_rx_block_suppress_frame_int0;
    /* A/B only: after a real SCH-derived frame rephase, retain the existing
     * absolute frame deadline through a closed mode-2 RX window.  This is a
     * narrow phase-lifecycle discriminator; it does not select port-0F
     * semantics or change the default executor. */
    int ctsi_persist_frame;
    /* A/B only: retain a SCH-rebased free-running local frame compare while
     * using a separate short-lived deadline for 32-qs RX blocks.  The
     * historical bridge re-anchors its single deadline from host ``now`` on
     * mode changes; this probe keeps that phase separate without touching the
     * BTS timeline or the default executor. */
    int ctsi_freeframe;
    /* A/B only: how an already-pending bridge compare relates to the one
     * handset-local CTSI epoch corrected at FCCH/SCH acquisition.  Zero is
     * deliberately the only default/invalid value. */
    int ctsi_epoch_policy; /* 0=off, 1=move, 2=cancel, 3=separate */
    /* LB5: cached OR of the nine epoch-candidate knobs, computed once
     * at the end of hot_env_lazy (their only mutation point). */
    int ctsi_epoch_any;
    /* Diagnostic only: align the post-SCH local frame deadline to the
     * quarter-symbol boundary represented by the immutable RF mapping.  The
     * historical rephase preserves the pre-sync host-cycle remainder; this
     * candidate tests whether that lost sub-quarter phase explains the
     * phase-dependent SCH result.  It is deliberately opt-in because the
     * BTS phase is simulator knowledge until a real CTSI phase-load contract
     * is recovered. */
    int ctsi_align_air_phase;
    /* Diagnostic only: remove the pre-sync host-cycle remainder after the
     * local SCH rephase, without consulting BTS phase/FN.  This isolates
     * deadline quantization from the stronger air-phase oracle candidate. */
    int ctsi_quantize_phase;
    /* Diagnostic only: perform the FCCH/SCH rebase in the integer local
     * quarter-symbol domain.  The historical executor adds delta*scale to a
     * host-cycle deadline and thereby carries its old sub-tick remainder;
     * this candidate drops that remainder while retaining the FCCH-relative
     * delta and never reads the BTS phase. */
    /* Diagnostic only: map the FCCH-relative SCH interval from the observed
     * detector air/local timestamp pair.  Unlike the air-phase oracle this
     * does not read BTS phase or an absolute FN; it tests whether the local
     * SCH deadline must be reconstructed from the FCCH observation itself. */
    int ctsi_fcch_local_map;
    /* A/B only: one explicit local CTSI counter mapped to the RF epoch at
     * the confirmed SCH edge.  This candidate is intentionally separate from
     * the older phase-bank probes: it gives the frame compare and the active
     * p0F event positions the same local->air mapping, cancels the inherited
     * pre-SCH compare at install, and leaves terminal/adjacent ROM values
     * observable.  Default remains the historical bridge executor. */
    int ctsi_shared_counter;
    /* A/B only: keep the ROM's 0x3A98 write as the explicit CTSI idle/park
     * edge rather than a three-frame relative delay.  This is narrower than
     * the shared-counter candidate and does not suppress the ROM event walk;
     * it only changes when the idle compare can request INT2. */
    int ctsi_shared_counter_terminal;
    int ctsi_eventbank_reset;
    int ctsi_eventbank_boundary_reset;
    /* Diagnostic ownership probe only: queue the inherited port-0F compare
     * across the first post-SCH descriptor-0040 frame edge.  This does not
     * alter the compare value, ROM cursor, BTS clock, or default executor. */
    int ctsi_hold_presch_compare;
    /* Diagnostic discriminator only: when the serving-BCCH event script
     * reaches its 15000-qs terminal compare, reset the ROM cursor before the
     * expiry is dispatched.  This tests whether terminal compare handling
     * commits a fresh event bank; it is deliberately narrower than the
     * generic event-bank reset and remains opt-in. */
    int ctsi_eventbank_terminal_reset;
    /* Diagnostic ownership discriminator: park only the event-table 15000
     * write made from the serving callback until ROM programs a replacement.
     * This is not a mode-10 pause or a ROM/RAM repair; it tests whether the
     * terminal value belongs to a shadow/parked compare bank. */
    int ctsi_terminal_defer;
    /* Diagnostic ownership discriminator: preserve the first serving 3800
     * comparator match and its port-1 request latch, but defer only the
     * aggregate INT2/vector edge until the synchronous receive callback has
     * returned through 0x9D37.  This separates match/wake from ROM event
     * service; it is never enabled by the default model. */
    int ctsi_hold_serving3800;
    /* Diagnostic ownership discriminator: preserve the serving event-table
     * 15000 comparator match/wake, but defer only its ROM event-walker service
     * until the callback restores [0x19FF]=7.  This is deliberately separate
     * from terminal-defer (which parks the compare at programming time) and
     * from the 3800 probe; it tests the next terminal generation without
     * editing the ROM cursor or suppressing the raw DROM write. */
    int ctsi_hold_terminal_service;
    /* Diagnostic stop for the static×runtime port audit.  It has no peripheral
     * semantics: after the first immutable-air xCCH arm whose local frame does
     * not equal the observed air T3, stop cleanly so PMAP's atexit report
     * contains exactly the accesses before the known-bad cadence boundary. */
    int port_audit_stop_bad_xcch;
    /* Read-only, bounded ledger for the recurrent 0x44EE radio-control setup
     * script.  It is deliberately PC-gated so enabling it does not add work
     * to the high-rate codec/RF port paths. */
    int port040b_trace;
    int port040b_trace_post0050;
    /* Read-only bounded scheduler trace for the p03/RF lifecycle. */
    int p03schedtrace_on;
    uint32_t p03schedtrace_lo;
    uint32_t p03schedtrace_hi;
    unsigned p03schedtrace_left;
    unsigned rssi_sweep_trace_limit;
    /* Parsed independently so PORTLEDGER can observe the first port event. */
    int portledger_config_init;
    int portledger_on;
    uint64_t portledger_lo, portledger_hi;
    unsigned portledger_left;
    /* Read-only P39/P3C transaction observer.  The immutable local tuple
     * frame (DARAM 0x0913) is the filter domain; host/BTS RF observation is
     * intentionally kept behind its separate private-observation gate. */
    int p39trace_on;
    uint32_t p39trace_lo, p39trace_hi;
    int p39trace_host_on;
    uint64_t p39trace_host_lo, p39trace_host_hi;
    unsigned p39trace_left;
    uint64_t bts_xcch_delay_qs;
    const char *eqclear_n;
    const char *eqset1987;
    /* FCCH test-stimulus (GSM-tester behavior): at dsp_steps >=
     * fcch_inject_at, arm forced_fcch for fcch_inject_qs reads so the DSP
     * observes a real FCCH tone burst where it is listening.  Zero = off.
     * fcch_inject_every re-arms every N dsp_steps (sustained search
     * coverage); zero = one-shot.  fcch_inject_structured starts the
     * faithful GSM 51-multiframe TS0 schedule (genuine live-cell codewords)
     * after that many held tone reads; zero = pure tone. */
    uint64_t fcch_inject_at;
    uint32_t fcch_inject_qs;
    uint64_t fcch_inject_every;
    uint64_t fcch_inject_next;
    uint32_t fcch_inject_structured;
} Dsp54HotEnv;

extern Dsp54HotEnv g_hot_env;


#endif
