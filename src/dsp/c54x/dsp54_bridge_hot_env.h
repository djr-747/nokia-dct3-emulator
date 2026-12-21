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
    int ctsi_port10_trace;
    /* Read-only ledger for the p13/p14/p15 capture trio used by the p0E
     * adjustment vector.  These ports must be accounted for before p0E is
     * promoted as a timer formula. */
    int ctsi_port1315_trace;
    int ctsi_port0d_trace;
    int ctsi_port0e_trace;
    int ctsi_fcch_epoch_trace;
    int ctsi_p03_close_trace;
    int ctsi_p03_completion_trace;
    int ctsi_p29_sweep_trace;
    int ctsi_p03_capture_hold_trace;
    int rx_admission_trace;
    int rach_tx_timing_trace;
    uint64_t ctsi_p03_close_trace_after;
    unsigned ctsi_p03_close_trace_max;
    int ctsi_port0f_trace;
    int ctsi_58e0_trace;
    int collect_grant_stats;
    uint32_t ctsi_58e0_frame_lo, ctsi_58e0_frame_hi;
    /* Read-only ledger for the DSP port-0x12 phase/target writes.  The ROM
     * writes this surface in the same timer helpers that sample port 0x10 and
     * arm port 0x0F; keep it observational until its producer/consumer
     * relationship is joined against the immutable BTS boundary. */
    int ctsi_port12_trace;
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
