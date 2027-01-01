/* Native incoming and outgoing voice calls. Shared by the DSP tick
 * owner and the main-thread control path. */
#include "boot_trace_calls.h"
#include "boot_trace_pcm.h"
#include "gsm/radio/radio_ports.h"
#include "boot_trace_run.h"
#include "harness/p1_stream.h"
#include "machine/dsp_domain.h"
#include "gui.h"

#include <string.h>

void boot_trace_p1_native(BootTraceRun *run,
                          const NativeD2mReport *native_report)
{
    int native_accepted = gsm_call_p1_service_native(
        &run->gsm_p1, native_report);
    if (native_accepted > 0) {
        provenance_out("[gsm-call] native_d2m seq=%llu op=%02X len=%u "
               "head=%04X->%04X fn=%u accepted=%d stage=%s\n",
               (unsigned long long)native_report->sequence,
               native_report->op, native_report->len,
               native_report->head_before,
               native_report->head_after,
               native_report->fn, native_accepted,
               gsm_call_stage_name(run->gsm_p1.call.stage));
    }
}

void boot_trace_p1_provision(BootTraceRun *run,
                             const BootTraceArmRequest *request)
{
    const GsmMixedLeg gsm_mixed_active_leg =
        gsm_mixed_chain_leg(&run->gsm_mixed_chain);
    if (!run->mt_call.provisioned) {
        const uint64_t completed_step = (uint64_t)run->steps + 1u;
        const uint8_t serving = boot_registration_serving(run->c);
        const SubscriberRegistration cs = boot_registration_subscriber(&run->h.mach.cobba_rf);
        const int wait_mask = cs.wait_mask;
        const int rearm_dwell = run->mt_call.rearm_dwell_pending &&
            completed_step < run->mt_call.rearm_due_step;
        /* The lower-bound gate is sampled once per completed ARM step,
         * but only state/value transitions are logged.  This keeps a
         * long registration wait readable without a per-tick storm. */
        if (wait_mask != 0 &&
            (wait_mask != run->mt_call.last_wait_mask ||
             serving != run->mt_call.last_serving)) {
            provenance_out("[gsm-call] wait after-lower-bound=%llu step=%llu "
                   "timeline=%u locked=%u frozen=%u serving=%02X "
                   "missing=%s%s%s%s\n",
                   (unsigned long long)run->gsm_p1_after,
                   (unsigned long long)request->step,
                   cs.bts_timeline, cs.bts_locked, cs.bts_cfg_frozen,
                   serving,
                   !cs.bts_timeline ? "timeline " : "",
                   !cs.bts_locked ? "locked " : "",
                   !cs.bts_cfg_frozen ? "frozen " : "",
                   (wait_mask & 8) ? "serving" : "");
        }
        run->mt_call.last_wait_mask = wait_mask;
        run->mt_call.last_serving = serving;
        if (!rearm_dwell && wait_mask == 0) {
            if (gsm_call_p1_provision(&run->gsm_p1, run->gsm_p1_imsi)) {
                run->mt_call.provisioned = 1;
                if (run->gsm_mixed_chain_enabled &&
                    gsm_mixed_leg_is_mt_call(gsm_mixed_active_leg) &&
                    !gsm_mixed_arm_after_adapter(&run->gsm_mixed_chain)) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MIXED_MT_CALL_ARM_OWNER_REJECTED,
                        .enabled = &run->gsm_p1_enabled });
                    gsm_mixed_chain_fail(&run->gsm_mixed_chain,
                                         GSM_MIXED_REASON_LEG_ORDER);
                }
                run->mt_call.rearm_dwell_pending = 0;
                run->mt_call.rearm_due_step = 0;
                if (!run->mt_call.cycle) run->mt_call.cycle = 1u;
                provenance_out("[gsm-call] provisioned cycle=%u stage=%s step=%llu timeline=%u locked=%u frozen=%u "
                       "serving=%02X seq=%llu\n",
                       run->mt_call.cycle,
                       gsm_call_stage_name(run->gsm_p1.call.stage),
                       (unsigned long long)request->step, cs.bts_timeline,
                       cs.bts_locked,
                       cs.bts_cfg_frozen, serving,
                       (unsigned long long)cs.master_cycle);
                run->mt_call.last_stage = run->gsm_p1.call.stage;
                run->mt_call.last_reason = run->gsm_p1.call.reason;
            } else {
                provenance_out("[gsm-call] provision rejected imsi=%s timeline=%u locked=%u frozen=%u\n",
                       run->gsm_p1_imsi, cs.bts_timeline, cs.bts_locked, cs.bts_cfg_frozen);
                run->gsm_p1_enabled = 0;
            }
        }
    }
}

void boot_trace_p1_events(BootTraceRun *run)
{
    if (run->mt_call.provisioned) {
        int accepted = gsm_call_p1_service_from_cobba(&run->gsm_p1, 16);
        if (accepted < 0 && !run->mt_call.service_unavailable) {
            provenance_out("[gsm-call] service transition=unavailable (COBBA ledger)\n");
            run->mt_call.service_unavailable = 1;
        } else if (accepted >= 0 && run->mt_call.service_unavailable) {
            provenance_out("[gsm-call] service transition=available (COBBA ledger)\n");
            run->mt_call.service_unavailable = 0;
        }
        if (run->gsm_p1.call.stage != run->mt_call.last_stage ||
            run->gsm_p1.call.reason != run->mt_call.last_reason) {
            provenance_out("[gsm-call] transition evidence_seq=%llu accepted=%d "
                   "stage=%s->%s reason=%s->%s rtc=%llu\n",
                   (unsigned long long)run->gsm_p1.last_sequence, accepted,
                   gsm_call_stage_name(run->mt_call.last_stage),
                   gsm_call_stage_name(run->gsm_p1.call.stage),
                   gsm_call_reason_name(run->mt_call.last_reason),
                   gsm_call_reason_name(run->gsm_p1.call.reason),
                   (unsigned long long)run->h.mach.mad2.rtc_mono);
            run->mt_call.last_stage = run->gsm_p1.call.stage;
            run->mt_call.last_reason = run->gsm_p1.call.reason;
        }
        /* Latch the adapter's real VOICE_READY/AUDIO_LOOP milestone
         * before teardown returns the pure call FSM to IDLE.  Once
         * observed, keep this as a one-shot: the trace is immutable
         * and rescanning it (or reasserting PCM activity) every ARM
         * step only burns hot-path cycles. */
        if (!run->mt_call.audio_seen) {
            if (run->gsm_p1.call.stage == GSM_CALL_AUDIO_LOOP) {
                run->mt_call.audio_seen = 1;
            } else {
                for (size_t ti = 0; ti < run->gsm_p1.call.trace_count; ++ti) {
                    if (run->gsm_p1.call.trace[ti].event == GSM_CALL_EV_VOICE_READY) {
                        run->mt_call.audio_seen = 1;
                        break;
                    }
                }
            }
            if (run->mt_call.audio_seen)
                gui_pcm_activity(1);
        }
    }
}

void boot_trace_mo_native(BootTraceRun *run,
                          const NativeD2mReport *native_report)
{
                int native_accepted = gsm_mo_call_p1_service_native(
                    &run->gsm_mo, native_report);
                if (native_accepted > 0) {
                    provenance_out("[gsm-mo] native_d2m seq=%llu op=%02X len=%u "
                           "head=%04X->%04X fn=%u accepted=%d state=%s\n",
                           (unsigned long long)native_report->sequence,
                           native_report->op, native_report->len,
                           native_report->head_before,
                           native_report->head_after,
                           native_report->fn, native_accepted,
                           gsm_mo_call_p1_state_name(&run->gsm_mo));
                }
}

void boot_trace_mo_arm(BootTraceRun *run,
                       const BootTraceArmRequest *request)
{
    if (run->mo_call.armed)
        return;
    const GsmMixedLeg gsm_mixed_active_leg =
        gsm_mixed_chain_leg(&run->gsm_mixed_chain);
    const uint8_t serving = boot_registration_serving(run->c);
    const SubscriberRegistration cs = boot_registration_subscriber(&run->h.mach.cobba_rf);
    const int wait_mask = cs.wait_mask;
    if (wait_mask != 0 && wait_mask != run->mo_call.last_wait_mask) {
        provenance_out("[gsm-mo] wait step=%llu timeline=%u locked=%u "
               "frozen=%u serving=%02X missing=%s%s%s%s\n",
               (unsigned long long)request->step,
               cs.bts_timeline, cs.bts_locked,
               cs.bts_cfg_frozen, serving,
               !cs.bts_timeline ? "timeline " : "",
               !cs.bts_locked ? "locked " : "",
               !cs.bts_cfg_frozen ? "frozen " : "",
               (wait_mask & 8) ? "serving" : "");
    }
    run->mo_call.last_wait_mask = wait_mask;
    if (wait_mask == 0 &&
        (!run->gsm_mo_auto ||
         gsm_mo_auto_arm_should_arm(&run->gsm_mo_auto_policy)) &&
        gsm_mo_call_p1_arm(&run->gsm_mo)) {
        gsm_mo_auto_arm_armed(&run->gsm_mo_auto_policy);
        run->mo_call.armed = 1;
        if (run->gsm_mixed_chain_enabled &&
            gsm_mixed_leg_is_mo_call(gsm_mixed_active_leg) &&
            !gsm_mixed_arm_after_adapter(&run->gsm_mixed_chain)) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_MIXED_MO_CALL_ARM_OWNER_REJECTED,
                .enabled = &run->gsm_mo_enabled });
            gsm_mixed_chain_fail(&run->gsm_mixed_chain,
                                 GSM_MIXED_REASON_LEG_ORDER);
        }
        provenance_out("[gsm-mo] armed step=%llu timeline=%u locked=%u "
               "frozen=%u serving=%02X master_cycle=%llu\n",
               (unsigned long long)request->step,
               cs.bts_timeline, cs.bts_locked,
               cs.bts_cfg_frozen, serving,
               (unsigned long long)cs.master_cycle);
    }
}

void boot_trace_mo_events(BootTraceRun *run)
{
    if (run->mo_call.armed &&
        (!run->mo_call.rearm_dwell_pending ||
         (uint64_t)run->steps + 1u >= run->mo_call.rearm_due_step)) {
        run->mo_call.rearm_dwell_pending = 0;
        const GsmMoCallState state_before = run->gsm_mo.call.state;
        const uint64_t seq_before = run->gsm_mo.last_sequence;
        int accepted = gsm_mo_call_p1_service_from_cobba(&run->gsm_mo, 16u);

        if (accepted < 0) {
            provenance_out("[gsm-mo] service unavailable (COBBA ledger)\n");
        } else if (accepted > 0 || run->gsm_mo.last_sequence != seq_before ||
                   run->gsm_mo.call.state != state_before) {
            provenance_out("[gsm-mo] evidence_seq=%llu accepted=%d state=%s "
                   "reason=%s source_seq=%llu provenance=%02X\n",
                   (unsigned long long)run->gsm_mo.last_sequence,
                   accepted, gsm_mo_call_p1_state_name(&run->gsm_mo),
                   gsm_mo_call_reason_name(run->gsm_mo.call.reason),
                   (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                   run->gsm_mo.last_tx_provenance);
        }

        if (run->gsm_mo.alerting_delivered && !run->mo_call.ring_started) {
            run->mo_call.ring_started = 1;
            boot_trace_pcm_start_window();
            provenance_out("[gsm-mo] ALERTING delivered block_fn=%u delivery_fn=%u "
                   "dwell_target_fn=%u pcm_codec_seen=%u\n",
                   run->gsm_mo.alerting_block_fn,
                   run->gsm_mo.alerting_delivery_fn,
                   run->gsm_mo.dwell_target_fn,
                   run->h.mach.mad2.pcm_codec_seen);
        }
        if (run->gsm_mo.assignment_delivered && run->mo_call.ring_started &&
            !run->mo_call.ring_stopped) {
            uint32_t dwell = (run->gsm_mo.assignment_delivery_fn +
                              GSM_UA_FN_MODULUS -
                              run->gsm_mo.alerting_delivery_fn) %
                             GSM_UA_FN_MODULUS;
            run->mo_call.ring_stopped = 1;
            const BootTracePcmWindow audio = boot_trace_pcm_stop_window();
            provenance_out("[gsm-mo] alert-dwell complete requested=%u actual=%u "
                   "assignment_block_fn=%u delivery_fn=%u "
                   "dsp_pcm_samples=%llu nonzero=%llu peak=%d hash=%08X\n",
                   run->gsm_mo_alert_frames, dwell,
                   run->gsm_mo.assignment_block_fn,
                   run->gsm_mo.assignment_delivery_fn,
                   (unsigned long long)audio.samples,
                   (unsigned long long)audio.nonzero,
                   audio.peak, audio.hash);
        }
        if (run->gsm_mo.active &&
            run->gsm_mo.call.state == GSM_MO_CALL_ACTIVE &&
            run->mo_call.last_state != GSM_MO_CALL_ACTIVE) {
            gui_pcm_activity(1);
            if (!run->mo_call.cycle) run->mo_call.cycle = 1u;
            provenance_out("[gsm-mo] ACTIVE called=%s assignment=%u/%u/%u "
                   "connect_delivered=%u connect_ack=%u traffic_svc=%u "
                   "codec=%u codec_epoch=%u source_seq=%llu provenance=%02X\n",
                   run->gsm_mo.call.called_number,
                   run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                   run->gsm_mo.native_config_epoch,
                   run->gsm_mo.connect_delivered, run->gsm_mo.connect_ack_seen,
                   run->gsm_mo.traffic_svc_after_connect,
                   run->gsm_mo.codec_valid, run->gsm_mo.codec_native_epoch,
                   (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                   run->gsm_mo.last_tx_provenance);
        }
        if (run->gsm_mo.active && !run->mo_call.cycle_pass &&
            run->gsm_mo.traffic_svc_after_connect >= 2u &&
            run->gsm_mo.codec_valid) {
            const uint32_t dwell =
                (run->gsm_mo.assignment_delivery_fn + GSM_UA_FN_MODULUS -
                 run->gsm_mo.alerting_delivery_fn) % GSM_UA_FN_MODULUS;
            const BootTracePcmWindow audio = boot_trace_pcm_window();
            const int pass =
                !strcmp(run->gsm_mo.call.called_number,
                        run->gsm_mo_called_expected) &&
                run->mo_call.ring_started && run->mo_call.ring_stopped &&
                dwell >= run->gsm_mo_alert_frames &&
                audio.samples != 0u &&
                audio.nonzero != 0u &&
                audio.peak != 0 &&
                run->h.mach.mad2.pcm_codec_seen && run->gsm_mo.connect_delivered &&
                run->gsm_mo.connect_ack_seen &&
                run->gsm_mo.traffic_svc_after_connect >= 2u &&
                run->gsm_mo.codec_valid &&
                run->gsm_mo.codec_native_epoch == run->gsm_mo.native_config_epoch &&
                run->gsm_mo.last_tx_source_sequence != 0u &&
                run->gsm_mo.last_tx_provenance != 0u;
            run->mo_call.cycle_pass = pass;
            if (run->gsm_mo_auto) {
                provenance_out("[gsm-mo] auto-cycle result=%s cycle=%u called=%s dwell=%u/%u "
                       "ring_samples=%llu ring_nonzero=%llu ring_peak=%d "
                       "pcm_codec_seen=%u tuple=%u/%u/%u "
                       "source_seq=%llu provenance=%02X\n",
                       pass ? "PASS" : "FAIL", run->mo_call.cycle,
                       run->gsm_mo.call.called_number,
                       dwell, run->gsm_mo_alert_frames,
                       (unsigned long long)audio.samples,
                       (unsigned long long)audio.nonzero,
                       audio.peak, run->h.mach.mad2.pcm_codec_seen,
                       run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                       run->gsm_mo.native_config_epoch,
                       (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                       run->gsm_mo.last_tx_provenance);
                if (!pass) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MO_AUTO_FAIL, .cycle = run->mo_call.cycle,
                        .done = &run->mo_call.verdict_done, .enabled = &run->gsm_mo_enabled });
                }
                /* A passing auto cycle stays open: the re-arm block
                 * below re-arms after RELEASED + idle instead of
                 * closing the run at count one. */
            } else if (run->gsm_mo_target == 1u && !run->gsm_mo_network_clear) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_MO_ACTIVE,
                    .pass_str = pass ? "PASS" : "FAIL", .called = run->gsm_mo.call.called_number,
                    .dwell = dwell, .alert = run->gsm_mo_alert_frames,
                    .samples = audio.samples, .nonzero = audio.nonzero,
                    .peak = audio.peak, .pcm_seen = run->h.mach.mad2.pcm_codec_seen,
                    .gen = run->gsm_mo.assignment_generation, .epoch = run->gsm_mo.config_epoch,
                    .native = run->gsm_mo.native_config_epoch,
                    .seq = run->gsm_mo.last_tx_source_sequence, .prov = run->gsm_mo.last_tx_provenance });
            } else if (run->gsm_mo_network_clear) {
                provenance_out("[gsm-mo] network-clear active-evidence=%s called=%s "
                       "dwell=%u/%u ring_samples=%llu ring_nonzero=%llu "
                       "ring_peak=%d pcm_codec_seen=%u tuple=%u/%u/%u "
                       "source_seq=%llu provenance=%02X "
                       "(awaiting RELEASED + serving checkpoint)\n",
                       pass ? "PASS" : "FAIL", run->gsm_mo.call.called_number,
                       dwell, run->gsm_mo_alert_frames,
                       (unsigned long long)audio.samples,
                       (unsigned long long)audio.nonzero,
                       audio.peak, run->h.mach.mad2.pcm_codec_seen,
                       run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                       run->gsm_mo.native_config_epoch,
                       (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                       run->gsm_mo.last_tx_provenance);
            } else {
                provenance_out("[gsm-mo] cycle-verdict=%s cycle=%u/%u called=%s dwell=%u/%u "
                       "ring_samples=%llu ring_nonzero=%llu ring_peak=%d "
                       "pcm_codec_seen=%u tuple=%u/%u/%u "
                       "source_seq=%llu provenance=%02X\n",
                       pass ? "PASS" : "FAIL", run->mo_call.cycle,
                       run->gsm_mo_target, run->gsm_mo.call.called_number,
                       dwell, run->gsm_mo_alert_frames,
                       (unsigned long long)audio.samples,
                       (unsigned long long)audio.nonzero,
                       audio.peak, run->h.mach.mad2.pcm_codec_seen,
                       run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                       run->gsm_mo.native_config_epoch,
                       (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                       run->gsm_mo.last_tx_provenance);
            }
            if (!pass && run->gsm_mo_target > 1u) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_MO_CYCLES_FAIL,
                    .cycle = run->mo_call.cycle, .target = run->gsm_mo_target,
                    .enabled = &run->gsm_mo_enabled });
            }
            /* Count-one is the O1 active-only contract.  A multi-cycle
             * O2 run is not complete until the final call has also
             * crossed physical teardown and serving recovery below.
             * Auto mode never closes here: every passing cycle
             * re-arms through the block below. */
            if (!run->gsm_mo_auto &&
                (!pass || (!run->gsm_mo_network_clear && run->gsm_mo_target == 1u)))
                run->mo_call.verdict_done = 1;
        }
        /* Optional network-initiated clear.  The request is anchored
         * to the adapter's validated SACCH observation, never to
         * host/master time or a locally-derived frame number.  A
         * queue backpressure result owns the request once the adapter
         * publishes its immutable retry token; retry_response() then
         * advances it on the next physical P1 event.  Under the
         * chain the teardown is RR-only (CHANNEL RELEASE, no CC
         * DISCONNECT): the 5110 MO MMI never enters call UI, so a
         * CC clear addresses nobody and the phone reboots on it
         * (reason 0x6C); the RR release drops the link instead. */
        if (run->gsm_mo_network_clear && run->mo_call.cycle_pass &&
            !run->mo_call.network_clear_requested &&
            run->gsm_mo.call.state == GSM_MO_CALL_ACTIVE &&
            !run->gsm_mo.pending.pending && !run->gsm_mo.retry_valid &&
            run->gsm_mo.sacch_anchor_source_seq != 0u &&
            run->gsm_mo.sacch_anchor_block_fn < GSM_UA_FN_MODULUS) {
            const uint32_t anchor_fn = run->gsm_mo.sacch_anchor_block_fn;
            /* Proper CC DISCONNECT under the chain (not RR-only):
             * CONNECT ACKs and traffic flow, so RR-only would leave
             * CC ACTIVE and the phone never re-camps. */
            const int started =
                gsm_mo_call_p1_start_network_clear(
                    &run->gsm_mo, anchor_fn);
            if (started || run->gsm_mo.retry_valid) {
                run->mo_call.network_clear_requested = 1;
                provenance_out("[gsm-mo] network-clear request %s anchor_fn=%u "
                       "anchor_seq=%llu state=%s retry=%u\n",
                       started ? "accepted" : "owned-for-retry",
                       anchor_fn,
                       (unsigned long long)run->gsm_mo.sacch_anchor_source_seq,
                       gsm_mo_call_p1_state_name(&run->gsm_mo),
                       run->gsm_mo.retry_valid);
            }
        }
        /* WCRD guard-time release (network-side T3111-style
         * deactivation).  CHANNEL RELEASE is a UI frame with
         * no L2 ack: after it airs, a real BTS deactivates on
         * guard-timer instead of waiting for an ack our
         * self-consume ledger may never observe (call-2
         * teardown DL burst loss).  Any contrary uplink
         * evidence (source-sequence advance) restarts the
         * guard; leaving WCRD by the normal done-match path
         * disarms it, keeping the call-1 clean-mask admit
         * byte-identical.  The dwell mirrors the rearm idle
         * default (5M steps >> ~0.4M-step clean WCRD span).
         * Fire performs the full network-side deactivation:
         * FSM release, SACCH stream stop, dedicated-link
         * clear (assignment + UA + lanes, unblocking the
         * phone's next RACH), and native-channel invalidate
         * — the same invalidation half the DISC-completion
         * teardown performs, without requiring the DISC. */
        if (run->gsm_mo.call.state ==
            GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY) {
            if (!run->mo_call.wcrd_guard_stamp ||
                run->gsm_mo.call.source_sequence !=
                    run->mo_call.wcrd_guard_seq) {
                run->mo_call.wcrd_guard_stamp = (uint64_t)run->steps + 1u;
                run->mo_call.wcrd_guard_seq =
                    run->gsm_mo.call.source_sequence;
            } else if ((uint64_t)run->steps + 1u -
                           run->mo_call.wcrd_guard_stamp >=
                       5000000u &&
                       gsm_mo_call_admit_channel_release_guard(
                           &run->gsm_mo.call)) {
                run->gsm_mo.sacch_stream_on = 0u;
                CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_bts_rx_assignment_clear(&cobba_owner19);
                rf_native_channel_invalidate(
                    &run->h.mach.cobba_rf.radio);
                provenance_out("[gsm-mo] wcrd-guard fire cycle=%u step=%llu "
                       "stamp=%llu seq=%u\n",
                       run->mo_call.cycle, (unsigned long long)(run->steps + 1),
                       (unsigned long long)run->mo_call.wcrd_guard_stamp,
                       run->mo_call.wcrd_guard_seq);
                run->mo_call.wcrd_guard_stamp = 0u;
            }
        } else if (run->gsm_mo.call.state == GSM_MO_CALL_WAIT_DISC) {
            /* DISC-quiet guard (network RR-release path and silent
             * handset tail alike): after a channel release the peer
             * may drop the link without the final LAPDm DISC/UA
             * exchange.  Any contrary uplink evidence restarts the
             * guard, so a live UA exchange always wins; firing
             * performs the same network-side deactivation as WCRD.
             * Shares the WCRD stamp: the two states are exclusive. */
            if (!run->mo_call.wcrd_guard_stamp ||
                run->gsm_mo.call.source_sequence !=
                    run->mo_call.wcrd_guard_seq) {
                run->mo_call.wcrd_guard_stamp = (uint64_t)run->steps + 1u;
                run->mo_call.wcrd_guard_seq =
                    run->gsm_mo.call.source_sequence;
            } else if ((uint64_t)run->steps + 1u -
                           run->mo_call.wcrd_guard_stamp >=
                       5000000u &&
                       gsm_mo_call_admit_disc_quiet_guard(
                           &run->gsm_mo.call)) {
                run->gsm_mo.sacch_stream_on = 0u;
                CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_bts_rx_assignment_clear(&cobba_owner20);
                rf_native_channel_invalidate(
                    &run->h.mach.cobba_rf.radio);
                provenance_out("[gsm-mo] disc-quiet-guard fire cycle=%u step=%llu "
                       "stamp=%llu seq=%u\n",
                       run->mo_call.cycle, (unsigned long long)(run->steps + 1),
                       (unsigned long long)run->mo_call.wcrd_guard_stamp,
                       run->mo_call.wcrd_guard_seq);
                run->mo_call.wcrd_guard_stamp = 0u;
            }
        } else if (run->gsm_mo.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY) {
            /* UA quiet-guard (network-side UA deactivation): the UA
             * answer has no L2 confirmation, and the post-voice DL
             * observation may never report its airing.  After the UA
             * airs and the uplink stays quiet for the guard, a real
             * BTS deactivates instead of waiting for an ack that can
             * never arrive.  Any DISC repost commits (re-airs the UA
             * with a fresh token) and restarts the guard, so a live
             * UA exchange always wins.  Shares the WCRD stamp: the
             * states are exclusive. */
            if (!run->mo_call.wcrd_guard_stamp ||
                run->gsm_mo.call.source_sequence !=
                    run->mo_call.wcrd_guard_seq) {
                run->mo_call.wcrd_guard_stamp = (uint64_t)run->steps + 1u;
                run->mo_call.wcrd_guard_seq =
                    run->gsm_mo.call.source_sequence;
            } else if ((uint64_t)run->steps + 1u -
                           run->mo_call.wcrd_guard_stamp >=
                       5000000u &&
                       gsm_mo_call_admit_ua_guard(
                           &run->gsm_mo.call)) {
                run->gsm_mo.sacch_stream_on = 0u;
                CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
                cobba_rf_bts_rx_assignment_clear(&cobba_owner21);
                rf_native_channel_invalidate(
                    &run->h.mach.cobba_rf.radio);
                provenance_out("[gsm-mo] ua-quiet-guard fire cycle=%u step=%llu "
                       "stamp=%llu seq=%u\n",
                       run->mo_call.cycle, (unsigned long long)(run->steps + 1),
                       (unsigned long long)run->mo_call.wcrd_guard_stamp,
                       run->mo_call.wcrd_guard_seq);
                run->mo_call.wcrd_guard_stamp = 0u;
            }
        } else {
            run->mo_call.wcrd_guard_stamp = 0u;
        }
        run->mo_call.last_state = run->gsm_mo.call.state;
    }
}

/* Native call scenarios after the machine tick. Arming and collecting
 * evidence here must finish before the harness samples the step. */

void boot_trace_mo_call_step(BootTraceRun *run, GsmMixedLeg leg)
{
    /* Mobile-originated network peer.  Arming establishes only an
     * observer baseline; the handset must still generate its own keypad
     * UI, RACH, assignment and CM SERVICE transaction. */
    if (run->gsm_mo_enabled &&
        (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mo_call(leg)) &&
        (uint64_t)run->steps + 1u >= run->gsm_mo_after) {
        if (run->mixed_mo_domain_owned) {
            if (!run->mixed_mo_arm.pending)
                run->mixed_mo_arm = (BootTraceArmRequest){
                    .cycle = run->h.mach.mad2.rtc_mono,
                    .step = (uint64_t)run->steps + 1u, .pending = 1u,
                };
        } else {
            const BootTraceArmRequest request = {
                .cycle = run->h.mach.mad2.rtc_mono,
                .step = (uint64_t)run->steps + 1u, .pending = 1u,
            };
            boot_trace_mo_arm(run, &request);
        }
        if (!run->mixed_mo_domain_owned)
            boot_trace_mo_events(run);
        /* O2 multi-cycle handset teardown: the adapter is re-armed only
         * after its pure RELEASED state and every physical serving/RF
         * teardown gate are visible. */
        if (!run->gsm_mixed_chain_enabled && run->gsm_mo_enabled && run->mo_call.armed &&
            (run->gsm_mo_network_clear || run->gsm_mo_target > 1u || run->gsm_mo_auto) &&
            (!run->gsm_mo_network_clear || run->mo_call.network_clear_requested) &&
            !run->mo_call.release_seen &&
            run->gsm_mo.call.state == GSM_MO_CALL_RELEASED) {
            run->mo_call.release_seen = 1;
            gsm_mo_auto_arm_observe_complete(&run->gsm_mo_auto_policy);
            gui_pcm_activity(0);
            if (run->gsm_mo_network_clear)
                provenance_out("[gsm-mo] network-clear result=RELEASED cycle=%u "
                       "step=%llu\n", run->mo_call.cycle,
                       (unsigned long long)(run->steps + 1));
            provenance_out("[gsm-mo] released cycle=%u step=%llu assignment=%u/%u/%u "
                   "native=%u source_seq=%llu provenance=%02X\n",
                   run->mo_call.cycle, (unsigned long long)(run->steps + 1),
                   run->gsm_mo.assignment_generation, run->gsm_mo.config_epoch,
                   run->gsm_mo.native_config_epoch,
                   run->gsm_mo.native_config_valid,
                   (unsigned long long)run->gsm_mo.last_tx_source_sequence,
                   run->gsm_mo.last_tx_provenance);
        }
        if (!run->gsm_mixed_chain_enabled && run->gsm_mo_enabled && run->mo_call.armed &&
            (run->gsm_mo_network_clear || run->gsm_mo_target > 1u || run->gsm_mo_auto) &&
            (!run->gsm_mo_network_clear || run->mo_call.network_clear_requested) &&
            (!run->gsm_mo_auto ||
             gsm_mo_auto_arm_should_rearm(&run->gsm_mo_auto_policy)) &&
            run->mo_call.release_seen && !run->mo_call.verdict_done) {
            CobbaRfNativeChannelState native;
            GsmBtsRxAssignment assignment;
            GsmBtsFacchDl facch;
            GsmBtsSdcchDl sdcch;
            GsmBtsSacchDl sacch;
            const uint8_t serving = boot_registration_serving(run->c);
            int wait_mask;

            memset(&native, 0, sizeof native);
            memset(&assignment, 0, sizeof assignment);
            memset(&facch, 0, sizeof facch);
            memset(&sdcch, 0, sizeof sdcch);
            memset(&sacch, 0, sizeof sacch);
            cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
            (void)cobba_rf_bts_rx_assignment_state(&run->registration.radio, &assignment);
            cobba_rf_facch_dl_ledger(&run->registration.radio, &facch);
            cobba_rf_sdcch_dl_ledger(&run->registration.radio, &sdcch);
            cobba_rf_sacch_dl_ledger(&run->registration.radio, &sacch);
            /* No native.generation-advancement bit: the native epoch
             * advances only on the NEXT transaction's bridge reset, so
             * demanding it pre-rearm deadlocks against bit 8 (a live
             * next assignment) — and a camped-idle phone never retunes,
             * on real hardware or here.  The strictly-newer-epochs
             * proof lives in the cycle-advance monotonic check below,
             * exactly like the MT rearm.  Bit 4 stays unassigned. */
            /* Bit 1 is BTS-visible registration; the MMI serving byte is
             * provenance only. */
            const int mo_rearm_bts_registered =
                gsm_bts_registration_known(&run->registration.radio);
            wait_mask = (!mo_rearm_bts_registered ? 1 : 0) |
                (native.valid ? 2 : 0) |
                (assignment.valid ? 8 : 0) |
                (facch.pending || facch.air_pending ? 16 : 0) |
                (sdcch.pending || sdcch.air_pending ? 32 : 0) |
                (sacch.pending || sacch.air_pending ? 64 : 0) |
                (!run->mo_call.cycle_pass ? 128 : 0);
            /* For a network-clear run, use the adapter's complete public
             * physical re-arm predicate as an additional idle checkpoint
             * (target=1 must not pass on ACTIVE evidence alone). */
            if (run->gsm_mo_network_clear &&
                !gsm_mo_call_p1_can_rearm(&run->gsm_mo,
                                          mo_rearm_bts_registered))
                wait_mask |= 256;
            if (wait_mask != 0 && wait_mask != run->mo_call.last_wait_mask) {
                provenance_out("[gsm-mo] rearm-wait cycle=%u step=%llu serving=%02X "
                       "native=%u/%u assignment=%u/%u/%u ledgers=%u/%u/%u "
                       "cycle_pass=%u\n", run->mo_call.cycle,
                       (unsigned long long)(run->steps + 1), serving,
                       native.valid, native.generation,
                       assignment.valid, assignment.generation,
                       assignment.config_epoch,
                       facch.pending || facch.air_pending,
                       sdcch.pending || sdcch.air_pending,
                       sacch.pending || sacch.air_pending,
                       run->mo_call.cycle_pass);
            }
            run->mo_call.last_wait_mask = wait_mask;
            if (wait_mask == 0 && run->gsm_mo_rearm_idle_steps != 0u &&
                run->mo_call.rearm_due_step == 0u) {
                run->mo_call.rearm_due_step = boot_trace_call_rearm_step(
                    (uint64_t)run->steps + 1u, run->gsm_mo_rearm_idle_steps);
                run->mo_call.rearm_dwell_pending = 1;
                provenance_out("[gsm-mo] idle-dwell cycle=%u step=%llu due=%llu "
                       "required=%llu serving=%02X\n",
                       run->mo_call.cycle,
                       (unsigned long long)(run->steps + 1),
                       (unsigned long long)run->mo_call.rearm_due_step,
                       (unsigned long long)run->gsm_mo_rearm_idle_steps,
                       serving);
            }
            if (wait_mask == 0 &&
                (run->mo_call.rearm_due_step == 0u ||
                 (uint64_t)run->steps + 1u >= run->mo_call.rearm_due_step)) {
                const uint64_t source = run->gsm_mo.last_tx_source_sequence;
                const uint32_t assignment_generation =
                    run->gsm_mo.assignment_generation;
                const uint32_t native_config_epoch =
                    run->gsm_mo.native_config_epoch;
                const uint8_t provenance = run->gsm_mo.last_tx_provenance;
                const int monotonic = source != 0u &&
                    (run->mo_call.cycle == 1u ||
                     (source > run->mo_call.previous_source &&
                      assignment_generation >
                          run->mo_call.previous_assignment_generation &&
                      native_config_epoch >
                          run->mo_call.previous_native_config_epoch));
                if (!monotonic) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MO_NON_MONOTONIC,
                        .cycle = run->mo_call.cycle, .target = run->gsm_mo_target,
                        .done = &run->mo_call.verdict_done, .enabled = &run->gsm_mo_enabled });
                } else if (!run->gsm_mo_auto && run->mo_call.cycle >= run->gsm_mo_target) {
                    provenance_out("[gsm-mo] serving-checkpoint cycle=%u step=%llu "
                           "serving=%02X native=%u/%u "
                           "assignment=%u/%u/%u source_seq=%llu provenance=%02X\n",
                           run->mo_call.cycle, (unsigned long long)(run->steps + 1),
                           serving, native.valid, native.generation,
                           assignment.valid, assignment.generation,
                           assignment.config_epoch,
                           (unsigned long long)source,
                           run->gsm_mo.last_tx_provenance);
                    if (run->gsm_mo_network_clear)
                        provenance_out("[gsm-mo] network-clear result=PASS "
                               "released=1 serving_checkpoint=1 cycle=%u/%u\n",
                               run->mo_call.cycle, run->gsm_mo_target);
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MO_PASS,
                        .cycle = run->mo_call.cycle, .target = run->gsm_mo_target,
                        .idle_dwell = run->gsm_mo_rearm_idle_steps,
                        .done = &run->mo_call.verdict_done });
                    run->mo_call.previous_source = source;
                } else if (run->mo_call.cycle_pass &&
                           gsm_mo_call_p1_rearm(&run->gsm_mo,
                                                mo_rearm_bts_registered)) {
                    run->mo_call.previous_source = source;
                    run->mo_call.previous_assignment_generation =
                        assignment_generation;
                    run->mo_call.previous_native_config_epoch =
                        native_config_epoch;
                    ++run->mo_call.cycle;
                    run->mo_call.release_seen = 0;
                    run->mo_call.cycle_pass = 0;
                    run->mo_call.ring_started = 0;
                    run->mo_call.ring_stopped = 0;
                    if (run->gsm_mo_network_clear)
                        run->mo_call.network_clear_requested = 0;
                    run->mo_call.last_wait_mask = -1;
                    run->mo_call.last_state = GSM_MO_CALL_READY;
                    run->mo_call.rearm_due_step = 0u;
                    run->mo_call.rearm_dwell_pending = 0;
                    gsm_mo_auto_arm_rearmed(&run->gsm_mo_auto_policy);
                    boot_trace_pcm_rearm_fixture(run);
                    provenance_out("[gsm-mo] serving-checkpoint cycle=%u step=%llu "
                           "serving=%02X native=%u/%u assignment=%u "
                           "source_seq=%llu provenance=%02X\n",
                           run->mo_call.cycle - 1u,
                           (unsigned long long)(run->steps + 1), serving,
                           native.valid, native.generation,
                           assignment.valid,
                           (unsigned long long)source,
                           provenance);
                }
            }
        }
    }
}

void boot_trace_p1_call_step(BootTraceRun *run, GsmMixedLeg leg)
{
    /* P1 host service is strictly post-slice: only a locked/frozen BTS
     * timeline may arm the page, and ledger evidence is consumed before
     * any harness post-step or IRQ polling. */
    if (run->gsm_p1_enabled &&
        (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mt_call(leg)) &&
        (uint64_t)run->steps + 1u >= run->gsm_p1_after) {
        if (run->mixed_p1_domain_owned) {
            if (!run->mixed_p1_arm.pending)
                run->mixed_p1_arm = (BootTraceArmRequest){
                    .cycle = run->h.mach.mad2.rtc_mono,
                    .step = (uint64_t)run->steps + 1u, .pending = 1u,
                };
        } else {
            const BootTraceArmRequest request = {
                .cycle = run->h.mach.mad2.rtc_mono,
                .step = (uint64_t)run->steps + 1u, .pending = 1u,
            };
            boot_trace_p1_provision(run, &request);
        }
        if (!run->mixed_p1_domain_owned)
            boot_trace_p1_events(run);
        /* A second physical call is admitted only after the first
         * protocol session has closed and the firmware itself has
         * returned to registered idle serving.  No host/RAM/UI state is
         * touched at this boundary; the adapter rearm validates the
         * remaining immutable transport ledgers before clearing its
         * protocol state. */
        if ((!run->mixed_p1_domain_owned || run->mixed_p1_complete) &&
            run->mt_call.provisioned && !run->mt_call.release_seen &&
            run->gsm_p1.call.stage == GSM_CALL_IDLE &&
            run->gsm_p1.mt_call.state == GSM_MT_CALL_RELEASED) {
            if (run->mixed_p1_domain_owned && run->mixed_p1_complete)
                (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
            run->mt_call.release_seen = 1;
            gui_pcm_activity(0);
            provenance_out("[gsm-call] released cycle=%u step=%llu "
                   "assignment_generation=%u config_epoch=%u "
                   "native_config_epoch=%u source_seq=%llu provenance=%02X\n",
                   run->mt_call.cycle, (unsigned long long)(run->steps + 1),
                   run->gsm_p1.assignment_generation, run->gsm_p1.config_epoch,
                   run->gsm_p1.native_config_epoch,
                   (unsigned long long)run->gsm_p1.last_tx_source_sequence,
                   run->gsm_p1.last_tx_provenance);
        }
        if (!run->gsm_mixed_chain_enabled && run->mt_call.provisioned && run->mt_call.release_seen &&
            !run->mt_call.verdict_done) {
            CobbaRfContractState rs;
            GsmBtsFacchDl facch;
            GsmBtsSdcchDl sdcch;
            GsmBtsPage page;
            CobbaRfNativeChannelState native;
            const uint8_t serving = boot_registration_serving(run->c);
            int wait_mask;

            memset(&facch, 0, sizeof facch);
            memset(&sdcch, 0, sizeof sdcch);
            memset(&page, 0, sizeof page);
            memset(&native, 0, sizeof native);
            cobba_rf_contract_state(&run->registration.radio, &rs);
            cobba_rf_facch_dl_ledger(&run->registration.radio, &facch);
            cobba_rf_sdcch_dl_ledger(&run->registration.radio, &sdcch);
            cobba_rf_page_ledger(&run->registration.radio, &page);
            cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
            /* Bit 8 is BTS-visible registration; the MMI serving byte is
             * provenance only. */
            const int p1_rearm_bts_registered =
                gsm_bts_registration_known(&run->registration.radio);
            wait_mask = (!rs.bts_timeline ? 1 : 0) |
                /* BTS readiness (see mo-sms): registration, not SCH lock. */
                (!(rs.bts_locked || p1_rearm_bts_registered) ? 2 : 0) |
                (!rs.bts_cfg_frozen ? 4 : 0) |
                (!p1_rearm_bts_registered ? 8 : 0) |
                (rs.assignment_generation != 0u ? 16 : 0) |
                (rs.assignment_config_epoch != 0u ? 32 : 0) |
                (rs.assignment_native_config_epoch != 0u ? 64 : 0) |
                (facch.pending || facch.air_pending ? 128 : 0) |
                (sdcch.pending || sdcch.air_pending ? 256 : 0) |
                (page.pending || page.air_pending ? 512 : 0) |
                (native.valid ? 1024 : 0);
            if (wait_mask != 0 &&
                (wait_mask != run->mt_call.last_wait_mask ||
                 serving != run->mt_call.last_serving)) {
                provenance_out("[gsm-call] rearm-wait cycle=%u step=%llu "
                       "timeline=%u locked=%u frozen=%u serving=%02X "
                       "assignment=%u/%u/%u native=%u/%u ledger=%u/%u/%u\n",
                       run->mt_call.cycle, (unsigned long long)(run->steps + 1),
                       rs.bts_timeline, rs.bts_locked, rs.bts_cfg_frozen,
                       serving, rs.assignment_generation,
                       rs.assignment_config_epoch,
                       rs.assignment_native_config_epoch,
                       native.valid, native.generation,
                       facch.pending || facch.air_pending,
                       sdcch.pending || sdcch.air_pending,
                       page.pending || page.air_pending);
            }
            run->mt_call.last_wait_mask = wait_mask;
            run->mt_call.last_serving = serving;
            if (wait_mask == 0) {
                const uint64_t source = run->gsm_p1.last_tx_source_sequence;
                const uint32_t assignment_generation = run->gsm_p1.assignment_generation;
                const uint32_t config_epoch = run->gsm_p1.config_epoch;
                const uint32_t native_config_epoch = run->gsm_p1.native_config_epoch;
                const uint8_t provenance = run->gsm_p1.last_tx_provenance;
                const int provenance_ok = source != 0u &&
                    provenance != 0u &&
                    source > run->mt_call.previous_source;
                const int tuple_ok = run->mt_call.cycle == 1u ||
                    (assignment_generation >
                     run->mt_call.previous_assignment_generation &&
                     native_config_epoch >
                     run->mt_call.previous_native_config_epoch);

                if (!provenance_ok || !tuple_ok) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_P1_FAIL,
                        .cycle = run->mt_call.cycle, .target = run->gsm_p1_target,
                        .reason = !provenance_ok ? "non-monotonic-or-missing-provenance" :
                        "assignment-or-native-epoch-not-newer",
                        .prev_gen = run->mt_call.previous_assignment_generation,
                        .prev_native = run->mt_call.previous_native_config_epoch,
                        .gen = assignment_generation, .native = native_config_epoch,
                        .seq = source, .seq2 = run->mt_call.previous_source, .prov = provenance,
                        .done = &run->mt_call.verdict_done, .enabled = &run->gsm_p1_enabled });
                } else if (run->mt_call.cycle >= run->gsm_p1_target) {
                    provenance_out("[gsm-call] serving-checkpoint cycle=%u step=%llu "
                           "serving=%02X assignment_generation=%u "
                           "config_epoch=%u native_config_epoch=%u "
                           "native_valid=%u native_generation=%u source_seq=%llu provenance=%02X\n",
                           run->mt_call.cycle, (unsigned long long)(run->steps + 1),
                           serving, run->gsm_p1.assignment_generation,
                           run->gsm_p1.config_epoch, run->gsm_p1.native_config_epoch,
                           native.valid, native.generation,
                           (unsigned long long)source,
                           run->gsm_p1.last_tx_provenance);
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_P1_PASS,
                        .cycle = run->mt_call.cycle, .target = run->gsm_p1_target,
                        .done = &run->mt_call.verdict_done, .enabled = &run->gsm_p1_enabled });
                    run->mt_call.previous_source = source;
                    run->mt_call.previous_assignment_generation =
                        run->gsm_p1.assignment_generation;
                    run->mt_call.previous_native_config_epoch =
                        run->gsm_p1.native_config_epoch;
                } else if (gsm_call_p1_rearm(&run->gsm_p1)) {
                    provenance_out("[gsm-call] serving-checkpoint cycle=%u step=%llu "
                           "serving=%02X assignment_generation=%u "
                           "config_epoch=%u native_config_epoch=%u "
                           "native_valid=%u native_generation=%u source_seq=%llu provenance=%02X\n",
                           run->mt_call.cycle, (unsigned long long)(run->steps + 1),
                           serving, assignment_generation,
                           config_epoch, native_config_epoch,
                           native.valid, native.generation,
                           (unsigned long long)source,
                           provenance);
                    run->mt_call.previous_source = source;
                    run->mt_call.previous_assignment_generation = assignment_generation;
                    run->mt_call.previous_native_config_epoch = native_config_epoch;
                    ++run->mt_call.cycle;
                    run->mt_call.release_seen = 0;
                    run->mt_call.provisioned = 0;
                    const uint64_t checkpoint_step = (uint64_t)run->steps + 1u;
                    const uint64_t due_step = boot_trace_call_rearm_step(
                        checkpoint_step, run->gsm_p1_rearm_idle_steps);
                    run->mt_call.rearm_due_step = due_step;
                    run->mt_call.rearm_dwell_pending = run->gsm_p1_rearm_idle_steps != 0u;
                    if (run->mt_call.rearm_dwell_pending) {
                        provenance_out("[gsm-call] rearm-dwell cycle=%u due_step=%llu\n",
                               run->mt_call.cycle,
                               (unsigned long long)run->mt_call.rearm_due_step);
                    }
                    if (!run->mt_call.rearm_dwell_pending) {
                        if (gsm_call_p1_provision(&run->gsm_p1, run->gsm_p1_imsi)) {
                            run->mt_call.provisioned = 1;
                            provenance_out("[gsm-call] provisioned cycle=%u stage=%s step=%llu "
                                   "timeline=%u locked=%u frozen=%u "
                                   "serving=%02X seq=%llu\n",
                                   run->mt_call.cycle,
                                   gsm_call_stage_name(run->gsm_p1.call.stage),
                                   (unsigned long long)(run->steps + 1),
                                   rs.bts_timeline, rs.bts_locked,
                                   rs.bts_cfg_frozen, serving,
                                   (unsigned long long)rs.master_cycle);
                        } else {
                            provenance_verdict_report(&(ProvenanceVerdictEvent){
                                .kind = PROVENANCE_VERDICT_P1_REARM_PROVISION_REJECTED,
                                .cycle = run->mt_call.cycle - 1u, .target = run->gsm_p1_target,
                                .done = &run->mt_call.verdict_done, .enabled = &run->gsm_p1_enabled });
                        }
                    }
                }
            }
        }
    }
}
