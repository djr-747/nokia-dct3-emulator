/* Mobile-terminated SMS and handoff from the DSP tick owner. */
#include "boot_trace_sms.h"
#include "boot_trace_run.h"
#include "harness/p1_stream.h"
#include "machine/dsp_domain.h"
#include "gui.h"

#include <string.h>

/* GSM_MT_SMS diagnostics are emitted only at accepted/transition boundaries
 * below.  Keep this observer free of environment reads/other setup work: the run loop
 * is a timing-sensitive hot path, and a compact proof line is more useful
 * than per-step chatter. */
static const char *gsm_mt_sms_pending_name(uint8_t kind)
{
    switch (kind) {
        case GSM_MT_SMS_ADAPTER_PENDING_CIPHER: return "cipher";
        case GSM_MT_SMS_ADAPTER_PENDING_RR: return "rr";
        case GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM: return "sapi3-sabm";
        case GSM_MT_SMS_ADAPTER_PENDING_SMS_I: return "sms-i";
        case GSM_MT_SMS_ADAPTER_PENDING_SMS_RR: return "sms-rr";
        case GSM_MT_SMS_ADAPTER_PENDING_SMS_CP_ACK: return "sms-cp-ack";
        case GSM_MT_SMS_ADAPTER_PENDING_RELEASE: return "sms-release";
        case GSM_MT_SMS_ADAPTER_PENDING_DISC_UA: return "sms-disc-ua";
        default: return "none";
    }
}

void boot_trace_mt_sms_diag(const GsmMtSmsAdapter *a)
{
    const GsmMtSmsAdapterPending *p;
    if (!a) return;
    p = &a->pending;
    provenance_out(" diag=adapter:%s pure:%s tuple:%u/%u/%u pending:%s/%llu/%u/%02X"
           " tx:%llu/%02X anchor:%u expected_ul:%u valid:%u"
           " blocks:cr=%u rr=%u sabm=%u ua=%u proof:link=%u complete=%u"
           " gen=%u ns=%u next=%u rx=%u cp=%zu off=%zu txpend=%u iei=%u rrstage=%u"
           " release=%u/%u disc=%u ua=%u/%u seen=%u/%u sapi0=%u/%u",
           gsm_mt_sms_adapter_state_name(a->state),
           gsm_mt_sms_state_name(a->sms.state),
           a->assignment_generation, a->config_epoch, a->native_config_epoch,
           gsm_mt_sms_pending_name(p->kind),
           (unsigned long long)p->source_seq, p->block_fn, p->provenance,
           (unsigned long long)a->last_tx_source_sequence,
           a->last_tx_provenance,
           a->sms_anchor_fn, a->sms_expected_ul_fn, a->sms_expected_ul_valid,
           a->cipher_block_fn, a->rr_block_fn, a->sapi3_sabm_block_fn,
           a->sapi3_ua_ul_block_fn,
           a->link_established, a->transaction_complete,
           a->sms.generation, a->sms.tx_ns, a->sms.tx_next, a->sms.rx_next,
           a->sms.cp_len, a->sms.tx_offset, a->sms_tx_pending,
           a->sms.cp_data_normative_iei, a->sms.rr_stage,
           a->release_block_fn, a->release_ack_ul_block_fn,
           a->disc_ul_block_fn, a->disc_ua_block_fn,
           a->disc_ua_block_fn
               ? (a->disc_ua_block_fn + 3u) % GSM_UA_FN_MODULUS : 0u,
           a->release_ack_seen, a->disc_seen,
           a->sapi0_tx_ns, a->sapi0_rx_nr);
}

static void gsm_mt_sms_expected_ul_diag(const CobbaRfP1Event *e,
                                        uint32_t expected_fn, int accepted)
{
    if (!e)
        return;
    provenance_out("[gsm-sms] expected-ul fn=%u seq=%llu accepted=%d kind=%u sapi=%u l2=",
           expected_fn, (unsigned long long)e->sequence, accepted,
           (unsigned)e->ul.lapdm.kind, (unsigned)e->ul.lapdm.sapi);
    for (unsigned i = 0; i < GSM_UA_L2_BYTES; ++i)
        provenance_out("%02X", e->ul.l2[i]);
    provenance_out("\n");
}

void boot_trace_mt_sms_native(BootTraceRun *run,
                              const NativeD2mReport *native_report)
{
    int native_accepted = gsm_mt_sms_adapter_service_native(
        &run->gsm_mt_sms, native_report);
    if (native_accepted > 0) {
        provenance_out("[gsm-sms] native_d2m seq=%llu op=%02X len=%u "
               "fn=%u accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
               (unsigned long long)native_report->sequence,
               native_report->op, native_report->len,
               native_report->fn, native_accepted,
               gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
               run->gsm_mt_sms.assignment_generation,
               run->gsm_mt_sms.config_epoch,
               run->gsm_mt_sms.native_config_epoch,
               run->gsm_mt_sms.last_tx_provenance);
        boot_trace_mt_sms_diag(&run->gsm_mt_sms);
        provenance_out("\n");
    }
}

void boot_trace_mt_sms_arm(BootTraceRun *run,
                           const BootTraceArmRequest *request)
{
    const GsmMixedLeg gsm_mixed_active_leg =
        gsm_mixed_chain_leg(&run->gsm_mixed_chain);
    if (run->gsm_mt_sms_enabled && !run->mt_sms.armed && !run->mt_sms.arm_failed &&
        (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mt_sms(gsm_mixed_active_leg)) &&
        (!run->gsm_sms_loopback_enabled ||
         run->gsm_sms_loopback.state == GSM_SMS_LOOPBACK_WAIT_MT_ASSIGNMENT) &&
        (uint64_t)run->steps + 1u >= run->gsm_mt_sms_after) {
        const uint8_t serving = boot_registration_serving(run->c);
        const SubscriberRegistration cs = boot_registration_subscriber(&run->h.mach.cobba_rf);
        const int wait_mask = cs.wait_mask;
        if (wait_mask != 0 && wait_mask != run->mt_sms.last_wait_mask) {
            provenance_out("[gsm-sms] wait after-lower-bound=%llu step=%llu "
                   "timeline=%u locked=%u frozen=%u serving=%02X "
                   "missing=%s%s%s%s\n",
                   (unsigned long long)run->gsm_mt_sms_after,
                   (unsigned long long)request->step,
                   cs.bts_timeline, cs.bts_locked, cs.bts_cfg_frozen, serving,
                   !cs.bts_timeline ? "timeline " : "",
                   !cs.bts_locked ? "locked " : "",
                   !cs.bts_cfg_frozen ? "frozen " : "",
                   (wait_mask & 8) ? "serving" : "");
        }
        run->mt_sms.last_wait_mask = wait_mask;
        if (wait_mask == 0 && run->mt_sms_domain_owned) {
            /* LA1: main decides, the worker applies. The request
             * carries main's decision stamp and contract fields. */
            if (!run->mt_sms_arm_requested) {
                run->mt_sms_arm_req.step = (uint64_t)run->steps + 1u;
                run->mt_sms_arm_req.timeline = cs.bts_timeline;
                run->mt_sms_arm_req.locked = cs.bts_locked;
                run->mt_sms_arm_req.frozen = cs.bts_cfg_frozen;
                run->mt_sms_arm_req.serving = serving;
                run->mt_sms_arm_req.master_cycle = cs.master_cycle;
                snprintf(run->mt_sms_arm_req.imsi,
                         sizeof run->mt_sms_arm_req.imsi, "%s",
                         run->gsm_mt_sms_imsi);
                run->mt_sms_arm_req.pending = 1;
                run->mt_sms_arm_requested = 1;
            }
        } else if (wait_mask == 0) {
            if (run->gsm_sms_loopback_enabled) {
                run->gsm_mt_sms.next_tx_source_sequence =
                    run->loopback.mo_source_sequence;
                run->gsm_mt_sms.last_sequence =
                    run->loopback.mo_p1_sequence;
                run->gsm_mt_sms.native_last_sequence =
                    run->loopback.mo_native_sequence;
            }
            if (gsm_mt_sms_adapter_arm(&run->gsm_mt_sms, run->gsm_mt_sms_imsi)) {
                run->mt_sms.armed = 1;
                if (run->gsm_mixed_chain_enabled &&
                    gsm_mixed_leg_is_mt_sms(gsm_mixed_active_leg) &&
                    !gsm_mixed_arm_after_adapter(&run->gsm_mixed_chain)) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MIXED_MT_SMS_ARM_OWNER_REJECTED,
                        .arm_failed = &run->mt_sms.arm_failed });
                    gsm_mixed_chain_fail(&run->gsm_mixed_chain,
                                         GSM_MIXED_REASON_LEG_ORDER);
                }
                provenance_out("[gsm-sms] armed step=%llu timeline=%u locked=%u frozen=%u "
                       "serving=%02X master_cycle=%llu state=%s",
                       (unsigned long long)request->step,
                       cs.bts_timeline, cs.bts_locked, cs.bts_cfg_frozen, serving,
                       (unsigned long long)cs.master_cycle,
                       gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state));
                boot_trace_mt_sms_diag(&run->gsm_mt_sms);
                provenance_out("\n");
            } else {
                provenance_out("[gsm-sms] arm rejected imsi=%s timeline=%u locked=%u frozen=%u\n",
                       run->gsm_mt_sms_imsi, cs.bts_timeline, cs.bts_locked,
                       cs.bts_cfg_frozen);
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_MT_SMS_ARM_REJECTED,
                    .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                    .mt_sms = &run->gsm_mt_sms, .mt_sms_diag = boot_trace_mt_sms_diag,
                    .arm_failed = &run->mt_sms.arm_failed, .done = &run->mt_sms.verdict_done });
                if (run->gsm_sms_loopback_enabled) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_LOOPBACK_MT_ADAPTER_ARM_REJECTED,
                        .failed = &run->loopback.failed, .done = &run->loopback.verdict_done });
                }
            }
        }
    }
    /* MT-SMS owns the same physical P1 stream as the call harnesses, so
     * the frontend is the sole consumer.  Feed immutable events to the
     * event-fed adapter; its poll() below only inspects retained ledgers
     * and never pops P1 itself. */
}

void boot_trace_mt_sms_events(BootTraceRun *run)
{
    CobbaRfP1Event sms_event;
    unsigned sms_budget = 16u;
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
    while (!run->mt_sms_domain_owned && sms_budget-- && cobba_rf_p1_stream_pop(&cobba_owner15, &sms_event) > 0) {
        if (run->gsm_mixed_chain_enabled &&
            !gsm_mixed_chain_route_p1(&run->gsm_mixed_chain, &sms_event))
            continue;
        enum gsm_mt_sms_adapter_state before = run->gsm_mt_sms.state;
        uint8_t expected_ul_valid = run->gsm_mt_sms.sms_expected_ul_valid;
        uint32_t expected_ul_fn = run->gsm_mt_sms.sms_expected_ul_fn;
        int expected_ul_opportunity =
            expected_ul_valid && sms_event.type == COBBA_RF_P1_UL_BLOCK &&
            sms_event.block_fn == expected_ul_fn;
        int accepted = gsm_mt_sms_adapter_service_event(&run->gsm_mt_sms,
                                                          &sms_event);
        if (accepted > 0 || before != run->gsm_mt_sms.state ||
            expected_ul_opportunity) {
            provenance_out("[gsm-sms] p1 seq=%llu type=%u block_fn=%u delivery_fn=%u "
                   "accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
                   (unsigned long long)sms_event.sequence,
                   (unsigned)sms_event.type,
                   sms_event.block_fn, sms_event.delivery_fn, accepted,
                   gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                   run->gsm_mt_sms.assignment_generation,
                   run->gsm_mt_sms.config_epoch,
                   run->gsm_mt_sms.native_config_epoch,
                   run->gsm_mt_sms.last_tx_provenance);
            boot_trace_mt_sms_diag(&run->gsm_mt_sms);
            provenance_out("\n");
        }
        if (expected_ul_opportunity)
            gsm_mt_sms_expected_ul_diag(&sms_event, expected_ul_fn,
                                        accepted);
        if (run->gsm_sms_loopback_enabled && !run->loopback.failed &&
            accepted > 0 && run->gsm_mt_sms.assigned &&
            run->gsm_sms_loopback.state ==
                GSM_SMS_LOOPBACK_WAIT_MT_ASSIGNMENT) {
            if (sms_event.sequence <=
                    run->loopback.mo_p1_sequence ||
                !gsm_sms_loopback_commit_mt_assignment(
                    &run->gsm_sms_loopback,
                    run->gsm_mt_sms.assignment_generation,
                    run->gsm_mt_sms.config_epoch,
                    run->gsm_mt_sms.native_config_epoch)) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_LOOPBACK_MT_ASSIGNMENT_NOT_NEW,
                    .seq = sms_event.sequence, .seq2 = run->loopback.mo_p1_sequence,
                    .gen = run->gsm_mt_sms.assignment_generation, .epoch = run->gsm_mt_sms.config_epoch,
                    .native = run->gsm_mt_sms.native_config_epoch,
                    .mo_gen = run->gsm_sms_loopback.mo_assignment_generation,
                    .mo_epoch = run->gsm_sms_loopback.mo_config_epoch,
                    .mo_native = run->gsm_sms_loopback.mo_native_config_epoch,
                    .failed = &run->loopback.failed, .done = &run->loopback.verdict_done,
                    .armed_flag = &run->mt_sms.armed });
                break;
            }
            provenance_out("[gsm-loopback] MT assignment admitted seq=%llu "
                   "tuple=%u/%u/%u state=%s\n",
                   (unsigned long long)sms_event.sequence,
                   run->gsm_mt_sms.assignment_generation,
                   run->gsm_mt_sms.config_epoch,
                   run->gsm_mt_sms.native_config_epoch,
                   gsm_sms_loopback_state_name(
                       run->gsm_sms_loopback.state));
        }
    }
    if (!run->mt_sms_domain_owned) {
        enum gsm_mt_sms_adapter_state before = run->gsm_mt_sms.state;
        int progressed = gsm_mt_sms_adapter_poll(&run->gsm_mt_sms);
        if (progressed > 0 || before != run->gsm_mt_sms.state)
            {
                provenance_out("[gsm-sms] poll progressed=%d state=%s tuple=%u/%u/%u "
                       "source_seq=%llu provenance=%02X",
                       progressed,
                       gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                       run->gsm_mt_sms.assignment_generation,
                       run->gsm_mt_sms.config_epoch,
                       run->gsm_mt_sms.native_config_epoch,
                       (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
                       run->gsm_mt_sms.last_tx_provenance);
                boot_trace_mt_sms_diag(&run->gsm_mt_sms);
                provenance_out("\n");
            }
        if (gsm_mt_sms_adapter_retry_sapi3(&run->gsm_mt_sms, run->steps))
            provenance_out("[gsm-sms] sapi3 retry #%u queued at step=%llu\n",
                   run->gsm_mt_sms.sapi3_sabm_retries,
                   (unsigned long long)run->steps);
        if (gsm_mt_sms_adapter_retry_sms_i(&run->gsm_mt_sms, run->steps))
            provenance_out("[gsm-sms] sms-i retry #%u queued at step=%llu\n",
                   run->gsm_mt_sms.sms_i_retries,
                   (unsigned long long)run->steps);
    }
    if (!run->mt_sms_domain_owned &&
        !run->mt_sms.verdict_done &&
        run->gsm_mt_sms.state == GSM_MT_SMS_ADAPTER_FAILED) {
        provenance_verdict_report(&(ProvenanceVerdictEvent){
            .kind = PROVENANCE_VERDICT_MT_SMS_ADAPTER_FAILED,
            .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
            .armed = run->mt_sms.armed,
            .gen = run->gsm_mt_sms.assignment_generation, .epoch = run->gsm_mt_sms.config_epoch,
            .native = run->gsm_mt_sms.native_config_epoch,
            .mt_sms = &run->gsm_mt_sms, .mt_sms_diag = boot_trace_mt_sms_diag,
            .done = &run->mt_sms.verdict_done });
        if (run->gsm_sms_loopback_enabled) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_LOOPBACK_MT_ADAPTER_FAILED,
                .failed = &run->loopback.failed, .done = &run->loopback.verdict_done });
        }
    }
    if (!run->mt_sms_domain_owned &&
        !run->mt_sms.verdict_done &&
        !run->mt_sms.link_reported &&
        gsm_mt_sms_adapter_established(&run->gsm_mt_sms)) {
        provenance_out("[gsm-sms] progress physical-sapi3-link established "
               "state=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
               gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
               run->gsm_mt_sms.assignment_generation,
               run->gsm_mt_sms.config_epoch,
               run->gsm_mt_sms.native_config_epoch,
               (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
               run->gsm_mt_sms.last_tx_provenance);
        boot_trace_mt_sms_diag(&run->gsm_mt_sms);
        provenance_out("\n");
        run->mt_sms.link_reported = 1;
    }
    if (run->mt_sms_domain_owned &&
        !run->mt_sms.verdict_done &&
        run->mt_sms_mirror_complete)
        (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
}

/* F4b domain service: functional live-peer consumption at the domain
 * tick admission point, on the executing thread (worker threaded,
 * owner inline), at the tick's captured guest time. Applies queued
 * GUI requests and due script actions first (main used to apply them
 * before the per-step P1 drain), then consumes P1 events and polls
 * protocol timers, then emits the change report. Main no longer pops
 * P1, polls, or applies actions for the peer. */
/* LA1: MT SMS consumption on the domain (worker) thread at the tick
 * admission point, for the only-legacy MT configuration. Main queues
 * the ARM decision and native reports; this service owns the adapter:
 * P1 budget loop, poll, retries, and the state-driven emissions. The
 * complete/idle-wait block stays on main behind the status mirror. */
void boot_trace_mt_sms_service(BootTraceRun *run, uint64_t steps)
{
    if (run->mt_sms_arm_req.pending) {
        uint64_t step = run->mt_sms_arm_req.step;
        int timeline = run->mt_sms_arm_req.timeline;
        int locked = run->mt_sms_arm_req.locked;
        int frozen = run->mt_sms_arm_req.frozen;
        unsigned serving = run->mt_sms_arm_req.serving;
        uint64_t master_cycle = run->mt_sms_arm_req.master_cycle;
        char imsi[16];
        snprintf(imsi, sizeof imsi, "%s", run->mt_sms_arm_req.imsi);
        run->mt_sms_arm_req.pending = 0;
        if (gsm_mt_sms_adapter_arm(&run->gsm_mt_sms, imsi)) {
            run->mt_sms.armed = 1;
            provenance_out("[gsm-sms] armed step=%llu timeline=%d locked=%d frozen=%d "
                   "serving=%02X master_cycle=%llu state=%s",
                   (unsigned long long)step,
                   timeline, locked, frozen, serving,
                   (unsigned long long)master_cycle,
                   gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state));
            boot_trace_mt_sms_diag(&run->gsm_mt_sms);
            provenance_out("\n");
        } else {
            provenance_out("[gsm-sms] arm rejected imsi=%s timeline=%d locked=%d frozen=%d\n",
                   imsi, timeline, locked, frozen);
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_MT_SMS_ARM_REJECTED,
                .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                .mt_sms = &run->gsm_mt_sms, .mt_sms_diag = boot_trace_mt_sms_diag,
                .arm_failed = &run->mt_sms.arm_failed, .done = &run->mt_sms.verdict_done });
        }
    }
    while (run->mt_sms_native_tail != run->mt_sms_native_head) {
        NativeD2mReport native_report =
            run->mt_sms_native_q[run->mt_sms_native_tail++ % 64u];
        if (!run->mt_sms.armed)
            continue;
        {
            int native_accepted = gsm_mt_sms_adapter_service_native(
                &run->gsm_mt_sms, &native_report);
            if (native_accepted > 0) {
                provenance_out("[gsm-sms] native_d2m seq=%llu op=%02X len=%u "
                       "fn=%u accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
                       (unsigned long long)native_report.sequence,
                       native_report.op, native_report.len,
                       native_report.fn, native_accepted,
                       gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                       run->gsm_mt_sms.assignment_generation,
                       run->gsm_mt_sms.config_epoch,
                       run->gsm_mt_sms.native_config_epoch,
                       run->gsm_mt_sms.last_tx_provenance);
                boot_trace_mt_sms_diag(&run->gsm_mt_sms);
                provenance_out("\n");
            }
        }
    }
    if (run->mt_sms.armed) {
        CobbaRfP1Event sms_event;
        unsigned sms_budget = 16u;
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
        while (sms_budget-- && cobba_rf_p1_stream_pop(&cobba_owner, &sms_event) > 0) {
            enum gsm_mt_sms_adapter_state before = run->gsm_mt_sms.state;
            uint8_t expected_ul_valid = run->gsm_mt_sms.sms_expected_ul_valid;
            uint32_t expected_ul_fn = run->gsm_mt_sms.sms_expected_ul_fn;
            int expected_ul_opportunity =
                expected_ul_valid && sms_event.type == COBBA_RF_P1_UL_BLOCK &&
                sms_event.block_fn == expected_ul_fn;
            int accepted = gsm_mt_sms_adapter_service_event(&run->gsm_mt_sms,
                                                              &sms_event);
            if (accepted > 0 || before != run->gsm_mt_sms.state ||
                expected_ul_opportunity) {
                provenance_out("[gsm-sms] p1 seq=%llu type=%u block_fn=%u delivery_fn=%u "
                       "accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
                       (unsigned long long)sms_event.sequence,
                       (unsigned)sms_event.type,
                       sms_event.block_fn, sms_event.delivery_fn, accepted,
                       gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                       run->gsm_mt_sms.assignment_generation,
                       run->gsm_mt_sms.config_epoch,
                       run->gsm_mt_sms.native_config_epoch,
                       run->gsm_mt_sms.last_tx_provenance);
                boot_trace_mt_sms_diag(&run->gsm_mt_sms);
                provenance_out("\n");
            }
            if (expected_ul_opportunity)
                gsm_mt_sms_expected_ul_diag(&sms_event, expected_ul_fn,
                                            accepted);
        }
        {
            enum gsm_mt_sms_adapter_state before = run->gsm_mt_sms.state;
            int progressed = gsm_mt_sms_adapter_poll(&run->gsm_mt_sms);
            if (progressed > 0 || before != run->gsm_mt_sms.state)
                {
                    provenance_out("[gsm-sms] poll progressed=%d state=%s tuple=%u/%u/%u "
                           "source_seq=%llu provenance=%02X",
                           progressed,
                           gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                           run->gsm_mt_sms.assignment_generation,
                           run->gsm_mt_sms.config_epoch,
                           run->gsm_mt_sms.native_config_epoch,
                           (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
                           run->gsm_mt_sms.last_tx_provenance);
                    boot_trace_mt_sms_diag(&run->gsm_mt_sms);
                    provenance_out("\n");
                }
            if (gsm_mt_sms_adapter_retry_sapi3(&run->gsm_mt_sms, steps))
                provenance_out("[gsm-sms] sapi3 retry #%u queued at step=%llu\n",
                       run->gsm_mt_sms.sapi3_sabm_retries,
                       (unsigned long long)steps);
            if (gsm_mt_sms_adapter_retry_sms_i(&run->gsm_mt_sms, steps))
                provenance_out("[gsm-sms] sms-i retry #%u queued at step=%llu\n",
                       run->gsm_mt_sms.sms_i_retries,
                       (unsigned long long)steps);
        }
        if (!run->mt_sms.verdict_done &&
            run->gsm_mt_sms.state == GSM_MT_SMS_ADAPTER_FAILED) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_MT_SMS_ADAPTER_FAILED,
                .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                .armed = run->mt_sms.armed,
                .gen = run->gsm_mt_sms.assignment_generation, .epoch = run->gsm_mt_sms.config_epoch,
                .native = run->gsm_mt_sms.native_config_epoch,
                .mt_sms = &run->gsm_mt_sms, .mt_sms_diag = boot_trace_mt_sms_diag,
                .done = &run->mt_sms.verdict_done });
        }
        if (!run->mt_sms.verdict_done &&
            !run->mt_sms.link_reported &&
            gsm_mt_sms_adapter_established(&run->gsm_mt_sms)) {
            provenance_out("[gsm-sms] progress physical-sapi3-link established "
                   "state=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
                   gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                   run->gsm_mt_sms.assignment_generation,
                   run->gsm_mt_sms.config_epoch,
                   run->gsm_mt_sms.native_config_epoch,
                   (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
                   run->gsm_mt_sms.last_tx_provenance);
            boot_trace_mt_sms_diag(&run->gsm_mt_sms);
            provenance_out("\n");
            run->mt_sms.link_reported = 1;
        }
    }
    run->mt_sms_mirror_state = (int)run->gsm_mt_sms.state;
    run->mt_sms_mirror_complete =
        gsm_mt_sms_adapter_complete(&run->gsm_mt_sms);
}

void boot_trace_mt_sms_step(BootTraceRun *run, GsmMixedLeg leg)
{
    /* Arm the SMS paging transaction only after the real BTS timeline is
     * locked/frozen and the BTS registration ledger shows an accepted LU
     * on the current cell epoch. This is a one-shot setup gate; all
     * subsequent work is event/ledger driven and therefore contains no
     * environment reads. */
    if (!run->mixed_mt_sms_domain_owned || !run->mixed_mt_sms_arm.pending) {
        const BootTraceArmRequest request = {
            .cycle = run->h.mach.mad2.rtc_mono,
            .step = (uint64_t)run->steps + 1u, .pending = 1u,
        };
        if (run->mixed_mt_sms_domain_owned)
            run->mixed_mt_sms_arm = request;
        else
            boot_trace_mt_sms_arm(run, &request);
    }
    if (run->gsm_mt_sms_enabled && run->mt_sms.armed &&
        (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mt_sms(leg))) {
        if (!run->mixed_mt_sms_domain_owned)
            boot_trace_mt_sms_events(run);
        if ((!run->mixed_mt_sms_domain_owned || run->mixed_mt_sms_complete) &&
            !run->mt_sms.verdict_done &&
            gsm_mt_sms_adapter_complete(&run->gsm_mt_sms)) {
            if (run->mixed_mt_sms_domain_owned && run->mixed_mt_sms_complete)
                (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
            CobbaRfNativeChannelState native;
            GsmBtsRxAssignment assignment;
            GsmBtsSdcchDl sdcch;
            const uint8_t serving = boot_registration_serving(run->c);
            int wait_mask;

            memset(&native, 0, sizeof native);
            memset(&assignment, 0, sizeof assignment);
            memset(&sdcch, 0, sizeof sdcch);
            cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
            (void)cobba_rf_bts_rx_assignment_state(&run->registration.radio, &assignment);
            cobba_rf_sdcch_dl_ledger(&run->registration.radio, &sdcch);
            /* Bit 1 is BTS-visible registration; the MMI serving byte is
             * provenance only. */
            const int mt_sms_rel_bts_registered =
                gsm_bts_registration_known(&run->registration.radio);
            wait_mask = (!mt_sms_rel_bts_registered ? 1 : 0) |
                (native.valid ? 2 : 0) |
                (native.generation <= run->gsm_mt_sms.native_config_epoch ? 4 : 0) |
                (assignment.valid ? 8 : 0) |
                (sdcch.pending || sdcch.air_pending ? 16 : 0);
            if (!run->mt_sms.release_reported) {
                provenance_out("[gsm-sms] progress physical CP/RP and channel release complete "
                       "state=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
                       gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                       run->gsm_mt_sms.assignment_generation,
                       run->gsm_mt_sms.config_epoch,
                       run->gsm_mt_sms.native_config_epoch,
                       (unsigned long long)run->gsm_mt_sms.last_tx_source_sequence,
                       run->gsm_mt_sms.last_tx_provenance);
                boot_trace_mt_sms_diag(&run->gsm_mt_sms);
                provenance_out("\n");
                run->mt_sms.release_reported = 1;
            }
            if (wait_mask != 0 &&
                wait_mask != run->mt_sms.release_wait_mask) {
                provenance_out("[gsm-sms] idle-wait step=%llu serving=%02X "
                       "native=%u/%u assignment=%u/%u/%u sdcch=%u/%u mask=%d\n",
                       (unsigned long long)(run->steps + 1), serving,
                       native.valid, native.generation,
                       assignment.valid, assignment.generation,
                       assignment.config_epoch, sdcch.pending,
                       sdcch.air_pending, wait_mask);
            }
            run->mt_sms.release_wait_mask = wait_mask;
            if (wait_mask == 0) {
                run->mt_sms.verdict_pass = 1;
                provenance_out("[gsm-sms] serving-checkpoint step=%llu "
                       "serving=%02X native=%u/%u "
                       "assignment=%u/%u/%u sdcch=%u/%u\n",
                       (unsigned long long)(run->steps + 1), serving,
                       native.valid, native.generation,
                       assignment.valid, assignment.generation,
                       assignment.config_epoch, sdcch.pending,
                       sdcch.air_pending);
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_MT_SMS_PASS,
                    .state_name = gsm_mt_sms_adapter_state_name(run->gsm_mt_sms.state),
                    .gen = run->gsm_mt_sms.assignment_generation, .epoch = run->gsm_mt_sms.config_epoch,
                    .native = run->gsm_mt_sms.native_config_epoch,
                    .seq = run->gsm_mt_sms.last_tx_source_sequence, .prov = run->gsm_mt_sms.last_tx_provenance,
                    .done = &run->mt_sms.verdict_done });
                if (run->gsm_sms_loopback_enabled && run->mt_sms.verdict_pass) {
                    const int source_newer =
                        run->gsm_mt_sms.last_tx_source_sequence >
                        run->loopback.mo_source_sequence;
                    if (!source_newer ||
                        !gsm_sms_loopback_commit_mt_idle(
                            &run->gsm_sms_loopback,
                            run->gsm_mt_sms.assignment_generation,
                            run->gsm_mt_sms.config_epoch,
                            run->gsm_mt_sms.native_config_epoch)) {
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_LOOPBACK_MT_IDLE_OR_SOURCE_MISMATCH,
                            .seq = run->gsm_mt_sms.last_tx_source_sequence,
                            .seq2 = run->loopback.mo_source_sequence,
                            .loop_state = gsm_sms_loopback_state_name(run->gsm_sms_loopback.state),
                            .failed = &run->loopback.failed, .done = &run->loopback.verdict_done });
                    } else {
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_LOOPBACK_PASS,
                            .delay_frames = run->gsm_sms_loopback.delay_frames,
                            .mo_gen = run->gsm_sms_loopback.mo_assignment_generation,
                            .mo_epoch = run->gsm_sms_loopback.mo_config_epoch,
                            .mo_native = run->gsm_sms_loopback.mo_native_config_epoch,
                            .mt_gen = run->gsm_sms_loopback.mt_assignment_generation,
                            .mt_epoch = run->gsm_sms_loopback.mt_config_epoch,
                            .mt_native = run->gsm_sms_loopback.mt_native_config_epoch,
                            .seq = run->loopback.mo_source_sequence,
                            .seq2 = run->gsm_mt_sms.last_tx_source_sequence,
                            .loop_state = gsm_sms_loopback_state_name(run->gsm_sms_loopback.state),
                            .done = &run->loopback.verdict_done });
                    }
                }
            }
        }
    }
}
