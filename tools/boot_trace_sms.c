/* Handset-originated SMS and optional BTS loopback. */
#include "boot_trace_sms.h"
#include "boot_trace_run.h"
#include "harness/p1_stream.h"
#include "machine/dsp_domain.h"
#include "gui.h"

#include <string.h>

/* MO auto-arm SMS editor gate: the stock composer/editor screen proof
 * plus an edge-triggered decision log.  The arm block below evaluates
 * this every step while the SMS adapter is unarmed, so logging every
 * evaluation would flood the log; only the first outcome and each
 * change are logged (*last tracks the previous outcome, -1 initially).
 * Lines are deterministic: outcome + resolved table model, no step or
 * clock.  The mixed-chain leg's own editor reads call
 * gsm_mixed_lcd_editor_present directly and stay quiet. */
static int gsm_mo_sms_editor_gate(const Mad2 *m, int *last)
{
    GsmMoGlyphModel model;
    const GsmMoGlyphEntry *glyphs;
    int present = gsm_mixed_lcd_editor_present(m);
    if (last && *last != present) {
        model = gsm_mixed_nsm_layout(m) ? GSM_MO_GLYPH_MODEL_NSM
                                        : GSM_MO_GLYPH_MODEL_5110;
        glyphs = gsm_mo_glyph_for_model(model);
        provenance_out("[gsm-mo-sms] editor-gate editor=%s model=%s\n",
               present ? "present" : "absent",
               (glyphs && glyphs->name) ? glyphs->name : "unknown");
        *last = present;
    }
    return present;
}

static const char *gsm_mo_sms_pending_name(uint8_t kind)
{
    switch (kind) {
        case GSM_MO_SMS_ADAPTER_PENDING_CIPHER: return "cipher";
        case GSM_MO_SMS_ADAPTER_PENDING_RR: return "rr";
        case GSM_MO_SMS_ADAPTER_PENDING_SAPI3_UA: return "sapi3-ua";
        case GSM_MO_SMS_ADAPTER_PENDING_SMS: return "sms";
        case GSM_MO_SMS_ADAPTER_PENDING_RELEASE: return "release";
        case GSM_MO_SMS_ADAPTER_PENDING_DISC_UA: return "disc-ua";
        default: return "none";
    }
}

void boot_trace_mo_sms_diag(const GsmMoSmsAdapter *a)
{
    const GsmMoSmsAdapterPending *p;
    if (!a) return;
    p = &a->pending;
    provenance_out(" diag=adapter:%s pure:%s tuple:%u/%u/%u pending:%s/%llu/%u/%02X"
           " tx:%llu/%02X expected_ul:%u/%u blocks:cr=%u rr=%u sabm=%u ua=%u"
           " proof:link=%u protocol=%u physical=%u gen=%u ns=%u rx=%u"
           " cp=%zu payload=%u mr=%u outcome=%u release=%u/%u seen=%u/%u",
           gsm_mo_sms_adapter_state_name(a->state),
           gsm_mo_sms_state_name(a->sms.state),
           a->assignment_generation, a->config_epoch, a->native_config_epoch,
           gsm_mo_sms_pending_name(p->kind),
           (unsigned long long)p->source_seq, p->block_fn, p->provenance,
           (unsigned long long)a->last_tx_source_sequence,
           a->last_tx_provenance, a->expected_ul_fn, a->expected_ul_valid,
           a->cipher_block_fn, a->rr_block_fn, a->sapi3_sabm_block_fn,
           a->sapi3_ua_block_fn, a->link_established, a->protocol_complete,
           a->physical_complete, a->sms.generation, a->sms.tx_ns,
           a->sms.rx_next, a->sms.cp_len, a->sms.payload_valid,
           a->sms.rp_mr, (unsigned)a->sms.outcome,
           a->release_block_fn, a->release_ack_block_fn,
           a->release_ack_seen, a->disc_seen);
}

static void gsm_mo_sms_expected_ul_diag(const CobbaRfP1Event *e,
                                        uint32_t expected_fn, int accepted)
{
    if (!e) return;
    provenance_out("[gsm-mo-sms] expected-ul fn=%u seq=%llu accepted=%d kind=%u sapi=%u l2=",
           expected_fn, (unsigned long long)e->sequence, accepted,
           (unsigned)e->ul.lapdm.kind, (unsigned)e->ul.lapdm.sapi);
    for (unsigned i = 0; i < GSM_UA_L2_BYTES; ++i)
        provenance_out("%02X", e->ul.l2[i]);
    provenance_out("\n");
}

static int gsm_mo_sms_submit_matches_fixture(const GsmMoSmsAdapter *a,
                                               const char *text)
{
    static const uint8_t to[] = { 0x21u, 0x43u, 0xF5u };
    static const uint8_t smsc[] =
        { 0x91u, 0x21u, 0x43u, 0x65u, 0x87u, 0x09u };
    const size_t text_len = strlen(text);
    return a && a->sms.payload_valid &&
           a->sms.submit.first_octet == 0x11u &&
           a->sms.submit.validity_period == 0xa7u &&
           a->sms.submit.da_digits == 5u &&
           a->sms.submit.da_toa == 0x81u &&
           a->sms.submit.da_len == sizeof to &&
           memcmp(a->sms.submit.da, to, sizeof to) == 0 &&
           a->sms.submit.pid == 0u && a->sms.submit.dcs == 0u &&
           a->sms.submit.ud_len == text_len &&
           memcmp(a->sms.submit.ud, text, text_len) == 0 &&
           a->sms.rp.da_len == sizeof smsc &&
           memcmp(a->sms.rp.da, smsc, sizeof smsc) == 0;
}

void boot_trace_mo_sms_native(BootTraceRun *run,
                              const NativeD2mReport *native_report)
{
    int native_accepted = gsm_mo_sms_adapter_service_native(
        &run->gsm_mo_sms, native_report);
    if (native_accepted > 0) {
        provenance_out("[gsm-mo-sms] native_d2m seq=%llu op=%02X len=%u "
               "fn=%u accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
               (unsigned long long)native_report->sequence,
               native_report->op, native_report->len,
               native_report->fn, native_accepted,
               gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
               run->gsm_mo_sms.assignment_generation,
               run->gsm_mo_sms.config_epoch,
               run->gsm_mo_sms.native_config_epoch,
               run->gsm_mo_sms.last_tx_provenance);
        boot_trace_mo_sms_diag(&run->gsm_mo_sms);
        provenance_out("\n");
    }
}

void boot_trace_mo_sms_arm(BootTraceRun *run, GsmMixedLeg gsm_mixed_active_leg,
                           const MixedMoSmsArmRequest *request)
{
    if (gsm_mo_sms_adapter_arm(&run->gsm_mo_sms)) {
            gsm_mo_auto_arm_armed(&run->gsm_mo_sms_auto_policy);
            gsm_mo_auto_arm_rearmed(&run->gsm_mo_sms_auto_policy);
            run->mo_sms.armed = 1;
            if (run->gsm_mixed_chain_enabled &&
                gsm_mixed_leg_is_mo_sms(gsm_mixed_active_leg) &&
                !gsm_mixed_arm_after_adapter(&run->gsm_mixed_chain)) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_MIXED_MO_SMS_ARM_OWNER_REJECTED });
                gsm_mixed_chain_fail(&run->gsm_mixed_chain,
                                     GSM_MIXED_REASON_LEG_ORDER);
            }
        provenance_out("[gsm-mo-sms] armed step=%llu timeline=%u locked=%u "
               "frozen=%u serving=%02X master_cycle=%llu state=%s",
               (unsigned long long)request->step, request->state.bts_timeline,
               request->state.bts_locked, request->state.bts_cfg_frozen, request->serving,
               (unsigned long long)request->state.master_cycle,
               gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state));
        boot_trace_mo_sms_diag(&run->gsm_mo_sms);
        provenance_out("\n");
    } else {
        /* A dead auto adapter must not keep draining the shared
         * P1 stream (it would starve a later call's RACH). */
        provenance_verdict_report(&(ProvenanceVerdictEvent){
            .kind = PROVENANCE_VERDICT_MO_SMS_ARM_REJECTED,
            .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
            .mo_sms = &run->gsm_mo_sms, .mo_sms_diag = boot_trace_mo_sms_diag,
            .arm_failed = &run->mo_sms.arm_failed, .done = &run->mo_sms.verdict_done,
            .enabled = run->gsm_mo_sms_auto ? &run->gsm_mo_sms_enabled : NULL });
        if (run->gsm_sms_loopback_enabled) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_LOOPBACK_MO_ADAPTER_ARM_REJECTED,
                .failed = &run->loopback.failed, .done = &run->loopback.verdict_done });
        }
    }
}

void boot_trace_mo_sms_events(BootTraceRun *run)
{
    CobbaRfP1Event sms_event;
    unsigned sms_budget = 16u;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
    while (sms_budget-- && cobba_rf_p1_stream_pop(&cobba_owner2, &sms_event) > 0) {
        if (run->gsm_mixed_chain_enabled &&
            !gsm_mixed_chain_route_p1(&run->gsm_mixed_chain, &sms_event))
            continue;
        enum gsm_mo_sms_adapter_state before = run->gsm_mo_sms.state;
        uint8_t expected_ul_valid = run->gsm_mo_sms.expected_ul_valid;
        uint32_t expected_ul_fn = run->gsm_mo_sms.expected_ul_fn;
        int expected_ul_opportunity = expected_ul_valid &&
            sms_event.type == COBBA_RF_P1_UL_BLOCK &&
            sms_event.block_fn == expected_ul_fn;
        int accepted = gsm_mo_sms_adapter_service_event(&run->gsm_mo_sms,
                                                         &sms_event);
        if (accepted > 0 || before != run->gsm_mo_sms.state ||
            expected_ul_opportunity) {
            provenance_out("[gsm-mo-sms] p1 seq=%llu type=%u block_fn=%u delivery_fn=%u "
                   "accepted=%d state=%s tuple=%u/%u/%u provenance=%02X",
                   (unsigned long long)sms_event.sequence,
                   (unsigned)sms_event.type, sms_event.block_fn,
                   sms_event.delivery_fn, accepted,
                   gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                   run->gsm_mo_sms.assignment_generation,
                   run->gsm_mo_sms.config_epoch,
                   run->gsm_mo_sms.native_config_epoch,
                   run->gsm_mo_sms.last_tx_provenance);
            boot_trace_mo_sms_diag(&run->gsm_mo_sms);
            provenance_out("\n");
        }
        if (expected_ul_opportunity)
            gsm_mo_sms_expected_ul_diag(&sms_event, expected_ul_fn,
                                        accepted);
        if (!run->mo_sms.disc_ledger_seen && accepted > 0 &&
            run->gsm_mo_sms.state ==
                GSM_MO_SMS_ADAPTER_WAIT_DISC_UA_DELIVERY) {
            CobbaRfContractState cs;
            GsmBtsSdcchDl sdcch;
            uint64_t now_qs;
            long long lead_qs;
            memset(&cs, 0, sizeof cs);
            memset(&sdcch, 0, sizeof sdcch);
            CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
            cobba_rf_contract_peek_state(&cobba_owner3, &cs);
            CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
            cobba_rf_sdcch_dl_ledger(&cobba_owner4, &sdcch);
            now_qs = cs.master_qs + (uint64_t)cs.bts_phase_qs;
            lead_qs = sdcch.block_start_qs >= now_qs
                ? (long long)(sdcch.block_start_qs - now_qs)
                : -(long long)(now_qs - sdcch.block_start_qs);
            provenance_out("[gsm-mo-sms] disc-ua-admitted master_qs=%llu "
                   "phase_qs=%u now_qs=%llu block_fn=%u "
                   "start_qs=%llu end_qs=%llu lead_qs=%lld "
                   "pending=%u air=%u invalidated=%u\n",
                   (unsigned long long)cs.master_qs,
                   cs.bts_phase_qs,
                   (unsigned long long)now_qs,
                   sdcch.block_fn,
                   (unsigned long long)sdcch.block_start_qs,
                   (unsigned long long)sdcch.block_end_qs,
                   lead_qs,
                   sdcch.pending, sdcch.air_pending,
                   sdcch.invalidated);
            run->mo_sms.disc_ledger_seen = 1;
        }
    }
    {
        enum gsm_mo_sms_adapter_state before = run->gsm_mo_sms.state;
        int progressed = gsm_mo_sms_adapter_poll(&run->gsm_mo_sms);
        if (progressed > 0 || before != run->gsm_mo_sms.state) {
            provenance_out("[gsm-mo-sms] poll progressed=%d state=%s "
                   "tuple=%u/%u/%u source_seq=%llu provenance=%02X",
                   progressed,
                   gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                   run->gsm_mo_sms.assignment_generation,
                   run->gsm_mo_sms.config_epoch,
                   run->gsm_mo_sms.native_config_epoch,
                   (unsigned long long)run->gsm_mo_sms.last_tx_source_sequence,
                   run->gsm_mo_sms.last_tx_provenance);
            boot_trace_mo_sms_diag(&run->gsm_mo_sms);
            provenance_out("\n");
        }
    }
    if (run->mo_sms.disc_ledger_seen &&
        !run->mo_sms.disc_ledger_lost &&
        run->gsm_mo_sms.state ==
            GSM_MO_SMS_ADAPTER_WAIT_DISC_UA_DELIVERY) {
        GsmBtsSdcchDl sdcch;
        memset(&sdcch, 0, sizeof sdcch);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
        cobba_rf_sdcch_dl_ledger(&cobba_owner5, &sdcch);
        if (!sdcch.pending && !sdcch.air_pending &&
            sdcch.invalidated) {
            CobbaRfContractState cs;
            CobbaRfNativeChannelState native;
            GsmBtsRxAssignment assignment;
            memset(&cs, 0, sizeof cs);
            memset(&native, 0, sizeof native);
            memset(&assignment, 0, sizeof assignment);
            CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
            cobba_rf_contract_peek_state(&cobba_owner6, &cs);
            cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
            CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(run->h.mach.cobba_rf));
            (void)cobba_rf_bts_rx_assignment_state(&cobba_owner7, &assignment);
            provenance_out("[gsm-mo-sms] disc-ua-invalidated master_qs=%llu "
                   "phase_qs=%u native=%u/%u/%u/%u "
                   "assignment=%u/%u/%u ledger=%u/%u/%u/%u\n",
                   (unsigned long long)cs.master_qs,
                   cs.bts_phase_qs, native.valid,
                   native.generation, native.channel_type,
                   native.logical_channel, assignment.valid,
                   assignment.generation,
                   assignment.native_config_epoch,
                   sdcch.delivered, sdcch.missed,
                   sdcch.rejected, sdcch.invalidated);
            run->mo_sms.disc_ledger_lost = 1;
        }
    }
    if (!run->mo_sms.payload_checked && run->gsm_mo_sms.sms.payload_valid) {
        run->mo_sms.payload_checked = 1;
        run->mo_sms.payload_ok =
            gsm_mo_sms_submit_matches_fixture(&run->gsm_mo_sms,
                run->gsm_mo_sms_fixture_text);
        provenance_out("[gsm-mo-sms] submit-check=%s ti=%u rp_mr=%u tp_mr=%u "
               "to_digits=%u toa=%02X text_len=%u smsc_len=%u\n",
               run->mo_sms.payload_ok ? "PASS" : "FAIL",
               run->gsm_mo_sms.sms.cp_ti, run->gsm_mo_sms.sms.rp_mr,
               run->gsm_mo_sms.sms.submit.message_ref,
               run->gsm_mo_sms.sms.submit.da_digits,
               run->gsm_mo_sms.sms.submit.da_toa,
               run->gsm_mo_sms.sms.submit.ud_len,
               run->gsm_mo_sms.sms.rp.da_len);
    }
    if (!run->mo_sms.verdict_done &&
        run->gsm_mo_sms.state == GSM_MO_SMS_ADAPTER_FAILED) {
        /* A dead auto adapter must not keep draining the shared
         * P1 stream (it would starve a later call's RACH). */
        provenance_verdict_report(&(ProvenanceVerdictEvent){
            .kind = PROVENANCE_VERDICT_MO_SMS_ADAPTER_FAILED,
            .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
            .mo_sms = &run->gsm_mo_sms, .mo_sms_diag = boot_trace_mo_sms_diag,
            .done = &run->mo_sms.verdict_done,
            .enabled = run->gsm_mo_sms_auto ? &run->gsm_mo_sms_enabled : NULL });
        if (run->gsm_sms_loopback_enabled) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_LOOPBACK_MO_ADAPTER_FAILED,
                .failed = &run->loopback.failed, .done = &run->loopback.verdict_done });
        }
    }
    if (!run->mo_sms.verdict_done && !run->mo_sms.link_reported &&
        gsm_mo_sms_adapter_established(&run->gsm_mo_sms)) {
        provenance_out("[gsm-mo-sms] progress physical-sapi3-link established "
               "state=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
               gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
               run->gsm_mo_sms.assignment_generation,
               run->gsm_mo_sms.config_epoch,
               run->gsm_mo_sms.native_config_epoch,
               (unsigned long long)run->gsm_mo_sms.last_tx_source_sequence,
               run->gsm_mo_sms.last_tx_provenance);
        boot_trace_mo_sms_diag(&run->gsm_mo_sms);
        provenance_out("\n");
        run->mo_sms.link_reported = 1;
    }
}

/* Native scenario service after the machine tick. An outgoing SMS, the
 * loopback wait and an incoming SMS run in this order for each step. */

void boot_trace_mo_sms_step(BootTraceRun *run, GsmMixedLeg leg)
{
    /* MO-SMS begins only when the stock UI causes a real access attempt.
     * Arming establishes the shared-stream baseline; it does not inject a
     * page, RACH, assignment, protocol byte, UI result, or SIM write. */
    if (run->gsm_mo_sms_enabled && !run->mo_sms.armed &&
        (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mo_sms(leg)) &&
        !run->mo_sms.arm_failed && !run->mo_sms.retired &&
        (uint64_t)run->steps + 1u >= run->gsm_mo_sms_after) {
        const uint8_t serving = boot_registration_serving(run->c);
        const SubscriberRegistration cs = boot_registration_subscriber(&run->h.mach.cobba_rf);
        const int wait_mask = cs.wait_mask;
        if (wait_mask != 0 && wait_mask != run->mo_sms.last_wait_mask) {
            provenance_out("[gsm-mo-sms] wait after-lower-bound=%llu step=%llu "
                   "timeline=%u locked=%u frozen=%u serving=%02X "
                   "missing=%s%s%s%s\n",
                   (unsigned long long)run->gsm_mo_sms_after,
                   (unsigned long long)(run->steps + 1), cs.bts_timeline,
                   cs.bts_locked, cs.bts_cfg_frozen, serving,
                   !cs.bts_timeline ? "timeline " : "",
                   !cs.bts_locked ? "locked " : "",
                   !cs.bts_cfg_frozen ? "frozen " : "",
                   (wait_mask & 8) ? "serving" : "");
        }
        run->mo_sms.last_wait_mask = wait_mask;
        /* Auto mode arms (and re-arms: should_arm covers the first
         * arm, should_rearm the post-completion ones) only while the
         * stock composer/editor screen proves the phone is doing SMS.
         * Both adapters accept any RACH and this block pops the shared
         * P1 stream first, so an ungated arm would hijack a voice
         * call's RACH; the gate keeps call-only auto runs on the
         * proven call path untouched. */
        if (wait_mask == 0 &&
            (!run->gsm_mo_sms_auto ||
             ((gsm_mo_auto_arm_should_arm(&run->gsm_mo_sms_auto_policy) ||
               gsm_mo_auto_arm_should_rearm(&run->gsm_mo_sms_auto_policy)) &&
              gsm_mo_sms_editor_gate(&run->h.mach.mad2,
                                     &run->mo_sms.editor_last)))) {
            const MixedMoSmsArmRequest request = {
                .cycle = run->h.mach.mad2.rtc_mono, .step = (uint64_t)run->steps + 1u,
                .state = cs, .serving = serving, .pending = 1u,
            };
            if (run->mixed_mo_sms_domain_owned) {
                if (!run->mixed_mo_sms_arm.pending)
                    run->mixed_mo_sms_arm = request;
            } else {
                boot_trace_mo_sms_arm(run, leg, &request);
            }
        }
    }
    /* The frontend is the sole P1 stream consumer.  The MO-SMS adapter
     * receives immutable records and its poll observes only queue/ledger
     * progress, so physical admission and delivery remain distinct. */
    if ((!run->gsm_mixed_chain_enabled || !run->mixed_mo_sms_domain_owned ||
         run->mixed_mo_sms_complete) &&
        run->gsm_mo_sms_enabled && run->mo_sms.armed &&
        (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mo_sms(leg)) &&
        !run->mo_sms.retired) {
        if (run->mixed_mo_sms_domain_owned && run->mixed_mo_sms_complete)
            (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
        if (!run->mixed_mo_sms_domain_owned)
            boot_trace_mo_sms_events(run);
        if (!run->mo_sms.verdict_done &&
            gsm_mo_sms_adapter_physical_complete(&run->gsm_mo_sms)) {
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
            const int mo_sms_rel_bts_registered =
                gsm_bts_registration_known(&run->registration.radio);
            wait_mask = (!mo_sms_rel_bts_registered ? 1 : 0) |
                (native.valid ? 2 : 0) |
                (native.generation <= run->gsm_mo_sms.native_config_epoch ? 4 : 0) |
                (assignment.valid ? 8 : 0) |
                (sdcch.pending || sdcch.air_pending ? 16 : 0);
            if (!run->mo_sms.release_reported) {
                provenance_out("[gsm-mo-sms] progress physical CP/RP and channel release complete "
                       "state=%s outcome=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X",
                       gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                       run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS
                           ? "success" : "rp-error",
                       run->gsm_mo_sms.assignment_generation,
                       run->gsm_mo_sms.config_epoch,
                       run->gsm_mo_sms.native_config_epoch,
                       (unsigned long long)run->gsm_mo_sms.last_tx_source_sequence,
                       run->gsm_mo_sms.last_tx_provenance);
                boot_trace_mo_sms_diag(&run->gsm_mo_sms);
                provenance_out("\n");
                run->mo_sms.release_reported = 1;
            }
            if (wait_mask != 0 &&
                wait_mask != run->mo_sms.release_wait_mask) {
                provenance_out("[gsm-mo-sms] idle-wait step=%llu serving=%02X "
                       "native=%u/%u assignment=%u/%u/%u sdcch=%u/%u mask=%d\n",
                       (unsigned long long)(run->steps + 1), serving,
                       native.valid, native.generation,
                       assignment.valid, assignment.generation,
                       assignment.config_epoch, sdcch.pending,
                       sdcch.air_pending, wait_mask);
            }
            run->mo_sms.release_wait_mask = wait_mask;
            if (wait_mask == 0) {
                const int outcome_ok =
                    gsm_mo_sms_get_outcome(&run->gsm_mo_sms.sms) ==
                    run->gsm_mo_sms_cfg.outcome;
                const int protocol_ok =
                    run->gsm_mo_sms.state == GSM_MO_SMS_ADAPTER_COMPLETE &&
                    run->gsm_mo_sms.protocol_complete &&
                    gsm_mo_sms_done(&run->gsm_mo_sms.sms);
                provenance_out("[gsm-mo-sms] serving-checkpoint step=%llu "
                       "serving=%02X native=%u/%u "
                       "assignment=%u/%u/%u sdcch=%u/%u\n",
                       (unsigned long long)(run->steps + 1), serving,
                       native.valid, native.generation,
                       assignment.valid, assignment.generation,
                       assignment.config_epoch, sdcch.pending,
                       sdcch.air_pending);
                const int pass = run->mo_sms.payload_checked &&
                    run->mo_sms.payload_ok && outcome_ok && protocol_ok;
                if (run->gsm_mo_sms_auto) {
                    provenance_out("[gsm-mo-sms] auto-cycle result=%s state=%s network=%s "
                           "tuple=%u/%u/%u source_seq=%llu provenance=%02X\n",
                           pass ? "PASS" : "FAIL",
                           gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                           run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS
                               ? "RP-ACK" : "RP-ERROR",
                           run->gsm_mo_sms.assignment_generation,
                           run->gsm_mo_sms.config_epoch,
                           run->gsm_mo_sms.native_config_epoch,
                           (unsigned long long)run->gsm_mo_sms.last_tx_source_sequence,
                           run->gsm_mo_sms.last_tx_provenance);
                    if (!pass) {
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_MO_SMS_AUTO_FAIL,
                            .reason1 = !run->mo_sms.payload_checked || !run->mo_sms.payload_ok ?
                            "submit-fixture-mismatch" : "",
                            .reason2 = !outcome_ok ? " network-outcome-mismatch" :
                            !protocol_ok ? " protocol-completion-mismatch" : "",
                            .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                            .done = &run->mo_sms.verdict_done, .enabled = &run->gsm_mo_sms_enabled });
                    } else {
                        /* A passing auto cycle stays open: observe the
                         * completion, then re-init a fresh adapter and
                         * drop the frontend arm so the editor-gated arm
                         * block re-arms (rearmed() lands there, on the
                         * actual re-arm). */
                        run->mo_sms.verdict_pass = 1;
                        gsm_mo_auto_arm_observe_complete(
                            &run->gsm_mo_sms_auto_policy);
                        if (!gsm_mo_sms_adapter_init_config(
                                &run->gsm_mo_sms, &run->gsm_mo_sms_cfg)) {
                            provenance_verdict_report(&(ProvenanceVerdictEvent){
                                .kind = PROVENANCE_VERDICT_MO_SMS_AUTO_REARM_REJECTED,
                                .done = &run->mo_sms.verdict_done, .enabled = &run->gsm_mo_sms_enabled });
                        } else {
                            run->mo_sms.armed = 0;
                            run->mo_sms.verdict_pass = 0;
                            run->mo_sms.link_reported = 0;
                            run->mo_sms.release_reported = 0;
                            run->mo_sms.payload_checked = 0;
                            run->mo_sms.payload_ok = 0;
                            run->mo_sms.disc_ledger_seen = 0;
                            run->mo_sms.disc_ledger_lost = 0;
                            run->mo_sms.last_wait_mask = -1;
                            run->mo_sms.release_wait_mask = -1;
                            provenance_out("[gsm-mo-sms] auto-cycle re-arm pending "
                                   "completions=%u state=%s\n",
                                   run->gsm_mo_sms_auto_policy.completions,
                                   gsm_mo_sms_adapter_state_name(
                                       run->gsm_mo_sms.state));
                        }
                    }
                } else if (pass) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MO_SMS_PASS,
                        .network = run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS ?
                        "RP-ACK" : "RP-ERROR",
                        .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                        .gen = run->gsm_mo_sms.assignment_generation, .epoch = run->gsm_mo_sms.config_epoch,
                        .native = run->gsm_mo_sms.native_config_epoch,
                        .seq = run->gsm_mo_sms.last_tx_source_sequence, .prov = run->gsm_mo_sms.last_tx_provenance,
                        .pass = &run->mo_sms.verdict_pass, .done = &run->mo_sms.verdict_done });
                } else {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_MO_SMS_FAIL,
                        .reason1 = !run->mo_sms.payload_checked || !run->mo_sms.payload_ok ?
                        "submit-fixture-mismatch" : "",
                        .reason2 = !outcome_ok ? " network-outcome-mismatch" :
                        !protocol_ok ? " protocol-completion-mismatch" : "",
                        .state_name = gsm_mo_sms_adapter_state_name(run->gsm_mo_sms.state),
                        .done = &run->mo_sms.verdict_done });
                }
                /* Auto mode never closes here: a passing cycle re-arms
                 * through the arm block; only knob mode (which alone can
                 * run the loopback/mixed tails below) finalizes. */
                if (run->gsm_sms_loopback_enabled && run->mo_sms.verdict_pass) {
                    CobbaRfContractState loop_cs;
                    cobba_rf_contract_state(&run->registration.radio, &loop_cs);
                    if (!gsm_sms_loopback_commit_mo_idle(
                            &run->gsm_sms_loopback, loop_cs.master_qs,
                            run->gsm_mo_sms.assignment_generation,
                            run->gsm_mo_sms.config_epoch,
                            run->gsm_mo_sms.native_config_epoch)) {
                        provenance_verdict_report(&(ProvenanceVerdictEvent){
                            .kind = PROVENANCE_VERDICT_LOOPBACK_MO_IDLE_COMMIT_REJECTED,
                            .loop_state = gsm_sms_loopback_state_name(run->gsm_sms_loopback.state),
                            .failed = &run->loopback.failed, .done = &run->loopback.verdict_done });
                    } else {
                        run->loopback.mo_p1_sequence =
                            run->gsm_mo_sms.last_sequence;
                        run->loopback.mo_native_sequence =
                            run->gsm_mo_sms.native_last_sequence;
                        run->loopback.mo_source_sequence =
                            run->gsm_mo_sms.last_tx_source_sequence;
                        run->mo_sms.retired = 1;
                        run->mo_sms.armed = 0;
                        provenance_out("[gsm-loopback] MO leg complete master_qs=%llu "
                               "due_qs=%llu tuple=%u/%u/%u p1_floor=%llu "
                               "native_floor=%llu source_floor=%llu state=%s\n",
                               (unsigned long long)loop_cs.master_qs,
                               (unsigned long long)run->gsm_sms_loopback.due_qs,
                               run->gsm_mo_sms.assignment_generation,
                               run->gsm_mo_sms.config_epoch,
                               run->gsm_mo_sms.native_config_epoch,
                               (unsigned long long)
                                   run->loopback.mo_p1_sequence,
                               (unsigned long long)
                                   run->loopback.mo_native_sequence,
                               (unsigned long long)
                                   run->loopback.mo_source_sequence,
                               gsm_sms_loopback_state_name(
                                   run->gsm_sms_loopback.state));
                    }
                } else if (run->gsm_sms_loopback_enabled) {
                    provenance_verdict_report(&(ProvenanceVerdictEvent){
                        .kind = PROVENANCE_VERDICT_LOOPBACK_MO_LEG_VERDICT_FAILED,
                        .failed = &run->loopback.failed, .done = &run->loopback.verdict_done });
                }
            }
        }
    }
}

void boot_trace_sms_loopback_step(BootTraceRun *run)
{
    /* M3 dwell is a real-air interval between two fully released
     * transactions.  Any loss of registered idle during the dwell is a
     * failure; only the exact due boundary transfers P1 ownership to a
     * fresh MT adapter. */
    if (run->gsm_sms_loopback_enabled && !run->loopback.failed &&
        run->gsm_sms_loopback.state == GSM_SMS_LOOPBACK_WAIT_DELAY) {
        CobbaRfContractState loop_cs;
        CobbaRfNativeChannelState native;
        GsmBtsRxAssignment assignment;
        GsmBtsPage page;
        GsmBtsSdcchDl sdcch;
        int idle_mask;
        memset(&native, 0, sizeof native);
        memset(&assignment, 0, sizeof assignment);
        memset(&page, 0, sizeof page);
        memset(&sdcch, 0, sizeof sdcch);
        cobba_rf_contract_state(&run->registration.radio, &loop_cs);
        cobba_rf_native_channel_state(&run->h.mach.cobba_rf.radio, &native);
        (void)cobba_rf_bts_rx_assignment_state(&run->registration.radio, &assignment);
        cobba_rf_sdcch_dl_ledger(&run->registration.radio, &sdcch);
        /* Bit 1 is BTS-visible registration; the MMI serving byte is
         * provenance only. */
        const int loopback_bts_registered =
            gsm_bts_registration_known(&run->registration.radio);
        idle_mask = (!loopback_bts_registered ? 1 : 0) |
            (native.valid ? 2 : 0) | (assignment.valid ? 4 : 0) |
            (sdcch.pending || sdcch.air_pending ? 8 : 0);
        if (idle_mask != 0) {
            provenance_verdict_report(&(ProvenanceVerdictEvent){
                .kind = PROVENANCE_VERDICT_LOOPBACK_DWELL_LEFT_IDLE,
                .master_qs = loop_cs.master_qs, .due_qs = run->gsm_sms_loopback.due_qs,
                .mask = idle_mask,
                .failed = &run->loopback.failed, .done = &run->loopback.verdict_done });
        } else if (gsm_sms_loopback_arm_ready(&run->gsm_sms_loopback,
                                               loop_cs.master_qs)) {
            if (!gsm_sms_loopback_commit_mt_arm(&run->gsm_sms_loopback,
                                                 loop_cs.master_qs)) {
                provenance_verdict_report(&(ProvenanceVerdictEvent){
                    .kind = PROVENANCE_VERDICT_LOOPBACK_MT_ARM_BOUNDARY_REJECTED,
                    .loop_state = gsm_sms_loopback_state_name(run->gsm_sms_loopback.state),
                    .failed = &run->loopback.failed, .done = &run->loopback.verdict_done });
            } else {
                provenance_out("[gsm-loopback] dwell complete master_qs=%llu "
                       "elapsed_qs=%llu frames=%llu state=%s\n",
                       (unsigned long long)loop_cs.master_qs,
                       (unsigned long long)(loop_cs.master_qs -
                           run->gsm_sms_loopback.mo_master_qs),
                       (unsigned long long)
                           run->gsm_sms_loopback.delay_frames,
                       gsm_sms_loopback_state_name(
                           run->gsm_sms_loopback.state));
            }
        }
    }
}
