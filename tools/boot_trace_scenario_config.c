/* Native scenario admission. Resolve the legacy stream owners before
 * starting the default headless peer or arming automatic replies. */
#include "boot_trace_scenarios.h"
#include "boot_trace_link.h"
#include "cosim_console.h"
#include "host/audio.h"
#include "models/model.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int gsm_mt_sms_parse_scts(const char *text, uint8_t out[7]) {
    const char *p = text;
    if (!p || !out || !*p) return 0;
    for (unsigned i = 0; i < 7u; ++i) {
        char *end = NULL;
        unsigned long v;
        while (*p && isspace((unsigned char)*p)) ++p;
        errno = 0;
        /* Accept the normal decimal form (including leading zeroes) and an
         * explicit 0x-prefixed hexadecimal form; bare 08 must not be treated
         * as a truncated octal value. */
        v = strtoul(p, &end,
                    (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) ? 16 : 10);
        if (end == p || errno == ERANGE || v > 255u) return 0;
        out[i] = (uint8_t)v;
        p = end;
        if (i != 6u) {
            while (*p && isspace((unsigned char)*p)) ++p;
            if (*p != ',' && *p != ':') return 0;
            ++p;
        }
    }
    while (*p && isspace((unsigned char)*p)) ++p;
    return *p == '\0';
}

static bool configure_calls(BootTraceRun *run, const BootTraceConfig *cfg,
                            const BootTraceCalls *calls)
{
    run->gsm_mixed_chain_enabled = calls->mixed;
    gsm_mixed_chain_init(&run->gsm_mixed_chain);
    if (run->gsm_mixed_chain_enabled) {
        if (!gsm_mixed_chain_start(&run->gsm_mixed_chain)) {
            provenance_err("[gsm-mixed] coordinator start rejected\n");
            return false;
        }
        /* Handoffs require MCU-consumed D2M sequence and TCH epoch evidence. */
        observation_request_declare(&run->obs_req, OBS_FEATURE_NATIVE_JOIN);
        provenance_out("[gsm-mixed] sequence: mt-call-1 -> mo-call-1 -> mo-sms-1 -> "
               "mt-sms-1\n");
    }
    run->h.mach.native_d2m.poll_enabled =
        observation_wants(&run->obs_req, OBS_FEATURE_NATIVE_JOIN);
    boot_trace_reset_observers(run, 0);
    run->gsm_p1.rf = &run->h.mach.cobba_rf;
    memset(run->gsm_p1_imsi, 0, sizeof run->gsm_p1_imsi);
    run->gsm_p1_enabled = calls->p1.enabled;
    run->gsm_p1_target = calls->p1.count;
    run->gsm_p1_after = calls->p1.after;
    run->gsm_p1_rearm_idle_steps = calls->p1.rearm_steps;
    gsm_call_p1_init(&run->gsm_p1, NULL, NULL);
    if (run->gsm_p1_enabled) {
        const char *ei = cfg->gsm_call_imsi;
        if (ei && *ei) snprintf(run->gsm_p1_imsi, sizeof run->gsm_p1_imsi, "%s", ei);
        else mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_p1_imsi);
        provenance_out("[gsm-call] opt-in enabled count=%u after-lower-bound=%llu "
               "rearm-idle-steps=%llu imsi=%s "
               "(registration gate: mmi_serving_state==registered)\n",
               run->gsm_p1_target, (unsigned long long)run->gsm_p1_after,
               (unsigned long long)run->gsm_p1_rearm_idle_steps, run->gsm_p1_imsi);
    }
    /* GSM_CALL_MO is a network-side peer for a call originated entirely by
     * the stock keypad/UI/MM/CC path.  All environment reads are cached here;
     * the post-slice service below consumes only physical COBBA/native
     * ledgers and never polls host configuration in the hot path. */
    run->gsm_mo.rf = &run->h.mach.cobba_rf;
    /* Expected SETUP digits.  Single source of truth: the REPLAY is the
     * fixture — the digits it dials before the first originate key become
     * the expected number (derived after replay parse below; "c" resets
     * the dial buffer exactly like the MMI).  The 12345 default keeps the
     * stock fixture when MO runs without a replay.  Deliberately NOT an
     * env knob: DEBT-FRONTEND-001 forbids new environment parsing in
     * frontends. */
    strcpy(run->gsm_mo_called_expected_buf, GSM_MO_CALL_DEFAULT_CALLED_NUMBER);
    run->gsm_mo_called_expected = run->gsm_mo_called_expected_buf;
    run->gsm_mo_enabled = calls->mo.enabled;
    /* Let the handset hang up, including in mixed chains. The 5110 can
     * opt into network clearance when its MMI stays in standby. */
    run->gsm_mo_network_clear = calls->network_clear;
    run->gsm_mo_after = calls->mo.after;
    run->gsm_mo_alert_frames = calls->alert_frames;
    run->gsm_mo_target = calls->mo.count;
    run->gsm_mo_rearm_idle_steps = calls->mo.rearm_steps;
    gsm_mo_call_p1_init(&run->gsm_mo, run->gsm_mo_alert_frames);
    if (run->gsm_mo_enabled &&
        !gsm_mo_call_p1_configure_called_number(&run->gsm_mo,
                                                run->gsm_mo_called_expected)) {
        provenance_err("[gsm-mo] internal: stock called-number default rejected\n");
        return false;
    }
    if (!run->gsm_mixed_chain_enabled && run->gsm_mo_enabled && run->gsm_p1_enabled) {
        provenance_err("[gsm-mo] GSM_CALL_MO and GSM_CALL_P1 are mutually exclusive\n");
        return false;
    }
    return true;
}

static bool configure_sms_loopback(BootTraceRun *run, const BootTraceConfig *cfg)
{
    /* GSM_SMS_LOOPBACK composes the proven MO and MT physical peers without
     * allowing concurrent P1 consumption.  The delay is BTS air time: the
     * 1020-frame default is twenty 51-frame multiframes (4.7088 seconds).
     * Cache both knobs outside the hot loop. */
    const char *gsm_sms_loopback_env = cfg->gsm_sms_loopback;
    const char *gsm_sms_loopback_delay_env =
        cfg->gsm_sms_loopback_delay_frames;
    run->gsm_sms_loopback_enabled = !run->gsm_live_peer_enabled &&
        gsm_sms_loopback_env && atoi(gsm_sms_loopback_env) == 1;
    run->gsm_sms_loopback_delay_frames =
        gsm_sms_loopback_delay_env && *gsm_sms_loopback_delay_env
            ? strtoull(gsm_sms_loopback_delay_env, NULL, 0) : 1020u;
    memset(&run->gsm_sms_loopback, 0, sizeof run->gsm_sms_loopback);
    if (run->gsm_sms_loopback_enabled &&
        (run->gsm_sms_loopback_delay_frames < 650u ||
         run->gsm_sms_loopback_delay_frames > 1084u ||
         !gsm_sms_loopback_init(&run->gsm_sms_loopback,
                                run->gsm_sms_loopback_delay_frames))) {
        provenance_err("[gsm-loopback] delay must be 650..1084 GSM frames (3..5 seconds)\n");
        return false;
    }
    if (!run->gsm_sms_loopback_enabled && gsm_sms_loopback_delay_env &&
        *gsm_sms_loopback_delay_env) {
        provenance_err("[gsm-loopback] GSM_SMS_LOOPBACK_DELAY_FRAMES requires GSM_SMS_LOOPBACK=1\n");
        return false;
    }
    return true;
}

static bool configure_mo_sms(BootTraceRun *run, const BootTraceConfig *cfg)
{
    /* GSM_MO_SMS is the network peer for a submission originated by the
     * unmodified stock composer.  Configuration selects only the network
     * outcome; recipient, text, SMSC, UI verdict and SIM writes remain
     * firmware-owned observations.  Cache every knob here, outside the hot
     * event loop. */
    run->gsm_mo_sms.rf = &run->h.mach.cobba_rf;
    const char *gsm_mo_sms_env = cfg->gsm_mo_sms;
    const char *gsm_mo_sms_after_env = cfg->gsm_mo_sms_after;
    const char *gsm_mo_sms_result_env = cfg->gsm_mo_sms_result;
    const char *gsm_mo_sms_error_env = cfg->gsm_mo_sms_rp_error;
    const char *gsm_mo_sms_cause_env = cfg->gsm_mo_sms_rp_cause;
    const char *entry = cfg->gsm_mo_sms_entry;
    bool t9 = run->prof == model_by_name("3310") || run->prof == model_by_name("3315");
    if (entry && *entry) {
        if (!strcmp(entry, "t9"))
            t9 = true;
        else if (!strcmp(entry, "multitap"))
            t9 = false;
        else {
            provenance_err("[gsm-mo-sms] GSM_MO_SMS_ENTRY expects t9 or multitap\n");
            return false;
        }
    }
    run->gsm_mo_sms_fixture_text = t9 ? "Hello" : "HELLO";
    run->gsm_mo_sms_after = gsm_mo_sms_after_env && *gsm_mo_sms_after_env
        ? strtoull(gsm_mo_sms_after_env, NULL, 0) : 0u;
    run->gsm_mo_sms_enabled = !run->gsm_live_peer_enabled &&
        (run->gsm_mixed_chain_enabled || run->gsm_sms_loopback_enabled ||
         (gsm_mo_sms_env && atoi(gsm_mo_sms_env) == 1));
    memset(&run->gsm_mo_sms_cfg, 0, sizeof run->gsm_mo_sms_cfg);
    run->gsm_mo_sms_cfg.outcome = GSM_MO_SMS_OUTCOME_SUCCESS;
    if (run->gsm_mo_sms_enabled) {
        int select_error = gsm_mo_sms_error_env &&
            atoi(gsm_mo_sms_error_env) == 1;
        if (gsm_mo_sms_result_env && *gsm_mo_sms_result_env) {
            if (!strcmp(gsm_mo_sms_result_env, "success")) {
                if (select_error) {
                    provenance_err("[gsm-mo-sms] conflicting success/RP-error outcome knobs\n");
                    return false;
                }
            } else if (!strcmp(gsm_mo_sms_result_env, "rp-error") ||
                       !strcmp(gsm_mo_sms_result_env, "error")) {
                select_error = 1;
            } else {
                provenance_err("[gsm-mo-sms] GSM_MO_SMS_RESULT must be success or rp-error\n");
                return false;
            }
        }
        if (select_error) {
            unsigned long cause = 21u;
            if (gsm_mo_sms_cause_env && *gsm_mo_sms_cause_env) {
                char *end = NULL;
                errno = 0;
                cause = strtoul(gsm_mo_sms_cause_env, &end, 0);
                if (errno == ERANGE || !end || end == gsm_mo_sms_cause_env ||
                    *end != '\0' || cause > 127u) {
                    provenance_err("[gsm-mo-sms] GSM_MO_SMS_RP_CAUSE must be a seven-bit RP cause (0..127)\n");
                    return false;
                }
            }
            run->gsm_mo_sms_cfg.outcome = GSM_MO_SMS_OUTCOME_RP_ERROR;
            run->gsm_mo_sms_cfg.rp_error_cause = (uint8_t)cause;
        } else if (gsm_mo_sms_cause_env && *gsm_mo_sms_cause_env) {
            provenance_err("[gsm-mo-sms] GSM_MO_SMS_RP_CAUSE requires an RP-error outcome\n");
            return false;
        }
        if (run->gsm_sms_loopback_enabled &&
            run->gsm_mo_sms_cfg.outcome != GSM_MO_SMS_OUTCOME_SUCCESS) {
            provenance_err("[gsm-loopback] the MO leg requires network RP-ACK success\n");
            return false;
        }
        if (!run->gsm_mixed_chain_enabled && (run->gsm_p1_enabled || run->gsm_mo_enabled)) {
            provenance_err("[gsm-mo-sms] GSM_MO_SMS is mutually exclusive with GSM_CALL_P1/GSM_CALL_MO\n");
            return false;
        }
        if (!gsm_mo_sms_adapter_init_config(&run->gsm_mo_sms, &run->gsm_mo_sms_cfg)) {
            provenance_err("[gsm-mo-sms] network outcome configuration rejected\n");
            return false;
        }
        provenance_out("[gsm-mo-sms] opt-in enabled after-lower-bound=%llu outcome=%s cause=%02X "
               "fixture=stock-UI/12345/%s/SMSC:+1234567890 "
               "(registration gate: mmi_serving_state==registered)\n",
               (unsigned long long)run->gsm_mo_sms_after,
               run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS
                   ? "success" : "rp-error",
               run->gsm_mo_sms_cfg.rp_error_cause, run->gsm_mo_sms_fixture_text);
        if (run->gsm_sms_loopback_enabled)
            provenance_out("[gsm-loopback] opt-in delay_frames=%llu delay_qs=%llu "
                   "fixture=self:12345/HELLO state=%s\n",
                   (unsigned long long)run->gsm_sms_loopback.delay_frames,
                   (unsigned long long)run->gsm_sms_loopback.delay_qs,
                   gsm_sms_loopback_state_name(run->gsm_sms_loopback.state));
    } else {
        memset(&run->gsm_mo_sms, 0, sizeof run->gsm_mo_sms);
    }
if (run->gsm_mixed_chain_enabled)
        run->mixed.update_floor = run->mixed.update_seen = machine_sim_update(&run->h.mach)->serial;
    return true;
}

static bool configure_mt_sms(BootTraceRun *run, const BootTraceConfig *cfg)
{
    /* GSM_MT_SMS is a physical, event-fed MT-SMS prelude.  Keep every
     * configuration read at setup time: the ARM/RF hot path must only consume
     * immutable adapter state and the one shared P1 stream.  The mode is
     * mutually exclusive with both call harnesses because each owns the same
     * handset P1 transaction. */
    run->gsm_mt_sms.rf = &run->h.mach.cobba_rf;
    memset(run->gsm_mt_sms_imsi, 0, sizeof run->gsm_mt_sms_imsi);
    memset(run->gsm_mt_sms_from, 0, sizeof run->gsm_mt_sms_from);
    memset(run->gsm_mt_sms_smsc, 0, sizeof run->gsm_mt_sms_smsc);
    run->gsm_mt_sms_after = 0u;
    run->gsm_mt_sms_enabled = 0;
    const char *gsm_mt_sms_env = cfg->gsm_mt_sms;
    const char *gsm_mt_sms_from_env = cfg->gsm_mt_sms_from;
    const char *gsm_mt_sms_smsc_env = cfg->gsm_mt_sms_smsc;
    const char *gsm_mt_sms_ti_env = cfg->gsm_mt_sms_ti;
    const char *gsm_mt_sms_mr_env = cfg->gsm_mt_sms_mr;
    const char *gsm_mt_sms_scts_env = cfg->gsm_mt_sms_scts;
    const char *gsm_mt_sms_text_env = cfg->gsm_mt_sms_text;
    const char *gsm_mt_sms_imsi_env = cfg->gsm_mt_sms_imsi;
    const char *gsm_mt_sms_after_env = cfg->gsm_mt_sms_after;
    const char *gsm_mt_sms_cp_iei_env = cfg->gsm_mt_sms_cp_iei;
    run->gsm_mt_sms_imsi_overridden = gsm_mt_sms_imsi_env && *gsm_mt_sms_imsi_env;
    if (!run->gsm_live_peer_enabled &&
        (run->gsm_mixed_chain_enabled || run->gsm_sms_loopback_enabled ||
         (gsm_mt_sms_env && atoi(gsm_mt_sms_env) == 1)))
        run->gsm_mt_sms_enabled = 1;
    if (!run->gsm_mixed_chain_enabled && run->gsm_mt_sms_enabled &&
        (run->gsm_p1_enabled || run->gsm_mo_enabled ||
         (run->gsm_mo_sms_enabled && !run->gsm_sms_loopback_enabled))) {
        provenance_err("[gsm-sms] GSM_MT_SMS is mutually exclusive with call/MO-SMS harnesses\n");
        return false;
    }
    memset(&run->gsm_mt_sms_cfg, 0, sizeof run->gsm_mt_sms_cfg);
    snprintf(run->gsm_mt_sms_from, sizeof run->gsm_mt_sms_from, "%s",
             gsm_mt_sms_from_env && *gsm_mt_sms_from_env ? gsm_mt_sms_from_env : "12345");
    snprintf(run->gsm_mt_sms_smsc, sizeof run->gsm_mt_sms_smsc, "%s",
             gsm_mt_sms_smsc_env && *gsm_mt_sms_smsc_env ? gsm_mt_sms_smsc_env : "98765");
    run->gsm_mt_sms_cfg.originator.digits = run->gsm_mt_sms_from;
    run->gsm_mt_sms_cfg.smsc.digits = run->gsm_mt_sms_smsc;
    run->gsm_mt_sms_cfg.cp_ti = gsm_mt_sms_ti_env && *gsm_mt_sms_ti_env
        ? (uint8_t)(strtoul(gsm_mt_sms_ti_env, NULL, 0) & 7u) : 0u;
    /* The physical NSE-1 peer passes the compact CP envelope to its RP parser.
     * Keep the normative IEI-bearing form as an explicit standards A/B. */
    run->gsm_mt_sms_cfg.cp_data_normative_iei =
        gsm_mt_sms_cp_iei_env && atoi(gsm_mt_sms_cp_iei_env) == 1;
    run->gsm_mt_sms_cfg.rp_mr = gsm_mt_sms_mr_env && *gsm_mt_sms_mr_env
        ? (uint8_t)strtoul(gsm_mt_sms_mr_env, NULL, 0) : 0x5Au;
    {
        static const uint8_t default_scts[7] =
            { 0x52u, 0x80u, 0x21u, 0x21u, 0x30u, 0x00u, 0x00u };
        memcpy(run->gsm_mt_sms_cfg.scts, default_scts, sizeof default_scts);
        if (gsm_mt_sms_scts_env &&
            !gsm_mt_sms_parse_scts(gsm_mt_sms_scts_env, run->gsm_mt_sms_cfg.scts)) {
            provenance_err("[gsm-sms] GSM_MT_SMS_SCTS requires exactly seven octets (0..255)\n");
            if (run->gsm_mt_sms_enabled) return false;
        }
    }
    {
        const char *text = gsm_mt_sms_text_env;
        if (!text || !*text) text = "HELLO";
        size_t n = strlen(text);
        if (n > sizeof run->gsm_mt_sms_ud) n = sizeof run->gsm_mt_sms_ud;
        for (size_t i = 0; i < n; ++i)
            run->gsm_mt_sms_ud[i] = (uint8_t)text[i] & 0x7Fu;
        run->gsm_mt_sms_cfg.septets = run->gsm_mt_sms_ud;
        run->gsm_mt_sms_cfg.septet_count = n;
    }
    if (run->gsm_mt_sms_enabled) {
        const char *ei = gsm_mt_sms_imsi_env;
        if (ei && *ei) snprintf(run->gsm_mt_sms_imsi, sizeof run->gsm_mt_sms_imsi, "%s", ei);
        else mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_mt_sms_imsi);
        run->gsm_mt_sms_after = gsm_mt_sms_after_env && *gsm_mt_sms_after_env
            ? strtoull(gsm_mt_sms_after_env, NULL, 0) : 0u;
        if (run->gsm_sms_loopback_enabled && gsm_mt_sms_after_env &&
            *gsm_mt_sms_after_env) {
            provenance_err("[gsm-loopback] MT arming is owned by the air-time delay; remove GSM_MT_SMS_AFTER\n");
            return false;
        }
        if (!boot_trace_imsi_valid(run->gsm_mt_sms_imsi)) {
            provenance_err("[gsm-sms] invalid IMSI '%s'\n", run->gsm_mt_sms_imsi);
            return false;
        }
        if (!gsm_mt_sms_adapter_init(&run->gsm_mt_sms, &run->gsm_mt_sms_cfg)) {
            provenance_err("[gsm-sms] configuration rejected (from=%s smsc=%s text-len=%zu)\n",
                    run->gsm_mt_sms_from, run->gsm_mt_sms_smsc, run->gsm_mt_sms_cfg.septet_count);
            return false;
        } else {
            if (run->gsm_sms_loopback_enabled &&
                (strcmp(run->gsm_mt_sms_from, "12345") != 0 ||
                 run->gsm_mt_sms_cfg.septet_count != 5u ||
                 memcmp(run->gsm_mt_sms_ud, "HELLO", 5u) != 0)) {
                provenance_err("[gsm-loopback] MT leg must deliver HELLO from fixture number 12345\n");
                return false;
            }
            provenance_out("[gsm-sms] opt-in enabled after-lower-bound=%llu imsi=%s from=%s smsc=%s "
                   "text-len=%zu ti=%u mr=%u cp-envelope=%s "
                   "(registration gate: mmi_serving_state==registered)\n",
                   (unsigned long long)run->gsm_mt_sms_after, run->gsm_mt_sms_imsi,
                   run->gsm_mt_sms_from, run->gsm_mt_sms_smsc,
                   run->gsm_mt_sms_cfg.septet_count, run->gsm_mt_sms_cfg.cp_ti,
                   run->gsm_mt_sms_cfg.rp_mr,
                   run->gsm_mt_sms_cfg.cp_data_normative_iei ? "normative-iei" : "compact");
        }
    } else {
        memset(&run->gsm_mt_sms, 0, sizeof run->gsm_mt_sms);
    }
    return true;
}

static bool configure_peer(BootTraceRun *run, CosimConsole *console,
                           const BootTraceCalls *calls, int gsm_live_peer_override,
                           const char *gsm_live_peer_script_path)
{
    /* Give both observation streams to the native peer when no legacy
     * headless scenario claimed them. GUI selection was resolved above. */
    if (!run->gsm_live_peer_enabled &&
        !run->gsm_mixed_chain_enabled && !run->gsm_p1_enabled &&
        !run->gsm_mo_enabled && !run->gsm_sms_loopback_enabled &&
        !run->gsm_mo_sms_enabled && !run->gsm_mt_sms_enabled &&
        gsm_live_peer_override != 0)
        run->gsm_live_peer_enabled = 1;
    if (run->gsm_live_peer_enabled) {
        run->gsm_live_peer_cfg.mo_call_alert_dwell_frames = calls->peer_alert_frames;
        if (!boot_trace_peer_connect(run, console, false, "initialization")) {
            return false;
        }
        provenance_out("[gsm-live-peer] native peer armed imsi=%s smsc=%s\n",
               run->gsm_live_peer_imsi, run->gsm_live_peer_smsc);
    }
    if (gsm_live_peer_script_path && *gsm_live_peer_script_path) {
        if (!run->gsm_live_peer_enabled || !run->gsm_live_peer_initialized) {
            provenance_err("[gsm-live-script] requires the native live peer and "
                    "cannot share P1/native ownership with a legacy scenario\n");
            return false;
        }
        if (!gsm_live_peer_script_load(&run->gsm_live_peer_script,
                                              gsm_live_peer_script_path))
            return false;
        provenance_out("[gsm-live-script] loaded %u action(s) from %s "
               "(cycle-ordered; cycle=rtc_mono)\n",
               gsm_live_peer_script_count(&run->gsm_live_peer_script), gsm_live_peer_script_path);
    }
    return true;
}

static bool configure_auto_arm(BootTraceRun *run, const BootTraceConfig *cfg,
                               const BootTraceCalls *calls)
{
    /* Explicit call or SMS settings take priority over automatic
     * admission, including settings that disable an adapter. */
    run->gsm_mo_knobs_present = calls->mo_options ||
        cfg->gsm_mo_sms || cfg->gsm_mo_sms_after || cfg->gsm_mo_sms_result ||
        cfg->gsm_mo_sms_rp_error || cfg->gsm_mo_sms_rp_cause;
    run->gsm_mo_other_harness =
        run->gsm_live_peer_enabled || run->gsm_mixed_chain_enabled ||
        run->gsm_p1_enabled || run->gsm_sms_loopback_enabled ||
        run->gsm_mo_sms_enabled || run->gsm_mt_sms_enabled;
    /* GSM_MO_AUTO=0 forces manual operation. Explicit options always take precedence. */
    run->gsm_mo_auto_disabled = gsm_mo_auto_parse_override(cfg->gsm_mo_auto);
    gsm_mo_auto_arm_init(&run->gsm_mo_auto_policy, run->gsm_mo_knobs_present,
                         run->gsm_mo_other_harness, run->gsm_mo_auto_disabled);
    /* The SMS adapter owns a separate policy instance (separate
     * arm/complete/rearm state from the call adapter) fed by the same
     * once-computed signals. */
    gsm_mo_auto_arm_init(&run->gsm_mo_sms_auto_policy, run->gsm_mo_knobs_present,
                         run->gsm_mo_other_harness, run->gsm_mo_auto_disabled);
    run->gsm_mo_auto = gsm_mo_auto_arm_mode(&run->gsm_mo_auto_policy);
    run->gsm_mo_sms_auto = gsm_mo_auto_arm_mode(&run->gsm_mo_sms_auto_policy);
    /* Log the mode decision once: both instances share the inputs, so one
     * line covers both.  When several off-signals apply, the explicit
     * override is reported first, then knobs, then another harness. */
    provenance_out("[gsm-mo] auto-arm mode=%s signal=%s\n",
           run->gsm_mo_auto ? "on" : "off",
           run->gsm_mo_auto ? "none" :
           run->gsm_mo_auto_disabled ? "override" :
           run->gsm_mo_knobs_present ? "knobs" : "other-harness");
    if (run->gsm_mo_auto) {
        run->gsm_mo_enabled = 1;
        /* Same deterministic dwell as the COUNT>1 knob default: an
         * immediate re-arm races the previous tail. */
        run->gsm_mo_rearm_idle_steps = BOOT_TRACE_CALL_DWELL_STEPS;
        if (!gsm_mo_call_p1_configure_called_number(&run->gsm_mo,
                                                    run->gsm_mo_called_expected)) {
            provenance_err("[gsm-mo] internal: stock called-number default rejected\n");
            return false;
        }
        provenance_out("[gsm-mo] auto-arm engaged (no MO* knobs; re-arm after every MO)\n");
    }
    if (run->gsm_mo_sms_auto) {
        /* Same stock defaults as the knob path with GSM_MO_SMS=1 and no
         * outcome knobs (SUCCESS, cause 00, no after bound).  The adapter
         * was zeroed by the disabled path above, so rebind the owned RF
         * instance before init.  The arm stays editor-gated below: an
         * ungated arm would hijack a voice-call RACH. */
        run->gsm_mo_sms_enabled = 1;
        run->gsm_mo_sms.rf = &run->h.mach.cobba_rf;
        if (!gsm_mo_sms_adapter_init_config(&run->gsm_mo_sms, &run->gsm_mo_sms_cfg)) {
            provenance_err("[gsm-mo-sms] internal: stock network outcome rejected\n");
            return false;
        }
        provenance_out("[gsm-mo-sms] auto-arm engaged (no MO* knobs; editor-gated; "
               "re-arm after every MO-SMS)\n");
        provenance_out("[gsm-mo-sms] opt-in enabled after-lower-bound=%llu outcome=%s cause=%02X "
               "fixture=stock-UI/12345/%s/SMSC:+1234567890 "
               "(registration gate: mmi_serving_state==registered)\n",
               (unsigned long long)run->gsm_mo_sms_after,
               run->gsm_mo_sms_cfg.outcome == GSM_MO_SMS_OUTCOME_SUCCESS
                   ? "success" : "rp-error",
               run->gsm_mo_sms_cfg.rp_error_cause, run->gsm_mo_sms_fixture_text);
    }
    if (run->gsm_mo_network_clear && !run->gsm_mo_enabled) {
        provenance_err("[gsm-mo] GSM_CALL_MO_NETWORK_CLEAR requires GSM_CALL_MO=1\n");
        run->gsm_mo_network_clear = 0;
    } else if (run->gsm_mo_network_clear) {
        provenance_out("[gsm-mo] network-clear enabled (ACTIVE -> physical RELEASED/idle checkpoint)\n");
    }
    return true;
}

bool boot_trace_scenarios_configure(BootTraceRun *run, const BootTraceConfig *cfg,
                                    CosimConsole *console)
{
#ifdef DCT3_SDL
    const int gsm_live_peer_gui_enabled = run->gui_on != 0;
#else
    const int gsm_live_peer_gui_enabled = 0;
#endif
    /* SDL defaults to the live peer. A headless run can claim the
     * event streams for a scripted scenario before that default. */
    const int gsm_live_peer_override = gsm_live_peer_script_env_peer_override();
    run->gsm_live_peer_enabled = gsm_live_peer_override >= 0
        ? gsm_live_peer_override : gsm_live_peer_gui_enabled;
    memset(run->gsm_live_peer_imsi, 0, sizeof run->gsm_live_peer_imsi);
    memset(run->gsm_live_peer_smsc, 0, sizeof run->gsm_live_peer_smsc);
    run->gsm_live_peer_initialized = 0;
    const char *gsm_live_peer_script_path = gsm_live_peer_script_env_path();
    memset(&run->gsm_live_peer_ports, 0, sizeof run->gsm_live_peer_ports);
    memset(&run->gsm_live_peer_cfg, 0, sizeof run->gsm_live_peer_cfg);
    gsm_live_peer_script_init(&run->gsm_live_peer_script);
    run->snapshot_in_path = cfg->snapshot_in;
    if (!sim_host_start(&run->sim_host, &run->h.mach, cfg->sim_profile, cfg->sim_in,
                        cfg->sim_out, cfg->sim_events, run->snapshot_in_path)) {
        return false;
    }
#ifdef DCT3_NME3
    const SimHandsetConfig handset = {
        .profile = cfg->hs_sim_profile, .input = cfg->hs_sim_in, .output = cfg->hs_sim_out,
        .pin_enabled = cfg->hs_simpinon, .pin = cfg->hs_simpin, .puk = cfg->hs_simpuk,
    };
    if (!sim_host_handset_start(&run->sim_host, &run->h.mach, &handset, run->snapshot_in_path))
        return false;
#endif
    const BootTraceCalls calls = boot_trace_config_calls(
        cfg, run->gsm_live_peer_enabled,
        gsm_live_peer_gui_enabled && run->prof == model_by_name("3310"));
    return configure_calls(run, cfg, &calls) &&
           configure_sms_loopback(run, cfg) &&
           configure_mo_sms(run, cfg) &&
           configure_mt_sms(run, cfg) &&
           configure_peer(run, console, &calls, gsm_live_peer_override,
                          gsm_live_peer_script_path) &&
           configure_auto_arm(run, cfg, &calls);
}

int boot_trace_prepare_replay(BootTraceRun *run, const BootTraceConfig *cfg)
{
    run->prov_cfg = (ProvenanceConfig){
        cfg->replay, cfg->replayshot != NULL, cfg->replaydur,
        cfg->replay_at, cfg->replay_after, cfg->replay_runs, cfg->replay_outdir
    };
    run->replay_tl = (ProvenanceTimeline) {0};
    {
        /* Explicit KEYPRESSDUR, REPLAYDUR and per-key holds take precedence. */
        const uint64_t hold = cfg->keypressdur ? run->inputs.hold :
                              mu4_native_replay_hold(run->mu4, run->inputs.hold);
        int tl_rc = provenance_timeline_parse(&run->replay_tl, run->h.mach.mad2.model,
                                              run->gsm_mixed_chain_enabled,
                                              hold, emu_keyline,
                                              &run->prov_cfg);
        if (tl_rc)
            return tl_rc;
    }
    run->replay_gates = (ProvenanceTimelineGates) {
        &run->mixed.mo_sms_home_origin_seen,
        &run->mixed.mo_sms_c_exit_count,
        &run->mixed.mo2_c_exit_count,
        &run->mixed.mo_editor_seen,
        &run->mixed.mo2_home_seen,
        &run->mixed.mo_sms_clean_start,
    };

    /* The explicit keypad call scenario checks the first replayed number.
     * The live peer learns the destination from the received SETUP, including
     * when the handset originates from a saved contact or voice tag. */
    if (run->gsm_mo_enabled && run->replay_tl.evts && run->replay_tl.n > 0) {
        char dialed[21];
        size_t dialed_len = 0;
        int have_snapshot = 0;
        for (int e = 0; e < run->replay_tl.n; ++e) {
            const char *nm = run->replay_tl.evts[e].name;
            if (!strcmp(nm, "send") || !strcmp(nm, "menu") ||
                !strcmp(nm, "soft1")) {
                if (dialed_len > 0 && !have_snapshot) {
                    dialed[dialed_len] = '\0';
                    have_snapshot = 1;
                    /* First snapshot wins: later legs (SMS multitap and
                     * recipient digits share the same key names) must not
                     * overwrite the dialed-number buffer. */
                    break;
                }
                dialed_len = 0;
                continue;
            }
            if (!strcmp(nm, "c")) {
                dialed_len = 0;
                continue;
            }
            if (nm[0] >= '0' && nm[0] <= '9' && nm[1] == '\0' &&
                dialed_len < 20)
                dialed[dialed_len++] = nm[0];
        }
        if (!have_snapshot && dialed_len > 0) {
            dialed[dialed_len] = '\0';
            have_snapshot = 1;
        }
        if (have_snapshot) {
            strcpy(run->gsm_mo_called_expected_buf, dialed);
            if (!gsm_mo_call_p1_configure_called_number(
                    &run->gsm_mo, run->gsm_mo_called_expected_buf)) {
                provenance_err("[gsm-mo] internal: replay-derived digits rejected\n");
                return 2;
            }
            provenance_out("[gsm-mo] expected digits derived from replay: %s\n",
                   dialed);
        }
    }
    if (run->gsm_mo_enabled) {
        provenance_out("[gsm-mo] opt-in enabled count=%u after-lower-bound=%llu "
               "alert-dwell-frames=%u rearm-idle-steps=%llu called=%s "
               "(stock keypad/UI origin required)\n",
               run->gsm_mo_target,
               (unsigned long long)run->gsm_mo_after, run->gsm_mo_alert_frames,
               (unsigned long long)run->gsm_mo_rearm_idle_steps,
               run->gsm_mo_called_expected);
    }
    return 0;
}
