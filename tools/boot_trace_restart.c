/* Restart the native scenario observers after replacing a machine.
 * Firmware and SIM state stay in the machine. Only host-side observations
 * and pending work from the previous session expire here. */
#include "boot_trace_restart.h"
#include "boot_trace_run.h"

#include <string.h>

bool boot_trace_imsi_valid(const char *imsi)
{
    size_t n;
    if (!imsi) return false;
    n = strlen(imsi);
    if (n < 3u || n > 15u) return false;
    for (size_t i = 0; i < n; ++i)
        if (imsi[i] < '0' || imsi[i] > '9') return false;
    return true;
}

void boot_trace_reset_observers(BootTraceRun *run, unsigned sim_update)
{
    run->mt_call = (BootTraceMtCallState){
        .last_stage = GSM_CALL_IDLE, .last_reason = GSM_CALL_REASON_NONE,
        .last_serving = UINT8_MAX, .last_wait_mask = -1,
    };
    run->mo_call = (BootTraceMoCallState){
        .last_state = GSM_MO_CALL_READY, .last_wait_mask = -1,
    };
    run->loopback = (BootTraceLoopbackState){0};
    run->mo_sms = (BootTraceMoSmsState){
        .last_wait_mask = -1, .release_wait_mask = -1, .editor_last = -1,
    };
    run->mt_sms = (BootTraceMtSmsState){
        .last_wait_mask = -1, .release_wait_mask = -1,
    };
    run->mixed = (BootTraceMixedState){
        .update_floor = sim_update, .update_seen = sim_update,
    };
    run->mt_sms_arm_requested = 0;
    run->mt_sms_arm_req.pending = 0;
    run->mt_sms_native_head = run->mt_sms_native_tail = 0;
    run->mt_sms_native_overflow = 0;
    run->mt_sms_mirror_state = 0;
    run->mt_sms_mirror_complete = 0;
}

bool boot_trace_restart_scenarios(BootTraceRun *run, BootTraceRestart restart)
{
    const bool restored = restart == BOOT_RESTART_SNAPSHOT;
    const char *label = restored ? "snapshot resume" : "GUI warm reboot";
    if (!restored) {
        /* A power or alarm wake continues the same input script. A GUI
         * reset while running retries it. Relative call and SMS events
         * always belong to the newly started mixed chain. */
        provenance_timeline_warm_reset(&run->replay_tl,
            run->gui_restart_replay || run->gsm_mixed_chain_enabled);
        run->gui_restart_replay = false;
    }
    /* A restored replay keeps the configured SIM observation floor.
     * A GUI power cycle starts after the most recent SIM update. */
    boot_trace_reset_observers(run, restored ? run->mixed.update_floor
                                            : machine_sim_update(&run->h.mach)->serial);
    gsm_call_p1_init(&run->gsm_p1, NULL, NULL);
    if (!restored || run->gsm_p1_enabled)
        mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_p1_imsi);
    gsm_mo_call_p1_init(&run->gsm_mo, run->gsm_mo_alert_frames);
    gsm_mo_call_p1_configure_called_number(&run->gsm_mo, run->gsm_mo_called_expected);
    gsm_mo_auto_arm_init(&run->gsm_mo_auto_policy, run->gsm_mo_knobs_present,
                         run->gsm_mo_other_harness, run->gsm_mo_auto_disabled);
    if (run->gsm_mt_sms_enabled) {
        if (!gsm_mt_sms_adapter_init(&run->gsm_mt_sms, &run->gsm_mt_sms_cfg)) {
            provenance_err("[gsm-sms] %s rejected SMS configuration\n", label);
            return false;
        }
        if (!run->gsm_mt_sms_imsi_overridden)
            mad2_sim_current_imsi(&run->h.mach.mad2, run->gsm_mt_sms_imsi);
        if (!boot_trace_imsi_valid(run->gsm_mt_sms_imsi)) {
            provenance_err("[gsm-sms] %s has invalid IMSI '%s'\n",
                    restored ? "restored snapshot" : label, run->gsm_mt_sms_imsi);
            return false;
        }
        provenance_out("[gsm-sms] %s: fresh SMS host state\n", label);
    }
    if (run->gsm_mo_sms_enabled) {
        if (!gsm_mo_sms_adapter_init_config(&run->gsm_mo_sms, &run->gsm_mo_sms_cfg)) {
            provenance_err("[gsm-mo-sms] %s rejected network outcome\n", label);
            return false;
        }
        gsm_mo_auto_arm_init(&run->gsm_mo_sms_auto_policy,
                             run->gsm_mo_knobs_present,
                             run->gsm_mo_other_harness,
                             run->gsm_mo_auto_disabled);
        provenance_out("[gsm-mo-sms] %s: fresh MO-SMS host state\n", label);
    }
    if (run->gsm_sms_loopback_enabled) {
        if (!gsm_sms_loopback_init(&run->gsm_sms_loopback, run->gsm_sms_loopback_delay_frames)) {
            provenance_err("[gsm-loopback] %s rejected coordinator configuration\n", label);
            return false;
        }
        provenance_out("[gsm-loopback] %s: fresh coordinator state\n", label);
    }
    if (restored && run->gsm_p1_enabled)
        provenance_out("[gsm-call] snapshot resume: fresh P1 host state\n");
    if (restored && run->gsm_mo_enabled)
        provenance_out("[gsm-mo] snapshot resume: fresh MO host state\n");
    return true;
}
