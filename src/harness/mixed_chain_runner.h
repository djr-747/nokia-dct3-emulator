// Mixed-chain scenario runner (Phase-2 L): per-step SIM-persistence
// evidence, LCD UI evidence, and the centralized ownership handoff.
// Moved verbatim from tools/boot_trace.c; the tool populates
// the runner context from its own run state (this TU never includes
// a tools/ header and never reads env).
#ifndef DCT3_HARNESS_MIXED_CHAIN_RUNNER_H
#define DCT3_HARNESS_MIXED_CHAIN_RUNNER_H

#include <stdint.h>

#include "core/dct3_core.h"
#include "harness/mixed_chain.h"
#include "harness/scenarios/gsm_call_adapter.h"
#include "harness/scenarios/gsm_mo_call_adapter.h"
#include "harness/scenarios/gsm_mo_sms_adapter.h"
#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"

/* Runner context: every run-state field the moved step block
 * touches.  Structs/machines are caller-owned pointers; read/write
 * scalars are caller-owned pointers (same names as the run fields);
 * steps/chain_enabled/serving_value are read-only copies; serving_read
 * and pcm_activity are frontend-owned callbacks (SDL overlay hook). */
typedef struct GsmMixedRunnerCtx {
    int chain_enabled;
    GsmMixedChain *gsm_mixed_chain;
    GsmCallP1Adapter *gsm_p1;
    GsmMoCallP1Adapter *gsm_mo;
    GsmMtSmsAdapter *gsm_mt_sms;
    const GsmMtSmsConfig *gsm_mt_sms_cfg;
    GsmMoSmsAdapter *gsm_mo_sms;
    const GsmMoSmsConfig *gsm_mo_sms_cfg;
    Dct3Machine *mach;
    DCT3Core *core;
    long steps;
    uint8_t serving_value;
    uint8_t (*serving_read)(DCT3Core *core);
    void (*pcm_activity)(int active);
    int *gsm_mixed_mo2_c_exit_count;
    int *gsm_mixed_mo2_home_seen;
    int *gsm_mixed_mo_editor_seen;
    int *gsm_mixed_mo_ef_smss_seen;
    int *gsm_mixed_mo_sms_c_exit_count;
    int *gsm_mixed_mo_sms_home_origin_seen;
    int *gsm_mixed_mo_sms_clean_start;
    int *gsm_mixed_mo_ui_result_seen;
    int *gsm_mixed_mt_ef_sms_payload;
    int *gsm_mixed_mt_ef_sms_seen;
    int *gsm_mixed_mt_ef_sms_unread;
    int *gsm_mixed_mt_ui_envelope_seen;
    unsigned *gsm_mixed_update_floor;
    int *gsm_mo_armed;
    int *gsm_mo_cycle_pass;
    int *gsm_mo_enabled;
    GsmMoCallState *gsm_mo_last_state;
    int *gsm_mo_last_wait_mask;
    int *gsm_mo_network_clear_requested;
    uint64_t *gsm_mo_rearm_due_step;
    int *gsm_mo_rearm_dwell_pending;
    int *gsm_mo_release_seen;
    int *gsm_mo_ring_started;
    int *gsm_mo_ring_stopped;
    int *gsm_mo_sms_arm_failed;
    int *gsm_mo_sms_armed;
    int *gsm_mo_sms_last_wait_mask;
    int *gsm_mo_sms_link_reported;
    int *gsm_mo_sms_payload_checked;
    int *gsm_mo_sms_payload_ok;
    int *gsm_mo_sms_release_reported;
    int *gsm_mo_sms_release_wait_mask;
    int *gsm_mo_sms_retired;
    int *gsm_mo_sms_verdict_done;
    int *gsm_mo_sms_verdict_pass;
    int *gsm_mo_verdict_done;
    int *gsm_mt_sms_arm_failed;
    int *gsm_mt_sms_armed;
    int *gsm_mt_sms_last_wait_mask;
    int *gsm_mt_sms_link_reported;
    int *gsm_mt_sms_release_reported;
    int *gsm_mt_sms_release_wait_mask;
    int *gsm_mt_sms_verdict_done;
    int *gsm_mt_sms_verdict_pass;
    int *gsm_p1_audio_seen;
    int *gsm_p1_enabled;
    GsmCallReason *gsm_p1_last_reason;
    uint8_t *gsm_p1_last_serving;
    GsmCallStage *gsm_p1_last_stage;
    int *gsm_p1_last_wait_mask;
    int *gsm_p1_provisioned;
    uint64_t *gsm_p1_rearm_due_step;
    int *gsm_p1_rearm_dwell_pending;
    int *gsm_p1_release_seen;
    int *gsm_p1_service_unavailable;
    int *gsm_p1_verdict_done;
} GsmMixedRunnerCtx;

/* Leg-kind predicates + LCD/evidence helpers (were static in the tool). */
int gsm_mixed_arm_after_adapter(GsmMixedChain *chain);
int gsm_mixed_leg_is_mt_call(GsmMixedLeg leg);
int gsm_mixed_leg_is_mo_call(GsmMixedLeg leg);
int gsm_mixed_leg_is_negative(GsmMixedLeg leg);
int gsm_mixed_leg_is_mt_sms(GsmMixedLeg leg);
int gsm_mixed_leg_is_mo_sms(GsmMixedLeg leg);
int gsm_mixed_sms_record_has_hello(const uint8_t *data, uint16_t len);
int gsm_mixed_lcd_envelope_present(const Mad2 *m);
int gsm_mixed_lcd_mo_success_present(const Mad2 *m);
int gsm_mixed_nsm_layout(const Mad2 *m);
int gsm_mixed_lcd_home_menu_present(const Mad2 *m);
int gsm_mixed_lcd_home_present(const Mad2 *m);
int gsm_mixed_lcd_editor_present(const Mad2 *m);

/* The three per-step blocks (SIM evidence, LCD evidence, handoff). */
void gsm_mixed_runner_sim_observe(GsmMixedRunnerCtx *ctx);
void gsm_mixed_runner_ui_observe(GsmMixedRunnerCtx *ctx);
void gsm_mixed_runner_handoff(GsmMixedRunnerCtx *ctx);

#endif /* DCT3_HARNESS_MIXED_CHAIN_RUNNER_H */
