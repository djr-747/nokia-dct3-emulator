#ifndef BOOT_TRACE_RESTART_H
#define BOOT_TRACE_RESTART_H

#include <stdbool.h>
#include <stdint.h>

#include "harness/scenarios/gsm_call_adapter.h"
#include "harness/scenarios/gsm_mo_call_adapter.h"

/* Volatile observations, separate from configured targets, timings, SIM
 * overrides and the adapters that own protocol state. */
typedef struct {
    int provisioned;
    int audio_seen;
    unsigned cycle;
    int release_seen;
    int verdict_done;
    int rearm_dwell_pending;
    uint64_t rearm_due_step;
    uint64_t previous_source;
    uint32_t previous_assignment_generation;
    uint32_t previous_native_config_epoch;
    GsmCallStage last_stage;
    GsmCallReason last_reason;
    int service_unavailable;
    uint8_t last_serving;
    int last_wait_mask;
} BootTraceMtCallState;

typedef struct {
    int armed;
    int verdict_done;
    int cycle_pass;
    int release_seen;
    int rearm_dwell_pending;
    uint64_t rearm_due_step;
    uint64_t wcrd_guard_stamp;
    unsigned wcrd_guard_seq;
    unsigned cycle;
    uint64_t previous_source;
    uint32_t previous_assignment_generation;
    uint32_t previous_native_config_epoch;
    int last_wait_mask;
    int ring_started;
    int ring_stopped;
    int network_clear_requested;
    GsmMoCallState last_state;
} BootTraceMoCallState;

typedef struct {
    int failed;
    int verdict_done;
    uint64_t mo_p1_sequence;
    uint64_t mo_native_sequence;
    uint64_t mo_source_sequence;
} BootTraceLoopbackState;

typedef struct {
    int armed;
    int arm_failed;
    int verdict_done;
    int link_reported;
    int release_reported;
    int payload_checked;
    int payload_ok;
    int verdict_pass;
    int retired;
    int disc_ledger_seen;
    int disc_ledger_lost;
    int last_wait_mask;
    int release_wait_mask;
    int editor_last;
} BootTraceMoSmsState;

typedef struct {
    unsigned update_floor;
    int mt_ef_sms_seen;
    int mt_ef_sms_unread;
    int mt_ef_sms_payload;
    int mt_ui_envelope_seen;
    int mo_ef_smss_seen;
    int mo_ui_result_seen;
    int mo_sms_c_exit_count;
    int mo_sms_home_origin_seen;
    int mo_sms_clean_start;
    int mo2_c_exit_count;
    int mo2_home_seen;
    int mo_editor_seen;
    unsigned update_seen;
    int runtime_fault;
} BootTraceMixedState;

typedef struct {
    int armed;
    int arm_failed;
    int verdict_done;
    int verdict_pass;
    int link_reported;
    int release_reported;
    int last_wait_mask;
    int release_wait_mask;
} BootTraceMtSmsState;

struct BootTraceRun;

typedef enum {
    BOOT_RESTART_GUI,
    BOOT_RESTART_SNAPSHOT
} BootTraceRestart;

bool boot_trace_imsi_valid(const char *imsi);
void boot_trace_reset_observers(struct BootTraceRun *run, unsigned sim_update);
bool boot_trace_restart_scenarios(struct BootTraceRun *run, BootTraceRestart restart);

#endif
