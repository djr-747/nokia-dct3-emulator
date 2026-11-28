// Provenance engine: timeline + checkpoint-replay + servewatch + verdict
// emission for the native frontend.  Mechanically relocated from
// tools/boot_trace.c; the frontend is a thin caller and all
// output formats, knob names and defaults are unchanged.  The run-loop
// stepping, heartbeat, MMI-drive primitives (KEYPRESS/KEYRELEASE/CALL) and
// every adapter decision point stay in the frontend.
#ifndef DCT3_HARNESS_PROVENANCE_H
#define DCT3_HARNESS_PROVENANCE_H

#include <stdint.h>

#include "core/dct3_core.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "models/model.h"
#include "harness/mixed_chain.h"
#include "harness/scenarios/gsm_mo_sms_adapter.h"
#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "gsm/l3/gsm_sms_loopback.h"

#ifdef __cplusplus
extern "C" {
#endif

// One REPLAY=<json|file> hardware-cycle event (moved verbatim).
typedef struct {
    uint64_t cycle;
    uint64_t offset;
    uint64_t hold;
    int row, col, matrix;
    int relative;
    int activated;
    GsmMixedLeg leg;
    int has_leg;
    char name[8];
} ReplayEvt;

// REPLAY event-timeline cursor: parse results plus the in-loop key DOWN/UP
// edge state and the mixed-chain-relative leg anchors.
typedef struct {
    ReplayEvt *evts;
    int n, i;
    int down, down_row, down_col;
    uint64_t up_cycle;
    uint64_t dur;
    int shot_enabled;
    uint64_t anchor[GSM_MIXED_LEG_COUNT];
    int invalid;
} ProvenanceTimeline;

/* Scenario handoff must not strand a scheduled key or its release edge.
 * This controls only the test runner; radio peers continue ordinary service. */
static inline int provenance_timeline_leg_drained(const ProvenanceTimeline *tl,
                                                  GsmMixedLeg leg)
{
    if (!tl || tl->invalid || tl->down || !tl->evts || tl->n <= 0 ||
        tl->i < 0 || tl->i > tl->n || (unsigned)leg >= GSM_MIXED_LEG_COUNT)
        return 0;
    return tl->i == tl->n ||
        (tl->evts[tl->i].relative && tl->evts[tl->i].has_leg &&
         (unsigned)tl->evts[tl->i].leg < GSM_MIXED_LEG_COUNT &&
         tl->evts[tl->i].leg > leg);
}

// Injected REPLAY-family configuration.  The frontend reads these ONCE from
// the environment (single env-read point) and injects them; provenance
// performs no getenv itself (env-free).  String fields are NULL when unset;
// replay_shot is a presence flag.  The frontend's DCT3_RELEASE whitelist
// still applies at its own read point.
typedef struct {
    const char *replay_spec;
    int replay_shot;
    const char *replay_dur;
    const char *replay_at;
    const char *replay_after;
    const char *replay_runs;
    const char *replay_outdir;
} ProvenanceConfig;

// Parse REPLAY/REPLAYDUR/REPLAYSHOT into tl (model may be NULL; keyline
// resolves a canonical key name to the active profile's matrix cell).
// cfg carries the injected REPLAY-family knobs (never NULL).
// Returns 0 on success, 2 on a fatal spec error (diagnostic already
// printed), mirroring the frontend's historical exit path.
int provenance_timeline_parse(ProvenanceTimeline *tl,
                              const ModelProfile *model,
                              int chain_enabled,
                              uint64_t default_dur,
                              const KeyLine *(*keyline)(const ModelProfile *model,
                                                        int key_id),
                              const ProvenanceConfig *cfg);

// Mixed-chain gate counters owned by the frontend's adapter-evidence code;
// the timeline drive reads/increments them at key events.
typedef struct {
    int *mo_sms_home_origin_seen;
    int *mo_sms_c_exit_count;
    int *mo2_c_exit_count;
    int *mo_editor_seen;
    int *mo2_home_seen;
    /* Set when MO-SMS arms without a prior MT-SMS in this run: no
     * notification owns the screen, so the first composer key needs
     * serving + Menu proof but no preceding notification-exit C. */
    int *mo_sms_clean_start;
} ProvenanceTimelineGates;

// Drive one step of the key-event timeline.  serving_read/lcd_envelope/
// lcd_home_menu are frontend-owned observers, called at the same points as
// before the move.  Returns NULL to continue the run loop, or a static
// stop-reason string (the caller assigns it to reason and breaks).
const char *provenance_timeline_step(ProvenanceTimeline *tl,
                                     Mad2 *mad2,
                                     long steps,
                                     GsmMixedChain *chain,
                                     int chain_enabled,
                                     const ProvenanceTimelineGates *gates,
                                     DCT3Core *core,
                                     uint8_t (*serving_read)(DCT3Core *core),
                                     uint8_t serving_expected,
                                     int (*lcd_envelope)(const Mad2 *mad2),
                                     int (*lcd_home_menu)(const Mad2 *mad2));

// Reset the timeline cursors for a GUI warm reboot (parsed events kept;
// relative deadlines re-anchor to the new coordinator leg).
void provenance_timeline_warm_reset(ProvenanceTimeline *tl);

// REPLAY=1 fork-checkpoint configuration (REPLAY_AT/AFTER/RUNS/OUTDIR).
typedef struct {
    int enabled;
    long at;
    long after;
    int runs;
    const char *outdir;
    int done;
} ProvenanceCheckpoint;

// Read the checkpoint knobs (see above) from the injected config.
void provenance_checkpoint_parse(ProvenanceCheckpoint *ck,
                                 const ProvenanceConfig *cfg);

// Fork runs identical continuations at the checkpoint boundary and compare
// full-visible-state hashes. child_run advances one child.
void provenance_checkpoint_run(const ProvenanceCheckpoint *ck,
                               DCT3Core *c,
                               Dct3Machine *mach,
                               void (*child_run)(DCT3Core *c,
                                                 Dct3Machine *mach,
                                                 long max_steps));

// Always-on MMI serving-cell transition log (one compare per step; prints
// only on change).  mo_state/mo_cycle/mt_stage/p1_cycle are display scalars
// for correlation.
void provenance_servewatch_step(int serving_present,
                                uint8_t serving_now,
                                long steps,
                                unsigned long long rtc_mono,
                                const char *mo_state,
                                unsigned mo_cycle,
                                int mt_stage,
                                unsigned p1_cycle);

// End-of-run verdict emission inputs.  Everything is read-only: adapter and
// machine pointers for the proof queries, plus the frontend's verdict flags.
typedef struct {
    int chain_enabled;
    GsmMixedChain *chain;
    const ProvenanceTimeline *tl;
    int runtime_fault;
    GsmMixedLeg cur_leg;
    int cur_leg_is_mo_sms;
    GsmMoSmsAdapter *mo_sms;
    int mo_sms_enabled;
    int mo_sms_done;
    int mo_sms_pass;
    int mo_sms_armed;
    int mo_sms_payload_checked;
    int mo_sms_payload_ok;
    int mo_ef_smss_seen;
    int mo_ui_result_seen;
    void (*mo_sms_diag)(const GsmMoSmsAdapter *a);
    GsmMtSmsAdapter *mt_sms;
    int mt_sms_enabled;
    int mt_sms_done;
    int mt_sms_pass;
    int mt_sms_armed;
    void (*mt_sms_diag)(const GsmMtSmsAdapter *a);
    GsmSmsLoopback *loopback;
    int loopback_enabled;
    int loopback_done;
    int loopback_failed;
    int p1_enabled;
    int p1_done;
    unsigned p1_cycle;
    unsigned p1_target;
    Dct3Machine *mach;
    DCT3Core *core;
    uint8_t (*serving_read)(DCT3Core *core);
} ProvenanceVerdictArgs;

// Emit the end-of-run FINAL VERDICT lines (mixed PASS/FAIL plus the
// per-adapter budget-fallback verdicts).  Returns the process exit status.
int provenance_emit_final_verdicts(const ProvenanceVerdictArgs *a);

// In-loop verdict sink: the frontend reports verdict EVENTS with all display
// fields precomputed; provenance owns every FINAL VERDICT emission line
// (byte-identical text, order, conditions).  Flag pointers (NULL = untouched)
// let the sink perform the verdict finalization the frontend used to inline:
// done/pass/arm_failed/failed set to 1, enabled/armed_flag cleared to 0.
// Chain-fail decisions and loop control (break) stay in the frontend.
typedef enum {
    PROVENANCE_VERDICT_MIXED_MO_SMS_ARM_OWNER_REJECTED,
    PROVENANCE_VERDICT_MO_SMS_ARM_REJECTED,
    PROVENANCE_VERDICT_LOOPBACK_MO_ADAPTER_ARM_REJECTED,
    PROVENANCE_VERDICT_MO_SMS_ADAPTER_FAILED,
    PROVENANCE_VERDICT_LOOPBACK_MO_ADAPTER_FAILED,
    PROVENANCE_VERDICT_MO_SMS_AUTO_FAIL,
    PROVENANCE_VERDICT_MO_SMS_AUTO_REARM_REJECTED,
    PROVENANCE_VERDICT_MO_SMS_PASS,
    PROVENANCE_VERDICT_MO_SMS_FAIL,
    PROVENANCE_VERDICT_LOOPBACK_MO_IDLE_COMMIT_REJECTED,
    PROVENANCE_VERDICT_LOOPBACK_MO_LEG_VERDICT_FAILED,
    PROVENANCE_VERDICT_LOOPBACK_DWELL_LEFT_IDLE,
    PROVENANCE_VERDICT_LOOPBACK_MT_ARM_BOUNDARY_REJECTED,
    PROVENANCE_VERDICT_MIXED_MT_SMS_ARM_OWNER_REJECTED,
    PROVENANCE_VERDICT_MT_SMS_ARM_REJECTED,
    PROVENANCE_VERDICT_LOOPBACK_MT_ADAPTER_ARM_REJECTED,
    PROVENANCE_VERDICT_LOOPBACK_MT_ASSIGNMENT_NOT_NEW,
    PROVENANCE_VERDICT_MT_SMS_ADAPTER_FAILED,
    PROVENANCE_VERDICT_LOOPBACK_MT_ADAPTER_FAILED,
    PROVENANCE_VERDICT_MT_SMS_PASS,
    PROVENANCE_VERDICT_LOOPBACK_MT_IDLE_OR_SOURCE_MISMATCH,
    PROVENANCE_VERDICT_LOOPBACK_PASS,
    PROVENANCE_VERDICT_MIXED_MO_CALL_ARM_OWNER_REJECTED,
    PROVENANCE_VERDICT_MO_AUTO_FAIL,
    PROVENANCE_VERDICT_MO_ACTIVE,
    PROVENANCE_VERDICT_MO_CYCLES_FAIL,
    PROVENANCE_VERDICT_MO_NON_MONOTONIC,
    PROVENANCE_VERDICT_MO_PASS,
    PROVENANCE_VERDICT_MIXED_MT_CALL_ARM_OWNER_REJECTED,
    PROVENANCE_VERDICT_P1_FAIL,
    PROVENANCE_VERDICT_P1_PASS,
    PROVENANCE_VERDICT_P1_REARM_PROVISION_REJECTED
} ProvenanceVerdictKind;

typedef struct {
    ProvenanceVerdictKind kind;
    const char *state_name;
    const char *reason;
    const char *reason1;
    const char *reason2;
    const char *pass_str;
    const char *network;
    const char *called;
    const char *loop_state;
    unsigned gen, epoch, native;
    unsigned mo_gen, mo_epoch, mo_native;
    unsigned mt_gen, mt_epoch, mt_native;
    unsigned prev_gen, prev_native;
    unsigned cycle, target;
    unsigned dwell, alert;
    unsigned pcm_seen;
    unsigned prov;
    int armed;
    int mask;
    int peak;
    unsigned long long seq;
    unsigned long long seq2;
    unsigned long long master_qs, due_qs;
    unsigned long long delay_frames;
    unsigned long long idle_dwell;
    unsigned long long samples, nonzero;
    const GsmMoSmsAdapter *mo_sms;
    void (*mo_sms_diag)(const GsmMoSmsAdapter *a);
    const GsmMtSmsAdapter *mt_sms;
    void (*mt_sms_diag)(const GsmMtSmsAdapter *a);
    int *done;
    int *pass;
    int *enabled;
    int *failed;
    int *arm_failed;
    int *armed_flag;
} ProvenanceVerdictEvent;

void provenance_verdict_report(const ProvenanceVerdictEvent *ev);

// Byte-transparent console emitters (Phase-2 M): every ad-hoc console
// print in the frontend and harness runners flows through these instead
// of calling printf/fprintf/putchar/perror/fputs directly.  Each one
// forwards to the same libc call on the same stream — no prefix,
// timestamp, buffering, or stream change — so routed output is
// byte-identical to the direct call it replaces.
void provenance_out(const char *fmt, ...)
    __attribute__((format(printf, 1, 2)));
void provenance_err(const char *fmt, ...)
    __attribute__((format(printf, 1, 2)));
void provenance_err_write(const char *s);
void provenance_perror(const char *s);

#ifdef __cplusplus
}
#endif

#endif // DCT3_HARNESS_PROVENANCE_H
