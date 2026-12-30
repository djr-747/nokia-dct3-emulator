#ifndef DCT3_REGISTRATION_RUN_H
#define DCT3_REGISTRATION_RUN_H

#include <stdint.h>

#include "harness/provenance/registration_bts_observer.h"
#include "harness/provenance/registration_bts_trace.h"
#include "harness/provenance/registration_observer.h"
#include "harness/provenance/registration_sources.h"

/* Census verdict for one capture. REGISTERED is a joined end-state, never a
 * message/LCD/RAM edge on its own. RESET is sticky for the run: a firmware
 * reset invalidates the capture even if the layers later re-converge. */
typedef enum RegistrationVerdict {
    REGISTRATION_UNKNOWN = 0,
    REGISTRATION_SEARCHING,
    REGISTRATION_REGISTERED,
    REGISTRATION_LOST_SERVICE,
    REGISTRATION_RESET,
    REGISTRATION_TIMED_OUT,
    REGISTRATION_BLOCKED
} RegistrationVerdict;

/* Run-level reset ledger. Lives in the frontend-owned run, so it survives
 * the machine volatile rebuild that a warm reset performs. */
typedef struct RegistrationResetLedger {
    uint64_t count;
    uint32_t last_reason;
    uint64_t last_step;
} RegistrationResetLedger;

/* Transition-only text sink. The run formats REG-BTS / REG-HANDSET /
 * REG-BARRIER / REG-RESULT marker lines; observers stay structured. */
typedef void (*RegistrationRunSink)(const char *line, void *ctx);

/* Completion history tied to the delivered LU and the serving cell. */
typedef struct RegistrationCompletion {
    uint64_t step;
    uint64_t lu_seq;
    uint64_t lu_source_seq;
    uint32_t config_epoch;
    uint16_t lac, cid, arfcn;
    uint8_t bsic;
    uint8_t plmn[3];
} RegistrationCompletion;

typedef struct RegistrationRun {
    RegistrationSourceConfig source;
    uint8_t have_source;
    uint8_t have_sample;
    RegistrationObserver handset;
    RegistrationBtsTrace bts;
    RegistrationRunSink sink;
    void *sink_ctx;
    RegistrationVerdict verdict;
    uint8_t gui_required;
    uint8_t gui_observed;
    uint8_t blocked;
    const char *blocked_reason;
    RegistrationResetLedger reset_ledger;
    uint64_t barrier_count;
    /* BTS COMPLETE currency: cell identity + config epoch latched when the
     * observer first reaches COMPLETE. REGISTERED requires the live ledger
     * to still match this tuple. */
    uint8_t have_completion;
    RegistrationCompletion completion;
    uint64_t registered_step;
    uint8_t last_handset_known;
    uint8_t last_handset_registered;
    GsmBtsRegistrationStage last_bts_stage;
} RegistrationRun;

/* A settled observer without a cell can first acquire one via a host
 * lock or via an assignment with a location update (DSP acquisition).
 * Before either signal, radio changes cannot advance the BTS trace or
 * validate service. Check both endpoints so loss of a signal, a saved
 * completion and a retained identity still take the full path. */
static inline int registration_run_pre_cell_unchanged(
    const RegistrationRun *run, const GsmBtsRegistrationLedger *last,
    unsigned locked, uint64_t lu_seq)
{
    return !run->bts.observer.have_identity && !run->have_completion &&
           !last->bts_locked && !last->lu_accept.seq && !locked && !lu_seq;
}

void registration_run_init(RegistrationRun *run, unsigned stable_needed,
                           uint8_t gui_required);
void registration_run_set_sink(RegistrationRun *run, RegistrationRunSink sink,
                               void *ctx);

/* Bind (or rebind) the handset serving source. A backend/epoch/address/value
 * change re-arms the handset observer and drops a live REGISTERED verdict:
 * the new source must re-prove stability. */
void registration_run_bind_source(RegistrationRun *run,
                                  const RegistrationSourceConfig *config);

/* Seed the BTS completion latch from a loaded idle snapshot. The rebound
 * handset source still has to prove that the current cell is serving. */
void registration_run_restore_idle(RegistrationRun *run,
                                    const GsmBtsRegistrationLedger *ledger,
                                    uint64_t step);

/* Restore a previously observed completion when a later service owns the
 * dedicated channel. Require the saved cell and LU to match the BTS ledger. */
void registration_run_restore_completion(RegistrationRun *run,
                                          const RegistrationCompletion *saved,
                                          const GsmBtsRegistrationLedger *ledger,
                                          uint64_t step);

/* Lifecycle boundary. RESET_BARRIER records the ledger entry (via
 * registration_run_note_reset_request, called with the latched reason at
 * CATCH time) and pins the verdict to RESET; LOAD_BARRIER re-arms both
 * observers and returns the verdict to SEARCHING. */
void registration_run_barrier(RegistrationRun *run,
                              GsmBtsRegistrationBarrier barrier, uint64_t step);
void registration_run_note_reset_request(RegistrationRun *run,
                                         uint32_t reason, uint64_t step);

/* Frontend-declared terminal states. BLOCKED is for missing firmware or a
 * deliberately unsupported backend; it never becomes REGISTERED. */
void registration_run_mark_blocked(RegistrationRun *run, const char *reason);

/* Latch GUI evidence observed by the frontend (registered standby render).
 * Required for REGISTERED only when the run was created gui_required. */
void registration_run_note_gui_observed(RegistrationRun *run);

/* One decimated post-tick join: handset sample + BTS snapshot. gui_ok_now
 * latches GUI evidence for this step. Emits transition markers only. */
void registration_run_step(RegistrationRun *run,
                           const GsmBtsRegistrationLedger *ledger,
                           int gui_ok_now, uint64_t step);

/* Budget-end finalization. A sampled SEARCHING/UNKNOWN census without a
 * halt becomes TIMED_OUT. An unsampled census finishes UNKNOWN.
 * Established verdicts are retained. Always emits the final census line. */
void registration_run_finish(RegistrationRun *run, int halted,
                             int postmortem, uint64_t step);

int registration_run_cell_matches(const RegistrationRun *run,
                                  const GsmBtsRegistrationLedger *ledger);
RegistrationVerdict registration_run_verdict(const RegistrationRun *run);
const char *registration_run_verdict_name(RegistrationVerdict verdict);

#endif
