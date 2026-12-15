#include "harness/provenance/registration_run.h"

#include <stdio.h>
#include <string.h>

static void registration_run_emit(RegistrationRun *run, const char *line)
{
    if (run && run->sink && line)
        run->sink(line, run->sink_ctx);
}

const char *registration_run_verdict_name(RegistrationVerdict verdict)
{
    switch (verdict) {
    case REGISTRATION_UNKNOWN:
        return "UNKNOWN";
    case REGISTRATION_SEARCHING:
        return "SEARCHING";
    case REGISTRATION_REGISTERED:
        return "REGISTERED";
    case REGISTRATION_LOST_SERVICE:
        return "LOST_SERVICE";
    case REGISTRATION_RESET:
        return "RESET";
    case REGISTRATION_TIMED_OUT:
        return "TIMED_OUT";
    case REGISTRATION_BLOCKED:
        return "BLOCKED";
    }
    return "UNKNOWN";
}

void registration_run_init(RegistrationRun *run, unsigned stable_needed,
                           uint8_t gui_required)
{
    RegistrationSourceConfig empty_source;

    if (!run)
        return;
    memset(run, 0, sizeof *run);
    memset(&empty_source, 0, sizeof empty_source);
    /* stable_needed lives on the observer; keep a zeroed source until the
     * frontend binds the profile-resolved producer. */
    run->source = empty_source;
    run->verdict = REGISTRATION_UNKNOWN;
    run->gui_required = gui_required ? 1u : 0u;
    run->last_bts_stage = GSM_BTS_REGISTRATION_UNKNOWN;
    registration_observer_reset(&run->handset, REGISTRATION_BACKEND_NATIVE,
                                1u, stable_needed);
    registration_bts_trace_init(&run->bts, NULL, NULL);
}

void registration_run_set_sink(RegistrationRun *run, RegistrationRunSink sink,
                               void *ctx)
{
    if (!run)
        return;
    run->sink = sink;
    run->sink_ctx = ctx;
}

static void registration_run_set_verdict(RegistrationRun *run,
                                         RegistrationVerdict next,
                                         uint64_t step)
{
    char line[256];

    if (!run || run->verdict == next)
        return;
    run->verdict = next;
    if (next == REGISTRATION_REGISTERED)
        run->registered_step = step;
    snprintf(line, sizeof line,
             "REG-RESULT verdict=%s step=%llu reset_count=%llu gui=%u/%u bts=%d handset=%u/%u",
             registration_run_verdict_name(next),
             (unsigned long long)step,
             (unsigned long long)run->reset_ledger.count,
             (unsigned)(run->gui_observed ? 1u : 0u),
             (unsigned)(run->gui_required ? 1u : 0u),
             (int)run->last_bts_stage,
             (unsigned)(run->last_handset_known ? 1u : 0u),
             (unsigned)(run->last_handset_registered ? 1u : 0u));
    registration_run_emit(run, line);
}

void registration_run_bind_source(RegistrationRun *run,
                                  const RegistrationSourceConfig *config)
{
    char line[192];
    uint8_t changed;

    if (!run || !config)
        return;
    changed = !run->have_source ||
              memcmp(&run->source, config, sizeof *config) != 0;
    run->source = *config;
    run->have_source = 1u;
    run->have_sample = 0u;
    registration_observer_reset(&run->handset, config->backend,
                                config->source_epoch, run->handset.stable_needed);
    run->have_completion = 0u;
    if (changed) {
        snprintf(line, sizeof line,
                 "REG-HANDSET bound backend=%d epoch=%llu addr=0x%08X step=bind",
                 (int)config->backend,
                 (unsigned long long)config->source_epoch,
                 (unsigned)config->serving_addr);
        registration_run_emit(run, line);
        /* A rebound source must re-prove stability from scratch. */
        if (run->verdict == REGISTRATION_REGISTERED ||
            run->verdict == REGISTRATION_LOST_SERVICE)
            registration_run_set_verdict(run, REGISTRATION_SEARCHING, 0u);
        else if (run->verdict == REGISTRATION_UNKNOWN)
            registration_run_set_verdict(run, REGISTRATION_SEARCHING, 0u);
    }
}

void registration_run_note_reset_request(RegistrationRun *run,
                                         uint32_t reason, uint64_t step)
{
    char line[160];

    if (!run)
        return;
    run->reset_ledger.count += 1u;
    run->reset_ledger.last_reason = reason;
    run->reset_ledger.last_step = step;
    snprintf(line, sizeof line,
             "REG-BARRIER kind=reset reason=%u step=%llu count=%llu",
             (unsigned)reason, (unsigned long long)step,
             (unsigned long long)run->reset_ledger.count);
    registration_run_emit(run, line);
    registration_bts_trace_step(&run->bts, NULL,
                                GSM_BTS_REGISTRATION_RESET_BARRIER);
    registration_observer_reset(&run->handset, run->handset.backend,
                                run->handset.source_epoch,
                                run->handset.stable_needed);
    run->have_completion = 0u;
    registration_run_set_verdict(run, REGISTRATION_RESET, step);
}

void registration_run_barrier(RegistrationRun *run,
                              GsmBtsRegistrationBarrier barrier,
                              uint64_t step)
{
    char line[128];

    if (!run || barrier == GSM_BTS_REGISTRATION_NO_BARRIER)
        return;
    if (barrier == GSM_BTS_REGISTRATION_RESET_BARRIER) {
        /* The ledger entry was recorded at CATCH time; the lifecycle
         * boundary only re-arms the observers. The verdict stays RESET. */
        registration_bts_trace_step(&run->bts, NULL, barrier);
        registration_observer_reset(&run->handset, run->handset.backend,
                                    run->handset.source_epoch,
                                    run->handset.stable_needed);
        run->have_completion = 0u;
        run->barrier_count += 1u;
        snprintf(line, sizeof line,
                 "REG-BARRIER kind=reset-consumed step=%llu count=%llu",
                 (unsigned long long)step,
                 (unsigned long long)run->barrier_count);
        registration_run_emit(run, line);
        return;
    }
    registration_bts_trace_step(&run->bts, NULL, barrier);
    registration_observer_reset(&run->handset, run->handset.backend,
                                run->handset.source_epoch,
                                run->handset.stable_needed);
    run->have_completion = 0u;
    run->gui_observed = 0u;
    run->have_sample = 0u;
    run->barrier_count += 1u;
    snprintf(line, sizeof line, "REG-BARRIER kind=load step=%llu count=%llu",
             (unsigned long long)step,
             (unsigned long long)run->barrier_count);
    registration_run_emit(run, line);
    if (run->verdict != REGISTRATION_BLOCKED)
        registration_run_set_verdict(run, REGISTRATION_SEARCHING, step);
}

void registration_run_mark_blocked(RegistrationRun *run, const char *reason)
{
    char line[192];

    if (!run)
        return;
    run->blocked = 1u;
    run->blocked_reason = (reason && *reason) ? reason : "unsupported";
    snprintf(line, sizeof line, "REG-RESULT verdict=BLOCKED reason=%s",
             run->blocked_reason);
    registration_run_emit(run, line);
    run->verdict = REGISTRATION_BLOCKED;
}

void registration_run_note_gui_observed(RegistrationRun *run)
{
    if (!run || run->gui_observed)
        return;
    run->gui_observed = 1u;
}

static int completion_cell_matches(const RegistrationCompletion *completion,
                                   const GsmBtsRegistrationLedger *ledger)
{
    return ledger && ledger->config_epoch == completion->config_epoch &&
           ledger->cell.lac == completion->lac &&
           ledger->cell.cid == completion->cid &&
           ledger->cell.arfcn == completion->arfcn &&
           ledger->cell.bsic == completion->bsic &&
           memcmp(ledger->cell.plmn, completion->plmn, sizeof completion->plmn) == 0;
}

int registration_run_cell_matches(const RegistrationRun *run,
                                  const GsmBtsRegistrationLedger *ledger)
{
    return run && run->have_completion && completion_cell_matches(&run->completion, ledger);
}

static void registration_run_latch_completion(
    RegistrationRun *run, const GsmBtsRegistrationLedger *ledger,
    uint64_t step, const char *stage)
{
    char line[192];

    run->have_completion = 1u;
    run->completion = (RegistrationCompletion){
        .step = step,
        .lu_seq = ledger->lu_accept.seq,
        .lu_source_seq = ledger->lu_accept.source_seq,
        .config_epoch = ledger->config_epoch,
        .lac = ledger->cell.lac, .cid = ledger->cell.cid,
        .arfcn = ledger->cell.arfcn, .bsic = ledger->cell.bsic,
    };
    memcpy(run->completion.plmn, ledger->cell.plmn, sizeof run->completion.plmn);
    snprintf(line, sizeof line,
             "REG-BTS stage=%s epoch=%u lac=%u cid=%u arfcn=%u step=%llu",
             stage, (unsigned)ledger->config_epoch, (unsigned)ledger->cell.lac,
             (unsigned)ledger->cell.cid, (unsigned)ledger->cell.arfcn,
             (unsigned long long)step);
    registration_run_emit(run, line);
}

void registration_run_restore_idle(RegistrationRun *run,
                                    const GsmBtsRegistrationLedger *ledger,
                                    uint64_t step)
{
    if (!run || !registration_bts_trace_restore_idle(&run->bts, ledger))
        return;
    run->last_bts_stage = GSM_BTS_REGISTRATION_COMPLETE;
    /* A snapshot can begin in serving state. Validated BTS history arms
     * stability without inventing a handset transition at the load. */
    run->handset.armed = 1u;
    registration_run_latch_completion(run, ledger, step, "RESTORED-COMPLETE");
}

void registration_run_restore_completion(RegistrationRun *run,
                                          const RegistrationCompletion *saved,
                                          const GsmBtsRegistrationLedger *ledger,
                                          uint64_t step)
{
    if (!run || !saved || !saved->step || saved->step > step ||
        run->have_completion || run->bts.observer.stage != GSM_BTS_REGISTRATION_BARRIER ||
        !gsm_bts_registration_lu_current(ledger) ||
        saved->lu_seq != ledger->lu_accept.seq ||
        saved->lu_source_seq != ledger->lu_accept.source_seq ||
        !completion_cell_matches(saved, ledger))
        return;

    /* Loading and rebinding discarded the old handset samples. Arm a fresh
     * stability interval from the persisted, independently validated LU. */
    run->handset.armed = 1u;
    registration_run_latch_completion(run, ledger, step, "RESTORED-COMPLETE");
    run->completion.step = saved->step;
}

void registration_run_step(RegistrationRun *run,
                           const GsmBtsRegistrationLedger *ledger,
                           int gui_ok_now, uint64_t step)
{
    RegistrationSample sample;
    GsmBtsRegistrationStage stage;
    char line[192];

    if (!run)
        return;
    if (gui_ok_now)
        run->gui_observed = 1u;
    if (run->blocked)
        return;

    run->have_sample = 1u;
    memset(&sample, 0, sizeof sample);
    if (run->have_source)
        sample = registration_source_sample(&run->source);
    registration_observer_step(&run->handset, &sample);
    run->last_handset_known = sample.known;
    run->last_handset_registered = sample.registered;

    stage = run->last_bts_stage;
    if (ledger) {
        registration_bts_trace_step(&run->bts, ledger,
                                    GSM_BTS_REGISTRATION_NO_BARRIER);
        stage = run->bts.observer.stage;
        if (stage != run->last_bts_stage) {
            run->last_bts_stage = stage;
            snprintf(line, sizeof line, "REG-BTS stage=%d step=%llu",
                     (int)stage, (unsigned long long)step);
            registration_run_emit(run, line);
            if (stage == GSM_BTS_REGISTRATION_COMPLETE)
                registration_run_latch_completion(run, ledger, step, "COMPLETE");
        }
    }

    /* RESET is sticky for the run: the ledger invalidates the capture. */
    if (run->verdict == REGISTRATION_RESET)
        return;

    if (run->verdict == REGISTRATION_REGISTERED) {
        /* Retain serving state until real loss, reset, barrier, or cell
         * invalidation. Any of those drops to LOST_SERVICE. */
        if (!sample.known || !sample.registered || !sample.serving_valid ||
            !registration_run_cell_matches(run, ledger)) {
            snprintf(line, sizeof line,
                     "REG-HANDSET retained-lost known=%u reg=%u valid=%u step=%llu",
                     (unsigned)(sample.known ? 1u : 0u),
                     (unsigned)(sample.registered ? 1u : 0u),
                     (unsigned)(sample.serving_valid ? 1u : 0u),
                     (unsigned long long)step);
            registration_run_emit(run, line);
            registration_run_set_verdict(run, REGISTRATION_LOST_SERVICE,
                                         step);
        }
        return;
    }

    if (run->verdict == REGISTRATION_LOST_SERVICE) {
        /* A transient loss recovers only after a new uninterrupted
         * stability interval on the still-current cell. */
        if (!sample.known || !sample.registered || !sample.serving_valid ||
            !registration_run_cell_matches(run, ledger))
            return;
        if (!registration_observer_is_stable(&run->handset))
            return;
        if (run->gui_required && !run->gui_observed)
            return;
        registration_run_set_verdict(run, REGISTRATION_REGISTERED, step);
        return;
    }

    /* UNKNOWN / SEARCHING / TIMED_OUT converge only through the full join:
     * accepted BTS exchange on the current cell plus writer-backed stable
     * handset state plus GUI (when required). Message/LCD evidence alone
     * never flips the verdict. */
    if (run->verdict == REGISTRATION_TIMED_OUT)
        return;
    if (run->verdict == REGISTRATION_UNKNOWN && sample.known)
        registration_run_set_verdict(run, REGISTRATION_SEARCHING, step);
    if (!run->have_completion || !registration_run_cell_matches(run, ledger))
        return;
    if (!registration_observer_is_stable(&run->handset))
        return;
    if (!sample.serving_valid)
        return;
    if (run->gui_required && !run->gui_observed)
        return;
    registration_run_set_verdict(run, REGISTRATION_REGISTERED, step);
}

void registration_run_finish(RegistrationRun *run, int halted, int postmortem,
                             uint64_t step)
{
    char line[320];

    if (!run)
        return;
    if (run->verdict == REGISTRATION_SEARCHING ||
        run->verdict == REGISTRATION_UNKNOWN) {
        if (!run->have_sample)
            registration_run_set_verdict(run, REGISTRATION_UNKNOWN, step);
        else if (!halted && !postmortem)
            registration_run_set_verdict(run, REGISTRATION_TIMED_OUT, step);
    }
    snprintf(line, sizeof line,
             "REG-RESULT final verdict=%s step=%llu reset_count=%llu "
             "reset_reason=%u reset_step=%llu bts=%d handset_stable=%u "
             "gui=%u/%u early_stop=%d pm_severity=%d%s%s",
             registration_run_verdict_name(run->verdict),
             (unsigned long long)step,
             (unsigned long long)run->reset_ledger.count,
             (unsigned)run->reset_ledger.last_reason,
             (unsigned long long)run->reset_ledger.last_step,
             (int)run->last_bts_stage,
             (unsigned)(registration_observer_is_stable(&run->handset) ? 1u : 0u),
             (unsigned)(run->gui_observed ? 1u : 0u),
             (unsigned)(run->gui_required ? 1u : 0u),
             halted ? 1 : 0, postmortem ? 1 : 0,
             run->blocked ? " blocked=" : "",
             run->blocked ? run->blocked_reason : "");
    registration_run_emit(run, line);
}

RegistrationVerdict registration_run_verdict(const RegistrationRun *run)
{
    return run ? run->verdict : REGISTRATION_UNKNOWN;
}
