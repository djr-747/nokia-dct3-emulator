/* COBBA RF owner view (refactor piece G): builds the transient owner context
 * from live RF aggregate state. Split from cobba.c so minimal test closures
 * (harness-adapter unit tests without the RF implementation) can link the
 * view without the full aggregate. */
#include <stddef.h>
#include <string.h>

#include "mad2/cobba.h"
#include "gsm/radio/clocks.h"
#include "dsp/host/dsp_services.h"

/* Perf: every owner field is &rf->x — the result is a pure function of the
 * rf POINTER, identical on every call for the same object (consumers
 * dereference the pointers live; nothing is cached by value). The per-step
 * readiness path rebuilds this ~1x/step (Callgrind ~10% with the return
 * copy), so reuse it on a pointer hit. Single-threaded harness use only. */
static void *last_rf = NULL;
static CobbaRfOwner last_owner;
static int have_owner = 0;

static CobbaRfOwner cobba_rf_owner_make(CobbaRfState *rf) {
    CobbaRfOwner o;
    memset(&o, 0, sizeof o);
    if (!rf) return o;
    o.state = rf;
    o.bts = &rf->bts;
    o.radio = &rf->radio;
    o.handset = &rf->handset;
    o.observer = &rf->observer;
    o.bts_on = &rf->bts_on;
    o.bts_phase_qs = &rf->bts_phase_qs;
    o.ctsi_oracle = &rf->ctsi_oracle;
    o.ctsi_bcch_sch = &rf->ctsi_bcch_sch;
    o.log_on = &rf->log_on;
    o.lcg = &rf->lcg;
    o.bts_locked = &rf->bts_locked;
    o.bts_emit_qs = &rf->bts_emit_qs;
    o.ctsi_sync_pending = &rf->ctsi_sync_pending;
    o.ctsi_release_resync = &rf->ctsi_release_resync;
    o.rf_master_service_dirty = &rf->rf_master_service_dirty;
    o.rf_master_service_qs = &rf->rf_master_service_qs;
    o.rf_master_service_valid = &rf->rf_master_service_valid;
    o.bts_lock_fn = &rf->bts_lock_fn;
    o.bts_lock_read = &rf->bts_lock_read;
    o.transport_seq = &rf->transport_seq;
    o.transport_last_seq = &rf->transport_last_seq;
    o.lastch = &rf->lastch;
    o.phase = &rf->phase;
    o.parity = &rf->parity;
    o.nlog = &rf->nlog;
    return o;
}

CobbaRfOwner cobba_rf_owner_from_state(CobbaRfState *rf) {
    if (!rf) return (CobbaRfOwner){0};
    if (!have_owner || rf != last_rf) {
        last_owner = cobba_rf_owner_make(rf);
        last_rf = rf;
        have_owner = 1;
    }
    return last_owner;
}


CobbaRfOwner cobba_rf_owner_from_radio(const DspRadioPort *radio)
{
    return cobba_rf_owner_make(radio->rf);
}

int cobba_rf_coded_xcch_stamp(CobbaRfOwner *owner,
                              CobbaRfTxCandidateStamp *stamp)
{
    uint64_t cursor_qs;

    if (!stamp)
        return 0;
    memset(stamp, 0, sizeof *stamp);
    if (!owner || !owner->bts || !owner->radio)
        return 0;
    stamp->host_cycle = owner->bts->clock.cycle;
    stamp->local_qs = owner->bts->clock.qs;
    stamp->local_frame = owner->radio->fn;
    stamp->local_pos = owner->radio->last_sched_pos;
    if (stamp->local_frame >
            (UINT64_MAX - stamp->local_pos) / GSM_QS_PER_FRAME)
        return 0;
    cursor_qs = (uint64_t)stamp->local_frame * GSM_QS_PER_FRAME +
                stamp->local_pos;
    if (cursor_qs < stamp->local_qs ||
        cursor_qs - stamp->local_qs > UINT32_MAX)
        return 0;
    stamp->air_origin_qs = (uint32_t)(cursor_qs - stamp->local_qs);
    stamp->air_origin_valid = 1u;
    stamp->valid = 1u;
    return 1;
}
