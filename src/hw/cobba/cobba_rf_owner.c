/* COBBA RF owner view (refactor piece G): builds the transient owner context
 * from live RF aggregate state. Split from cobba.c so minimal test closures
 * (harness-adapter unit tests without the RF implementation) can link the
 * view without the full aggregate. */
#include <stddef.h>
#include <string.h>

#include "mad2/cobba.h"
#include "gsm/radio/clocks.h"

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

CobbaRfOwner cobba_rf_owner_from_state(CobbaRfState *rf)
{
    /* The per-step readiness check repeatedly borrows the same pointers.
     * A process-wide cache can mix different machines' pointers while
     * another worker switches handsets. No device values are cached. */
    static _Thread_local CobbaRfOwner last;
    if (!rf) return (CobbaRfOwner){0};
    if (last.state != rf)
        last = cobba_rf_owner_make(rf);
    return last;
}

/* Reverse the binding conversion here, inside the hardware owner. */
static CobbaRfState *radio_state(const DspRadioPort *port)
{
    return port ? (CobbaRfState *)(void *)port->rf_endpoint : NULL;
}

CobbaRfOwner cobba_rf_owner_from_radio(const DspRadioPort *radio)
{
    return cobba_rf_owner_from_state(radio_state(radio));
}

void cobba_rf_sample_observer_bind_owner(CobbaRfSampleObserverContext *context,
                                         const CobbaRfOwner *owner)
{
    if (context)
        context->rf = owner ? owner->state : NULL;
}

bool cobba_rf_sample_observer_owns(const CobbaRfSampleObserverContext *context,
                                   const CobbaRfOwner *owner)
{
    return context && context->rf && owner && context->rf == owner->state;
}

bool dsp_radio_read_receiver(const DspRadioPort *port, DspRadioReceiver *out)
{
    const CobbaRfState *rf = radio_state(port);
    if (!rf || !out)
        return false;
    const CobbaHandset *handset = &rf->handset;
    out->channel = handset->synth_arfcn;
    out->on = rf->radio.on != 0;
    out->gain_valid = handset->rx_gain_valid != 0;
    out->legacy_rf_rx_window = rf->radio.legacy_rf_rx_window != 0;
    out->gain_q15 = handset->rx_gain_q15;
    return true;
}

bool dsp_radio_read_carrier(const DspRadioPort *radio, DspRadioCarrier *out)
{
    const CobbaRfState *rf = radio_state(radio);
    if (!rf || !out)
        return false;
    uint16_t arfcn = rf->handset.synth_arfcn;
    int i = cobba_rf_cell_index(&rf->radio, arfcn);
    int floor = rf->observer.noise_dbm;
    int power = i < 0 ? floor : rf->radio.cell_dbm[i];
    out->arfcn = arfcn;
    out->margin_db = power > floor ? (uint32_t)((int64_t)power - floor) : 0;
    return true;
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
