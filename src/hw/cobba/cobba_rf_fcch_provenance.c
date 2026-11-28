#include "hw/cobba/cobba_rf_fcch.h"
#include "hw/cobba/cobba_rf_fcch_internal.h"

#include <string.h>

#include "mad2/cobba.h"
#include "harness/diagnostics/dsp54_rf_signal_join.h"

static void physical_consumption_clear(CobbaRadioAcquisition *acquisition)
{
    memset(&acquisition->physical_consumption, 0,
           sizeof acquisition->physical_consumption);
}

void cobba_rf_physical_consumption_observe(
    CobbaRadioAcquisition *acquisition, const CobbaRfSampleResult *sample)
{
    CobbaRfPhysicalConsumptionLedger *ledger;
    CobbaRadioFcchSignal *signal;
    uint32_t stream_epoch;

    if (!acquisition)
        return;
    ledger = &acquisition->physical_consumption;
    signal = &acquisition->fcch_signal;
    /* This ledger describes reads which consumed a real FIFO word. Capture
     * replay, generated/direct words, and diagnostic windows are not P27
     * consumption evidence, even when they carry plausible coordinates. */
    if (!sample || sample->source != COBBA_RF_SAMPLE_SOURCE_FIFO ||
        sample->reason != COBBA_RF_SAMPLE_REASON_FIFO ||
        !(sample->status & COBBA_RF_SAMPLE_STATUS_FIFO) ||
        (sample->status & (COBBA_RF_SAMPLE_STATUS_CAPTURE |
                           COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC |
                           COBBA_RF_SAMPLE_STATUS_DIRECT |
                           COBBA_RF_SAMPLE_STATUS_DISABLED)) ||
        cobba_rf_fcch_sample_eligibility_reason(sample) !=
            COBBA_RF_FCCH_ELIGIBILITY_NONE) {
        physical_consumption_clear(acquisition);
        return;
    }

    stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    if (ledger->valid && ledger->last_qs != UINT64_MAX &&
        sample->source_qs == ledger->last_qs + 1u &&
        ledger->owner_epoch == signal->owner_epoch &&
        ledger->counter_epoch == signal->counter_epoch &&
        ledger->stream_epoch == stream_epoch &&
        ledger->reset_generation == acquisition->fcch_reset_generation &&
        ledger->source_arfcn == sample->source_arfcn &&
        ledger->source == (uint8_t)sample->source) {
        ledger->last_qs = sample->source_qs;
        return;
    }

    /* A discontinuity or identity rebind starts a new contiguous span at the
     * current read. Earlier coordinates are no longer queryable. */
    memset(ledger, 0, sizeof *ledger);
    ledger->first_qs = sample->source_qs;
    ledger->last_qs = sample->source_qs;
    ledger->owner_epoch = signal->owner_epoch;
    ledger->counter_epoch = signal->counter_epoch;
    ledger->stream_epoch = stream_epoch;
    ledger->reset_generation = acquisition->fcch_reset_generation;
    ledger->source_arfcn = sample->source_arfcn;
    ledger->source = (uint8_t)sample->source;
    ledger->valid = 1u;
}

int cobba_rf_physical_consumption_covers(
    const CobbaRadioAcquisition *acquisition,
    uint64_t first_qs, uint64_t last_qs,
    uint64_t owner_epoch, uint32_t counter_epoch,
    uint32_t stream_epoch, uint64_t reset_generation,
    uint16_t source_arfcn, CobbaRfFcchPhysicalSource source)
{
    const CobbaRfPhysicalConsumptionLedger *ledger;

    if (!acquisition || first_qs > last_qs)
        return 0;
    ledger = &acquisition->physical_consumption;
    return ledger->valid &&
           ledger->first_qs <= first_qs && ledger->last_qs >= last_qs &&
           ledger->owner_epoch == owner_epoch &&
           ledger->counter_epoch == counter_epoch &&
           ledger->stream_epoch == stream_epoch &&
           ledger->reset_generation == reset_generation &&
           ledger->source_arfcn == source_arfcn &&
           ledger->source == (uint8_t)source;
}

CobbaRfFcchEligibilityReason cobba_rf_fcch_sample_eligibility_reason(
    const CobbaRfSampleResult *sample)
{
    if (!sample ||
        !(sample->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE))
        return COBBA_RF_FCCH_ELIGIBILITY_PROVENANCE;
    if (sample->status & COBBA_RF_SAMPLE_STATUS_RX_CLOSED)
        return COBBA_RF_FCCH_ELIGIBILITY_RX_CLOSED;
    if (sample->status & COBBA_RF_SAMPLE_STATUS_UNDERRUN)
        return COBBA_RF_FCCH_ELIGIBILITY_UNDERRUN;
    if ((sample->status & COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC) ||
        sample->source == COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC ||
        sample->source == COBBA_RF_SAMPLE_SOURCE_DIRECT)
        return COBBA_RF_FCCH_ELIGIBILITY_DIAGNOSTIC_OR_DIRECT;
    if (sample->status & (COBBA_RF_SAMPLE_STATUS_FIFO_DROP |
                          COBBA_RF_SAMPLE_STATUS_SOURCE_GAP))
        return COBBA_RF_FCCH_ELIGIBILITY_DROP_OR_GAP;
    /* Only the clocked RF FIFO/capture path is authoritative.  The legacy
     * pre-clock direct generator is intentionally not allowed to publish a
     * production FCCH anchor. */
    if (sample->source != COBBA_RF_SAMPLE_SOURCE_FIFO &&
        sample->source != COBBA_RF_SAMPLE_SOURCE_CAPTURE)
        return COBBA_RF_FCCH_ELIGIBILITY_DIAGNOSTIC_OR_DIRECT;
    /* Power-scan FIFO words carry a provenance record but no timed air
     * coordinate.  They are not physical FCCH evidence. */
    if ((sample->burst == 'P' && sample->source_qs == 0u) ||
        sample->source_qs == UINT64_MAX)
        return COBBA_RF_FCCH_ELIGIBILITY_MISSING_QS;
    if (sample->source_arfcn > 1023u ||
        sample->arfcn > 1023u ||
        sample->source_arfcn != sample->arfcn ||
        (sample->lane != 'I' && sample->lane != 'Q'))
        return (sample->source_arfcn > 1023u ||
                sample->arfcn > 1023u ||
                sample->source_arfcn != sample->arfcn)
             ? COBBA_RF_FCCH_ELIGIBILITY_INVALID_ARFCN
             : COBBA_RF_FCCH_ELIGIBILITY_NON_IQ;
    return COBBA_RF_FCCH_ELIGIBILITY_NONE;
}

const char *cobba_rf_fcch_eligibility_reason_name(
    CobbaRfFcchEligibilityReason reason)
{
    switch (reason) {
    case COBBA_RF_FCCH_ELIGIBILITY_NONE: return "none";
    case COBBA_RF_FCCH_ELIGIBILITY_PROVENANCE: return "provenance";
    case COBBA_RF_FCCH_ELIGIBILITY_RX_CLOSED: return "rx-closed";
    case COBBA_RF_FCCH_ELIGIBILITY_UNDERRUN: return "underrun";
    case COBBA_RF_FCCH_ELIGIBILITY_DIAGNOSTIC_OR_DIRECT:
        return "diagnostic/direct";
    case COBBA_RF_FCCH_ELIGIBILITY_DROP_OR_GAP: return "drop/gap";
    case COBBA_RF_FCCH_ELIGIBILITY_MISSING_QS: return "missing-qs";
    case COBBA_RF_FCCH_ELIGIBILITY_INVALID_ARFCN:
        return "invalid/mismatched-arfcn";
    case COBBA_RF_FCCH_ELIGIBILITY_NON_IQ: return "non-iq";
    default: return "unknown";
    }
}

void fcch_eligibility_observe(
    const CobbaRadioFcchSignal *signal,
    const CobbaRfSampleResult *sample,
    uint32_t current_capture_epoch,
    uint32_t current_fifo_generation,
    CobbaRfFcchEligibilityReason reason)
{
    Dsp54FcchEligibilityEvent event;

    if (!signal || !sample || reason == COBBA_RF_FCCH_ELIGIBILITY_NONE)
        return;
    memset(&event, 0, sizeof event);
    event.reason = cobba_rf_fcch_eligibility_reason_name(reason);
    event.owner_epoch = signal->owner_epoch;
    event.counter_epoch = signal->counter_epoch;
    event.capture_epoch = sample->capture_epoch
                        ? sample->capture_epoch : current_capture_epoch;
    event.fifo_generation = sample->source_block
                          ? sample->source_block : current_fifo_generation;
    event.fifo_dropped = sample->fifo_dropped;
    event.fifo_underruns = sample->fifo_underruns;
    event.source_qs = sample->source_qs;
    event.arfcn = sample->arfcn;
    event.source_arfcn = sample->source_arfcn;
    event.status = sample->status;
    event.source = (uint8_t)sample->source;
    event.burst = sample->burst ? sample->burst : '-';
    event.lane = sample->lane ? sample->lane : '-';
    dsp54_rf_signal_join_fcch_eligibility_observe(&event);
}

void fcch_pending_store(CobbaRadioFcchSignal *signal,
                               const CobbaRfSampleResult *sample,
                               uint32_t capture_epoch,
                               uint32_t fifo_generation)
{
    signal->pending_valid = 1u;
    signal->pending_qs = sample->source_qs;
    signal->pending_arfcn = sample->source_arfcn;
    signal->pending_capture_epoch = sample->capture_epoch
                                  ? sample->capture_epoch : capture_epoch;
    signal->pending_source_block = sample->source_block
                                 ? sample->source_block : fifo_generation;
    signal->pending_source = (uint8_t)sample->source;
    signal->pending_lane = sample->lane;
    if (sample->lane == 'I')
        signal->pending_i = (int16_t)sample->value;
    else
        signal->pending_q = (int16_t)sample->value;
}

void fcch_last_sample_store(CobbaRadioFcchSignal *signal,
                                   const CobbaRfSampleResult *sample,
                                   uint32_t capture_epoch,
                                   uint32_t fifo_generation)
{
    signal->last_sample_qs = sample->source_qs;
    signal->last_sample_capture_epoch = capture_epoch;
    signal->last_sample_source_block = fifo_generation;
    signal->last_sample_arfcn = sample->source_arfcn;
    signal->last_sample_source = (uint8_t)sample->source;
    signal->last_sample_lane = sample->lane;
    signal->last_sample_valid = 1u;
}

/* fifo_block_generation identifies a normal 32-word hardware edge.  It is
 * allowed to advance once between adjacent physical words: the qS/lane
 * continuity below proves that the pair straddles a real block boundary. */
int fcch_fifo_generation_contiguous(uint32_t previous,
                                           uint32_t current)
{
    return current == previous ||
           (previous != UINT32_MAX && current == previous + 1u);
}
/* Classify only authoritative physical samples.  A forward qS/block gap,
 * capture transport epoch change, or lane discontinuity loses continuity but
 * does not retire accepted FCCH evidence.  An ARFCN/source rebind or air
 * coordinate rollback is a real acquisition boundary. */
FcchSampleRelation fcch_sample_relation(
    uint64_t previous_qs, uint16_t previous_arfcn, uint8_t previous_source,
    uint32_t previous_capture_epoch, uint32_t previous_source_block,
    char previous_lane, const CobbaRfSampleResult *sample,
    uint32_t capture_epoch, uint32_t fifo_generation)
{
    if (!sample)
        return FCCH_SAMPLE_RUN_GAP;
    if (sample->source_arfcn != previous_arfcn ||
        (uint8_t)sample->source != previous_source)
        return FCCH_SAMPLE_FULL_REBIND;
    if (previous_qs == UINT64_MAX || sample->source_qs <= previous_qs)
        return FCCH_SAMPLE_FULL_REBIND;
    if (sample->source_qs != previous_qs + 1u ||
        previous_capture_epoch != capture_epoch ||
        !fcch_fifo_generation_contiguous(previous_source_block,
                                         fifo_generation) ||
        previous_lane == sample->lane)
        return FCCH_SAMPLE_RUN_GAP;
    return FCCH_SAMPLE_CONTIGUOUS;
}

int fcch_preserved_state_rebind(
    const CobbaRadioFcchSignal *signal,
    const CobbaRfSampleResult *sample)
{
    if (!signal || !sample)
        return 0;
    if (signal->candidate_valid &&
        (signal->candidate_owner_epoch != signal->owner_epoch ||
         signal->candidate_counter_epoch != signal->counter_epoch ||
         signal->candidate_arfcn != sample->source_arfcn ||
         signal->candidate_source != (uint8_t)sample->source ||
         sample->source_qs <= signal->candidate_qs))
        return 1;
    if (signal->anchor_valid &&
        (signal->anchor_owner_epoch != signal->owner_epoch ||
         signal->anchor_counter_epoch != signal->counter_epoch ||
         signal->anchor_stream_epoch != signal->counter_epoch ||
         signal->anchor_arfcn != sample->source_arfcn ||
         signal->anchor_source != (uint8_t)sample->source ||
         sample->source_qs <= signal->anchor_qs))
        return 1;
    return 0;
}
