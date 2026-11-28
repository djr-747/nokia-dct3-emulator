#include "hw/cobba/cobba_rf_fcch.h"
#include "hw/cobba/cobba_rf_fcch_internal.h"

#include <stdint.h>

#include "mad2/cobba.h"

static int fcch_physical_source(uint8_t source)
{
    return source == COBBA_RF_SAMPLE_SOURCE_FIFO ||
           source == COBBA_RF_SAMPLE_SOURCE_CAPTURE;
}

static int fcch_block_was_just_fed(
    const CobbaRadioFcchSignal *signal, uint64_t first_qs,
    uint32_t capture_epoch, uint32_t source_block, uint16_t arfcn,
    uint8_t source)
{
    return signal && signal->last_sample_valid &&
        first_qs <= UINT64_MAX - 31u &&
        signal->last_sample_qs == first_qs + 31u &&
        signal->last_sample_capture_epoch == capture_epoch &&
        signal->last_sample_source_block == source_block &&
        signal->last_sample_arfcn == arfcn &&
        signal->last_sample_source == source;
}

static int fcch_feed_complete_block(
    CobbaRadioAcquisition *acquisition,
    const struct CobbaRfSampleResult *samples, unsigned count,
    uint32_t current_capture_epoch, uint32_t current_fifo_generation,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    CobbaRadioFcchSignal *signal;
    uint64_t first_qs;
    uint32_t capture_epoch, source_block;
    uint16_t arfcn;
    uint8_t source;

    if (!acquisition || !samples || count != 32u)
        return 0;
    signal = &acquisition->fcch_signal;
    if (signal->hidden_feed_mask)
        return 0;
    first_qs = samples[0].source_qs;
    capture_epoch = samples[0].capture_epoch
                  ? samples[0].capture_epoch : current_capture_epoch;
    source_block = samples[0].source_block
                 ? samples[0].source_block : current_fifo_generation;
    arfcn = samples[0].source_arfcn;
    source = (uint8_t)samples[0].source;
    if (first_qs > UINT64_MAX - 31u || arfcn > 1023u ||
        !fcch_physical_source(source) || !source_block)
        return 0;
    for (unsigned i = 0; i < count; ++i) {
        const CobbaRfSampleResult *sample = &samples[i];
        if (sample->source_qs != first_qs + i ||
            sample->source_arfcn != arfcn || sample->source != source ||
            (sample->capture_epoch ? sample->capture_epoch
                                   : current_capture_epoch) != capture_epoch ||
            (sample->source_block ? sample->source_block
                                  : current_fifo_generation) != source_block ||
            (sample->lane != 'I' && sample->lane != 'Q') ||
            cobba_rf_fcch_sample_eligibility_reason(sample) !=
                COBBA_RF_FCCH_ELIGIBILITY_NONE)
            return 0;
    }
    if (!fcch_block_was_just_fed(signal, first_qs, capture_epoch,
                                 source_block, arfcn, source)) {
        for (unsigned i = 0; i < count; ++i)
            cobba_rf_fcch_feed_at(acquisition, &samples[i],
                                  current_capture_epoch,
                                  current_fifo_generation, coordinate);
    }
    signal = &acquisition->fcch_signal;
    signal->hidden_feed_first_qs = first_qs;
    signal->hidden_feed_capture_epoch = capture_epoch;
    signal->hidden_feed_source_block = source_block;
    signal->hidden_feed_owner_epoch = signal->owner_epoch;
    signal->hidden_feed_counter_epoch = signal->counter_epoch;
    signal->hidden_feed_arfcn = arfcn;
    signal->hidden_feed_source = source;
    signal->hidden_feed_mask = UINT32_MAX;
    return 1;
}
int cobba_rf_fcch_feed_hidden_block(
    CobbaRadioAcquisition *acquisition,
    const struct CobbaRfSampleResult *samples, unsigned count,
    uint32_t current_capture_epoch, uint32_t current_fifo_generation,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    return fcch_feed_complete_block(acquisition, samples, count,
        current_capture_epoch, current_fifo_generation, coordinate);
}

int cobba_rf_fcch_retire_hidden_block(
    CobbaRadioAcquisition *acquisition, uint64_t first_qs, unsigned count,
    uint32_t capture_epoch, uint32_t source_block,
    uint64_t owner_epoch, uint32_t counter_epoch, uint16_t source_arfcn,
    CobbaRfFcchPhysicalSource source)
{
    CobbaRadioFcchSignal *signal;

    if (!acquisition || count != 32u || !source_block ||
        !owner_epoch || !counter_epoch || source_arfcn > 1023u ||
        !fcch_physical_source((uint8_t)source))
        return 0;
    signal = &acquisition->fcch_signal;
    if (signal->hidden_feed_mask != UINT32_MAX ||
        signal->hidden_feed_first_qs != first_qs ||
        signal->hidden_feed_capture_epoch != capture_epoch ||
        signal->hidden_feed_source_block != source_block ||
        signal->hidden_feed_owner_epoch != owner_epoch ||
        signal->hidden_feed_counter_epoch != counter_epoch ||
        signal->hidden_feed_arfcn != source_arfcn ||
        signal->hidden_feed_source != (uint8_t)source)
        return 0;
    fcch_hidden_feed_clear(signal);
    return 1;
}

int cobba_rf_fcch_validate_physical_source(
    CobbaRadioAcquisition *acquisition,
    CobbaRfFcchPhysicalSource source, uint16_t source_arfcn,
    uint64_t source_qs, uint64_t owner_epoch, uint32_t counter_epoch)
{
    CobbaRadioFcchSignal *signal;

    if (!acquisition)
        return 0;
    signal = &acquisition->fcch_signal;
    /* A producer block is already complete and provenance-checked at this
     * seam.  Do not feed it back through the detector or advance the held
     * source floor: the acquisition-origin request still names word zero of
     * that block and must remain queryable before P27 consumes it. */
    if (!fcch_holdover_source_metadata_valid(
            signal, (uint8_t)source, source_arfcn, source_qs,
            owner_epoch, counter_epoch, 32u,
            "holdover-producer-rebind", NULL))
        return 0;
    signal->holdover_validation_owner_epoch = owner_epoch;
    signal->holdover_validation_counter_epoch = counter_epoch;
    return 1;
}
