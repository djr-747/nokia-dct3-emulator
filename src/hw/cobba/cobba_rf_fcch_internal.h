#ifndef HW_COBBA_RF_FCCH_INTERNAL_H
#define HW_COBBA_RF_FCCH_INTERNAL_H

#include "hw/cobba/cobba_rf_fcch.h"
#include "mad2/cobba.h"

typedef enum FcchSampleRelation {
    FCCH_SAMPLE_CONTIGUOUS = 0,
    FCCH_SAMPLE_RUN_GAP,
    FCCH_SAMPLE_FULL_REBIND
} FcchSampleRelation;

void fcch_eligibility_observe(const CobbaRadioFcchSignal *, const CobbaRfSampleResult *, uint32_t, uint32_t, CobbaRfFcchEligibilityReason);
void fcch_pending_store(CobbaRadioFcchSignal *, const CobbaRfSampleResult *, uint32_t, uint32_t);
void fcch_last_sample_store(CobbaRadioFcchSignal *, const CobbaRfSampleResult *, uint32_t, uint32_t);
int fcch_fifo_generation_contiguous(uint32_t, uint32_t);
FcchSampleRelation fcch_sample_relation(uint64_t, uint16_t, uint8_t, uint32_t, uint32_t, char, const CobbaRfSampleResult *, uint32_t, uint32_t);
int fcch_preserved_state_rebind(const CobbaRadioFcchSignal *, const CobbaRfSampleResult *);
int fcch_holdover_source_metadata_valid(CobbaRadioFcchSignal *, uint8_t, uint16_t, uint64_t, uint64_t, uint32_t, unsigned, const char *, const CobbaRfFcchTraceCoordinate *);
void fcch_hidden_feed_clear(CobbaRadioFcchSignal *);
void fcch_holdover_clear(CobbaRadioFcchSignal *);

#endif
