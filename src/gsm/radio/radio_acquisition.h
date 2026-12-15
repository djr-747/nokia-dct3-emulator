#ifndef GSM_RADIO_RADIO_ACQUISITION_H
#define GSM_RADIO_RADIO_ACQUISITION_H

#include <stdint.h>
#include <stddef.h>

#include "gsm/radio/gsm_radio_fcch_detector.h"

struct CobbaRadioAcquisition;

/* Small signal-only SCH classification contract shared by the RF producer
 * bridge and the standalone waveform classifier. */
typedef struct CobbaRfSchMatch {
    size_t burst_offset_qs;
    uint16_t confidence_q15;
    uint16_t margin_q15;
    uint8_t orientation;
    uint8_t sample_phase;
} CobbaRfSchMatch;

typedef enum CobbaRfSchResult {
    COBBA_RF_SCH_NO_MATCH = 0,
    COBBA_RF_SCH_MATCH = 1,
    COBBA_RF_SCH_BAD_ARGUMENT = -1,
} CobbaRfSchResult;

CobbaRfSchResult cobba_rf_sch_classify_qs(
    const int16_t *serialized_iq_qs, size_t qs_count,
    CobbaRfSchMatch *match);
/* Slice the 148 hard symbols at a previously classified SCH burst start. */
void cobba_rf_sch_slice(const int16_t burst[592], const CobbaRfSchMatch *match,
                        uint8_t bits[148]);
/* Recover the 114 data bits of a normal burst using its training sequence. */
int cobba_rf_normal_read_qs(const int16_t *samples, size_t count, unsigned tsc,
                            int8_t soft[114]);
/* Also recover the stealing flags in RF order (H_l bit 0, H_u bit 1). */
int cobba_rf_normal_read_stealing_qs(const int16_t *samples, size_t count,
                                     unsigned tsc, int8_t soft[114], uint8_t *steal);

/* Begin a fresh tuner/acquisition run while retaining any confirmed physical
 * FCCH lattice as holdover.  The generic radio layer supplies only its live
 * host/air coordinates; the production detector owns the reset details. */
void gsm_radio_fcch_tune_reset(struct CobbaRadioAcquisition *acquisition,
                               uint64_t host_cycle, uint64_t air_qs);

/* Production-owned signal detector state.  This is deliberately separate
 * from the host/diagnostic observer contexts: the latter may be absent,
 * rebound, or fed admitted evidence, while this state follows the receiver
 * acquisition lifetime.  No field here changes the returned RF sample or
 * advances a clock. */
typedef struct CobbaRadioFcchSignal {
    GsmRadioFcchDetector detector;
    uint64_t owner_epoch;
    /* Stable physical-stream epoch: changes only on acquisition/owner/counter
     * rebind or an authoritative ARFCN/source/air-coordinate boundary,
     * never on delivery gaps or normal FIFO block edges. */
    uint32_t counter_epoch;
    uint64_t pending_qs;
    int16_t pending_i;
    int16_t pending_q;
    uint16_t pending_arfcn;
    uint32_t pending_capture_epoch;
    uint32_t pending_source_block;
    uint8_t pending_source;
    char pending_lane;
    uint64_t last_sample_qs;
    uint32_t last_sample_capture_epoch;
    uint32_t last_sample_source_block;
    uint16_t last_sample_arfcn;
    uint8_t last_sample_source;
    char last_sample_lane;
    uint32_t seen_fifo_dropped;
    uint32_t seen_fifo_underruns;
    /* A physically generated but consumer-hidden PA09 block has already
     * advanced the production detector.  Reads of that same committed block
     * consume these suppression bits instead of replaying detector input. */
    uint64_t hidden_feed_first_qs;
    uint32_t hidden_feed_capture_epoch;
    uint32_t hidden_feed_source_block;
    uint64_t hidden_feed_owner_epoch;
    uint32_t hidden_feed_counter_epoch;
    uint16_t hidden_feed_arfcn;
    uint8_t hidden_feed_source;
    uint32_t hidden_feed_mask;
    uint64_t candidate_qs;
    int32_t candidate_phase_residual_q4;
    int64_t candidate_residual_qs;
    uint32_t candidate_confidence;
    uint16_t candidate_arfcn;
    uint32_t candidate_capture_epoch;
    uint32_t candidate_source_block;
    uint64_t candidate_owner_epoch;
    uint32_t candidate_counter_epoch;
    uint8_t candidate_source;
    /* A single non-lattice FCCH edge must not destroy the confirmed signal
     * lattice.  Keep its physical identity separately from candidate_*;
     * promotion requires a second matching interval of the same duration. */
    uint64_t conflict_qs;
    uint64_t conflict_period_qs;
    int32_t conflict_phase_residual_q4;
    int64_t conflict_residual_qs;
    uint32_t conflict_confidence;
    uint16_t conflict_arfcn;
    uint32_t conflict_capture_epoch;
    uint64_t conflict_owner_epoch;
    uint32_t conflict_counter_epoch;
    uint8_t conflict_source;
    uint8_t conflict_valid;
    uint64_t anchor_qs;
    uint64_t lattice_period_qs;
    int32_t anchor_phase_residual_q4;
    int64_t anchor_residual_qs;
    uint32_t anchor_confidence;
    uint16_t anchor_arfcn;
    uint32_t anchor_capture_epoch;
    /* Stable stream epoch consumed by phase-query equality; never a
     * source_block/per-32-word FIFO counter. */
    uint32_t anchor_stream_epoch;
    uint64_t anchor_owner_epoch;
    uint32_t anchor_counter_epoch;
    uint8_t anchor_source;
    /* Confirmed physical lattice retained across a tuner-only acquisition
     * reset.  This is deliberately separate from the active detector and
     * current P03/counter identity: a later query may use it only after
     * rebinding those current epochs and proving the same physical source. */
    uint64_t holdover_anchor_qs;
    uint64_t holdover_period_qs;
    int32_t holdover_phase_residual_q4;
    int64_t holdover_residual_qs;
    uint32_t holdover_confidence;
    uint16_t holdover_arfcn;
    uint32_t holdover_lattice_epoch;
    uint64_t holdover_last_source_qs;
    uint8_t holdover_source;
    /* A held lattice is not queryable immediately after a tuner reset.
     * These epochs are stamped only by a new physical sample from the same
     * source; query compares them with the current acquisition identity. */
    uint64_t holdover_validation_owner_epoch;
    uint32_t holdover_validation_counter_epoch;
    uint8_t detector_ready;
    uint8_t pending_valid;
    uint8_t last_sample_valid;
    uint8_t counters_valid;
    uint8_t candidate_valid;
    uint8_t anchor_valid;
    uint8_t holdover_valid;
} CobbaRadioFcchSignal;

/* A contiguous span of P27 source coordinates that have actually been
 * consumed from the physical receiver FIFO.  The identity is deliberately
 * independent of detector candidate/lattice state so a later classifier can
 * ask whether its exact source interval has already passed the consumer. */
typedef struct CobbaRfPhysicalConsumptionLedger {
    uint64_t first_qs;
    uint64_t last_qs;
    uint64_t owner_epoch;
    uint64_t reset_generation;
    uint32_t counter_epoch;
    uint32_t stream_epoch;
    uint16_t source_arfcn;
    uint8_t source;
    uint8_t valid;
} CobbaRfPhysicalConsumptionLedger;

typedef struct CobbaRadioAcquisition {
    /* Monotonic identity for authoritative FCCH acquisition resets.  It is
     * deliberately outside fcch_signal so clearing detector state cannot
     * erase the lifetime boundary observed by the PA09 bridge. */
    uint64_t fcch_reset_generation;
    uint64_t last_fcch_qs;
    int last_fcch_valid;
    uint64_t fcch_reference_qs;
    int fcch_reference_valid;
    uint64_t detector_local_qs;
    uint64_t detector_local_cycle;
    uint16_t detector_now_block, detector_target_block;
    uint64_t detector_air_qs;
    /* Acquisition control: FCCH/xCCH arm switches, SCH capture arm,
     * post-acquisition gain latch, FCCH hunt engine, and the detector
     * synced flag; persisted in the whole RF snapshot. */
    int fcch_on, xcch_on, xcch_pending, xcch_next;
    int sch_capture_armed;
    int agc_settled;
    int rpf, fcch_step, fcch_len, iqmode;
    int detector_synced;
    CobbaRadioFcchSignal fcch_signal;
    CobbaRfPhysicalConsumptionLedger physical_consumption;
} CobbaRadioAcquisition;

#endif
