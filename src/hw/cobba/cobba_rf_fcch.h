#ifndef HW_COBBA_RF_FCCH_H
#define HW_COBBA_RF_FCCH_H

#include <stdbool.h>
#include <stdint.h>

#include "gsm/radio/radio_acquisition.h"
#include "hw/cobba/cobba_rf_phase_contract.h"

struct CobbaRfSampleResult;
struct CobbaRfOwner;

/* Physical source identities accepted by the production FCCH contract.
 * These values intentionally match CobbaRfSampleSource FIFO/CAPTURE, while
 * keeping this header independent of the wider COBBA sample API. */
typedef enum CobbaRfFcchPhysicalSource {
    COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO = 1,
    COBBA_RF_FCCH_PHYSICAL_SOURCE_CAPTURE = 2
} CobbaRfFcchPhysicalSource;

/* Accept only timed physical I/Q words for the selected channel. */
bool cobba_rf_fcch_sample_eligible(const struct CobbaRfSampleResult *sample);

/* Reset the production signal detector for a new receiver-acquisition
 * lifetime.  This is state-only: it does not touch the RF cursor, FIFO,
 * timing map, or the legacy FCCH anchor fields. */
void cobba_rf_fcch_reset(CobbaRadioAcquisition *acquisition);

/* Feed one already-constructed physical P27 result.  The sample is never
 * changed and no observer callback or environment variable is consulted. */
void cobba_rf_fcch_feed(CobbaRadioAcquisition *acquisition,
                        const struct CobbaRfSampleResult *sample,
                        uint32_t current_capture_epoch,
                        uint32_t current_fifo_generation);
/* Feed a complete physically produced block that is being kept hidden from
 * P27.  The exact samples, in producer order, enter the same production
 * detector once; a later P27 read of the committed block is recognized and
 * does not replay those samples. */
int cobba_rf_fcch_feed_hidden_block(
    CobbaRadioAcquisition *acquisition,
    const struct CobbaRfSampleResult *samples, unsigned count,
    uint32_t current_capture_epoch, uint32_t current_fifo_generation);

/* Retire duplicate-read suppression for a complete hidden block that was
 * definitively discarded rather than published to P27.  All source identity
 * fields must match; a mismatch leaves the suppression record untouched. */
int cobba_rf_fcch_retire_hidden_block(
    CobbaRadioAcquisition *acquisition, uint64_t first_qs, unsigned count,
    uint32_t capture_epoch, uint32_t source_block,
    uint64_t owner_epoch, uint32_t counter_epoch, uint16_t source_arfcn,
    CobbaRfFcchPhysicalSource source);

/* Validate a complete, already-proven physical producer window against a
 * retained lattice after a tune reset.  This is metadata-only: it does not
 * feed the detector, consume samples, advance RF/FIFO state, or alter the
 * requested source coordinate.  The producer supplies its current owner and
 * counter epochs; a successful validation stamps those epochs so the next
 * phase query may use the held lattice. */
int cobba_rf_fcch_validate_physical_source(
    CobbaRadioAcquisition *acquisition,
    CobbaRfFcchPhysicalSource source, uint16_t source_arfcn,
    uint64_t source_qs, uint64_t owner_epoch, uint32_t counter_epoch);

/* Stable stream identity for phase-query equality.  This does not advance
 * with the producer's per-block source_block value. */
uint32_t cobba_rf_fcch_stream_epoch(
    const CobbaRadioAcquisition *acquisition);

/* Record a result only when it is a genuine, contiguous physical FIFO
 * consumption. Invalid, synthetic, capture, diagnostic, or gapped results
 * retire the current span. */
void cobba_rf_physical_consumption_observe(
    CobbaRadioAcquisition *acquisition,
    const struct CobbaRfSampleResult *sample);

/* Query an exact inclusive source-qS interval under a caller-supplied stable
 * identity. All epochs, ARFCN, and source must match the recorded span. */
int cobba_rf_physical_consumption_covers(
    const CobbaRadioAcquisition *acquisition,
    uint64_t first_qs, uint64_t last_qs,
    uint64_t owner_epoch, uint32_t counter_epoch,
    uint32_t stream_epoch, uint64_t reset_generation,
    uint16_t source_arfcn, CobbaRfFcchPhysicalSource source);

typedef enum CobbaRfFcchPhaseQueryFailure {
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE = 0,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_INPUT,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_UNAVAILABLE,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NO_ANCHOR_HOLDOVER,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_REQUEST_SOURCE_FLOOR,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PERIOD,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PROJECTION,
    COBBA_RF_FCCH_PHASE_QUERY_FAILURE_VALIDITY_EXPIRY
} CobbaRfFcchPhaseQueryFailure;

const char *cobba_rf_fcch_phase_query_failure_name(
    CobbaRfFcchPhaseQueryFailure failure);

/* Read-only adapter for the production phase contract.  It copies only a
 * validated physical detector anchor and the current receive source-window
 * coordinate; it never changes RF/FIFO/clock state. */
int cobba_rf_fcch_phase_query(
    const struct CobbaRfOwner *owner, uint64_t request_qs,
    uint16_t requested_arfcn, CobbaRfFcchPhaseAnchor *anchor,
    CobbaRfPhaseRequest *request, CobbaRfPhaseProjection *projection);
int cobba_rf_fcch_phase_query_ex(
    const struct CobbaRfOwner *owner, uint64_t request_qs,
    uint16_t requested_arfcn, CobbaRfFcchPhaseAnchor *anchor,
    CobbaRfPhaseRequest *request, CobbaRfPhaseProjection *projection,
    CobbaRfFcchPhaseQueryFailure *failure);

/* Coordinate that the next ordinary 32-word physical block would expose at
 * word zero, plus the live air coordinate used for release checks.  This is
 * a production-only calculation: it mirrors the physical clock-block
 * clamp/parity rule and never consults observer/source-contiguous knobs. */
int cobba_rf_fcch_source_window_qs(
    const struct CobbaRfOwner *owner, unsigned words,
    uint64_t *window_qs, uint64_t *current_qs);

#endif /* HW_COBBA_RF_FCCH_H */
