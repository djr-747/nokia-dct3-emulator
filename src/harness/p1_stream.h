/* COBBA P1 observation stream API (refactor Phase 9B-9): declarations for
 * the normalized, read-only P1 event stream owned by src/harness/p1_stream.c.
 * Trace helpers below use only the existing bounded observer trace budget;
 * they do not change event delivery or read private DSP state. */
#ifndef HARNESS_P1_STREAM_H
#define HARNESS_P1_STREAM_H

#include <stdint.h>
#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio.h"

#ifndef COBBA_RF_OWNER_TYPEDEF
#define COBBA_RF_OWNER_TYPEDEF
typedef struct CobbaRfOwner CobbaRfOwner;
#endif

/* Normalized, read-only P1 observation stream.  The producer is serviced by
 * the existing DSP/RF slice; polling this stream never advances RF time or
 * enters the DSP bridge. */
/* Acquisition reset clears transient target/UL state while retaining stream
 * sequence and consumed ledger cursors; queued BTS completions are untouched. */
void cobba_rf_p1_stream_reset(CobbaRadio *radio);
/* Existing opt-in P1 trace helpers; no output when the shared budget is zero. */
void cobba_rf_p1_stream_trace_reset(CobbaRfOwner *o);
void cobba_rf_p1_stream_trace_stale(CobbaRfOwner *o, const CobbaRfP1Event *event, uint64_t peer_sequence);
/* Cheap process-local producer publication generation.  Consumers use this
 * to avoid rescanning unchanged ledgers; it is not emulated state. */
uint64_t cobba_rf_p1_generation(CobbaRadio *radio);
/* Establish a consumer-side provisioning barrier.  The current completed
 * ledger cursors and frozen assignment/UA identity are treated as already
 * observed, while queued UL and immutable P1 completions are discarded and
 * completion losses acknowledged. */
void cobba_rf_p1_stream_baseline(CobbaRfOwner *o);
/* A zero result guarantees a pop has no event or retirement work. */
int cobba_rf_p1_has_work(const GsmBtsState *bts, const CobbaRadio *radio);
/* Returns 1 with one causal event, 0 when empty, -1 for bad argument. */
int cobba_rf_p1_stream_pop(CobbaRfOwner *o, CobbaRfP1Event *out);

#endif
