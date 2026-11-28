/* COBBA RF contract snapshot API (refactor Phase 9B-9): declarations for
 * the bounded cross-domain diagnostics snapshots owned by
 * src/harness/diagnostics/contract.c.  Included by the compatibility
 * umbrella; consumers migrate to this header directly. The snapshots are
 * value-only so callers cannot mutate the RF model while recording an
 * event boundary. */
#ifndef HARNESS_DIAGNOSTICS_CONTRACT_H
#define HARNESS_DIAGNOSTICS_CONTRACT_H

#include "gsm/radio/radio_contract.h"

/* Forward-declared owned state (umbrella-owned until the Phase 10 move). */
#ifndef COBBA_RF_STATE_TYPEDEF
#define COBBA_RF_STATE_TYPEDEF
typedef struct CobbaRfState CobbaRfState;
#endif
#ifndef COBBA_RF_OWNER_TYPEDEF
#define COBBA_RF_OWNER_TYPEDEF
typedef struct CobbaRfOwner CobbaRfOwner;
#endif

/* Read-only contract snapshot for bounded cross-domain diagnostics.
 * `sample_seq` is the monotonically advancing RF quarter-symbol/sample
 * counter; it advances when the front-end clocks air time, never merely
 * because the DSP reads port 0x27. */
void cobba_rf_contract_state(CobbaRfOwner *o, CobbaRfContractState *out);

/* Side-effect-free contract snapshot for diagnostics.  Unlike
 * cobba_rf_contract_state(), this seam never initializes RF or refreshes the
 * cached air cursor; before RF initialization it writes an all-zero snapshot.
 */
void cobba_rf_contract_peek_state(CobbaRfOwner *o, CobbaRfContractState *out);

/* Side-effect-free serving-bit fast path for registration diagnostics.
 * Reports only (timeline, locked, frozen); never initializes RF or refreshes
 * the air cursor. As with the other snapshots, synchronize with the device
 * owner before reading live state. */
void cobba_rf_contract_serving_bits(const CobbaRfOwner *o, unsigned *timeline,
                                    unsigned *locked, unsigned *frozen);

#endif
