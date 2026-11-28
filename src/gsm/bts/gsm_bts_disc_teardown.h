#ifndef GSM_BTS_DISC_TEARDOWN_H
#define GSM_BTS_DISC_TEARDOWN_H

#include <stdint.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio.h"

/* Deferred DISC teardown owns the one-shot FACCH/UA release boundary.  The
 * BTS ledger remains the state owner; these functions only operate on the
 * caller's typed state and never retain a second transaction token. */
void rf_disc_mo_deferred_teardown(GsmBtsState *bts,
                                  CobbaRadio *radio,
                                  CobbaObserverState *obs,
                                  int bts_on, int bts_locked,
                                  uint64_t now_s,
                                  int preserve_history);
void rf_disc_complete_teardown(GsmBtsState *bts, CobbaRadio *radio,
                               CobbaObserverState *obs, int bts_on,
                               int bts_locked, uint64_t now_s);

#endif /* GSM_BTS_DISC_TEARDOWN_H */
