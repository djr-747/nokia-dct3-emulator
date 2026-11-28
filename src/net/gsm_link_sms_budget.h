/* Relative SMS validity uses native monotonic time, never handset time or an
 * independently skewed client UTC clock. Pure arithmetic, no clock syscall. */
#ifndef GSM_LINK_SMS_BUDGET_H
#define GSM_LINK_SMS_BUDGET_H
#include <stdint.h>
#define GSM_LINK_SMS_BUDGET_MAX_MS UINT64_C(259200000)

/* Capture sent_ms before admitting the sole outstanding FETCH to stream 4.
 * remaining_ms is calculated inside the server's storage transaction. Charging
 * the entire request round trip is conservative, including queued transport,
 * SQLite work, COMMIT and delayed reply consumption. The output is unchanged
 * on failure. Do not persist/reuse this deadline across process incarnations. */
int gsm_link_sms_budget_deadline(uint64_t sent_ms, uint64_t remaining_ms,
                                uint64_t now_ms, uint64_t *deadline_ms);
#endif
