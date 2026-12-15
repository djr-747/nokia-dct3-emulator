/* Machine snapshot API: declarations for the whole-RF-state snapshot
 * serializer owned by src/machine. Included by the mad2/cobba.h umbrella;
 * consumers migrate to this header directly. Current and supported older
 * schemas are checked against their exact field-image sizes. */

#ifndef MACHINE_COBBA_SNAPSHOT_H
#define MACHINE_COBBA_SNAPSHOT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Forward-declared owned state (umbrella-owned until the Phase 10 move). */
#ifndef COBBA_RF_STATE_TYPEDEF
#define COBBA_RF_STATE_TYPEDEF
typedef struct CobbaRfState CobbaRfState;
#endif

/* Whole-RF-state snapshot (whole-machine resume support). Raw host-endian
 * bytes; env-derived knobs are captured as resolved values. */
uint32_t cobba_rf_snapshot_version(void);
size_t   cobba_rf_snapshot_size(void);
size_t   cobba_rf_snapshot_scan_cell_bytes(void);
int      cobba_rf_snapshot_accepts(uint32_t version, size_t len);
/* Save returns the byte count, or -1 when buf/len are too small. */
int      cobba_rf_snapshot_save(CobbaRfState *st, void *buf, size_t len);
/* Load returns 0 for an exact current or supported single-cell image.
 * Preserve queued work and cursors only when their local peer also loads. */
int cobba_rf_snapshot_load(CobbaRfState *st, const void *buf, size_t len,
                           bool have_local_peer);

struct CobbaRfOwner;
/* Validate the saved audio binding before changing the live machine. */
bool cobba_rf_snapshot_peer_audio_matches(const struct CobbaRfOwner *owner,
                                           const void *buf, size_t len,
                                           unsigned frame_count);

#endif
