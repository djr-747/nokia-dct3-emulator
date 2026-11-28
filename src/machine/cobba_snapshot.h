/* Machine snapshot API: declarations for the whole-RF-state snapshot
 * serializer owned by src/machine. Included by the mad2/cobba.h umbrella;
 * consumers migrate to this header directly. Single current schema: the
 * section is an exact-size field image, accepted only at its live size. */

#ifndef MACHINE_COBBA_SNAPSHOT_H
#define MACHINE_COBBA_SNAPSHOT_H

#include <stddef.h>

/* Forward-declared owned state (umbrella-owned until the Phase 10 move). */
#ifndef COBBA_RF_STATE_TYPEDEF
#define COBBA_RF_STATE_TYPEDEF
typedef struct CobbaRfState CobbaRfState;
#endif

/* Whole-RF-state snapshot (whole-machine resume support). Raw host-endian
 * bytes; env-derived knobs are captured as resolved values. */
uint32_t cobba_rf_snapshot_version(void);
size_t   cobba_rf_snapshot_size(void);
/* Save returns the byte count, or -1 when buf/len are too small. */
int      cobba_rf_snapshot_save(CobbaRfState *st, void *buf, size_t len);
/* Load returns 0, or -1 on bad version/size. Refuses to approximate: only
 * the exact current size loads. */
int      cobba_rf_snapshot_load(CobbaRfState *st, const void *buf, size_t len);

#endif
