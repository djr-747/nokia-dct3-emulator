/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef CALYPSO_C54X_COREPCWHEN_DIAG_H
#define CALYPSO_C54X_COREPCWHEN_DIAG_H

#include "calypso_c54x.h"

typedef uint16_t (*C54xCorePointerCellRead)(const C54xState *state,
                                           uint16_t address);

/* Initialize and run the exact-PC observer outside the interpreter source.
 * The caller invokes emit at the original pre-instruction boundary. */
int c54x_corepcwhen_configure(void);
void c54x_corepcwhen_reset(void);
/* Optional acquisition rows use DSP54_COREPCWHEN_DARAM as a bounded, explicit
 * comma-separated list of DARAM addresses.  There are no profile-specific
 * defaults. */
void c54x_corepcwhen_emit(const C54xState *state,
                          const C54xHostDiagOps *host_diag,
                          C54xCorePointerCellRead read_cell);

/* Bounded, read-only IDLE-entry snapshot. This remains available in lean
 * builds; output is enabled only by DSP54_IDLETRACE=1. */
void c54x_idle_trace_configure(void);
void c54x_idle_trace_emit(const C54xState *state);

#endif /* CALYPSO_C54X_COREPCWHEN_DIAG_H */
