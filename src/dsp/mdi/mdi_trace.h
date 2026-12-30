/* MDILOG observes the MDISND (MCU to DSP) and MDIRCV (DSP to MCU)
 * rings after a grant. Tails publish a length, opcode and payload. Heads
 * consume them. Both cursors are absolute HPI word indices. A payload
 * may straddle the wrap, as seen on the 3410 v5.46.
 *
 * Level 1 logs records. Level 2 also logs consumption. Default off. */
#ifndef MAD2_MDI_TRACE_H
#define MAD2_MDI_TRACE_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "dsp/host/dsp_mdi_trace.h"

struct Mad2;

/* Read one byte at an MCU address through a backend's ring mapping. */
typedef uint8_t (*MdiPeekFn)(const struct Mad2* m, void* ctx, uint32_t mcu_addr);

/* C54x owns the send payload and its DSP clock. Its MCU mirror still
 * follows both heads and can report a distinct receive publication. */
typedef enum MdiTraceSource {
    MDI_VIEW_HLE_RAM,
    MDI_VIEW_C54X_RAM,
    MDI_VIEW_C54X_HPI,
} MdiTraceSource;

/* Pair the local clock with the other processor's grant boundary.
 * A worker can execute well behind the MCU that issued the grant. */
typedef struct MdiTraceView {
    MdiTraceSource source;
    uint64_t peer_step;
} MdiTraceView;

typedef MdiCursorSnapshot MdiTrace;

int mdi_trace_level(void);
void mdi_trace_origin_fields(const struct Mad2 *m, bool cosim, char *out, size_t n);

/* The MCU mirror shares one coherent sample with the D2M observer.
 * The result belongs to this view and lasts until its next poll. */
const MdiCursorSnapshot *mdi_trace_poll_mcu(const struct Mad2 *m, MdiTrace *last,
                                            MdiTraceView view);

/* A backend with no grant sample reads its four cursors through peek. */
void mdi_trace_poll_snapshot(const struct Mad2 *m, MdiTrace *last, MdiTraceView view,
                             MdiPeekFn peek, void *ctx, const MdiCursorSnapshot *sample);

#endif
