/* Private C54x backend layout shared by the wrapper and native-only helpers. */
#ifndef DSP54_BACKEND_INTERNAL_H
#define DSP54_BACKEND_INTERNAL_H

#include "dct3_dsp54.h"
#include "calypso_c54x.h"

#define DSP_RESET_ENTRY 0x0F00u   /* real reset target (vector @0xFF80 -> 0x0F00) */
#define DSP54_HPI_OBS_PENDCAP 16384u   /* observer pending FIFO (power of 2: mask indexing) */
#define DSP54_HPI_OBS_PENDMASK (DSP54_HPI_OBS_PENDCAP - 1u)

/* Internal lifecycle seam for the HPI observer's process-exit report target. */
void dsp54_hpi_observe_forget(Dsp54 *d);

struct Dsp54 {
    C54xState *s;
    uint16_t   api_ram[C54X_API_SIZE];          /* Calypso 0x0800 window backing store */
    uint16_t (*port_read)(void *, uint16_t);
    void     (*port_write)(void *, uint16_t, uint16_t);
    void     (*port_write_with_pc)(void *, uint16_t, uint16_t, uint16_t);
    void      *opaque;
    uint64_t   hpi_stall_pending;  /* HPI conflict-stall: recorded, not yet debited */
    uint64_t   hpi_conflicts_total;/* HPI conflict-stall observer: DSP cycles stalled, cumulative */
    /* HPI conflict OBSERVER (measurement only; all zero unless enabled). */
    int        hpi_obs_on;
    /* W4: reporting subscription. Record path (pending FIFO, stalls, ring
     * touches) always runs; reporting counters/buckets/atexit advance only
     * while this is set (explicit request, not the record gate). Defaults
     * off (calloc); the OBSERVE knob and tests opt in. */
    int        hpi_report_on;
    uint32_t   hpi_obs_pending[DSP54_HPI_OBS_PENDCAP]; /* stamped host-write boundaries B (FIFO) */
    uint8_t    hpi_obs_pending_origin[DSP54_HPI_OBS_PENDCAP]; /* per-stamp origin (lockstep w/ above) */
    uint32_t   hpi_obs_pend_head;      /* pop index (monotonic; masked) */
    uint32_t   hpi_obs_pend_count;
    uint64_t   hpi_obs_true_total;     /* resolved TRUE same-cycle conflicts */
    uint64_t   hpi_obs_true_host;      /* ...from HOST-origin stamps (origin-exact stalls) */
    uint64_t   hpi_obs_true_internal;  /* ...from DSP-origin stamps (counted, never stalled) */
    uint64_t   hpi_obs_true_prev;      /* ...with the B-1 neighbor touching */
    uint64_t   hpi_obs_true_next;      /* ...with the B neighbor touching */
    uint64_t   hpi_obs_nonconf;        /* resolved, neither neighbor touched */
    uint64_t   hpi_obs_unknown;        /* resolved against an evicted ring window */
    uint64_t   hpi_obs_dropped;        /* stamped while the pending queue was full */
    uint64_t   hpi_obs_discarded;      /* dropped while held (HOM analog) */
    uint64_t   hpi_obs_sup_recorded;   /* superset record events (write-time) */
    uint64_t   hpi_obs_sup_bucketed;   /* ...already attributed to buckets */
    uint64_t   hpi_obs_last_host;      /* host cycle of the most recent slice end */
    uint64_t   hpi_obs_true_bkt[DSP54_HPI_OBS_NBUCKETS];
    uint64_t   hpi_obs_sup_bkt[DSP54_HPI_OBS_NBUCKETS];
};

#endif /* DSP54_BACKEND_INTERNAL_H */
