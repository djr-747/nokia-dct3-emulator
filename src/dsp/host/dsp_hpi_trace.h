#ifndef DSP_HOST_HPI_TRACE_H
#define DSP_HOST_HPI_TRACE_H

#include <stdint.h>

/* Value-only records for the bounded HPI diagnostic probes.  The C54x bridge
 * owns the address gate, host-cycle windows, quotas, and shared-window reads;
 * this port carries copied words to the harness policy/formatter. */
#define DSP_HPI_TRACE_MAX_WORDS 12u

typedef enum DspHpiTraceKind {
    DSP_HPI_TRACE_MOTCH_HPI = 0,
} DspHpiTraceKind;

typedef struct DspHpiTraceEvent {
    DspHpiTraceKind kind;
    uint64_t host_cycle;
    uint16_t tail_old;
    uint16_t tail_new;
    uint16_t delta;
    uint16_t word_count;
    uint16_t first_word;
    uint8_t op;
    uint8_t length;
    uint8_t truncated;
    uint16_t words[DSP_HPI_TRACE_MAX_WORDS];
} DspHpiTraceEvent;

/* Policy is sampled once per process with MO_TCH_DIAG empty/unset semantics. */
int dsp_hpi_trace_motch_start(uint64_t *start_cycle);

/* Synchronously format one copied event; no event pointer is retained. */
void dsp_hpi_trace_emit(const DspHpiTraceEvent *event);

#endif /* DSP_HOST_HPI_TRACE_H */
