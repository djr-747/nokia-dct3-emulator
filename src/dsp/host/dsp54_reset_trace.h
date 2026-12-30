#ifndef DSP_HOST_DSP54_RESET_TRACE_H
#define DSP_HOST_DSP54_RESET_TRACE_H

#include <stdint.h>

/* Trace identifiers are stable. The former RAM dumps used 2, 3 and 7. */
typedef enum Dsp54ResetTraceKind {
    DSP54_RESET_TRACE_RESET_CTRL = 1,
    DSP54_RESET_TRACE_WARM_BOOT = 4,
    DSP54_RESET_TRACE_LOADER_MISSING = 5,
    DSP54_RESET_TRACE_LOADER_PRESENT = 6,
    DSP54_RESET_TRACE_RELEASED = 8,
    DSP54_RESET_TRACE_HELD = 9,
    DSP54_RESET_TRACE_INJECT_INVALID = 11,
    DSP54_RESET_TRACE_INJECT_REJECT_FULL = 12,
    DSP54_RESET_TRACE_INJECT_REJECT_PAYLOAD = 13,
    DSP54_RESET_TRACE_INJECT_ORIGIN = 14,
} Dsp54ResetTraceKind;

typedef struct Dsp54ResetTraceEvent {
    Dsp54ResetTraceKind kind;
    uint64_t dsp_steps;
    uint64_t host_cycle;
    uint32_t addr;
    uint32_t record_index;
    uint32_t ring_words;
    uint32_t record_words;
    uint32_t payload_length;
    uint16_t value;
    int size;
    int release_count;
    uint16_t dsp_word;
    uint16_t warm_pc;
    uint16_t tail;
    uint16_t head;
    uint16_t new_tail;
    uint8_t op;
} Dsp54ResetTraceEvent;

/* Format a copied value event synchronously; no state or pointers are retained. */
void dsp54_reset_trace_emit(const Dsp54ResetTraceEvent *event);

#endif /* DSP_HOST_DSP54_RESET_TRACE_H */
