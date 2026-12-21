#ifndef DSP_HOST_DSP54_RESET_TRACE_H
#define DSP_HOST_DSP54_RESET_TRACE_H

#include <stdint.h>

#define DSP54_RESET_TRACE_WARM_HOME_WORDS 5u
#define DSP54_RESET_TRACE_F00_WORDS 0x60u
#define DSP54_RESET_TRACE_IVT_WORDS 0x10u
#define DSP54_RESET_TRACE_RELEASE_WORDS 7u

typedef enum Dsp54ResetTraceKind {
    DSP54_RESET_TRACE_RESET_CTRL = 1,
    DSP54_RESET_TRACE_WARM_HOMES,
    DSP54_RESET_TRACE_F00DUMP,
    DSP54_RESET_TRACE_WARM_BOOT,
    DSP54_RESET_TRACE_LOADER_MISSING,
    DSP54_RESET_TRACE_LOADER_PRESENT,
    DSP54_RESET_TRACE_RELEASE_HEADER,
    DSP54_RESET_TRACE_RELEASED,
    DSP54_RESET_TRACE_HELD,
    /* Keep externally visible trace values stable when pruning events. */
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
    uint16_t warm_homes[DSP54_RESET_TRACE_WARM_HOME_WORDS];
    uint16_t f00_words[DSP54_RESET_TRACE_F00_WORDS];
    uint16_t ivt_words[DSP54_RESET_TRACE_IVT_WORDS];
    uint16_t release_header[DSP54_RESET_TRACE_RELEASE_WORDS];
} Dsp54ResetTraceEvent;

/* Format a copied value event synchronously; no state or pointers are retained. */
void dsp54_reset_trace_emit(const Dsp54ResetTraceEvent *event);

#endif /* DSP_HOST_DSP54_RESET_TRACE_H */
