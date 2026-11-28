#ifndef DSP_HOST_DSP54_UPLOAD_TRACE_H
#define DSP_HOST_DSP54_UPLOAD_TRACE_H

#include <stdint.h>

/* Copied value events for the six bounded MCU-to-DSP HPI write observers. */
#define DSP54_UPLOAD_TRACE_HEADER_WORDS 5u
#define DSP54_UPLOAD_TRACE_LOW_WORDS 5u
#define DSP54_UPLOAD_TRACE_RUN_WORDS 4u

typedef enum Dsp54UploadTraceKind {
    DSP54_UPLOAD_TRACE_FIRST_TOUCH = 0,
    DSP54_UPLOAD_TRACE_CMDLOG,
    DSP54_UPLOAD_TRACE_HDRLOG,
    DSP54_UPLOAD_TRACE_HOMELOG,
    DSP54_UPLOAD_TRACE_CELLWATCH = 5,
} Dsp54UploadTraceKind;

typedef struct Dsp54UploadTraceEvent {
    Dsp54UploadTraceKind kind;
    uint64_t dsp_steps;
    uint32_t ordinal;
    uint32_t word_index;
    uint32_t addr;
    uint32_t mcu_pc;
    uint16_t value;
    uint8_t trigger_reply;
    uint16_t header[DSP54_UPLOAD_TRACE_HEADER_WORDS];
    uint16_t low[DSP54_UPLOAD_TRACE_LOW_WORDS];
    uint16_t run[DSP54_UPLOAD_TRACE_RUN_WORDS];
} Dsp54UploadTraceEvent;

/* Format synchronously; no event pointer or backend state is retained. */
void dsp54_upload_trace_emit(const Dsp54UploadTraceEvent *event);

#endif /* DSP_HOST_DSP54_UPLOAD_TRACE_H */
