#ifndef DSP_HOST_DSP54_UPLOAD_TRACE_H
#define DSP_HOST_DSP54_UPLOAD_TRACE_H

#include <stdbool.h>
#include <stdint.h>

/* Reserve a matching word before sampling the observation-gated PC. */
bool dsp54_upload_trace_requested(void);
bool dsp54_upload_trace_take(uint32_t word);

typedef struct Dsp54UploadTraceEvent {
    uint64_t dsp_steps;
    uint32_t word_index;
    uint32_t mcu_pc;
    uint16_t value;
} Dsp54UploadTraceEvent;

/* Format synchronously; no event pointer or backend state is retained. */
void dsp54_upload_trace_emit(const Dsp54UploadTraceEvent *event);

#endif /* DSP_HOST_DSP54_UPLOAD_TRACE_H */
