#ifndef DSP_HOST_COMM_TRACE_H
#define DSP_HOST_COMM_TRACE_H

#include <stdint.h>

/* Value-only records for the bounded MCU<->DSP communication trace.  The
 * C54x bridge decides when a record is meaningful; this backend-neutral port
 * carries only the immutable event to the harness formatter. */
typedef enum Dsp54CommTraceKind {
    DSP54_COMM_TRACE_READ = 0,
    DSP54_COMM_TRACE_RESET_CTRL,
    DSP54_COMM_TRACE_CTSI_WDT,
    DSP54_COMM_TRACE_DSPINT,
    DSP54_COMM_TRACE_HPI_WRITE,
    DSP54_COMM_TRACE_PORTR,
    DSP54_COMM_TRACE_PORTW,
    DSP54_COMM_TRACE_HINT,
    DSP54_COMM_TRACE_RINGTICK,
} Dsp54CommTraceKind;

typedef struct Dsp54CommTraceEvent {
    Dsp54CommTraceKind kind;
    uint64_t dsp_steps;
    uint64_t edge;
    uint32_t addr;
    uint32_t word_index;
    uint32_t mcu_pc;
    uint16_t value;
    uint16_t old_value;
    uint16_t dsp_pc;
    uint16_t pa;
} Dsp54CommTraceEvent;

/* DSPIFAUDIT: every MCU access to the DSPIF/CTSI MMIO blocks
 * (DSP54_DSPIFAUDIT). */
int dsp54_dspif_audit_requested(void);
void dsp54_dspif_hint_emit(uint64_t dsp_steps, uint64_t edge);
void dsp54_dspif_audit_emit(uint64_t dsp_steps, uint32_t mcu_pc,
                            const char* dir,
                            uint32_t addr, int size, uint32_t value);

int dsp54_comm_trace_level(void);
int dsp54_cold_upload_trial_enabled(void);
int dsp54_resident_hpi_trial_enabled(void);
void dsp54_comm_trace_emit(const Dsp54CommTraceEvent *event);

#endif /* DSP_HOST_COMM_TRACE_H */
