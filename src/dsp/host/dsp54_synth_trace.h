#ifndef DSP_HOST_DSP54_SYNTH_TRACE_H
#define DSP_HOST_DSP54_SYNTH_TRACE_H

#include <stdint.h>

typedef enum Dsp54SynthTraceKind {
    DSP54_SYNTH_TRACE_UNSUPPORTED_P31 = 0,
    DSP54_SYNTH_TRACE_UNSUPPORTED_PAIR,
    DSP54_SYNTH_TRACE_TIMED_OUTPUT_FAULT,
    DSP54_SYNTH_TRACE_TIMED_OUTPUT_TRANSFER,
    DSP54_SYNTH_TRACE_RF_CONSUMPTION_FAULT,
    DSP54_SYNTH_TRACE_TIMED_OUTPUT_NO_SHIFT,
} Dsp54SynthTraceKind;

typedef enum Dsp54TimedOutputFault {
    DSP54_TIMED_OUTPUT_FAULT_INCOMPLETE = 1,
    DSP54_TIMED_OUTPUT_FAULT_CONTROL,
    DSP54_TIMED_OUTPUT_FAULT_COMMAND,
    DSP54_TIMED_OUTPUT_FAULT_BOARD_SINK,
    DSP54_TIMED_OUTPUT_FAULT_SCHEDULE,
} Dsp54TimedOutputFault;

/* Value-only records for the fail-closed synthesizer observer.  The
 * diagnostics formatter gates routine timed-output records with the cached
 * DSP54_SYNTHTRACE setting; fault records are always emitted. */
typedef enum Dsp54SynthRfEffect {
    DSP54_SYNTH_RF_EFFECT_NONE = 0,
    DSP54_SYNTH_RF_EFFECT_RX_TUNE = 1,
    DSP54_SYNTH_RF_EFFECT_NO_MATCH = 2,
    DSP54_SYNTH_RF_EFFECT_RX_GAIN = 3,
    DSP54_SYNTH_RF_EFFECT_RX_GAIN_HOLD = 4,
    DSP54_SYNTH_RF_EFFECT_PLL_MODE_RX_HOLD = 5,
} Dsp54SynthRfEffect;

typedef struct Dsp54SynthTraceEvent {
    Dsp54SynthTraceKind kind;
    uint64_t dsp_steps;
    uint16_t value; /* TRANSFER: Dsp54SynthRfEffect; other events: raw value */
    /* Synchronous copied diagnostics; labels are static strings, not retained. */
    const char *resolution_label;
    const char *boundary_label;
    uint16_t rx_config;
    uint16_t delivered_pll_lo;
    uint16_t delivered_pll_hi;
    uint16_t gsm_candidate;
    uint16_t dcs_candidate;
    uint16_t resolved_channel;
    uint16_t gain_word;
    const char *gain_phase_label;
    uint8_t gain_present;
    uint8_t gain_valid;
    uint8_t gain_index;
    uint32_t gain_q15;
    uint8_t resolution_status;
    uint8_t candidate_mask;
    uint8_t config_valid;
    uint8_t pll_valid;
    uint16_t lo;
    uint16_t hi;
    uint16_t p0c;
    uint16_t pc;
    uint8_t fault;
    uint8_t valid_mask;
    uint8_t schedule_status;
    uint8_t reserved;
    uint16_t target;
    uint16_t p30;
    uint16_t p31;
    uint16_t p32;
    uint64_t host_cycle;
    uint64_t rtc_mono;
    uint64_t deadline_rtc_mono;
    uint64_t generation;
} Dsp54SynthTraceEvent;

/* Bridge and formatter sample the presence of DSP54_SYNTHTRACE once,
 * on the first routine query. Fault records bypass this switch. */
int dsp54_synth_trace_routine_enabled(void);

/* Format one copied event synchronously; no event pointer is retained. */
void dsp54_synth_trace_emit(const Dsp54SynthTraceEvent *event);

#endif /* DSP_HOST_DSP54_SYNTH_TRACE_H */
