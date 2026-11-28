/* Exact formatter for the fail-closed C54x synthesizer diagnostics. */

#include "dsp/host/dsp54_synth_trace.h"

#include <stdio.h>
#include <stdlib.h>

static int routine_timed_output_trace_enabled(void)
{
    static int enabled = -1;

    if (enabled < 0)
        enabled = getenv("DSP54_SYNTHTRACE") ? 1 : 0;
    return enabled;
}

void dsp54_synth_trace_emit(const Dsp54SynthTraceEvent *event)
{
    if (!event)
        return;

    if ((event->kind == DSP54_SYNTH_TRACE_TIMED_OUTPUT_TRANSFER ||
         event->kind == DSP54_SYNTH_TRACE_TIMED_OUTPUT_NO_SHIFT) &&
        !routine_timed_output_trace_enabled())
        return;

    switch (event->kind) {
        case DSP54_SYNTH_TRACE_UNSUPPORTED_P31:
            fprintf(stderr,
                    "[synth] UNSUPPORTED P31<=%04X pc=%04X dsp=%llu\n",
                    (unsigned)event->value, (unsigned)event->pc,
                    (unsigned long long)event->dsp_steps);
            break;
        case DSP54_SYNTH_TRACE_UNSUPPORTED_PAIR:
            fprintf(stderr,
                    "[synth] UNSUPPORTED pair lo=%04X hi=%04X p0c=%04X pc=%04X dsp=%llu\n",
                    (unsigned)event->lo, (unsigned)event->hi,
                    (unsigned)event->p0c, (unsigned)event->pc,
                    (unsigned long long)event->dsp_steps);
            break;
        case DSP54_SYNTH_TRACE_TIMED_OUTPUT_FAULT:
            fprintf(stderr,
                    "[synth] RF-TIMED-OUTPUT-FAULT reason=%u target=%04X "
                    "tuple=%04X/%04X/%04X valid=%u deadline=%llu "
                    "delivered_rtc=%llu host=%llu dsp=%llu generation=%llu "
                    "schedule_status=%u\n",
                    (unsigned)event->fault, (unsigned)event->target,
                    (unsigned)event->p30, (unsigned)event->p31,
                    (unsigned)event->p32, (unsigned)event->valid_mask,
                    (unsigned long long)event->deadline_rtc_mono,
                    (unsigned long long)event->rtc_mono,
                    (unsigned long long)event->host_cycle,
                    (unsigned long long)event->dsp_steps,
                    (unsigned long long)event->generation,
                    (unsigned)event->schedule_status);
            fflush(stderr);
            break;
        case DSP54_SYNTH_TRACE_TIMED_OUTPUT_TRANSFER:
        case DSP54_SYNTH_TRACE_TIMED_OUTPUT_NO_SHIFT:
            fprintf(stderr,
                    "[synth] %s target=%04X "
                    "tuple=%04X/%04X/%04X valid=%u deadline=%llu "
                    "delivered_rtc=%llu host=%llu dsp=%llu generation=%llu "
                    "rf_effect=%s resolution=%s status=%u "
                    "config=%04X config_valid=%u pll=%04X/%04X pll_valid=%u "
                    "candidates=%u gsm=%u dcs=%u channel=%u boundary=%s "
                    "gain_word=%04X gain_phase=%s gain_present=%u gain_valid=%u "
                    "gain_index=%u gain_q15=%u\n",
                    event->kind == DSP54_SYNTH_TRACE_TIMED_OUTPUT_NO_SHIFT
                        ? "TIMED-OUTPUT-NO-SHIFT"
                        : "EXPERIMENTAL-TIMED-OUTPUT-TRANSFER",
                    (unsigned)event->target,
                    (unsigned)event->p30, (unsigned)event->p31,
                    (unsigned)event->p32, (unsigned)event->valid_mask,
                    (unsigned long long)event->deadline_rtc_mono,
                    (unsigned long long)event->rtc_mono,
                    (unsigned long long)event->host_cycle,
                    (unsigned long long)event->dsp_steps,
                    (unsigned long long)event->generation,
                    event->kind == DSP54_SYNTH_TRACE_TIMED_OUTPUT_NO_SHIFT
                        ? "disabled-none"
                        : event->value == DSP54_SYNTH_RF_EFFECT_PLL_MODE_RX_HOLD
                            ? "pll-mode-rx-hold"
                        : event->value == DSP54_SYNTH_RF_EFFECT_RX_GAIN_HOLD
                            ? "rx-gain-hold-inferred"
                        : event->value == DSP54_SYNTH_RF_EFFECT_RX_GAIN
                            ? "rx-gain-inferred"
                            : event->value == DSP54_SYNTH_RF_EFFECT_NO_MATCH
                                ? "no-modeled-carrier"
                                : event->value == DSP54_SYNTH_RF_EFFECT_RX_TUNE
                                    ? "rx-tune" : "opaque-none",
                    event->resolution_label ? event->resolution_label : "unreported",
                    (unsigned)event->resolution_status,
                    (unsigned)event->rx_config, (unsigned)event->config_valid,
                    (unsigned)event->delivered_pll_lo,
                    (unsigned)event->delivered_pll_hi, (unsigned)event->pll_valid,
                    (unsigned)event->candidate_mask,
                    (unsigned)event->gsm_candidate, (unsigned)event->dcs_candidate,
                    (unsigned)event->resolved_channel,
                    event->boundary_label ? event->boundary_label : "-",
                    (unsigned)event->gain_word,
                    event->gain_phase_label ? event->gain_phase_label : "unreported",
                    (unsigned)event->gain_present,
                    (unsigned)event->gain_valid, (unsigned)event->gain_index,
                    (unsigned)event->gain_q15);
            break;
        case DSP54_SYNTH_TRACE_RF_CONSUMPTION_FAULT:
            fprintf(stderr,
                    "[synth] ROM6-RF-CONSUMPTION-FAULT "
                    "host=%llu rtc=%llu dsp=%llu boundary=%s "
                    "resolution=%s status=%u config=%04X config_valid=%u "
                    "pll=%04X/%04X pll_valid=%u candidates=%u "
                    "gsm=%u dcs=%u channel=%u gain_word=%04X "
                    "gain_phase=%s gain_present=%u gain_valid=%u gain_index=%u gain_q15=%u\n",
                    (unsigned long long)event->host_cycle,
                    (unsigned long long)event->rtc_mono,
                    (unsigned long long)event->dsp_steps,
                    event->boundary_label ? event->boundary_label : "-",
                    event->resolution_label ? event->resolution_label : "unreported",
                    (unsigned)event->resolution_status,
                    (unsigned)event->rx_config, (unsigned)event->config_valid,
                    (unsigned)event->delivered_pll_lo,
                    (unsigned)event->delivered_pll_hi, (unsigned)event->pll_valid,
                    (unsigned)event->candidate_mask,
                    (unsigned)event->gsm_candidate,
                    (unsigned)event->dcs_candidate,
                    (unsigned)event->resolved_channel,
                    (unsigned)event->gain_word,
                    event->gain_phase_label ? event->gain_phase_label : "unreported",
                    (unsigned)event->gain_present,
                    (unsigned)event->gain_valid, (unsigned)event->gain_index,
                    (unsigned)event->gain_q15);
            break;
    }
}
