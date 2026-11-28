#include "dsp54_fcch_signal_observer.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_internal.h"
#include "mad2/cobba.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>

#include "gsm/radio/gsm_radio_fcch_detector.h"

extern Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);
extern void gsm_radio_fcch_detector_init(
    GsmRadioFcchDetector *, const GsmRadioFcchDetectorConfig *)
    __attribute__((weak));
extern void gsm_radio_fcch_detector_reset(GsmRadioFcchDetector *)
    __attribute__((weak));
extern int gsm_radio_fcch_detector_push(
    GsmRadioFcchDetector *, const GsmRadioFcchDetectorSample *,
    GsmRadioFcchObservation *) __attribute__((weak));

/* The native bridge supplies both boundaries.  Weak fail-closed fallbacks
 * keep this observer independently testable without pulling the bridge core
 * into the focused observer binary. */
__attribute__((weak)) int dsp54_diag_private_observation_enabled(void)
{
    const char *value = getenv("DSP54_PRIVATE_OBS");
    return value && *value && atoi(value) != 0;
}

__attribute__((weak)) Dsp54BridgeCtx *dsp54_bridge_active_ctx(void)
{
    return NULL;
}

typedef struct Dsp54FcchSignalTrace {
    int initialized;
    int active;
    int ready;
    int after_set;
    uint64_t after;
    unsigned emitted;
    unsigned max;
    int pending;
    int32_t pending_i;
    int32_t pending_q;
    uint64_t pending_qs;
    char pending_lane;
    GsmRadioFcchDetector detector;
} Dsp54FcchSignalTrace;

static Dsp54FcchSignalTrace g_fcch_signal_trace;
#define FCCH_SIGNAL_TRACE_MAX 4096u

static int fcch_signal_trace_u64(const char *text, uint64_t *value)
{
    char *end = NULL;
    unsigned long long parsed;

    if (!text || !*text || *text == '+' || *text == '-' || *text <= ' ')
        return 0;
    errno = 0;
    parsed = strtoull(text, &end, 0);
    if (end == text || *end != '\0' || errno == ERANGE)
        return 0;
    *value = (uint64_t)parsed;
    return 1;
}

static void fcch_signal_trace_lazy(void)
{
    const char *value;

    if (g_fcch_signal_trace.initialized)
        return;
    g_fcch_signal_trace.initialized = 1;
    if (!dsp54_diag_private_observation_enabled())
        return;
    value = getenv("DSP54_FCCH_SIGNAL_TRACE");
    g_fcch_signal_trace.active = value && *value && atoi(value) != 0;
    value = getenv("DSP54_FCCH_SIGNAL_TRACE_AFTER");
    if (value) {
        if (!fcch_signal_trace_u64(value, &g_fcch_signal_trace.after))
            return;
        g_fcch_signal_trace.after_set = 1;
    }
    g_fcch_signal_trace.max = 256u;
    value = getenv("DSP54_FCCH_SIGNAL_TRACE_MAX");
    if (value && *value) {
        unsigned long parsed = strtoul(value, NULL, 0);
        if (parsed >= 1u)
            g_fcch_signal_trace.max = parsed > FCCH_SIGNAL_TRACE_MAX
                ? FCCH_SIGNAL_TRACE_MAX : (unsigned)parsed;
    }
    {
        const GsmRadioFcchDetectorConfig config = { 2, 1, 1u, 64u };
        if (!gsm_radio_fcch_detector_init ||
            !gsm_radio_fcch_detector_reset ||
            !gsm_radio_fcch_detector_push)
            return;
        gsm_radio_fcch_detector_init(&g_fcch_signal_trace.detector, &config);
        g_fcch_signal_trace.ready = 1;
    }
}

static void fcch_signal_trace_reset(void)
{
    g_fcch_signal_trace.pending = 0;
    g_fcch_signal_trace.pending_i = 0;
    g_fcch_signal_trace.pending_q = 0;
    g_fcch_signal_trace.pending_qs = 0u;
    g_fcch_signal_trace.pending_lane = '-';
    if (gsm_radio_fcch_detector_reset)
        gsm_radio_fcch_detector_reset(&g_fcch_signal_trace.detector);
}

static int fcch_signal_trace_eligible(const CobbaRfSampleResult *sample)
{
    if (!sample || !(sample->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) ||
        (sample->status & (COBBA_RF_SAMPLE_STATUS_RX_CLOSED |
                           COBBA_RF_SAMPLE_STATUS_UNDERRUN |
                           COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC)))
        return 0;
    return sample->lane == 'I' || sample->lane == 'Q';
}

static void fcch_signal_trace_pending(const CobbaRfSampleResult *sample)
{
    g_fcch_signal_trace.pending = 1;
    g_fcch_signal_trace.pending_qs = sample->source_qs;
    g_fcch_signal_trace.pending_lane = sample->lane;
    if (sample->lane == 'I')
        g_fcch_signal_trace.pending_i = (int16_t)sample->value;
    else
        g_fcch_signal_trace.pending_q = (int16_t)sample->value;
}

static void fcch_signal_trace_emit(
    uint64_t mono_cycles, uint64_t dsp_steps, uint64_t host_cycle,
    const CobbaRfSampleResult *sample,
    const GsmRadioFcchObservation *observation)
{
    Dsp54BridgeCtx *bridge = dsp54_bridge_active_ctx();
    uint32_t epoch = bridge
        ? bridge->rf_frame_counter.counter.epoch_generation : 0u;

    fprintf(stderr,
            "[dsp54] FCCH-SIGNAL #%u accepted=1 host=%llu "
            "now_mono=%llu now_dsp=%llu "
            "first_air_qs=%llu residual_q4=%d confidence=%u "
            "capture_epoch=%u capture_index=%u "
            "counter_epoch=%u counter_epoch_valid=%u source_qs=%llu "
            "arfcn=%04x source_arfcn=%04x status=%04x\n",
            g_fcch_signal_trace.emitted, (unsigned long long)host_cycle,
            (unsigned long long)mono_cycles,
            (unsigned long long)dsp_steps,
            (unsigned long long)observation->first_air_qs,
            observation->phase_residual_q4, observation->confidence,
            sample->capture_epoch, sample->capture_index, epoch,
            epoch != 0u, (unsigned long long)sample->source_qs,
            sample->arfcn, sample->source_arfcn, sample->status);
}

void dsp54_fcch_signal_trace_observe(uint64_t mono_cycles,
                                     uint64_t dsp_steps,
                                     const void *sample_arg,
                                     uint64_t host_cycle)
{
    const CobbaRfSampleResult *sample = sample_arg;
    GsmRadioFcchDetectorSample detector_sample;
    GsmRadioFcchObservation observation;

    fcch_signal_trace_lazy();
    if (!g_fcch_signal_trace.active || !g_fcch_signal_trace.ready || !sample)
        return;
    if ((g_fcch_signal_trace.after_set &&
         host_cycle < g_fcch_signal_trace.after) ||
        !fcch_signal_trace_eligible(sample)) {
        fcch_signal_trace_reset();
        return;
    }
    if (g_fcch_signal_trace.emitted >= g_fcch_signal_trace.max)
        return;
    if (!g_fcch_signal_trace.pending) {
        fcch_signal_trace_pending(sample);
        return;
    }
    if (g_fcch_signal_trace.pending_qs == UINT64_MAX ||
        sample->source_qs != g_fcch_signal_trace.pending_qs + 1u ||
        sample->lane == g_fcch_signal_trace.pending_lane) {
        fcch_signal_trace_reset();
        fcch_signal_trace_pending(sample);
        return;
    }
    if (g_fcch_signal_trace.pending_lane == 'I') {
        detector_sample.i = g_fcch_signal_trace.pending_i;
        detector_sample.q = (int16_t)sample->value;
        detector_sample.air_qs = g_fcch_signal_trace.pending_qs;
    } else {
        detector_sample.i = (int16_t)sample->value;
        detector_sample.q = g_fcch_signal_trace.pending_q;
        detector_sample.air_qs = sample->source_qs;
    }
    detector_sample.eligible = 1u;
    g_fcch_signal_trace.pending = 0;
    if (!gsm_radio_fcch_detector_push(&g_fcch_signal_trace.detector,
                                      &detector_sample, &observation))
        return;
    ++g_fcch_signal_trace.emitted;
    fcch_signal_trace_emit(mono_cycles, dsp_steps, host_cycle,
                           sample, &observation);
}
