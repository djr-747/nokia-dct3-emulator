/* Resolve C54x trace filters and optional receiver stimulus once. */
#include "dsp/host/dsp54_bridge_inputs.h"
#include <ctype.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

static uint64_t numeric_setting(const char *name)
{
    const char *value = getenv(name);
    return value && *value ? strtoull(value, NULL, 0) : 0u;
}

static void ctsi_trace_limits(const char *after_name, const char *max_name,
                              uint64_t *after, unsigned *limit)
{
    *after = numeric_setting(after_name);
    const char *count = getenv(max_name);
    if (count && *count) {
        unsigned long n = strtoul(count, NULL, 0);
        if (n >= 1u && n <= 100000u)
            *limit = (unsigned)n;
    }
}

/* INT2 expects a pair of inclusive endpoints. The transaction
 * observer also accepts a single frame or host cycle. */
static bool interval(const char *text, bool single, uint64_t max,
                     uint64_t *low, uint64_t *high)
{
    if (!text)
        return false;
    while (isspace((unsigned char)*text))
        ++text;
    if (*text == '-')
        return false;
    char *end;
    errno = 0;
    uint64_t lo = strtoull(text, &end, 0);
    if (errno == ERANGE || end == text || lo > max)
        return false;
    uint64_t hi = lo;
    if (*end == ',' || *end == '-') {
        const char *rhs = end + 1;
        while (isspace((unsigned char)*rhs))
            ++rhs;
        if (*rhs == '-')
            return false;
        hi = strtoull(rhs, &end, 0);
        if (errno == ERANGE || end == rhs || *end || hi < lo || hi > max)
            return false;
    } else if (!single || *end) {
        return false;
    }
    *low = lo;
    *high = hi;
    return true;
}

static bool frame_range(const char *text, bool single, uint32_t *low, uint32_t *high)
{
    uint64_t lo, hi;
    if (!interval(text, single, UINT32_MAX, &lo, &hi))
        return false;
    *low = (uint32_t)lo;
    *high = (uint32_t)hi;
    return true;
}

/* DSP steps, tone duration, repetition interval and structured-cell
 * threshold. A trailing colon keeps the default for the missing field. */
static void fcch_stimulus(Dsp54HotEnv *inputs, const char *spec)
{
    inputs->fcch_inject_qs = 1024u;
    if (!spec || !*spec)
        return;
    inputs->fcch_inject_at = strtoull(spec, NULL, 0);
    inputs->fcch_inject_next = inputs->fcch_inject_at;
    const char *p = strchr(spec, ':');
    if (!p || !p[1])
        return;
    inputs->fcch_inject_qs = (uint32_t)strtoul(p + 1, NULL, 0);
    p = strchr(p + 1, ':');
    if (!p || !p[1])
        return;
    inputs->fcch_inject_every = strtoull(p + 1, NULL, 0);
    p = strchr(p + 1, ':');
    if (p && p[1])
        inputs->fcch_inject_structured = (uint32_t)strtoul(p + 1, NULL, 0);
}

Dsp54HotEnv dsp54_bridge_inputs(void)
{
    Dsp54HotEnv inputs = {0};
    inputs.ctsi_ledger = getenv("DSP54_CTSILEDGER") != NULL;
    inputs.ctsi_int2_window_on = frame_range(getenv("DSP54_CTSI_INT2_WINDOW"), false,
        &inputs.ctsi_int2_window_lo, &inputs.ctsi_int2_window_hi);
    inputs.ctsi_port10_trace = getenv("DSP54_CTSI_PORT10TRACE") ? 1 : 0;
    inputs.ctsi_port1315_trace =
        getenv("DSP54_CTSI_PORT1315TRACE") ? 1 : 0;
    inputs.ctsi_port0e_trace = getenv("DSP54_CTSI_PORT0ETRACE") ? 1 : 0;
    inputs.ctsi_p03_close_trace =
        getenv("DSP54_P03_CLOSE_TRACE") ? 1 : 0;
    inputs.ctsi_p03_completion_trace =
        getenv("DSP54_P03_COMPLETION_TRACE") ? 1 : 0;
    inputs.ctsi_p29_sweep_trace =
        getenv("DSP54_CTSI_P29_SWEEP_TRACE") ? 1 : 0;
    const char *admission = getenv("DSP54_RX_ADMISSION_TRACE");
    inputs.rx_admission_trace = admission && *admission;
    inputs.rx_admission_trace_after = numeric_setting("DSP54_RX_ADMISSION_TRACE_AFTER");
    inputs.rach_tx_timing_trace =
        getenv("DSP54_RACH_TX_TIMING_TRACE") ? 1 : 0;
    inputs.ctsi_p03_close_trace_max = 512u;
    ctsi_trace_limits("DSP54_P03_CLOSE_TRACE_AFTER", "DSP54_P03_CLOSE_TRACE_MAX",
                      &inputs.ctsi_p03_close_trace_after,
                      &inputs.ctsi_p03_close_trace_max);
    inputs.ctsi_fcch_epoch_trace =
        getenv("DSP54_FCCH_EPOCH_TRACE") ? 1 : 0;
    /* The compare can survive acquisition, so P0F has its own limit. */
    inputs.ctsi_port0f_trace = getenv("DSP54_CTSI_PORT0FTRACE") ? 1 : 0;
    if (inputs.ctsi_port0f_trace)
        ctsi_trace_limits("DSP54_CTSI_PORT0FTRACE_AFTER", "DSP54_CTSI_PORT0FTRACE_MAX",
                          &inputs.ctsi_port0f_trace_after,
                          &inputs.ctsi_port0f_prelock_max);

    inputs.ctsi_port12_trace = getenv("DSP54_CTSI_PORT12TRACE") ? 1 : 0;
    const char *trace = getenv("DSP54_RF_CAPTURE_SETUP32_TRACE");
    inputs.rf_capture_setup32_trace = trace && *trace && strtol(trace, NULL, 0) != 0;
    inputs.rf_capture_setup32_trace_after = numeric_setting("DSP54_RF_CAPTURE_SETUP32_TRACE_AFTER");
    uint64_t count = numeric_setting("DSP54_RF_CAPTURE_SETUP32_TRACE_MAX");
    inputs.rf_capture_setup32_trace_max = count ? (count > 4096u ? 4096u : (unsigned)count) : 256u;
    inputs.rf_capture_p03_assigned_handoff =
        getenv("DSP54_RF_CAPTURE_P03_ASSIGNED_HANDOFF") ? 1 : 0;
    inputs.rf_capture_p03_setup_image =
        getenv("DSP54_RF_CAPTURE_P03_SETUP_IMAGE") ? 1 : 0;
    inputs.ctsi_int0_source_trace =
        getenv("DSP54_CTSI_INT0_SOURCE_TRACE") ? 1 : 0;
    inputs.ctsi_int0_source_trace_after = numeric_setting("DSP54_CTSI_INT0_SOURCE_TRACE_AFTER");

    fcch_stimulus(&inputs, getenv("DSP54_FCCH_INJECT"));
    const char *sweep = getenv("DSP54_RSSI_SWEEP_TRACE");
    if (sweep && *sweep) {
        char *end;
        unsigned long limit = strtoul(sweep, &end, 0);
        if (end != sweep && !*end && limit)
            inputs.rssi_sweep_trace_limit = limit > 1u ? (unsigned)limit : 256u;
    }

    dsp54_port_trace_configure(&inputs.port_trace);
    uint64_t n = numeric_setting("DSP54_P39TRACE_MAX");
    inputs.p39trace_left = n >= 1u && n <= 100000u ? (unsigned)n : 1024u;
    inputs.p39trace_on = frame_range(getenv("DSP54_P39TRACE_FN"), true,
        &inputs.p39trace_lo, &inputs.p39trace_hi);
    const char *host = getenv("DSP54_P39TRACE_HOST");
    inputs.p39trace_host_on = interval(host, true, UINT64_MAX,
        &inputs.p39trace_host_lo, &inputs.p39trace_host_hi);
    /* A malformed host restriction must never widen the trace. */
    if (host && *host && !inputs.p39trace_host_on)
        inputs.p39trace_on = false;
    return inputs;
}
