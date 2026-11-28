#include "dsp54_rf_refill_trace_edge.h"

#include <stdio.h>
#include <stdlib.h>

#include "mad2/cobba.h"

#if C54X_DIAGNOSTIC_BUILD

#define DSP54_RF_REFILL_TRACE_MAX 4096u

static int g_trace = -1;
static uint64_t g_after;
static unsigned g_max;
static unsigned g_count;
static int g_armed;
static CobbaRfContractState g_before;
static uint32_t g_fifo_generation_before;

static void refill_trace_configure(void)
{
    const char *e;
    const char *after;
    const char *max;

    if (g_trace >= 0)
        return;
    e = getenv("DSP54_RF_REFILL_TRACE");
    after = getenv("DSP54_RF_REFILL_TRACE_AFTER");
    max = getenv("DSP54_RF_REFILL_TRACE_MAX");
    g_trace = e && *e && strtoull(e, NULL, 0) != 0u;
    g_after = after && *after ? strtoull(after, NULL, 0) : 0u;
    if (max && *max) {
        unsigned long requested = strtoul(max, NULL, 0);
        g_max = requested > DSP54_RF_REFILL_TRACE_MAX
            ? DSP54_RF_REFILL_TRACE_MAX : (unsigned)requested;
    } else {
        g_max = 256u;
    }
}

int dsp54_rf_refill_trace_edge_admit(uint64_t dsp_steps)
{
    refill_trace_configure();
    g_armed = g_trace && g_count < g_max && dsp_steps >= g_after;
    return g_armed;
}

void dsp54_rf_refill_trace_edge_begin(
    const struct CobbaRfContractState *before,
    uint32_t fifo_generation_before)
{
    if (!g_armed)
        return;
    g_before = *before;
    g_fifo_generation_before = fifo_generation_before;
}

void dsp54_rf_refill_trace_edge_finish(
    const struct CobbaRfContractState *after,
    uint32_t fifo_generation_after,
    uint64_t host_cycle,
    uint64_t mono_cycle,
    uint64_t dsp_steps,
    uint64_t deadline,
    uint64_t next_deadline,
    uint64_t events,
    uint32_t bridge_generation)
{
    if (!g_armed)
        return;
    g_armed = 0;
    fprintf(stderr,
            "[dsp54] RF-REFILL #%u host=%llu mono=%llu dsp=%llu "
            "deadline=%llu next=%llu events=%llu "
            "fifo=%u->%u gen=%u->%u bridge_gen=%u "
            "qs=%llu->%llu fn=%u->%u pos=%u->%u burst=%c->%c\n",
            ++g_count,
            (unsigned long long)host_cycle,
            (unsigned long long)mono_cycle,
            (unsigned long long)dsp_steps,
            (unsigned long long)deadline,
            (unsigned long long)next_deadline,
            (unsigned long long)events,
            g_before.fifo_count, after->fifo_count,
            g_fifo_generation_before, fifo_generation_after,
            bridge_generation,
            (unsigned long long)g_before.master_qs,
            (unsigned long long)after->master_qs,
            g_before.frame, after->frame,
            g_before.pos, after->pos,
            g_before.burst ? g_before.burst : '-',
            after->burst ? after->burst : '-');
}

void dsp54_rf_refill_trace_edge_reset(void)
{
    g_armed = 0;
    g_count = 0u;
}

#endif
