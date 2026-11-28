#include "dsp54_rf_schedule_trace.h"

#if C54X_DIAGNOSTIC_BUILD

#include "dsp54_bridge_diag.h"

/* Host diagnostics own trace configuration, range/quota policy and formatting.
 * This bridge seam only applies observation permission before forwarding. */
extern void dsp54_diag_rf_schedule_trace_observe(
    const Dsp54RfScheduleEvent *event);

void dsp54_rf_schedule_trace_emit(const Dsp54RfScheduleEvent *event)
{
    if (!event || !dsp54_diag_host_observation_enabled())
        return;
    dsp54_diag_rf_schedule_trace_observe(event);
}

#endif /* C54X_DIAGNOSTIC_BUILD */
