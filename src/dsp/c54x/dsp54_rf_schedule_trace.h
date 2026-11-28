#ifndef DSP54_RF_SCHEDULE_TRACE_H
#define DSP54_RF_SCHEDULE_TRACE_H

#include "dsp/host/dsp54_rf_schedule_trace.h"

#if C54X_DIAGNOSTIC_BUILD
/* Emit one copied, scalar RF schedule observation when both observation
 * permission and this trace's independent range/quota gate admit it. */
void dsp54_rf_schedule_trace_emit(const Dsp54RfScheduleEvent *event);
#else
static inline void dsp54_rf_schedule_trace_emit(
    const Dsp54RfScheduleEvent *event)
{
    (void)event;
}
#endif

#endif /* DSP54_RF_SCHEDULE_TRACE_H */
