#include "dsp/host/dsp54_rf_edge_trace.h"

#include <stdio.h>
#include <stdlib.h>

static const char *rf_edge_pc_context(const Dsp54RfEdgeTraceEvent *event,
                                     char value[5])
{
    switch (event->pc_status) {
    case DSP54_RF_EDGE_PC_AVAILABLE:
        snprintf(value, 5u, "%04x", event->dsp_pc);
        return value;
    case DSP54_RF_EDGE_PC_CORE_UNAVAILABLE:
        return "unavailable(core-not-initialized)";
    case DSP54_RF_EDGE_PC_PRIVATE_DISABLED:
    default:
        return "unavailable(private-observation-disabled)";
    }
}

void dsp54_rf_edge_fault_emit(const Dsp54RfEdgeTraceEvent *event)
{
    char pc_value[5];
    const char *pc;
    if (!event)
        return;
    pc = rf_edge_pc_context(event, pc_value);
    if (event->continue_after_emit) {
        fprintf(stderr,
                "[dsp54] RF-EDGE-UNKNOWN-OBSERVED status=unknown "
                "model_name=unavailable "
                "projected_image=%u/synth:%u/topology:%u "
                "image_error=%u protocol=%u port=P%02x old=%04x new=%04x "
                "ordinal=%llu dsp_pc=%s "
                "host=%llu rtc=%llu dsp=%llu\n",
                (unsigned)event->image_id, (unsigned)event->synth_model,
                (unsigned)event->rf_topology, (unsigned)event->image_error,
                (unsigned)event->protocol, (unsigned)event->port,
                (unsigned)event->old_value, (unsigned)event->new_value,
                (unsigned long long)event->observation_ordinal, pc,
                (unsigned long long)event->host_cycle,
                (unsigned long long)event->mono_cycle,
                (unsigned long long)event->dsp_steps);
    } else {
        fprintf(stderr,
                "[dsp54] RF-EDGE-POLICY-HALT status=%s "
                "model_name=unavailable "
                "projected_image=%u/synth:%u/topology:%u "
                "image_error=%u protocol=%u port=P%02x old=%04x new=%04x "
                "dsp_pc=%s host=%llu rtc=%llu dsp=%llu\n",
                event->kind == DSP54_RF_EDGE_FAULT_UNSUPPORTED
                    ? "unsupported" : "fault",
                (unsigned)event->image_id, (unsigned)event->synth_model,
                (unsigned)event->rf_topology, (unsigned)event->image_error,
                (unsigned)event->protocol, (unsigned)event->port,
                (unsigned)event->old_value, (unsigned)event->new_value, pc,
                (unsigned long long)event->host_cycle,
                (unsigned long long)event->mono_cycle,
                (unsigned long long)event->dsp_steps);
    }
    if (!event->context_available)
        fprintf(stderr,
                "[dsp54] RF-EDGE-POLICY-POSTMORTEM unavailable "
                "model_name=unavailable "
                "projected_image=%u/synth:%u/topology:%u "
                "protocol=%u port=P%02x old=%04x new=%04x "
                "dsp_pc=%s host=%llu\n",
                (unsigned)event->image_id, (unsigned)event->synth_model,
                (unsigned)event->rf_topology, (unsigned)event->protocol,
                (unsigned)event->port, (unsigned)event->old_value,
                (unsigned)event->new_value, pc,
                (unsigned long long)event->host_cycle);
    fflush(stderr);
}

#ifdef DSP54_TEST_HOOKS
static int rf_edge_test_return;
static unsigned rf_edge_test_termination_count;

void dsp54_rf_edge_fault_test_termination(int return_instead_of_exit,
                                         int reset_count)
{
    rf_edge_test_return = return_instead_of_exit;
    if (reset_count)
        rf_edge_test_termination_count = 0u;
}

unsigned dsp54_rf_edge_fault_test_termination_count(void)
{
    return rf_edge_test_termination_count;
}
#endif

void dsp54_rf_edge_fault_terminate(void)
{
#ifdef DSP54_TEST_HOOKS
    ++rf_edge_test_termination_count;
    if (rf_edge_test_return)
        return;
#endif
    exit(1);
}
