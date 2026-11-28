/* Mad2-to-C54 composition edge for the explicit RX conjugation experiment. */
#include "dsp/host/dsp54_rx_conjugation_control.h"

#include "dsp/c54x/dsp54_diag_rx_conjugation.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "models/model.h"

Dsp54RxConjugationRequestStatus dsp54_diag_rx_conjugation_request(
    Mad2 *mad2, uint64_t current_master_cycle, uint64_t after_master_cycle,
    uint64_t until_master_cycle)
{
    Dsp54DiagRxConjugationRequestStatus backend_status;
    void *backend_ctx;

    if (!mad2)
        return DSP54_RX_CONJUGATION_REQUEST_NOT_BOUND;
    if (mad2_active_dsp(mad2) != &mad2_dsp_c54x)
        return DSP54_RX_CONJUGATION_REQUEST_NOT_C54_BACKEND;

    backend_ctx = machine_dsp_ctx(mad2, &mad2_dsp_c54x);
    if (!backend_ctx)
        return DSP54_RX_CONJUGATION_REQUEST_NOT_BOUND;

    backend_status = dsp54_diag_rx_conjugation_request_backend(
        backend_ctx, mad2, current_master_cycle, after_master_cycle,
        until_master_cycle);
    switch (backend_status) {
    case DSP54_DIAG_RX_CONJUGATION_REQUEST_READY:
        return DSP54_RX_CONJUGATION_REQUEST_ENABLED;
    case DSP54_DIAG_RX_CONJUGATION_REQUEST_NOT_BOUND:
        return DSP54_RX_CONJUGATION_REQUEST_NOT_BOUND;
    case DSP54_DIAG_RX_CONJUGATION_REQUEST_CLOCK_MISMATCH:
        return DSP54_RX_CONJUGATION_REQUEST_CLOCK_MISMATCH;
    case DSP54_DIAG_RX_CONJUGATION_REQUEST_BEFORE_TARGET:
        return DSP54_RX_CONJUGATION_REQUEST_BEFORE_TARGET;
    case DSP54_DIAG_RX_CONJUGATION_REQUEST_ALREADY_ENABLED:
        return DSP54_RX_CONJUGATION_REQUEST_ALREADY_ENABLED;
    case DSP54_DIAG_RX_CONJUGATION_REQUEST_REFUSED_POLICY:
        return DSP54_RX_CONJUGATION_REQUEST_REFUSED_POLICY;
    case DSP54_DIAG_RX_CONJUGATION_REQUEST_ALLOCATION_FAILED:
        return DSP54_RX_CONJUGATION_REQUEST_ALLOCATION_FAILED;
    }

    return DSP54_RX_CONJUGATION_REQUEST_REFUSED_POLICY;
}
