#ifndef DSP54_RX_CONJUGATION_CONTROL_H
#define DSP54_RX_CONJUGATION_CONTROL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct Mad2;

/* Result of one explicit, machine-scoped UNFAITHFULL RX experiment request.
 * This API checks an existing bound backend; it never initializes one. */
typedef enum Dsp54RxConjugationRequestStatus {
    DSP54_RX_CONJUGATION_REQUEST_ENABLED = 1,
    DSP54_RX_CONJUGATION_REQUEST_NOT_C54_BACKEND,
    DSP54_RX_CONJUGATION_REQUEST_NOT_BOUND,
    DSP54_RX_CONJUGATION_REQUEST_BEFORE_TARGET,
    DSP54_RX_CONJUGATION_REQUEST_ALREADY_ENABLED,
    DSP54_RX_CONJUGATION_REQUEST_REFUSED_POLICY,
    DSP54_RX_CONJUGATION_REQUEST_ALLOCATION_FAILED,
    DSP54_RX_CONJUGATION_REQUEST_CLOCK_MISMATCH,
} Dsp54RxConjugationRequestStatus;

Dsp54RxConjugationRequestStatus dsp54_diag_rx_conjugation_request(
    struct Mad2 *mad2, uint64_t current_master_cycle,
    uint64_t after_master_cycle, uint64_t until_master_cycle);

#ifdef __cplusplus
}
#endif

#endif /* DSP54_RX_CONJUGATION_CONTROL_H */
