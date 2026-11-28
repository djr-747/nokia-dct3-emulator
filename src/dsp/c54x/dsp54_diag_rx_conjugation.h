/* Explicit, UNFAITHFULL ROM6 receive-value experiment. */
#ifndef DSP54_DIAG_RX_CONJUGATION_H
#define DSP54_DIAG_RX_CONJUGATION_H

#include <stdint.h>

#include "models/dsp_image_catalog.h"

typedef enum Dsp54DiagRxConjugationStatus {
    DSP54_DIAG_RX_CONJUGATION_OFF = 0,
    DSP54_DIAG_RX_CONJUGATION_ENABLED,
    DSP54_DIAG_RX_CONJUGATION_REFUSED,
    DSP54_DIAG_RX_CONJUGATION_INVALID,
} Dsp54DiagRxConjugationStatus;

typedef struct Dsp54DiagRxConjugationPolicy {
    int diagnostic_build;
    int private_mutation_enabled;
    int requested;
    uint64_t after_master_cycle;
    uint64_t until_master_cycle; /* 0 keeps the existing unbounded behavior */
    Dsp54ImageId image_id;
    Dsp54RfProtocol protocol;
} Dsp54DiagRxConjugationPolicy;

typedef struct Dsp54DiagRxConjugationState {
    uint64_t after_master_cycle;
    uint64_t until_master_cycle; /* half-open end; 0 means unbounded */
    uint64_t eligible_samples;
    uint64_t conjugated_samples;
    uint64_t saturated_samples;
    uint8_t enabled;
} Dsp54DiagRxConjugationState;

typedef enum Dsp54DiagRxConjugationRequestStatus {
    DSP54_DIAG_RX_CONJUGATION_REQUEST_READY = 0,
    DSP54_DIAG_RX_CONJUGATION_REQUEST_NOT_BOUND,
    DSP54_DIAG_RX_CONJUGATION_REQUEST_CLOCK_MISMATCH,
    DSP54_DIAG_RX_CONJUGATION_REQUEST_BEFORE_TARGET,
    DSP54_DIAG_RX_CONJUGATION_REQUEST_ALREADY_ENABLED,
    DSP54_DIAG_RX_CONJUGATION_REQUEST_REFUSED_POLICY,
    DSP54_DIAG_RX_CONJUGATION_REQUEST_ALLOCATION_FAILED,
} Dsp54DiagRxConjugationRequestStatus;

Dsp54DiagRxConjugationStatus dsp54_diag_rx_conjugation_configure(
    Dsp54DiagRxConjugationState *state,
    const Dsp54DiagRxConjugationPolicy *policy);

/* Returns nonzero for a selected ordinary, provenance-bearing FIFO value.
 * The explicit source_pos parity rule is a mode-0 experiment, not a universal
 * interpretation of RF lane labels. Diagnostic windows/direct samples are
 * excluded by the caller's flags. */
int dsp54_diag_rx_conjugation_apply(
    Dsp54DiagRxConjugationState *state,
    uint64_t master_cycle,
    int fifo, int provenance, int diagnostic,
    uint16_t source_arfcn, uint32_t source_pos,
    int16_t raw_value, int16_t *returned_value,
    int *conjugated, int *saturated);

/* Backend half of the host-edge request. The composition owner supplies the
 * already-selected opaque bridge context and its owner cookie; this layer
 * does not select a machine or depend on Mad2 types. */
Dsp54DiagRxConjugationRequestStatus
dsp54_diag_rx_conjugation_request_backend(
    void *backend_ctx, const void *owner_cookie,
    uint64_t current_master_cycle, uint64_t after_master_cycle,
    uint64_t until_master_cycle);

#endif
