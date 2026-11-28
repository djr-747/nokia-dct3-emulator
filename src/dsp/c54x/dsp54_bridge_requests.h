#ifndef DSP54_BRIDGE_REQUESTS_H
#define DSP54_BRIDGE_REQUESTS_H

#include <stdint.h>

/* Per-machine peripheral state, separate from the shared API HPI words.
 * The modeled request sources are kept in `pending`; PA2 is unavailable until
 * firmware explicitly writes its mask register. */
typedef enum Dsp54BridgeRequestLine {
    DSP54_REQUEST_LINE_LOW,
    DSP54_REQUEST_LINE_HIGH,
    DSP54_REQUEST_LINE_UNKNOWN
} Dsp54BridgeRequestLine;
typedef enum Dsp54BridgeRequestEdge {
    DSP54_REQUEST_EDGE_NONE,
    DSP54_REQUEST_EDGE_POSSIBLE,
    DSP54_REQUEST_EDGE_DEFINITE
} Dsp54BridgeRequestEdge;
typedef struct Dsp54BridgeRequests {
    uint16_t pending;
    uint16_t mask;
    uint8_t mask_valid;
    uint8_t line_sample_valid;
    Dsp54BridgeRequestLine line;
    uint16_t sampled_pending;
    uint16_t sampled_mask;
    uint16_t sampled_dispatch;
    uint8_t sampled_mask_valid;
} Dsp54BridgeRequests;

typedef enum Dsp54BridgeRequestsResult {
    DSP54_BRIDGE_REQUESTS_OK = 0,
    DSP54_BRIDGE_REQUESTS_MASK_UNINITIALIZED,
    DSP54_BRIDGE_REQUESTS_UNSUPPORTED_SOURCE,
    DSP54_BRIDGE_REQUESTS_INVALID_ARGUMENT,
} Dsp54BridgeRequestsResult;

void dsp54_bridge_requests_init(Dsp54BridgeRequests *state);
uint16_t dsp54_bridge_requests_state_read_pa1(
    const Dsp54BridgeRequests *state);
uint16_t dsp54_bridge_requests_state_peek_pa2(
    const Dsp54BridgeRequests *state, uint8_t *valid);
Dsp54BridgeRequestsResult dsp54_bridge_requests_state_read_pa2(
    const Dsp54BridgeRequests *state, uint16_t *mask);
void dsp54_bridge_requests_state_write_pa2(Dsp54BridgeRequests *state,
                                           uint16_t mask);
Dsp54BridgeRequestsResult dsp54_bridge_requests_state_assert(
    Dsp54BridgeRequests *state, uint16_t source_bits, uint16_t *previous);
uint16_t dsp54_bridge_requests_state_ack(Dsp54BridgeRequests *state,
                                         uint16_t acknowledge_bits);
/* Idempotent line sampling. Only a changed peripheral input can supply new
 * edge evidence; CPU W1C/reset never invalidates this peripheral history. */
Dsp54BridgeRequestsResult dsp54_bridge_requests_state_sample_line(
    Dsp54BridgeRequests *state, uint16_t dispatch_mask,
    Dsp54BridgeRequestEdge *edge);

#endif /* DSP54_BRIDGE_REQUESTS_H */
