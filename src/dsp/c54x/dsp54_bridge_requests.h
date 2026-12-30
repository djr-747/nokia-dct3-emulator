#ifndef DSP54_BRIDGE_REQUESTS_H
#define DSP54_BRIDGE_REQUESTS_H

#include <stdint.h>

/* Per-machine peripheral state, separate from the shared API HPI words.
 * The sampled inputs record the previous levels of every interrupt group.
 * The aggregate line is retained for scheduler and snapshot compatibility. */
enum {
    DSP54_REQUEST_MESSAGES = 0x0003u, /* shared INT2 */
    DSP54_REQUEST_COARSE = 0x0004u,   /* P10 = P12 */
    DSP54_REQUEST_TIMER = 0x0008u,    /* P0D = P0F */
    DSP54_REQUEST_PAIRED = 0x0010u,   /* both equal */
    DSP54_REQUEST_TIMERS = 0x001cu,   /* shared INT1 */
    DSP54_REQUEST_BIT10 = 0x0400u,    /* vector 24 */
    DSP54_REQUEST_OUTPUT_COMPLETE_BIT = 0x1000u,
    /* Maskable request lines. Status bits 11 and 13..15 do not contribute. */
    DSP54_REQUEST_DISPATCH = 0x17FFu,
};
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
    uint8_t sampled_mask_valid;
} Dsp54BridgeRequests;

typedef enum Dsp54BridgeRequestsResult {
    DSP54_BRIDGE_REQUESTS_OK = 0,
    DSP54_BRIDGE_REQUESTS_MASK_UNINITIALIZED,
    DSP54_BRIDGE_REQUESTS_UNSUPPORTED_SOURCE,
    DSP54_BRIDGE_REQUESTS_INVALID_ARGUMENT,
} Dsp54BridgeRequestsResult;

typedef struct Dsp54BridgeRequestEdges {
    Dsp54BridgeRequestEdge int1, int2, vec24;
} Dsp54BridgeRequestEdges;

void dsp54_bridge_requests_init(Dsp54BridgeRequests *state);
void dsp54_bridge_requests_power_on(Dsp54BridgeRequests *state, uint16_t mask);
/* Re-sampling unchanged inputs cannot generate an interrupt, even when
 * the core has cleared IFR since the preceding sample. */
Dsp54BridgeRequestEdges dsp54_bridge_requests_sample(
    Dsp54BridgeRequests *state, uint16_t dispatch_mask);
uint16_t dsp54_bridge_requests_state_read_pa1(
    const Dsp54BridgeRequests *state);
Dsp54BridgeRequestsResult dsp54_bridge_requests_state_read_pa2(
    const Dsp54BridgeRequests *state, uint16_t *mask);
void dsp54_bridge_requests_state_write_pa2(Dsp54BridgeRequests *state,
                                           uint16_t mask);
Dsp54BridgeRequestsResult dsp54_bridge_requests_state_assert(
    Dsp54BridgeRequests *state, uint16_t source_bits, uint16_t *previous);
uint16_t dsp54_bridge_requests_state_ack(Dsp54BridgeRequests *state,
                                         uint16_t acknowledge_bits);

#endif /* DSP54_BRIDGE_REQUESTS_H */
