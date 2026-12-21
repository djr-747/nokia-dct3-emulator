#include "dsp54_bridge_requests.h"
#include "dsp54_accif.h"

#include <string.h>

/* UNFAITHFULL E2 hypothesis: a consumed complete 0100 tuple posts this source. */
#define DSP54_REQUEST_OUTPUT_COMPLETE_BIT 0x1000u
#define DSP54_REQUEST_OWNED_MASK (DSP54_REQUEST_MESSAGES | DSP54_REQUEST_BIT10 | \
                                  DSP54_REQUEST_TIMERS | \
                                  DSP54_REQUEST_OUTPUT_COMPLETE_BIT | \
                                  DSP54_ACCIF_P1_SERIAL)

void dsp54_bridge_requests_init(Dsp54BridgeRequests *state)
{
    if (state)
        memset(state, 0, sizeof(*state));
}

/* A full power-on starts with one message pending on each processor.
 * PA1.3 and PA1.10 are pending but masked. A DSP hold does not repower
 * the peripheral. */
void dsp54_bridge_requests_power_on(Dsp54BridgeRequests *state, uint16_t mask)
{
    if (!state)
        return;
    *state = (Dsp54BridgeRequests){
        .pending = DSP54_REQUEST_BIT10 | DSP54_REQUEST_TIMER | 1u,
        .mask = mask,
        .mask_valid = 1u,
        .line_sample_valid = 1u,
        .sampled_mask_valid = 1u,
        .sampled_mask = mask,
    };
}

uint16_t dsp54_bridge_requests_state_read_pa1(
    const Dsp54BridgeRequests *state)
{
    return state ? state->pending : 0u;
}

Dsp54BridgeRequestsResult dsp54_bridge_requests_state_read_pa2(
    const Dsp54BridgeRequests *state, uint16_t *mask)
{
    if (!state || !mask)
        return DSP54_BRIDGE_REQUESTS_INVALID_ARGUMENT;
    if (!state->mask_valid)
        return DSP54_BRIDGE_REQUESTS_MASK_UNINITIALIZED;
    *mask = state->mask;
    return DSP54_BRIDGE_REQUESTS_OK;
}

void dsp54_bridge_requests_state_write_pa2(Dsp54BridgeRequests *state,
                                           uint16_t mask)
{
    if (!state)
        return;
    state->mask = mask;
    state->mask_valid = 1u;
}

Dsp54BridgeRequestsResult dsp54_bridge_requests_state_assert(
    Dsp54BridgeRequests *state, uint16_t source_bits, uint16_t *previous)
{
    if (!state || !previous)
        return DSP54_BRIDGE_REQUESTS_INVALID_ARGUMENT;
    *previous = state->pending;
    if ((source_bits & (uint16_t)~DSP54_REQUEST_OWNED_MASK) != 0u)
        return DSP54_BRIDGE_REQUESTS_UNSUPPORTED_SOURCE;
    state->pending |= source_bits;
    return DSP54_BRIDGE_REQUESTS_OK;
}

uint16_t dsp54_bridge_requests_state_ack(Dsp54BridgeRequests *state,
                                         uint16_t acknowledge_bits)
{
    uint16_t previous;

    if (!state)
        return 0u;
    previous = state->pending;
    state->pending &= (uint16_t)~(acknowledge_bits &
                                  DSP54_REQUEST_OWNED_MASK);
    return previous;
}

static Dsp54BridgeRequestLine request_line(uint16_t pending, uint16_t mask,
                                           int valid)
{
    if (!pending)
        return DSP54_REQUEST_LINE_LOW;
    if (!valid)
        return DSP54_REQUEST_LINE_UNKNOWN;
    return (pending & ~mask) ? DSP54_REQUEST_LINE_HIGH : DSP54_REQUEST_LINE_LOW;
}

static Dsp54BridgeRequestEdge request_edge(const Dsp54BridgeRequests *state,
                                          uint16_t pending, uint16_t group)
{
    uint16_t before = state->sampled_pending & group;
    uint16_t after = pending & group;
    Dsp54BridgeRequestLine next = request_line(after, state->mask, state->mask_valid);
    if (next == DSP54_REQUEST_LINE_LOW)
        return DSP54_REQUEST_EDGE_NONE;
    if (!state->line_sample_valid)
        return DSP54_REQUEST_EDGE_POSSIBLE;
    if (before == after && state->sampled_mask_valid == state->mask_valid &&
        (!state->mask_valid || !((state->sampled_mask ^ state->mask) & group)))
        return DSP54_REQUEST_EDGE_NONE;
    Dsp54BridgeRequestLine prev = request_line(before, state->sampled_mask,
                                               state->sampled_mask_valid);
    if (prev == DSP54_REQUEST_LINE_UNKNOWN || next == DSP54_REQUEST_LINE_UNKNOWN)
        return DSP54_REQUEST_EDGE_POSSIBLE;
    return prev == DSP54_REQUEST_LINE_LOW ? DSP54_REQUEST_EDGE_DEFINITE
                                          : DSP54_REQUEST_EDGE_NONE;
}

Dsp54BridgeRequestEdges dsp54_bridge_requests_sample(
    Dsp54BridgeRequests *state, uint16_t dispatch_mask)
{
    /* The two message bits share an input. Mask changes may drop and
     * reassert that input even while a different input stays high. Keep
     * the existing serial and timed-output routing alongside the timer. */
    uint16_t pending = state->pending & dispatch_mask;
    Dsp54BridgeRequestEdges edges = {
        .int1 = request_edge(state, pending, DSP54_REQUEST_TIMERS |
                             DSP54_ACCIF_P1_SERIAL | DSP54_REQUEST_OUTPUT_COMPLETE_BIT),
        .int2 = request_edge(state, pending, DSP54_REQUEST_MESSAGES),
        .vec24 = request_edge(state, pending, DSP54_REQUEST_BIT10),
    };
    state->line = request_line(pending, state->mask, state->mask_valid);
    state->sampled_pending = pending;
    state->sampled_mask = state->mask;
    state->sampled_mask_valid = state->mask_valid;
    state->line_sample_valid = 1u;
    return edges;
}
