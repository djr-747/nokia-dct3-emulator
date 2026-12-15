#include "dsp54_bridge_requests.h"
#include "dsp54_accif.h"

#include <string.h>

#define DSP54_REQUEST_FIQ1_ACK_BIT 0x0002u
#define DSP54_REQUEST_TIMER_BIT  0x0008u
/* UNFAITHFULL E2 hypothesis: a consumed complete 0100 tuple posts this source. */
#define DSP54_REQUEST_OUTPUT_COMPLETE_BIT 0x1000u
#define DSP54_REQUEST_OWNED_MASK (DSP54_REQUEST_FIQ1_ACK_BIT | \
                                  DSP54_REQUEST_TIMER_BIT | \
                                  DSP54_REQUEST_OUTPUT_COMPLETE_BIT | \
                                  DSP54_ACCIF_P1_SERIAL)

void dsp54_bridge_requests_init(Dsp54BridgeRequests *state)
{
    if (state)
        memset(state, 0, sizeof(*state));
}

uint16_t dsp54_bridge_requests_state_read_pa1(
    const Dsp54BridgeRequests *state)
{
    return state ? state->pending : 0u;
}

uint16_t dsp54_bridge_requests_state_peek_pa2(
    const Dsp54BridgeRequests *state, uint8_t *valid)
{
    if (valid)
        *valid = (uint8_t)(state && state->mask_valid);
    return state ? state->mask : 0u;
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

Dsp54BridgeRequestsResult dsp54_bridge_requests_state_sample_line(
    Dsp54BridgeRequests *state, uint16_t dispatch_mask,
    Dsp54BridgeRequestEdge *edge)
{
    uint16_t pending;
    Dsp54BridgeRequestLine next;
    if (!state || !edge)
        return DSP54_BRIDGE_REQUESTS_INVALID_ARGUMENT;
    *edge = DSP54_REQUEST_EDGE_NONE;
    pending = (uint16_t)(state->pending & dispatch_mask);
    next = !pending ? DSP54_REQUEST_LINE_LOW : !state->mask_valid ?
        DSP54_REQUEST_LINE_UNKNOWN : ((pending & (uint16_t)~state->mask) ?
        DSP54_REQUEST_LINE_HIGH : DSP54_REQUEST_LINE_LOW);
    if (state->line_sample_valid && state->sampled_pending == pending &&
        state->sampled_dispatch == dispatch_mask &&
        state->sampled_mask_valid == state->mask_valid &&
        (!state->mask_valid || state->sampled_mask == state->mask))
        return DSP54_BRIDGE_REQUESTS_OK;
    if (next != DSP54_REQUEST_LINE_LOW) {
        if (!state->line_sample_valid) {
            /* No prior baseline has been observed. Do not guess LOW. */
            *edge = DSP54_REQUEST_EDGE_POSSIBLE;
        } else if (state->line == DSP54_REQUEST_LINE_LOW) {
            *edge = next == DSP54_REQUEST_LINE_HIGH ?
                DSP54_REQUEST_EDGE_DEFINITE : DSP54_REQUEST_EDGE_POSSIBLE;
        } else if (state->line == DSP54_REQUEST_LINE_UNKNOWN ||
                   next == DSP54_REQUEST_LINE_UNKNOWN) {
            /* A changed source/configuration may conservatively introduce
             * an edge, but unchanged UNKNOWN is handled above. */
            *edge = DSP54_REQUEST_EDGE_POSSIBLE;
        }
    }
    state->line = next;
    state->sampled_pending = pending;
    state->sampled_dispatch = dispatch_mask;
    state->sampled_mask = state->mask;
    state->sampled_mask_valid = state->mask_valid;
    state->line_sample_valid = 1u;
    return DSP54_BRIDGE_REQUESTS_OK;
}

uint16_t dsp54_cmdlevel_request_word(uint16_t raw_port1,
                                     uint16_t mdisnd_tail,
                                     uint16_t mdisnd_head) {
    /* UNFAITHFULL legacy-family projection. Selected ROM6 bypasses this raw
     * API-cell view and uses the independent request-state adapter. */
    (void)mdisnd_tail; (void)mdisnd_head;
    return raw_port1;
}
