#ifndef DSP54_BRIDGE_SYNTH_H
#define DSP54_BRIDGE_SYNTH_H

#include <stdint.h>
#include "dsp54_rf_synth.h"

typedef struct Dsp54RfSynthState {
    uint16_t staged_lo;
    uint16_t pll_lo;
    uint16_t pll_hi;
    uint16_t band_control;
    /* Raw pair freshness: 0=none; ROM4 uses 1=consumed, 2=fresh for its
     * historical P0C-edge behavior. ROM6 uses 2 for the last complete raw
     * command pair only: it never authorizes RX or changes the committed
     * chip state below. staged_lo is a write latch, never a commit. */
    uint8_t pll_valid;
    Dsp54Rom6SynthState rom6;
} Dsp54RfSynthState;

struct Dsp54BridgeCtx;
struct Dsp54SynthTraceEvent;

/* The 8210 ROM5/6 receive probes distinguish COBBA reset (P0C.4
 * low) from an active digitiser with no HAGAR commands delivered.
 * Partly programmed tuners still require the normal RF validation. */
typedef enum {
    DSP54_RX_NORMAL,
    DSP54_RX_COBBA_RESET,
    DSP54_RX_UNPROGRAMMED
} Dsp54RxPath;

Dsp54RxPath dsp54_bridge_rx_path(const struct Dsp54BridgeCtx *ctx);

/* Nonreturning fault only when a caller reaches an active physical boundary
 * with unresolved delivered ROM6 state; staging/setup alone never calls it. */
void dsp54_rf_synth_require_receiver(struct Dsp54BridgeCtx *ctx,
                                    const char *boundary);
void dsp54_rf_synth_trace_resolution(const struct Dsp54BridgeCtx *ctx,
                                      struct Dsp54SynthTraceEvent *event);
void dsp54_rf_synth_plussa_deliver(struct Dsp54BridgeCtx *ctx, uint16_t target,
                                   uint16_t lo, uint16_t hi);
int dsp54_rf_synth_port_write(struct Dsp54BridgeCtx *ctx,
                              uint16_t pa, uint16_t value);
int dsp54_rf_synth_timed_output_apply(struct Dsp54BridgeCtx *ctx,
                                      uint16_t p30, uint16_t lo, uint16_t hi,
                                      Dsp54Rom6SynthResult *result);

#endif
