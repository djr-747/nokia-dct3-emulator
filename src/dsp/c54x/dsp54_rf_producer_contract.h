#ifndef DSP54_RF_PRODUCER_CONTRACT_H
#define DSP54_RF_PRODUCER_CONTRACT_H

#include <stdint.h>

#include "dsp/host/dsp54_rf_producer_types.h"

typedef enum Dsp54RfProducerOwnership {
    DSP54_RF_PRODUCER_PHYSICAL = 0,
    DSP54_RF_PRODUCER_DIAGNOSTIC_CLAIM = 1
} Dsp54RfProducerOwnership;

typedef struct Dsp54RfProducerPlan {
    Dsp54RfProducerTrigger trigger;
    Dsp54RfProducerMode mode;
    Dsp54RfWindowReason window_reason;
    uint8_t reconcile_elapsed;
} Dsp54RfProducerPlan;

typedef struct Dsp54RfProducerRequest {
    Dsp54RfProducerPlan plan;
    uint16_t channel;
    uint64_t elapsed_qs;
    uint64_t host_cycle;
    uint64_t rtc_mono;
    uint64_t dsp_steps;
    uint64_t consumed_deadline;
    uint64_t consumed_events;
    uint8_t consumed_valid;
} Dsp54RfProducerRequest;

/* Pure profile-to-producer mapping. Timing/deadline ownership stays in the
 * bridge callers; this only selects which existing COBBA producer is asked to
 * fill the next 32-word hardware block. */
static inline Dsp54RfProducerPlan dsp54_rf_producer_plan(
    Dsp54RfProducerTrigger trigger, int scan_profile,
    int search_dwell, int search_air)
{
    Dsp54RfProducerPlan plan = {
        .trigger = trigger,
        .mode = DSP54_RF_PRODUCER_MODE_TIMED_AIR,
        .window_reason = DSP54_RF_WINDOW_TIMED_FRAME,
        .reconcile_elapsed = 1u,
    };

    /* The live P04 scan latch owns this profile even if a caller's trigger is
     * a frame fallback; its untimed source never reconciles RF air cursors. */
    if (scan_profile) {
        plan.mode = DSP54_RF_PRODUCER_MODE_SCAN;
        plan.window_reason = DSP54_RF_WINDOW_P04_SCAN;
        plan.reconcile_elapsed = 0u;
        return plan;
    }
    if (search_dwell) {
        plan.window_reason = search_air
            ? DSP54_RF_WINDOW_SEARCH_AIR_DWELL
            : DSP54_RF_WINDOW_SEARCH_SCAN_DWELL;
        if (!search_air) {
            plan.mode = DSP54_RF_PRODUCER_MODE_SCAN;
        }
        return plan;
    }
    if (trigger == DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE)
        plan.window_reason = DSP54_RF_WINDOW_P03_BLOCK;
    return plan;
}

#endif /* DSP54_RF_PRODUCER_CONTRACT_H */
