#ifndef DSP_HOST_DSP54_RF_PRODUCER_TYPES_H
#define DSP_HOST_DSP54_RF_PRODUCER_TYPES_H

#include <stdint.h>

/* Neutral RF producer contract values shared by the bridge and diagnostic
 * schedule observer. This header describes producer meaning, not observation. */
typedef enum Dsp54RfProducerTrigger {
    DSP54_RF_PRODUCER_TRIGGER_UNKNOWN = 0,
    DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE,
    DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE,
    DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE,
} Dsp54RfProducerTrigger;

typedef enum Dsp54RfProducerMode {
    DSP54_RF_PRODUCER_MODE_UNKNOWN = 0,
    DSP54_RF_PRODUCER_MODE_SCAN,
    DSP54_RF_PRODUCER_MODE_TIMED_AIR,
} Dsp54RfProducerMode;

typedef enum Dsp54RfWindowReason {
    DSP54_RF_WINDOW_UNKNOWN = 0,
    DSP54_RF_WINDOW_P04_SCAN,
    DSP54_RF_WINDOW_SEARCH_SCAN_DWELL,
    DSP54_RF_WINDOW_SEARCH_AIR_DWELL,
    DSP54_RF_WINDOW_TIMED_FRAME,
    DSP54_RF_WINDOW_P03_BLOCK,
    DSP54_RF_WINDOW_PA09_COMPARE,
} Dsp54RfWindowReason;

/* Native diagnostic policy, never inferred from a firmware descriptor. */
typedef enum Dsp54Pa09ProbeMode {
    DSP54_PA09_PROBE_DISABLED = 0,
    DSP54_PA09_PROBE_ONE_SHOT,
    DSP54_PA09_PROBE_CADENCE
} Dsp54Pa09ProbeMode;

typedef enum Dsp54Pa09ProbeCancelReason {
    DSP54_PA09_CANCEL_NONE = 0,
    DSP54_PA09_CANCEL_EXPLICIT,
    DSP54_PA09_CANCEL_RX_CLOSED,
    DSP54_PA09_CANCEL_RESET,
    DSP54_PA09_CANCEL_DESTROY,
    DSP54_PA09_CANCEL_COUNTER_INVALID,
    DSP54_PA09_CANCEL_TIME_OVERFLOW
} Dsp54Pa09ProbeCancelReason;

typedef enum Dsp54RfProbeProducerStatus {
    DSP54_RF_PROBE_NOT_DUE = 0,
    DSP54_RF_PROBE_PRODUCED,
    DSP54_RF_PROBE_RX_CLOSED,
    DSP54_RF_PROBE_RADIO_OFF,
    DSP54_RF_PROBE_FIFO_BUSY,
    DSP54_RF_PROBE_UNAVAILABLE,
    DSP54_RF_PROBE_NO_PRODUCTION
} Dsp54RfProbeProducerStatus;

typedef struct Dsp54RfProducerResult {
    Dsp54RfProbeProducerStatus status;
    uint32_t produced_words;
    uint32_t fifo_generation;
    uint8_t irq_requested;
} Dsp54RfProducerResult;

#endif /* DSP_HOST_DSP54_RF_PRODUCER_TYPES_H */
