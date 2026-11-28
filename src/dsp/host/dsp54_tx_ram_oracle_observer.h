#ifndef DSP54_TX_RAM_ORACLE_OBSERVER_H
#define DSP54_TX_RAM_ORACLE_OBSERVER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum Dsp54TxRamOracleClockSource {
    DSP54_TX_RAM_ORACLE_CLOCK_LOCAL = 0,
    DSP54_TX_RAM_ORACLE_CLOCK_BTS_REFERENCE = 1,
} Dsp54TxRamOracleClockSource;

/* Application-owned policy for the explicit UNFAITHFULL diagnostic adapter.
 * Observation permission alone does not authorize the oracle. */
typedef struct Dsp54TxRamOracleOptions {
    int enabled;
    int private_mutation_enabled;
    enum Dsp54TxRamOracleClockSource clock_source;
} Dsp54TxRamOracleOptions;

Dsp54TxRamOracleOptions dsp54_tx_ram_oracle_options(void);

typedef enum Dsp54TxRamOracleEventKind {
    DSP54_TX_RAM_ORACLE_BIND_NO_INSTANCE = 0,
    DSP54_TX_RAM_ORACLE_BIND_ALLOCATION_FAILED,
    DSP54_TX_RAM_ORACLE_BIND_REJECTED,
    DSP54_TX_RAM_ORACLE_BIND_ENABLED,
    DSP54_TX_RAM_ORACLE_READY,
    DSP54_TX_RAM_ORACLE_COMPLETE_ASSIGNMENT_REJECTED,
    DSP54_TX_RAM_ORACLE_CONSUME_FAILED,
    DSP54_TX_RAM_ORACLE_WORD_REJECTED,
    DSP54_TX_RAM_ORACLE_SERVICE_NO_TIMING,
    DSP54_TX_RAM_ORACLE_SERVICE_REJECTED,
    DSP54_TX_RAM_ORACLE_SERVICE_NO_REFERENCE_TIMING,
} Dsp54TxRamOracleEventKind;

/* First existing timing-helper gate reached; observation does not select
 * another clock or change a deadline. */
typedef enum Dsp54TxTimingGate {
    DSP54_TX_TIMING_OK = 0,
    DSP54_TX_TIMING_NO_OUTPUT,
    DSP54_TX_TIMING_COUNTER_BLOCK_OFF,
    DSP54_TX_TIMING_COUNTER_INVALID,
    DSP54_TX_TIMING_COUNTER_UNANCHORED,
    DSP54_TX_TIMING_TRACE_EPOCH_MISSING,
    DSP54_TX_TIMING_SCALE_INVALID,
    DSP54_TX_TIMING_FREEFRAME_EPOCH_INVALID,
    DSP54_TX_TIMING_DEADLINE_ZERO,
    DSP54_TX_TIMING_PHASE_INVALID,
    DSP54_TX_TIMING_COUNTER_PERIOD_INVALID,
    DSP54_TX_TIMING_PROVIDER_AMBIGUOUS,
} Dsp54TxTimingGate;

typedef enum Dsp54TxTimingProvider {
    DSP54_TX_TIMING_PROVIDER_NONE = 0,
    DSP54_TX_TIMING_PROVIDER_RF_COUNTER,
    DSP54_TX_TIMING_PROVIDER_CTSI_COUNTER,
    DSP54_TX_TIMING_PROVIDER_TX_EPOCH,
} Dsp54TxTimingProvider;

typedef struct Dsp54TxTimingSnapshot {
    enum Dsp54TxTimingGate gate;
    enum Dsp54TxTimingProvider provider;
    uint64_t service_now;
    uint64_t frame_wrap_cycle;
    uint64_t compare_edge_cycle;
    uint64_t scale;
    uint64_t counter_tick;
    uint64_t trace_generation;
    /* The epoch deadline before the helper's existing advance operation. */
    uint64_t epoch_next;
    uint64_t epoch_generation;
    uint32_t counter_count;
    uint32_t counter_period;
    uint32_t counter_top;
    uint32_t counter_loaded_count;
    uint16_t compare_value;
    uint32_t epoch_phase;
    unsigned counter_block;
    unsigned freeframe;
    unsigned counter_valid;
    unsigned counter_anchored;
    unsigned compare_valid;
    unsigned compare_armed;
    unsigned epoch_valid;
} Dsp54TxTimingSnapshot;

/* Value-only observation: no borrowed C54/RF state or emulation callbacks. */
typedef struct Dsp54TxRamOracleEvent {
    enum Dsp54TxRamOracleEventKind kind;
    enum Dsp54TxRamOracleClockSource clock_source;
    unsigned status;
    unsigned image;
    unsigned protocol;
    uint32_t generation;
    uint32_t assignment_generation;
    uint32_t assignment_epoch;
    uint64_t captured_host;
    uint64_t captured_dsp;
    uint16_t address;
    uint8_t prior_words;
    int result;
    Dsp54TxTimingSnapshot timing;
} Dsp54TxRamOracleEvent;

void dsp54_tx_ram_oracle_observe(const Dsp54TxRamOracleEvent *event);

#ifdef __cplusplus
}
#endif

#endif /* DSP54_TX_RAM_ORACLE_OBSERVER_H */
