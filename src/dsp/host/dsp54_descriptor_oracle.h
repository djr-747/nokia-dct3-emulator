/* Explicit native UNFAITHFULL decoder-input experiment; never default RF. */
#ifndef DSP54_DESCRIPTOR_ORACLE_HOST_H
#define DSP54_DESCRIPTOR_ORACLE_HOST_H
#include <stddef.h>
#include <stdint.h>

typedef enum Dsp54OracleState {
    DSP54_ORACLE_DISABLED = 0,
    DSP54_ORACLE_WAIT_ZERO,
    DSP54_ORACLE_WAIT_EDGE,
    DSP54_ORACLE_ARMED,
    DSP54_ORACLE_DONE,
    DSP54_ORACLE_ERROR,
    /* Emitted ownership event, never a persistent controller state. */
    DSP54_ORACLE_CLAIMED,
    DSP54_ORACLE_WAIT_FILL_DONE,
    DSP54_ORACLE_SECOND_ARMED,
    DSP54_ORACLE_SECOND_QUEUED,
    DSP54_ORACLE_WAIT_REARM,
    DSP54_ORACLE_REARM_ARMED,
    DSP54_ORACLE_REARM_QUEUED,
    DSP54_ORACLE_WAIT_REARM_PROGRESS,
    DSP54_ORACLE_WAIT_REARM_PARAMETER,
    DSP54_ORACLE_WAIT_REARM_STORE,
    /* Raw5 was published, but native2427 has not yet cleared kind bit3. */
    DSP54_ORACLE_WAIT_REARM_KIND
} Dsp54OracleState;

/* Finite diagnostic programs, never independently combinable knobs. SINGLE
 * retains the legacy one-window eligibility for kind1/1 or kind9/4. */
typedef enum Dsp54OracleScenario {
    DSP54_ORACLE_SCENARIO_SINGLE = 0,
    DSP54_ORACLE_SCENARIO_KIND1_PAIR = 1,
    DSP54_ORACLE_SCENARIO_KIND9_PAIR = 2,
    DSP54_ORACLE_SCENARIO_KIND9_REARM = 3,
    /* ID 4 is retired and must remain invalid. */
    DSP54_ORACLE_SCENARIO_KINDC_SINGLE = 5
} Dsp54OracleScenario;

typedef struct Dsp54OracleConfig {
    Dsp54OracleScenario scenario;
} Dsp54OracleConfig;

static inline int dsp54_oracle_config_valid(Dsp54OracleConfig config)
{
    switch (config.scenario) {
    case DSP54_ORACLE_SCENARIO_SINGLE:
    case DSP54_ORACLE_SCENARIO_KIND1_PAIR:
    case DSP54_ORACLE_SCENARIO_KIND9_PAIR:
    case DSP54_ORACLE_SCENARIO_KIND9_REARM:
    case DSP54_ORACLE_SCENARIO_KINDC_SINGLE: return 1;
    default: return 0;
    }
}

static inline unsigned dsp54_oracle_window_limit(Dsp54OracleScenario scenario)
{
    switch (scenario) {
    case DSP54_ORACLE_SCENARIO_SINGLE:
    case DSP54_ORACLE_SCENARIO_KINDC_SINGLE: return 1u;
    case DSP54_ORACLE_SCENARIO_KIND1_PAIR:
    case DSP54_ORACLE_SCENARIO_KIND9_PAIR: return 2u;
    case DSP54_ORACLE_SCENARIO_KIND9_REARM: return 8u;
    default: return 0u;
    }
}

typedef struct Dsp54OracleFixture {
    const int16_t *words;
    size_t word_count;
    uint64_t first_word;
    uint32_t provider_id, window_id;
    uint16_t source_arfcn;
    char burst;
    Dsp54OracleConfig config;
} Dsp54OracleFixture;

typedef struct Dsp54Rom6RequestRow {
    uint16_t raw_fill, kind, parameter, opaque_work;
    unsigned valid;
} Dsp54Rom6RequestRow;

/* Host owns immutable storage until process exit. Disabled makes no file IO.
 * Binding verifies the ACTUAL loaded program bytes, not its filename. */
const Dsp54OracleFixture *dsp54_descriptor_oracle_host_fixture(
    const void *program, size_t program_bytes);
void dsp54_descriptor_oracle_host_event(Dsp54OracleState state, uint64_t cycle,
    const Dsp54Rom6RequestRow *row, uint64_t cursor, unsigned admission);
/* Fatal contract violation: no diagnostic pop or physical fallback follows. */
void dsp54_descriptor_oracle_host_stop(uint64_t cycle,
    const Dsp54Rom6RequestRow *row, uint64_t cursor, unsigned admission)
    __attribute__((noreturn));
#endif
