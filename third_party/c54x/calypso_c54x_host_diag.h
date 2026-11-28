/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef CALYPSO_C54X_HOST_DIAG_H
#define CALYPSO_C54X_HOST_DIAG_H

#include <stdint.h>

struct C54xState;

typedef enum C54xCorePointerDecision {
    C54X_CORE_POINTER_LEGACY = 0,
    C54X_CORE_POINTER_REDACT = 1,
    C54X_CORE_POINTER_NARROW = 2,
    C54X_CORE_POINTER_SUPPRESS = 3,
    C54X_CORE_POINTER_ROM6_RSSI_BRANCH_INPUT = 4
} C54xCorePointerDecision;

/* Addresses follow tools/dsp/rom6_symbols.yaml. The candidate statistic and
 * threshold labels remain provisional; the observer does not establish
 * sample-to-statistic causality. */
enum {
    C54X_ROM6_RSSI_SELECTOR_BIT_TEST_PC = 0x220Bu,
    C54X_ROM6_RSSI_SELECTOR_FLAGS_ADDR = 0x2627u,
    C54X_ROM6_RSSI_STATISTIC_CANDIDATE_ADDR = 0x3044u,
    C54X_ROM6_RSSI_THRESHOLD_CANDIDATE_ADDR = 0x3EAFu
};

typedef enum C54xCorePointerMap {
    C54X_CORE_POINTER_MAP_INVALID = 0,
    C54X_CORE_POINTER_MAP_UNMAPPED = 1,
    C54X_CORE_POINTER_MAP_DATA = 2,
    C54X_CORE_POINTER_MAP_API_RAM = 3
} C54xCorePointerMap;

typedef struct C54xCorePointerObservation {
    uint16_t ar2;
    uint16_t ar2_value;
    C54xCorePointerMap ar2_map;
    uint16_t ar5;
    uint16_t ar5_value;
    C54xCorePointerMap ar5_map;
    uint16_t mmr_al;
    uint16_t mmr_ah;
    uint16_t rom6_rssi_selector_flags_addr;
    uint16_t rom6_rssi_selector_flags;
    C54xCorePointerMap rom6_rssi_selector_flags_map;
    uint16_t rom6_rssi_statistic_candidate_addr;
    uint16_t rom6_rssi_statistic_candidate;
    C54xCorePointerMap rom6_rssi_statistic_candidate_map;
    uint16_t rom6_rssi_threshold_candidate_addr;
    uint16_t rom6_rssi_threshold_candidate;
    C54xCorePointerMap rom6_rssi_threshold_candidate_map;
} C54xCorePointerObservation;

/* Optional host-side RF observers used only by the core's opt-in diagnostic
 * traces.  The interpreter remains standalone: with no table installed every
 * observer fails closed, and no architectural state or snapshot bytes depend
 * on host RF state.  The MAD1 bridge installs an audited adapter at runtime. */
typedef struct C54xHostRfDiagState {
    uint32_t sample_seq;
    uint32_t frame;
    uint32_t pos;
    uint32_t fifo_dropped;
    uint32_t fifo_underruns;
    unsigned fifo_count;
    unsigned detector_synced;
    uint64_t master_cycle;
    uint64_t master_qs;
    uint64_t emitted_qs;
    uint32_t bts_phase_qs;
    char burst;
} C54xHostRfDiagState;

typedef struct C54xHostDiagOps {
    void (*rf_state)(C54xHostRfDiagState *out);
    uint32_t (*rf_last_frame)(void);
    uint32_t (*rf_last_pos)(void);
    char (*rf_last_burst)(void);
    uint32_t (*rf_time)(void);
    unsigned (*rf_fifo_count)(void);
    uint32_t (*rf_fifo_dropped)(void);
    uint32_t (*rf_fifo_underruns)(void);
    uint32_t (*rf_transport_last_seq)(void);
    int (*rf_fifo_prov_mode2_enabled)(void);
    int (*rf_last_sample_provenance)(uint64_t *src_qs,
                                     uint32_t *src_fn,
                                     uint32_t *src_pos,
                                     char *src_burst,
                                     char *src_lane,
                                     uint32_t *src_block,
                                     unsigned *index);
    void (*sch_burst)(uint32_t fn, unsigned bsic, uint8_t out[148]);
    /* Exact selected-image family binding from Dsp54ImageSelection. Only
     * the bridge may set this; zero/unknown is fail-closed. */
    uint8_t core_rom6_profile;
    /* Read-only bridge clocks for the private ROM6 COREPCWHEN row. */
    int (*core_pointer_clock)(uint64_t *dsp_steps, uint64_t *host_cycle);
    /* Called only for an exact COREPCWHEN instruction boundary. It gates
     * private output and supplies a narrow snapshot when selected; output
     * formatting remains in the core's existing diagnostic path. */
    C54xCorePointerDecision (*core_pointer_observe)(
        const struct C54xState *state,
        C54xCorePointerObservation *observation,
        int selected_rom6_profile);
} C54xHostDiagOps;

void c54x_set_host_diag_ops(const C54xHostDiagOps *ops);

#endif
