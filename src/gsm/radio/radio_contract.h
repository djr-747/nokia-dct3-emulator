/* Contract-snapshot state type (refactor Phase 9B-15): the value-only
 * RF contract snapshot exchanged on the diagnostics seams. Extracted
 * verbatim from gsm/radio/radio.h; the umbrella still includes this
 * header, so no consumer changes in this slice. Scalar-only. */
#ifndef GSM_RADIO_CONTRACT_H
#define GSM_RADIO_CONTRACT_H

#include <stdint.h>

typedef struct CobbaRfContractState {
    uint32_t sample_seq;
    uint32_t frame;
    uint32_t pos;
    uint32_t sync_advance;
    uint32_t interval_reads;
    uint32_t transport_seq;
    uint32_t fifo_dropped;
    uint32_t fifo_underruns;
    unsigned fifo_count;
    unsigned fifo_clocked;
    unsigned xcch_pending;
    unsigned xcch_next;
    unsigned detector_synced;
    unsigned sch_capture_armed;
    /* Modelled post-acquisition PLUSSA/radio analog state; exact silicon
     * register/control bit is unresolved.  Not a p0D/p0B or RXC status. */
    unsigned agc_settled;
    unsigned ctsi_sync_pending;
    unsigned ctsi_oracle;
    unsigned rx_enabled;
    unsigned last_sample_from_fifo;
    unsigned last_sample_empty;
    unsigned last_sample_prov_valid;
    uint64_t last_sample_src_qs;
    uint32_t last_sample_src_fn;
    uint32_t last_sample_src_pos;
    uint32_t last_sample_src_block;
    char last_sample_src_burst;
    char last_sample_src_lane;
    unsigned last_fcch_valid;
    unsigned fcch_reference_valid;
    uint16_t detector_now_block;
    uint16_t detector_target_block;
    uint64_t detector_air_qs;
    uint64_t detector_local_qs;
    uint64_t detector_local_cycle;
    uint64_t last_fcch_qs;
    uint64_t fcch_reference_qs;
    unsigned bts_timeline;
    unsigned bts_locked;
    unsigned bts_cfg_frozen;
    unsigned serving_bsic_valid;
    uint8_t serving_bsic;
    uint32_t config_epoch;
    uint32_t assignment_generation;
    uint32_t assignment_config_epoch;
    uint32_t assignment_native_config_epoch;
    uint64_t master_cycle;
    uint64_t master_qs;
    uint64_t emitted_qs;
    uint32_t bts_phase_qs;
    uint16_t synth_arfcn;
    unsigned synth_programmed;
    char burst;
} CobbaRfContractState;

#endif
