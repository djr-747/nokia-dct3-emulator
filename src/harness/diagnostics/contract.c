/* COBBA contract state (refactor Phase 9.8y; port narrowed in 9.10a).
 * The copy core reads a frozen source port instead of the live RF root;
 * the two public seams fill that port from the hub state. */

#include <stdint.h>
#include <string.h>

#include "mad2/cobba.h"
#include "harness/diagnostics/contract.h"
#include "gsm/radio/radio_ports.h"

/* Narrow read port for the contract copy core (Phase 9.10a).  Plain
 * value snapshot of exactly the hub fields the snapshot maps; the copy
 * below no longer reaches into CobbaRfState. */
typedef struct CobbaRfContractSource {
    uint32_t frame;
    uint32_t pos;
    uint32_t sample_seq;
    char burst;
    uint32_t sync_advance;
    uint32_t interval_reads;
    uint32_t transport_seq;
    uint32_t fifo_dropped;
    uint32_t fifo_underruns;
    unsigned fifo_count;
    int fifo_clocked;
    int xcch_pending;
    unsigned xcch_next;
    int detector_synced;
    int sch_capture_armed;
    int agc_settled;
    int ctsi_sync_pending;
    int ctsi_oracle;
    int rx_enabled;
    int last_sample_from_fifo;
    int last_sample_empty;
    int last_sample_prov_valid;
    uint64_t last_sample_src_qs;
    uint32_t last_sample_src_fn;
    uint32_t last_sample_src_pos;
    uint32_t last_sample_src_block;
    char last_sample_src_burst;
    char last_sample_src_lane;
    int last_fcch_valid;
    int fcch_reference_valid;
    uint16_t detector_now_block;
    uint16_t detector_target_block;
    uint64_t detector_air_qs;
    uint64_t detector_local_qs;
    uint64_t detector_local_cycle;
    uint64_t last_fcch_qs;
    uint64_t fcch_reference_qs;
    int bts_on;
    int bts_locked;
    int bts_frozen;
    unsigned bsic;
    uint32_t config_epoch;
    uint32_t assignment_generation;
    uint32_t assignment_config_epoch;
    uint32_t assignment_native_config_epoch;
    uint64_t master_cycle;
    uint64_t master_qs;
    uint64_t emitted_qs;
    uint32_t bts_phase_qs;
    uint16_t synth_arfcn;
} CobbaRfContractSource;

/* Sole CobbaRfState reader in this file (Phase 9.10a). */
static void rf_contract_source_fill(const GsmBtsState *bts, const CobbaRadio *radio, const CobbaHandset *handset, int bts_on, uint32_t bts_phase_qs, int bts_locked, uint64_t bts_emit_qs, int ctsi_sync_pending, int ctsi_oracle, uint32_t transport_last_seq,
                                    CobbaRfContractSource *src)
{
    uint64_t sched_read64;

    sched_read64 = bts_on
                 ? bts->clock.qs + (uint64_t)bts_phase_qs
                 : (uint64_t)radio->nreads + radio->sync_advance;
    src->frame =
        (uint32_t)(sched_read64 / (uint64_t)(unsigned)radio->acquisition.rpf);
    src->pos =
        (uint32_t)(sched_read64 % (uint64_t)(unsigned)radio->acquisition.rpf);
    src->sample_seq = bts_on ? (uint32_t)sched_read64 : radio->nreads;
    src->burst = gsm_ts0_sched(src->frame % 51u);
    src->sync_advance = radio->sync_advance;
    src->interval_reads = radio->interval_reads;
    src->transport_seq = transport_last_seq;
    src->fifo_dropped = handset->fifo_dropped;
    src->fifo_underruns = handset->fifo_underruns;
    src->fifo_count = handset->fifo_count;
    src->fifo_clocked = handset->fifo_clocked;
    src->xcch_pending = radio->acquisition.xcch_pending;
    src->xcch_next = radio->acquisition.xcch_next;
    src->detector_synced = radio->acquisition.detector_synced;
    src->sch_capture_armed = radio->acquisition.sch_capture_armed;
    src->agc_settled = radio->acquisition.agc_settled;
    src->ctsi_sync_pending = ctsi_sync_pending;
    src->ctsi_oracle = ctsi_oracle;
    src->rx_enabled = handset->rx_enabled;
    src->last_sample_from_fifo = handset->last_sample_from_fifo;
    src->last_sample_empty = handset->last_sample_empty;
    src->last_sample_prov_valid = handset->last_sample_prov_valid;
    src->last_sample_src_qs = handset->last_sample_src_qs;
    src->last_sample_src_fn = handset->last_sample_src_fn;
    src->last_sample_src_pos = handset->last_sample_src_pos;
    src->last_sample_src_block = handset->last_sample_src_block;
    src->last_sample_src_burst = handset->last_sample_src_burst;
    src->last_sample_src_lane = handset->last_sample_src_lane;
    src->last_fcch_valid = radio->acquisition.last_fcch_valid;
    src->fcch_reference_valid = radio->acquisition.fcch_reference_valid;
    src->detector_now_block = radio->acquisition.detector_now_block;
    src->detector_target_block = radio->acquisition.detector_target_block;
    src->detector_air_qs = radio->acquisition.detector_air_qs;
    src->detector_local_qs = radio->acquisition.detector_local_qs;
    src->detector_local_cycle = radio->acquisition.detector_local_cycle;
    src->last_fcch_qs = radio->acquisition.last_fcch_qs;
    src->fcch_reference_qs = radio->acquisition.fcch_reference_qs;
    src->bts_on = bts_on;
    src->bts_locked = bts_locked;
    src->bts_frozen = bts->frozen;
    src->bsic = bts->cfg.bsic;
    src->config_epoch = bts->epoch;
    src->assignment_generation = radio->rx_assignment.generation;
    src->assignment_config_epoch = radio->rx_assignment.config_epoch;
    src->assignment_native_config_epoch =
        radio->rx_assignment.native_config_epoch;
    src->master_cycle = bts->clock.cycle;
    src->master_qs = bts->clock.qs;
    src->emitted_qs = bts_emit_qs;
    src->bts_phase_qs = bts_phase_qs;
    src->synth_arfcn = handset->synth_arfcn;
}

static void rf_contract_state_copy(const CobbaRfContractSource *src,
                                   CobbaRfContractState *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof *out);
    out->sample_seq = src->sample_seq;
    out->frame = src->frame;
    out->pos = src->pos;
    out->sync_advance = src->sync_advance;
    out->interval_reads = src->interval_reads;
    out->transport_seq = src->transport_seq;
    out->fifo_dropped = src->fifo_dropped;
    out->fifo_underruns = src->fifo_underruns;
    out->fifo_count = src->fifo_count;
    out->fifo_clocked = src->fifo_clocked ? 1u : 0u;
    out->xcch_pending = src->xcch_pending ? 1u : 0u;
    out->xcch_next = (unsigned)src->xcch_next;
    out->detector_synced = src->detector_synced ? 1u : 0u;
    out->sch_capture_armed = src->sch_capture_armed ? 1u : 0u;
    out->agc_settled = src->agc_settled ? 1u : 0u;
    out->ctsi_sync_pending = src->ctsi_sync_pending ? 1u : 0u;
    out->ctsi_oracle = src->ctsi_oracle ? 1u : 0u;
    out->rx_enabled = src->rx_enabled ? 1u : 0u;
    out->last_sample_from_fifo = src->last_sample_from_fifo ? 1u : 0u;
    out->last_sample_empty = src->last_sample_empty ? 1u : 0u;
    out->last_sample_prov_valid = src->last_sample_prov_valid ? 1u : 0u;
    out->last_sample_src_qs = src->last_sample_src_qs;
    out->last_sample_src_fn = src->last_sample_src_fn;
    out->last_sample_src_pos = src->last_sample_src_pos;
    out->last_sample_src_block = src->last_sample_src_block;
    out->last_sample_src_burst = src->last_sample_src_burst;
    out->last_sample_src_lane = src->last_sample_src_lane;
    out->last_fcch_valid = src->last_fcch_valid ? 1u : 0u;
    out->fcch_reference_valid = src->fcch_reference_valid ? 1u : 0u;
    out->detector_now_block = src->detector_now_block;
    out->detector_target_block = src->detector_target_block;
    out->detector_air_qs = src->detector_air_qs;
    out->detector_local_qs = src->detector_local_qs;
    out->detector_local_cycle = src->detector_local_cycle;
    out->last_fcch_qs = src->last_fcch_qs;
    out->fcch_reference_qs = src->fcch_reference_qs;
    out->bts_timeline = src->bts_on ? 1u : 0u;
    out->bts_locked = src->bts_locked ? 1u : 0u;
    out->bts_cfg_frozen = src->bts_frozen ? 1u : 0u;
    out->serving_bsic_valid = (src->bts_on && src->bts_locked &&
                               src->bts_frozen &&
                               src->bsic <= 0x3fu) ? 1u : 0u;
    out->serving_bsic = (uint8_t)(src->bsic & 0x3fu);
    out->config_epoch = src->config_epoch;
    out->assignment_generation = src->assignment_generation;
    out->assignment_config_epoch = src->assignment_config_epoch;
    out->assignment_native_config_epoch = src->assignment_native_config_epoch;
    out->master_cycle = src->master_cycle;
    out->master_qs = src->master_qs;
    out->emitted_qs = src->emitted_qs;
    out->bts_phase_qs = src->bts_phase_qs;
    out->synth_arfcn = src->synth_arfcn;
    out->synth_programmed = src->synth_arfcn != 0xFFFFu ? 1u : 0u;
    out->burst = src->burst;
}
void cobba_rf_contract_peek_state(CobbaRfOwner *o, CobbaRfContractState *out)
{
    const CobbaRfState *rf = o->state;
    CobbaRfContractSource src;

    if (!out)
        return;
    memset(out, 0, sizeof *out);
    if (!rf->radio.init)
        return;
    rf_contract_source_fill(&rf->bts, &rf->radio, &rf->handset, rf->bts_on, rf->bts_phase_qs, rf->bts_locked, rf->bts_emit_qs, rf->ctsi_sync_pending, rf->ctsi_oracle, rf->transport_last_seq, &src);
    rf_contract_state_copy(&src, out);
}

void cobba_rf_contract_state(CobbaRfOwner *o, CobbaRfContractState *out)
{
    CobbaRfState *rf = o->state;
    CobbaRfContractSource src;

    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (!out)
        return;
    rf_refresh_air_cursor(&rf->bts, &rf->radio, rf->bts_on, rf->bts_phase_qs);
    rf_contract_source_fill(&rf->bts, &rf->radio, &rf->handset, rf->bts_on, rf->bts_phase_qs, rf->bts_locked, rf->bts_emit_qs, rf->ctsi_sync_pending, rf->ctsi_oracle, rf->transport_last_seq, &src);
    rf_contract_state_copy(&src, out);
}

void cobba_rf_contract_serving_bits(const CobbaRfOwner *o, unsigned *timeline,
                                    unsigned *locked, unsigned *frozen)
{
    /* A registration observer must not initialize or service the radio.
     * Refreshing its cached air cursor here writes DSP-owned state from
     * the MCU census, and none of those fields supplies these bits. */
    if (timeline)
        *timeline = *o->bts_on ? 1u : 0u;
    if (locked)
        *locked = *o->bts_locked ? 1u : 0u;
    if (frozen)
        *frozen = o->bts->frozen ? 1u : 0u;
}
