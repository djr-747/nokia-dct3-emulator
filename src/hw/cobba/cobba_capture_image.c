/* COBBA capture image and two-bank pipeline state helpers. */

#include <stdint.h>
#include <string.h>

#include "mad2/cobba.h"
#include "gsm/radio/radio_ports.h"
#include "cobba_capture_internal.h"

/* Phase 9.8s: block/image/pipeline owners folded from cobba.c. */

void rf_capture_block_phase_reset(CobbaRadio *radio)
{
    memset(&radio->capture_block_phase, 0,
           sizeof radio->capture_block_phase);
}

void rf_capture_block_transaction_reset(CobbaRadio *radio)
{
    radio->capture_block_phase.block_assignment_generation = 0u;
    radio->capture_block_phase.block_last_publication_epoch = 0u;
    radio->capture_block_phase.block_index = 0u;
    radio->capture_block_phase.block_use_current = 0u;
    radio->capture_block_phase.block_active = 0u;
}

static void rf_capture_block_phase_swap_banks(CobbaRfCaptureBlockPhase *phase)
{
    uint32_t epoch = phase->current_epoch;
    uint8_t mod51 = phase->current_mod51;
    uint8_t valid = phase->current_valid;

    phase->current_epoch = phase->previous_epoch;
    phase->current_mod51 = phase->previous_mod51;
    phase->current_valid = phase->previous_valid;
    phase->previous_epoch = epoch;
    phase->previous_mod51 = mod51;
    phase->previous_valid = valid;
}

void rf_capture_image_save_current(const CobbaRadio *radio,
    uint32_t fifo_block_generation, CobbaRfCaptureImage *dst)
{
    if (!dst)
        return;
    memset(dst, 0, sizeof *dst);
    memcpy(dst->words, radio->capture, sizeof dst->words);
    memcpy(dst->src_qs, radio->capture_src_qs, sizeof dst->src_qs);
    memcpy(dst->src_fn, radio->capture_src_fn, sizeof dst->src_fn);
    memcpy(dst->src_pos, radio->capture_src_pos, sizeof dst->src_pos);
    memcpy(dst->src_burst, radio->capture_src_burst, sizeof dst->src_burst);
    memcpy(dst->src_lane, radio->capture_src_lane, sizeof dst->src_lane);
    dst->count = radio->capture_count;
    dst->cursor = radio->capture_cursor;
    dst->valid = (radio->capture_valid || radio->capture_active) &&
                 radio->capture_count != 0u;
    dst->active = radio->capture_active;
    dst->epoch = radio->capture_epoch;
    dst->block_generation = radio->capture_block_generation;
    dst->fifo_block_generation = fifo_block_generation;
    dst->setup_arm_generation = radio->capture_setup_arm_generation;
    dst->setup_pending = radio->capture_setup_pending;
    dst->token_valid = radio->capture_token_valid;
    dst->token_config_epoch = radio->capture_token_config_epoch;
    dst->token_assignment_generation =
        radio->capture_token_assignment_generation;
    dst->token_native_config_epoch =
        radio->capture_token_native_config_epoch;
    dst->token_arfcn = radio->capture_token_arfcn;
    dst->token_channel_type = radio->capture_token_channel_type;
    dst->token_bsic = radio->capture_token_bsic;
    dst->token_tn = radio->capture_token_tn;
    dst->token_subslot = radio->capture_token_subslot;
    dst->token_tsc = radio->capture_token_tsc;
    dst->assigned_slot_carried = radio->capture_assigned_slot_carried;
    dst->streaming = radio->capture_streaming;
    dst->frame = radio->capture_frame;
}

static void rf_capture_image_load_current(CobbaRadio *radio,
                                          const CobbaRfCaptureImage *src)
{
    if (!src)
        return;
    memcpy(radio->capture, src->words, sizeof radio->capture);
    memcpy(radio->capture_src_qs, src->src_qs, sizeof radio->capture_src_qs);
    memcpy(radio->capture_src_fn, src->src_fn, sizeof radio->capture_src_fn);
    memcpy(radio->capture_src_pos, src->src_pos, sizeof radio->capture_src_pos);
    memcpy(radio->capture_src_burst, src->src_burst,
           sizeof radio->capture_src_burst);
    memcpy(radio->capture_src_lane, src->src_lane,
           sizeof radio->capture_src_lane);
    radio->capture_count = src->count;
    radio->capture_cursor = src->cursor;
    radio->capture_valid = src->valid;
    radio->capture_active = src->active;
    radio->capture_epoch = src->epoch;
    radio->capture_block_generation = src->block_generation;
    radio->capture_setup_arm_generation = src->setup_arm_generation;
    radio->capture_setup_pending = src->setup_pending;
    radio->capture_token_valid = src->token_valid;
    radio->capture_token_config_epoch = src->token_config_epoch;
    radio->capture_token_assignment_generation =
        src->token_assignment_generation;
    radio->capture_token_native_config_epoch =
        src->token_native_config_epoch;
    radio->capture_token_arfcn = src->token_arfcn;
    radio->capture_token_channel_type = src->token_channel_type;
    radio->capture_token_bsic = src->token_bsic;
    radio->capture_token_tn = src->token_tn;
    radio->capture_token_subslot = src->token_subslot;
    radio->capture_token_tsc = src->token_tsc;
    radio->capture_assigned_slot_carried = src->assigned_slot_carried;
    radio->capture_streaming = src->streaming;
    radio->capture_frame = src->frame;
}

void rf_capture_pipeline_clear_previous(CobbaRadio *radio)
{
    memset(&radio->capture_previous, 0, sizeof radio->capture_previous);
    radio->capture_pipeline_swapped = 0;
    radio->capture_block_phase.previous_epoch = 0u;
    radio->capture_block_phase.previous_mod51 = 0u;
    radio->capture_block_phase.previous_valid = 0u;
    rf_capture_block_transaction_reset(radio);
}

void rf_capture_pipeline_swap_previous(CobbaRadio *radio,
                                       CobbaHandset *handset)
{
    rf_capture_image_save_current(radio, handset->fifo_block_generation,
                                  &handset->capture_swap);
    rf_capture_image_load_current(radio, &radio->capture_previous);
    memcpy(&radio->capture_previous, &handset->capture_swap,
           sizeof radio->capture_previous);
    rf_capture_block_phase_swap_banks(&radio->capture_block_phase);
}
