/* Capture-owned RF state types (refactor Phase 9B-12): the slot-0 capture
 * setup state, retained image buffers, and block-phase cursors owned by
 * the capture pipeline. Extracted verbatim from gsm/radio/radio.h; the
 * umbrella still includes this header, so no consumer changes in this
 * slice. Scalar-only. */
#ifndef GSM_RADIO_CAPTURE_H
#define GSM_RADIO_CAPTURE_H

#include <stdint.h>

#define RF_CAPTURE_WORDS (21u * 32u)

typedef struct CobbaRfCaptureSetupState {
    uint32_t capture_epoch;
    uint32_t capture_block_generation;
    uint32_t fifo_block_generation;
    uint32_t capture_setup_arm_generation;
    unsigned capture_cursor;
    unsigned capture_count;
    unsigned fifo_count;
    unsigned capture_valid;
    unsigned capture_active;
    unsigned setup_pending;
    unsigned token_valid;
    uint32_t token_config_epoch;
    uint32_t token_assignment_generation;
    uint32_t token_native_config_epoch;
    uint16_t token_arfcn;
    uint8_t token_channel_type;
    uint8_t token_bsic;
    uint8_t token_tn;
    uint8_t token_subslot;
    uint8_t token_tsc;
    unsigned assigned_slot_carried;
    unsigned previous_valid;
    uint32_t previous_epoch;
    uint32_t previous_source_fn;
    uint32_t previous_source_pos;
    unsigned local_phase_valid;
    unsigned local_mod51;
    unsigned previous_phase_valid;
    unsigned previous_mod51;
    unsigned block_phase_active;
    unsigned block_phase_index;
    unsigned block_phase_use_current;
    uint64_t source_qs;
    uint32_t source_fn;
    uint32_t source_pos;
    int source_burst;
    unsigned source_valid;
} CobbaRfCaptureSetupState;


typedef struct {
    uint16_t words[RF_CAPTURE_WORDS];
    uint64_t src_qs[RF_CAPTURE_WORDS];
    uint32_t src_fn[RF_CAPTURE_WORDS];
    uint32_t src_pos[RF_CAPTURE_WORDS];
    char src_burst[RF_CAPTURE_WORDS];
    char src_lane[RF_CAPTURE_WORDS];
    unsigned count;
    unsigned cursor;
    int valid;
    int active;
    uint32_t epoch;
    uint32_t block_generation;
    uint32_t fifo_block_generation;
    uint32_t setup_arm_generation;
    int setup_pending;
    int token_valid;
    uint32_t token_config_epoch;
    uint32_t token_assignment_generation;
    uint32_t token_native_config_epoch;
    uint16_t token_arfcn;
    uint8_t token_channel_type;
    uint8_t token_bsic;
    uint8_t token_tn;
    uint8_t token_subslot;
    uint8_t token_tsc;
    int assigned_slot_carried;
    int streaming;
    /* Logical latched frame (first_air window's frame), independent of the
     * lead-shifted per-word src tags. */
    uint64_t frame;
} CobbaRfCaptureImage;


typedef struct {
    uint32_t current_epoch;
    uint32_t previous_epoch;
    uint32_t block_assignment_generation;
    uint32_t block_last_publication_epoch;
    uint8_t current_mod51;
    uint8_t previous_mod51;
    uint8_t current_valid;
    uint8_t previous_valid;
    uint8_t block_index;
    uint8_t block_use_current;
    uint8_t block_active;
    uint8_t reserved;
} CobbaRfCaptureBlockPhase;

#endif
