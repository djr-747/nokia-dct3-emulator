/* Handset-local FCCH refinement, capture transfer and P29 sequence. */
#ifndef DSP54_RX_SEQUENCE_H
#define DSP54_RX_SEQUENCE_H

#include "dsp54_rf_edge_contract.h"
#include <stdbool.h>
#include <stdint.h>

enum {
    FCCH_EPOCH_IDLE,
    FCCH_EPOCH_REFINEMENT,
    FCCH_EPOCH_READY,
    FCCH_EPOCH_COMMITTED,
    FCCH_EPOCH_CAPTURED,
    FCCH_EPOCH_LOCKED
};

/* Keep the on-disk order. The detector first stores an FCCH origin,
 * then the selected SCH origin on acquisition. The P0F selection stays
 * latched until reprogrammed, even while the P29 transaction changes. */
typedef struct {
    uint64_t origin_qs;
    uint16_t epoch, acquisition_step;
    uint16_t capture_step;
    uint16_t compare_selected, capture_selected;
    uint16_t sweep, image;
    uint16_t frame_hold;
} Dsp54RxSequence;

typedef struct {
    bool refining, complete, terminal, released;
} Dsp54RxClose;

typedef struct {
    uint16_t previous;
    bool capture, image, sweep;
} Dsp54RxTransfer;

Dsp54RxClose dsp54_rx_close(Dsp54RxSequence *rx, uint64_t close_qs,
                             uint16_t profile, uint16_t compare);
Dsp54RxTransfer dsp54_rx_update(Dsp54RxSequence *rx, uint16_t value,
                                 bool gate_open, uint16_t profile);

uint64_t ctsi_fcch_sch_deadline(uint64_t now, uint64_t pending,
                                       Dsp54RfProtocol protocol, uint16_t p04,
                                       Dsp54RfTopology topology, uint64_t *sch_qs);
int ctsi_fcch_sweep_origin(uint64_t close_qs, int sweep_complete,
                           uint64_t *origin_qs);
int ctsi_fcch_refinement_complete(uint16_t epoch_stage, uint16_t p04,
                                   uint16_t active_p0f, int rx_selected);
uint16_t ctsi_fcch_close_stage(uint16_t current_stage,
                               int detector_terminal);

int ctsi_rx_frame_hold_begin(uint16_t port4_latch,
                             uint16_t active_port0f_value,
                             int rx_selected);

/* The P04 latch is consumed on the falling edge of the receive gate. */
static inline bool ctsi_plussa_capture_pending(int selected, uint16_t profile,
                                                Dsp54RfTopology topology)
{
    return topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU && selected && profile;
}

uint16_t ctsi_p03_compare_completion(uint16_t port3_latch,
                                     uint16_t active_port0f_value,
                                     int rx_selected, uint16_t profile,
                                     Dsp54RfTopology topology);
int ctsi_capture_p29_sequence_advance(uint16_t *sequence_stage,
                                      uint16_t value, int p03_enabled,
                                      uint16_t port4_latch);
int ctsi_measurement_p29_sweep_advance(uint16_t *sequence_state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch);
int ctsi_measurement_p29_sweep_complete(uint16_t sequence_state);
int ctsi_measurement_p29_image_advance(uint16_t *sequence_state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch);
int ctsi_measurement_p29_image_complete(uint16_t sequence_state);

#endif
