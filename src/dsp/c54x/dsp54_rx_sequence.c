/* Local receiver clock and gain sequence. No DSP state or BTS cursor
 * participates in the detector or in the capture-bank selection. */
#include "dsp54_rx_sequence.h"
#include "gsm/l1/gsm_dl.h"
#include <stddef.h>

_Static_assert(sizeof(Dsp54RxSequence) == 24 &&
               offsetof(Dsp54RxSequence, epoch) == 8 &&
               offsetof(Dsp54RxSequence, frame_hold) == 22,
               "D54SNAP receive sequence layout");

/* A falling P03 edge completes the finite 0834 receive profile.  When the
 * active compare is the selected 01F4 receive terminal, the frame-source
 * interrupt remains masked until the next P03 rising edge. */
int ctsi_rx_frame_hold_begin(uint16_t port4_latch,
                             uint16_t active_port0f_value,
                             int rx_selected)
{
    return port4_latch == 0x0834u &&
           active_port0f_value == 0x01F4u && rx_selected;
}

int ctsi_fcch_sweep_origin(uint64_t close_qs, int sweep_complete,
                           uint64_t *origin_qs)
{
    const uint64_t frame_qs = GSM_QS_PER_FRAME;
    uint64_t origin;

    if (!origin_qs || !close_qs || !sweep_complete)
        return 0;
    origin = close_qs - close_qs % frame_qs;
    /* Use the same TS0 calendar as the SCH deadline. The last frame
     * in a multiframe is idle, ten frames after the final FCCH. */
    while (origin && gsm_ts0_sched((origin / frame_qs) % 51u) != 'F')
        origin -= frame_qs;
    if (!origin)
        return 0;
    *origin_qs = origin;
    return 1;
}

/* During acquisition the relative compare owns an open receiver. In
 * the phase bank the terminal may follow a gate close. On PLUSSA a
 * loaded P04 profile still owns the transfer across that compare. The
 * falling P03 edge consumes P04, allowing the terminal to drop P03.8.
 * Clearing it earlier makes the resident send the fixed RF setup pair
 * in place of a queued neighbour divider. */
uint16_t ctsi_p03_compare_completion(uint16_t port3_latch,
                                     uint16_t active_port0f_value,
                                     int rx_selected, uint16_t profile,
                                     Dsp54RfTopology topology)
{
    if (active_port0f_value != 0x0ED8u)
        return port3_latch;
    if (ctsi_plussa_capture_pending(rx_selected, profile, topology) ||
        (!rx_selected && !(port3_latch & 1u)))
        return port3_latch;
    return port3_latch & (uint16_t)~0x0100u;
}

/* The P29 gain update can finish while P03 is already sampling TS0.
 * Keep the next block of that stream on its original clock. A receiver
 * with no live block must wait for a future SCH prefix. */
uint64_t ctsi_fcch_sch_deadline(uint64_t now, uint64_t pending,
                                       Dsp54RfProtocol protocol, uint16_t p04,
                                       Dsp54RfTopology topology, uint64_t *sch_qs)
{
    const Dsp54RfP04Result profile =
        dsp54_rf_p04_result_for_topology(protocol, p04, topology);
    const uint64_t scale = GSM_QS_PER_MCU_CYCLE;
    uint64_t fn = now / scale / GSM_QS_PER_FRAME;
    for (unsigned n = 0; n <= 51u; ++n, ++fn) {
        if (gsm_ts0_sched(fn % 51u) != 'S')
            continue;
        const uint64_t frame = fn * GSM_QS_PER_FRAME;
        const uint64_t first = frame + 32u - profile.capture_geometry.ordinary_lead_qs;
        if (first > UINT64_MAX / scale)
            return 0u;
        uint64_t deadline = first * scale;
        if (deadline <= now) {
            if (pending <= now || pending / scale >= frame + GSM_QS_PER_SLOT)
                continue;
            deadline = pending;
        }
        if (sch_qs)
            *sch_qs = frame;
        return deadline;
    }
    return 0u;
}

/* The gain and serving profiles accept the same transfer. */
static bool capture_profile(uint16_t p04)
{
    return p04 == 0x0299u || p04 == 0x0834u;
}

/* One setup with P03 closed, then two updates with P03 open. P29
 * carries calibration data. The 6130 continues with bit 12 clear. */
int ctsi_capture_p29_sequence_advance(uint16_t *stage, uint16_t value,
                                      int p03_enabled, uint16_t port4_latch)
{
    (void)value;
    if (!stage)
        return 0;
    if (!capture_profile(port4_latch)) {
        *stage = 0;
    } else if (!p03_enabled) {
        *stage = 1;
    } else if (*stage == 1) {
        *stage = 2;
    } else if (*stage == 2) {
        *stage = 0;
        return 1;
    }
    return 0;
}

/* Called at the receiver-gate falling edge. The retained refinement compare
 * owns completion, not the final numerical gain value written to P29.
 * READY retains the latest completed window until its P29 transaction commits;
 * another completed refinement may replace that pending origin. */
int ctsi_fcch_refinement_complete(uint16_t epoch_stage, uint16_t p04,
                                   uint16_t active_p0f, int rx_selected)
{
    return (epoch_stage == FCCH_EPOCH_REFINEMENT ||
            epoch_stage == FCCH_EPOCH_READY) &&
           p04 != 0x3A98u && p04 != 0x0032u &&
           active_p0f == 0x3A98u && !rx_selected;
}

/* Both P29 measurements begin with 101F, 100D, 13FD and count down
 * toward the 5,000 quarter-symbol boundary. Pack direction and the
 * last 14-bit word into the original latch. Keep separate latches since
 * a gain sweep and a finite image accept different profiles and tails. */
enum {
    P29_DESC = 0x8000u,
    P29_ASC = 0x4000u,
    P29_WORD = 0x3FFFu,
    P29_SWEEP_COMPLETE = 0xFFFFu,
    P29_TAIL_101F = 0xFFFEu,
    P29_TAIL_1031 = 0xFFFDu,
    P29_IMAGE_COMPLETE = 0xFFFCu
};

static uint16_t gain_step(uint16_t state, uint16_t value)
{
    switch (state) {
    case 0:
        return value == 0x101Fu ? 1u : 0u;
    case 1:
        return value == 0x100Du ? 2u : value == 0x101Fu ? 1u : 0u;
    case 2:
        return value == 0x13FDu ? (uint16_t)(P29_DESC | value) : 0u;
    }
    uint16_t last = state & P29_WORD;
    if (state & P29_DESC) {
        if (value >= 0x138Du && value < last)
            return P29_DESC | value;
        /* The two observed turns are 138D and 139C. */
        if (last > 0x139Cu)
            return 0;
    } else if (!(state & P29_ASC)) {
        return 0;
    }
    return value > last && value <= 0x13FDu ? (uint16_t)(P29_ASC | value) : 0u;
}

/* A P03 close before the trailing pair consumes a completed sweep.
 * Both the 13EC and 13FD upper terminals can release the phase bank. */
int ctsi_measurement_p29_sweep_advance(uint16_t *state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch)
{
    (void)port4_latch;
    if (!state)
        return 0;
    if (!p03_enabled) {
        *state = 0;
        return 0;
    }
    *state = gain_step(*state == P29_SWEEP_COMPLETE ? 0 : *state, value);
    if ((*state & P29_ASC) && value >= 0x13ECu) {
        *state = P29_SWEEP_COMPLETE;
        return 1;
    }
    return 0;
}

int ctsi_measurement_p29_sweep_complete(uint16_t state)
{
    return state == P29_SWEEP_COMPLETE;
}

/* An ordinary image must return to 13FD and then close with 101F/1031.
 * Further block edges and a new sweep can follow on the same P03 gate. */
int ctsi_measurement_p29_image_advance(uint16_t *state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch)
{
    if (!state)
        return 0;
    if (!p03_enabled || !capture_profile(port4_latch)) {
        *state = 0;
        return 0;
    }
    switch (*state) {
    case P29_TAIL_101F:
        *state = value == 0x101Fu ? P29_TAIL_1031 : 0u;
        return 0;
    case P29_TAIL_1031:
        *state = value == 0x1031u ? P29_IMAGE_COMPLETE : 0u;
        return *state == P29_IMAGE_COMPLETE;
    default:
        *state = gain_step(*state == P29_IMAGE_COMPLETE ? 0 : *state, value);
        if (*state == (P29_ASC | 0x13FDu))
            *state = P29_TAIL_101F;
        return 0;
    }
}

int ctsi_measurement_p29_image_complete(uint16_t state)
{
    return state == P29_IMAGE_COMPLETE;
}

/* P03 closes one finite FIFO/readout window; it does not deselect the block
 * source established by the deferred P0F terminal.  Keep refinement live
 * across incomplete windows until an external detector sweep supplies the
 * FCCH origin. READY retains that origin across unrelated receive windows
 * while awaiting commit. Pre-terminal scan windows remain idle. */
uint16_t ctsi_fcch_close_stage(uint16_t current_stage,
                               int detector_terminal)
{
    if (detector_terminal)
        return FCCH_EPOCH_READY;
    return current_stage == FCCH_EPOCH_REFINEMENT ||
           current_stage == FCCH_EPOCH_READY
         ? current_stage : FCCH_EPOCH_IDLE;
}

/* Close a finite P03 window. Before lock, the retained receive compare
 * decides whether a refinement finished. Once committed, only the P29
 * measurement sweep can release the capture bank at this edge. */
Dsp54RxClose dsp54_rx_close(Dsp54RxSequence *rx, uint64_t close_qs,
                             uint16_t profile, uint16_t compare)
{
    Dsp54RxClose result = {0};
    result.refining = rx->epoch <= FCCH_EPOCH_READY;
    if (result.refining) {
        uint64_t origin = 0;
        result.complete = ctsi_fcch_refinement_complete(
            rx->epoch, profile, compare, rx->compare_selected);
        result.terminal = ctsi_fcch_sweep_origin(close_qs, result.complete, &origin);
        if (result.terminal) {
            rx->origin_qs = origin;
        } else if (rx->epoch != FCCH_EPOCH_READY) {
            rx->origin_qs = 0;
            rx->acquisition_step = 0;
        }
        rx->epoch = ctsi_fcch_close_stage(rx->epoch, result.terminal);
    } else {
        result.complete = ctsi_measurement_p29_sweep_complete(rx->sweep);
        if (rx->epoch == FCCH_EPOCH_COMMITTED)
            rx->epoch = FCCH_EPOCH_CAPTURED;
    }
    result.released = result.complete && rx->capture_selected;
    if (result.released)
        rx->capture_selected = 0;
    rx->sweep = rx->image = 0;
    if (ctsi_rx_frame_hold_begin(profile, compare, rx->compare_selected))
        rx->frame_hold = 1;
    return result;
}

/* Acquisition can start at a different point from an ordinary transfer.
 * Only the finite-image classifier selects the next P27 readout here. */
Dsp54RxTransfer dsp54_rx_update(Dsp54RxSequence *rx, uint16_t value,
                                 bool gate_open, uint16_t profile)
{
    Dsp54RxTransfer result = { .previous = rx->capture_step };
    result.capture = ctsi_capture_p29_sequence_advance(
        &rx->capture_step, value, gate_open, profile);
    result.image = ctsi_measurement_p29_image_advance(
        &rx->image, value, gate_open, profile);
    result.sweep = ctsi_measurement_p29_sweep_advance(
        &rx->sweep, value, gate_open, profile);
    if (result.capture)
        rx->capture_selected = 1;
    return result;
}
