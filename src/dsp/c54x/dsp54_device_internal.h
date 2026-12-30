#ifndef DCT3_DSP54_DEVICE_INTERNAL_H
#define DCT3_DSP54_DEVICE_INTERNAL_H

#include "dsp54_device.h"
#include "dsp/host/dsp_services.h"
#include "dsp/host/dsp_mdi_trace.h"
#include "dsp/host/dsp_hpi.h"
#include "chips/baseband/mad2_dsp.h"
#include "gsm/radio/radio_owner.h"

/* Owned by the native bridge. Only chip state crosses a save boundary. */
struct Dsp54 {
    Mad2Dsp chip;
    C54Stop stop;
    bool clocked, running;
    uint16_t (*read)(void *, uint16_t);
    void (*write)(void *, uint16_t, uint16_t, uint16_t);
    void *opaque;
    DspRadioPort tick_radio;
    CobbaRfOwner tick_rf_owner;
    /* A post-grant sample belongs to one DSP and one host boundary. */
    uint64_t ring_sample_cycle;
    MdiCursorSnapshot ring_sample;
    /* Independent of the scheduler sample. Observe all writes within
     * one grant together, after the mailbox has finished dispatching. */
    MdiCursorSnapshot mdi_trace;
    bool mdi_pending;
    bool quiet_ring_sample_valid, quiet_full_sample_current;
    uint8_t image_id[20];
    uint16_t rom[];
};

/* A boot tick can precede core allocation. After that, reuse the live
 * pointer projection until the owning radio changes. The sample tap is
 * selected afresh by each producer. */
static inline CobbaRfOwner *dsp54_tick_radio_owner(
    Dsp54 *dsp, const DspRadioPort *radio, CobbaRfOwner *boot_owner)
{
    if (!dsp) {
        *boot_owner = cobba_rf_owner_from_radio(radio);
        return boot_owner;
    }
    if (!dsp_radio_same_binding(radio, &dsp->tick_radio)) {
        dsp->tick_radio = *radio;
        dsp->tick_rf_owner = cobba_rf_owner_from_radio(radio);
    }
    dsp->tick_rf_owner.producer_observer = NULL;
    return &dsp->tick_rf_owner;
}

static inline void dsp54_invalidate_ring(Dsp54 *d)
{
    d->ring_sample.valid = 0;
    d->quiet_ring_sample_valid = false;
    d->quiet_full_sample_current = false;
}

/* Read the four shared mailbox words together at a grant boundary.
 * Only the device owns the data array. No host bus cycle is issued. */
static inline MdiCursorSnapshot dsp54_hpi_mdi_cursors(const Dsp54 *dsp)
{
    const uint16_t *data = dsp->chip.data;
    return (MdiCursorSnapshot){
        .snd_tail = data[DSP_HPI_MDISND_TAIL],
        .snd_head = data[DSP_HPI_MDISND_TAIL + 1u],
        .rcv_tail = data[DSP_HPI_MDIRCV_TAIL],
        .rcv_head = data[DSP_HPI_MDIRCV_TAIL + 1u],
        .valid = 1u,
    };
}

static inline void dsp54_note_mdi_write(Dsp54 *d, uint16_t word)
{
    if (dsp_hpi_mdi_cursor(word))
        d->mdi_pending = true;
}

static inline bool dsp54_in_idle(const Dsp54 *d)
{
    return d->chip.cpu.idle != 0;
}

/* Only after a positive dsp54_quiet_clocks result on the same device.
 * A stable DARAM poll must still retire its individual instructions. */
static inline void dsp54_advance_quiet(Dsp54 *d, unsigned clocks)
{
    if (!dsp54_in_idle(d)) {
        dsp54_step_cycles(d, (int)clocks);
        return;
    }
    mad2_dsp_advance_idle(&d->chip, clocks);
    d->stop = C54_STOP_DEADLINE;
}

#endif
