#include "machine/machine.h"
#include "machine/dsp_domain.h"
#include "hw/extui/extui.h"

bool machine_extui_key_event(Dct3Machine *mach, uint8_t raw, bool down)
{
    const DspOps *dsp = machine_active_dsp(mach);
    if (mach->mad2.model->asic.dsp_accif_baud && dsp && dsp->mu4_key) {
        if (dsp_domain_sync(mach) != 0)
            return false;
        return dsp->mu4_key(machine_dsp_ctx(&mach->mad2, dsp),
                            machine_dsp_services_ref(mach), raw, down);
    }
    extui_key_event(&mach->mad2, raw, down);
    return true;
}

bool machine_matrix_key(Dct3Machine *mach, unsigned row, unsigned col, bool down)
{
    if (row >= 8 || col >= 8)
        return false;
#ifdef DCT3_NME3
    /* The AH89 serial controller schedules its first byte even if
     * no other peripheral has a deadline pending. */
    if (mach->mad2.model && mach->mad2.model->lcd.controller == LCD_RTE2HJ) {
        MbusState *bus = &mach->mad2.mbus;
        rte2hj_key(bus, mach->mad2.rtc_mono, row, col, down);
        peripheral_schedule(&mach->mad2.peripherals, mbus_next_wake(bus));
        return true;
    }
#endif
    uint8_t *cols = &mach->mad2.keypad.norm_cols[row];
    const uint8_t bit = (uint8_t)(1u << col);
    if (down)
        *cols |= bit;
    else
        *cols &= (uint8_t)~bit;
    mad2_keypad_irq(&mach->mad2.keypad, mach->mad2.mem, mach->mad2.mem_mask,
                    mach->mad2.model ? mach->mad2.model->mem.mmio_base : 0,
                    &mach->mad2.irq_pending);
    return false;
}

#ifdef DCT3_NME3
bool machine_rte2hj_hook(Dct3Machine *mach, bool lifted)
{
    if (!mach->mad2.model || mach->mad2.model->lcd.controller != LCD_RTE2HJ)
        return false;
    MbusState *bus = &mach->mad2.mbus;
    rte2hj_set_hook(bus, mach->mad2.rtc_mono, lifted);
    peripheral_schedule(&mach->mad2.peripherals, mbus_next_wake(bus));
    return true;
}
#endif

static bool get_jack(Dct3Machine *mach, Mu4Jack jack, bool *inserted)
{
    const DspOps *dsp = machine_active_dsp(mach);
    return dsp && dsp->mu4_jack && dsp->mu4_jack(machine_dsp_ctx(&mach->mad2, dsp), jack, inserted);
}

static bool set_jack(Dct3Machine *mach, Mu4Jack jack, bool inserted)
{
    const DspOps *dsp = machine_active_dsp(mach);
    return dsp && dsp->mu4_set_jack && dsp_domain_sync(mach) == 0 &&
           dsp->mu4_set_jack(machine_dsp_ctx(&mach->mad2, dsp), jack, inserted);
}

bool machine_mu4_stereo(Dct3Machine *mach, bool *inserted)
{
    return get_jack(mach, MU4_JACK_STEREO, inserted);
}

bool machine_set_mu4_stereo(Dct3Machine *mach, bool inserted)
{
    return set_jack(mach, MU4_JACK_STEREO, inserted);
}

bool machine_mu4_line_in(Dct3Machine *mach, bool *inserted)
{
    return get_jack(mach, MU4_JACK_LINE, inserted);
}

bool machine_set_mu4_line_in(Dct3Machine *mach, bool inserted)
{
    return set_jack(mach, MU4_JACK_LINE, inserted);
}
