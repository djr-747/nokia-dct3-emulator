/* The cable, MU4 board and infrared module share the serial interface. */
#include "machine/dsp_boot_mdi_internal.h"

#if DCT3_HAS_C54X
#include "machine/dsp_cold_internal.h"
#include "dsp/host/dsp_fbus.h"

bool dsp_cold_serial_control(ColdBoot *boot, uint64_t due)
{
    ColdState *state = &boot->state;
    const bool ir_fitted = boot->owner->mad2.model->asic.has_irda;
    if (ir_fitted && dsp_cold_irda_take(boot, due))
        return true;
    if (boot->version == 4 && dsp_boot_mdi_rom4_aux_active(&boot->aux_control, state->shared)) {
        if (boot->fbus && boot->fbus->rs232)
            atomic_store(&boot->fbus->rx_enabled, true);
        return true;
    }
    if (boot->version == 4 && boot->owner->mad2.model->asic.has_rs232 &&
        dsp_cold_rs232_take(boot, due))
        return true;
    if (boot->version == 6 && dsp_boot_mdi_rom6_aux_active(
            &boot->aux_control, &boot->aux_parameters, state->shared)) {
        if (boot->aux_control.edge) {
            state->phase = RUN_AUX_CONTROL;
            state->deadline = due + 29u;
        }
        return true;
    }
    if (!dsp_boot_mdi_aux_control(&boot->aux_control, state->shared, ir_fitted))
        return false;
    dsp_cold_irda_off(boot);
    if (boot->fbus && boot->fbus->rs232)
        dsp_fbus_reset_rx(boot->fbus);
    boot->aux_parameters.awaiting_parameters = 0;
    state->phase = RUN_AUX_CONTROL;
    state->deadline = due + (boot->version == 4 ? 7u : 5u);
    return true;
}

void dsp_cold_serial_receive(ColdBoot *boot, uint64_t now)
{
    if (dsp_cold_sir(boot)) {
        if (boot->irda.wire && boot->state.phase == RUN_SETUP)
            dsp_cold_irda_receive(boot, now);
        return;
    }
    dsp_cold_mu4_receive(boot, now);
    if (boot->fbus)
        dsp_cold_fbus_receive(boot, now);
}

uint64_t dsp_cold_serial_deadline(const ColdBoot *boot)
{
    if (dsp_cold_sir(boot))
        return boot->irda.wire && boot->state.phase == RUN_SETUP
            ? dsp_cold_irda_deadline(&boot->irda) : UINT64_MAX;
    const uint64_t mu4 = dsp_cold_mu4_deadline(boot);
    const uint64_t cable = boot->fbus ? dsp_cold_fbus_deadline(boot) : UINT64_MAX;
    return mu4 < cable ? mu4 : cable;
}
#endif
