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
