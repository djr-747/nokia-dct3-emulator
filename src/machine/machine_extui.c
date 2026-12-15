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

bool machine_mu4_stereo(Dct3Machine *mach, bool *inserted)
{
    const DspOps *dsp = machine_active_dsp(mach);
    return dsp && dsp->mu4_stereo && dsp->mu4_stereo(machine_dsp_ctx(&mach->mad2, dsp), inserted);
}

bool machine_set_mu4_stereo(Dct3Machine *mach, bool inserted)
{
    const DspOps *dsp = machine_active_dsp(mach);
    return dsp && dsp->mu4_set_stereo && dsp_domain_sync(mach) == 0 &&
           dsp->mu4_set_stereo(machine_dsp_ctx(&mach->mad2, dsp), inserted);
}
