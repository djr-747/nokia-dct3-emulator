#include "harness/dsp_machine_init.h"
#include "harness/dsp_image_request.h"

Dsp54ImageResolveError dsp54_machine_init_from_env(Dct3Machine *machine,
                                 const ModelProfile *profile)
{
    Dsp54ImageRequest request;
    dsp54_image_request_from_env(profile, &request);
    return machine_init_with_image_request(machine, profile, &request);
}
