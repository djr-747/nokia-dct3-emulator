#include "harness/dsp_machine_init.h"
#include "harness/dsp_image_request.h"

const char *dsp54_resolve_board_from_env(const ModelProfile *product,
                                         Dct3BoardRequest request,
                                         ModelProfile *board,
                                         Dsp54ImageRequest *image)
{
    dsp54_image_request_from_env(product, image);
    if (image->has_program_override || image->has_protocol_override) {
        Dsp54ImageSelection selection = machine_select_dsp_image(product, image);
        if (selection.error) return dsp54_image_resolve_error_name(selection.error);
        request.dsp = selection.protocol;
    }
    const char *error = dct3_board_resolve(product, &request, board);
    if (error) return error;
    if (!image->has_program_override && board->dsp_image_default != product->dsp_image_default)
        dsp54_image_request_from_env(board, image);
    return NULL;
}

Dsp54ImageResolveError dsp54_machine_init_from_env(Dct3Machine *machine,
                                 const ModelProfile *profile)
{
    Dsp54ImageRequest request;
    dsp54_image_request_from_env(profile, &request);
    return machine_init_with_image_request(machine, profile, &request);
}
