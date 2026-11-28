#ifndef DSP54_IMAGE_LOADER_H
#define DSP54_IMAGE_LOADER_H

#include <stddef.h>

#include "dct3_dsp54.h"
#include "machine/machine.h"
#include "models/dsp_image_catalog.h"

/* Result of one selected-image transaction. Paths and digests come from the
 * immutable machine selection; the helper retains the loaded program bytes. */
typedef struct Dsp54BridgeImageLoadResult {
    const Dsp54ImageSpec *image;
    const char *program_path;
    size_t program_bytes;
    const void *program_data;
} Dsp54BridgeImageLoadResult;

/* Resolve, validate, create and populate the selected C54x image. */
int dsp54_bridge_load_selected_image(
    const Dsp54ImageSelection *selection,
    int log_enabled,
    Dsp54 **dsp,
    Dsp54BridgeImageLoadResult *result);

#endif
