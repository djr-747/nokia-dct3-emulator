/* Selected C54x program/DROM transaction for the lifecycle bridge. */

#include "dsp54_bridge_image.h"
#include "dsp/host/dsp54_lifecycle_trace.h"
#include "calypso_c54x.h"
#include "models/sha1.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int dsp54_bridge_load_selected_image(
    const Dsp54ImageSelection *selection,
    int log_enabled,
    Dsp54 **dsp,
    Dsp54BridgeImageLoadResult *result)
{
    FILE *f;
    static uint8_t img[4 * C54X_DATA_SIZE];
    int geometry_ok;
    Dsp54DromGeometry drom_geometry = { 0u, 0u };
    Dsp54DromLoadResult drom_result = { DSP54_DROM_LOAD_OK, 0u };
    const Dsp54ImageSpec *image;
    const char *path;
    Dsp54StagedDrom staged_drom = { 0 };
    char actual_sha1[41];
    size_t nb;

    if (!selection || !dsp || !result)
        return -1;
    *result = (Dsp54BridgeImageLoadResult){ 0 };
    if (selection->error != DSP54_IMAGE_RESOLVE_OK ||
        selection->load_error != DSP54_IMAGE_RESOLVE_OK) {
        Dsp54ImageResolveError error =
            selection->error != DSP54_IMAGE_RESOLVE_OK
                ? selection->error : selection->load_error;
        Dsp54LifecycleTraceEvent event = {
            .kind = selection->has_override
                ? DSP54_LIFECYCLE_TRACE_IMAGE_REJECTED_OVERRIDE
                : DSP54_LIFECYCLE_TRACE_IMAGE_REJECTED_DEFAULT,
            .text = dsp54_image_resolve_error_name(error),
            .path = selection->program_path[0]
                ? selection->program_path : NULL,
        };
        dsp54_lifecycle_trace_emit(&event);
        return -1;
    }
    image = dsp54_image_spec(selection->id);
    if (!image && selection->id == DSP54_IMAGE_UNKNOWN &&
        selection->protocol >= DSP54_RF_PROTOCOL_ROM3 &&
        selection->protocol <= DSP54_RF_PROTOCOL_ROM6 &&
        selection->has_override && selection->has_protocol_override) {
        image = dsp54_image_custom_spec(selection->protocol);
    }
    if (!image) {
        Dsp54LifecycleTraceEvent event = {
            .kind = DSP54_LIFECYCLE_TRACE_IMAGE_UNAVAILABLE,
            .path = selection->program_path[0]
                ? selection->program_path : NULL,
        };
        dsp54_lifecycle_trace_emit(&event);
        return -1;
    }
    path = selection->program_path;
    if (!selection->has_program_identity || !path[0] ||
        strlen(selection->program_sha1) != 40u)
        return -1;
    f = fopen(path, "rb");
    if (!f) {
        Dsp54LifecycleTraceEvent event = {
            .kind = DSP54_LIFECYCLE_TRACE_IMAGE_UNAVAILABLE,
            .path = path,
        };
        dsp54_lifecycle_trace_emit(&event);
        return -1;
    }
    nb = fread(img, 1, sizeof img, f);
    geometry_ok = !ferror(f) && nb == image->geometry.file_bytes &&
        (nb % 2u) == 0u &&
        image->geometry.loaded_words == nb / 2u &&
        image->geometry.address_words >= image->geometry.loaded_words &&
        image->geometry.address_words <= 2u * C54X_DATA_SIZE;
    /* A full-size read cannot distinguish an exact-capacity image from one
     * with trailing data. Probe once more so the load-time hash covers the
     * exact selected file, not merely its expected-size prefix. */
    if (geometry_ok)
        geometry_ok = fgetc(f) == EOF && !ferror(f);
    fclose(f);
    if (geometry_ok) {
        dct3_sha1_hex(img, nb, actual_sha1);
        geometry_ok = strcmp(actual_sha1, selection->program_sha1) == 0 &&
            (!image->sha1_hex ||
             strcmp(selection->program_sha1, image->sha1_hex) == 0);
    }
    if (!geometry_ok) {
        Dsp54LifecycleTraceEvent event = {
            .kind = DSP54_LIFECYCLE_TRACE_IMAGE_GEOMETRY_MISMATCH,
            .path = path,
            .bytes = (uint64_t)nb,
        };
        dsp54_lifecycle_trace_emit(&event);
        return -1;
    }

    /* The selection owns both DROM identity and policy. Parse, hash and stage
     * the same file bytes before core creation; never consult process env or
     * reopen the path to obtain the applied table. */
    if (selection->load_drom) {
        if (!selection->has_drom_identity || !selection->drom_path[0] ||
            strlen(selection->drom_sha1) != 40u ||
            selection->drom_address_base > UINT16_MAX ||
            selection->drom_address_words == 0u) {
            drom_result = (Dsp54DromLoadResult){
                DSP54_DROM_LOAD_INVALID_ARGUMENT, 0u };
        } else {
            drom_geometry.address_base =
                (uint16_t)selection->drom_address_base;
            drom_geometry.address_words = selection->drom_address_words;
            drom_result = dsp54_stage_drom(selection->drom_path,
                drom_geometry, selection->drom_sha1, &staged_drom);
        }
        if (drom_result.error != DSP54_DROM_LOAD_OK) {
            Dsp54LifecycleTraceEvent event = {
                .kind = DSP54_LIFECYCLE_TRACE_DROM_REJECTED,
                .path = selection->drom_path,
                .drom_error = drom_result.error,
                .drom_loaded_words = drom_result.loaded_words,
                .drom_expected_words = drom_geometry.address_words,
            };
            dsp54_lifecycle_trace_emit(&event);
            dsp54_staged_drom_free(&staged_drom);
            return -1;
        }
    }

    /* A backend reset re-arms state while retaining the ownership record, but
     * the next lazy init creates a fresh C54x core.  Dispose of any previous
     * handle first so global port hooks and the active-core identity cannot
     * point at a stale instance. */
    if (*dsp) {
        dsp54_destroy(*dsp);
        *dsp = NULL;
    }
    *dsp = dsp54_create_selected(img, nb);
    if (!*dsp) {
        dsp54_staged_drom_free(&staged_drom);
        return -1;
    }
    /* The selected image carries the mask geometry. This avoids falling back
     * to handset acquisition provenance or a legacy path default. */
    dsp54_set_ovly_end(*dsp, image->geometry.ovly_end);
    dsp54_set_c542(*dsp, image->geometry.c542);
    dsp54_set_program_page1(*dsp,
        image->geometry.address_words > C54X_DATA_SIZE);
    /* Re-apply the checked table after create().  The legacy create path may
     * have preloaded ROM4 for compatibility, so this is the only selected-
     * image write that can replace it with ROM6 data. */
    if (selection->load_drom) {
        if (dsp54_apply_staged_drom(*dsp, &staged_drom) != 0) {
            drom_result = (Dsp54DromLoadResult){
                DSP54_DROM_LOAD_INVALID_ARGUMENT, 0u };
            Dsp54LifecycleTraceEvent event = {
                .kind = DSP54_LIFECYCLE_TRACE_DROM_REJECTED,
                .path = selection->drom_path,
                .drom_error = drom_result.error,
                .drom_loaded_words = drom_result.loaded_words,
                .drom_expected_words = drom_geometry.address_words,
            };
            dsp54_lifecycle_trace_emit(&event);
            dsp54_destroy(*dsp);
            *dsp = NULL;
            dsp54_staged_drom_free(&staged_drom);
            return -1;
        }
        if (log_enabled) {
            Dsp54LifecycleTraceEvent event = {
                .kind = DSP54_LIFECYCLE_TRACE_DROM_LOADED,
                .path = selection->drom_path,
                .drom_error = drom_result.error,
                .drom_loaded_words = drom_result.loaded_words,
                .drom_expected_words = drom_geometry.address_words,
            };
            dsp54_lifecycle_trace_emit(&event);
        }
    }
    dsp54_staged_drom_free(&staged_drom);
    result->image = image;
    result->program_path = path;
    result->program_bytes = nb;
    result->program_data = img;
    return 0;
}
