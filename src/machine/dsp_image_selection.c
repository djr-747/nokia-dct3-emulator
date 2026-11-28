/* Resolve and pin DSP program/DROM image identity at machine composition. */
#include "machine/machine.h"

#include "models/dsp_image_catalog.h"
#include <string.h>

static int image_selection_copy(char *dst, size_t cap, const char *src)
{
    size_t len;
    if (!dst || cap == 0u || !src || !*src)
        return 0;
    len = strlen(src);
    if (len >= cap)
        return 0;
    memcpy(dst, src, len + 1u);
    return 1;
}

Dsp54ImageSelection machine_select_dsp_image(
    const ModelProfile *prof, const Dsp54ImageRequest *request)
{
    Dsp54ImageProfileBinding binding = {
        prof ? prof->dsp_image_default : DSP54_IMAGE_UNKNOWN,
        prof ? prof->dsp_rf_protocol_mask : 0u,
    };
    const char *override_path = request && request->has_program_override
        ? request->program_path : NULL;
    const int has_override = override_path && *override_path;
    const int has_protocol_override = request &&
                                      request->has_protocol_override;
    const char *image_path = has_override ? override_path :
        (dsp54_image_spec(binding.default_image)
            ? dsp54_image_spec(binding.default_image)->program_path : NULL);
    const Dsp54ImageSpec *default_spec =
        dsp54_image_spec(binding.default_image);
    const int image_exists = request ? request->program_available :
        (default_spec && default_spec->sha1_hex != NULL);
    char program_sha1[DSP54_IMAGE_SHA1_HEX_LEN] = { 0 };
    const int program_hashed = request ? request->has_program_identity :
        (default_spec && default_spec->sha1_hex != NULL);
    if (program_hashed) {
        const char *digest = request ? request->program_sha1
                                     : default_spec->sha1_hex;
        memcpy(program_sha1, digest, sizeof program_sha1);
    }
    Dsp54ImageId candidate_id = program_hashed
        ? (dsp54_image_spec_for_sha1(program_sha1)
            ? dsp54_image_spec_for_sha1(program_sha1)->id
            : DSP54_IMAGE_UNKNOWN)
        : DSP54_IMAGE_UNKNOWN;
    Dsp54RfProtocol requested_protocol = has_protocol_override
        ? request->protocol_override : DSP54_RF_PROTOCOL_UNKNOWN;
    const Dsp54ImageSpec *candidate = dsp54_image_spec(candidate_id);
    Dsp54ImageHostEvidence evidence = {
        candidate_id,
        has_override ? image_exists : 0,
        default_spec && image_exists && candidate_id == binding.default_image,
    };
    Dsp54ImageResolution resolution;
    if (request && request->program_path_too_long) {
        resolution = (Dsp54ImageResolution){ NULL,
            DSP54_IMAGE_RESOLVE_PATH_TOO_LONG };
    } else if (has_protocol_override && !request->protocol_override_valid) {
        resolution = (Dsp54ImageResolution){ NULL,
            DSP54_IMAGE_RESOLVE_INVALID_PROTOCOL_OVERRIDE };
    } else if (has_protocol_override && requested_protocol == DSP54_RF_PROTOCOL_UNKNOWN) {
        resolution = (Dsp54ImageResolution){ NULL,
            DSP54_IMAGE_RESOLVE_INVALID_PROTOCOL_OVERRIDE };
    } else if (has_protocol_override && !has_override) {
        resolution = (Dsp54ImageResolution){ NULL,
            DSP54_IMAGE_RESOLVE_PROTOCOL_WITHOUT_IMAGE };
    } else if (has_override && candidate_id == DSP54_IMAGE_UNKNOWN &&
               has_protocol_override) {
        if (!image_exists)
            resolution = (Dsp54ImageResolution){ NULL,
                DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE };
        else if ((binding.accepted_protocols &
             DSP54_IMAGE_PROTOCOL_MASK(requested_protocol)) == 0u)
            resolution = (Dsp54ImageResolution){ NULL,
                DSP54_IMAGE_RESOLVE_INCOMPATIBLE };
        else
            resolution = (Dsp54ImageResolution){
                dsp54_image_custom_spec(requested_protocol),
                DSP54_IMAGE_RESOLVE_OK };
    } else if (!has_override && image_exists &&
               candidate_id != binding.default_image) {
        resolution = (Dsp54ImageResolution){ NULL,
            DSP54_IMAGE_RESOLVE_DIGEST_MISMATCH };
    } else if (!has_override && image_exists &&
               candidate_id == DSP54_IMAGE_UNKNOWN) {
        resolution = (Dsp54ImageResolution){ NULL,
            DSP54_IMAGE_RESOLVE_DIGEST_MISMATCH };
    } else {
        resolution = dsp54_image_resolve(&binding, override_path, evidence);
        if (has_protocol_override && resolution.spec &&
            resolution.spec->protocol != requested_protocol)
            resolution = (Dsp54ImageResolution){ NULL,
                DSP54_IMAGE_RESOLVE_PROTOCOL_MISMATCH };
    }
    Dsp54ImageSelection selection = { 0 };
    selection.id = candidate ? candidate->id : DSP54_IMAGE_UNKNOWN;
    selection.error = resolution.error;
    selection.load_error = DSP54_IMAGE_RESOLVE_OK;
    selection.protocol = resolution.spec ? resolution.spec->protocol :
        (candidate ? candidate->protocol : requested_protocol);
    selection.has_override = (uint8_t)(request
        ? request->has_program_override : has_override);
    selection.has_protocol_override = (uint8_t)has_protocol_override;

    /* Retain known rejected candidates for observation, but never infer a
     * protocol for unknown bytes without an explicit accepted contract. */
    if (resolution.spec) {
        selection.id = (has_override && candidate_id == DSP54_IMAGE_UNKNOWN)
            ? DSP54_IMAGE_UNKNOWN : resolution.spec->id;
        selection.protocol = resolution.spec->protocol;
        if (resolution.error == DSP54_IMAGE_RESOLVE_OK) {
            const int custom = selection.id == DSP54_IMAGE_UNKNOWN;
            const int explicit_drom_required = custom &&
                (selection.protocol == DSP54_RF_PROTOCOL_ROM3 ||
                 selection.protocol == DSP54_RF_PROTOCOL_ROM5);
            const char *drom_override = request && request->has_drom_override
                ? request->drom_path : NULL;
            const char *drom_path;
            const int drom_disabled = request && request->disable_drom;

            if (!program_hashed ||
                !image_selection_copy(selection.program_path,
                    sizeof selection.program_path, image_path)) {
                selection.error = program_hashed
                    ? DSP54_IMAGE_RESOLVE_PATH_TOO_LONG
                    : DSP54_IMAGE_RESOLVE_DIGEST_MISMATCH;
                return selection;
            }
            memcpy(selection.program_sha1, program_sha1,
                   sizeof selection.program_sha1);
            selection.has_program_identity = 1u;

            selection.load_drom = (uint8_t)(!drom_disabled ||
                                            explicit_drom_required);
            if (explicit_drom_required) {
                if (!request || !request->has_drom_geometry ||
                    !request->drom_geometry_valid) {
                    selection.load_error =
                        DSP54_IMAGE_RESOLVE_INVALID_DROM_GEOMETRY;
                    return selection;
                }
                selection.drom_address_base = request->drom_address_base;
                selection.drom_address_words = request->drom_address_words;
            } else {
                selection.drom_address_base =
                    resolution.spec->drom_geometry.address_base;
                selection.drom_address_words =
                    resolution.spec->drom_geometry.address_words;
            }
            if (!selection.load_drom)
                return selection;
            drom_path = drom_override && *drom_override
                ? drom_override : resolution.spec->drom_path;
            if (explicit_drom_required && (!drom_path || !*drom_path)) {
                selection.load_error = DSP54_IMAGE_RESOLVE_DROM_UNAVAILABLE;
                return selection;
            }
            if (request && request->drom_path_too_long) {
                selection.load_error = DSP54_IMAGE_RESOLVE_PATH_TOO_LONG;
                return selection;
            }
            if (!image_selection_copy(selection.drom_path,
                    sizeof selection.drom_path, drom_path)) {
                selection.load_error = drom_path && *drom_path
                    ? DSP54_IMAGE_RESOLVE_PATH_TOO_LONG
                    : DSP54_IMAGE_RESOLVE_DROM_UNAVAILABLE;
                return selection;
            }
            if (request && request->has_drom_identity) {
                memcpy(selection.drom_sha1, request->drom_sha1,
                       sizeof selection.drom_sha1);
            } else if (!drom_override && resolution.spec->drom_sha1_hex) {
                memcpy(selection.drom_sha1, resolution.spec->drom_sha1_hex,
                       sizeof selection.drom_sha1);
            } else {
                selection.load_error = DSP54_IMAGE_RESOLVE_DROM_UNAVAILABLE;
                return selection;
            }
            if (drom_override && (!request || !request->drom_available)) {
                selection.load_error = DSP54_IMAGE_RESOLVE_DROM_UNAVAILABLE;
                return selection;
            }
            if ((!drom_override || !*drom_override) &&
                resolution.spec->drom_sha1_hex &&
                strcmp(selection.drom_sha1,
                       resolution.spec->drom_sha1_hex) != 0) {
                selection.load_error = DSP54_IMAGE_RESOLVE_DROM_UNAVAILABLE;
                return selection;
            }
            selection.has_drom_identity = 1u;
        }
    }
    return selection;
}
