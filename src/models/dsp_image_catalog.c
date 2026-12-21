#include "models/dsp_image_catalog.h"

#include <string.h>

#define GEOM(bytes, words, base, span, ovly, c542) \
    { (bytes), (words), (base), (span), 16u, (ovly), (c542), \
      DSP54_IMAGE_WORD_BE16 }
#define DROM_GEOM(base, words) { (base), (words) }

static const Dsp54ImageSpec g_images[DSP54_IMAGE_COUNT] = {
    [DSP54_IMAGE_UNKNOWN] = {
        DSP54_IMAGE_UNKNOWN, DSP54_RF_PROTOCOL_UNKNOWN,
        DSP54_IMAGE_STATUS_UNSUPPORTED, "unknown", NULL, NULL, NULL, NULL,
        DROM_GEOM(0u, 0u),
        GEOM(0u, 0u, 0u, 0u, 0u, 0u),
    },
    [DSP54_IMAGE_ROM3_UNSUPPORTED] = {
        DSP54_IMAGE_ROM3_UNSUPPORTED, DSP54_RF_PROTOCOL_ROM3,
        DSP54_IMAGE_STATUS_UNSUPPORTED, "rom3-unsupported", NULL, NULL, NULL, NULL,
        DROM_GEOM(0u, 0u),
        GEOM(0u, 0u, 0u, 0u, 0u, 0u),
    },
    [DSP54_IMAGE_ROM4_PROGRAM] = {
        DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4,
        DSP54_IMAGE_STATUS_SELECTABLE, "rom4-program",
        "firmware/dsp/rom4/program.be16",
        "a05a1e96a8c36ec5a47e1ea059d15afa54ca5739",
        "firmware/dsp/rom4/drom.txt",
        "e78c67ee23404f83c4d1b93e35f5821fbf1ed9e9",
        DROM_GEOM(0xB000u, 0x4000u),
        /* The recovered neutral file is exactly 65535 BE16 words.  The
         * loader's zero-initialized 64K-word address space supplies the final
         * zero slot; changing the bytes would change the pinned ROM4 image. */
        GEOM(131070u, 65535u, 0u, 65536u, 0x2800u, 0u),
    },
    [DSP54_IMAGE_ROM5_PROGRAM] = {
        DSP54_IMAGE_ROM5_PROGRAM, DSP54_RF_PROTOCOL_ROM5,
        DSP54_IMAGE_STATUS_SELECTABLE, "rom5-program",
        "firmware/dsp/rom5/program.be16",
        "2b784950d9dc89705aaf7353b1d46603a5a282ad",
        "firmware/dsp/rom5/drom.txt",
        "a40e992938bc894f0272e314cb5b1015b85ed73c",
        DROM_GEOM(0xB000u, 0x5000u),
        /* NSM-3 capture: two complete program pages, DARAM at 0080..1FFF.
         * The upper program slice is distinct from the data-space table. */
        GEOM(262144u, 131072u, 0u, 131072u, 0x2000u, 1u),
    },
    [DSP54_IMAGE_ROM6_SOURCE_LEGACY] = {
        DSP54_IMAGE_ROM6_SOURCE_LEGACY, DSP54_RF_PROTOCOL_ROM6,
        DSP54_IMAGE_STATUS_UNSUPPORTED, "rom6-source-legacy", NULL, NULL, NULL, NULL,
        DROM_GEOM(0u, 0u),
        GEOM(0u, 0u, 0u, 0u, 0u, 0u),
    },
    [DSP54_IMAGE_ROM6_PROGRAM] = {
        DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6,
        DSP54_IMAGE_STATUS_SELECTABLE, "rom6-program",
        "firmware/dsp/rom6/program.be16",
        "6e24786bb44800d72655d90b854984259eabf1c7",
        "firmware/dsp/rom6/drom.txt",
        "07e99673126c14a7f8e875b01ee7822b053419a6",
        DROM_GEOM(0xB000u, 0x5000u),
        GEOM(262144u, 131072u, 0u, 131072u, 0x2000u, 1u),
    },
};

/* These specs describe only the common architectural program address span.
 * ROM3/ROM5 carry no inferred DROM data; the loader requires an explicit
 * DROM file and geometry for those custom protocols. */
static const Dsp54ImageSpec g_custom[] = {
    { DSP54_IMAGE_ROM3_UNSUPPORTED, DSP54_RF_PROTOCOL_ROM3,
      DSP54_IMAGE_STATUS_SELECTABLE, "custom-rom3", NULL, NULL, NULL, NULL,
      DROM_GEOM(0u, 0u), GEOM(131072u, 65536u, 0u, 65536u, 0u, 0u) },
    { DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4,
      DSP54_IMAGE_STATUS_SELECTABLE, "custom-rom4", NULL, NULL,
      "firmware/dsp/rom4/drom.txt", "e78c67ee23404f83c4d1b93e35f5821fbf1ed9e9",
      DROM_GEOM(0xB000u, 0x4000u),
      GEOM(131072u, 65536u, 0u, 65536u, 0x2800u, 0u) },
    { DSP54_IMAGE_ROM5_PROGRAM, DSP54_RF_PROTOCOL_ROM5,
      DSP54_IMAGE_STATUS_SELECTABLE, "custom-rom5", NULL, NULL, NULL, NULL,
      DROM_GEOM(0u, 0u), GEOM(131072u, 65536u, 0u, 65536u, 0u, 0u) },
    { DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6,
      DSP54_IMAGE_STATUS_SELECTABLE, "custom-rom6", NULL, NULL,
      "firmware/dsp/rom6/drom.txt", "07e99673126c14a7f8e875b01ee7822b053419a6",
      DROM_GEOM(0xB000u, 0x5000u),
      GEOM(131072u, 65536u, 0u, 65536u, 0x2000u, 1u) },
};

static const Dsp54ImageAlias g_aliases[] = {
    /* The old ROM4 bytes are identical to the neutral complete runtime image. */
    { DSP54_IMAGE_ROM4_PROGRAM, "re/dsp-5110/raw/dsp_full.bin" },
    /* This historical build path remains a runtime compatibility alias. */
    { DSP54_IMAGE_ROM6_PROGRAM, "build/rom6_full_stitched.bin" },
};

static const Dsp54ImageSpec *spec_for_exact_path(const char *path)
{
    size_t i;

    for (i = 1; i < DSP54_IMAGE_COUNT; i++) {
        if (g_images[i].program_path &&
            strcmp(path, g_images[i].program_path) == 0)
            return &g_images[i];
    }
    for (i = 0; i < sizeof g_aliases / sizeof g_aliases[0]; i++) {
        if (strcmp(path, g_aliases[i].path) == 0)
            return &g_images[g_aliases[i].image];
    }
    return NULL;
}

size_t dsp54_image_catalog_count(void)
{
    return DSP54_IMAGE_COUNT;
}

const Dsp54ImageSpec *dsp54_image_catalog_at(size_t index)
{
    return index < DSP54_IMAGE_COUNT ? &g_images[index] : NULL;
}

const Dsp54ImageSpec *dsp54_image_spec(Dsp54ImageId id)
{
    return id > DSP54_IMAGE_UNKNOWN && id < DSP54_IMAGE_COUNT
        ? &g_images[id] : NULL;
}

const Dsp54ImageSpec *dsp54_image_spec_for_path(const char *path)
{
    if (!path || !*path)
        return NULL;
    if (path[0] == '/')
        return NULL;
    return spec_for_exact_path(path);
}

const Dsp54ImageSpec *dsp54_image_spec_for_sha1(const char *sha1_hex)
{
    size_t i;
    if (!sha1_hex || strlen(sha1_hex) != 40u)
        return NULL;
    for (i = 1; i < DSP54_IMAGE_COUNT; i++)
        if (g_images[i].sha1_hex &&
            strcmp(g_images[i].sha1_hex, sha1_hex) == 0)
            return &g_images[i];
    return NULL;
}

const Dsp54ImageSpec *dsp54_image_custom_spec(Dsp54RfProtocol protocol)
{
    return protocol >= DSP54_RF_PROTOCOL_ROM3 &&
           protocol <= DSP54_RF_PROTOCOL_ROM6
        ? &g_custom[(unsigned)protocol - (unsigned)DSP54_RF_PROTOCOL_ROM3]
        : NULL;
}

int dsp54_image_is_selectable(Dsp54ImageId id)
{
    const Dsp54ImageSpec *spec = dsp54_image_spec(id);
    return spec && spec->status == DSP54_IMAGE_STATUS_SELECTABLE;
}

size_t dsp54_image_alias_count(void)
{
    return sizeof g_aliases / sizeof g_aliases[0];
}

const Dsp54ImageAlias *dsp54_image_alias_at(size_t index)
{
    return index < dsp54_image_alias_count() ? &g_aliases[index] : NULL;
}

static int protocol_is_accepted(const Dsp54ImageProfileBinding *binding,
                                Dsp54RfProtocol protocol)
{
    if (!binding || protocol <= DSP54_RF_PROTOCOL_UNKNOWN ||
        protocol > DSP54_RF_PROTOCOL_ROM6)
        return 0;
    return (binding->accepted_protocols &
            DSP54_IMAGE_PROTOCOL_MASK(protocol)) != 0u;
}

static Dsp54ImageResolution resolution_error(Dsp54ImageResolveError error)
{
    Dsp54ImageResolution result = { NULL, error };
    return result;
}

Dsp54ImageResolution dsp54_image_resolve(
    const Dsp54ImageProfileBinding *binding,
    const char *override_path,
    Dsp54ImageHostEvidence evidence)
{
    const Dsp54ImageSpec *spec;
    int has_override;
    int selected_exists;

    if (!binding || binding->accepted_protocols == 0u)
        return resolution_error(DSP54_IMAGE_RESOLVE_INVALID_BINDING);

    has_override = override_path && *override_path;
    if (has_override) {
        spec = dsp54_image_spec(evidence.override_image);
        if (!spec) {
            return resolution_error(evidence.override_exists
                                    ? DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE
                                    : DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE);
        }
        selected_exists = evidence.override_exists;
    } else {
        spec = dsp54_image_spec(binding->default_image);
        if (!spec)
            return resolution_error(DSP54_IMAGE_RESOLVE_UNKNOWN_DEFAULT);
        selected_exists = evidence.default_exists;
    }

    if (spec->status != DSP54_IMAGE_STATUS_SELECTABLE)
        return resolution_error(DSP54_IMAGE_RESOLVE_UNSUPPORTED);
    if (!protocol_is_accepted(binding, spec->protocol))
        return resolution_error(DSP54_IMAGE_RESOLVE_INCOMPATIBLE);
    if (!selected_exists)
        return resolution_error(has_override
                                ? DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE
                                : DSP54_IMAGE_RESOLVE_MISSING_DEFAULT);

    {
        Dsp54ImageResolution result = { spec, DSP54_IMAGE_RESOLVE_OK };
        return result;
    }
}

const char *dsp54_image_resolve_error_name(Dsp54ImageResolveError error)
{
    switch (error) {
    case DSP54_IMAGE_RESOLVE_OK: return "ok";
    case DSP54_IMAGE_RESOLVE_INVALID_BINDING: return "invalid-binding";
    case DSP54_IMAGE_RESOLVE_UNKNOWN_DEFAULT: return "unknown-default";
    case DSP54_IMAGE_RESOLVE_MISSING_DEFAULT: return "missing-default";
    case DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE: return "unknown-override";
    case DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE: return "missing-override";
    case DSP54_IMAGE_RESOLVE_UNSUPPORTED: return "unsupported";
    case DSP54_IMAGE_RESOLVE_INCOMPATIBLE: return "incompatible";
    case DSP54_IMAGE_RESOLVE_DIGEST_MISMATCH: return "digest-mismatch";
    case DSP54_IMAGE_RESOLVE_INVALID_PROTOCOL_OVERRIDE: return "invalid-protocol-override";
    case DSP54_IMAGE_RESOLVE_PROTOCOL_WITHOUT_IMAGE: return "protocol-without-image";
    case DSP54_IMAGE_RESOLVE_PROTOCOL_MISMATCH: return "protocol-mismatch";
    case DSP54_IMAGE_RESOLVE_PATH_TOO_LONG: return "path-too-long";
    case DSP54_IMAGE_RESOLVE_DROM_UNAVAILABLE: return "drom-unavailable";
    case DSP54_IMAGE_RESOLVE_INVALID_DROM_GEOMETRY: return "invalid-drom-geometry";
    case DSP54_IMAGE_RESOLVE_COSIM_REQUIRED: return "cosim-required (set DSP54_COSIM=1)";
    default: return "invalid-error";
    }
}
#undef GEOM
#undef DROM_GEOM
