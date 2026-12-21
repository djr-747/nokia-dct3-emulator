#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "models/dsp_image_catalog.h"
#include "models/sha1.h"
#include "harness/dsp_image_request.h"

static int pass_count;
static int fail_count;
typedef struct FakePathState {
    const char *missing_path;
    const char *absolute_path;
    Dsp54ImageId absolute_image;
} FakePathState;

static FakePathState fake_paths;

#define CHECK(label, condition) do { \
    if (condition) { pass_count++; } \
    else { fail_count++; printf("  FAIL %s\n", label); } \
} while (0)

static void check_resolution(const char *label,
                             Dsp54ImageResolution result,
                             Dsp54ImageResolveError expected_error,
                             const Dsp54ImageSpec *expected_spec)
{
    CHECK(label, result.error == expected_error && result.spec == expected_spec);
}

static int fake_path_exists(const char *path)
{
    return path && *path &&
           (!fake_paths.missing_path ||
            strcmp(path, fake_paths.missing_path) != 0);
}

static Dsp54ImageHostEvidence fake_evidence(
    const Dsp54ImageProfileBinding *binding, const char *override_path)
{
    const Dsp54ImageSpec *default_spec = binding
        ? dsp54_image_spec(binding->default_image) : NULL;
    const Dsp54ImageSpec *override_spec =
        dsp54_image_spec_for_path(override_path);
    Dsp54ImageHostEvidence evidence = {
        override_spec ? override_spec->id : DSP54_IMAGE_UNKNOWN,
        fake_path_exists(override_path),
        fake_path_exists(default_spec ? default_spec->program_path : NULL),
    };

    if (fake_paths.absolute_path && override_path &&
        strcmp(fake_paths.absolute_path, override_path) == 0)
        evidence.override_image = fake_paths.absolute_image;
    return evidence;
}

static Dsp54ImageResolution resolve_image(
    const Dsp54ImageProfileBinding *binding, const char *override_path)
{
    return dsp54_image_resolve(binding, override_path,
                                fake_evidence(binding, override_path));
}

int main(void)
{
    const Dsp54ImageSpec *rom3 = dsp54_image_spec(DSP54_IMAGE_ROM3_UNSUPPORTED);
    const Dsp54ImageSpec *rom4 = dsp54_image_spec(DSP54_IMAGE_ROM4_PROGRAM);
    const Dsp54ImageSpec *rom5 = dsp54_image_spec(DSP54_IMAGE_ROM5_PROGRAM);
    const Dsp54ImageSpec *legacy6 =
        dsp54_image_spec(DSP54_IMAGE_ROM6_SOURCE_LEGACY);
    const Dsp54ImageSpec *rom6 = dsp54_image_spec(DSP54_IMAGE_ROM6_PROGRAM);
    const Dsp54ImageSpec *custom3 =
        dsp54_image_custom_spec(DSP54_RF_PROTOCOL_ROM3);
    const Dsp54ImageSpec *custom4 =
        dsp54_image_custom_spec(DSP54_RF_PROTOCOL_ROM4);
    const Dsp54ImageSpec *custom5 =
        dsp54_image_custom_spec(DSP54_RF_PROTOCOL_ROM5);
    const Dsp54ImageSpec *custom6 =
        dsp54_image_custom_spec(DSP54_RF_PROTOCOL_ROM6);
    const Dsp54ImageProfileBinding rom4_5110 = {
        DSP54_IMAGE_ROM4_PROGRAM,
        DSP54_IMAGE_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4),
    };
    const Dsp54ImageProfileBinding rom4_6110 = {
        DSP54_IMAGE_ROM4_PROGRAM,
        DSP54_IMAGE_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4),
    };
    const Dsp54ImageProfileBinding rom6_compatible = {
        DSP54_IMAGE_ROM6_PROGRAM,
        DSP54_IMAGE_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    };
    const Dsp54ImageProfileBinding rom3_profile = {
        DSP54_IMAGE_ROM3_UNSUPPORTED,
        DSP54_IMAGE_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM3),
    };
    const Dsp54ImageProfileBinding rom5_profile = {
        DSP54_IMAGE_ROM5_PROGRAM,
        DSP54_IMAGE_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM5),
    };
    Dsp54ImageResolution result;
    char *absolute_rom4_alias;
    char *absolute_rom6_runtime;
    char *absolute_unknown;

    CHECK("catalog has stable explicit slots",
          dsp54_image_catalog_count() == DSP54_IMAGE_COUNT);
    CHECK("ROM3 is explicit and unsupported",
          rom3 && rom3->protocol == DSP54_RF_PROTOCOL_ROM3 &&
          rom3->status == DSP54_IMAGE_STATUS_UNSUPPORTED);
    CHECK("legacy ROM6 source slot has no runtime path",
          legacy6 && legacy6->status == DSP54_IMAGE_STATUS_UNSUPPORTED &&
          legacy6->program_path == NULL && legacy6->drom_path == NULL);
    CHECK("ROM4 neutral geometry preserves 131070-byte BE16",
          rom4 && rom4->status == DSP54_IMAGE_STATUS_SELECTABLE &&
          strcmp(rom4->name, "rom4-program") == 0 &&
          rom4->geometry.file_bytes == 131070u &&
          rom4->geometry.loaded_words == 65535u &&
          rom4->geometry.address_words == 65536u &&
          rom4->geometry.word_order == DSP54_IMAGE_WORD_BE16 &&
          rom4->geometry.ovly_end == 0x2800u && !rom4->geometry.c542);
    CHECK("ROM4 DROM uses the neutral runtime path",
          rom4 && strcmp(rom4->drom_path, "firmware/dsp/rom4/drom.txt") == 0);
    CHECK("ROM5 includes both program pages and a separate data space",
          rom5 && rom5->protocol == DSP54_RF_PROTOCOL_ROM5 &&
          rom5->status == DSP54_IMAGE_STATUS_SELECTABLE &&
          strcmp(rom5->name, "rom5-program") == 0 &&
          rom5->geometry.file_bytes == 262144u &&
          rom5->geometry.loaded_words == 131072u &&
          rom5->geometry.address_words == 131072u &&
          rom5->geometry.word_order == DSP54_IMAGE_WORD_BE16 &&
          rom5->geometry.ovly_end == 0x2000u && rom5->geometry.c542 &&
          strcmp(rom5->drom_path, "firmware/dsp/rom5/drom.txt") == 0 &&
          rom5->drom_geometry.address_base == 0xB000u &&
          rom5->drom_geometry.address_words == 0x5000u);
    CHECK("ROM6 neutral geometry includes both acquired program pages",
          rom6 && rom6->status == DSP54_IMAGE_STATUS_SELECTABLE &&
          strcmp(rom6->name, "rom6-program") == 0 &&
          rom6->geometry.file_bytes == 262144u &&
          rom6->geometry.loaded_words == 131072u &&
          rom6->geometry.address_words == 131072u &&
          rom6->geometry.ovly_end == 0x2000u && rom6->geometry.c542);
    CHECK("ROM6 DROM uses the neutral runtime path",
          rom6 && strcmp(rom6->drom_path, "firmware/dsp/rom6/drom.txt") == 0);
    CHECK("ROM4 SHA-1 is pinned to content identity",
          rom4 && rom4->sha1_hex && strcmp(rom4->sha1_hex,
              "a05a1e96a8c36ec5a47e1ea059d15afa54ca5739") == 0 &&
          dsp54_image_spec_for_sha1(rom4->sha1_hex) == rom4);
    CHECK("ROM5 SHA-1 is pinned to content identity",
          rom5 && rom5->sha1_hex && strcmp(rom5->sha1_hex,
              "2b784950d9dc89705aaf7353b1d46603a5a282ad") == 0 &&
          dsp54_image_spec_for_sha1(rom5->sha1_hex) == rom5);
    CHECK("ROM6 SHA-1 is pinned to content identity",
          rom6 && rom6->sha1_hex && strcmp(rom6->sha1_hex,
              "6e24786bb44800d72655d90b854984259eabf1c7") == 0 &&
          dsp54_image_spec_for_sha1(rom6->sha1_hex) == rom6);
    {
        char digest[41];
        CHECK("ROM4 program bytes match pinned SHA-1",
              rom4 && dsp54_image_hash_file(rom4->program_path, digest) &&
              strcmp(digest, rom4->sha1_hex) == 0);
        CHECK("ROM4 DROM bytes match pinned SHA-1",
              rom4 && dsp54_image_hash_file(rom4->drom_path, digest) &&
              strcmp(digest, rom4->drom_sha1_hex) == 0);
        CHECK("ROM5 program bytes match pinned SHA-1",
              rom5 && dsp54_image_hash_file(rom5->program_path, digest) &&
              strcmp(digest, rom5->sha1_hex) == 0);
        CHECK("ROM5 DROM bytes match pinned SHA-1",
              rom5 && rom5->drom_sha1_hex &&
              dsp54_image_hash_file(rom5->drom_path, digest) &&
              strcmp(digest, rom5->drom_sha1_hex) == 0);
        CHECK("ROM6 program bytes match pinned SHA-1",
              rom6 && dsp54_image_hash_file(rom6->program_path, digest) &&
              strcmp(digest, rom6->sha1_hex) == 0);
        CHECK("ROM6 DROM bytes match pinned SHA-1",
              rom6 && dsp54_image_hash_file(rom6->drom_path, digest) &&
              strcmp(digest, rom6->drom_sha1_hex) == 0);
    }
    CHECK("all custom protocol contracts retain the 64K BE16 program span",
          custom3 && custom4 && custom5 && custom6 &&
          custom3->geometry.file_bytes == 131072u &&
          custom4->geometry.file_bytes == 131072u &&
          custom5->geometry.file_bytes == 131072u &&
          custom6->geometry.file_bytes == 131072u &&
          custom3->geometry.address_words == 65536u &&
          custom4->geometry.address_words == 65536u &&
          custom5->geometry.address_words == 65536u &&
          custom6->geometry.address_words == 65536u);
    CHECK("custom ROM3/ROM5 require explicit DROM geometry",
          custom3 && custom5 && !custom3->drom_path &&
          !custom5->drom_path && !custom3->drom_geometry.address_words &&
          !custom5->drom_geometry.address_words);

    CHECK("canonical ROM4 path resolves typed image",
          dsp54_image_spec_for_path("firmware/dsp/rom4/program.be16") == rom4);
    CHECK("legacy ROM4 path remains an explicit alias",
          dsp54_image_spec_for_path("re/dsp-5110/raw/dsp_full.bin") == rom4);
    CHECK("canonical ROM5 path resolves typed image",
          dsp54_image_spec_for_path("firmware/dsp/rom5/program.be16") == rom5);
    CHECK("canonical ROM6 path resolves typed image",
          dsp54_image_spec_for_path("firmware/dsp/rom6/program.be16") == rom6);
    CHECK("legacy build path remains an explicit alias",
          dsp54_image_spec_for_path("build/rom6_full_stitched.bin") == rom6);
    CHECK("analysis reconstruction output is not a runtime selector",
          dsp54_image_spec_for_path("build/dsp/rom6/program-stitched.be16") == NULL);
    CHECK("raw ROM6 acquisition path is analysis-only",
          dsp54_image_spec_for_path("re/dsp-8210/raw/rom6_full.bin") == NULL);
    CHECK("bare basename is not a selector",
          dsp54_image_spec_for_path("rom6_full_stitched.bin") == NULL);
    CHECK("absolute paths stay at the host composition edge",
          dsp54_image_spec_for_path("/tmp/alternate-dsp.bin") == NULL);

    result = resolve_image(&rom4_5110, NULL);
    check_resolution("5110 selects shared ROM4 image", result,
                     DSP54_IMAGE_RESOLVE_OK, rom4);
    result = resolve_image(&rom4_6110, "re/dsp-5110/raw/dsp_full.bin");
    check_resolution("6110 selects shared ROM4 alias", result,
                     DSP54_IMAGE_RESOLVE_OK, rom4);
    result = resolve_image(&rom6_compatible, NULL);
    check_resolution("compatible profile selects shared ROM6 image", result,
                     DSP54_IMAGE_RESOLVE_OK, rom6);
    result = resolve_image(&rom6_compatible,
                           "re/dsp-8210/raw/rom6_full.bin");
    check_resolution("raw ROM6 acquisition override is unknown", result,
                     DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE, NULL);
    result = resolve_image(&rom3_profile, NULL);
    check_resolution("explicit ROM3 slot is rejected", result,
                     DSP54_IMAGE_RESOLVE_UNSUPPORTED, NULL);
    result = resolve_image(&rom5_profile, NULL);
    check_resolution("explicit ROM5 slot is selectable", result,
                     DSP54_IMAGE_RESOLVE_OK, rom5);
    result = resolve_image(&rom6_compatible, rom5->program_path);
    check_resolution("ROM6-only binding rejects ROM5", result,
                     DSP54_IMAGE_RESOLVE_INCOMPATIBLE, NULL);
    result = resolve_image(&rom4_5110, "firmware/dsp/rom6/program.be16");
    check_resolution("incompatible selectable protocol is rejected", result,
                     DSP54_IMAGE_RESOLVE_INCOMPATIBLE, NULL);

    absolute_rom4_alias = realpath("firmware/dsp/rom4/program.be16", NULL);
    CHECK("absolute ROM4 runtime image exists", absolute_rom4_alias != NULL);
    if (absolute_rom4_alias) {
        CHECK("pure catalog leaves absolute identity to host",
              dsp54_image_spec_for_path(absolute_rom4_alias) == NULL);
        fake_paths.absolute_path = absolute_rom4_alias;
        fake_paths.absolute_image = rom4->id;
        result = resolve_image(&rom4_5110, absolute_rom4_alias);
        check_resolution("absolute ROM4 alias selects neutral image", result,
                         DSP54_IMAGE_RESOLVE_OK, rom4);
        fake_paths.absolute_path = NULL;
        free(absolute_rom4_alias);
    }

    absolute_rom6_runtime = realpath("firmware/dsp/rom6/program.be16", NULL);
    CHECK("absolute neutral ROM6 image exists", absolute_rom6_runtime != NULL);
    if (absolute_rom6_runtime) {
        fake_paths.absolute_path = absolute_rom6_runtime;
        fake_paths.absolute_image = rom6->id;
        result = resolve_image(&rom6_compatible, absolute_rom6_runtime);
        check_resolution("absolute neutral ROM6 selects by host identity", result,
                         DSP54_IMAGE_RESOLVE_OK, rom6);
        fake_paths.absolute_path = NULL;
        free(absolute_rom6_runtime);
    }

    /* Only the host identity matters to this pure resolver. */
    fake_paths.absolute_path = "/fixtures/rom6-source.bin";
    fake_paths.absolute_image = legacy6->id;
    CHECK("absolute source path does not select a runtime program",
          dsp54_image_spec_for_path(fake_paths.absolute_path) == NULL);
    result = resolve_image(&rom6_compatible, fake_paths.absolute_path);
    check_resolution("absolute source identity is rejected", result,
                     DSP54_IMAGE_RESOLVE_UNSUPPORTED, NULL);
    fake_paths.absolute_path = NULL;

    absolute_unknown = realpath("src/models/model.h", NULL);
    CHECK("absolute unknown test path exists", absolute_unknown != NULL);
    if (absolute_unknown) {
        result = resolve_image(&rom4_5110, absolute_unknown);
        check_resolution("absolute unknown override is rejected", result,
                         DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE, NULL);
        free(absolute_unknown);
    }
    fake_paths.missing_path = "/definitely/missing/dsp-image.be16";
    result = resolve_image(&rom4_5110, fake_paths.missing_path);
    check_resolution("missing override is rejected explicitly", result,
                     DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE, NULL);
    fake_paths.missing_path = rom4->program_path;
    result = resolve_image(&rom4_5110, NULL);
    check_resolution("missing default is rejected explicitly", result,
                     DSP54_IMAGE_RESOLVE_MISSING_DEFAULT, NULL);
    fake_paths.missing_path = NULL;

    {
        const Dsp54ImageProfileBinding invalid = { DSP54_IMAGE_UNKNOWN, 0u };
        result = resolve_image(&invalid, NULL);
        check_resolution("empty compatibility binding is rejected", result,
                         DSP54_IMAGE_RESOLVE_INVALID_BINDING, NULL);
        CHECK("resolver errors are diagnosable",
              strcmp(dsp54_image_resolve_error_name(
                         DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE),
                     "missing-override") == 0);
    }

    printf("dsp image catalog: %d passed, %d failed\n", pass_count, fail_count);
    return fail_count ? 1 : 0;
}
