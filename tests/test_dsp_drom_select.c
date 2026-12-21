/* Exercise model selection and transactional loading through the same
 * immutable image request used at handset startup. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "models/model.h"
#include "models/dsp_image_catalog.h"
#include "dsp/c54x/dct3_dsp54.h"
#include "dsp/c54x/dsp54_image_loader.h"
#include "harness/dsp_image_request.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

// Read one word out of a "addr: value" hex dump file. Returns 1 on hit.
static int dump_word(const char* path, unsigned want, unsigned* out) {
    FILE* f = fopen(path, "r");
    if (!f) return 0;
    char line[128];
    int hit = 0;
    while (fgets(line, sizeof line, f)) {
        unsigned a, v;
        if (sscanf(line, " %x : %x", &a, &v) == 2 && a == want) {
            *out = v & 0xFFFFu;
            hit = 1;
            break;
        }
    }
    fclose(f);
    return hit;
}

static int write_fixture(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");

    if (!f)
        return 0;
    fputs(text, f);
    return fclose(f) == 0;
}

static Dsp54ImageSelection selection_for(const char *name)
{
    const ModelProfile *profile = model_by_name(name);
    Dsp54ImageRequest request;
    dsp54_image_request_from_env(profile, &request);
    return machine_select_dsp_image(profile, &request);
}

int main(void) {
    unsetenv("DSP54_IMAGE");
    unsetenv("DSP54_PROTOCOL_OVERRIDE");
    unsetenv("DSP54_DROM");
    unsetenv("DSP54_DROM_GEOMETRY");
    unsetenv("DSP54_NODROM");

    // 1. Verified native-image bindings resolve both paths from the catalog.
    {
        static const struct {
            const char *model;
            Dsp54ImageId image;
        } selected[] = {
            { "5110", DSP54_IMAGE_ROM4_PROGRAM },
            { "6110", DSP54_IMAGE_ROM4_PROGRAM },
            { "3310", DSP54_IMAGE_ROM6_PROGRAM },
            { "8210", DSP54_IMAGE_ROM6_PROGRAM },
            { "3210", DSP54_IMAGE_ROM4_PROGRAM },
            { "3410", DSP54_IMAGE_ROM6_PROGRAM },
            { "7110", DSP54_IMAGE_ROM4_PROGRAM },
            { "8850", DSP54_IMAGE_ROM6_PROGRAM },
            { "8890", DSP54_IMAGE_ROM6_PROGRAM },
        };
        size_t i;
        char desc[80];
        for (i = 0; i < sizeof selected / sizeof selected[0]; i++) {
            const ModelProfile *p = model_by_name(selected[i].model);
            const Dsp54ImageSpec *image = p
                ? dsp54_image_spec(p->dsp_image_default) : NULL;
            snprintf(desc, sizeof desc, "%s selects catalog image", selected[i].model);
            CHECK(desc, p && image && image->id == selected[i].image);
            snprintf(desc, sizeof desc, "%s catalog has program and DROM paths", selected[i].model);
            CHECK(desc, image && image->program_path && *image->program_path &&
                  image->drom_path && *image->drom_path);
        }
    }
    // 2. Content spot: the masks disagree at 0xB041.
    {
        const Dsp54ImageSpec *rom6 = dsp54_image_spec(DSP54_IMAGE_ROM6_PROGRAM);
        const Dsp54ImageSpec *rom4 = dsp54_image_spec(DSP54_IMAGE_ROM4_PROGRAM);
        unsigned w6 = 0, w4 = 0;
        int h6 = dump_word(rom6 ? rom6->drom_path : NULL, 0xB041u, &w6);
        int h4 = dump_word(rom4 ? rom4->drom_path : NULL, 0xB041u, &w4);
        CHECK("8210 dump has 0xB041", h6);
        CHECK("5110 dump has 0xB041", h4);
        CHECK("8210 0xB041 reads 0x2EC6", h6 && w6 == 0x2EC6u);
        CHECK("5110 0xB041 reads 0x3986", h4 && w4 == 0x3986u);
        CHECK("masks mismatch at 0xB041 (negative-control premise)",
              h6 && h4 && w6 != w4);
    }

    // 2a. Catalog DROMs are complete, parseable tables for their image.
    {
        const Dsp54ImageSpec *rom4 =
            dsp54_image_spec(DSP54_IMAGE_ROM4_PROGRAM);
        const Dsp54ImageSpec *rom6 =
            dsp54_image_spec(DSP54_IMAGE_ROM6_PROGRAM);
        Dsp54DromGeometry g4 = {
            (uint16_t)rom4->drom_geometry.address_base,
            rom4->drom_geometry.address_words,
        };
        Dsp54DromGeometry g6 = {
            (uint16_t)rom6->drom_geometry.address_base,
            rom6->drom_geometry.address_words,
        };
        Dsp54DromLoadResult r4 =
            dsp54_validate_drom(rom4->drom_path, g4);
        Dsp54DromLoadResult r6 =
            dsp54_validate_drom(rom6->drom_path, g6);
        Dsp54StagedDrom staged = { 0 };

        CHECK("catalog ROM4 DROM has complete coverage",
              r4.error == DSP54_DROM_LOAD_OK &&
              r4.loaded_words == g4.address_words);
        CHECK("catalog ROM6 DROM has complete coverage",
              r6.error == DSP54_DROM_LOAD_OK &&
              r6.loaded_words == g6.address_words);
        r6 = dsp54_stage_drom(rom6->drom_path, g6,
                              rom6->drom_sha1_hex, &staged);
        CHECK("selected DROM stages from the pinned bytes",
              r6.error == DSP54_DROM_LOAD_OK && staged.values &&
              staged.address_base == g6.address_base &&
              staged.address_words == g6.address_words);
        dsp54_staged_drom_free(&staged);
        r6 = dsp54_stage_drom(rom6->drom_path, g6,
                              "0000000000000000000000000000000000000000",
                              &staged);
        CHECK("DROM digest mismatch fails closed before apply",
              r6.error == DSP54_DROM_LOAD_DIGEST_MISMATCH &&
              staged.values == NULL);
        dsp54_staged_drom_free(&staged);
    }

    // 2b. Invalid records fail closed before a checked loader mutates data.
    {
        const char *tmpdir = getenv("TMPDIR");
        char prefix[512], empty[528], malformed[528], out_of_range[528];
        char duplicate[528], short_file[528], missing[528];
        Dsp54DromGeometry one_word = { 0xB000u, 1u };
        Dsp54DromGeometry two_words = { 0xB000u, 2u };
        Dsp54DromLoadResult result;

        if (!tmpdir || !*tmpdir)
            tmpdir = ".";
        snprintf(prefix, sizeof prefix, "%s/dsp_drom_checked_%ld",
                 tmpdir, (long)getpid());
        snprintf(empty, sizeof empty, "%s.empty", prefix);
        snprintf(malformed, sizeof malformed, "%s.malformed", prefix);
        snprintf(out_of_range, sizeof out_of_range, "%s.range", prefix);
        snprintf(duplicate, sizeof duplicate, "%s.duplicate", prefix);
        snprintf(short_file, sizeof short_file, "%s.short", prefix);
        snprintf(missing, sizeof missing, "%s.missing", prefix);
        remove(empty);
        remove(malformed);
        remove(out_of_range);
        remove(duplicate);
        remove(short_file);

        CHECK("empty DROM fixture created", write_fixture(empty, ""));
        CHECK("empty DROM is rejected",
              (result = dsp54_validate_drom(empty, one_word)).error ==
                  DSP54_DROM_LOAD_EMPTY);
        CHECK("malformed DROM fixture created",
              write_fixture(malformed, "b000: nope\n"));
        CHECK("malformed DROM is rejected",
              (result = dsp54_validate_drom(malformed, one_word)).error ==
                  DSP54_DROM_LOAD_MALFORMED);
        CHECK("out-of-range DROM fixture created",
              write_fixture(out_of_range, "afff: 0000\n"));
        CHECK("out-of-range DROM is rejected",
              (result = dsp54_validate_drom(out_of_range, one_word)).error ==
                  DSP54_DROM_LOAD_OUT_OF_RANGE);
        CHECK("duplicate DROM fixture created",
              write_fixture(duplicate, "b000: 0001\nb000: 0002\n"));
        CHECK("duplicate DROM is rejected",
              (result = dsp54_validate_drom(duplicate, one_word)).error ==
                  DSP54_DROM_LOAD_DUPLICATE);
        CHECK("short DROM fixture created",
              write_fixture(short_file, "b000: 0001\n"));
        CHECK("short DROM is rejected",
              (result = dsp54_validate_drom(short_file, two_words)).error ==
                  DSP54_DROM_LOAD_INCOMPLETE);
        CHECK("missing DROM is rejected",
              (result = dsp54_validate_drom(missing, one_word)).error ==
                  DSP54_DROM_LOAD_OPEN);

        remove(empty);
        remove(malformed);
        remove(out_of_range);
        remove(duplicate);
        remove(short_file);
    }

    /* Data stores under an active read overlay are exercised with real
     * instructions in tests/c54/chips/test_mad2.c. Here the important
     * contract is that a failed image change leaves the live chip intact. */
    {
        Dsp54ImageSelection rom4 = selection_for("5110");
        Dsp54ImageSelection rom6 = selection_for("8210");
        setenv("DSP54_IMAGE", "firmware/dsp/rom5/program.be16", 1);
        Dsp54ImageSelection rom5 = selection_for("8210");
        unsetenv("DSP54_IMAGE");
        Dsp54ImageSelection bad = rom6;
        Dsp54BridgeImageLoadResult loaded;
        Dsp54 *dsp = NULL;
        CHECK("5110 loads the ROM4 table",
              !dsp54_bridge_load_selected_image(&rom4, 0, &dsp, &loaded) &&
              dsp && dsp54_data_peek(dsp, 0xB041) == 0x3986);
        Dsp54 *live = dsp;
        bad.drom_sha1[0] = bad.drom_sha1[0] == '0' ? '1' : '0';
        CHECK("failed ROM6 DROM verification preserves the ROM4 device",
              dsp54_bridge_load_selected_image(&bad, 0, &dsp, &loaded) != 0 &&
              dsp && dsp == live && dsp54_data_peek(dsp, 0xB041) == 0x3986);
        CHECK("8210 installs the ROM6 table after the failed attempt",
              !dsp54_bridge_load_selected_image(&rom6, 0, &dsp, &loaded) &&
              dsp && dsp54_data_peek(dsp, 0xB041) == 0x2EC6);
        CHECK("8210 ROM5 installs the acquired data table and upload dispatch",
              !dsp54_bridge_load_selected_image(&rom5, 0, &dsp, &loaded) &&
              dsp && dsp54_data_peek(dsp, 0xB041) == 0x10AE &&
              dsp54_data_peek(dsp, 0xB426) == 0x987B);
        CHECK("returning to the 8210 default restores the ROM6 table",
              !dsp54_bridge_load_selected_image(&rom6, 0, &dsp, &loaded) &&
              dsp && dsp54_data_peek(dsp, 0xB041) == 0x2EC6);
        dsp54_destroy(dsp);
    }

    printf("dsp drom selection: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
