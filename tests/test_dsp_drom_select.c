// Selected-image DROM paths come from the immutable catalog.  The profile
// supplies only a verified image ID; every ROM4/ROM6 backend profile
// therefore resolves its shared co-sim program and DROM from the catalog.
//
// DSP54_DROM/DSP54_NODROM are cleared first (cdbg_env memoizes per process,
// so the clear must precede every dsp54 call) and restored on exit. Run from
// the repo root (dump paths are cwd-relative, as in cosim runs).

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "models/model.h"
#include "models/dsp_image_catalog.h"
#include "dsp/c54x/dct3_dsp54.h"
#include "calypso_c54x_inspect.h"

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

// Read one BE word out of a dsp54_dump_full .data image.
static int data_word(const char* path, unsigned want, unsigned* out) {
    FILE* f = fopen(path, "rb");
    if (!f) return 0;
    if (fseek(f, (long)want * 2L, SEEK_SET) != 0) { fclose(f); return 0; }
    int hi = fgetc(f), lo = fgetc(f);
    fclose(f);
    if (hi == EOF || lo == EOF) return 0;
    *out = ((unsigned)hi << 8) | (unsigned)lo;
    return 1;
}

static int write_fixture(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");

    if (!f)
        return 0;
    fputs(text, f);
    return fclose(f) == 0;
}

int main(void) {
    const char* save_drom = getenv("DSP54_DROM") ? strdup(getenv("DSP54_DROM")) : NULL;
    const char* save_nodrom = getenv("DSP54_NODROM") ? strdup(getenv("DSP54_NODROM")) : NULL;
    unsetenv("DSP54_DROM");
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

    // 2c. PMST.DROM is a read overlay; same-address writes reach backing RAM.
    {
        C54xState *s = c54x_init();
        const uint16_t table[] = { 0x2EC6u, 0x33D8u };

        CHECK("DROM overlay fixture core created", s != NULL);
        if (s) {
            s->data[0xB041u] = 0x1111u;
            s->data[0xB042u] = 0x2222u;
            CHECK("DROM overlay installs independently of data backing",
                  c54x_install_drom(s, 0xB041u, 2u, table) == 0);
            s->pmst |= PMST_DROM;
            CHECK("DROM-on read selects immutable table",
                  c54x_test_data_load(s, 0xB042u) == 0x33D8u);
            c54x_test_data_store(s, 0xB042u, 0x0004u);
            CHECK("DROM-on store updates underlying data backing",
                  s->data[0xB042u] == 0x0004u);
            CHECK("DROM-on store does not corrupt visible table",
                  c54x_test_data_load(s, 0xB042u) == 0x33D8u);
            s->pmst &= (uint16_t)~PMST_DROM;
            CHECK("DROM-off read reveals updated data backing",
                  c54x_test_data_load(s, 0xB042u) == 0x0004u);
            free(s);
        }
    }

    // 3. Loader: default create -> 5110 word; model select -> per-model word.
    {
        // Scratch-dump dir: never hardcode /tmp — the surrounding tmpfs is
        // quota-capped and flakes data writes with EIO (clean HEAD fails this
        // section 35/4 with the identical signature). Makefile exports
        // TMPDIR=repo tmp/ (roomy, gitignored); fall back to "." like
        // test_mad2.c. Assertions below are unchanged — only the scratch dir.
        const char* tmpdir = getenv("TMPDIR");
        if (!tmpdir || !*tmpdir) tmpdir = ".";
        char dump_prefix[512], dump_data[528];
        char short_path[528];
        snprintf(dump_prefix, sizeof dump_prefix, "%s/rom6_dromfix_t", tmpdir);
        snprintf(dump_data, sizeof dump_data, "%s.data", dump_prefix);
        snprintf(short_path, sizeof short_path, "%s/rom6_drom_short_%ld",
                 tmpdir, (long)getpid());
        remove(short_path);
        CHECK("short checked-load fixture created",
              write_fixture(short_path, "b000: 0001\n"));
        Dsp54* d = dsp54_create(NULL, 0);
        CHECK("dsp54_create succeeds", d != NULL);
        if (d) {
            unsigned w = 0;
            int ok = dsp54_dump_full(d, dump_prefix) == 0 &&
                     data_word(dump_data, 0xB041u, &w);
            CHECK("default create lands 5110 word 0x3986 (negative control)",
                  ok && w == 0x3986u);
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
                Dsp54DromLoadResult result =
                    dsp54_load_drom_checked(d, short_path, g6);
                ok = dsp54_dump_full(d, dump_prefix) == 0 &&
                     data_word(dump_data, 0xB041u, &w);
                CHECK("checked short ROM6 load fails without partial mutation",
                      result.error == DSP54_DROM_LOAD_INCOMPLETE && ok &&
                      w == 0x3986u);
                result = dsp54_load_drom_checked(d, rom4->drom_path, g4);
                ok = dsp54_dump_full(d, dump_prefix) == 0 &&
                     data_word(dump_data, 0xB041u, &w);
                CHECK("checked ROM4 load succeeds", result.error ==
                      DSP54_DROM_LOAD_OK && ok && w == 0x3986u);
                result = dsp54_load_drom_checked(d, rom6->drom_path, g6);
                ok = dsp54_dump_full(d, dump_prefix) == 0 &&
                     data_word(dump_data, 0xB041u, &w);
                CHECK("checked ROM6 load replaces ROM4 table",
                      result.error == DSP54_DROM_LOAD_OK && ok &&
                      w == 0x2EC6u);
            }
            dsp54_destroy(d);
        }
        remove(short_path);
        {
            static const char* const suffixes[] = {
                ".prog", ".api", ".data", ".regs", ".pcring", ".spring",
            };
            size_t si;
            char path[528];
            for (si = 0; si < sizeof suffixes / sizeof suffixes[0]; si++) {
                snprintf(path, sizeof path, "%s%s", dump_prefix, suffixes[si]);
                remove(path);
            }
        }
    }

    if (save_drom) setenv("DSP54_DROM", save_drom, 1);
    else unsetenv("DSP54_DROM");
    if (save_nodrom) setenv("DSP54_NODROM", save_nodrom, 1);
    else unsetenv("DSP54_NODROM");
    free((void*)save_drom);
    free((void*)save_nodrom);

    printf("dsp drom selection: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
