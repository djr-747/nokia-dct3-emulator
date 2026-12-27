// DSP backend-selection precedence characterization (refactor Phase 2,
// remote bridge deleted in Phase 9C — local backends only).
//
// Pins the CURRENT model/env -> backend contract in machine_select_dsp so
// later ownership moves cannot silently change which engine drives a profile:
//
//   1. ROM-4 profile + DSP54_COSIM present -> mad2_dsp_c54x (native only).
//   1b. Any ROM-6 profile + DSP54_COSIM present -> mad2_dsp_c54x (native
//       only; the DSP mask is shared so one stitched image serves all).
//   2. Native C54x profile (5110) WITHOUT DSP54_COSIM -> mad2_dsp_rom4.
//   3. Otherwise the profile's own .dsp.
//
// DSP54_COSIM is presence-gated (set-but-empty still selects); the effective
// engine is mad2_active_dsp() — override ? override : model->dsp — the same
// expression the bus dispatch uses. Env is saved/restored so the suite is
// order-independent and leaves the process env clean.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hw/mad2/mad2.h"
#include "models/model.h"
#include "models/mcu_id.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

static char* saved_cosim;

static char* dup_env(const char* name) {
    const char* v = getenv(name);
    return v ? strdup(v) : NULL;
}

// cosim: NULL = unset; otherwise set to the given value ("" allowed,
// pinning the DSP54_COSIM presence-gate semantics).
static void set_case(const char* cosim) {
    if (cosim) setenv("DSP54_COSIM", cosim, 1);
    else unsetenv("DSP54_COSIM");
}

static Mad2 g_m;

static const ModelProfile* init_profile(const char* name) {
    const ModelProfile* prof = model_by_name(name);
    if (!prof) { printf("  FATAL: model_by_name(%s) returned NULL\n", name); exit(2); }
    memset(&g_m, 0, sizeof g_m);
    mad2_init(&g_m, prof);
    return prof;
}

static void check_npb1_profile(void) {
    const ModelProfile *profile = model_by_name("3390");
    const ModelProfile *bb = model_by_name("3395");
    const size_t size = 2u << 20;
    uint8_t *flash = calloc(2, size);
    CHECK("3390 profile and fixture", profile && flash);
    CHECK("3395 profile", bb && bb != profile);
    if (!profile || !bb || !flash) { free(flash); return; }
    /* The old fixed window and a PPM each contain a plausible wrong type. */
    strcpy((char *)flash + 0x1fc, "V 05.79\n30-09-03\nNHM-5\n");
    strcpy((char *)flash + 0x10004, "V 05.21\n03-05-00\nNSM-3\n");
    CHECK("no directory means unknown", model_detect(flash, size) == NULL);
    memcpy(flash + 0x3c, "\x00\x20\x03\x00", 4);
    memcpy(flash + 0x300, "\x00\x21\x03\x07", 4);
    char *header = (char *)flash + 0x10307;
    strcpy(header, "V 07.16\n15-Jan-03\nNPB-1\n");
    CHECK("NPB-1 header selects 3390", model_detect(flash, size) == profile);
    CHECK("split MCU has no flat image size", model_detect_mcu(flash, 0x10327) == profile);
    CHECK("oversized split cannot fit", model_detect_mcu(flash, size + 1) == NULL);
    Dct3McuId tag;
    CHECK("relocated MCU and text month", dct3_mcu_id(flash, size, &tag) &&
          tag.offset == 0x10307 && !strcmp(tag.date, "15-Jan-03") &&
          !strcmp(dct3_mcu_release(&tag), "7.16"));
    CHECK("must contain the entire 32-byte tag", !model_detect_mcu(flash, 0x10326) &&
          !dct3_mcu_build_id(flash, 0x10326));
    CHECK("short input cannot supply an address", !model_detect_mcu(flash, 63) &&
          !model_detect_mcu(flash, 0x303));
    flash[0x3f] = 1;
    CHECK("the pointer word must be aligned", !model_detect(flash, size));
    flash[0x3f] = 0;
    flash[0x300] = 0xff;
    CHECK("invalid MCU pointer cannot wrap", !model_detect(flash, size));
    flash[0x300] = 0;
    CHECK("3390 requires a 2 MiB image", model_detect(flash, size * 2) != profile);
    strcpy(header, "V 05.00\n15-Jan-03\nNPB-1RB\n");
    CHECK("3390B is a separate product", model_detect(flash, size) != profile);
    CHECK("3390B is distinct from 3395", model_detect(flash, size * 2) != bb);
    strcpy(header, "V 04.03\n05-May-03\nNPB-1BB\n");
    CHECK("3395 requires a 4 MiB image", model_detect(flash, size) == NULL);
    CHECK("NPB-1BB header selects 3395", model_detect(flash, size * 2) == bb);
    strcpy(header, "V  5.79\n11-11-02\nNHM-5\n");
    CHECK("flat NHM-5 still uses capacity", model_detect(flash, size) == model_by_name("3310") &&
          model_detect(flash, size * 2) == model_by_name("3330"));
    CHECK("3395 has 704 KiB of settings", bb->mem.eeprom_base == 0x00550000u &&
          bb->mem.eeprom_size == 0x000B0000u);
    CHECK("3395 single-band PCS1900", bb->default_arfcn == 586 && !bb->dual_band);
    CHECK("3395 uses the Navi keypad", bb->keypad.family == KP_FAMILY_3310 &&
          bb->keypad.n_lines == 17);
    CHECK("3395 defaults are distinct from the prototype",
          bb->factory_board == &model_by_name("3330")->identity &&
          model_boot_identity(bb, flash, size * 2) == &bb->identity);
    CHECK("3395 truncated flash uses model defaults",
          model_boot_identity(bb, flash, size * 2 - 1) == &bb->identity);
    // A known FNV-1a test vector exercises board selection without a dump.
    ModelProfile fixture = *bb;
    fixture.mem.eeprom_base = fixture.mem.flash_base + 1;
    fixture.mem.eeprom_size = 5;
    fixture.factory_eeprom_fnv1a = UINT64_C(0xa430d84680aabd0b);
    const uint8_t sample[] = "!hello";
    CHECK("exact settings select saved board",
          model_boot_identity(&fixture, sample, 6) == fixture.factory_board);
    CHECK("partial settings retain defaults",
          model_boot_identity(&fixture, sample, 5) == &fixture.identity);
    CHECK("different settings retain defaults",
          model_boot_identity(&fixture, sample + 1, 6) == &fixture.identity);
    free(flash);

    CHECK("3390 uses the Navi keypad", profile->keypad.family == KP_FAMILY_3310 &&
          profile->keypad.n_lines == 17);
    int ones = 0;
    for (int i = 0; i < profile->keypad.n_lines; ++i) {
        const KeyLine *line = &profile->keypad.lines[i];
        if (line->id == KK_1 && line->row == 1 && line->col == 4) ++ones;
    }
    CHECK("3390 digit 1 uses row 1 column 4", ones == 1);
}

int main(void) {
    check_npb1_profile();
    saved_cosim = dup_env("DSP54_COSIM");

    // 1. ROM-6 default (3310): clean env keeps the profile engine;
    // COSIM selects c54x (any ROM-6 model may co-sim; the DSP mask is shared).
    set_case(NULL);
    const ModelProfile* p3310 = init_profile("3310");
    CHECK("3310 profile binds rom6", p3310->dsp == &mad2_dsp_rom6);
    CHECK("3310 clean env: no override", g_m.dsp_override == NULL);
    CHECK("3310 clean env: effective is rom6",
          mad2_active_dsp(&g_m) == &mad2_dsp_rom6);

    set_case("1");
    init_profile("3310");
    CHECK("3310 + COSIM: override is c54x",
          g_m.dsp_override == &mad2_dsp_c54x);
    CHECK("3310 + COSIM: effective is c54x",
          mad2_active_dsp(&g_m) == &mad2_dsp_c54x);

    // 1b. Every ROM-6 profile: clean env keeps rom6; COSIM selects c54x.
    {
        static const char* const rom6[] = {
            "2100", "3310", "3330", "3350", "3390", "3395", "3410", "5210", "5510",
            "6210", "6250", "8210", "8250", "8290", "8850", "8855", "8890",
        };
        size_t i;
        char desc[96];
        for (i = 0; i < sizeof rom6 / sizeof rom6[0]; i++) {
            const ModelProfile* p;
            set_case(NULL);
            p = init_profile(rom6[i]);
            snprintf(desc, sizeof desc, "ROM6 %s clean env: effective is rom6",
                     rom6[i]);
            const int composed = !strcmp(rom6[i], "3390") || !strcmp(rom6[i], "3395");
            CHECK(desc, model_defaults_to_rom6(p) &&
                  p->dsp == (composed ? NULL : &mad2_dsp_rom6) &&
                  g_m.dsp_override == (composed ? &mad2_dsp_rom6 : NULL) &&
                  mad2_active_dsp(&g_m) == &mad2_dsp_rom6);
            set_case("1");
            init_profile(rom6[i]);
            snprintf(desc, sizeof desc, "ROM6 %s + COSIM: effective is c54x",
                     rom6[i]);
            CHECK(desc, g_m.dsp_override == &mad2_dsp_c54x &&
                  mad2_active_dsp(&g_m) == &mad2_dsp_c54x);
        }
    }

    set_case("");
    init_profile("8210");
    CHECK("8210 + COSIM=(empty, set): presence gate still selects c54x",
          g_m.dsp_override == &mad2_dsp_c54x);

    // 2. ROM-4 profile (3210): clean env keeps rom4; COSIM selects c54x.
    set_case(NULL);
    const ModelProfile* p3210 = init_profile("3210");
    CHECK("3210 profile binds rom4", p3210->dsp == &mad2_dsp_rom4);
    CHECK("3210 clean env: no override", g_m.dsp_override == NULL);
    CHECK("3210 clean env: effective is rom4",
          mad2_active_dsp(&g_m) == &mad2_dsp_rom4);

    set_case("1");
    init_profile("3210");
    CHECK("3210 + COSIM: override is c54x",
          g_m.dsp_override == &mad2_dsp_c54x);
    CHECK("3210 + COSIM: effective is c54x",
          mad2_active_dsp(&g_m) == &mad2_dsp_c54x);

    set_case("");
    init_profile("3210");
    CHECK("3210 + COSIM=(empty, set): presence gate still selects c54x",
          g_m.dsp_override == &mad2_dsp_c54x);

    // 3. Native C54x profile (5110): needs COSIM, else falls back to rom4.
    set_case(NULL);
    const ModelProfile* p5110 = init_profile("5110");
    CHECK("5110 profile binds c54x", p5110->dsp == &mad2_dsp_c54x);
    CHECK("5110 clean env: override falls back to rom4",
          g_m.dsp_override == &mad2_dsp_rom4);
    CHECK("5110 clean env: effective is rom4",
          mad2_active_dsp(&g_m) == &mad2_dsp_rom4);

    set_case("1");
    init_profile("5110");
    CHECK("5110 + COSIM: no override (profile c54x stands)",
          g_m.dsp_override == NULL);
    CHECK("5110 + COSIM: effective is c54x",
          mad2_active_dsp(&g_m) == &mad2_dsp_c54x);

    // 4. ROM-4 RF classification: single-band (5110/6110/5130/6130/8810)
    // camps fast; dual-band (3210/6150/7110) paces the initial train slow.
    set_case(NULL);
    CHECK("5110 single-band", model_by_name("5110")->dual_band == 0);
    CHECK("6110 single-band", model_by_name("6110")->dual_band == 0);
    CHECK("5130 single-band", model_by_name("5130")->dual_band == 0);
    CHECK("6130 single-band", model_by_name("6130")->dual_band == 0);
    CHECK("8810 single-band", model_by_name("8810")->dual_band == 0);
    CHECK("3210 dual-band", model_by_name("3210")->dual_band == 1);
    CHECK("6150 dual-band", model_by_name("6150")->dual_band == 1);
    CHECK("7110 dual-band", model_by_name("7110")->dual_band == 1);

    // 5. DCS and PCS handsets need an in-band carrier instead of ARFCN 1.
    CHECK("5110 legacy carrier", model_by_name("5110")->default_arfcn == 0);
    CHECK("3210 legacy carrier", model_by_name("3210")->default_arfcn == 0);
    CHECK("5130 DCS1800 carrier", model_by_name("5130")->default_arfcn == 600);
    CHECK("6130 DCS1800 carrier", model_by_name("6130")->default_arfcn == 600);
    CHECK("5190 PCS1900 carrier", model_by_name("5190")->default_arfcn == 600);
    CHECK("6190 PCS1900 carrier", model_by_name("6190")->default_arfcn == 600);
    CHECK("3390 single-band PCS1900", model_by_name("3390")->default_arfcn == 586 &&
          !model_by_name("3390")->dual_band);
    CHECK("8290 PCS1900 carrier", model_by_name("8290")->default_arfcn == 586);

    // 6. Both NSB record directories extend past the 5110's 2 KiB chip.
    // An undersized chip wraps high settings writes over the identity.
    const ModelProfile *nsb1 = model_by_name("5190");
    const ModelProfile *nsb3 = model_by_name("6190");
    CHECK("5190 has its own chip", nsb1->i2c_eeprom_default &&
          nsb1->i2c_eeprom_default != p5110->i2c_eeprom_default);
    CHECK("6190 has its own chip", nsb3->i2c_eeprom_default &&
          nsb3->i2c_eeprom_default != p5110->i2c_eeprom_default);
    CHECK("NSB chips are distinct", nsb1->i2c_eeprom_default != nsb3->i2c_eeprom_default);
    CHECK("5190 8 KiB EEPROM, 4 KiB template", nsb1->i2c_eeprom_size == 8192u &&
          nsb1->i2c_eeprom_seed_size == 4096u);
    CHECK("6190 8 KiB EEPROM", nsb3->i2c_eeprom_size == 8192u);

    // 7. Serving-stream pacing: strict revalidators ride the COSIM-dense
    // 5-frame stream; everyone else keeps the legacy 51 (0 = legacy).
    CHECK("5110 legacy pacing", model_by_name("5110")->serve_defer == 0);
    CHECK("3210 legacy pacing", model_by_name("3210")->serve_defer == 0);
    CHECK("8810 dense pacing", model_by_name("8810")->serve_defer == 5);
    CHECK("6130 dense pacing", model_by_name("6130")->serve_defer == 5);
    CHECK("6190 dense pacing", model_by_name("6190")->serve_defer == 5);
    CHECK("5190 dense pacing", model_by_name("5190")->serve_defer == 5);
    CHECK("5190 2-byte addr", model_by_name("5190")->i2c_two_byte_addr == 1);
    CHECK("6190 2-byte addr", model_by_name("6190")->i2c_two_byte_addr == 1);
    CHECK("5190 faid on", model_by_name("5190")->eeprom_faid != NULL);
    CHECK("6190 faid on", model_by_name("6190")->eeprom_faid != NULL);
    CHECK("5190 nsb cksum on", model_by_name("5190")->nsb_cksum_off != 0);
    CHECK("6190 nsb cksum on", model_by_name("6190")->nsb_cksum_off != 0);

    // 8. C54x OVLY program-window end, per DSP mask family. Every ROM6 profile
    // pins 0x2000 (bench: DARAM ends there, razor edge 0x1FFF->0x2000=F074;
    // [0x2000,0x2800) is mask ROM). The ROM4 cosim family (51xx/61xx/7110/
    // 8810/3210) leaves it unset and inherits the legacy 0x2800 core default
    // with zero profile edits.
    {
        static const char* const rom6[] = {
            "2100", "3310", "3330", "3350", "3390", "3395", "3410", "5210", "5510",
            "6210", "6250", "8210", "8250", "8290", "8850", "8855", "8890",
        };
        static const char* const rom4[] = {
            "5110", "5110i", "5130", "5190", "6110", "6130", "6150",
            "6190", "8810", "3210", "7110",
        };
        size_t i;
        char desc[64];
        for (i = 0; i < sizeof rom6 / sizeof rom6[0]; i++) {
            const ModelProfile* p = model_by_name(rom6[i]);
            snprintf(desc, sizeof desc, "ROM6 %s pins ovly end 0x2000", rom6[i]);
            CHECK(desc, p && p->dsp_ovly_end == 0x2000u &&
                  model_dsp_ovly_end(p) == 0x2000u);
        }
        for (i = 0; i < sizeof rom4 / sizeof rom4[0]; i++) {
            const ModelProfile* p = model_by_name(rom4[i]);
            snprintf(desc, sizeof desc, "ROM4 %s inherits ovly end 0x2800", rom4[i]);
            CHECK(desc, p && p->dsp_ovly_end == 0 &&
                  model_dsp_ovly_end(p) == 0x2800u);
        }
    }
    CHECK("NULL profile resolves legacy ovly end 0x2800",
          model_dsp_ovly_end(NULL) == 0x2800u);

    // 9. HPI bulk-upload window alias: measured 0x11xxx writers pin 0x11000.
    // Swept 2026-10-11 (one cosim boot per model): every ROM-6 writer lands
    // loader1 at MCU 0x11E00, and the 3210 was the original measured oddball.
    {
        static const char* const rom6[] = {
            "2100", "3310", "3330", "3350", "3390", "3395", "3410", "5210", "5510",
            "6210", "6250", "8210", "8250", "8290", "8850", "8855", "8890",
        };
        size_t i;
        char desc[96];
        for (i = 0; i < sizeof rom6 / sizeof rom6[0]; i++) {
            const ModelProfile* p = model_by_name(rom6[i]);
            snprintf(desc, sizeof desc, "ROM6 %s pins HPI alias 0x11000", rom6[i]);
            CHECK(desc, p && p->dsp_hpi_alias_base == 0x11000u);
        }
        CHECK("3210 pins HPI alias 0x11000",
              model_by_name("3210")->dsp_hpi_alias_base == 0x11000u);
        CHECK("6110 has the measured upper HPI view",
              model_by_name("6110")->dsp_hpi_alias_base == 0x11000u);
        CHECK("5110 has no HPI alias",
              model_by_name("5110")->dsp_hpi_alias_base == 0);
        CHECK("6150 has no HPI alias",
              model_by_name("6150")->dsp_hpi_alias_base == 0);
    }

    // Restore the ambient environment.
    if (saved_cosim) setenv("DSP54_COSIM", saved_cosim, 1);
    else unsetenv("DSP54_COSIM");
    free(saved_cosim);

    printf("dsp backend selection: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
