/* Focused A1 image selection contract.
 *
 * Image identity is catalog data. A handset profile supplies the accepted
 * protocols and default image, so shared ROM4/ROM6 images remain reusable
 * across products while unsupported or ambiguous selections fail closed.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "machine/machine.h"
#include "hw/mad2/mmio.h"
#include "models/dsp_image_catalog.h"
#include "harness/dsp_image_request.h"
#include "dsp/c54x/dsp54_image_loader.h"

static int g_pass;
static int g_fail;
typedef struct FakePathState {
    const char *missing_path;
} FakePathState;

static FakePathState g_fake_paths;

static Dsp54ImageSelection select_from_env(const ModelProfile *profile)
{
    Dsp54ImageRequest request;
    dsp54_image_request_from_env(profile, &request);
    return machine_select_dsp_image(profile, &request);
}

static Dsp54ImageResolveError init_from_env(Dct3Machine *machine,
                                             const ModelProfile *profile)
{
    Dsp54ImageRequest request;
    dsp54_image_request_from_env(profile, &request);
    return machine_init_with_image_request(machine, profile, &request);
}

#define machine_select_dsp_image(profile) select_from_env(profile)
#define machine_init(machine, profile) init_from_env(machine, profile)

static Dsp54ImageId image_id_for_path(const char *path)
{
    char digest[DSP54_IMAGE_SHA1_HEX_LEN];
    const Dsp54ImageSpec *spec;
    return dsp54_image_hash_file(path, digest) &&
           (spec = dsp54_image_spec_for_sha1(digest)) != NULL
        ? spec->id : DSP54_IMAGE_UNKNOWN;
}

#define CHECK(desc, condition) do { \
    if (condition) g_pass++; \
    else { g_fail++; printf("  FAIL %s\n", desc); } \
} while (0)

static int fake_path_exists(const char *path, void *context)
{
    const FakePathState *state = (const FakePathState *)context;

    return path && *path &&
           (!state || !state->missing_path ||
            strcmp(path, state->missing_path) != 0);
}

static Dsp54ImageHostEvidence fake_evidence(
    const Dsp54ImageProfileBinding *binding, const char *override_path)
{
    const Dsp54ImageSpec *default_spec = binding
        ? dsp54_image_spec(binding->default_image) : NULL;

    return (Dsp54ImageHostEvidence){
        image_id_for_path(override_path),
        fake_path_exists(override_path, &g_fake_paths),
        fake_path_exists(default_spec ? default_spec->program_path : NULL,
                         &g_fake_paths),
    };
}

static Dsp54ImageResolution resolve_image(
    const Dsp54ImageProfileBinding *binding, const char *override_path)
{
    return dsp54_image_resolve(binding, override_path,
                                fake_evidence(binding, override_path));
}

static Dsp54ImageProfileBinding binding_for(const ModelProfile *profile)
{
    Dsp54ImageProfileBinding binding = { DSP54_IMAGE_UNKNOWN, 0u };

    if (profile) {
        binding.default_image = profile->dsp_image_default;
        binding.accepted_protocols = profile->dsp_rf_protocol_mask;
    }
    return binding;
}

static int profile_has_selectable_binding(const ModelProfile *profile)
{
    const Dsp54ImageSpec *spec;

    if (!profile || profile->dsp_image_default == DSP54_IMAGE_UNKNOWN ||
        profile->dsp_rf_protocol_mask == 0u)
        return 0;
    spec = dsp54_image_spec(profile->dsp_image_default);
    return spec && spec->status == DSP54_IMAGE_STATUS_SELECTABLE &&
           (profile->dsp_rf_protocol_mask &
            DSP54_IMAGE_PROTOCOL_MASK(spec->protocol)) != 0u;
}

static void expect_default(const char *label, const ModelProfile *profile,
                           Dsp54ImageId image)
{
    Dsp54ImageProfileBinding binding = binding_for(profile);
    Dsp54ImageResolution result = resolve_image(&binding, NULL);

    CHECK(label, result.error == DSP54_IMAGE_RESOLVE_OK && result.spec &&
          result.spec->id == image);
}

static char *saved_env(const char *name)
{
    const char *value = getenv(name);

    return value ? strdup(value) : NULL;
}

static void restore_env(const char *name, char *value)
{
    if (value) {
        setenv(name, value, 1);
        free(value);
    } else {
        unsetenv(name);
    }
}

static int temp_template(char *path, size_t path_size)
{
    const char *tmpdir = getenv("TMPDIR");
    size_t len;
    int n;

    if (!tmpdir || !*tmpdir)
        tmpdir = ".";
    len = strlen(tmpdir);
    n = snprintf(path, path_size, "%s%sdsp54-image-XXXXXX", tmpdir,
                 tmpdir[len - 1u] == '/' ? "" : "/");
    return n >= 0 && (size_t)n < path_size;
}

static int copy_to_temp(const char *source, char *path, size_t path_size)
{
    char buffer[8192];
    FILE *in;
    FILE *out;
    int fd;
    size_t n;

    if (!source || !path || !temp_template(path, path_size))
        return 0;
    fd = mkstemp(path);
    if (fd < 0) {
        perror("mkstemp dsp54-image");
        return 0;
    }
    out = fdopen(fd, "wb");
    in = fopen(source, "rb");
    if (!out || !in) {
        if (in) fclose(in);
        if (out) fclose(out); else close(fd);
        unlink(path);
        return 0;
    }
    while ((n = fread(buffer, 1u, sizeof buffer, in)) != 0u) {
        if (fwrite(buffer, 1u, n, out) != n) {
            fclose(in);
            fclose(out);
            unlink(path);
            return 0;
        }
    }
    if (ferror(in)) {
        fclose(in);
        fclose(out);
        unlink(path);
        return 0;
    }
    fclose(in);
    if (fclose(out) != 0) {
        unlink(path);
        return 0;
    }
    return 1;
}

static int zero_program_temp(char *path, size_t path_size)
{
    static const uint8_t zeros[4096] = { 0 };
    FILE *f;
    int fd;
    unsigned i;

    if (!path || !temp_template(path, path_size))
        return 0;
    fd = mkstemp(path);
    if (fd < 0) {
        perror("mkstemp dsp54-image");
        return 0;
    }
    f = fdopen(fd, "wb");
    if (!f) {
        close(fd);
        unlink(path);
        return 0;
    }
    for (i = 0; i < 32u; i++) {
        if (fwrite(zeros, 1u, sizeof zeros, f) != sizeof zeros) {
            fclose(f);
            unlink(path);
            return 0;
        }
    }
    if (fclose(f) != 0) {
        unlink(path);
        return 0;
    }
    return 1;
}

static int mutate_first_byte(const char *path)
{
    FILE *f = fopen(path, "r+b");
    int byte;
    if (!f)
        return 0;
    byte = fgetc(f);
    if (byte == EOF || fseek(f, 0, SEEK_SET) != 0 ||
        fputc(byte ^ 1, f) == EOF) {
        fclose(f);
        return 0;
    }
    return fclose(f) == 0;
}

static int append_byte(const char *path)
{
    FILE *f = fopen(path, "ab");
    int ok;
    if (!f)
        return 0;
    ok = fputc(0xa5, f) != EOF;
    return fclose(f) == 0 && ok;
}

static int selected_image_rejected_without_core(
    Dsp54ImageSelection *selection)
{
    Dsp54BridgeImageLoadResult result;
    Dsp54 *dsp = NULL;
    int rc = dsp54_bridge_load_selected_image(selection, 0, &dsp, &result);
    int no_core = dsp == NULL;
    if (dsp)
        dsp54_destroy(dsp);
    return rc != 0 && no_core;
}

static int load_selected_image(Dsp54ImageSelection *selection,
                               const char *expected_path)
{
    Dsp54BridgeImageLoadResult result;
    Dsp54 *dsp = NULL;
    int rc = dsp54_bridge_load_selected_image(selection, 0, &dsp, &result);
    int path_matches = !expected_path ||
        (result.program_path && strcmp(result.program_path, expected_path) == 0);
    if (dsp)
        dsp54_destroy(dsp);
    return rc == 0 && path_matches;
}

static void test_selected_image_loader(const ModelProfile *profile)
{
    char known_copy[1024] = { 0 }, known_appended[1024] = { 0 };
    char custom[1024] = { 0 };
    char custom_mutated[1024] = { 0 }, drom_copy[1024] = { 0 };
    Dsp54ImageSelection selection;
    int ok;

    unsetenv("DSP54_NODROM");
    unsetenv("DSP54_DROM");
    unsetenv("DSP54_DROM_GEOMETRY");
    unsetenv("DSP54_PROTOCOL_OVERRIDE");
    setenv("DSP54_IMAGE", "firmware/dsp/rom6/program.be16", 1);
    selection = machine_select_dsp_image(profile);
    CHECK("known image selection carries both pinned identities",
          selection.error == DSP54_IMAGE_RESOLVE_OK &&
          selection.load_error == DSP54_IMAGE_RESOLVE_OK &&
          selection.has_program_identity && selection.has_drom_identity);
    CHECK("known selected image loads from the selected path",
          load_selected_image(&selection, "firmware/dsp/rom6/program.be16"));

    ok = copy_to_temp("firmware/dsp/rom6/program.be16", known_appended,
                      sizeof known_appended);
    CHECK("pinned image append fixture created", ok);
    if (ok) {
        setenv("DSP54_IMAGE", known_appended, 1);
        selection = machine_select_dsp_image(profile);
        CHECK("valid known bytes select before append",
              selection.error == DSP54_IMAGE_RESOLVE_OK &&
              selection.has_program_identity);
        CHECK("trailing byte after selection fails before core creation",
              append_byte(known_appended) &&
              selected_image_rejected_without_core(&selection));
        unlink(known_appended);
    }

    ok = copy_to_temp("firmware/dsp/rom6/program.be16", known_copy,
                      sizeof known_copy);
    CHECK("known-byte temp fixture created", ok);
    if (ok) {
        setenv("DSP54_IMAGE", known_copy, 1);
        selection = machine_select_dsp_image(profile);
        CHECK("known digest at arbitrary path remains ROM6",
              selection.error == DSP54_IMAGE_RESOLVE_OK &&
              selection.id == DSP54_IMAGE_ROM6_PROGRAM &&
              strcmp(selection.program_path, known_copy) == 0);
        CHECK("program mutation after selection fails before core creation",
              mutate_first_byte(known_copy) &&
              !load_selected_image(&selection, NULL));
        unlink(known_copy);
    }

    ok = zero_program_temp(custom, sizeof custom);
    CHECK("custom program fixture created", ok);
    if (ok) {
        setenv("DSP54_IMAGE", custom, 1);
        setenv("DSP54_PROTOCOL_OVERRIDE", "rom6", 1);
        selection = machine_select_dsp_image(profile);
        CHECK("custom ROM6 selection pins program and catalog DROM",
              selection.error == DSP54_IMAGE_RESOLVE_OK &&
              selection.id == DSP54_IMAGE_UNKNOWN &&
              selection.protocol == DSP54_RF_PROTOCOL_ROM6 &&
              selection.has_program_identity && selection.has_drom_identity);
        setenv("DSP54_IMAGE", "firmware/dsp/rom4/program.be16", 1);
        setenv("DSP54_PROTOCOL_OVERRIDE", "rom4", 1);
        setenv("DSP54_DROM", "firmware/dsp/rom4/drom.txt", 1);
        setenv("DSP54_NODROM", "1", 1);
        CHECK("load uses selected custom path/DROM/policy, not later env",
              load_selected_image(&selection, custom));
        unlink(custom);
    }

    ok = zero_program_temp(custom_mutated, sizeof custom_mutated) &&
         copy_to_temp("firmware/dsp/rom6/drom.txt", drom_copy,
                      sizeof drom_copy);
    CHECK("custom mutation fixtures created", ok);
    if (ok) {
        unsetenv("DSP54_NODROM");
        setenv("DSP54_IMAGE", custom_mutated, 1);
        setenv("DSP54_PROTOCOL_OVERRIDE", "rom6", 1);
        setenv("DSP54_DROM", drom_copy, 1);
        selection = machine_select_dsp_image(profile);
        CHECK("custom DROM override identity is captured",
              selection.load_error == DSP54_IMAGE_RESOLVE_OK &&
              selection.has_drom_identity &&
              strcmp(selection.drom_path, drom_copy) == 0);
        CHECK("DROM mutation after selection fails before core creation",
              mutate_first_byte(drom_copy) &&
              !load_selected_image(&selection, NULL));
        unlink(custom_mutated);
        unlink(drom_copy);
    } else {
        if (custom_mutated[0]) unlink(custom_mutated);
        if (drom_copy[0]) unlink(drom_copy);
    }

    unsetenv("DSP54_IMAGE");
    unsetenv("DSP54_PROTOCOL_OVERRIDE");
    unsetenv("DSP54_DROM");
    unsetenv("DSP54_DROM_GEOMETRY");
    unsetenv("DSP54_NODROM");
}

static void test_hle_profile_selection(void)
{
    Dsp54ImageRequest request = {0};
    CHECK("no profile cannot authorize HLE", !dsp54_image_request_profile_only(&request));
    if (!temp_template(request.program_path, sizeof request.program_path) ||
        !temp_template(request.drom_path, sizeof request.drom_path)) {
        CHECK("HLE fixture paths fit", 0);
        return;
    }
    int fd = mkstemp(request.program_path);
    int data = mkstemp(request.drom_path);
    CHECK("temporary HLE paths", fd >= 0 && data >= 0);
    if (fd >= 0) {
        close(fd);
        CHECK("unrecognized program cannot select modeled DSP",
              !dsp54_image_request_profile_only(&request));
        unlink(request.program_path);
    }
    if (data >= 0) {
        close(data);
        CHECK("partial DROM-only install cannot select modeled DSP",
              !dsp54_image_request_profile_only(&request));
        unlink(request.drom_path);
    }
    CHECK("absent program and DROM allow modeled DSP",
          dsp54_image_request_profile_only(&request));
    uint8_t *const disallow[] = {
        &request.has_program_override, &request.has_drom_override,
        &request.has_protocol_override, &request.disable_drom, &request.has_drom_geometry,
        &request.program_available, &request.drom_available, &request.program_path_too_long,
        &request.drom_path_too_long, &request.has_program_identity, &request.has_drom_identity
    };
    for (size_t i = 0; i < sizeof disallow / sizeof disallow[0]; ++i) {
        *disallow[i] = 1;
        CHECK("respect explicit choices and supplied images",
              !dsp54_image_request_profile_only(&request));
        *disallow[i] = 0;
    }
}

/* Read the fitted part through the x16 command interface. The same
 * assembly, processor and firmware can have different identification
 * words without any runtime change to the component register. */
static uint32_t read_fitted_id(const ModelProfile *board)
{
    static uint8_t nor[2u << 20];
    const uint32_t mask = sizeof nor - 1;
    FlashState flash;
    FlashGeometry g = machine_flash_geometry(board);
    if (g.size != sizeof nor) return 0;
    flash_init(&flash, &g);
    flash_write(&flash, nor, mask, g.base, 0x90, 2);
    uint32_t mfr = flash_read(&flash, nor, mask, g.base, 2, 0xffff);
    uint32_t dev = flash_read(&flash, nor, mask, g.base + 2, 2, 0xffff);
    flash_write(&flash, nor, mask, g.base, 0xff, 2);
    return (mfr << 16) | dev;
}

static void test_mad_orders(void)
{
    const ModelProfile *nse1 = model_by_name("5110"), *nse8 = model_by_name("3210");
    ModelProfile a = {0}, b = {0};
    Dct3BoardRequest r = { .id = "5110-up8p-01" };
    const Dct3MadPart *part = dct3_mad_part("4370551");
    CHECK("a single TQFP order has multiple revisions", part && !part->inferred &&
          !strcmp(part->family, "MAD2") && !strcmp(part->versions, "V25/V27/V29") &&
          part->protocol == DSP54_RF_PROTOCOL_ROM4);
    CHECK("UP8P 01 observed population", !dct3_board_resolve(nse1, &r, &a) &&
          a.board.mad == part && a.board.assembly && a.board.assembly->observed &&
          !strcmp(a.board.assembly->version, "V29") && a.rf_topology == DSP54_RF_TOPOLOGY_SUMMA_ROM4);
    r.id = "5110-b101";
    CHECK("B101 keeps the UP8P save name", !dct3_board_resolve(nse1, &r, &b) &&
          a.board.assembly == b.board.assembly && !strcmp(b.board.id, "5110-up8p-01"));
    r.id = "5110-up8p-01-v14";
    CHECK("same layout with earlier component", !dct3_board_resolve(nse1, &r, &b) &&
          b.board.mad == dct3_mad_part("4370415") && a.board.assembly && b.board.assembly &&
          !strcmp(a.board.assembly->issue, b.board.assembly->issue) &&
          !strcmp(a.board.assembly->board, b.board.assembly->board) &&
          b.board.mad != a.board.mad && b.dsp_image_default == a.dsp_image_default);
    r.id = "6150-ug3-11";
    CHECK("UG3 11 observed order only", !dct3_board_resolve(model_by_name("6150"), &r, &b) &&
          b.board.mad == part && b.board.assembly && !*b.board.assembly->version &&
          !*b.board.assembly->component && b.rf_topology == DSP54_RF_TOPOLOGY_SUMMA_ROM4);
    r.id = "6150-B102";
    CHECK("B102 keeps the UG3 save name", !dct3_board_resolve(model_by_name("6150"), &r, &a) &&
          a.board.assembly == b.board.assembly && !strcmp(a.board.id, "6150-ug3-11"));
    r.id = "3210-b103";
    CHECK("GD7_21 HW 55.45 had PR1 V5", !dct3_board_resolve(nse8, &r, &a) &&
          a.board.mad == dct3_mad_part("4370489") && a.board.mad->inferred &&
          a.board.assembly && !strcmp(a.board.assembly->issue, "21, HW 55.45"));
    r.id = "3210-b104";
    CHECK("GD7_21 HW 55.60 had PR1 V9", !dct3_board_resolve(nse8, &r, &a) &&
          a.board.mad == dct3_mad_part("4370591") && a.board.mad->inferred &&
          !strcmp(a.board.id, "3210-gd7-21") && a.board.assembly &&
          !strcmp(a.board.assembly->issue, "21, HW 55.60"));
    r.id = "3210-gd7-21";
    CHECK("PR1 V9 preset still selects the same part", !dct3_board_resolve(nse8, &r, &b) &&
          a.board.assembly == b.board.assembly && a.rf_topology == DSP54_RF_TOPOLOGY_SUMMA_ROM4);
    r.id = "3210-B105";
    CHECK("GD7_21 HW 55.91 had WD1 V16", !dct3_board_resolve(nse8, &r, &b) &&
          b.board.mad == dct3_mad_part("4370687") && !b.board.mad->inferred &&
          !strcmp(b.board.id, "3210-b105") && b.board.assembly &&
          !strcmp(b.board.assembly->issue, "21, HW 55.91") &&
          b.dsp_image_default == DSP54_IMAGE_ROM6_PROGRAM &&
          b.rf_topology == DSP54_RF_TOPOLOGY_SUMMA_CRFU3);
    r.id = "3210-b106";
    CHECK("GF7 18 has the V9 change", !dct3_board_resolve(nse8, &r, &b) &&
          b.board.mad == a.board.mad && b.board.assembly != a.board.assembly);
    r.id = "3210-b107";
    CHECK("GF7 20 has the V9 change", !dct3_board_resolve(nse8, &r, &b) &&
          b.board.mad == a.board.mad && b.board.assembly != a.board.assembly);
    r.id = "7110-b108";
    CHECK("a change bulletin without a D300 order cannot set a mask",
          dct3_board_resolve(model_by_name("7110"), &r, &b));
    r.id = "3210-b096";
    CHECK("family alone cannot set a mask", dct3_board_resolve(nse8, &r, &a));
    r.id = "3210-b014";
    CHECK("GF7 V5 PR1", !dct3_board_resolve(nse8, &r, &a) &&
          a.board.mad && a.board.mad->inferred && a.board.mad == dct3_mad_part("4370489") &&
          a.dsp_image_default == DSP54_IMAGE_ROM4_PROGRAM);
    r.id = "3210-mad4370591";
    CHECK("later PR1 V9", !dct3_board_resolve(nse8, &r, &a) &&
          a.board.mad && a.board.mad->inferred && !strcmp(a.board.mad->family, "MAD2PR1") &&
          a.dsp_image_default == DSP54_IMAGE_ROM4_PROGRAM);
    r.id = "3210-mad4370687";
    CHECK("later WD1 V16", !dct3_board_resolve(nse8, &r, &b) &&
          b.board.mad && !b.board.mad->inferred && !strcmp(b.board.mad->family, "MAD2WD1") &&
          b.dsp_image_default == DSP54_IMAGE_ROM6_PROGRAM &&
          b.rf_topology == DSP54_RF_TOPOLOGY_SUMMA_CRFU3 && b.asic.asic_version == 0xa2);
    r.dsp = DSP54_RF_PROTOCOL_ROM4;
    CHECK("wrong DSP image for MAD", dct3_board_resolve(nse8, &r, &b));
    r = (Dct3BoardRequest){ .id = "3210-mad4370593" };
    CHECK("WD1 V9 order for other product", dct3_board_resolve(nse8, &r, &a));
    r.id = "3210-mad437059";
    CHECK("reject partial order", dct3_board_resolve(nse8, &r, &a) && !dct3_mad_part(NULL));
    CHECK("orders separated by package", dct3_mad_part("4370385") && dct3_mad_part("4370421") &&
          dct3_mad_part("4370385") != dct3_mad_part("4370383") &&
          dct3_mad_part("4370421") != dct3_mad_part("4370415"));
}

static void test_nor_fittings(void)
{
    ModelProfile fit;
    const ModelProfile *p = model_by_name("3310");
    Dct3BoardRequest r = { .id = "3310-r6-st" };
    CHECK("NHM-5 on the bench ST part", !dct3_board_resolve(p, &r, &fit) &&
          fit.board.evidence == BOARD_BENCH && fit.asic.asic_version == 0xa1 &&
          fit.flash_id.manufacturer == 0x20 && fit.flash_id.device == 0x90);
    r.chip = "00898890";
    CHECK("fixed ST part conflicts with B3", dct3_board_resolve(p, &r, &fit));
    r = (Dct3BoardRequest){ .id = "5110-up8p-01" };
    CHECK("NSE-1 UP8P uses SUMMA",
          !dct3_board_resolve(model_by_name("5110"), &r, &fit) &&
          fit.rf_topology == DSP54_RF_TOPOLOGY_SUMMA_ROM4);
    p = model_by_name("5210");
    r = (Dct3BoardRequest){ .id = "5210-r6-intel" };
    CHECK("NSM-5 fitted receiver", !dct3_board_resolve(p, &r, &fit) &&
          fit.rf_topology == DSP54_RF_TOPOLOGY_HAGAR && fit.flash_id.device == 0x88c4);
    r = (Dct3BoardRequest){ .id = "5210-legacy" };
    CHECK("NSM-5 compatibility receiver", !dct3_board_resolve(p, &r, &fit) &&
          fit.rf_topology == DSP54_RF_TOPOLOGY_HAGAR && fit.flash_id.device == 0x8896);
    r = (Dct3BoardRequest){ .id = "5210-r6", .chip = "008988C4" };
    CHECK("NOR ID alone does not change the receiver",
          !dct3_board_resolve(p, &r, &fit) && fit.rf_topology == DSP54_RF_TOPOLOGY_HAGAR &&
          fit.board.evidence != BOARD_BENCH);
    for (unsigned i = 0; i < DCT3_NOR_COUNT; i++) {
        const Dct3FlashPart *chip = dct3_flash_part_at(i);
        char id[9];
        snprintf(id, sizeof id, "%08X", chip->id);
        p = model_by_name(chip->size == 0x400000 ? "5210" :
                          chip->size == 0x200000 ? "8210" : "5110");
        r = (Dct3BoardRequest){ .chip = id };
        const char *error = dct3_board_resolve(p, &r, &fit);
        if (chip->size != p->mem.flash_size) {
            CHECK(id, error);
        } else {
            CHECK(id, !error && fit.flash_id.manufacturer == (chip->id >> 16) &&
                  fit.flash_id.device == (uint16_t)chip->id &&
                  fit.board.product == dct3_board_product(p->name));
        }
    }
    p = model_by_name("8210");
    r = (Dct3BoardRequest){ .chip = "001F00C0@16x4" };
    CHECK("explicit 40-sector Atmel", !dct3_board_resolve(p, &r, &fit) &&
          machine_flash_geometry(&fit).revision == NOR_REV_16X4);
    r.chip = "001F00C0@16x4a";
    CHECK("explicit 39-sector Atmel", !dct3_board_resolve(p, &r, &fit) &&
          machine_flash_geometry(&fit).revision == NOR_REV_16X4A);
    r.chip = "001F00C2@8192";
    CHECK("different Atmel density", dct3_board_resolve(p, &r, &fit));
    r.chip = "00898890@16x4";
    CHECK("revision from a different family", dct3_board_resolve(p, &r, &fit));
    r.chip = "001F00C0@";
    CHECK("empty revision is invalid", dct3_board_resolve(p, &r, &fit));
    r.chip = "001F00C2@16x4@16x4a";
    CHECK("ambiguous revision", dct3_board_resolve(p, &r, &fit));
    r.chip = "001F00A3@8192a";
    CHECK("later Atmel 8 Mbit", !dct3_board_resolve(model_by_name("5110"), &r, &fit) &&
          machine_flash_geometry(&fit).revision == NOR_REV_8192A);
    r.chip = "00B00060@lrs1319";
    CHECK("documented Sharp top package", !dct3_board_resolve(model_by_name("5110"), &r, &fit) &&
          machine_flash_geometry(&fit).revision == NOR_REV_LRS1319);
    r.chip = "00B00060@lrs1321";
    CHECK("same ID, documented bottom package", !dct3_board_resolve(model_by_name("5110"), &r, &fit) &&
          machine_flash_geometry(&fit).revision == NOR_REV_LRS1321);
    r.chip = "00B00061@lrs1321";
    CHECK("unconfirmed Sharp alias rejected", dct3_board_resolve(model_by_name("5110"), &r, &fit));
    r.chip = "00B00061@alias8893";
    CHECK("explicit legacy 8893 mapping", !dct3_board_resolve(model_by_name("5110"), &r, &fit) &&
          machine_flash_geometry(&fit).revision == NOR_REV_ALIAS_8893);
    r.chip = "80898896@28f320b3";
    CHECK("explicit field-reported B3", !dct3_board_resolve(model_by_name("6210"), &r, &fit) &&
          machine_flash_geometry(&fit).revision == NOR_REV_28F320B3);
}

static void test_receiving_boards(void)
{
    const ModelProfile *nsm3 = model_by_name("8210");
    ModelProfile fit = {0}, other = {0};
    unsigned serial_count = 0;
    char label[100];
    for (int i = 0; i < model_count(); ++i) {
        const ModelProfile *p = model_at(i);
        const char *err = dct3_board_resolve(p, NULL, &fit);
        snprintf(label, sizeof label, "%s legacy board%s%s", p->name,
                 err ? " - " : "", err ? err : "");
        CHECK(label, !err && fit.board.product && fit.board.evidence == BOARD_LEGACY &&
              fit.dsp_image_default == p->dsp_image_default &&
              fit.asic.asic_version == p->asic.asic_version &&
              fit.rf_topology == p->rf_topology && !p->board.product &&
              fit.mu4 == p->mu4 && (fit.mu4 != NULL) == !strcmp(p->name, "5510"));
        if (err) continue;
        const Dct3SerialMemory *chip = fit.board.product->serial;
        CHECK("serial memory matches model", !!chip == !!p->i2c_eeprom_default);
        if (chip) ++serial_count;
        Dct3BoardRequest req = {.id = fit.board.id};
        snprintf(label, sizeof label, "%s explicit legacy", p->name);
        CHECK(label, dct3_board_model(req.id) == p && !dct3_board_resolve(p, &req, &other) &&
              other.board.product == fit.board.product &&
              other.board.fitted_dsp.protocol == fit.board.fitted_dsp.protocol);
    }
    CHECK("eleven serial receivers", serial_count == 11);
    const Dct3SerialMemory *nsb1 = dct3_board_product("5190")->serial;
    const Dct3SerialMemory *nse2 = dct3_board_product("5110i")->serial;
    CHECK("UR4U physical fit is independent of station window", nsb1 &&
          !strcmp(nsb1->component, "D230") && !strcmp(nsb1->part->order, "4342264") &&
          nsb1->part->kib == 8 && nsb1->firmware_kib == 8 && nsb1->loader_kib == 4 &&
          nsb1->part->address_bytes == 2 && nsb1->write_group_bytes == 32);
    CHECK("NSE-2 firmware range alone does not identify the chip", nse2 &&
          !*nse2->part->order && nse2->part->kib == 4 && nse2->firmware_kib == 8 && nse2->loader_kib == 4);
    const Dct3SerialMemory *nse8 = dct3_board_product("3210")->serial;
    CHECK("GF7 loader, transfer and pin sizes differ from chip", nse8 &&
          nse8->part->page_bytes == 64 && nse8->write_group_bytes == 32 &&
          nse8->scl == 3 && nse8->control_bit == 4 && !nse8->loader_wc &&
          nse8->part->control == SERIAL_WC_ALL);
    unsigned listed = 0;
    for (size_t i = 0; dct3_board_record(i); ++i) {
        const Dct3Assembly *a = dct3_board_record(i);
        if (!a->serial_part) continue;
        ++listed;
        CHECK("serial assembly position and part", *a->serial_position && *a->serial_part->order);
        const Dct3BoardProduct *product = dct3_board_product(a->models);
        if (!strcmp(a->models, "6090")) {
            const Dct3SerialMemory *gm8b = product->serial;
            CHECK("GM8B D601 wiring, unverified transfer limits", !strcmp(a->serial_position, "D601") &&
                  !strcmp(a->serial_part->order, "4342264") && gm8b &&
                  gm8b->part == a->serial_part && gm8b->scl == 2 && gm8b->control_bit == 3 &&
                  !gm8b->loader_kib && !gm8b->firmware_kib && !gm8b->write_group_bytes);
        }
        CHECK("listed serial population matches current product default",
              product && product->serial && product->serial->part == a->serial_part &&
              !strcmp(product->serial->component, a->serial_position));
    }
    CHECK("serial populations in parts lists", listed == 16);
    const Dct3BoardRequest up8p = {.id = "5110-up8p-01"};
    CHECK("unlisted population falls back to product", !dct3_board_resolve(
              model_by_name("5110"), &up8p, &other) && !other.board.assembly->serial_part &&
              dct3_board_serial(&other).part == other.board.product->serial->part);
    Dct3Assembly example = *other.board.assembly;
    example.serial_position = "D230";
    example.serial_part = nsb1->part;
    other.board.assembly = &example;
    CHECK("assembly fit takes precedence over product", dct3_board_serial(&other).part == nsb1->part &&
          !strcmp(dct3_board_serial(&other).component, "D230"));
    ModelProfile bad = *model_by_name("5190");
    bad.i2c_eeprom_seed_size = 8193;
    CHECK("oversize serial template rejected", dct3_board_resolve(&bad, NULL, &other));
    bad.i2c_eeprom_seed_size = 4096;
    bad.i2c_scl_bit = 3;
    CHECK("wrong serial clock rejected", dct3_board_resolve(&bad, NULL, &other));
    const ModelProfile *radio = dct3_board_model("6090-legacy");
    CHECK("NME-3 resolves to a GM8B radio and RTE-2HJ handset", radio &&
          radio == model_by_name("6090") && !dct3_board_resolve(radio, NULL, &other) &&
          other.board.product == dct3_board_product("6090") &&
          other.lcd.controller == LCD_RTE2HJ && other.sim_reader_order &&
          other.asic.ignition_mask && other.asic.has_rs232 &&
          other.i2c_eeprom_size == 8192 && dct3_board_serial(&other).part == nsb1->part);
    CHECK("printed assembly and additional evidence", dct3_board_record(125) &&
          !dct3_board_record(126) && !strcmp(dct3_board_record(107)->record, "B108"));
    uint8_t flash[0x320] = {0};
    memcpy(flash + 0x3c, "\x00\x20\x00\x40", 4);
    memcpy(flash + 0x40, "\x00\x20\x03\x00", 4);
    strcpy((char *)flash + 0x1fc, "V 05.31\n08-03-02\nNSM-3\n");
    uint8_t *hdr = flash + 0x300;
    Dct3BoardRequest req = {.flash = flash, .length = sizeof flash};
    const ModelProfile *nse3 = model_by_name("6110");
    const Dct3BoardProduct *nse3_board = dct3_board_product("6110");
    strcpy((char *)hdr, "V 05.48\n03-09-99\nNSE-3\n");
    CHECK("September 3 NSE-3 uses ROM4", !dct3_board_resolve(nse3, &req, &fit) &&
          dct3_board_uploads(nse3_board, flash, sizeof flash) == DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4));
    strcpy((char *)hdr, "V  5.48\n08-09-99\nNSE-3\n");
    CHECK("September 8 NSE-3 has the ROM3 upload despite the same version",
          dct3_board_uploads(nse3_board, flash, sizeof flash) == DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM3) &&
          dct3_board_resolve(nse3, &req, &fit));
    strcpy((char *)hdr, "V  6.13\n28-04-00\nNSB-3\n");
    CHECK("NSB-3 upload selection uses the MCU date",
          dct3_board_uploads(dct3_board_product("6190"), flash, sizeof flash) ==
          (DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM3) | DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4)));
    strcpy((char *)hdr, "V 05.21\n03-05-00\nNSM-3\n");
    CHECK("early NSM-3 selects only ROM5", !dct3_board_resolve(nsm3, &req, &fit) &&
          !strcmp(fit.board.id, "8210-r5") && fit.dsp_image_default == DSP54_IMAGE_ROM5_PROGRAM);
    req.cable = 1;
    CHECK("unfixed cable uses initial uploads", !dct3_board_resolve(nsm3, &req, &fit) &&
          fit.dsp_image_default == DSP54_IMAGE_ROM5_PROGRAM);
    req.id = "8210-r6-intel";
    CHECK("fixed cable permits incompatible MCU", !dct3_board_resolve(nsm3, &req, &other) &&
          other.dsp_image_default == DSP54_IMAGE_ROM6_PROGRAM);
    req.cable = 0;
    CHECK("no unsupported upload, no partial board", dct3_board_resolve(nsm3, &req, &fit) &&
          !strcmp(fit.board.id, "8210-r5"));
    req.length = sizeof flash - 1;
    CHECK("truncated header provides no evidence",
          !dct3_board_uploads(fit.board.product, flash, req.length));
    req.length = sizeof flash;
    strcpy((char *)hdr, "V 05.21\n03-05-00\nNSM-3D\n");
    CHECK("no prefix match with NSM-3D", !dct3_board_uploads(fit.board.product, flash, req.length));
    strcpy((char *)hdr, "V 05.21\n02-05-00\nNSM-3\n");
    CHECK("version alone is insufficient", !dct3_board_uploads(fit.board.product, flash, req.length));
    strcpy((char *)hdr, "V 05.31\n08-03-02\nNSM-3\n");
    req.id = NULL;
    CHECK("multi-upload keeps preferred mask", !dct3_board_resolve(nsm3, &req, &fit) &&
          !strcmp(fit.board.id, "8210-legacy") && fit.asic.asic_version == 0xa2 &&
          fit.dsp_image_default == DSP54_IMAGE_ROM6_PROGRAM);
    req.dsp = DSP54_RF_PROTOCOL_ROM5;
    CHECK("explicit compatible image narrows choice", !dct3_board_resolve(nsm3, &req, &fit) &&
          !strcmp(fit.board.id, "8210-r5"));
    req.id = "8210-r6-intel";
    CHECK("reject conflicting image", dct3_board_resolve(nsm3, &req, &fit));
    req.dsp = (Dsp54RfProtocol)255;
    CHECK("invalid protocol is bounded", dct3_board_resolve(nsm3, &req, &fit));
    req = (Dct3BoardRequest){.id = "8210-B017"};
    CHECK("RM7L 16", !dct3_board_resolve(nsm3, &req, &fit) &&
          !strcmp(fit.board.id, "8210-b017") && fit.board.assembly &&
          fit.board.fitted_dsp.protocol == DSP54_RF_PROTOCOL_ROM5);
    req.chip = "00B00048";
    CHECK("RM7L 16 with Sharp", !dct3_board_resolve(nsm3, &req, &fit));
    req.chip = "008988C2";
    CHECK("RM7L 16 with Intel", !dct3_board_resolve(nsm3, &req, &other));
    CHECK("the same assembly can report independent fitted NOR IDs",
          fit.board.assembly && fit.board.assembly == other.board.assembly &&
          !strcmp(fit.board.assembly->memory_order, "4340747") &&
          !strcmp(fit.board.id, other.board.id) && fit.asic.asic_version == other.asic.asic_version &&
          fit.dsp_image_default == other.dsp_image_default &&
          read_fitted_id(&fit) == 0x00b00048 && read_fitted_id(&other) == 0x008988c2);
    req.chip = "008988C4";
    CHECK("reject wrong capacity on same assembly", dct3_board_resolve(nsm3, &req, &fit));
    req.chip = NULL;
    req.id = "8210-b020";
    CHECK("RM7L 21", !dct3_board_resolve(nsm3, &req, &fit) &&
          fit.board.fitted_dsp.protocol == DSP54_RF_PROTOCOL_ROM6);
    req.id = "8210-b016";
    CHECK("RM7L 11 parts and drawing agree", !dct3_board_resolve(nsm3, &req, &fit) &&
          fit.board.mad && fit.board.mad == dct3_mad_part("4370593") &&
          !strcmp(fit.board.mad->versions, "V9/V11") && !fit.board.mad->inferred &&
          fit.board.fitted_dsp.protocol == DSP54_RF_PROTOCOL_ROM5);
    req.id = "8210-b001";
    CHECK("other assembly", dct3_board_resolve(nsm3, &req, &fit));
    req.id = "8250-legacy";
    CHECK("different receiving product", dct3_board_resolve(nsm3, &req, &fit));
    req.id = "8210-legacy";
    req.chip = "008988c2";
    CHECK("explicit legacy part is fixed", dct3_board_resolve(nsm3, &req, &fit));
    req.id = "8210-r5-sharp";
    CHECK("conflicting fitted part", dct3_board_resolve(nsm3, &req, &fit));
    req.chip = NULL;
    req.asic = "A2";
    CHECK("conflicting silicon", dct3_board_resolve(nsm3, &req, &fit));
    req.asic = NULL;
    req.raw = 1;
    req.length = 1;
    CHECK("raw dump must fit", dct3_board_resolve(nsm3, &req, &fit));
    req.length = nsm3->mem.flash_size;
    CHECK("raw Sharp board", !dct3_board_resolve(nsm3, &req, &fit));
    req.id = "8210-r6-intel";
    CHECK("raw Intel board", !dct3_board_resolve(nsm3, &req, &other));
    if (fit.board.evidence != BOARD_BENCH || other.board.evidence != BOARD_BENCH) return;
    static Dct3Machine a, b;
    unsetenv("DSP54_COSIM");
    CHECK("ROM5 board requires a matching backend",
          machine_init(&a, &fit) == DSP54_IMAGE_RESOLVE_COSIM_REQUIRED);
    setenv("DSP54_COSIM", "1", 1);
    int ok_a = !machine_init(&a, &fit);
    int ok_b = !machine_init(&b, &other);
    CHECK("both machines initialized", ok_a && ok_b);
    if (ok_a && ok_b) {
        CHECK("same ASIC independent masks", mad2_read(&a.mad2, 0, MMIO_BASE, 1, 0) == 0xa1 &&
              mad2_read(&b.mad2, 0, MMIO_BASE, 1, 0) == 0xa1 &&
              a.dsp_image.protocol == DSP54_RF_PROTOCOL_ROM5 &&
              b.dsp_image.protocol == DSP54_RF_PROTOCOL_ROM6);
        CHECK("measured IO2 reads", mad2_read(&a.mad2, 0, MMIO_BASE + 2, 1, 0) == 0x40 &&
              mad2_read(&b.mad2, 0, MMIO_BASE + 2, 1, 0) == 0x50 &&
              mad2_read(&a.mad2, 0, MMIO_BASE + 2, 1, 1) == 0x41 &&
              mad2_read(&b.mad2, 0, MMIO_BASE + 2, 1, 1) == 0x51);
        CHECK("NORs independent", a.mad2.flash.geo.id_device == 0x0048 &&
              a.mad2.flash.geo.id_manufacturer == 0xb0 &&
              b.mad2.flash.geo.id_device == 0x88c2 && b.mad2.flash.geo.id_manufacturer == 0x89 &&
              nsm3->asic.asic_version == 0xa2 && !nsm3->board.product);
    }
    if (ok_a) machine_active_dsp(&a)->destroy(a.mad2.dsp_backend);
    if (ok_b) machine_active_dsp(&b)->destroy(b.mad2.dsp_backend);
    req = (Dct3BoardRequest){ .id = "6110-r4-intel" };
    int ok = !dct3_board_resolve(model_by_name("6110"), &req, &fit) && !machine_init(&a, &fit);
    CHECK("measured reset held at zero ignores stale IO2 bits", ok &&
          mad2_read(&a.mad2, 0, MMIO_BASE + 2, 1, 0x52) == 0 &&
          mad2_read(&a.mad2, 0, MMIO_BASE + 2, 1, 1) == 1);
    if (ok) machine_active_dsp(&a)->destroy(a.mad2.dsp_backend);
    unsetenv("DSP54_COSIM");
}

int main(void)
{
    test_hle_profile_selection();
    const ModelProfile *p5110 = model_by_name("5110");
    const ModelProfile *p6110 = model_by_name("6110");
    const ModelProfile *p3310 = model_by_name("3310");
    const ModelProfile *p8210 = model_by_name("8210");
    const ModelProfile *p8850 = model_by_name("8850");
    const ModelProfile *p5110i = model_by_name("5110i");
    char *saved_cosim = saved_env("DSP54_COSIM");
    char *saved_image = saved_env("DSP54_IMAGE");
    char *saved_protocol = saved_env("DSP54_PROTOCOL_OVERRIDE");
    char *saved_drom = saved_env("DSP54_DROM");
    char *saved_drom_geometry = saved_env("DSP54_DROM_GEOMETRY");
    char *saved_nodrom = saved_env("DSP54_NODROM");
    Dsp54ImageSelection selected;
    char rom4_copy[4096], custom_program[4096];

    /* Use actual files for host content checks. The catalogue test covers
     * legacy path spellings separately, without needing historical dumps. */
    if (!copy_to_temp("firmware/dsp/rom4/program.be16", rom4_copy, sizeof rom4_copy)) {
        fprintf(stderr, "cannot create ROM4 alias fixture\n");
        return 1;
    }
    if (!zero_program_temp(custom_program, sizeof custom_program)) {
        unlink(rom4_copy);
        fprintf(stderr, "cannot create single-page program fixture\n");
        return 1;
    }
    const char *acquisition = "re/dsp-8210/raw/rom6_full.bin";
    const char *single_page = access(acquisition, F_OK) == 0 ? acquisition : custom_program;

    unsetenv("DSP54_PROTOCOL_OVERRIDE");
    unsetenv("DSP54_DROM");
    unsetenv("DSP54_DROM_GEOMETRY");
    unsetenv("DSP54_NODROM");

    CHECK("5110 profile exists", p5110 != NULL);
    CHECK("6110 profile exists", p6110 != NULL);
    CHECK("3310 profile exists", p3310 != NULL);
    CHECK("8210 profile exists", p8210 != NULL);
    CHECK("8850 profile exists", p8850 != NULL);
    CHECK("machine host probe sees canonical ROM4",
          dsp54_image_hash_file("firmware/dsp/rom4/program.be16",
              (char[DSP54_IMAGE_SHA1_HEX_LEN]){0}));
    CHECK("machine host probe rejects missing image",
          !dsp54_image_hash_file("/definitely/missing/dsp-image.be16",
              (char[DSP54_IMAGE_SHA1_HEX_LEN]){0}));
    CHECK("ROM4 image identity follows content SHA-1",
          image_id_for_path("firmware/dsp/rom4/program.be16") ==
              DSP54_IMAGE_ROM4_PROGRAM);
    CHECK("ROM5 image identity follows content SHA-1",
          image_id_for_path("firmware/dsp/rom5/program.be16") ==
              DSP54_IMAGE_ROM5_PROGRAM);
    CHECK("ROM6 content alias resolves independent of path",
          image_id_for_path("firmware/dsp/rom6/program.be16") ==
              DSP54_IMAGE_ROM6_PROGRAM);
    CHECK("renamed ROM4 is accepted by matching content digest",
          image_id_for_path(rom4_copy) ==
              DSP54_IMAGE_ROM4_PROGRAM);
    CHECK("unknown content has no implicit protocol identity",
          image_id_for_path(custom_program) ==
              DSP54_IMAGE_UNKNOWN);

    /* Verified defaults and handset-owned topology facts. */
    expect_default("5110 defaults to shared ROM4", p5110,
                   DSP54_IMAGE_ROM4_PROGRAM);
    expect_default("6110 defaults to shared ROM4", p6110,
                   DSP54_IMAGE_ROM4_PROGRAM);
    expect_default("3310 defaults to shared ROM6", p3310,
                   DSP54_IMAGE_ROM6_PROGRAM);
    expect_default("8210 defaults to shared ROM6", p8210,
                   DSP54_IMAGE_ROM6_PROGRAM);
    CHECK("5110 topology is PLUSSA/CRFU",
          p5110 && p5110->rf_topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU);
    CHECK("5110i topology matches 5110 (PLUSSA/CRFU, same board family)",
          p5110i && p5110i->rf_topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU);
    CHECK("3310 topology is HAGAR",
          p3310 && p3310->rf_topology == DSP54_RF_TOPOLOGY_HAGAR);

    /* The host composition edge resolves once, retaining typed identity even
     * when the catalog rejects an analysis-only or incompatible image. */
    unsetenv("DSP54_IMAGE");
    selected = machine_select_dsp_image(p5110);
    CHECK("composition selects ROM4 default",
          selected.id == DSP54_IMAGE_ROM4_PROGRAM &&
          selected.error == DSP54_IMAGE_RESOLVE_OK &&
          selected.protocol == DSP54_RF_PROTOCOL_ROM4 &&
          selected.has_override == 0u);
    setenv("DSP54_IMAGE", rom4_copy, 1);
    selected = machine_select_dsp_image(p6110);
    CHECK("composition accepts ROM4 alias",
          selected.id == DSP54_IMAGE_ROM4_PROGRAM &&
          selected.error == DSP54_IMAGE_RESOLVE_OK &&
          selected.protocol == DSP54_RF_PROTOCOL_ROM4 &&
          selected.has_override == 1u);
    setenv("DSP54_IMAGE", "firmware/dsp/rom5/program.be16", 1);
    selected = machine_select_dsp_image(p8210);
    CHECK("8210 ROM5 override selects its own pinned image and data space",
          selected.id == DSP54_IMAGE_ROM5_PROGRAM &&
          selected.protocol == DSP54_RF_PROTOCOL_ROM5 &&
          selected.error == DSP54_IMAGE_RESOLVE_OK &&
          selected.load_error == DSP54_IMAGE_RESOLVE_OK &&
          selected.has_override && !selected.has_protocol_override &&
          selected.has_program_identity && selected.has_drom_identity &&
          selected.load_drom && selected.drom_address_base == 0xB000u &&
          selected.drom_address_words == 0x5000u &&
          strcmp(selected.drom_path, "firmware/dsp/rom5/drom.txt") == 0);
    CHECK("8210 ROM5 loads without custom geometry or protocol overrides",
          load_selected_image(&selected, "firmware/dsp/rom5/program.be16"));
    selected = machine_select_dsp_image(p3310);
    CHECK("3310 rejects ROM5 without losing the rejected image identity",
          selected.id == DSP54_IMAGE_ROM5_PROGRAM &&
          selected.protocol == DSP54_RF_PROTOCOL_ROM5 &&
          selected.error == DSP54_IMAGE_RESOLVE_INCOMPATIBLE);
    setenv("DSP54_IMAGE", single_page, 1);
    selected = machine_select_dsp_image(p3310);
    CHECK("composition rejects an unrecognised single-page ROM6 override",
          selected.id == DSP54_IMAGE_UNKNOWN &&
          selected.error == DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE &&
          selected.protocol == DSP54_RF_PROTOCOL_UNKNOWN &&
          selected.has_override == 1u);
    setenv("DSP54_IMAGE", "src/models/model.h", 1);
    selected = machine_select_dsp_image(p5110);
    CHECK("composition rejects existing unknown override",
          selected.id == DSP54_IMAGE_UNKNOWN &&
          selected.error == DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE &&
          selected.protocol == DSP54_RF_PROTOCOL_UNKNOWN &&
          selected.has_override == 1u);
    setenv("DSP54_IMAGE", "/definitely/missing/dsp-image.be16", 1);
    selected = machine_select_dsp_image(p5110);
    CHECK("composition preserves missing override precedence",
          selected.error == DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE &&
          selected.has_override == 1u);

    /* A known digest is authoritative even at another path; a contradictory
     * protocol override is rejected. Unknown code is admitted only when one
     * exact protocol contract is supplied, and remains an unknown image ID. */
    unsetenv("DSP54_PROTOCOL_OVERRIDE");
    setenv("DSP54_IMAGE", "firmware/dsp/rom4/program.be16", 1);
    CHECK("known ROM4 content is selected by digest",
          machine_select_dsp_image(p5110).error == DSP54_IMAGE_RESOLVE_OK);
    setenv("DSP54_PROTOCOL_OVERRIDE", "rom6", 1);
    selected = machine_select_dsp_image(p5110);
    CHECK("known digest rejects contradictory protocol override",
          selected.error == DSP54_IMAGE_RESOLVE_PROTOCOL_MISMATCH);
    setenv("DSP54_IMAGE", custom_program, 1);
    unsetenv("DSP54_PROTOCOL_OVERRIDE");
    selected = machine_select_dsp_image(p5110);
    CHECK("unknown digest fails closed without explicit protocol",
          selected.error == DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE);
    setenv("DSP54_PROTOCOL_OVERRIDE", "bogus", 1);
    CHECK("invalid explicit protocol fails closed",
          machine_select_dsp_image(p5110).error ==
              DSP54_IMAGE_RESOLVE_INVALID_PROTOCOL_OVERRIDE);
    setenv("DSP54_PROTOCOL_OVERRIDE", "rom4", 1);
    unsetenv("DSP54_IMAGE");
    CHECK("protocol override without custom image fails closed",
          machine_select_dsp_image(p5110).error ==
              DSP54_IMAGE_RESOLVE_PROTOCOL_WITHOUT_IMAGE);
    {
        static const struct {
            const char *name;
            Dsp54RfProtocol protocol;
        } custom[] = {
            { "rom3", DSP54_RF_PROTOCOL_ROM3 },
            { "rom4", DSP54_RF_PROTOCOL_ROM4 },
            { "rom5", DSP54_RF_PROTOCOL_ROM5 },
            { "rom6", DSP54_RF_PROTOCOL_ROM6 },
        };
        size_t i;
        setenv("DSP54_IMAGE", custom_program, 1);
        setenv("DSP54_DROM", "firmware/dsp/rom4/drom.txt", 1);
        setenv("DSP54_DROM_GEOMETRY", "0xB000,0x4000", 1);
        for (i = 0; i < sizeof custom / sizeof custom[0]; i++) {
            ModelProfile custom_profile = *p5110;
            custom_profile.dsp_rf_protocol_mask =
                DSP54_IMAGE_PROTOCOL_MASK(custom[i].protocol);
            setenv("DSP54_PROTOCOL_OVERRIDE", custom[i].name, 1);
            selected = machine_select_dsp_image(&custom_profile);
            CHECK("explicit custom protocol selects exactly its contract",
                  selected.error == DSP54_IMAGE_RESOLVE_OK &&
                  selected.id == DSP54_IMAGE_UNKNOWN &&
                  selected.protocol == custom[i].protocol &&
                  selected.has_override == 1u &&
                  selected.has_program_identity &&
                  selected.load_error == DSP54_IMAGE_RESOLVE_OK &&
                  selected.has_drom_identity &&
                  ((custom[i].protocol != DSP54_RF_PROTOCOL_ROM3 &&
                    custom[i].protocol != DSP54_RF_PROTOCOL_ROM5) ||
                   strcmp(selected.drom_path,
                          "firmware/dsp/rom4/drom.txt") == 0));
        }
        ModelProfile custom_profile = *p5110;
        custom_profile.dsp_rf_protocol_mask =
            DSP54_IMAGE_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM3);
        setenv("DSP54_PROTOCOL_OVERRIDE", "rom3", 1);
        unsetenv("DSP54_DROM");
        selected = machine_select_dsp_image(&custom_profile);
        CHECK("custom ROM3 requires explicit DROM path",
              selected.load_error == DSP54_IMAGE_RESOLVE_DROM_UNAVAILABLE);
        setenv("DSP54_DROM", "firmware/dsp/rom4/drom.txt", 1);
        unsetenv("DSP54_DROM_GEOMETRY");
        selected = machine_select_dsp_image(&custom_profile);
        CHECK("custom ROM3 requires explicit DROM geometry",
              selected.load_error ==
                  DSP54_IMAGE_RESOLVE_INVALID_DROM_GEOMETRY);
    }
    unsetenv("DSP54_IMAGE");
    unsetenv("DSP54_PROTOCOL_OVERRIDE");
    unsetenv("DSP54_DROM");
    unsetenv("DSP54_DROM_GEOMETRY");

    test_selected_image_loader(p3310);

    /* Both service views receive the same scalar selection and independent
     * board topology before any lazy backend work can consume them. */
    {
        Dct3Machine machine;
        DspHostServices host;
        DspTickServices tick;

        unsetenv("DSP54_IMAGE");
        unsetenv("DSP54_COSIM");
        machine_init(&machine, p3310);
        host = machine_dsp_services(&machine);
        tick = machine_dsp_tick_services(&machine);
        CHECK("host view projects ROM6/HAGAR selection",
              host.radio.dsp_image_id == (uint8_t)DSP54_IMAGE_ROM6_PROGRAM &&
              host.radio.dsp_image_error == (uint8_t)DSP54_IMAGE_RESOLVE_OK &&
              host.radio.dsp_image_protocol == (uint8_t)DSP54_RF_PROTOCOL_ROM6 &&
              host.radio.rf_topology == (uint8_t)DSP54_RF_TOPOLOGY_HAGAR);
        CHECK("tick view preserves host selection",
              tick.radio.dsp_image_id == host.radio.dsp_image_id &&
              tick.radio.dsp_image_error == host.radio.dsp_image_error &&
              tick.radio.dsp_image_protocol == host.radio.dsp_image_protocol &&
              tick.radio.rf_topology == host.radio.rf_topology);
    }

    /* An explicit rejected override must stop composition before the profile's
     * HLE backend can be constructed.  The API returns the catalog error so
     * each shell can abort its boot/reset without calling exit(). */
    {
        Dct3Machine machine;
        Dsp54ImageResolveError image_error;

        unsetenv("DSP54_COSIM");
        setenv("DSP54_IMAGE", "/definitely/missing/dsp-image.be16", 1);
        image_error = machine_init(&machine, p5110);
        CHECK("machine rejects missing HLE override before construction",
              image_error == DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE &&
              machine.dsp_image.error == image_error &&
              machine.dsp_image.has_override == 1u &&
              machine.dsp_selected == NULL &&
              machine.dsp_composition == DSP_COMPOSITION_UNKNOWN &&
              machine.mad2.model == NULL);

        setenv("DSP54_IMAGE", single_page, 1);
        image_error = machine_init(&machine, p3310);
        CHECK("machine rejects the single-page override before construction",
              image_error == DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE &&
              machine.dsp_image.has_override == 1u &&
              machine.dsp_selected == NULL && machine.mad2.model == NULL);

        setenv("DSP54_IMAGE", "firmware/dsp/rom4/program.be16", 1);
        image_error = machine_init(&machine, p8210);
        CHECK("machine rejects incompatible HLE override before construction",
              image_error == DSP54_IMAGE_RESOLVE_INCOMPATIBLE &&
              machine.dsp_image.has_override == 1u &&
              machine.dsp_selected == NULL && machine.mad2.model == NULL);

        setenv("DSP54_IMAGE", "firmware/dsp/rom5/program.be16", 1);
        image_error = machine_init(&machine, p8210);
        CHECK("ROM5 cannot silently use the 8210 ROM6 responder",
              image_error == DSP54_IMAGE_RESOLVE_COSIM_REQUIRED &&
              machine.dsp_image.error == image_error &&
              machine.dsp_image.id == DSP54_IMAGE_ROM5_PROGRAM &&
              machine.dsp_selected == NULL && machine.mad2.model == NULL);
        setenv("DSP54_COSIM", "1", 1);
        image_error = machine_init(&machine, p8210);
        CHECK("native 8210 projects the ROM5 selection to the HAGAR board",
              image_error == DSP54_IMAGE_RESOLVE_OK &&
              machine.dsp_composition == DSP_COMPOSITION_C54X &&
              machine_dsp_tick_services(&machine).radio.dsp_image_protocol ==
                  DSP54_RF_PROTOCOL_ROM5 &&
              machine_dsp_tick_services(&machine).radio.rf_topology ==
                  DSP54_RF_TOPOLOGY_HAGAR);
        if (image_error == DSP54_IMAGE_RESOLVE_OK)
            machine_active_dsp(&machine)->destroy(machine.mad2.dsp_backend);
        unsetenv("DSP54_COSIM");

        const ModelProfile *nse8 = model_by_name("3210");
        setenv("DSP54_IMAGE", "firmware/dsp/rom6/program.be16", 1);
        image_error = machine_init(&machine, nse8);
        CHECK("3210 ROM6 cannot use the ROM4 high-level responder",
              image_error == DSP54_IMAGE_RESOLVE_COSIM_REQUIRED &&
              machine.mad2.model == NULL);
        setenv("DSP54_COSIM", "1", 1);
        image_error = machine_init(&machine, nse8);
        CHECK("3210 ROM6 selects the alternate 24C128 board",
              image_error == DSP54_IMAGE_RESOLVE_OK &&
              machine.mad2.board_protocol == DSP54_RF_PROTOCOL_ROM6 &&
              machine.mad2.model == nse8 && nse8->i2c_eeprom_size == 16384u &&
              model_dsp_board(nse8, machine.mad2.board_protocol).external_identity_format == 0x83u &&
              mad2_read(&machine.mad2, 0, MMIO_BASE, 1, 0) == 0xA2u);
        CHECK("3210 ROM6 host and tick paths project SUMMA",
              image_error == DSP54_IMAGE_RESOLVE_OK &&
              machine_dsp_tick_services(&machine).radio.rf_topology == DSP54_RF_TOPOLOGY_SUMMA_CRFU3 &&
              machine_dsp_services(&machine).radio.rf_topology == DSP54_RF_TOPOLOGY_SUMMA_CRFU3);
        if (image_error == DSP54_IMAGE_RESOLVE_OK)
            machine_active_dsp(&machine)->destroy(machine.mad2.dsp_backend);
        unsetenv("DSP54_IMAGE");
        image_error = machine_init(&machine, nse8);
        CHECK("3210 default retains original ROM4 hardware and EEPROM format",
              image_error == DSP54_IMAGE_RESOLVE_OK &&
              machine.mad2.board_protocol == DSP54_RF_PROTOCOL_ROM4 &&
              model_dsp_board(nse8, machine.mad2.board_protocol).external_identity_format == 0x82u &&
              mad2_read(&machine.mad2, 0, MMIO_BASE, 1, 0) == 0x60u &&
              machine_dsp_tick_services(&machine).radio.rf_topology == DSP54_RF_TOPOLOGY_UNKNOWN);
        if (image_error == DSP54_IMAGE_RESOLVE_OK)
            machine_active_dsp(&machine)->destroy(machine.mad2.dsp_backend);
        unsetenv("DSP54_COSIM");

        setenv("DSP54_IMAGE", "src/models/model.h", 1);
        image_error = machine_init(&machine, p5110);
        CHECK("machine rejects unknown HLE override before construction",
              image_error == DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE &&
              machine.dsp_image.has_override == 1u &&
              machine.dsp_selected == NULL && machine.mad2.model == NULL);

        {
            ModelProfile unknown_default = *p5110;
            unknown_default.dsp_image_default = DSP54_IMAGE_UNKNOWN;
            unsetenv("DSP54_IMAGE");
            unsetenv("DSP54_PROTOCOL_OVERRIDE");
            setenv("DSP54_COSIM", "1", 1);
            image_error = machine_init(&machine, &unknown_default);
            CHECK("cosim rejects unknown default before backend construction",
                  image_error == DSP54_IMAGE_RESOLVE_UNKNOWN_DEFAULT &&
                  machine.dsp_image.error == image_error &&
                  machine.dsp_selected == NULL &&
                  machine.dsp_composition == DSP_COMPOSITION_UNKNOWN &&
                  machine.mad2.model == NULL);
            unsetenv("DSP54_COSIM");
        }

        unsetenv("DSP54_IMAGE");
        image_error = machine_init(&machine, p5110);
        CHECK("machine preserves valid no-override HLE default",
              image_error == DSP54_IMAGE_RESOLVE_OK &&
              machine.dsp_image.has_override == 0u &&
              machine.dsp_composition == DSP_COMPOSITION_HLE &&
              machine.mad2.model == p5110);

        image_error = machine_init(&machine, p8850);
        CHECK("machine preserves legacy HLE without image override",
              image_error == DSP54_IMAGE_RESOLVE_OK &&
              machine.dsp_image.has_override == 0u &&
              machine.mad2.model == p8850);
    }

    /* ROM6 bytes acquired from 8210 are shared by compatible profiles; the neutral
     * runtime image remains selectable through its legacy build alias. */
    {
        Dsp54ImageProfileBinding binding = binding_for(p3310);
        Dsp54ImageResolution result = resolve_image(
            &binding, "build/rom6_full_stitched.bin");

        CHECK("3310 accepts shared neutral ROM6 alias",
              result.error == DSP54_IMAGE_RESOLVE_OK && result.spec &&
              result.spec->id == DSP54_IMAGE_ROM6_PROGRAM);
    }

    /* ROM4 is likewise one shared catalog image for both early profiles. */
    {
        Dsp54ImageProfileBinding binding = binding_for(p6110);
        Dsp54ImageResolution result = resolve_image(
            &binding, rom4_copy);

        CHECK("6110 accepts the renamed shared ROM4 image",
              result.error == DSP54_IMAGE_RESOLVE_OK && result.spec &&
              result.spec->id == DSP54_IMAGE_ROM4_PROGRAM);
    }

    /* Absolute paths are accepted by canonical file identity, while an
     * existing arbitrary file cannot masquerade as an image. */
    {
        char *absolute_rom4 = realpath(rom4_copy, NULL);
        Dsp54ImageProfileBinding binding = binding_for(p5110);
        Dsp54ImageResolution result;

        CHECK("absolute path to ROM4 copy", absolute_rom4 != NULL);
        if (absolute_rom4) {
            result = resolve_image(&binding, absolute_rom4);
            CHECK("absolute ROM4 alias resolves by identity",
                  result.error == DSP54_IMAGE_RESOLVE_OK && result.spec &&
                  result.spec->id == DSP54_IMAGE_ROM4_PROGRAM);
            free(absolute_rom4);
        }
        result = resolve_image(&binding, "src/models/model.h");
        CHECK("existing unknown override is rejected",
              result.error == DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE);
        g_fake_paths.missing_path = "firmware/dsp/rom4/missing.be16";
        result = resolve_image(&binding, g_fake_paths.missing_path);
        CHECK("missing override is rejected",
              result.error == DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE);
    }

    /* Analysis-only sources and unsupported slots are errors before any backend can
     * be constructed; incompatible selectable protocols are distinct errors. */
    {
        Dsp54ImageProfileBinding binding = binding_for(p8210);
        Dsp54ImageResolution result = resolve_image(
            &binding, single_page);

        CHECK("unrecognised single-page override is rejected",
              result.error == DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE);

        result = resolve_image(&binding,
                               "firmware/dsp/rom4/program.be16");
        CHECK("8210 rejects incompatible selectable ROM4",
              result.error == DSP54_IMAGE_RESOLVE_INCOMPATIBLE);
    }
    {
        Dsp54ImageProfileBinding rom3 = {
            DSP54_IMAGE_ROM3_UNSUPPORTED,
            DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM3),
        };
        CHECK("explicit ROM3 slot fails visibly",
              resolve_image(&rom3, NULL).error ==
              DSP54_IMAGE_RESOLVE_UNSUPPORTED);
    }
    {
        Dsp54ImageProfileBinding unknown = {
            DSP54_IMAGE_UNKNOWN,
            DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4),
        };

        CHECK("unknown default fails closed",
              resolve_image(&unknown, NULL).error ==
              DSP54_IMAGE_RESOLVE_UNKNOWN_DEFAULT);
    }

    /* Matrix every registered profile by explicit catalog fields.  The ROM
     * family alone is not capability evidence: each registered backend profile
     * must carry its own selectable default and accepted protocol, including
     * profiles whose comments describe HLE as the ordinary fallback. */
    {
        static const struct {
            const char *name;
            Dsp54ImageId image;
            Dsp54RfProtocol protocol;
        } expected[] = {
            { "3310",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "3315",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8850",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "7110",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "3410",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "5210",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "3330",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "3350",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "3390",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "3395",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "5510",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8250",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8210",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8855",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8290",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8890",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "5110i", DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "5130",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "5190",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "6090",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "6130",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "6150",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "6190",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "8810",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "5110",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "6110",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "6210",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "6250",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "2100",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "3610",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            /* 3210 documents the serial ROM4 native path; its explicit binding
             * is required here rather than inherited from the ROM family. */
            { "3210",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
        };
        size_t i;
        char label[160];

        unsetenv("DSP54_COSIM");
        unsetenv("DSP54_IMAGE");
        CHECK("catalog matrix covers the entire registry",
              model_count() == (int)(sizeof expected / sizeof expected[0]));

        for (i = 0; i < sizeof expected / sizeof expected[0]; ++i) {
            const ModelProfile *profile = model_by_name(expected[i].name);
            Dsp54ImageSelection selection = machine_select_dsp_image(profile);

            snprintf(label, sizeof label, "matrix profile %s exists",
                     expected[i].name);
            CHECK(label, profile != NULL);
            snprintf(label, sizeof label, "matrix %s has explicit catalog binding",
                     expected[i].name);
            CHECK(label, profile_has_selectable_binding(profile));
            snprintf(label, sizeof label, "matrix %s selects declared image/protocol",
                     expected[i].name);
            CHECK(label, profile && selection.error == DSP54_IMAGE_RESOLVE_OK &&
                  selection.id == expected[i].image &&
                  selection.protocol == expected[i].protocol &&
                  selection.has_program_identity &&
                  strlen(selection.program_sha1) == 40u &&
                  selection.program_path[0] &&
                  (profile->dsp_rf_protocol_mask &
                   DSP54_IMAGE_PROTOCOL_MASK(expected[i].protocol)) != 0u);
            snprintf(label, sizeof label, "matrix %s pins selected DROM bytes",
                     expected[i].name);
            CHECK(label, profile && selection.load_error ==
                  DSP54_IMAGE_RESOLVE_OK && selection.load_drom &&
                  selection.has_drom_identity && selection.drom_path[0] &&
                  strlen(selection.drom_sha1) == 40u);
        }

        /* A ROM6 default or a HAGAR front end alone does not establish
         * that the MCU provides a ROM5 upload. Test the complete registry. */
        setenv("DSP54_IMAGE", "firmware/dsp/rom5/program.be16", 1);
        for (i = 0; i < sizeof expected / sizeof expected[0]; ++i) {
            const char *name = expected[i].name;
            const ModelProfile *profile = model_by_name(name);
            const int supported = !strcmp(name, "3390") ||
                                  !strcmp(name, "8210") || !strcmp(name, "8290") ||
                                  !strcmp(name, "8850") || !strcmp(name, "8890");
            Dsp54ImageSelection selection = machine_select_dsp_image(profile);
            snprintf(label, sizeof label, "matrix %s %s ROM5", name,
                     supported ? "accepts" : "rejects");
            CHECK(label, profile && selection.id == DSP54_IMAGE_ROM5_PROGRAM &&
                  selection.protocol == DSP54_RF_PROTOCOL_ROM5 &&
                  (supported ? (selection.error == DSP54_IMAGE_RESOLVE_OK &&
                                selection.load_error == DSP54_IMAGE_RESOLVE_OK &&
                                selection.has_drom_identity && selection.load_drom &&
                                profile->rf_topology == DSP54_RF_TOPOLOGY_HAGAR)
                             : selection.error == DSP54_IMAGE_RESOLVE_INCOMPATIBLE));
        }
        unsetenv("DSP54_IMAGE");

        /* No newly-added registry row may bypass the explicit matrix. */
        for (i = 0; i < (size_t)model_count(); ++i) {
            const ModelProfile *profile = model_at((int)i);
            size_t j;
            int found = 0;

            for (j = 0; j < sizeof expected / sizeof expected[0]; ++j) {
                if (profile && profile->name &&
                    strcmp(profile->name, expected[j].name) == 0) {
                    found = 1;
                    break;
                }
            }
            snprintf(label, sizeof label, "matrix registry row %s is explicit",
                     profile && profile->name ? profile->name : "<null>");
            CHECK(label, found);
        }

        /* A 3210 native intent is a normal row in this matrix; it must not
         * regress to the old zero-binding/fail-closed path once A1 binds it. */
        {
            const ModelProfile *p3210 = model_by_name("3210");
            Dsp54ImageSelection selection = machine_select_dsp_image(p3210);

            CHECK("3210 native ROM4 intent has an explicit binding",
                  p3210 && selection.error == DSP54_IMAGE_RESOLVE_OK &&
                  selection.id == DSP54_IMAGE_ROM4_PROGRAM &&
                  selection.protocol == DSP54_RF_PROTOCOL_ROM4);
        }
    }

    test_mad_orders();
    test_receiving_boards();
    test_nor_fittings();

    /* Backend choice uses the typed native-capability edge and leaves the
     * protocol decision to the lifecycle resolver. */
    unsetenv("DSP54_COSIM");
    CHECK("5110 no-cosim retains ROM4 fallback",
          machine_select_dsp(p5110) == &mad2_dsp_rom4);
    CHECK("6110 no-cosim leaves profile backend",
          machine_select_dsp(p6110) == NULL);
    setenv("DSP54_COSIM", "1", 1);
    CHECK("5110 cosim keeps profile-owned C54x",
          machine_select_dsp(p5110) == NULL);
    CHECK("3310 cosim selects C54x adapter",
          machine_select_dsp(p3310) == &mad2_dsp_c54x);
    CHECK("8210 cosim selects C54x adapter",
          machine_select_dsp(p8210) == &mad2_dsp_c54x);
    setenv("DSP54_COSIM", "", 1);
    CHECK("empty cosim value remains presence gated",
          machine_select_dsp(p3310) == &mad2_dsp_c54x);

    restore_env("DSP54_COSIM", saved_cosim);
    restore_env("DSP54_IMAGE", saved_image);
    restore_env("DSP54_PROTOCOL_OVERRIDE", saved_protocol);
    restore_env("DSP54_DROM", saved_drom);
    restore_env("DSP54_DROM_GEOMETRY", saved_drom_geometry);
    restore_env("DSP54_NODROM", saved_nodrom);

    unlink(rom4_copy);
    unlink(custom_program);
    printf("dsp image selection: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
