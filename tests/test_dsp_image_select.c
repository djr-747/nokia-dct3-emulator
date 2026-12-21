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
            { "5510",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8250",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8210",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8855",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8290",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "8890",  DSP54_IMAGE_ROM6_PROGRAM, DSP54_RF_PROTOCOL_ROM6 },
            { "5110i", DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "5130",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
            { "5190",  DSP54_IMAGE_ROM4_PROGRAM, DSP54_RF_PROTOCOL_ROM4 },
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
