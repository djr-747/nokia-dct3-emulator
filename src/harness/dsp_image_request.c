#include "harness/dsp_image_request.h"

#include "models/dsp_image_catalog.h"
#include "models/sha1.h"

#include <errno.h>
#include <sys/stat.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int copy_path(char *dst, size_t cap, const char *src)
{
    size_t n;
    if (!dst || !cap || !src || !*src) return 0;
    n = strlen(src);
    if (n >= cap) return 0;
    memcpy(dst, src, n + 1u);
    return 1;
}

int dsp54_image_hash_file(const char *path, char hex_digest[41])
{
    static const char hex[] = "0123456789abcdef";
    uint8_t digest[20];
    Dct3Sha1 ctx;
    FILE *f;
    unsigned i;
    uint8_t buffer[8192];
    size_t n;

    if (!path || !*path || !hex_digest || !(f = fopen(path, "rb")))
        return 0;
    dct3_sha1_init(&ctx);
    while ((n = fread(buffer, 1, sizeof buffer, f)) != 0)
        dct3_sha1_update(&ctx, buffer, n);
    if (ferror(f)) {
        fclose(f);
        return 0;
    }
    fclose(f);
    dct3_sha1_final(&ctx, digest);
    for (i = 0; i < sizeof digest; i++) {
        hex_digest[2u*i] = hex[digest[i] >> 4];
        hex_digest[2u*i+1u] = hex[digest[i] & 15u];
    }
    hex_digest[40] = '\0';
    return 1;
}

static int missing_default(const char *path)
{
    struct stat info;
    return *path && stat(path, &info) < 0 && errno == ENOENT;
}

int dsp54_image_request_profile_only(const Dsp54ImageRequest *request)
{
    return request && !request->has_program_override && !request->has_protocol_override &&
        !request->has_drom_override && !request->disable_drom && !request->has_drom_geometry &&
        !request->program_available && !request->drom_available &&
        !request->has_program_identity && !request->has_drom_identity &&
        !request->program_path_too_long && !request->drom_path_too_long &&
        missing_default(request->program_path) && missing_default(request->drom_path);
}

static Dsp54RfProtocol protocol_value(const char *s, int *valid)
{
    *valid = 1;
    if (strcmp(s, "rom3") == 0) return DSP54_RF_PROTOCOL_ROM3;
    if (strcmp(s, "rom4") == 0) return DSP54_RF_PROTOCOL_ROM4;
    if (strcmp(s, "rom5") == 0) return DSP54_RF_PROTOCOL_ROM5;
    if (strcmp(s, "rom6") == 0) return DSP54_RF_PROTOCOL_ROM6;
    *valid = 0;
    return DSP54_RF_PROTOCOL_UNKNOWN;
}

static int parse_geometry(const char *s, uint32_t *base, uint32_t *words)
{
    char *end;
    unsigned long b, w;
    if (!s || !*s || !base || !words) return 0;
    errno = 0;
    b = strtoul(s, &end, 0);
    if (errno == ERANGE || end == s || (*end != ',' && *end != ':'))
        return 0;
    s = end + 1;
    errno = 0;
    w = strtoul(s, &end, 0);
    if (errno == ERANGE || end == s || *end || b > UINT16_MAX || !w ||
        w > UINT32_C(0x10000) ||
        b + w > UINT32_C(0x10000)) return 0;
    *base = (uint32_t)b;
    *words = (uint32_t)w;
    return 1;
}

void dsp54_image_request_from_env(const ModelProfile *profile,
                                  Dsp54ImageRequest *request)
{
    const char *path, *protocol, *drom, *geometry;
    const Dsp54ImageSpec *spec = NULL;
    Dsp54ImageId default_id = profile ? profile->dsp_image_default
                                      : DSP54_IMAGE_UNKNOWN;
    int valid;

    if (!request) return;
    memset(request, 0, sizeof *request);
    path = getenv("DSP54_IMAGE");
    request->has_program_override = (uint8_t)(path && *path);
    if (!request->has_program_override) {
        spec = dsp54_image_spec(default_id);
        path = spec ? spec->program_path : NULL;
    }
    if (path && *path) {
        request->program_path_too_long =
            (uint8_t)!copy_path(request->program_path,
                                sizeof request->program_path, path);
        if (!request->program_path_too_long)
            request->has_program_identity = request->program_available =
                (uint8_t)dsp54_image_hash_file(request->program_path,
                                               request->program_sha1);
    }
    protocol = getenv("DSP54_PROTOCOL_OVERRIDE");
    request->has_protocol_override = (uint8_t)(protocol && *protocol);
    if (request->has_protocol_override)
        request->protocol_override = protocol_value(
            protocol, &valid), request->protocol_override_valid = (uint8_t)valid;
    if (request->has_program_identity) {
        spec = dsp54_image_spec_for_sha1(request->program_sha1);
        if (!spec && request->has_protocol_override &&
            request->protocol_override_valid)
            spec = dsp54_image_custom_spec(request->protocol_override);
    }
    drom = getenv("DSP54_DROM");
    request->has_drom_override = (uint8_t)(drom && *drom);
    if (!request->has_drom_override)
        drom = spec ? spec->drom_path : NULL;
    if (drom && *drom) {
        request->drom_path_too_long =
            (uint8_t)!copy_path(request->drom_path,
                                sizeof request->drom_path, drom);
        if (!request->drom_path_too_long)
            request->has_drom_identity = request->drom_available =
                (uint8_t)dsp54_image_hash_file(request->drom_path,
                                               request->drom_sha1);
    }
    request->disable_drom = (uint8_t)(getenv("DSP54_NODROM") != NULL);
    geometry = getenv("DSP54_DROM_GEOMETRY");
    request->has_drom_geometry = (uint8_t)(geometry && *geometry);
    request->drom_geometry_valid = (uint8_t)parse_geometry(
        geometry, &request->drom_address_base, &request->drom_address_words);
}
