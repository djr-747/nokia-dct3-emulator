/* Validate the exact DROM bytes selected by the handset. */
#include "dct3_dsp54.h"
#include "models/sha1.h"
#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static Dsp54DromLoadResult drom_result(Dsp54DromLoadError error,
                                       uint32_t loaded_words)
{
    Dsp54DromLoadResult result = { error, loaded_words };
    return result;
}

static Dsp54DromLoadResult drom_parse_file(const char *path,
                                           Dsp54DromGeometry geometry,
                                           const char *expected_sha1,
                                           uint16_t **staged_values)
{
    FILE *df;
    uint16_t *values = NULL;
    uint8_t *seen = NULL;
    uint32_t loaded = 0;
    uint32_t end;
    char line[128];
    Dsp54DromLoadError error = DSP54_DROM_LOAD_OK;
    uint32_t i;
    Dct3Sha1 sha;
    int check_sha1 = expected_sha1 && *expected_sha1;

    if (staged_values)
        *staged_values = NULL;

    if (!path || !*path || !geometry.address_words ||
        geometry.address_words > 65536u - geometry.address_base)
        return drom_result(DSP54_DROM_LOAD_INVALID_ARGUMENT, 0u);
    end = (uint32_t)geometry.address_base + geometry.address_words;
    df = fopen(path, "rb");
    if (!df)
        return drom_result(DSP54_DROM_LOAD_OPEN, 0u);

    values = calloc(geometry.address_words, sizeof *values);
    seen = calloc(geometry.address_words, sizeof *seen);
    if (!values || !seen) {
        error = DSP54_DROM_LOAD_ALLOC;
        goto out;
    }

    if (check_sha1)
        dct3_sha1_init(&sha);
    while (fgets(line, sizeof line, df)) {
        char *p = line;
        char *next;
        unsigned long address;
        unsigned long value;
        uint32_t index;

        if (check_sha1)
            dct3_sha1_update(&sha, line, strlen(line));

        while (*p && isspace((unsigned char)*p))
            p++;
        if (!*p)
            continue;

        errno = 0;
        address = strtoul(p, &next, 16);
        if (next == p || errno == ERANGE) {
            error = DSP54_DROM_LOAD_MALFORMED;
            goto out;
        }
        p = next;
        while (*p && isspace((unsigned char)*p))
            p++;
        if (*p++ != ':') {
            error = DSP54_DROM_LOAD_MALFORMED;
            goto out;
        }
        while (*p && isspace((unsigned char)*p))
            p++;
        errno = 0;
        value = strtoul(p, &next, 16);
        if (next == p || errno == ERANGE || value > UINT16_MAX) {
            error = DSP54_DROM_LOAD_MALFORMED;
            goto out;
        }
        p = next;
        while (*p && isspace((unsigned char)*p))
            p++;
        if (*p) {
            error = DSP54_DROM_LOAD_MALFORMED;
            goto out;
        }
        if (address > UINT32_MAX || address < geometry.address_base ||
            address >= end) {
            error = DSP54_DROM_LOAD_OUT_OF_RANGE;
            goto out;
        }
        index = (uint32_t)address - geometry.address_base;
        if (seen[index]) {
            error = DSP54_DROM_LOAD_DUPLICATE;
            goto out;
        }
        seen[index] = 1u;
        values[index] = (uint16_t)value;
        loaded++;
    }
    if (ferror(df)) {
        error = DSP54_DROM_LOAD_IO;
        goto out;
    }
    if (loaded == 0u) {
        error = DSP54_DROM_LOAD_EMPTY;
        goto out;
    }
    if (loaded != geometry.address_words) {
        error = DSP54_DROM_LOAD_INCOMPLETE;
        goto out;
    }

    if (check_sha1) {
        uint8_t digest[20];
        char actual[41];
        dct3_sha1_final(&sha, digest);
        static const char digits[] = "0123456789abcdef";
        for (i = 0; i < sizeof digest; i++) {
            actual[2u*i] = digits[digest[i] >> 4];
            actual[2u*i+1u] = digits[digest[i] & 15u];
        }
        actual[40] = '\0';
        if (strcmp(actual, expected_sha1) != 0) {
            error = DSP54_DROM_LOAD_DIGEST_MISMATCH;
            goto out;
        }
    }

    if (staged_values) {
        *staged_values = values;
        values = NULL;
    }

out:
    fclose(df);
    free(values);
    free(seen);
    return drom_result(error, loaded);
}

Dsp54DromLoadResult dsp54_validate_drom(const char *path,
                                        Dsp54DromGeometry geometry)
{
    return drom_parse_file(path, geometry, NULL, NULL);
}

Dsp54DromLoadResult dsp54_stage_drom(const char *path,
                                     Dsp54DromGeometry geometry,
                                     const char *expected_sha1,
                                     Dsp54StagedDrom *staged)
{
    Dsp54DromLoadResult result;
    uint16_t *values = NULL;
    if (!staged || !expected_sha1 || strlen(expected_sha1) != 40u)
        return drom_result(DSP54_DROM_LOAD_INVALID_ARGUMENT, 0u);
    *staged = (Dsp54StagedDrom){ 0 };
    result = drom_parse_file(path, geometry, expected_sha1, &values);
    if (result.error == DSP54_DROM_LOAD_OK) {
        staged->address_base = geometry.address_base;
        staged->address_words = geometry.address_words;
        staged->values = values;
    }
    return result;
}

void dsp54_staged_drom_free(Dsp54StagedDrom *staged)
{
    if (!staged)
        return;
    free(staged->values);
    *staged = (Dsp54StagedDrom){ 0 };
}
