/* Native-only selected/legacy DROM file loading for the C54x wrapper. */
#include "dsp54_backend_internal.h"
#include "hw/arm/calypso/calypso_debug.h"
#include "models/sha1.h"
#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Match the wrapper's memoized environment policy; DROM selection is outside
 * the instruction loop but must observe the same startup snapshot. */
#define getenv cdbg_env

static Dsp54DromLoadResult drom_result(Dsp54DromLoadError error,
                                       uint32_t loaded_words)
{
    Dsp54DromLoadResult result = { error, loaded_words };
    return result;
}

/* Parse a complete DROM into temporary storage before touching the live core.
 * The unchecked branch is retained only for the historical standalone loader;
 * selected-image lifecycle code always uses the checked branch. */
static Dsp54DromLoadResult drom_parse_file(Dsp54 *d, const char *path,
                                           Dsp54DromGeometry geometry,
                                           int checked,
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

    if (checked && (!path || !*path || geometry.address_words == 0u ||
                    geometry.address_words > C54X_DATA_SIZE)) {
        return drom_result(DSP54_DROM_LOAD_INVALID_ARGUMENT, 0u);
    }
    if (checked) {
        end = (uint32_t)geometry.address_base + geometry.address_words;
    }
    if (checked && end > C54X_DATA_SIZE) {
        return drom_result(DSP54_DROM_LOAD_INVALID_ARGUMENT, 0u);
    }

    df = fopen(path, checked ? "rb" : "r");
    if (!df)
        return drom_result(DSP54_DROM_LOAD_OPEN, 0u);

    if (!checked) {
        unsigned long legacy_loaded = 0;
        uint32_t first = C54X_DATA_SIZE;
        uint32_t last = 0u;

        while (fgets(line, sizeof line, df)) {
            unsigned a, v;
            if (sscanf(line, " %x : %x", &a, &v) == 2 &&
                a < C54X_DATA_SIZE) {
                d->s->drom[a] = (uint16_t)v;
                if (a < first)
                    first = a;
                if (a > last)
                    last = a;
                legacy_loaded++;
            }
        }
        fclose(df);
        if (legacy_loaded != 0u) {
            d->s->drom_base = (uint16_t)first;
            d->s->drom_words = last - first + 1u;
        }
        if (getenv("DSP54_LOG"))
            fprintf(stderr, "[dsp54] loaded DROM %s (%lu words)\n",
                    path, legacy_loaded);
        return drom_result(DSP54_DROM_LOAD_OK, (uint32_t)legacy_loaded);
    }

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

    if (d && d->s && c54x_install_drom(d->s, geometry.address_base,
                                        geometry.address_words, values) != 0) {
        error = DSP54_DROM_LOAD_INVALID_ARGUMENT;
        goto out;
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
    return drom_parse_file(NULL, path, geometry, 1, NULL, NULL);
}

Dsp54DromLoadResult dsp54_load_drom_checked(Dsp54 *d, const char *path,
                                            Dsp54DromGeometry geometry)
{
    if (!d || !d->s)
        return drom_result(DSP54_DROM_LOAD_INVALID_ARGUMENT, 0u);
    return drom_parse_file(d, path, geometry, 1, NULL, NULL);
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
    result = drom_parse_file(NULL, path, geometry, 1, expected_sha1, &values);
    if (result.error == DSP54_DROM_LOAD_OK) {
        staged->address_base = geometry.address_base;
        staged->address_words = geometry.address_words;
        staged->values = values;
    }
    return result;
}

int dsp54_apply_staged_drom(Dsp54 *d, const Dsp54StagedDrom *staged)
{
    if (!d || !d->s || !staged || !staged->values ||
        staged->address_words == 0u ||
        (uint32_t)staged->address_base + staged->address_words >
            C54X_DATA_SIZE)
        return -1;
    return c54x_install_drom(d->s, staged->address_base,
                             staged->address_words, staged->values);
}

void dsp54_staged_drom_free(Dsp54StagedDrom *staged)
{
    if (!staged)
        return;
    free(staged->values);
    *staged = (Dsp54StagedDrom){ 0 };
}

unsigned long dsp54_load_drom(Dsp54 *d, const char *path) {
    if (!d || !d->s || !path || !*path) return 0;
    return drom_parse_file(d, path,
                           (Dsp54DromGeometry){ 0u, C54X_DATA_SIZE }, 0,
                           NULL, NULL)
        .loaded_words;
}

void dsp54_select_model_drom(Dsp54 *d, const char *model_path) {
    if (!d) return;
    if (getenv("DSP54_NODROM")) {
        /* UNFAITHFULL: returning after a prior model load retains stale DROM
         * words; the faithful replacement is selected-image lifecycle
         * binding that establishes the disabled/selected DROM state first. */
        return;                                     /* every load disabled */
    }
    const char *env = getenv("DSP54_DROM");
    if (env && *env) return;                        /* explicit override already loaded */
    if (!model_path || !*model_path) return;        /* legacy default already loaded */
    if (strcmp(model_path, DSP54_DROM_DEFAULT) == 0) return;
    dsp54_load_drom(d, model_path);
}
