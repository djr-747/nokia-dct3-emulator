#ifndef DSP_HOST_DSP54_DROM_CONTRACT_H
#define DSP_HOST_DSP54_DROM_CONTRACT_H

/*
 * Backend-neutral result values for complete DROM validation/loading.
 *
 * The C54x loader and the host formatter share these values through the
 * dsp-contract component.  Keep this enum value-only: it carries no core,
 * file, or machine state across the diagnostic boundary.
 */
typedef enum Dsp54DromLoadError {
    DSP54_DROM_LOAD_OK = 0,
    DSP54_DROM_LOAD_INVALID_ARGUMENT,
    DSP54_DROM_LOAD_OPEN,
    DSP54_DROM_LOAD_EMPTY,
    DSP54_DROM_LOAD_MALFORMED,
    DSP54_DROM_LOAD_OUT_OF_RANGE,
    DSP54_DROM_LOAD_DUPLICATE,
    DSP54_DROM_LOAD_INCOMPLETE,
    DSP54_DROM_LOAD_IO,
    DSP54_DROM_LOAD_ALLOC,
    DSP54_DROM_LOAD_DIGEST_MISMATCH,
} Dsp54DromLoadError;

static inline const char *dsp54_drom_load_error_name(Dsp54DromLoadError error)
{
    switch (error) {
        case DSP54_DROM_LOAD_OK: return "ok";
        case DSP54_DROM_LOAD_INVALID_ARGUMENT: return "invalid-argument";
        case DSP54_DROM_LOAD_OPEN: return "open";
        case DSP54_DROM_LOAD_EMPTY: return "empty";
        case DSP54_DROM_LOAD_MALFORMED: return "malformed";
        case DSP54_DROM_LOAD_OUT_OF_RANGE: return "out-of-range";
        case DSP54_DROM_LOAD_DUPLICATE: return "duplicate";
        case DSP54_DROM_LOAD_INCOMPLETE: return "incomplete";
        case DSP54_DROM_LOAD_IO: return "io";
        case DSP54_DROM_LOAD_ALLOC: return "alloc";
        case DSP54_DROM_LOAD_DIGEST_MISMATCH: return "digest-mismatch";
        default: return "unknown";
    }
}

#endif /* DSP_HOST_DSP54_DROM_CONTRACT_H */
