#ifndef DCT3_REGISTRATION_SOURCES_H
#define DCT3_REGISTRATION_SOURCES_H

#include <stdint.h>

#include "harness/provenance/registration_observer.h"

/* Firmware/profile adapters provide only these narrow callbacks.  The source
 * module deliberately has no dependency on a machine, DSP, or HLE state type. */
typedef int (*RegistrationReadByte)(void *ctx, uint32_t address,
                                    uint8_t *value);
typedef int (*RegistrationServingValid)(void *ctx, uint8_t *valid);

typedef struct RegistrationSourceConfig {
    RegistrationBackend backend;
    uint64_t source_epoch;
    uint32_t serving_addr;
    uint8_t serving_value;
    RegistrationReadByte read_byte;
    void *read_ctx;
    RegistrationServingValid serving_valid;
    void *serving_ctx;
} RegistrationSourceConfig;

/* Build one address-free observation from the configured producer. */
RegistrationSample registration_source_sample(
    const RegistrationSourceConfig *config);

#endif
