#include "harness/provenance/registration_sources.h"

#include <string.h>

static int registration_source_backend_valid(RegistrationBackend backend)
{
    return backend >= REGISTRATION_BACKEND_NATIVE &&
           backend <= REGISTRATION_BACKEND_ROM6_HLE;
}

RegistrationSample registration_source_sample(
    const RegistrationSourceConfig *config)
{
    RegistrationSample sample;
    uint8_t value = 0u;
    uint8_t serving_valid = 0u;

    memset(&sample, 0, sizeof sample);
    if (!config)
        return sample;

    sample.backend = config->backend;
    sample.source_epoch = config->source_epoch;

    if (!registration_source_backend_valid(config->backend) ||
        config->source_epoch == 0u || config->serving_addr == 0u ||
        config->serving_value == 0u || !config->read_byte ||
        !config->read_byte(config->read_ctx, config->serving_addr, &value)) {
        return sample;
    }

    sample.known = 1u;
    sample.registered = value == config->serving_value;
    if (config->serving_valid &&
        config->serving_valid(config->serving_ctx, &serving_valid)) {
        sample.serving_valid = serving_valid != 0u;
    }
    return sample;
}
