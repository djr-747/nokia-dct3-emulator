#include "harness/provenance/registration_sources.h"

#include <assert.h>
#include <stdint.h>
#include <string.h>

typedef struct ReadFixture {
    uint32_t expected_addr;
    uint8_t value;
    int calls;
    int fail;
} ReadFixture;

typedef struct ServingFixture {
    uint8_t valid;
    int fail;
} ServingFixture;

static int read_byte(void *ctx, uint32_t address, uint8_t *value)
{
    ReadFixture *fixture = ctx;
    ++fixture->calls;
    assert(address == fixture->expected_addr);
    if (fixture->fail)
        return 0;
    *value = fixture->value;
    return 1;
}

static int serving_valid(void *ctx, uint8_t *valid)
{
    ServingFixture *fixture = ctx;
    if (fixture->fail)
        return 0;
    *valid = fixture->valid;
    return 1;
}

static RegistrationSourceConfig config(ReadFixture *read,
                                       ServingFixture *serving)
{
    RegistrationSourceConfig cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.backend = REGISTRATION_BACKEND_NATIVE;
    cfg.source_epoch = 41u;
    cfg.serving_addr = 0x12345678u;
    cfg.serving_value = 1u;
    cfg.read_byte = read_byte;
    cfg.read_ctx = read;
    cfg.serving_valid = serving_valid;
    cfg.serving_ctx = serving;
    return cfg;
}

static void test_values_and_address_forwarding(void)
{
    ReadFixture read = {0x12345678u, 1u, 0, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = config(&read, &serving);
    RegistrationSample sample = registration_source_sample(&cfg);

    assert(read.calls == 1);
    assert(sample.backend == REGISTRATION_BACKEND_NATIVE);
    assert(sample.source_epoch == 41u);
    assert(sample.known == 1u);
    assert(sample.registered == 1u);
    assert(sample.serving_valid == 1u);

    read.value = 0x80u;
    cfg.serving_value = 0x80u;
    sample = registration_source_sample(&cfg);
    assert(sample.known == 1u && sample.registered == 1u);
}

static void test_fail_closed_and_serving_loss(void)
{
    ReadFixture read = {0x12345678u, 1u, 0, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = config(&read, &serving);
    RegistrationSample sample;

    cfg.serving_addr = 0u;
    sample = registration_source_sample(&cfg);
    assert(sample.known == 0u && sample.registered == 0u);

    cfg.serving_addr = 0x12345678u;
    cfg.source_epoch = 0u;
    sample = registration_source_sample(&cfg);
    assert(sample.known == 0u && sample.registered == 0u);

    cfg.source_epoch = 41u;
    cfg.serving_value = 0u;
    sample = registration_source_sample(&cfg);
    assert(sample.known == 0u && sample.registered == 0u);

    cfg.serving_value = 1u;
    cfg.backend = (RegistrationBackend)99;
    sample = registration_source_sample(&cfg);
    assert(sample.backend == (RegistrationBackend)99 &&
           sample.source_epoch == 41u && sample.known == 0u);

    cfg.backend = REGISTRATION_BACKEND_NATIVE;
    read.fail = 1;
    sample = registration_source_sample(&cfg);
    assert(sample.known == 0u && sample.serving_valid == 0u);

    read.fail = 0;
    cfg.serving_valid = NULL;
    sample = registration_source_sample(&cfg);
    assert(sample.known == 1u && sample.registered == 1u &&
           sample.serving_valid == 0u);

    cfg.serving_valid = serving_valid;
    serving.fail = 1;
    sample = registration_source_sample(&cfg);
    assert(sample.known == 1u && sample.registered == 1u &&
           sample.serving_valid == 0u);

    serving.fail = 0;
    serving.valid = 2u;
    sample = registration_source_sample(&cfg);
    assert(sample.known == 1u && sample.registered == 1u &&
           sample.serving_valid == 1u);

    serving.valid = 0u;
    sample = registration_source_sample(&cfg);
    assert(sample.known == 1u && sample.registered == 1u &&
           sample.serving_valid == 0u);
}

static void test_backend_tags_and_epochs(void)
{
    ReadFixture read = {0x12345678u, 0u, 0, 0};
    ServingFixture serving = {0u, 0};
    RegistrationSourceConfig cfg = config(&read, &serving);
    const RegistrationBackend backends[] = {
        REGISTRATION_BACKEND_NATIVE,
        REGISTRATION_BACKEND_ROM4_HLE,
        REGISTRATION_BACKEND_ROM6_HLE,
    };

    for (unsigned i = 0u; i < sizeof backends / sizeof backends[0]; ++i) {
        cfg.backend = backends[i];
        cfg.source_epoch = 100u + i;
        RegistrationSample sample = registration_source_sample(&cfg);
        assert(sample.backend == backends[i]);
        assert(sample.source_epoch == 100u + i);
        assert(sample.known == 1u && sample.registered == 0u);
    }
}

int main(void)
{
    test_values_and_address_forwarding();
    test_fail_closed_and_serving_loss();
    test_backend_tags_and_epochs();
    return 0;
}
