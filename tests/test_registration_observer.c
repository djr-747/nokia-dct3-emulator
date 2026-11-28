#include "harness/provenance/registration_observer.h"

#include <assert.h>
#include <stdio.h>

static void test_transition_and_stability(void)
{
    RegistrationObserver o;
    RegistrationBackend b = REGISTRATION_BACKEND_NATIVE;
    registration_observer_reset(&o, b, 7u, 2u);
    registration_observer_step(&o, &(RegistrationSample){b, 7u, 1u, 1u, 1u});
    assert(!registration_observer_is_armed(&o));
    assert(!registration_observer_is_stable(&o));
    registration_observer_step(&o, &(RegistrationSample){b, 7u, 1u, 0u, 0u});
    assert(registration_observer_is_armed(&o));
    registration_observer_step(&o, &(RegistrationSample){b, 7u, 1u, 1u, 1u});
    assert(!registration_observer_is_stable(&o));
    registration_observer_step(&o, &(RegistrationSample){b, 7u, 1u, 1u, 1u});
    assert(registration_observer_is_stable(&o));
}

static void test_unknown_reset_and_source_changes(void)
{
    RegistrationObserver o;
    RegistrationBackend native = REGISTRATION_BACKEND_NATIVE;
    registration_observer_reset(&o, native, 3u, 1u);
    registration_observer_step(&o, &(RegistrationSample){native, 3u, 1u, 0u, 0u});
    registration_observer_step(&o, &(RegistrationSample){native, 3u, 1u, 1u, 1u});
    assert(registration_observer_is_stable(&o));
    registration_observer_step(&o, &(RegistrationSample){native, 3u, 0u, 1u, 1u});
    assert(!registration_observer_is_armed(&o));
    assert(!registration_observer_is_stable(&o));
    registration_observer_step(&o, &(RegistrationSample){native, 4u, 1u, 1u, 1u});
    assert(!registration_observer_is_armed(&o));
    registration_observer_step(&o, &(RegistrationSample){native, 4u, 1u, 0u, 0u});
    registration_observer_step(&o, &(RegistrationSample){native, 4u, 1u, 1u, 1u});
    assert(registration_observer_is_stable(&o));
    registration_observer_reset(&o, native, 5u, 1u);
    assert(!registration_observer_is_armed(&o));
    assert(!registration_observer_is_stable(&o));
}

static void test_serving_loss_and_rearm(void)
{
    RegistrationObserver o;
    RegistrationBackend b = REGISTRATION_BACKEND_ROM4_HLE;
    registration_observer_reset(&o, b, 9u, 2u);
    registration_observer_step(&o, &(RegistrationSample){b, 9u, 1u, 0u, 1u});
    registration_observer_step(&o, &(RegistrationSample){b, 9u, 1u, 1u, 1u});
    registration_observer_step(&o, &(RegistrationSample){b, 9u, 1u, 1u, 1u});
    assert(registration_observer_is_stable(&o));
    registration_observer_step(&o, &(RegistrationSample){b, 9u, 1u, 1u, 0u});
    assert(registration_observer_is_armed(&o));
    assert(!registration_observer_is_stable(&o));
    registration_observer_step(&o, &(RegistrationSample){b, 9u, 1u, 1u, 1u});
    assert(!registration_observer_is_stable(&o));
    registration_observer_step(&o, &(RegistrationSample){b, 9u, 1u, 0u, 0u});
    registration_observer_step(&o, &(RegistrationSample){b, 9u, 1u, 1u, 1u});
    registration_observer_step(&o, &(RegistrationSample){b, 9u, 1u, 1u, 1u});
    assert(registration_observer_is_stable(&o));
}

static void test_backend_tags_and_fail_closed_window(void)
{
    const RegistrationBackend backends[] = {
        REGISTRATION_BACKEND_NATIVE,
        REGISTRATION_BACKEND_ROM4_HLE,
        REGISTRATION_BACKEND_ROM6_HLE
    };
    for (unsigned i = 0; i < sizeof backends / sizeof backends[0]; ++i) {
        RegistrationObserver o;
        RegistrationBackend b = backends[i];
        registration_observer_reset(&o, b, 1u, 0u);
        registration_observer_step(&o, &(RegistrationSample){b, 1u, 1u, 0u, 0u});
        registration_observer_step(&o, &(RegistrationSample){b, 1u, 1u, 1u, 1u});
        assert(registration_observer_is_armed(&o));
        assert(!registration_observer_is_stable(&o));
    }
}

static void test_backend_change(void)
{
    RegistrationObserver o;
    RegistrationBackend native = REGISTRATION_BACKEND_NATIVE;
    RegistrationBackend rom6 = REGISTRATION_BACKEND_ROM6_HLE;
    registration_observer_reset(&o, native, 1u, 1u);
    registration_observer_step(&o, &(RegistrationSample){native, 1u, 1u, 0u, 0u});
    registration_observer_step(&o, &(RegistrationSample){rom6, 1u, 1u, 1u, 1u});
    assert(!registration_observer_is_armed(&o));
    assert(!registration_observer_is_stable(&o));
    registration_observer_step(&o, &(RegistrationSample){rom6, 1u, 1u, 0u, 0u});
    registration_observer_step(&o, &(RegistrationSample){rom6, 1u, 1u, 1u, 1u});
    assert(registration_observer_is_stable(&o));
}

int main(void)
{
    test_transition_and_stability();
    test_unknown_reset_and_source_changes();
    test_serving_loss_and_rearm();
    test_backend_tags_and_fail_closed_window();
    test_backend_change();
    puts("registration observer tests: ok");
    return 0;
}
