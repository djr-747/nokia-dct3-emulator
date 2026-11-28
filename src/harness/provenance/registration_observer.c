#include "harness/provenance/registration_observer.h"

#include <string.h>

static void registration_observer_clear(RegistrationObserver *observer)
{
    observer->armed = 0u;
    observer->stable_count = 0u;
    observer->stable = 0u;
}

static int registration_backend_valid(RegistrationBackend backend)
{
    return backend >= REGISTRATION_BACKEND_NATIVE &&
           backend <= REGISTRATION_BACKEND_ROM6_HLE;
}

void registration_observer_reset(RegistrationObserver *observer,
                                 RegistrationBackend backend,
                                 uint64_t source_epoch,
                                 unsigned stable_needed)
{
    if (!observer)
        return;
    memset(observer, 0, sizeof *observer);
    observer->backend = backend;
    observer->source_epoch = source_epoch;
    observer->stable_needed = stable_needed;
}

void registration_observer_step(RegistrationObserver *observer,
                                const RegistrationSample *sample)
{
    if (!observer || !sample)
        return;

    if (!registration_backend_valid(sample->backend)) {
        registration_observer_clear(observer);
        return;
    }

    if (sample->backend != observer->backend ||
        sample->source_epoch != observer->source_epoch) {
        observer->backend = sample->backend;
        observer->source_epoch = sample->source_epoch;
        registration_observer_clear(observer);
        return;
    }

    if (!sample->known) {
        registration_observer_clear(observer);
        return;
    }

    if (!sample->registered) {
        /* This is the only arm edge. A known/current serving loss is not a
         * new baseline, but it does not discard the existing one. */
        observer->armed = 1u;
        observer->stable_count = 0u;
        observer->stable = 0u;
        return;
    }

    if (!observer->armed || !sample->serving_valid) {
        observer->stable_count = 0u;
        observer->stable = 0u;
        return;
    }

    if (observer->stable_count < observer->stable_needed)
        ++observer->stable_count;
    observer->stable = observer->stable_needed > 0u &&
                       observer->stable_count >= observer->stable_needed;
}

int registration_observer_is_armed(const RegistrationObserver *observer)
{
    return observer && observer->armed != 0u;
}

int registration_observer_is_stable(const RegistrationObserver *observer)
{
    return observer && observer->stable != 0u;
}
