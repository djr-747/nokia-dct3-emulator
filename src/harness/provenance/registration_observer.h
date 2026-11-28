#ifndef DCT3_REGISTRATION_OBSERVER_H
#define DCT3_REGISTRATION_OBSERVER_H

#include <stdint.h>

/* Backend provenance is part of the observation contract: the same
 * registered bit has different producers in native firmware and HLE. */
typedef enum RegistrationBackend {
    REGISTRATION_BACKEND_NATIVE = 1,
    REGISTRATION_BACKEND_ROM4_HLE = 2,
    REGISTRATION_BACKEND_ROM6_HLE = 3
} RegistrationBackend;

typedef struct RegistrationSample {
    RegistrationBackend backend;
    uint64_t source_epoch;
    uint8_t known;
    uint8_t registered;
    uint8_t serving_valid;
} RegistrationSample;

typedef struct RegistrationObserver {
    RegistrationBackend backend;
    uint64_t source_epoch;
    unsigned stable_needed;
    unsigned stable_count;
    uint8_t armed;
    uint8_t stable;
} RegistrationObserver;

/* Reset also selects the source identity and the required consecutive-sample
 * window. A zero stable_needed value is retained but can never become stable. */
void registration_observer_reset(RegistrationObserver *observer,
                                 RegistrationBackend backend,
                                 uint64_t source_epoch,
                                 unsigned stable_needed);

/* Consume one current sample. The first known non-registered sample arms the
 * observer; registered samples cannot arm it themselves. */
void registration_observer_step(RegistrationObserver *observer,
                                const RegistrationSample *sample);

int registration_observer_is_armed(const RegistrationObserver *observer);
int registration_observer_is_stable(const RegistrationObserver *observer);

#endif
