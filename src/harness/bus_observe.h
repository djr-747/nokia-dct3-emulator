#ifndef DCT3_BUS_OBSERVE_H
#define DCT3_BUS_OBSERVE_H

#include "harness/observation.h"

struct Dct3Machine;
void harness_bind_bus(struct Dct3Machine *machine, const ObservationRequest *request);
void harness_mmio_audit_dump(const struct Dct3Machine *machine);

#endif
