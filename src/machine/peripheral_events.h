#ifndef DCT3_MACHINE_PERIPHERAL_EVENTS_H
#define DCT3_MACHINE_PERIPHERAL_EVENTS_H

#include <stdbool.h>
#include <stdint.h>

struct Dct3Machine;

/* Querying a wait boundary never delivers an event. */
uint64_t machine_peripheral_deadline(struct Dct3Machine *mach);
void machine_service_peripherals(struct Dct3Machine *mach, bool wwt_due, bool charger_edge);

#endif
