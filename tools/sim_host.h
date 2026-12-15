/* Native trace and SDL share one store and one host-side event cursor. */
#ifndef DCT3_SIM_HOST_H
#define DCT3_SIM_HOST_H
#include "sim_store.h"
#include "machine/machine.h"

typedef struct SimHost {
    SimStore store;
    const char *events;
    long next;
    const char *output;
} SimHost;

int sim_host_start(SimHost *host, Dct3Machine *mach, const char *profile,
                   const char *input, const char *output, const char *events,
                   const char *checkpoint);
int sim_host_change(SimHost *host, Dct3Machine *mach, int load, const char *source);
int sim_host_event(SimHost *host, Dct3Machine *mach, long step);
int sim_host_finish(SimHost *host, const Dct3Machine *mach);
const char *sim_host_error(void);
#endif
