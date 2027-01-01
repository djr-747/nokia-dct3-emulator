/* Native trace and SDL share a store per reader and one event cursor. */
#ifndef DCT3_SIM_HOST_H
#define DCT3_SIM_HOST_H
#include "sim_store.h"
#include "machine/machine.h"

typedef struct SimHost {
    SimStore store;
#ifdef DCT3_NME3
    SimStore handset_store;
    const char *handset_output;
#endif
    const char *events;
    long next;
    const char *output;
} SimHost;

typedef struct SimHostSlot {
    SimStore *store;
    const SimCard *card;
    uint64_t insert_cyc, apdus;
    bool present, physical;
} SimHostSlot;

SimHostSlot sim_host_slot(SimHost *host, const Dct3Machine *m, bool handset);
int sim_host_present(Dct3Machine *mach, bool handset, bool present);
int sim_host_write(SimHost *host, const Dct3Machine *m, bool handset, const char *path);
int sim_host_change_reader(SimHost *host, Dct3Machine *mach, bool handset,
                           int load, const char *source);

int sim_host_start(SimHost *host, Dct3Machine *mach, const char *profile,
                   const char *input, const char *output, const char *events,
                   const char *checkpoint);
#ifdef DCT3_NME3
typedef struct SimHandsetConfig {
    const char *profile, *input, *output;
    /* Provisioning applies exclusively to a freshly created virtual card. */
    const char *pin_enabled, *pin, *puk;
} SimHandsetConfig;

int sim_host_handset_start(SimHost *host, Dct3Machine *mach,
                           const SimHandsetConfig *config, const char *checkpoint);
#endif
int sim_host_change(SimHost *host, Dct3Machine *mach, int load, const char *source);
int sim_host_event(SimHost *host, Dct3Machine *mach, long step);
int sim_host_finish(SimHost *host, const Dct3Machine *mach);
const char *sim_host_error(void);
#endif
