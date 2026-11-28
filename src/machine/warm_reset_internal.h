#ifndef MACHINE_WARM_RESET_INTERNAL_H
#define MACHINE_WARM_RESET_INTERNAL_H

#include "machine/machine.h"

typedef struct MachineWarmResetCapsule {
    uint8_t i2c_eeprom[sizeof(((Dct3Machine *)0)->mad2.i2c_eeprom)];
    uint8_t i2c_loaded;
    uint8_t i2c_src_file;
    uint8_t i2c_family_pending;
    uint32_t i2c_eeprom_writes;
    SimState sim;
    FlashState flash;
    MachineDiag diag;
    MachineRuntimeIdentity runtime_identity;
    FwAddrs fw;
} MachineWarmResetCapsule;

/* Rebuild the volatile MAD2 envelope and restore this warm-reset capsule.
 * CPU reset/RAM clearing and all preflight validation stay in warm_reset.c. */
void machine_warm_reset_rebuild(Dct3Machine *machine, void *backend,
                                const MachineWarmResetCapsule *capsule);

#endif
