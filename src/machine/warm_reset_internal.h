#ifndef MACHINE_WARM_RESET_INTERNAL_H
#define MACHINE_WARM_RESET_INTERNAL_H

#include "machine/machine.h"

typedef struct MachineWarmResetCapsule {
    MachineExternalEepromState eeprom;
    SimState sim;
#ifdef DCT3_NME3
    Rte2hjRetained handset;
    bool retain_cell;
#endif
    FlashState flash;
    MachineDiag diag;
    MachineRuntimeIdentity runtime_identity;
    FwAddrs fw;
} MachineWarmResetCapsule;

/* Rebuild the volatile MAD2 envelope and restore this warm-reset capsule.
 * CPU reset/RAM clearing and all preflight validation stay in warm_reset.c. */
void machine_warm_reset_rebuild(Dct3Machine *machine, void *backend,
                                const MachineWarmResetCapsule *capsule);

#if DCT3_HAS_C54X
void machine_bind_cobba_serial(Dct3Machine *mach);
#endif
#endif
