#ifndef DCT3_BOOT_TRACE_REGISTRATION_H
#define DCT3_BOOT_TRACE_REGISTRATION_H

#include "harness/provenance/registration_run.h"
#include "machine/machine.h"

/* Native run state. The radio owner borrows this machine's fields.
 * Both sides of the census read the same post-tick ledger. */
typedef struct BootTraceRegistration {
    RegistrationRun run;
    CobbaRfOwner radio;
    GsmBtsRegistrationLedger ledger;
    const DisplayState *display;
    uint64_t display_writes;
    bool settled;
} BootTraceRegistration;

typedef struct SubscriberRegistration {
    unsigned bts_timeline, bts_locked, bts_cfg_frozen;
    int wait_mask;
    uint64_t master_cycle;
} SubscriberRegistration;

void boot_registration_bind_serving(const char *model, uint32_t address, uint32_t value);
uint8_t boot_registration_expected(void);
uint8_t boot_registration_serving(DCT3Core *core);
SubscriberRegistration boot_registration_subscriber(CobbaRfState *rf);

/* The transition observer already has the firmware address. Only the
 * replay callback needs the binding that takes a core alone. */
static inline uint8_t boot_registration_serving_at(const DCT3Core *core, uint32_t address)
{
    return core->ram[address & DCT3_RAM_MASK];
}

/* Legacy adapter arming callers already have an RF owner. Read the same
 * BTS fact without a ledger snapshot or a process-global verdict cache. */
static inline int gsm_bts_registration_known(const CobbaRfOwner *o)
{
    return o && o->bts &&
           gsm_bts_lu_accept_current(&o->bts->lu_accept, o->bts->epoch);
}

void boot_registration_bind(BootTraceRegistration *reg, DCT3Core *core,
                            Dct3Machine *machine, bool fresh);
void boot_registration_sample(BootTraceRegistration *reg, uint64_t first_step,
                              unsigned steps);

#endif
