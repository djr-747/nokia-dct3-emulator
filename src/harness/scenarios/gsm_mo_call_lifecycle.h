#ifndef GSM_MO_CALL_LIFECYCLE_H
#define GSM_MO_CALL_LIFECYCLE_H

#include "harness/scenarios/gsm_mo_call_adapter.h"

enum {
    GSM_MO_RELEASE_GUARD_NONE = 0,
    GSM_MO_RELEASE_GUARD_QUIET,
    GSM_MO_RELEASE_GUARD_ADMISSION,
    GSM_MO_RELEASE_GUARD_TRANSMIT
};

/* Called only after the adapter validates a current-tuple uplink and its
 * non-mutating L3 prepare. A rejected or stale block cannot delay release. */
void gsm_mo_call_lifecycle_uplink(GsmMoCallP1Adapter *adapter);
int gsm_mo_call_lifecycle_tick(GsmMoCallP1Adapter *adapter);
bool gsm_mo_call_lifecycle_quiet_through(const GsmMoCallP1Adapter *adapter,
                                         uint64_t through);

int gsm_mo_call_p1_queue_timeout(GsmMoCallP1Adapter *adapter,
                                GsmCallTimeout timeout);

#endif
