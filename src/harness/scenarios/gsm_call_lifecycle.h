#ifndef GSM_CALL_LIFECYCLE_H
#define GSM_CALL_LIFECYCLE_H

#include "harness/scenarios/gsm_call_adapter.h"

enum {
    GSM_MT_RELEASE_GUARD_NONE = 0,
    GSM_MT_RELEASE_GUARD_QUIET,
    GSM_MT_RELEASE_GUARD_ADMISSION,
    GSM_MT_RELEASE_GUARD_TRANSMIT
};

void gsm_call_lifecycle_sdcch_floor(GsmCallP1Adapter *adapter,
                                   GsmCallPendingFacch *pending);
void gsm_call_lifecycle_uplink(GsmCallP1Adapter *adapter);
int gsm_call_lifecycle_tick(GsmCallP1Adapter *adapter);

int gsm_call_p1_queue_timeout(GsmCallP1Adapter *adapter,
                                GsmCallTimeout timeout);

#endif
