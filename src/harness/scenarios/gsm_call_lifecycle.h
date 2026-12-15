#ifndef GSM_CALL_LIFECYCLE_H
#define GSM_CALL_LIFECYCLE_H

#include "harness/scenarios/gsm_call_adapter.h"

static inline unsigned gsm_call_release_phase(const GsmCallP1Adapter *a)
{
    if (a->call.stage != GSM_CALL_IDLE) return GSM_MT_RELEASE_GUARD_NONE;
    switch (a->mt_call.state) {
    case GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE:
        return GSM_MT_RELEASE_GUARD_ADMISSION;
    case GSM_MT_CALL_WAIT_CHANNEL_RELEASE:
        return a->channel_release.pending ? GSM_MT_RELEASE_GUARD_TRANSMIT
                                         : GSM_MT_RELEASE_GUARD_QUIET;
    case GSM_MT_CALL_WAIT_UA_DELIVERY:
        return GSM_MT_RELEASE_GUARD_QUIET;
    default:
        return GSM_MT_RELEASE_GUARD_NONE;
    }
}

static inline unsigned gsm_call_cc_phase(const GsmCallP1Adapter *a)
{
    switch (a->mt_call.state) {
    case GSM_MT_CALL_WAIT_NETWORK_RELEASE: return 2u;
    case GSM_MT_CALL_WAIT_RELEASE_COMPLETE: return 3u;
    default: return 0u;
    }
}

/* A connected-mode control exchange waits on an air interface event.
 * The next ordinary poll still owns every timer edge, including retries.
 * A phase change or a rewound clock must first arm the timer normally. */
#define GSM_MT_CC_GUARD_CYCLES (UINT64_C(30) * 13000000u)
#define GSM_MT_RELEASE_GUARD_CYCLES (UINT64_C(5) * 13000000u)

static inline uint64_t gsm_call_facch_wait_until(const GsmCallP1Adapter *a, uint64_t now)
{
    uint64_t start, period;
    if (a->call.stage == GSM_CALL_ACCEPT_WAIT && a->mt_call.state == GSM_MT_CALL_COMPLETE &&
        a->connect_ack.pending && !a->cc_guard_phase && !a->release_guard_phase)
        return UINT64_MAX;
    if (a->call.stage == GSM_CALL_RELEASE &&
        a->mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
        a->cc_guard_phase == gsm_call_cc_phase(a) && !a->release_guard_phase) {
        start = a->cc_guard_since_cycle;
        period = GSM_MT_CC_GUARD_CYCLES;
    } else if (a->call.stage == GSM_CALL_IDLE && !a->cc_guard_phase &&
               (a->mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE ||
                a->mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY)) {
        if (a->release_guard_phase != gsm_call_release_phase(a))
            return 0;
        start = a->release_guard_since_cycle;
        period = GSM_MT_RELEASE_GUARD_CYCLES;
    } else {
        return 0;
    }
    return start <= now && start <= UINT64_MAX - period && now - start < period
        ? start + period : 0;
}

void gsm_call_lifecycle_sdcch_floor(GsmCallP1Adapter *adapter,
                                   GsmCallPendingFacch *pending);
void gsm_call_lifecycle_uplink(GsmCallP1Adapter *adapter);
int gsm_call_lifecycle_tick(GsmCallP1Adapter *adapter);

int gsm_call_p1_queue_timeout(GsmCallP1Adapter *adapter,
                                GsmCallTimeout timeout);

#endif
