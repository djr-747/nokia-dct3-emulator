#ifndef GSM_LIVE_PEER_SS_H
#define GSM_LIVE_PEER_SS_H

#include "gsm/l3/gsm_ss.h"

#define GSM_LIVE_PEER_IMSI_MAX 15u

/* A local cell may meet several cards during one run. Index the
 * service by subscriber, never by terminal or by reader. */
typedef struct {
    char imsi[GSM_LIVE_PEER_IMSI_MAX + 1u];
    GsmSsSubscriber settings;
} GsmLiveSubscription;

typedef struct {
    GsmLiveSubscription entries[8];
    unsigned completed;
    uint8_t operation, service, error;
} GsmLiveServices;

struct GsmLivePeer;
const GsmSsSubscriber *gsm_live_peer_subscription(const struct GsmLivePeer *peer);

#endif
