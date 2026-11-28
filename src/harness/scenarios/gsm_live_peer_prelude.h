#ifndef MAD2_GSM_LIVE_PEER_PRELUDE_H
#define MAD2_GSM_LIVE_PEER_PRELUDE_H

#include "harness/scenarios/gsm_live_peer.h"

void gsm_live_peer_clear_mo_prelude(GsmLivePeer *peer);
int gsm_live_peer_mo_prelude_has_type(const GsmLivePeer *peer,
                                      CobbaRfP1EventType type);
int gsm_live_peer_mo_prelude_store_assignment(GsmLivePeer *peer,
                                              const CobbaRfP1Event *event);
int gsm_live_peer_mo_prelude_tuple_match(const GsmLivePeer *peer,
                                         const CobbaRfP1Event *event);

#endif
