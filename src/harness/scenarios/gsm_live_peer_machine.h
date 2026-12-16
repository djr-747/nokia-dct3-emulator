#ifndef GSM_LIVE_PEER_MACHINE_H
#define GSM_LIVE_PEER_MACHINE_H

#include "harness/scenarios/gsm_live_peer.h"
#include "machine/machine.h"

/* Provision the network side of the built-in test subscription. */
void gsm_live_peer_test_auth(GsmBtsRegistrationAuth *auth, const uint8_t challenge[16]);

int gsm_live_peer_configure_machine(GsmLivePeerConfig *config,
                                    GsmLivePeerRadioPort *ports,
                                    Dct3Machine *machine,
                                    char *imsi, size_t imsi_cap,
                                    char *smsc, size_t smsc_cap);

#endif
