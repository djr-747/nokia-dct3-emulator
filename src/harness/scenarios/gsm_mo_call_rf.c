#include "harness/scenarios/gsm_mo_call_adapter.h"

#include <string.h>

#include "gsm/radio/radio_ports.h"

extern int rf_mo_channel_release_admit(GsmBtsState *,
                                       const GsmBtsFacchDl *)
    __attribute__((weak));

int gsm_mo_call_rf_can_admit_channel_release(
    const GsmMoCallP1Adapter *adapter, const CobbaRfP1Event *event,
    uint64_t source_sequence)
{
    if (!adapter || !event || !source_sequence || !adapter->pending.pending ||
        adapter->pending.source_sequence != source_sequence ||
        adapter->pending.provenance != GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE ||
        memcmp(adapter->pending.l2, event->ul.l2,
               sizeof adapter->pending.l2))
        return 0;
    if (!rf_mo_channel_release_admit)
        return 1;
    return adapter->rf && !adapter->rf->bts.release.await_disc &&
           !adapter->rf->bts.release.disc_ack_valid;
}

int gsm_mo_call_rf_admit_channel_release(GsmMoCallP1Adapter *adapter,
                                         const CobbaRfP1Event *event,
                                         uint64_t source_sequence)
{
    GsmBtsFacchDl observed;

    if (!gsm_mo_call_rf_can_admit_channel_release(adapter, event,
                                                  source_sequence))
        return 0;
    /* Keep the optional RF seam's historical behavior for adapter-only
     * consumers: the pure FSM can still be exercised without a BTS ledger. */
    if (!rf_mo_channel_release_admit)
        return 1;
    memset(&observed, 0, sizeof observed);
    observed.delivered = 1u;
    observed.history_valid = 1u;
    observed.source_seq = source_sequence;
    observed.cfg_epoch = event->config_epoch;
    observed.assignment_generation = event->assignment_generation;
    observed.native_config_epoch = event->native_config_epoch;
    observed.block_fn = event->block_fn;
    observed.delivery_fn = event->delivery_fn;
    observed.arfcn = event->arfcn;
    observed.bsic = event->bsic;
    observed.channel_type = event->channel_type;
    observed.tn = event->tn;
    observed.subslot = event->subslot;
    observed.tsc = event->tsc;
    observed.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
    observed.provenance = adapter->pending.provenance;
    memcpy(observed.l2, event->ul.l2, sizeof observed.l2);
    return rf_mo_channel_release_admit(&adapter->rf->bts, &observed);
}
