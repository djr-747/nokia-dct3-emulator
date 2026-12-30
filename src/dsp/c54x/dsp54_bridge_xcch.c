/* Transfer complete DSP control-channel blocks to the radio queue.
 * The first store fixes the timing. A failed publication leaves the
 * producer intact so its block can be retried. */
#include "dsp54_bridge_xcch.h"
#include "gsm/radio/radio_owner.h"
#include "gsm/radio/radio_api.h"

static Dsp54CodedXcchTxStamp sample_time(CobbaRfOwner *owner)
{
    CobbaRfTxCandidateStamp t = {0};
    if (owner->radio) (void)cobba_rf_coded_xcch_stamp(owner, &t);
    return (Dsp54CodedXcchTxStamp){
        .host_cycle = t.host_cycle, .local_qs = t.local_qs,
        .local_frame = t.local_frame, .local_pos = t.local_pos,
        .air_origin_qs = t.air_origin_qs, .air_origin_valid = t.air_origin_valid,
        .valid = t.valid,
    };
}

static CobbaRfTxCandidateStamp block_time(const Dsp54CodedXcchTxStamp *t)
{
    return (CobbaRfTxCandidateStamp){
        .host_cycle = t->host_cycle, .local_qs = t->local_qs,
        .local_frame = t->local_frame, .local_pos = t->local_pos,
        .air_origin_qs = t->air_origin_qs, .air_origin_valid = t->air_origin_valid,
        .valid = t->valid,
    };
}

static unsigned assignment_issue(CobbaRfOwner *owner, GsmBtsRxAssignment *a)
{
    if (!owner->radio) return COBBA_RF_TX_CODED_DROP_OWNER;
    if (cobba_rf_bts_rx_assignment_state(owner, a) <= 0)
        return COBBA_RF_TX_CODED_DROP_ASSIGNMENT_INVALID;
    return cobba_rf_coded_assignment_issue(a);
}

static void publish_block(Dsp54CodedXcchTxState *tx, CobbaRfOwner *owner)
{
    GsmBtsRxAssignment a = {0};
    const CobbaRfTxCandidateStamp stamp = block_time(&tx->stamp);
    uint8_t lanes[DSP54_CODED_XCCH_TX_LANES][DSP54_CODED_XCCH_TX_LANE_BITS];
    uint32_t generation = 0;
    Dsp54CodedXcchTxStatus peek = DSP54_CODED_XCCH_TX_INVALID;
    unsigned reason = assignment_issue(owner, &a);
    if (!reason) {
        peek = dsp54_coded_xcch_tx_peek_lanes(tx, lanes, &generation);
        if (peek != DSP54_CODED_XCCH_TX_CONSUMED)
            reason = COBBA_RF_TX_CODED_DROP_LANES_NOT_READY;
        else if (!stamp.valid)
            reason = COBBA_RF_TX_CODED_DROP_STAMP;
        else if (!stamp.air_origin_valid)
            reason = COBBA_RF_TX_CODED_DROP_AIR_ORIGIN;
    }
    if (reason) {
        cobba_rf_reject_coded_block(owner, &a, &stamp, generation,
                                    COBBA_RF_TX_CODED_DROP_CANDIDATE, reason, peek);
        return;
    }

    if (!cobba_rf_tx_lanes_publish_coded_xcch_stamped(
            owner, lanes, generation, a.generation, a.config_epoch,
            a.native_config_epoch, &stamp))
        return;
    if (dsp54_coded_xcch_tx_commit_lanes(tx) != DSP54_CODED_XCCH_TX_CONSUMED)
        cobba_rf_reject_coded_block(owner, &a, &stamp, generation,
                                    COBBA_RF_TX_CODED_DROP_POST_PUBLISH_COMMIT,
                                    COBBA_RF_TX_CODED_DROP_POST_PUBLISH_COMMIT_FAILURE, peek);
}

void dsp54_xcch_store(Dsp54CodedXcchTxState *tx, CobbaRfOwner *owner,
                      uint16_t addr, uint16_t word, bool defer_to_burst)
{
    const Dsp54CodedXcchTxStamp stamp = sample_time(owner);
    if (dsp54_coded_xcch_tx_data_write_stamped(tx, addr, word, &stamp) !=
        DSP54_CODED_XCCH_TX_READY)
        return;
    /* For shared lanes in this mode the later per-burst store owns TX. */
    if (defer_to_burst)
        dsp54_coded_xcch_tx_cancel_pending(tx);
    else
        publish_block(tx, owner);
}
