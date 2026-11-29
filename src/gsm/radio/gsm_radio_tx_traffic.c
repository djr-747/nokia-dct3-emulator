/* Assemble physical SACCH and FACCH diagonals from committed TX lanes. */

#include <string.h>

#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/radio.h"

CobbaRfTxLogicalBlock *rf_tx_traffic_collect_block(CobbaRadio *radio,
    uint16_t ready_mask, unsigned *lane, int short_facch_pass)
{
    CobbaRfTxLogicalBlock *block;
    unsigned stream;
    unsigned limit;

    if (!lane)
        return NULL;
    if (ready_mask == 0x0600u) {
        stream = COBBA_RF_TX_TRAFFIC_SACCH;
        limit = COBBA_RF_TX_LANES;
    } else if (ready_mask == 0x0400u || ready_mask == 0x0200u) {
        stream = COBBA_RF_TX_TRAFFIC_FACCH;
        limit = COBBA_RF_TX_FACCH_BURSTS;
    } else {
        return NULL;
    }
    block = &radio->traffic.collect[stream];

    if (!block->valid) {
        const CobbaRfTxLogicalBlock *sacch =
            &radio->traffic.collect[COBBA_RF_TX_TRAFFIC_SACCH];
        /* The ROM6 data producer can start both diagonals from one
         * P39 arm. A confirmed short H_u commit can share that arm with
         * the SACCH it started, once per FACCH generation. */
        int share_sacch_arm = short_facch_pass && ready_mask == 0x0400u &&
            !radio->traffic.pending_valid && sacch->valid &&
            sacch->generation == radio->lanes.generation &&
            sacch->config_epoch == radio->lanes.config_epoch &&
            block->generation != sacch->generation;
        /* H_l is necessarily the second half of an already active FACCH
         * diagonal.  A first SACCH or H_u edge binds the newest unmatched
         * complete P39 transaction to that physical stream. */
        if (ready_mask == 0x0200u ||
            (!radio->traffic.pending_valid && !share_sacch_arm))
            return NULL;
        memset(block, 0, sizeof *block);
        block->generation = share_sacch_arm ? sacch->generation :
                            radio->traffic.pending_generation;
        block->config_epoch = share_sacch_arm ? sacch->config_epoch :
                              radio->traffic.pending_config_epoch;
        block->valid = 1u;
        radio->traffic.pending_valid = 0u;
    }

    if (!block->generation || !block->config_epoch ||
        block->next_lane >= limit)
        return NULL;
    if ((stream == COBBA_RF_TX_TRAFFIC_FACCH &&
         ((block->next_lane < COBBA_RF_TX_LANES &&
           ready_mask != 0x0400u) ||
          (block->next_lane >= COBBA_RF_TX_LANES &&
           ready_mask != 0x0200u))) ||
        (stream == COBBA_RF_TX_TRAFFIC_SACCH && ready_mask != 0x0600u))
        return NULL;

    *lane = block->next_lane;
    return block;
}

/* A both-stolen traffic burst is normally SACCH.  The one distinct physical
 * case is a live FACCH diagonal already awaiting H_l while a newer complete
 * P39 transaction awaits H_u: that burst carries one half of each FACCH.
 * An already-active SACCH block wins first, preserving sparse SACCH/F
 * interleaving between ordinary FACCH halves. */
int rf_tx_traffic_collect_overlap(CobbaRadio *radio,
                                         CobbaRfTxLogicalBlock **predecessor,
                                         unsigned *predecessor_lane,
                                         unsigned *generation_delta)
{
    CobbaRfTxLogicalBlock *facch =
        &radio->traffic.collect[COBBA_RF_TX_TRAFFIC_FACCH];
    CobbaRfTxLogicalBlock *sacch =
        &radio->traffic.collect[COBBA_RF_TX_TRAFFIC_SACCH];
    CobbaRfTxLogicalBlock *successor = &radio->facch_overlap_collect;
    uint64_t delta;

    if (!predecessor || !predecessor_lane || !generation_delta ||
        sacch->valid ||
        /* A completed SACCH context owns the next 0x0600 cadence.  Do not
         * reinterpret that first both-stolen burst as FACCH overlap merely
         * because an older FACCH is waiting at H_l lane four. */
        (!sacch->valid && sacch->generation && sacch->next_lane ==
             COBBA_RF_TX_LANES) ||
        !facch->valid || facch->next_lane < 4u ||
        facch->next_lane >= COBBA_RF_TX_FACCH_BURSTS)
        return 0;
    if (!successor->valid) {
        if (!radio->traffic.pending_valid ||
            radio->traffic.pending_config_epoch != facch->config_epoch ||
            radio->traffic.pending_generation <= facch->generation)
            return 0;
        delta = radio->traffic.pending_generation - facch->generation;
        if (!delta || delta > COBBA_RF_TX_PHASE_DELTA_MASK)
            return -1;
        memset(successor, 0, sizeof *successor);
        successor->generation = radio->traffic.pending_generation;
        successor->config_epoch = radio->traffic.pending_config_epoch;
        successor->valid = 1u;
        radio->traffic.pending_valid = 0u;
    }
    if (successor->config_epoch != facch->config_epoch ||
        successor->generation <= facch->generation ||
        successor->next_lane >= 4u ||
        facch->next_lane != successor->next_lane + 4u)
        return -1;
    delta = successor->generation - facch->generation;
    if (!delta || delta > COBBA_RF_TX_PHASE_DELTA_MASK)
        return -1;
    *predecessor = facch;
    *predecessor_lane = facch->next_lane;
    *generation_delta = (unsigned)delta;
    return 1;
}

/* A newer P39 transaction followed by a fresh H_u edge is an explicit
 * physical FACCH boundary.  NSE-1 uses it during release to abandon an
 * incomplete supervisory RR block and transmit DISC immediately.  The
 * superseded half-block is not decoded or completed by host policy. */
int rf_tx_traffic_collect_supersede(CobbaRfTxTrafficControl *traffic,
                                           CobbaRfTxLogicalBlock *overlap_collect,
                                           CobbaRfTxLogicalBlock **block,
                                           unsigned *lane)
{
    CobbaRfTxLogicalBlock *facch =
        &traffic->collect[COBBA_RF_TX_TRAFFIC_FACCH];

    if (!block || !lane || !facch->valid ||
        !traffic->pending_valid ||
        traffic->pending_config_epoch != facch->config_epoch ||
        traffic->pending_generation <= facch->generation)
        return 0;
    memset(facch, 0, sizeof *facch);
    facch->generation = traffic->pending_generation;
    facch->config_epoch = traffic->pending_config_epoch;
    facch->valid = 1u;
    traffic->pending_valid = 0u;
    memset(overlap_collect, 0,
           sizeof *overlap_collect);
    *block = facch;
    *lane = 0u;
    return 1;
}

void rf_tx_traffic_collect_commit(CobbaRfTxLogicalBlock *block,
                                         unsigned limit)
{
    if (!block || !block->valid)
        return;
    block->next_lane++;
    if (block->next_lane >= limit)
        block->valid = 0u;
}
