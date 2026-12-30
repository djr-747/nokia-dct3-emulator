#ifndef TEST_COBBA_UA_REGISTRATION_H
#define TEST_COBBA_UA_REGISTRATION_H

/* The registration seam is a raw copy of the BTS-owned lifecycle facts.  It
 * must expose incomplete and completed protocol records, preserve the cell
 * generation boundary, and never initialize or advance RF while observing. */
static void test_registration_ledger_snapshot(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRegistrationLedger ledger;
    GsmBtsConfig before_cell;
    GsmBtsLuAccept before_lu;
    GsmBtsRelease before_release;
    GsmBtsDisc before_disc;
    GsmBtsRxAssignment before_assignment;
    uint32_t before_epoch;
    uint64_t before_cycle;
    uint64_t before_qs;
    uint64_t before_emit_qs;
    uint32_t before_phase_qs;
    CobbaRfOwner owner;

    cobba_rf_state_init(&g_test_rf_state);
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner, &cfg);
    g_test_rf_state.bts_on = 1;
    g_test_rf_state.bts_locked = 1;
    g_test_rf_state.bts_emit_qs = 0x1234u;
    g_test_rf_state.bts_phase_qs = 17u;
    g_test_rf_state.bts.clock.cycle = 0x5678u;
    g_test_rf_state.bts.clock.qs = 0x9ABCu;
    g_test_rf_state.radio.rx_assignment.generation = 7u;
    g_test_rf_state.radio.rx_assignment.config_epoch =
        g_test_rf_state.bts.epoch;
    g_test_rf_state.radio.rx_assignment.native_config_epoch = 11u;
    g_test_rf_state.radio.rx_assignment.valid = 0u;
    g_test_rf_state.radio.rx_assignment.locked = 0u;
    g_test_rf_state.radio.rx_assignment.config_frozen = 0u;
    g_test_rf_state.radio.rx_assignment.channel_type = 1u;
    g_test_rf_state.radio.rx_assignment.tn = 1u;
    g_test_rf_state.radio.rx_assignment.subslot = 0u;
    g_test_rf_state.radio.rx_assignment.tsc = 5u;
    g_test_rf_state.radio.rx_assignment.arfcn = 23u;
    g_test_rf_state.radio.rx_assignment.bsic = cfg.bsic;
    g_test_rf_state.radio.rx_assignment.source_seq = 17u;
    g_test_rf_state.radio.rx_assignment.transaction_seq = 19u;
    g_test_rf_state.radio.rx_assignment.block_fn = 101u;
    g_test_rf_state.radio.rx_assignment.delivery_fn = 104u;

    cobba_rf_registration_ledger(&owner, &ledger);
    assert(ledger.config_epoch == g_test_rf_state.bts.epoch);
    assert(ledger.cell.lac == cfg.lac && ledger.cell.bsic == cfg.bsic);
    assert(ledger.bts_timeline == 1u && ledger.bts_locked == 1u);
    assert(ledger.bts_cfg_frozen == 1u);
    assert(ledger.assignment.generation == 7u &&
           ledger.assignment.config_epoch == g_test_rf_state.bts.epoch &&
           ledger.assignment.native_config_epoch == 11u);
    assert(!ledger.assignment.valid && !ledger.assignment.locked &&
           !ledger.assignment.config_frozen);
    assert(ledger.assignment.channel_type == 1u &&
           ledger.assignment.tn == 1u && ledger.assignment.subslot == 0u &&
           ledger.assignment.tsc == 5u && ledger.assignment.arfcn == 23u &&
           ledger.assignment.bsic == cfg.bsic);
    assert(ledger.assignment.source_seq == 17u &&
           ledger.assignment.transaction_seq == 19u &&
           ledger.assignment.block_fn == 101u &&
           ledger.assignment.delivery_fn == 104u);
    assert(ledger.master_cycle == 0x5678u && ledger.master_qs == 0x9ABCu);
    assert(ledger.emitted_qs == 0x1234u && ledger.bts_phase_qs == 17u);
    assert(ledger.lu_accept.delivered == 0u);
    assert(ledger.release.ack_valid == 0u);
    assert(ledger.disc.delivered == 0u);
    assert(cobba_rf_registration_matches(&owner, &ledger));
    ledger.master_cycle++;
    ledger.master_qs++;
    ledger.emitted_qs++;
    ledger.bts_phase_qs++;
    assert(cobba_rf_registration_matches(&owner, &ledger));
    ledger.disc.deferred_teardown_seq++;
    assert(!cobba_rf_registration_matches(&owner, &ledger));
    ledger.disc.deferred_teardown_seq--;
    ledger.disc.delivered = 1u;
    assert(!cobba_rf_registration_matches(&owner, &ledger));
    ledger.disc.delivered = 0u;
    ledger.release.ack_valid = 1u;
    assert(!cobba_rf_registration_matches(&owner, &ledger));
    ledger.release.ack_valid = 0u;
    ledger.cell.cid++;
    assert(!cobba_rf_registration_matches(&owner, &ledger));
    ledger.cell.cid--;
    ledger.bts_locked = 0u;
    assert(!cobba_rf_registration_matches(&owner, &ledger));
    ledger.bts_locked = 1u;
    assert(cobba_rf_registration_matches(&owner, &ledger));

    g_test_rf_state.radio.rx_assignment.valid = 1u;
    g_test_rf_state.radio.rx_assignment.locked = 1u;
    g_test_rf_state.radio.rx_assignment.config_frozen = 1u;
    assert(!cobba_rf_registration_matches(&owner, &ledger));
    cobba_rf_registration_ledger(&owner, &ledger);
    assert(ledger.assignment.valid && ledger.assignment.locked &&
           ledger.assignment.config_frozen);

    /* Incomplete LU is copied as-is; the API does not collapse it into a
     * registration verdict. */
    g_test_rf_state.bts.lu_accept.pending = 1u;
    g_test_rf_state.bts.lu_accept.cfg_epoch = g_test_rf_state.bts.epoch;
    assert(!cobba_rf_registration_matches(&owner, &ledger));
    cobba_rf_registration_ledger(&owner, &ledger);
    assert(ledger.lu_accept.pending == 1u);
    assert(ledger.lu_accept.delivered == 0u);

    /* Completed LU, handset RR ACK/release, RR Release ACK, and DISC are
     * independently observable in their owning ledgers. */
    g_test_rf_state.bts.lu_accept.pending = 0u;
    g_test_rf_state.bts.lu_accept.history_valid = 1u;
    g_test_rf_state.bts.lu_accept.delivered = 1u;
    g_test_rf_state.bts.lu_accept.seq = 3u;
    g_test_rf_state.bts.lu_accept.source_seq = 4u;
    g_test_rf_state.bts.release.ack_valid = 1u;
    g_test_rf_state.bts.release.delivered = 1u;
    g_test_rf_state.bts.release.history_valid = 1u;
    g_test_rf_state.bts.release.ack_source_seq = 5u;
    g_test_rf_state.bts.release.disc_ack_valid = 1u;
    g_test_rf_state.bts.release.await_disc = GSM_BTS_RELEASE_DISC_GATE_RR;
    g_test_rf_state.bts.disc.delivered = 1u;
    g_test_rf_state.bts.disc.history_valid = 1u;
    g_test_rf_state.bts.disc.release_ack_source_seq = 6u;
    cobba_rf_registration_ledger(&owner, &ledger);
    assert(ledger.lu_accept.delivered == 1u &&
           ledger.lu_accept.history_valid == 1u &&
           ledger.lu_accept.seq == 3u && ledger.lu_accept.source_seq == 4u);
    assert(ledger.release.ack_valid == 1u && ledger.release.delivered == 1u &&
           ledger.release.history_valid == 1u &&
           ledger.release.ack_source_seq == 5u &&
           ledger.release.disc_ack_valid == 1u &&
           ledger.release.await_disc == GSM_BTS_RELEASE_DISC_GATE_RR);
    assert(ledger.disc.delivered == 1u && ledger.disc.history_valid == 1u &&
           ledger.disc.release_ack_source_seq == 6u);

    /* Copy purity: taking the typed snapshot cannot alter any producer-owned
     * state, clocks, or generation values. */
    before_cell = g_test_rf_state.bts.cfg;
    before_lu = g_test_rf_state.bts.lu_accept;
    before_release = g_test_rf_state.bts.release;
    before_disc = g_test_rf_state.bts.disc;
    before_assignment = g_test_rf_state.radio.rx_assignment;
    before_epoch = g_test_rf_state.bts.epoch;
    before_cycle = g_test_rf_state.bts.clock.cycle;
    before_qs = g_test_rf_state.bts.clock.qs;
    before_emit_qs = g_test_rf_state.bts_emit_qs;
    before_phase_qs = g_test_rf_state.bts_phase_qs;
    cobba_rf_registration_ledger(&owner, &ledger);
    assert(!memcmp(&before_cell, &g_test_rf_state.bts.cfg,
                   sizeof before_cell));
    assert(!memcmp(&before_lu, &g_test_rf_state.bts.lu_accept,
                   sizeof before_lu));
    assert(!memcmp(&before_release, &g_test_rf_state.bts.release,
                   sizeof before_release));
    assert(!memcmp(&before_disc, &g_test_rf_state.bts.disc,
                   sizeof before_disc));
    assert(!memcmp(&before_assignment, &g_test_rf_state.radio.rx_assignment,
                   sizeof before_assignment));
    assert(before_epoch == g_test_rf_state.bts.epoch &&
           before_cycle == g_test_rf_state.bts.clock.cycle &&
           before_qs == g_test_rf_state.bts.clock.qs &&
           before_emit_qs == g_test_rf_state.bts_emit_qs &&
           before_phase_qs == g_test_rf_state.bts_phase_qs);

    /* Reset invalidation preserves a current-epoch delivered LU, but a stale
     * epoch is cleared; the observer reports those raw post-reset facts. */
    g_test_rf_state.bts.lu_accept.pending = 1u;
    g_test_rf_state.bts.lu_accept.air_pending = 1u;
    g_test_rf_state.bts.lu_accept.wave_valid = 1u;
    rf_ua_invalidate(&g_test_rf_state.bts, &g_test_rf_state.radio,
                     &g_test_rf_state.observer, 1u);
    cobba_rf_registration_ledger(&owner, &ledger);
    assert(ledger.lu_accept.delivered == 1u &&
           ledger.lu_accept.history_valid == 1u &&
           ledger.lu_accept.pending == 0u &&
           ledger.lu_accept.air_pending == 0u);
    g_test_rf_state.bts.lu_accept.pending = 1u;
    g_test_rf_state.bts.lu_accept.cfg_epoch = g_test_rf_state.bts.epoch + 1u;
    rf_ua_invalidate(&g_test_rf_state.bts, &g_test_rf_state.radio,
                     &g_test_rf_state.observer, 1u);
    cobba_rf_registration_ledger(&owner, &ledger);
    assert(ledger.lu_accept.delivered == 0u &&
           ledger.lu_accept.history_valid == 0u);
    cobba_rf_state_init(&g_test_rf_state);

    /* An idle retune discards the transmit waves and retains the linked
     * completion records. A mismatched acknowledgement cannot survive. */
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner, &cfg);
    GsmBtsState *bts = &g_test_rf_state.bts;
    CobbaRadio *radio = &g_test_rf_state.radio;
    bts->lu_accept = (GsmBtsLuAccept){
        .delivered = 1u, .history_valid = 1u, .cfg_epoch = bts->epoch,
        .assignment_generation = 7u, .seq = 1u, .source_seq = 4u,
    };
    bts->release = (GsmBtsRelease){
        .delivered = 1u, .history_valid = 1u, .wave_valid = 1u,
        .ack_valid = 1u, .disc_ack_valid = 1u, .cfg_epoch = bts->epoch,
        .assignment_generation = 7u, .seq = 1u,
        .source_seq = 5u, .ack_source_seq = 5u, .disc_ack_source_seq = 6u,
    };
    bts->disc = (GsmBtsDisc){
        .delivered = 1u, .history_valid = 1u, .wave_valid = 1u,
        .cfg_epoch = bts->epoch, .assignment_generation = 7u,
        .seq = 1u, .source_seq = 7u, .release_ack_source_seq = 6u,
    };
    radio->release_history_valid = radio->disc_history_valid = 1u;

    cobba_rf_reset_acquisition(&owner);
    assert(bts->release.delivered && bts->disc.delivered);
    assert(bts->release.disc_ack_source_seq == bts->disc.release_ack_source_seq);
    assert(!radio->rx_assignment.valid);
    assert(!radio->release_history_valid && !radio->disc_history_valid);
    assert(!bts->release.wave_valid && !bts->disc.wave_valid);

    bts->disc.release_ack_source_seq++;
    cobba_rf_reset_acquisition(&owner);
    assert(!bts->release.delivered && !bts->disc.delivered);
    cobba_rf_state_init(&g_test_rf_state);
}

#endif
