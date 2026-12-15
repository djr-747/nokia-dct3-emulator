/* Included by test_cosim_live_peer_actions.c for its shared fixtures. */

static void test_snapshot_rejects_pending_mo_prelude(void)
{
    static CosimConsole console;
    GsmLivePeer peer;
    char reason[128];

    memset(&console, 0, sizeof console);
    make_peer(&peer);
    assert(!cosim_console_snapshot_busy(&console, &peer, reason,
                                        sizeof reason));
    peer.mo_prelude_count = 1u;
    assert(cosim_console_snapshot_busy(&console, &peer, reason,
                                       sizeof reason));
    assert(strcmp(reason, "pending MO prelude evidence") == 0);
    peer.mo_prelude[0] = (CobbaRfP1Event){
        .type = COBBA_RF_P1_ASSIGNMENT, .valid = 1u,
        .assignment_valid = 1u, .config_valid = 1u,
        .assignment_generation = 41u, .config_epoch = 7u,
        .arfcn_valid = 1u, .bsic_valid = 1u, .channel_type_valid = 1u,
        .tn_valid = 1u, .subslot_valid = 1u, .tsc_valid = 1u,
        .arfcn = 11u, .bsic = 5u, .channel_type = 8u, .tn = 1u, .tsc = 5u,
    };
    const GsmBtsDisc previous_disc = action_bts->disc;
    const GsmBtsRelease previous_release = action_bts->release;
    const unsigned previous_assignment_valid = action_radio->rx_assignment.valid;
    action_bts->disc = (GsmBtsDisc){
        .assignment_generation = 41u, .cfg_epoch = 7u,
        .delivered = 1u, .history_valid = 1u, .release_ack_source_seq = 45u,
        .arfcn = 11u, .bsic = 5u, .tn = 1u, .tsc = 5u,
    };
    action_bts->release = (GsmBtsRelease){
        .assignment_generation = 41u, .cfg_epoch = 7u,
        .delivered = 1u, .history_valid = 1u,
        .disc_ack_valid = 1u, .disc_ack_source_seq = 45u,
    };
    action_radio->rx_assignment.valid = 1u;
    assert(cosim_console_snapshot_busy(&console, &peer, reason, sizeof reason));
    action_radio->rx_assignment.valid = 0u;
    assert(!cosim_console_snapshot_busy(&console, &peer, reason, sizeof reason));
    action_bts->release.disc_ack_source_seq = 44u;
    assert(cosim_console_snapshot_busy(&console, &peer, reason, sizeof reason));
    action_bts->disc = previous_disc;
    action_bts->release = previous_release;
    action_radio->rx_assignment.valid = previous_assignment_valid;
    peer.mo_prelude_count = 0u;
    assert(!cosim_console_snapshot_busy(&console, &peer, reason,
                                        sizeof reason));
}

static void test_script_mt_clear(void)
{
    GsmLivePeer peer;
    GsmLivePeerScript script;
    char path[128];

    write_script_fixture("10 mt-clear unexpected\n", path, sizeof path);
    assert(!gsm_live_peer_script_load(&script, path));
    unlink(path);
    write_script_fixture("10 mt-clear\n", path, sizeof path);
    assert(gsm_live_peer_script_load(&script, path));
    unlink(path);

    make_peer(&peer);
    network_clear_target = &peer.mt_call;
    network_clear_calls = 0u;
    gsm_live_peer_script_service(&script, &peer, 9u);
    assert(script.next == 0u && network_clear_calls == 0u);
    gsm_live_peer_script_service(&script, &peer, 10u);
    assert(script.next == 0u && network_clear_calls == 0u);

    peer.state = GSM_LIVE_PEER_MT_CALL;
    peer.mt_call.call.stage = GSM_CALL_ALERTING;
    gsm_live_peer_script_service(&script, &peer, 11u);
    assert(script.next == 0u && network_clear_calls == 1u);
    peer.mt_call.call.stage = GSM_CALL_AUDIO_LOOP;
    gsm_live_peer_script_service(&script, &peer, 12u);
    assert(script.next == 1u && network_clear_calls == 2u);
    network_clear_target = NULL;
}

extern int gsm_live_peer_i_loopback_safe_idle(const GsmLivePeer *);

static void test_mt_sms_loopback_bts_idle(void)
{
    GsmLivePeer peer;
    make_peer(&peer);
    *peer.ports.bts_on = 1;
    memset(action_bts, 0, sizeof *action_bts);
    memset(action_radio, 0, sizeof *action_radio);
    memset(&fake_contract, 0, sizeof fake_contract);
    peer.state = GSM_LIVE_PEER_MO_SMS;
    peer.mo_sms.assignment_generation = 41u;
    action_bts->assignment_generation = 42u;
    action_bts->epoch = 17u;

    assert(!gsm_live_peer_i_loopback_safe_idle(&peer));
    action_bts->lu_accept = (GsmBtsLuAccept){
        .delivered = 1, .history_valid = 1, .seq = 1, .source_seq = 3, .cfg_epoch = 16,
    };
    assert(!gsm_live_peer_i_loopback_safe_idle(&peer));
    action_bts->lu_accept.cfg_epoch = 17u;
    assert(gsm_live_peer_i_loopback_safe_idle(&peer));

    action_bts->assignment_generation = 41u;
    assert(!gsm_live_peer_i_loopback_safe_idle(&peer));
    action_bts->assignment_generation = 42u;
    action_bts->sdcch_dl.pub.air_pending = 1u;
    assert(!gsm_live_peer_i_loopback_safe_idle(&peer));
    action_bts->sdcch_dl.pub.air_pending = 0u;
    action_bts->page.pending = 1u;
    assert(!gsm_live_peer_i_loopback_safe_idle(&peer));
    action_bts->page.pending = 0u;
    assert(gsm_live_peer_i_loopback_safe_idle(&peer));
}

static void test_mt_sms_loopback_retry_after_handoff(void)
{
    test_mt_sms_loopback_bts_idle();
    GsmLivePeer peer;

    make_peer(&peer);
    assert(peer.ports.bts_on);
    *peer.ports.bts_on = 1;
    memset(action_bts, 0, sizeof *action_bts);
    memset(action_radio, 0, sizeof *action_radio);
    memset(&fake_contract, 0, sizeof fake_contract);
    memset(&fake_native, 0, sizeof fake_native);
    mt_sms_retry_page_calls = 0u;
    action_bts->frozen = 1u;
    action_bts->cfg.bsic = 5u;

    /* The MO tuple is the only provenance for the handoff: current RF state
     * is already idle when the loopback MT adapter is created. */
    action_bts->assignment_generation = 42u;
    action_radio->native_channel.generation = 52u;
    peer.mo_sms.assignment_generation = 41u;
    peer.mo_sms.native_config_epoch = 51u;
    peer.state = GSM_LIVE_PEER_MO_SMS_LOOPBACK;
    peer.mt_sms.started = 1u;
    peer.mt_sms.page_seen = 1u;
    peer.mt_sms.state = GSM_MT_SMS_ADAPTER_WAIT_RACH;

    fake_native.generation = 52u;
    gsm_live_peer_prepare_mt_sms_loopback_retry(&peer);
    assert(peer.mt_sms.page_retry_armed &&
           peer.mt_sms.page_retry_assignment_generation_floor == 41u &&
           peer.mt_sms.page_retry_native_generation_floor == 0u);

    assert(gsm_live_peer_poll(&peer, 1u) == 1);
    assert(mt_sms_retry_page_calls == 1u &&
           peer.mt_sms.page_retry_count == 1u &&
           peer.mt_sms.state == GSM_MT_SMS_ADAPTER_WAIT_PAGE);
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mt_sms_retry_page_calls == 1u);
}

static void test_idle_peer_follows_current_bts_assignment(void)
{
    GsmLivePeer peer;
    make_peer(&peer);
    GsmBtsState *bts = peer.ports.bts;
    const uint32_t previous_epoch = bts->epoch;
    const uint32_t previous_generation = bts->assignment_generation;
    const uint8_t previous_frozen = bts->frozen;
    bts->frozen = 1u;
    bts->epoch = 8u;
    bts->assignment_generation = 42u;
    peer.active_config_epoch = 7u;
    peer.active_assignment_generation = 41u;

    CobbaRfP1Event assignment = {
        .type = COBBA_RF_P1_ASSIGNMENT, .sequence = 1u, .valid = 1u,
        .assignment_valid = 1u, .config_valid = 1u,
        .assignment_generation = 42u, .config_epoch = 9u,
        .arfcn = 28u, .arfcn_valid = 1u, .bsic = 13u, .bsic_valid = 1u,
        .channel_type = 8u, .channel_type_valid = 1u, .tn = 1u, .tn_valid = 1u,
        .subslot_valid = 1u, .tsc = 5u, .tsc_valid = 1u,
    };
    (void)gsm_live_peer_service_p1(&peer, &assignment);
    assert(peer.active_config_epoch == 7u);

    assignment.sequence++;
    assignment.config_epoch = 8u;
    (void)gsm_live_peer_service_p1(&peer, &assignment);
    assert(peer.config_epoch_floor == 8u && peer.active_config_epoch == 8u);
    assert(peer.active_assignment_generation == 42u);

    assignment.sequence++;
    assignment.config_epoch = 7u;
    (void)gsm_live_peer_service_p1(&peer, &assignment);
    assert(peer.config_epoch_floor == 8u && peer.active_config_epoch == 8u);

    bts->frozen = previous_frozen;
    bts->epoch = previous_epoch;
    bts->assignment_generation = previous_generation;
}
