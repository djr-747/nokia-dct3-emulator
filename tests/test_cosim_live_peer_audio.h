/* Audio polling cases included after the action fixture helpers. */
static void test_bts_busy_quiet_poll(int network)
{
    GsmLivePeer peer;
    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MT_CALL;
    peer.mt_call.assigned = 1u;
    peer.mt_call.channel_type = 1u;
    peer.mt_call.call.stage = GSM_CALL_AUDIO_LOOP;
    peer.mt_call.mt_call.state = GSM_MT_CALL_COMPLETE;
    peer.mt_call.sacch_stream_on = 1u;
    peer.audio_bound = peer.audio_connected = 1u;
    peer.link_mt_link_owned = network;
    peer.audio_bound_mode = network ? GSM_LIVE_PEER_AUDIO_NET : peer.audio_mode;

    unsigned expected = quiet_poll_ticks;
    int census = getenv("DSP54_PEER_CENSUS") != NULL;
    action_bts->sacch_dl.pub.pending = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    expected += census;
    assert(quiet_poll_ticks == expected);
    action_bts->sacch_dl.pub.pending = 0u;
    action_bts->sacch_dl.pub.air_pending = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    expected += census;
    assert(quiet_poll_ticks == expected);
    if (network) {
        /* A bound NET source is steady even when the configured local
         * source is FISH. Pending network release still owns a poll. */
        peer.link_mt_release_wanted = 1u;
        assert(gsm_live_peer_poll(&peer, 1u) == 0);
        assert(quiet_poll_ticks == ++expected);
        assert(peer.link_mt_release_wanted);
        peer.link_mt_release_wanted = 0u;
    }
    peer.mt_call.t301_deadline_cycle = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(quiet_poll_ticks == ++expected);
    peer.mt_call.t301_deadline_cycle = 0u;
    action_bts->sacch_dl.pub.air_pending = 0u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(quiet_poll_ticks == ++expected);
    action_bts->sacch_dl.pub.air_pending = 1u;
    peer.mt_call.sacch_stream_on = 0u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(quiet_poll_ticks == ++expected);
    assert(!peer.audio_connected);
    action_bts->sacch_dl.pub.air_pending = 0u;
}

static void test_mo_busy_speech_poll(int network)
{
    GsmLivePeer peer;
    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer.link_mo_link_owned = network;
    GsmMoCallP1Adapter *mo = &peer.mo_call;
    mo->call.state = GSM_MO_CALL_ACTIVE;
    mo->active = mo->assigned = mo->traffic_assigned = mo->sacch_stream_on = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(peer.audio_bound && peer.audio_connected);
    assert(peer.audio_bound_mode ==
           (network ? GSM_LIVE_PEER_AUDIO_NET : peer.audio_mode));

    unsigned expected = mo_tick_calls;
    const char *setting = getenv("DSP54_PEER_CENSUS");
    unsigned census = setting && *setting && *setting != '0';
    mo->codec_frame_floor = action_bts->codec_frame.seq;
    action_bts->sacch_dl.pub.pending = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mo_tick_calls == (expected += census));
    action_bts->sacch_dl.pub.pending = 0u;
    action_bts->sacch_dl.pub.air_pending = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mo_tick_calls == (expected += census));

    if (network) {
        mo->link_clear_remote = 1u;
        assert(gsm_live_peer_poll(&peer, 1u) == 0);
        assert(mo_tick_calls == ++expected);
        mo->link_clear_remote = 0u;
    }

    ++action_bts->codec_frame.seq;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mo_tick_calls == ++expected);
    mo->codec_valid = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mo_tick_calls == (expected += census));
    mo->retry_valid = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mo_tick_calls == ++expected);
    mo->retry_valid = 0u;
    mo->pending.pending = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mo_tick_calls == ++expected);
    mo->pending.pending = 0u;
    action_bts->sacch_dl.pub.air_pending = 0u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mo_tick_calls == ++expected);

    action_bts->sacch_dl.pub.pending = 1u;
    mo->sacch_stream_on = 0u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mo_tick_calls == ++expected && !peer.audio_connected);
    action_bts->sacch_dl.pub.pending = 0u;
}
