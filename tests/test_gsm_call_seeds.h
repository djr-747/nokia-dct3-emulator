static void seed_sdcch_setup(GsmCallP1Adapter *a)
{
    a->provisioned = 1u;
    a->assigned = 1u;
    a->setup_queued = 1u;
    a->call.stage = GSM_CALL_ALERTING;
    a->mt_call.state = GSM_MT_CALL_WAIT_ALERTING;
    a->mt_call.tx_ns = 0u;
    a->mt_call.rx_ns = 1u;
    a->mt_call.tch_valid = 0u;
    a->mt_call.tch_arfcn = 1u;
    a->mt_call.tch_tn = 1u;
    a->mt_call.tch_tsc = 5u;
    a->mt_call.traffic_link_admitted = 0u;
    a->assignment_generation = 8u;
    a->config_epoch = 11u;
    a->native_config_epoch = 14u;
    a->assignment_valid = a->config_valid =
        a->native_config_valid = 1u;
    a->arfcn = 1u;
    a->bsic = 5u;
    a->channel_type = 8u;
    a->tn = 1u;
    a->subslot = 0u;
    a->tsc = 5u;
    a->arfcn_valid = a->bsic_valid =
        a->channel_type_valid = 1u;
    a->tn_valid = a->subslot_valid = a->tsc_valid = 1u;
    /* No traffic assignment yet: the SDCCH phase owns the link.  Scrub
     * any TCH assignment a previous test installed. */
    if (a->rf) {
        memset(&a->rf->radio.rx_assignment, 0,
               sizeof a->rf->radio.rx_assignment);
        a->rf->radio.rx_assignment.valid = 1u;
        a->rf->radio.rx_assignment.channel_type = 8u;
    }
}

/* Answered traffic resting on TCH: the COMPLETE/AUDIO_LOOP counterpart
 * of seed_unanswered_traffic for the network-clear entry. */
static void seed_active_traffic(GsmCallP1Adapter *a, uint32_t anchor_fn,
                                uint64_t anchor_seq)
{
    a->provisioned = 1u;
    a->assigned = 1u;
    a->setup_queued = 1u;
    a->call.stage = GSM_CALL_AUDIO_LOOP;
    a->mt_call.state = GSM_MT_CALL_COMPLETE;
    /* Sequence seeding matches the canned handset frames below (and the
     * T301 test): the originated DISCONNECT bumps tx_ns to 1, which the
     * canned RELEASE (ns=1, nr=1) answers. */
    a->mt_call.tx_ns = 0u;
    a->mt_call.rx_ns = 1u;
    a->mt_call.tch_valid = 1u;
    a->mt_call.tch_arfcn = 1u;
    a->mt_call.tch_tn = 1u;
    a->mt_call.tch_tsc = 5u;
    a->mt_call.traffic_link_admitted = 1u;
    a->assignment_generation = 8u;
    a->config_epoch = 11u;
    a->native_config_epoch = 14u;
    a->assignment_valid = a->config_valid =
        a->native_config_valid = 1u;
    a->arfcn = 1u;
    a->bsic = 5u;
    a->channel_type = 1u;
    a->tn = 1u;
    a->subslot = 0u;
    a->tsc = 5u;
    a->arfcn_valid = a->bsic_valid =
        a->channel_type_valid = 1u;
    a->tn_valid = a->subslot_valid = a->tsc_valid = 1u;
    a->sacch_anchor_block_fn = anchor_fn;
    a->sacch_anchor_source_seq = anchor_seq;
    set_live_tch_assignment(8u);
}

static void seed_unanswered_traffic(GsmCallP1Adapter *a, uint32_t anchor_fn,
                                     uint64_t anchor_seq)
{
    a->provisioned = 1u;
    a->assigned = 1u;
    a->setup_queued = 1u;
    a->call.stage = GSM_CALL_ALERTING;
    a->mt_call.state = GSM_MT_CALL_WAIT_CONNECT;
    a->mt_call.tx_ns = 0u;
    a->mt_call.rx_ns = 1u;
    a->mt_call.tch_valid = 1u;
    a->mt_call.tch_arfcn = 1u;
    a->mt_call.tch_tn = 1u;
    a->mt_call.tch_tsc = 5u;
    a->mt_call.traffic_link_admitted = 1u;
    a->assignment_generation = 8u;
    a->config_epoch = 11u;
    a->native_config_epoch = 14u;
    a->assignment_valid = a->config_valid =
        a->native_config_valid = 1u;
    a->arfcn = 1u;
    a->bsic = 5u;
    a->channel_type = 1u;
    a->tn = 1u;
    a->subslot = 0u;
    a->tsc = 5u;
    a->arfcn_valid = a->bsic_valid =
        a->channel_type_valid = 1u;
    a->tn_valid = a->subslot_valid = a->tsc_valid = 1u;
    a->sacch_anchor_block_fn = anchor_fn;
    a->sacch_anchor_source_seq = anchor_seq;
    set_live_tch_assignment(8u);
}
