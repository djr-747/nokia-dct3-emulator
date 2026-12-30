/* Two real GUI handsets exposed CONNECT retry waiting behind a held
 * ASSIGNMENT-COMPLETE RR whose delivery the retry gate then swallowed. */
static void test_answer_waits_for_rr_delivery(const GsmMoCallP1Adapter *seed,
                                             int rf_busy)
{
    GsmMoCallP1Adapter a = *seed;
    CobbaRfFacchDlRequest saved_facch = last_facch;
    GsmBtsFacchDl saved_ledger = facch_ledger;
    unsigned saved_queue = queue_count, saved_attempts = facch_queue_attempts;
    GsmMoCallResult rr = a.rr_result;
    CobbaRfP1Event delivery, bad;
    uint64_t seq = a.last_sequence + 1u;
    uint32_t anchor = a.pending.delivery_fn + 30u;

    assert(a.pending.pending && a.rr_result_pending && a.call.answer_hold);
    assert(a.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
           a.call.traffic_link_admitted && !a.retry_valid);
    assert(last_facch.l2[1] == 0x21u && last_facch.l2[2] == 0x01u);
    /* A busy physical slot reproduces the retry deadlock. Even a backend
     * accepting a successor must not overwrite the adapter's pending RR. */
    facch_ledger.pending = (unsigned)rf_busy;
    facch_ledger.air_pending = 0u;

    /* Remote answer overlaps the in-flight RR. No CONNECT can be prepared
     * yet: its sequence must follow that RR's committed bearer admission.
     * The service restores the hold on this clean refusal. */
    assert(gsm_mo_call_p1_set_answer_hold(&a, 0));
    assert(!gsm_mo_call_p1_emit_held_connect(&a, anchor));
    assert(!gsm_mo_call_p1_connect_release_in_flight(&a));
    assert(!a.retry_valid && a.rr_result_pending &&
           !memcmp(&a.pending, &seed->pending, sizeof a.pending) &&
           !memcmp(&a.rr_result, &rr, sizeof rr) &&
           queue_count == saved_queue && facch_queue_attempts == saved_attempts);
    assert(gsm_mo_call_p1_set_answer_hold(&a, 1));

    /* Neither an unrelated BTS cell epoch nor altered bytes can retire
     * this RR. Private native-observer epochs do not gate progression. */
    bad = facch_delivery(seq++, a.assignment_generation, a.config_epoch + 1u,
                         a.native_config_epoch, a.pending.delivery_fn, 0);
    assert(!gsm_mo_call_p1_service_event(&a, &bad) && a.pending.pending);
    bad = facch_delivery(seq++, a.assignment_generation, a.config_epoch,
                         a.native_config_epoch, a.pending.delivery_fn, 0);
    bad.ul.l2[1] ^= 0x20u;
    assert(!gsm_mo_call_p1_service_event(&a, &bad) && a.rr_result_pending);
    delivery = facch_delivery(seq++, a.assignment_generation, a.config_epoch,
                              a.native_config_epoch, a.pending.delivery_fn, 0);
    facch_ledger.pending = facch_ledger.air_pending = 0u;
    assert(gsm_mo_call_p1_service_event(&a, &delivery));
    assert(!a.pending.pending && !a.rr_result_pending && !a.retry_valid &&
           a.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);

    /* A later owner boundary prepares one CONNECT from the updated state.
     * A duplicated old RR delivery cannot complete the new transmission. */
    assert(gsm_mo_call_p1_set_answer_hold(&a, 0));
    assert(gsm_mo_call_p1_emit_held_connect(&a, anchor));
    assert(a.pending.pending && a.pending.kind == PENDING_FACCH_CONNECT &&
           !a.retry_valid && a.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK &&
           queue_count == saved_queue + 1u);
    assert((last_facch.l2[1] & 0xe0u) == 0x20u &&
           last_facch.l2[3] == 0x13u && last_facch.l2[4] == 0x07u);
    delivery.sequence = seq++;
    assert(!gsm_mo_call_p1_service_event(&a, &delivery) &&
           a.pending.pending && !a.connect_delivered);

    last_facch = saved_facch;
    facch_ledger = saved_ledger;
    queue_count = saved_queue;
    facch_queue_attempts = saved_attempts;
    puts("mo-adapter: remote answer waits for genuine held-RR delivery PASS");
}

/* Use the actual promoted target, then compare each CC message type to
 * the equivalent held link on the original channel. */
static void test_held_disconnect_forms(const GsmMoCall *promoted)
{
    GsmMoCall original = *promoted;
    GsmMoCallTarget stale = promoted->target;
    GsmMoCallResult a, b;
    uint8_t frame[GSM_MO_CALL_FRAME_BYTES];
    original.target_stage = GSM_MO_CALL_TARGET_STAGE_NONE;
    ++stale.transaction_seq;
    assert(gsm_mo_call_target_valid(&promoted->target));
    for (unsigned pf = 0; pf <= 1u; ++pf) {
        disconnect_frame(frame, (uint8_t)(0x02u | (pf << 4)));
        for (unsigned type = 0; type <= 255u; ++type) {
            frame[4] = (uint8_t)type;
            int accepted = type == 0x25u || type == 0x65u;
            assert(gsm_mo_call_prepare(&original, frame, &a) == accepted);
            assert(gsm_mo_call_prepare_target_held_uplink(
                promoted, frame, &promoted->target, &b) == accepted);
            assert(!memcmp(&a, &b, sizeof a));
            if (accepted) {
                assert(b.delivery == GSM_MO_CALL_DELIVERY_RELEASE);
                assert(b.outbound[1] == (0x40u | (pf << 4)));
                assert(b.outbound[3] == 0x13u && b.outbound[4] == 0x2du);
                assert(!gsm_mo_call_prepare_target_held_uplink(
                    promoted, frame, &stale, &b));
                assert(b.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER && !b.outbound_valid);
            }
        }
    }
}
