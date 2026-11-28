/* Native-observer invariance: identical P1 inputs drive identical call
 * progression and identical scheduled transmissions whether private
 * observation is absent, enabled, delayed or malformed.  Native
 * observers may retain diagnostic evidence only (cursor/seen flags,
 * asserted per flavor below); the scheduled air frames, queue depth,
 * protocol state and retry bookkeeping must match bit-for-bit. */
typedef struct {
    int state;
    unsigned sabm_fn, ua_fn;
    unsigned retry_valid, retry_kind;
    unsigned pend, pend_kind;
    uint32_t pend_fn;
    unsigned queued;
    CobbaRfSdcchDlRequest sdcch;
} MoObserverInvarianceSnap;

static void mo_invariance_drive(GsmMoCallP1Adapter *a, unsigned flavor,
                               MoObserverInvarianceSnap *snap)
{
    CobbaRfP1Event e;
    NativeD2mReport n;
    uint8_t l2[GSM_MO_CALL_FRAME_BYTES];
    uint32_t expected;
    unsigned seq = 1;

    memset(&sdcch_ledger, 0, sizeof sdcch_ledger);
    memset(&facch_ledger, 0, sizeof facch_ledger);
    memset(&sacch_ledger, 0, sizeof sacch_ledger);
    memset(&native_state, 0, sizeof native_state);
    memset(&assignment_state, 0, sizeof assignment_state);
    memset(&codec_ledger, 0, sizeof codec_ledger);
    memset(&last_sdcch, 0, sizeof last_sdcch);
    memset(&last_facch, 0, sizeof last_facch);
    queue_ok = 1;
    queue_count = 0;
    baseline_count = 0;
    target_promote_calls = 0u;
    mo_disc_gate_calls = 0u;
    a->rf = &g_test_rf_state;
    gsm_mo_call_p1_init(a, 650);
    assert(gsm_mo_call_p1_arm(a) == 1);

    /* Flavor point 1: observer input before any P1 evidence. */
    switch (flavor) {
    case 0:
        /* Absent: no observer contact at all. */
        break;
    case 1:
        /* Enabled: an RR-payload report (no candidate) then the true
         * native UA, retained for the later P1 join. */
        n = native_ua(1, 7755, 7, 11, 13, 8, 0);
        memset(n.body + 10u, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
        n.body[10] = 0x03u;
        n.body[11] = 0x03u;
        n.body[12] = 0x01u;
        assert(gsm_mo_call_p1_service_native(a, &n) == 0);
        n = native_ua(2, 7755, 7, 11, 13, 8, 0);
        assert(gsm_mo_call_p1_service_native(a, &n) == 1);
        break;
    case 2:
        /* Delayed: the true UA arrives once up front; its late duplicate
         * is refused at point 2 below. */
        n = native_ua(2, 7755, 7, 11, 13, 8, 0);
        assert(gsm_mo_call_p1_service_native(a, &n) == 1);
        break;
    case 3:
    default:
        /* Malformed: neither traffic nor signalling body.  The cursor
         * advances past it, nothing is retained. */
        n = native_ua(1, 7755, 7, 11, 13, 8, 0);
        n.body[0] = 0x00u;
        assert(gsm_mo_call_p1_service_native(a, &n) == 0);
        break;
    }

    /* Identical P1 evidence in every flavor. */
    e = base(COBBA_RF_P1_RACH, seq++);
    e.decoded = 1;
    e.block_fn = 7000;
    assert(gsm_mo_call_p1_service_event(a, &e));
    e = base(COBBA_RF_P1_AGCH, seq++);
    e.decoded = 0;
    assert(gsm_mo_call_p1_service_event(a, &e));
    e = base(COBBA_RF_P1_ASSIGNMENT, seq++);
    tuple(&e, 7, 11, 13, 8);
    assert(gsm_mo_call_p1_service_event(a, &e));
    sabm_l2(l2);
    e = ul_event(seq++, 7, 11, 13, 8, 27862, GSM_UL_LAPDM_SABM, l2);
    assert(gsm_mo_call_p1_service_event(a, &e));
    assert(gsm_ua_next_sdcch8_block(27862, &expected) && expected == 27897);
    e = base(COBBA_RF_P1_UA, seq++);
    tuple(&e, 7, 11, 13, 8);
    e.block_fn = expected;
    queue_ok = 0;
    assert(gsm_mo_call_p1_service_event(a, &e));
    queue_ok = 1;
    e = base(COBBA_RF_P1_PAGE, seq++);
    e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(a, &e) == 0);

    /* Flavor point 2: the delayed duplicate lands after the join. */
    if (flavor == 2) {
        n = native_ua(2, 7755, 7, 11, 13, 8, 0);
        assert(gsm_mo_call_p1_service_native(a, &n) == 0);
    }

    /* Through the ringing action exactly as the owner would drive it:
     * deliver the cipher command, complete the cipher handshake, admit
     * SETUP, hold the automatic ALERTING, and release the withheld
     * ALERTING on a fresh anchor — identically in every flavor. */
    deliver_sdcch(1);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(a, &e) == 0 &&
           a->call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE &&
           !a->pending.pending);
    cm_complete(l2);
    e = ul_event(seq++, 7, 11, 13, 8, 7790, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(a, &e));
    deliver_sdcch(2);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(a, &e) == 0 &&
           a->call.state == GSM_MO_CALL_WAIT_SETUP && !a->pending.pending);
    setup_12345(l2);
    e = ul_event(seq++, 7, 11, 13, 8, 7830, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(a, &e));
    assert(a->call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
           a->pending.pending);
    deliver_sdcch(3);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(a, &e) == 0 &&
           a->call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
           !a->pending.pending);
    assert(gsm_mo_call_p1_set_answer_hold(a, 1) == 1);
    {
        unsigned nq = queue_count;
        assert(gsm_mo_call_p1_emit_held_alerting(a, 7900u) == 1);
        /* The queued ALERTING stays pending for its delivery marker,
         * exactly like every other SDCCH response. */
        assert(a->call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL &&
               a->pending.pending &&
               a->pending.kind == PENDING_SDCCH_ALERTING &&
               queue_count == nq + 1u);
    }

    /* Diagnostic-only retention differs per flavor by construction. */
    switch (flavor) {
    case 0:
        assert(a->native_last_sequence == 0 && !a->native_ua_seen);
        break;
    case 1:
    case 2:
        assert(a->native_last_sequence == 2 && a->native_ua_seen &&
               !a->native_ua_pending);
        break;
    default:
        assert(a->native_last_sequence == 1 && !a->native_ua_seen);
        break;
    }

    memset(snap, 0, sizeof *snap);
    snap->state = (int)a->call.state;
    snap->sabm_fn = a->sabm_block_fn;
    snap->ua_fn = a->bts_ua_block_fn;
    snap->retry_valid = a->retry_valid ? 1u : 0u;
    snap->retry_kind = a->retry_kind;
    snap->pend = a->pending.pending ? 1u : 0u;
    snap->pend_kind = a->pending.kind;
    snap->pend_fn = a->pending.block_fn;
    snap->queued = queue_count;
    snap->sdcch = last_sdcch;
}

static void test_native_observer_invariance(void)
{
    GsmMoCallP1Adapter a;
    MoObserverInvarianceSnap snap[4];
    unsigned f;

    for (f = 0u; f < 4u; f++)
        mo_invariance_drive(&a, f, &snap[f]);
    for (f = 1u; f < 4u; f++)
        assert(!memcmp(&snap[f], &snap[0], sizeof snap[0]));
    /* The scheduled bearers are identical in every flavor: the cipher
     * command, the RR acknowledgement, the PROCEEDING acknowledgement,
     * then the held ALERTING release (still pending its delivery
     * marker) on its own SDCCH opportunity with the same bytes. */
    assert(snap[0].queued == 4u);
    assert(snap[0].pend == 1u &&
           snap[0].pend_kind == PENDING_SDCCH_ALERTING);
    {
        uint32_t abl;
        assert(gsm_ua_next_sdcch8_block(7900u, &abl));
        assert(snap[0].sdcch.block_fn == abl &&
               snap[0].sdcch.l2[3] == 0x13u &&
               snap[0].sdcch.l2[4] == 0x01u);
    }
    puts("mo-adapter: native observer invariance (absent/enabled/delayed/malformed) PASS");
}
