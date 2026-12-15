/* Emergency SAPI-0 admission and speech SETUP contracts. */

static void test_emergency_setup(void)
{
    GsmMoCall call;
    GsmMoCallResult result;
    uint8_t frame[GSM_MO_CALL_FRAME_BYTES];

    gsm_mo_call_init(&call);
    service_sabm(frame);
    frame[5] = 0x02u;
    assert(!gsm_mo_call_prepare(&call, frame, &result));
    call.emergency = 1u;
    assert(gsm_mo_call_step(&call, frame, &result));
    assert(result.outbound[5] == 0x02u);
    assert(gsm_mo_call_prepare_ciphering(&call, &result));
    assert(gsm_mo_call_commit(&call, &result));
    cm_complete(frame);
    assert(gsm_mo_call_step(&call, frame, &result));
    assert(call.state == GSM_MO_CALL_WAIT_SETUP);

    setup_12345(frame, 0x03u);
    assert(!gsm_mo_call_prepare(&call, frame, &result));
    frame[4] = 0x4eu;
    assert(!gsm_mo_call_prepare(&call, frame, &result)); /* Number is not an emergency SETUP IE. */

    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x22u;
    frame[2] = 0x15u;
    frame[3] = 0x03u;
    frame[4] = 0x4eu;
    frame[5] = 0x04u;
    frame[6] = 0x01u;
    frame[7] = 0x60u;
    assert(gsm_mo_call_prepare(&call, frame, &result));
    frame[7] = 0x61u; /* Circuit data does not qualify as emergency speech. */
    assert(!gsm_mo_call_prepare(&call, frame, &result));

    frame[2] = 0x09u;
    memset(frame + 5u, GSM_MO_CALL_FILL, sizeof frame - 5u);
    assert(gsm_mo_call_step(&call, frame, &result));
    assert(call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
           call.cc_mobile_ti_pd == 0x03u && !result.called_number_valid &&
           !call.called_number[0] && !call.csd_bearer[0]);
}
