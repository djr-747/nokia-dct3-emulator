#ifndef DCT3_TEST_GSM_MO_CALL_CSD_H
#define DCT3_TEST_GSM_MO_CALL_CSD_H

/* The 3330 WAP SETUP uses two LAPDm blocks. A lost RR may cause a
 * polled duplicate; the second block must still see one copy of the IE. */
static void test_segmented_csd_setup(void)
{
    uint8_t u[GSM_MO_CALL_FRAME_BYTES];
    GsmMoCallResult result;
    static const uint8_t first[] = {
        0x01, 0x22, 0x53, 0x03, 0x45, 0x04, 0x07, 0xa1,
        0x88, 0x89, 0x21, 0x15, 0x63, 0xa0, 0x5e, 0x03,
        0x81, 0x21, 0xf3, 0x7c, 0x06, 0x88, 0x90,
    };
    static const uint8_t last[] = {
        0x01, 0x24, 0x1d, 0x21, 0x48, 0x40, 0xbb, 0x15, 0x01, 0x01,
    };
    GsmMoCall segmented;
    gsm_mo_call_init(&segmented);
    assert(gsm_mo_call_configure_called_number(&segmented, "123"));
    assert(gsm_mo_call_configure_tch(&segmented, 1u, 5u, 1u));
    service_sabm(u);
    assert(gsm_mo_call_step(&segmented, u, &result));
    assert(gsm_mo_call_prepare_ciphering(&segmented, &result));
    assert(gsm_mo_call_commit(&segmented, &result));
    cm_complete(u);
    assert(gsm_mo_call_step(&segmented, u, &result));

    memcpy(u, first, sizeof first);
    assert(gsm_mo_call_prepare(&segmented, u, &result));
    assert(segmented.setup_len == 0u && segmented.rx_ns == 1u);
    assert(result.outbound[0] == 0x01u && result.outbound[1] == 0x41u);
    assert(gsm_mo_call_commit(&segmented, &result));
    assert(segmented.setup_len == 20u && segmented.rx_ns == 2u);
    u[1] |= 0x10u;
    assert(gsm_mo_call_step(&segmented, u, &result));
    assert(result.outbound[1] == 0x51u && segmented.setup_len == 20u);

    memset(u, GSM_MO_CALL_FILL, sizeof u);
    memcpy(u, last, sizeof last);
    assert(gsm_mo_call_step(&segmented, u, &result));
    assert(segmented.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);
    assert(segmented.setup_len == 0u && segmented.rx_ns == 3u);
    assert(!strcmp(segmented.called_number, "123"));
    assert((result.outbound[1] >> 5) == 3u && result.outbound[4] == 0x02u);
    assert(!memcmp(result.outbound + 5u, first + 5u, 9u));
    assert(gsm_mo_call_build_call_proceeding(&segmented, u));
    assert(!memcmp(u, result.outbound, sizeof u));
    segmented.state = GSM_MO_CALL_WAIT_ALERTING_DWELL;
    assert(gsm_mo_call_build_assignment(&segmented, u));
    assert(u[9] == 0x63u && u[10] == 0x03u);
}

/* Retain the exact bearer in CALL PROCEEDING. Both RLP and transparent
 * 9.6 kbit/s calls use a 12 kbit/s traffic assignment. */
static void test_modem_csd_setup(void)
{
    static const uint8_t setup[] = {
        0x01, 0x22, 0x51, 0x03, 0x45, 0x04, 0x07, 0xa2,
        0x88, 0x81, 0x21, 0x15, 0x63, 0xa6, 0x5e, 0x04,
        0x81, 0x21, 0x43, 0xf5, 0x15, 0x01, 0x01,
    };
    GsmMoCall ready;
    GsmMoCallResult result;
    uint8_t u[GSM_MO_CALL_FRAME_BYTES];

    gsm_mo_call_init(&ready);
    assert(gsm_mo_call_configure_called_number(&ready, "12345"));
    assert(gsm_mo_call_configure_tch(&ready, 1u, 5u, 1u));
    service_sabm(u);
    assert(gsm_mo_call_step(&ready, u, &result));
    assert(gsm_mo_call_prepare_ciphering(&ready, &result));
    assert(gsm_mo_call_commit(&ready, &result));
    cm_complete(u);
    assert(gsm_mo_call_step(&ready, u, &result));

    static const uint8_t transparent[][7] = {
        {0xa2, 0xb8, 0x81, 0x21, 0x15, 0x63, 0x86}, /* +CBST=7,0,0 */
        {0xa1, 0xb8, 0x89, 0x21, 0x15, 0x63, 0x80}, /* +CBST=71,0,0 */
        {0xa3, 0xb8, 0x81, 0x20, 0x15, 0x63, 0x80}, /* +FCLASS=2 */
    };
    for (unsigned i = 0; i < 2 + sizeof transparent / sizeof *transparent; ++i) {
        GsmMoCall call = ready;
        memcpy(u, setup, sizeof setup);
        if (i == 1) u[13] = 0xa8; /* +CBST=0,0,1 */
        if (i >= 2) memcpy(u + 7, transparent[i - 2], sizeof *transparent);
        assert(gsm_mo_call_step(&call, u, &result));
        assert(call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);
        assert(!memcmp(result.outbound + 5, u + 5, 9));
        assert(gsm_mo_call_build_call_proceeding(&call, u));
        assert(!memcmp(u, result.outbound, sizeof u));
        call.state = GSM_MO_CALL_WAIT_ALERTING_DWELL;
        assert(gsm_mo_call_build_assignment(&call, u));
        assert(u[9] == 0x63 && u[10] == 0x03);
    }
    memcpy(u, setup, sizeof setup);
    u[13] = 0x86; /* Transparent V.32 with non-transparent structure. */
    assert(!gsm_mo_call_prepare(&ready, u, &result));
    u[13] = 0xa6;
    u[8] = 0xb8; /* Conversely, RLP with transparent structure. */
    assert(!gsm_mo_call_prepare(&ready, u, &result));
    memcpy(u + 7, transparent[2], sizeof *transparent);
    u[10] = 0x21; /* Group 3 fax requires synchronous access. */
    assert(!gsm_mo_call_prepare(&ready, u, &result));
    memcpy(u, setup, sizeof setup);
    u[11] = 0x14; /* 4.8 kbit/s */
    assert(!gsm_mo_call_prepare(&ready, u, &result));
    u[11] = 0x15;
    u[9] = 0x89; /* Mismatched V.110 adaptation */
    assert(!gsm_mo_call_prepare(&ready, u, &result));
}

#endif
