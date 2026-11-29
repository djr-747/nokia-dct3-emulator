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

#endif
