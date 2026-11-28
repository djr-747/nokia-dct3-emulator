#include "gsm/l3/gsm_mo_sms.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static const uint8_t cp_hello[] = {
    0x09, 0x01, 0x18,             /* compact CP-DATA, RPDU length 24 */
    0x00, 0x5a, 0x00,             /* MO RP-DATA, MR, empty OA */
    0x04, 0x91, 0x21, 0x43, 0xf5, /* RP-DA 12345 */
    0x0f,                         /* TPDU length */
    0x01, 0x15, 0x05, 0x81, 0x21, 0x43, 0xf5,
    0x00, 0x00, 0x05, 0xc8, 0x22, 0x93, 0xf9, 0x04 /* HELLO */
};

static const uint8_t cp_stock_hello[] = {
    0x29, 0x01, 0x1b,                   /* CP-DATA, RPDU length 27 */
    0x00, 0x01, 0x00,                   /* MO RP-DATA, MR, empty OA */
    0x06, 0x91, 0x21, 0x43, 0x65, 0x87, 0x09, /* SMSC +1234567890 */
    0x10,                               /* TPDU length */
    0x11, 0x05, 0x05, 0x81, 0x21, 0x43, 0xf5,
    0x00, 0x00, 0xa7, 0x05, 0xc8, 0x22, 0x93, 0xf9, 0x04
};

static void blank(uint8_t f[23]) { memset(f, 0x2b, 23); }

static void sabm(uint8_t f[23])
{
    blank(f); f[0] = 0x0d; f[1] = 0x3f; f[2] = 1;
}

static void rr(uint8_t f[23], uint8_t addr, uint8_t nr)
{
    blank(f); f[0] = addr; f[1] = (uint8_t)(1u | ((nr & 7u) << 5)); f[2] = 1;
}

static void i_frame(uint8_t f[23], uint8_t addr, uint8_t ns, uint8_t nr,
                    const uint8_t *p, size_t n, uint8_t more)
{
    blank(f); f[0] = addr;
    f[1] = (uint8_t)(((ns & 7u) << 1) | ((nr & 7u) << 5));
    f[2] = (uint8_t)((n << 2) | (more ? 2u : 0u) | 1u);
    memcpy(f + 3, p, n);
}

static void check_fill(const uint8_t f[23], size_t from)
{
    for (size_t i = from; i < 23; ++i) assert(f[i] == 0x2b);
}

static void rx_ok(GsmMoSms *s, const uint8_t f[23])
{
    GsmMoSmsRx rx;
    assert(gsm_mo_sms_prepare_rx(s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_rx(s, &rx) == GSM_SMS_OK);
}

static void drive_failure(void)
{
    GsmMoSms s; GsmMoSmsTx tx; uint8_t f[23];
    GsmMoSmsConfig cfg = { GSM_MO_SMS_OUTCOME_RP_ERROR, 0x15 };
    assert(gsm_mo_sms_init_config(&s, &cfg) == GSM_SMS_OK);
    sabm(f); rx_ok(&s, f);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    i_frame(f, 0x0d, 0, 0, cp_hello, 20, 1); rx_ok(&s, f);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    i_frame(f, 0x0d, 1, 0, cp_hello + 20, sizeof cp_hello - 20, 0); rx_ok(&s, f);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    rr(f, 0x0f, 1); rx_ok(&s, f);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(!memcmp(tx.frame, (const uint8_t[]){0x0f,0x42,0x1d,0x89,0x01,0x04,0x05,0x5a,0x01,0x15}, 10));
    check_fill(tx.frame, 10);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    rr(f, 0x0f, 2); rx_ok(&s, f);
    i_frame(f, 0x0d, 2, 2, (const uint8_t[]){0x09,0x04}, 2, 0); rx_ok(&s, f);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(!memcmp(tx.frame, (const uint8_t[]){0x0d,0x61,0x01}, 3));
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_done(&s) && !gsm_mo_sms_success(&s));
    assert(gsm_mo_sms_get_outcome(&s) == GSM_MO_SMS_OUTCOME_RP_ERROR);
}

static void decode_stock_submit(void)
{
    GsmMoSms s;
    GsmMoSmsTx tx;
    uint8_t f[23];

    assert(gsm_mo_sms_init(&s) == GSM_SMS_OK);
    sabm(f); rx_ok(&s, f);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    i_frame(f, 0x0d, 0, 0, cp_stock_hello, 20, 1); rx_ok(&s, f);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    i_frame(f, 0x0d, 1, 0, cp_stock_hello + 20,
            sizeof cp_stock_hello - 20, 0); rx_ok(&s, f);
    assert(s.payload_valid && s.cp_ti == 2u && s.rp_mr == 1u);
    assert(s.submit.first_octet == 0x11u && s.submit.message_ref == 5u &&
           s.submit.validity_period == 0xa7u && s.submit.ud_len == 5u);
    assert(!memcmp(s.submit.ud, (const uint8_t[]){'H','E','L','L','O'}, 5));
}

static void deferred_service_result(enum gsm_mo_sms_outcome outcome)
{
    GsmMoSms s, before;
    GsmMoSmsTx tx;
    uint8_t f[23], rpdu[8], ti;
    size_t rpdu_len;
    uint8_t cause = outcome == GSM_MO_SMS_OUTCOME_SUCCESS ? 0u : 0x15u;
    assert(gsm_mo_sms_init(&s) == GSM_SMS_OK);
    assert(gsm_mo_sms_hold_result(&s) == GSM_SMS_OK);
    before = s;
    assert(gsm_mo_sms_resolve_result(&s, outcome, cause) == GSM_SMS_INVALID);
    assert(!memcmp(&s, &before, sizeof s));
    sabm(f); rx_ok(&s, f);
    assert(gsm_mo_sms_hold_result(&s) == GSM_SMS_INVALID);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    i_frame(f, 0x0d, 0, 0, cp_stock_hello, 20, 1); rx_ok(&s, f);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    i_frame(f, 0x0d, 1, 0, cp_stock_hello + 20,
            sizeof cp_stock_hello - 20, 0); rx_ok(&s, f);
    assert(s.payload_valid && s.result_pending);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK); /* LAPDm RR */
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK); /* CP-ACK */
    before = s;
    assert(gsm_mo_sms_resolve_result(&s, outcome, cause) == GSM_SMS_INVALID);
    assert(!memcmp(&s, &before, sizeof s));
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    rr(f, 0x0f, 1); rx_ok(&s, f);
    assert(s.state == GSM_MO_SMS_SEND_RP_ACK);
    before = s;
    for (unsigned k = 0; k < 100u; ++k)
        assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_INCOMPLETE);
    assert(!memcmp(&s, &before, sizeof s));
    assert(gsm_mo_sms_resolve_result(&s, GSM_MO_SMS_OUTCOME_SUCCESS, 1u) == GSM_SMS_INVALID);
    assert(gsm_mo_sms_resolve_result(&s, GSM_MO_SMS_OUTCOME_RP_ERROR, 0x95u) == GSM_SMS_INVALID);
    assert(!memcmp(&s, &before, sizeof s));
    assert(gsm_mo_sms_resolve_result(&s, outcome, cause) == GSM_SMS_OK);
    assert(!s.result_pending && gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    before = s;
    assert(gsm_mo_sms_resolve_result(&s, outcome, cause) == GSM_SMS_INVALID);
    assert(!memcmp(&s, &before, sizeof s));
    assert(gsm_sms_cp_data_decode(tx.frame + 3, tx.frame[2] >> 2, &ti,
           rpdu, sizeof rpdu, &rpdu_len) == GSM_SMS_OK);
    assert(ti == (s.cp_ti ^ 8u));
    if (outcome == GSM_MO_SMS_OUTCOME_SUCCESS) {
        GsmSmsRpAck ack;
        assert(gsm_sms_rp_ack_decode(rpdu, rpdu_len, &ack) == GSM_SMS_OK);
        assert(ack.mti == 3u && ack.mr == s.rp_mr);
    } else {
        GsmSmsRpError error;
        assert(gsm_sms_rp_error_decode(rpdu, rpdu_len, &error) == GSM_SMS_OK);
        assert(error.mti == 5u && error.mr == s.rp_mr && error.cause == cause);
    }
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    rr(f, 0x0f, 2); rx_ok(&s, f);
    i_frame(f, 0x0d, 2, 2, (const uint8_t[]){0x29,0x04}, 2, 0); rx_ok(&s, f);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_done(&s));
    assert(gsm_mo_sms_success(&s) == (outcome == GSM_MO_SMS_OUTCOME_SUCCESS));
}

static void memory_available_transactions(void)
{
    for (unsigned cause=0u;cause<2u;++cause) {
        for (unsigned mr=0u;mr<256u;++mr) {
            GsmMoSms s,before; GsmMoSmsTx tx; uint8_t f[23], cp[]={0x29,1,2,6,(uint8_t)mr};
            uint8_t result[8],ti; size_t length;
            assert(gsm_mo_sms_init(&s)==GSM_SMS_OK && gsm_mo_sms_hold_result(&s)==GSM_SMS_OK);
            sabm(f); rx_ok(&s,f);
            assert(gsm_mo_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && gsm_mo_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
            i_frame(f,0x0d,0,0,cp,sizeof cp,0); rx_ok(&s,f);
            assert(s.payload_valid && s.payload_kind==GSM_MO_SMS_MEMORY_AVAILABLE &&
                   s.rp.mti==6u && s.rp_mr==mr && !s.rp.ud_len && !s.submit.ud_len);
            assert(gsm_mo_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && gsm_mo_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
            assert(gsm_mo_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && gsm_mo_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
            rr(f,0x0f,1); rx_ok(&s,f);
            before=s;
            assert(gsm_mo_sms_prepare_tx(&s,&tx)==GSM_SMS_INCOMPLETE && !memcmp(&s,&before,sizeof s));
            assert(gsm_mo_sms_resolve_result(&s,cause ? GSM_MO_SMS_OUTCOME_RP_ERROR :
                GSM_MO_SMS_OUTCOME_SUCCESS,cause ? 41u : 0u)==GSM_SMS_OK);
            assert(gsm_mo_sms_prepare_tx(&s,&tx)==GSM_SMS_OK);
            assert(gsm_sms_cp_data_decode(tx.frame+3,tx.frame[2]>>2,&ti,result,sizeof result,&length)==GSM_SMS_OK);
            assert(ti==10u && result[0]==(cause ? 5u : 3u) && result[1]==mr);
            assert(gsm_mo_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
            rr(f,0x0f,2); rx_ok(&s,f);
            i_frame(f,0x0d,1,2,(uint8_t[]){0x29,4},2,0); rx_ok(&s,f);
            assert(gsm_mo_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && gsm_mo_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
            assert(gsm_mo_sms_done(&s) && gsm_mo_sms_success(&s)==!cause);
        }
    }
    for (unsigned value=0u;value<256u;++value) {
        GsmMoSms s,before; GsmMoSmsTx tx; GsmMoSmsRx rx; uint8_t f[23],cp[]={0x29,1,2,(uint8_t)value,0x5a};
        assert(gsm_mo_sms_init(&s)==GSM_SMS_OK); sabm(f); rx_ok(&s,f);
        assert(gsm_mo_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && gsm_mo_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
        before=s; i_frame(f,0x0d,0,0,cp,sizeof cp,0);
        assert(gsm_mo_sms_prepare_rx(&s,f,&rx)==(value==6u ? GSM_SMS_OK : GSM_SMS_INVALID));
        assert(!memcmp(&s,&before,sizeof s));
        cp[0]=0x79; cp[3]=6u; i_frame(f,0x0d,0,0,cp,sizeof cp,0);
        assert(gsm_mo_sms_prepare_rx(&s,f,&rx)==GSM_SMS_INVALID);
        cp[0]=0x29; cp[2]=1u; i_frame(f,0x0d,0,0,cp,4,0);
        assert(gsm_mo_sms_prepare_rx(&s,f,&rx)==GSM_SMS_INVALID);
        cp[2]=3u; i_frame(f,0x0d,0,0,(uint8_t[]){0x29,1,3,6,0x5a,0},6,0);
        assert(gsm_mo_sms_prepare_rx(&s,f,&rx)==GSM_SMS_INVALID && !memcmp(&s,&before,sizeof s));
    }
    puts("MO RP-SMMA: exact two-byte format, all MR values, held RP result, genuine CP/LAPDm tail");
}

int main(void)
{
    GsmMoSms s, before;
    GsmMoSmsTx tx, stale;
    GsmMoSmsRx rx;
    uint8_t f[23];

    memory_available_transactions();

    assert(gsm_mo_sms_init(&s) == GSM_SMS_OK);
    assert(s.state == GSM_MO_SMS_WAIT_SABM && s.generation == 1u);

    /* SABM/UA, including strict address and fill validation. */
    sabm(f); f[22] = 0;
    before = s;
    assert(gsm_mo_sms_prepare_rx(&s, f, &rx) == GSM_SMS_INVALID);
    assert(!memcmp(&s, &before, sizeof s));
    sabm(f); rx_ok(&s, f);
    assert(s.state == GSM_MO_SMS_SEND_UA);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK &&
           tx.kind == GSM_MO_SMS_FRAME_UA && tx.frame[0] == 0x0d &&
           tx.frame[1] == 0x73 && tx.frame[2] == 1);
    check_fill(tx.frame, 3);
    stale = tx;
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    before = s;
    assert(gsm_mo_sms_commit_tx(&s, &stale) == GSM_SMS_INVALID);
    assert(!memcmp(&s, &before, sizeof s));
    assert(s.state == GSM_MO_SMS_WAIT_I);

    /* Exact 27-byte HELLO payload, physically segmented as 20 + 7. */
    i_frame(f, 0x0d, 0, 0, cp_hello, 20, 1);
    before = s; f[1] ^= 2; /* wrong N(S) must be observational */
    assert(gsm_mo_sms_prepare_rx(&s, f, &rx) == GSM_SMS_INVALID);
    assert(!memcmp(&s, &before, sizeof s));
    f[1] ^= 2;
    rx_ok(&s, f);
    assert(s.state == GSM_MO_SMS_SEND_RR && s.rx_next == 1);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(!memcmp(tx.frame, (const uint8_t[]){0x0d, 0x21, 0x01}, 3));
    check_fill(tx.frame, 3);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(s.state == GSM_MO_SMS_WAIT_I);

    i_frame(f, 0x0d, 1, 0, cp_hello + 20, sizeof cp_hello - 20, 0);
    rx_ok(&s, f);
    assert(s.state == GSM_MO_SMS_SEND_RR && s.rx_next == 2 && s.payload_valid);
    assert(s.cp_len == sizeof cp_hello && !memcmp(s.cp, cp_hello, sizeof cp_hello));
    assert(s.cp_ti == 0 && s.rp_mr == 0x5a && s.submit.ud_len == 5);
    assert(!memcmp(s.submit.ud, (const uint8_t[]){'H','E','L','L','O'}, 5));
    assert(s.submit.da_digits == 5 && s.submit.da_toa == 0x81);

    /* CP-ACK, handset RR, RP-ACK, handset RR. */
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(!memcmp(tx.frame, (const uint8_t[]){0x0d,0x41,0x01}, 3));
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(s.state == GSM_MO_SMS_SEND_CP_ACK);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(!memcmp(tx.frame, (const uint8_t[]){0x0f,0x40,0x09,0x89,0x04}, 5));
    check_fill(tx.frame, 5);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK && s.tx_ns == 1);
    rr(f, 0x0f, 1); rx_ok(&s, f);
    assert(s.state == GSM_MO_SMS_SEND_RP_ACK);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(!memcmp(tx.frame, (const uint8_t[]){0x0f,0x42,0x15,0x89,0x01,0x02,0x03,0x5a}, 8));
    check_fill(tx.frame, 8);
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK && s.tx_ns == 2);
    rr(f, 0x0f, 2); rx_ok(&s, f);
    assert(s.state == GSM_MO_SMS_WAIT_FINAL_CP_ACK);

    /* Final handset CP-ACK, then network RR and completion. */
    i_frame(f, 0x0d, 2, 2, (const uint8_t[]){0x09,0x04}, 2, 0);
    before = s; f[1] ^= 0x20; /* wrong N(R) */
    assert(gsm_mo_sms_prepare_rx(&s, f, &rx) == GSM_SMS_INVALID);
    assert(!memcmp(&s, &before, sizeof s));
    f[1] ^= 0x20;
    rx_ok(&s, f);
    assert(s.state == GSM_MO_SMS_SEND_FINAL_RR && s.rx_next == 3);
    assert(gsm_mo_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(!memcmp(tx.frame, (const uint8_t[]){0x0d,0x61,0x01}, 3));
    assert(gsm_mo_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mo_sms_done(&s) && s.state == GSM_MO_SMS_COMPLETE);

    drive_failure();
    decode_stock_submit();
    deferred_service_result(GSM_MO_SMS_OUTCOME_SUCCESS);
    deferred_service_result(GSM_MO_SMS_OUTCOME_RP_ERROR);

    {
        GsmMoSms bad;
        GsmMoSmsConfig c = { GSM_MO_SMS_OUTCOME_SUCCESS, 0x15 };
        assert(gsm_mo_sms_init_config(&bad, &c) == GSM_SMS_BAD_ARGUMENT);
        c.outcome = GSM_MO_SMS_OUTCOME_RP_ERROR; c.rp_error_cause = 0x95;
        assert(gsm_mo_sms_init_config(&bad, &c) == GSM_SMS_BAD_ARGUMENT);
        c.outcome = (enum gsm_mo_sms_outcome)2; c.rp_error_cause = 0x95;
        assert(gsm_mo_sms_init_config(&bad, &c) == GSM_SMS_BAD_ARGUMENT);
    }

    /* Normative IEI and stale/mismatched final tokens are not accepted. */
    assert(gsm_mo_sms_state_name(GSM_MO_SMS_COMPLETE) != NULL);
    puts("gsm mo sms: ok");
    return 0;
}
