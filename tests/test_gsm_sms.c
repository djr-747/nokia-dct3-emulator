#include "gsm/l3/gsm_sms.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_gsm7(void)
{
    static const uint8_t septets[] = { 0x48, 0x65, 0x6c, 0x6c, 0x6f };
    uint8_t packed[16], unpacked[8];
    size_t n;

    assert(gsm_sms_gsm7_pack(septets, sizeof septets, packed,
                             sizeof packed, &n) == GSM_SMS_OK);
    assert(n == 5u);
    assert(gsm_sms_gsm7_unpack(packed, n, sizeof septets, unpacked,
                               sizeof unpacked) == GSM_SMS_OK);
    assert(!memcmp(unpacked, septets, sizeof septets));
    assert(gsm_sms_gsm7_unpack(packed, n - 1u, sizeof septets, unpacked,
                               sizeof unpacked) == GSM_SMS_TRUNCATED);
    assert(gsm_sms_gsm7_unpack(packed, n + 1u, sizeof septets, unpacked,
                               sizeof unpacked) == GSM_SMS_INVALID);
    packed[0] = 0;
    assert(gsm_sms_gsm7_pack((const uint8_t[]){ 0x80 }, 1, packed,
                             sizeof packed, &n) == GSM_SMS_INVALID);
}

static void test_cp(void)
{
    static const uint8_t rpdu[] = { 0x01, 0x22, 0x00, 0x00, 0x00 };
    uint8_t wire[32], decoded[32], ti;
    size_t n, decoded_n;

    assert(gsm_sms_cp_data_encode(6, rpdu, sizeof rpdu, wire, sizeof wire,
                                  &n) == GSM_SMS_OK);
    assert(n == 8u && wire[0] == 0x69 && wire[1] == 1 &&
           wire[2] == sizeof rpdu);
    assert(!memcmp(wire, (const uint8_t[]){ 0x69, 0x01, 0x05,
                                            0x01, 0x22, 0x00, 0x00, 0x00 },
                   n));
    assert(gsm_sms_cp_data_encode_ex(6, rpdu, sizeof rpdu, 1u, wire,
                                     sizeof wire, &n) == GSM_SMS_OK);
    assert(n == 9u && !memcmp(wire, (const uint8_t[]){
               0x69, 0x01, 0x01, 0x05, 0x01, 0x22, 0x00, 0x00, 0x00
           }, n));
    assert(gsm_sms_cp_data_encode_ex(6, rpdu, sizeof rpdu, 2u, wire,
                                     sizeof wire, &n) == GSM_SMS_INVALID);
    /* The legacy wrapper remains byte-for-byte compact for the native peer. */
    assert(gsm_sms_cp_data_encode(6, rpdu, sizeof rpdu, wire, sizeof wire,
                                  &n) == GSM_SMS_OK && n == 8u &&
           wire[2] == sizeof rpdu);
    assert(gsm_sms_cp_data_decode(wire, n, &ti, decoded, sizeof decoded,
                                  &decoded_n) == GSM_SMS_OK);
    assert(ti == 6 && decoded_n == sizeof rpdu && !memcmp(decoded, rpdu,
                                                            sizeof rpdu));
    assert(gsm_sms_cp_data_decode(wire, n - 1u, &ti, decoded, sizeof decoded,
                                  &decoded_n) == GSM_SMS_TRUNCATED);
    wire[n - 1u] = 0;
    assert(gsm_sms_cp_data_decode(wire, n, &ti, decoded, sizeof decoded,
                                  &decoded_n) == GSM_SMS_OK);
    wire[1] = 0x04;
    assert(gsm_sms_cp_data_decode(wire, n, &ti, decoded, sizeof decoded,
                                  &decoded_n) == GSM_SMS_INVALID);
    {
        uint8_t big[GSM_SMS_MAX_RPDU_BYTES + 1u];
        memset(big, 0x5a, sizeof big);
        assert(gsm_sms_cp_data_encode(6, big, GSM_SMS_MAX_RPDU_BYTES + 1u,
                                      wire, sizeof wire, &n) ==
               GSM_SMS_TOO_LARGE);
    }
    assert(gsm_sms_cp_ack_encode(6, wire, &n) == GSM_SMS_OK && n == 2u);
    assert(gsm_sms_cp_ack_decode(wire, n, &ti) == GSM_SMS_OK && ti == 6);
    wire[1] = 0x01;
    assert(gsm_sms_cp_ack_decode(wire, n, &ti) == GSM_SMS_INVALID);
    /* The extended decoder accepts the normative IEI-bearing form while the
     * compact wrapper above remains byte-compatible with the native peer. */
    {
        static const uint8_t with_iei[] = { 0x69, 0x01, 0x01, 0x01, 0xaa };
        uint8_t iei;
        assert(gsm_sms_cp_data_decode_ex(with_iei, sizeof with_iei, &ti,
                                         decoded, sizeof decoded, &decoded_n,
                                         &iei) == GSM_SMS_OK && iei == 1u &&
               ti == 6u && decoded_n == 1u && decoded[0] == 0xaau);
    }
    /* Both direction flags obey the reserved three-bit TI value. Invalid
     * wire headers must not be admitted as transactions. */
    for (unsigned id=0;id<16u;++id) {
        int expected=(id&7u)!=7u ? GSM_SMS_OK : GSM_SMS_INVALID;
        assert(gsm_sms_cp_data_encode((uint8_t)id,rpdu,sizeof rpdu,wire,sizeof wire,&n)==expected);
        wire[0]=(uint8_t)((id<<4)|9u); wire[1]=1u; wire[2]=sizeof rpdu;
        memcpy(wire+3u,rpdu,sizeof rpdu);
        assert(gsm_sms_cp_data_decode(wire,3u+sizeof rpdu,&ti,decoded,sizeof decoded,&decoded_n)==expected);
        assert(gsm_sms_cp_ack_encode((uint8_t)id,wire,&n)==expected);
        wire[0]=(uint8_t)((id<<4)|9u); wire[1]=4u;
        assert(gsm_sms_cp_ack_decode(wire,2u,&ti)==expected);
    }
}

static void test_rp(void)
{
    GsmSmsRpData in = { .mti = 1, .mr = 0x34, .da_len = 0,
                        .oa_len = 3,
                        .oa = { 0x81, 0x43, 0xf5 }, .ud_len = 4,
                        .ud = { 0x00, 0xaa, 0xbb, 0xcc } };
    GsmSmsRpData out;
    GsmSmsRpAck ack = { .mti = 3, .mr = 0x34 }, ack_out;
    uint8_t wire[300];
    size_t n;
    static const uint8_t mt_fixture[] = {
        0x01, 0x34, 0x03, 0x81, 0x43, 0xf5, 0x00, 0x04,
        0x00, 0xaa, 0xbb, 0xcc,
    };

    assert(gsm_sms_rp_data_decode(mt_fixture, sizeof mt_fixture, &out) ==
           GSM_SMS_OK);
    assert(out.mti == 1 && out.oa_len == 3 && out.da_len == 0 &&
           out.ud_len == 4 && out.oa[0] == 0x81 && out.ud[3] == 0xcc);

    assert(gsm_sms_rp_data_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(n == 5u + in.da_len + in.oa_len + in.ud_len);
    assert(!memcmp(wire, (const uint8_t[]){ 0x01, 0x34, 0x03, 0x81, 0x43,
                                           0xf5, 0x00, 0x04, 0x00, 0xaa,
                                           0xbb, 0xcc }, n));
    assert(gsm_sms_rp_data_decode(wire, n, &out) == GSM_SMS_OK);
    assert(!memcmp(&in, &out, sizeof in));
    wire[7] = 0; /* RP-User-Data is mandatory, even for an empty TPDU. */
    assert(gsm_sms_rp_data_decode(wire, n, &out) == GSM_SMS_INVALID);
    wire[7] = in.ud_len;
    assert(gsm_sms_rp_data_decode(wire, n - 1u, &out) == GSM_SMS_TRUNCATED);
    wire[n - 1u] = 0;
    wire[0] = 2;
    assert(gsm_sms_rp_data_decode(wire, n, &out) == GSM_SMS_INVALID);

    /* MO reverses the direction-specific address placement. */
    in.mti = 0; in.da_len = 3; memcpy(in.da, in.oa, in.oa_len); in.oa_len = 0;
    assert(gsm_sms_rp_data_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(!memcmp(wire, (const uint8_t[]){ 0x00, 0x34, 0x00, 0x03, 0x81,
                                           0x43, 0xf5, 0x04, 0x00, 0xaa,
                                           0xbb, 0xcc }, n));
    assert(gsm_sms_rp_data_decode(wire, n, &out) == GSM_SMS_OK);
    assert(out.mti == in.mti && out.mr == in.mr && out.da_len == in.da_len &&
           !memcmp(out.da, in.da, in.da_len) && out.oa_len == 0 &&
           out.ud_len == in.ud_len && !memcmp(out.ud, in.ud, in.ud_len));
    in.ud_len = 0;
    assert(gsm_sms_rp_data_encode(&in, wire, sizeof wire, &n) == GSM_SMS_INVALID);
    in.ud_len = 4; in.mti = 1; in.oa_len = 0; in.da_len = 3;
    assert(gsm_sms_rp_data_encode(&in, wire, sizeof wire, &n) == GSM_SMS_INVALID);
    in.da_len = GSM_SMS_MAX_RP_ADDRESS_BYTES + 1u;
    assert(gsm_sms_rp_data_encode(&in, wire, sizeof wire, &n) == GSM_SMS_TOO_LARGE);
    in.mti = 1; in.da_len = 0; in.oa_len = 3; in.ud_len = GSM_SMS_MAX_RP_USER_DATA_BYTES;
    for (size_t i = 0; i < in.ud_len; i++) in.ud[i] = (uint8_t)i;
    assert(gsm_sms_rp_data_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(gsm_sms_rp_data_decode(wire, n, &out) == GSM_SMS_OK &&
           out.ud_len == GSM_SMS_MAX_RP_USER_DATA_BYTES);

    assert(gsm_sms_rp_ack_encode(&ack, wire, sizeof wire, &n) == GSM_SMS_OK &&
           n == 2u);
    assert(gsm_sms_rp_ack_decode(wire, n, &ack_out) == GSM_SMS_OK &&
           !memcmp(&ack, &ack_out, sizeof ack));
    wire[2] = 0;
    assert(gsm_sms_rp_ack_decode(wire, n + 1u, &ack_out) == GSM_SMS_INVALID);
    ack.mti = 2; /* MS-to-network acknowledgement of an MT RP-DATA. */
    assert(gsm_sms_rp_ack_encode(&ack, wire, sizeof wire, &n) == GSM_SMS_OK &&
           n == 2u && wire[0] == 0x02u);
    assert(gsm_sms_rp_ack_decode(wire, n, &ack_out) == GSM_SMS_OK &&
           !memcmp(&ack, &ack_out, sizeof ack));
}

static void test_rp_result_options(void)
{
    static const uint8_t positive[]={2u,0xA5u,0x41u,3u,0u,0u,0u};
    static const uint8_t negative[]={4u,0xA5u,2u,22u,0x80u,0x41u,2u,0u,0xD3u};
    GsmSmsRpAck a={0}, ao;
    GsmSmsRpError e={0}, eo;
    uint8_t wire[256], saved[256]; size_t n;
    assert(gsm_sms_rp_ack_decode(positive,sizeof positive,&a)==GSM_SMS_OK);
    assert(a.mti==2u && a.mr==0xA5u && a.user_data.present && a.user_data.len==3u);
    assert(gsm_sms_rp_ack_encode(&a,wire,sizeof wire,&n)==GSM_SMS_OK &&
        n==sizeof positive && !memcmp(wire,positive,n));
    assert(gsm_sms_rp_error_decode(negative,sizeof negative,&e)==GSM_SMS_OK);
    assert(e.cause==22u && e.diagnostic_present && e.diagnostic==0x80u &&
        e.user_data.len==2u && e.user_data.data[1]==0xD3u);
    assert(gsm_sms_rp_error_encode(&e,wire,sizeof wire,&n)==GSM_SMS_OK &&
        n==sizeof negative && !memcmp(wire,negative,n));
    for (unsigned direction=2u;direction<=5u;++direction) {
        for (unsigned bytes=0u;bytes<=GSM_SMS_RP_RESULT_UD_MAX;++bytes) {
            GsmSmsRpUserData ud={0}; ud.present=1u; ud.len=(uint8_t)bytes;
            for (unsigned i=0u;i<bytes;++i) ud.data[i]=(uint8_t)(i*37u+9u);
            a=(GsmSmsRpAck){0}; a.mti=(uint8_t)direction; a.mr=0x5Au; a.user_data=ud;
            e=(GsmSmsRpError){0}; e.mti=(uint8_t)direction; e.mr=0x5Au;
            e.cause=22u; e.diagnostic_present=(uint8_t)(bytes&1u); e.diagnostic=e.diagnostic_present ? 0xA5u : 0u;
            e.user_data=ud;
            if (direction<4u) {
                assert(gsm_sms_rp_ack_encode(&a,wire,sizeof wire,&n)==GSM_SMS_OK);
                assert(gsm_sms_rp_ack_decode(wire,n,&ao)==GSM_SMS_OK && !memcmp(&a,&ao,sizeof a));
                assert(gsm_sms_rp_ack_encode(&a,saved,n-1u,&n)==GSM_SMS_TOO_LARGE);
            } else {
                assert(gsm_sms_rp_error_encode(&e,wire,sizeof wire,&n)==GSM_SMS_OK);
                assert(gsm_sms_rp_error_decode(wire,n,&eo)==GSM_SMS_OK && !memcmp(&e,&eo,sizeof e));
                assert(gsm_sms_rp_error_encode(&e,saved,n-1u,&n)==GSM_SMS_TOO_LARGE);
            }
            /* TLV exact length, tag, bound and no duplicate/trailing fields. */
            size_t at=direction<4u ? 2u : 4u+e.diagnostic_present;
            memcpy(saved,wire,n); wire[at]=0x42u;
            int rc=direction<4u ? gsm_sms_rp_ack_decode(wire,n,&ao) : gsm_sms_rp_error_decode(wire,n,&eo);
            assert(rc==GSM_SMS_INVALID); memcpy(wire,saved,n); wire[at+1u]=233u;
            rc=direction<4u ? gsm_sms_rp_ack_decode(wire,n,&ao) : gsm_sms_rp_error_decode(wire,n,&eo);
            assert(rc==GSM_SMS_TOO_LARGE); memcpy(wire,saved,n); wire[n]=0u;
            rc=direction<4u ? gsm_sms_rp_ack_decode(wire,n+1u,&ao) : gsm_sms_rp_error_decode(wire,n+1u,&eo);
            assert(rc==GSM_SMS_INVALID);
            rc=direction<4u ? gsm_sms_rp_ack_decode(wire,n-1u,&ao) : gsm_sms_rp_error_decode(wire,n-1u,&eo);
            assert(rc==GSM_SMS_TRUNCATED);
        }
    }
    puts("RP result options: fixed vectors, diagnostics and all 0..232 byte TLV lengths");
}

static void test_deliver(void)
{
    GsmSmsDeliver in = { .first_octet = 0, .oa_digits = 5, .oa_toa = 0x91,
                         .oa_len = 3, .oa = { 0x21, 0x43, 0xf5 },
                         .pid = 0, .dcs = 0, .scts = { 0x62, 0x80, 0x92,
                         0x41, 0x21, 0x00, 0x00 }, .ud_len = 5,
                         .ud = { 0x48, 0x65, 0x6c, 0x6c, 0x6f } };
    GsmSmsDeliver out;
    uint8_t wire[GSM_SMS_MAX_TPDU_BYTES];
    size_t n;

    assert(gsm_sms_deliver_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(n == 21u);
    assert(gsm_sms_deliver_decode(wire, n, &out) == GSM_SMS_OK);
    assert(!memcmp(&in, &out, sizeof in));
    assert(gsm_sms_deliver_decode(wire, n - 1u, &out) == GSM_SMS_TRUNCATED);
    wire[0] = 0x40; /* UDHI set but UD bytes are not a header. */
    assert(gsm_sms_deliver_decode(wire, n, &out) == GSM_SMS_INVALID);
    wire[0] = 0;
    wire[1] = 0;
    assert(gsm_sms_deliver_decode(wire, n, &out) == GSM_SMS_INVALID);
    in.dcs = 0x08; /* UCS2: raw octets ride through opaquely. */
    assert(gsm_sms_deliver_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(gsm_sms_deliver_decode(wire, n, &out) == GSM_SMS_OK &&
           out.dcs == 0x08 && out.ud_len == 5 &&
           !memcmp(out.ud, in.ud, 5));
    in.dcs = 0x04; /* 8-bit data: same opaque octet path. */
    assert(gsm_sms_deliver_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(gsm_sms_deliver_decode(wire, n, &out) == GSM_SMS_OK &&
           out.dcs == 0x04 && out.ud_len == 5 &&
           !memcmp(out.ud, in.ud, 5));
    in.dcs = 0xf1; /* Class-1 GSM-7 keeps the septet layout. */
    assert(gsm_sms_deliver_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(gsm_sms_deliver_decode(wire, n, &out) == GSM_SMS_OK &&
           out.dcs == 0xf1 && out.ud_len == 5 && !memcmp(out.ud, in.ud, 5));
    in.dcs = 0xd0; /* Message waiting stays unsupported. */
    assert(gsm_sms_deliver_encode(&in, wire, sizeof wire, &n) ==
           GSM_SMS_UNSUPPORTED);
    in.dcs = 0;
    in.ud_len = 0;
    assert(gsm_sms_deliver_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(gsm_sms_deliver_decode(wire, n, &out) == GSM_SMS_OK &&
           out.ud_len == 0);
    in.ud_len = GSM_SMS_MAX_SEPTETS;
    for (size_t i = 0; i < in.ud_len; i++) in.ud[i] = (uint8_t)(i & 0x7f);
    assert(gsm_sms_deliver_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(gsm_sms_deliver_decode(wire, n, &out) == GSM_SMS_OK &&
           out.ud_len == GSM_SMS_MAX_SEPTETS &&
           !memcmp(out.ud, in.ud, sizeof in.ud));
    in.oa_toa = 0xd5; /* alphanumeric TON, not semi-octet digits */
    assert(gsm_sms_deliver_encode(&in, wire, sizeof wire, &n) ==
           GSM_SMS_UNSUPPORTED);
}

static void test_rp_error(void)
{
    GsmSmsRpError in = { .mti = 0x05, .mr = 0x5a, .cause = 0x15 }, out;
    uint8_t wire[8];
    size_t n;
    static const uint8_t failure[] = { 0x05, 0x5a, 0x01, 0x15 };
    static const uint8_t temporary[] = { 0x05, 0x5a, 0x01, 0x29 };

    assert(gsm_sms_rp_error_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(n == sizeof failure && !memcmp(wire, failure, sizeof failure));
    assert(gsm_sms_rp_error_decode(wire, n, &out) == GSM_SMS_OK &&
           !memcmp(&in, &out, sizeof in));
    in.cause = 0x29;
    assert(gsm_sms_rp_error_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK &&
           n == sizeof temporary && !memcmp(wire, temporary, n));
    assert(gsm_sms_rp_error_decode(wire, n, &out) == GSM_SMS_OK &&
           out.cause == 0x29);
    in.mti = 0x04; /* MS-to-network direction is valid too. */
    assert(gsm_sms_rp_error_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK &&
           wire[0] == 0x04);
    assert(gsm_sms_rp_error_decode(wire, n, &out) == GSM_SMS_OK &&
           out.mti == 0x04);
    in.mti = 0x03;
    assert(gsm_sms_rp_error_encode(&in, wire, sizeof wire, &n) ==
           GSM_SMS_INVALID);
    in.mti = 0x05;
    in.cause = 0x95; /* bit 8 is zero in RP-Cause (TS 24.011 Fig.8.8). */
    assert(gsm_sms_rp_error_encode(&in, wire, sizeof wire, &n) ==
           GSM_SMS_INVALID);
    assert(gsm_sms_rp_error_decode(failure, sizeof failure - 1u, &out) ==
           GSM_SMS_TRUNCATED);
    memcpy(wire, failure, sizeof failure);
    wire[2] = 0x00;
    assert(gsm_sms_rp_error_decode(wire, sizeof failure, &out) ==
           GSM_SMS_INVALID);
    memcpy(wire, failure, sizeof failure);
    wire[3] = 0x95;
    assert(gsm_sms_rp_error_decode(wire, sizeof failure, &out) ==
           GSM_SMS_INVALID);
    memcpy(wire, failure, sizeof failure);
    wire[0] = 0x03;
    assert(gsm_sms_rp_error_decode(wire, sizeof failure, &out) ==
           GSM_SMS_INVALID);
    memcpy(wire,failure,sizeof failure); wire[sizeof failure]=0u;
    assert(gsm_sms_rp_error_decode(wire, sizeof failure + 1u, &out) ==
           GSM_SMS_INVALID);
    /* TS 24.011 Figure 8.8: RP cause is seven bits, unlike Q.850 Cause.
     * Unknown values remain negative results, including zero. */
    for (unsigned direction=4u;direction<=5u;++direction) {
        for (unsigned cause=0u;cause<128u;++cause) {
            in = (GsmSmsRpError){
                .mti = (uint8_t)direction, .mr = 0x5au, .cause = (uint8_t)cause
            };
            assert(gsm_sms_rp_error_encode(&in,wire,sizeof wire,&n)==GSM_SMS_OK);
            assert(n==4u && wire[3]==cause);
            assert(gsm_sms_rp_error_decode(wire,n,&out)==GSM_SMS_OK && out.cause==cause);
            wire[3]|=0x80u;
            assert(gsm_sms_rp_error_decode(wire,n,&out)==GSM_SMS_INVALID);
            in.cause|=0x80u;
            assert(gsm_sms_rp_error_encode(&in,wire,sizeof wire,&n)==GSM_SMS_INVALID);
        }
    }
}

static void test_submit_destination(void)
{
    GsmSmsSubmit sms = { .da_digits = 5, .da_toa = 0x81, .da_len = 3,
                         .da = { 0x21, 0x43, 0xf5 } };
    char number[22];
    assert(gsm_sms_submit_destination(&sms, number, 6u) == GSM_SMS_OK);
    assert(!strcmp(number, "12345"));
    sms.da_toa = 0x91;
    assert(gsm_sms_submit_destination(&sms, number, 7u) == GSM_SMS_OK);
    assert(!strcmp(number, "+12345"));

    sms.da_digits = 20u;
    sms.da_len = 10u;
    memset(sms.da, 0x80, sms.da_len);
    assert(gsm_sms_submit_destination(&sms, number, sizeof number) == GSM_SMS_OK);
    assert(!strcmp(number, "+08080808080808080808"));
    assert(gsm_sms_submit_destination(&sms, number, sizeof number - 1u) == GSM_SMS_TOO_LARGE);
    assert(gsm_sms_submit_destination(&sms, number, 0u) == GSM_SMS_TOO_LARGE);
    assert(gsm_sms_submit_destination(NULL, number, sizeof number) == GSM_SMS_BAD_ARGUMENT);
    assert(gsm_sms_submit_destination(&sms, NULL, 0u) == GSM_SMS_BAD_ARGUMENT);
    sms.da_toa = 0xd0;
    assert(gsm_sms_submit_destination(&sms, number, sizeof number) == GSM_SMS_UNSUPPORTED);
    sms.da_toa = 0x81;
    sms.da[1] = 0xf1; /* filler before the end */
    assert(gsm_sms_submit_destination(&sms, number, sizeof number) == GSM_SMS_INVALID);
    sms.da[1] = 0xa1;
    assert(gsm_sms_submit_destination(&sms, number, sizeof number) == GSM_SMS_INVALID);
    sms.da[1] = 0x1a;
    assert(gsm_sms_submit_destination(&sms, number, sizeof number) == GSM_SMS_INVALID);
    sms.da[1] = 0x80;
    sms.da_digits = 19u; /* missing filler */
    assert(gsm_sms_submit_destination(&sms, number, sizeof number) == GSM_SMS_INVALID);
    sms.da_len = 9u;
    assert(gsm_sms_submit_destination(&sms, number, sizeof number) == GSM_SMS_INVALID);
    assert(!strcmp(number, "+08080808080808080808"));
}

static void test_submit(void)
{
    GsmSmsSubmit in = { .first_octet = 0x01, .message_ref = 0x2a,
                        .da_digits = 5, .da_toa = 0x81, .da_len = 3,
                        .da = { 0x21, 0x43, 0xf5 }, .pid = 0, .dcs = 0,
                        .ud_len = 5,
                        .ud = { 0x48, 0x45, 0x4c, 0x4c, 0x4f } };
    GsmSmsSubmit out;
    uint8_t wire[GSM_SMS_MAX_TPDU_BYTES];
    size_t n;
    static const uint8_t fixture[] = {
        0x01, 0x2a, 0x05, 0x81, 0x21, 0x43, 0xf5, 0x00, 0x00, 0x05,
        0xc8, 0x22, 0x93, 0xf9, 0x04,
    };
    static const uint8_t stock_fixture[] = {
        0x11, 0x05, 0x05, 0x81, 0x21, 0x43, 0xf5, 0x00, 0x00, 0xa7,
        0x05, 0xc8, 0x22, 0x93, 0xf9, 0x04,
    };

    assert(gsm_sms_submit_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(n == sizeof fixture && !memcmp(wire, fixture, sizeof fixture));
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_OK);
    assert(!memcmp(&in, &out, sizeof in));
    assert(gsm_sms_submit_decode(stock_fixture, sizeof stock_fixture, &out) ==
           GSM_SMS_OK);
    assert(out.first_octet == 0x11u && out.message_ref == 0x05u &&
           out.validity_period == 0xa7u && out.ud_len == 5u &&
           !memcmp(out.ud, in.ud, in.ud_len));
    assert(gsm_sms_submit_encode(&out, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(n == sizeof stock_fixture &&
           !memcmp(wire, stock_fixture, sizeof stock_fixture));
    memcpy(wire, fixture, sizeof fixture);
    n = sizeof fixture;
    assert(gsm_sms_submit_decode(wire, n - 1u, &out) == GSM_SMS_TRUNCATED);
    wire[n - 1u] |= 0x80u; /* non-zero GSM-7 fill bits */
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_INVALID);
    wire[n - 1u] = fixture[n - 1u];
    wire[0] = 0x41; /* UDHI set but UD bytes are not a header. */
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_INVALID);
    wire[0] = fixture[0] | 0x08u; /* enhanced VPF */
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_UNSUPPORTED);
    wire[0] = fixture[0] | 0x18u; /* absolute VPF */
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_UNSUPPORTED);
    wire[0] = fixture[0];
    wire[8] = 0x08; /* UCS2 DCS: the 5 UD bytes are raw octets. */
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_OK);
    assert(out.dcs == 0x08 && out.ud_len == 5 &&
           !memcmp(out.ud, fixture + 10, 5));
    wire[8] = 0xd0; /* message-waiting group stays unsupported. */
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_UNSUPPORTED);
    wire[8] = fixture[8];
    wire[4] = 0x2a; /* invalid semi-octet */
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_INVALID);
    wire[4] = fixture[4];
    wire[6] = 0x05; /* odd address must carry 0xf fill */
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_INVALID);
    wire[6] = fixture[6];
    assert(gsm_sms_submit_decode(wire, n + 1u, &out) == GSM_SMS_INVALID);
    wire[3] = 0x01; /* TOA extension bit clear is malformed. */
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_INVALID);
    in.da_toa = 0x01;
    assert(gsm_sms_submit_encode(&in, wire, sizeof wire, &n) == GSM_SMS_INVALID);
    in.da_toa = 0x81;
    in.validity_period = 0xa7;
    assert(gsm_sms_submit_encode(&in, wire, sizeof wire, &n) == GSM_SMS_INVALID);
    in.validity_period = 0;

    in.ud_len = GSM_SMS_MAX_SEPTETS;
    for (size_t i = 0; i < in.ud_len; i++)
        in.ud[i] = (uint8_t)(i & 0x7fu);
    assert(gsm_sms_submit_encode(&in, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(gsm_sms_submit_decode(wire, n, &out) == GSM_SMS_OK &&
           out.ud_len == GSM_SMS_MAX_SEPTETS &&
           !memcmp(out.ud, in.ud, sizeof in.ud));
    in.da_digits = 0;
    assert(gsm_sms_submit_encode(&in, wire, sizeof wire, &n) == GSM_SMS_INVALID);
    in.da_digits = 5;
    in.da_toa = 0xd5; /* alphanumeric TON, not semi-octet digits */
    assert(gsm_sms_submit_encode(&in, wire, sizeof wire, &n) ==
           GSM_SMS_UNSUPPORTED);
}

static void test_submit_class1_picture(void)
{
    /* First TPDU of the stock 3310 multipart Picture SMS replay. */
    static const uint8_t fixture[] = {
        0x51, 0x05, 0x05, 0x81, 0x21, 0x43, 0xf5, 0x00, 0xf5, 0xa7, 0x8c, 0x0b,
        0x05, 0x04, 0x15, 0x8a, 0x00, 0x00, 0x00, 0x03, 0x01, 0x03, 0x01, 0x30,
        0x01, 0x00, 0x02, 0x00, 0x41, 0x02, 0x01, 0x00, 0x00, 0x48, 0x1c, 0x01,
        0x00, 0x00, 0x00, 0x01, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x1e, 0xbe, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x37, 0x57, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x75, 0xf7, 0x80, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x5b, 0x7b, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x9d, 0x1e, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xb6, 0x77, 0x61,
        0xf8, 0x00, 0x00, 0x00, 0x00, 0x01, 0x4f, 0xfd, 0xe2, 0x86, 0x00, 0x00,
        0x00, 0x00, 0x3d, 0x3e, 0x18, 0xe5, 0x01, 0x00, 0x00, 0x00, 0x00, 0x6b,
        0x74, 0x02, 0xea, 0xf8, 0xc0, 0x00, 0x00, 0x00, 0xd5, 0x70, 0x41, 0xf5,
        0xfc, 0x20, 0x00, 0x00, 0x01, 0x09, 0xa1, 0x83, 0xe3, 0xee, 0x18, 0x00,
        0x00, 0x01, 0x1d, 0xe0, 0x01, 0xcf, 0x55,
    };
    GsmSmsSubmit sms;
    uint8_t wire[sizeof fixture];
    size_t wire_len;

    assert(gsm_sms_submit_decode(fixture, sizeof fixture, &sms) == GSM_SMS_OK);
    assert(sms.dcs == 0xf5 && sms.validity_period == 0xa7);
    assert(sms.udh_len == 12 && !memcmp(sms.udh, fixture + 11, sms.udh_len));
    assert(sms.ud_len == 128 && !memcmp(sms.ud, fixture + 23, sms.ud_len));
    assert(gsm_sms_submit_encode(&sms, wire, sizeof wire, &wire_len) == GSM_SMS_OK);
    assert(wire_len == sizeof fixture && !memcmp(wire, fixture, wire_len));
}

static void test_lapdm_segments(void)
{
    uint8_t payload[45], segment[20], rebuilt[64];
    GsmSmsLapdmReassembler r;
    size_t offset = 0, n, rebuilt_n = 0;
    uint8_t more;

    for (size_t i = 0; i < sizeof payload; i++) payload[i] = (uint8_t)i;
    gsm_sms_lapdm_reassembler_init(&r);
    while (offset < sizeof payload) {
        assert(gsm_sms_lapdm_segment(payload, sizeof payload, offset, segment,
                                     &n, &more) == GSM_SMS_OK);
        assert(n != 0u && n <= GSM_SMS_LAPDM_PAYLOAD_MAX);
        assert(gsm_sms_lapdm_reassemble(&r, segment, n, more, rebuilt,
                                        sizeof rebuilt, &rebuilt_n) ==
               (more ? GSM_SMS_INCOMPLETE : GSM_SMS_OK));
        offset += n;
    }
    assert(rebuilt_n == sizeof payload && !memcmp(rebuilt, payload,
                                                   sizeof payload));
    assert(gsm_sms_lapdm_segment(NULL, 0, 0, segment, &n, &more) == GSM_SMS_OK &&
           n == 0 && more == 0);
    assert(gsm_sms_lapdm_reassemble(&r, NULL, 0, 0, rebuilt, sizeof rebuilt,
                                    &rebuilt_n) == GSM_SMS_OK && rebuilt_n == 0);
    assert(gsm_sms_lapdm_reassemble(&r, segment, 1, 2, rebuilt,
                                    sizeof rebuilt, &rebuilt_n) == GSM_SMS_INVALID);
    assert(gsm_sms_lapdm_reassemble(&r, segment,
                                    GSM_SMS_LAPDM_PAYLOAD_MAX + 1u, 0,
                                    rebuilt, sizeof rebuilt,
                                    &rebuilt_n) == GSM_SMS_TOO_LARGE);
    gsm_sms_lapdm_reassembler_init(&r);
    memset(segment, 0xa5, sizeof segment);
    assert(gsm_sms_lapdm_reassemble(&r, segment, sizeof segment, 1, rebuilt,
                                    sizeof rebuilt, &rebuilt_n) ==
           GSM_SMS_INCOMPLETE);
    rebuilt_n = 0xfeedu;
    assert(gsm_sms_lapdm_reassemble(&r, segment, 1, 0, rebuilt, 1,
                                    &rebuilt_n) == GSM_SMS_TOO_LARGE &&
           rebuilt_n == 0xfeedu && r.len == sizeof segment);
    assert(gsm_sms_lapdm_reassemble(&r, segment, 1, 0, rebuilt,
                                    sizeof rebuilt, &rebuilt_n) == GSM_SMS_OK &&
           rebuilt_n == sizeof segment + 1u);
    gsm_sms_lapdm_reassembler_init(&r);
    for (unsigned i = 0; i < GSM_SMS_LAPDM_REASSEMBLY_MAX /
                              GSM_SMS_LAPDM_PAYLOAD_MAX; i++)
        assert(gsm_sms_lapdm_reassemble(&r, segment,
                                        GSM_SMS_LAPDM_PAYLOAD_MAX, 1,
                                        rebuilt, sizeof rebuilt,
                                        &rebuilt_n) == GSM_SMS_INCOMPLETE);
    assert(r.len == 25u * GSM_SMS_LAPDM_PAYLOAD_MAX);
    assert(gsm_sms_lapdm_reassemble(&r, segment, 12, 1, rebuilt,
                                    sizeof rebuilt, &rebuilt_n) ==
           GSM_SMS_INCOMPLETE);
    assert(r.len == GSM_SMS_LAPDM_REASSEMBLY_MAX);
    assert(gsm_sms_lapdm_reassemble(&r, segment, 1, 1, rebuilt,
                                    sizeof rebuilt, &rebuilt_n) ==
           GSM_SMS_TOO_LARGE && r.len == GSM_SMS_LAPDM_REASSEMBLY_MAX);
    assert(gsm_sms_lapdm_segment(payload, sizeof payload, sizeof payload + 1,
                                 segment, &n, &more) == GSM_SMS_INVALID);
}

/* Full-PDU user data: concatenated GSM-7, UCS2/8-bit octets, header
 * edge cases.  The small header-only vector below is hand-computed:
 * UDHL=0, one 'A' septet, fill=6, UDL=3, field {0x00,0x40,0x10}. */
static void test_udh_pdu(void)
{
    GsmSmsSubmit sin;
    GsmSmsSubmit sout;
    GsmSmsDeliver din;
    GsmSmsDeliver dout;
    uint8_t wire[GSM_SMS_MAX_TPDU_BYTES];
    size_t n;
    size_t i;
    static const uint8_t concat_udh[] = { 0x05, 0x00, 0x03, 0x7b, 0x02, 0x01 };
    static const uint8_t concat16_udh[] = { 0x06, 0x08, 0x04, 0x12, 0x34,
                                            0x01, 0x01 };
    static const uint8_t tiny_field[] = { 0x00, 0x40, 0x10 };

    /* Hand-computed tiny header: UDHL=0, 'A', UDL=3. */
    memset(&sin, 0, sizeof sin);
    sin.first_octet = 0x41;
    sin.message_ref = 0x01;
    sin.da_digits = 1;
    sin.da_toa = 0x81;
    sin.da_len = 1;
    sin.da[0] = 0xf1;
    sin.dcs = 0x00;
    sin.ud_len = 1;
    sin.ud[0] = 0x41;
    sin.udh_len = 1;
    sin.udh[0] = 0x00;
    assert(gsm_sms_submit_encode(&sin, wire, sizeof wire, &n) == GSM_SMS_OK);
    /* FO MR DAL TOA DA PID DCS UDL(3) + 3 field bytes. */
    assert(n == 8u + 3u);
    assert(wire[7] == 3u);
    assert(!memcmp(wire + 8, tiny_field, sizeof tiny_field));
    assert(gsm_sms_submit_decode(wire, n, &sout) == GSM_SMS_OK);
    assert(!memcmp(&sin, &sout, sizeof sin));

    /* Concatenated part 1 of 2: 153 septets, UDL=160, 140 field bytes. */
    memset(&sin, 0, sizeof sin);
    sin.first_octet = 0x41;
    sin.message_ref = 0x7b;
    sin.da_digits = 5;
    sin.da_toa = 0x81;
    sin.da_len = 3;
    sin.da[0] = 0x21; sin.da[1] = 0x43; sin.da[2] = 0xf5;
    sin.dcs = 0x00;
    sin.ud_len = 153;
    for (i = 0u; i < 153u; i++)
        sin.ud[i] = (uint8_t)((i * 37u + 11u) & 0x7fu);
    sin.udh_len = sizeof concat_udh;
    memcpy(sin.udh, concat_udh, sizeof concat_udh);
    assert(gsm_sms_submit_encode(&sin, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(wire[9] == 160u);
    assert(n == 10u + 140u);
    assert(gsm_sms_submit_decode(wire, n, &sout) == GSM_SMS_OK);
    assert(!memcmp(&sin, &sout, sizeof sin));

    /* UCS2 DELIVER with 16-bit concat header round-trips opaquely. */
    memset(&din, 0, sizeof din);
    din.first_octet = 0x44;
    din.oa_digits = 5;
    din.oa_toa = 0x81;
    din.oa_len = 3;
    din.oa[0] = 0x21; din.oa[1] = 0x43; din.oa[2] = 0xf5;
    din.dcs = 0x08;
    memcpy(din.scts, "1234567", 7);
    din.ud_len = 8;
    for (i = 0u; i < 8u; i++)
        din.ud[i] = (uint8_t)(0x30u + i);
    din.udh_len = sizeof concat16_udh;
    memcpy(din.udh, concat16_udh, sizeof concat16_udh);
    assert(gsm_sms_deliver_encode(&din, wire, sizeof wire, &n) == GSM_SMS_OK);
    assert(wire[15] == 15u); /* 7 header + 8 data octets. */
    assert(gsm_sms_deliver_decode(wire, n, &dout) == GSM_SMS_OK);
    assert(!memcmp(&din, &dout, sizeof din));

    /* UDHI bit without a header, and header without the bit, reject. */
    memset(&sin, 0, sizeof sin);
    sin.first_octet = 0x41;
    sin.da_digits = 1;
    sin.da_toa = 0x81;
    sin.da_len = 1;
    sin.da[0] = 0xf1;
    sin.ud_len = 1;
    sin.ud[0] = 0x41;
    assert(gsm_sms_submit_encode(&sin, wire, sizeof wire, &n) ==
           GSM_SMS_INVALID);
    sin.first_octet = 0x01;
    sin.udh_len = 1;
    sin.udh[0] = 0x00;
    assert(gsm_sms_submit_encode(&sin, wire, sizeof wire, &n) ==
           GSM_SMS_INVALID);

    /* Truncated and overrunning headers reject. */
    {
        /* UDL=3, field {05,00,03}: UDHL claims 6 header bytes. */
        static const uint8_t short_hdr[] = {
            0x41, 0x00, 0x01, 0x81, 0xf1, 0x00, 0x00, 0x03,
            0x05, 0x00, 0x03,
        };
        assert(gsm_sms_submit_decode(short_hdr, sizeof short_hdr, &sout) ==
               GSM_SMS_INVALID);
        /* UDL=3, field {02,00,05}: IE overruns its 3-byte header. */
        static const uint8_t over_ie[] = {
            0x41, 0x00, 0x01, 0x81, 0xf1, 0x00, 0x00, 0x03,
            0x02, 0x00, 0x05,
        };
        assert(gsm_sms_submit_decode(over_ie, sizeof over_ie, &sout) ==
               GSM_SMS_INVALID);
        /* Non-zero fill after a 6-octet header rejects. */
        static const uint8_t bad_fill[] = {
            0x41, 0x00, 0x01, 0x81, 0xf1, 0x00, 0x00, 0x08,
            0x05, 0x00, 0x03, 0x7b, 0x02, 0x01, 0x41,
        };
        assert(gsm_sms_submit_decode(bad_fill, sizeof bad_fill, &sout) ==
               GSM_SMS_INVALID);
    }

    /* Octet-mode overflow rejects. */
    memset(&sin, 0, sizeof sin);
    sin.first_octet = 0x01;
    sin.da_digits = 1;
    sin.da_toa = 0x81;
    sin.da_len = 1;
    sin.da[0] = 0xf1;
    sin.dcs = 0x08;
    sin.ud_len = GSM_SMS_MAX_UD_BYTES + 1u;
    assert(gsm_sms_submit_encode(&sin, wire, sizeof wire, &n) ==
           GSM_SMS_TOO_LARGE);

    /* GSM-7 size sweep across header shapes, including the degenerate
     * header-only corners (7-octet header is exact; 6-octet has
     * homeless fill and must fail). */
    {
        static const struct { size_t head; uint8_t udh[7]; } heads[] = {
            { 0u, { 0 } },
            { 6u, { 0x05, 0x00, 0x03, 0x7b, 0x02, 0x01, 0 } },
            { 7u, { 0x06, 0x08, 0x04, 0x12, 0x34, 0x01, 0x01 } },
        };
        static const size_t sizes[] = { 0u, 1u, 5u, 153u };
        for (size_t h = 0; h < 3u; h++) {
            for (size_t s = 0; s < 4u; s++) {
                /* Wire septets = header septets + data; >160 is too
                 * large, header-only with homeless fill is invalid. */
                size_t hs = heads[h].head ?
                            ((heads[h].head * 8u + 6u) / 7u) : 0u;
                size_t fill = heads[h].head ?
                              ((7u - (heads[h].head * 8u) % 7u) % 7u) : 0u;
                int expect_rc = GSM_SMS_OK;
                if (hs + sizes[s] > GSM_SMS_MAX_SEPTETS)
                    expect_rc = GSM_SMS_TOO_LARGE;
                else if (heads[h].head != 0u && sizes[s] == 0u && fill != 0u)
                    expect_rc = GSM_SMS_INVALID;
                memset(&sin, 0, sizeof sin);
                sin.first_octet = heads[h].head ? 0x41u : 0x01u;
                sin.da_digits = 1;
                sin.da_toa = 0x81;
                sin.da_len = 1;
                sin.da[0] = 0xf1;
                sin.ud_len = (uint8_t)sizes[s];
                for (i = 0u; i < sizes[s]; i++)
                    sin.ud[i] = (uint8_t)((i * 37u + 11u) & 0x7fu);
                sin.udh_len = (uint8_t)heads[h].head;
                memcpy(sin.udh, heads[h].udh, heads[h].head);
                assert(gsm_sms_submit_encode(&sin, wire, sizeof wire,
                                            &n) == expect_rc);
                if (expect_rc != GSM_SMS_OK)
                    continue;
                assert(gsm_sms_submit_decode(wire, n, &sout) == GSM_SMS_OK);
                assert(!memcmp(&sin, &sout, sizeof sin));
            }
        }
    }
    puts("wire: udh/ucs2 pdu ok");
}

int main(void)
{
    test_gsm7();
    test_cp();
    test_rp();
    test_deliver();
    test_rp_error();
    test_rp_result_options();
    test_submit_destination();
    test_submit();
    test_udh_pdu();
    test_submit_class1_picture();
    test_lapdm_segments();
    puts("gsm_sms: CP/RP/RP-ERROR/SMS-DELIVER/SMS-SUBMIT/LAPDm helpers PASS");
    return 0;
}
