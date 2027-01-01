#include "gsm/l2/gsm_ua.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static const uint8_t sabm[23] = {
    0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
    0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
    0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
};

static void test_fill_tail(void)
{
    uint8_t frame[23];
    memset(frame, 0x2b, sizeof frame);
    assert(!gsm_ua_fill_tail_valid(NULL, 0));
    assert(!gsm_ua_fill_tail_valid(frame, sizeof frame + 1));
    for (unsigned start = 0; start <= sizeof frame; start++) {
        assert(gsm_ua_fill_tail_valid(frame, start));
        for (unsigned i = 0; i < sizeof frame; i++) {
            frame[i] = 0;
            assert(gsm_ua_fill_tail_valid(frame, start) == (i < start));
            frame[i] = 0x2b;
        }
    }
}

static void test_ua_echo(void)
{
    static const uint8_t expected[23] = {
        0x01, 0x73, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    uint8_t ua[23];

    assert(gsm_ua_build_from_sabm(sabm, ua) == 1);
    assert(gsm_ua_sabm_valid(sabm) == 1);
    assert(!memcmp(ua, expected, sizeof ua));
}

static void make_sabm(uint8_t sabm_out[23], uint8_t address,
                      uint8_t control, unsigned info_len)
{
    memset(sabm_out, 0xA5, 23u);
    sabm_out[0] = address;
    sabm_out[1] = control;
    sabm_out[2] = (uint8_t)((info_len << 2) | 1u);
    for (unsigned i = 0; i < info_len; ++i)
        sabm_out[3u + i] = (uint8_t)(0x10u + i);
}

static void test_ua_vectors_and_rejection(void)
{
    uint8_t in[23];
    uint8_t ua[23];

    /* P=0, no information: only the derived header and fill remain. */
    make_sabm(in, 0x01u, 0x2Fu, 0u);
    assert(gsm_ua_sabm_valid(in) == 1);
    assert(gsm_ua_build_from_sabm(in, ua) == 1);
    assert(ua[0] == 0x01u && ua[1] == 0x63u && ua[2] == 0x01u);
    for (unsigned i = 3; i < sizeof ua; ++i)
        assert(ua[i] == 0x2Bu);

    /* P=1, C/R=1 address, variable information: preserve address, mirror
     * P/F, derive LI, echo exactly info_len, and fill the remainder. */
    make_sabm(in, 0x03u, 0x3Fu, 5u);
    assert(gsm_ua_build_from_sabm(in, ua) == 1);
    assert(ua[0] == 0x03u && ua[1] == 0x73u && ua[2] == 0x15u);
    assert(!memcmp(ua + 3u, in + 3u, 5u));
    for (unsigned i = 8; i < sizeof ua; ++i)
        assert(ua[i] == 0x2Bu);

    /* Maximum valid information field occupies the complete 23-byte block. */
    make_sabm(in, 0x01u, 0x2Fu, 20u);
    assert(gsm_ua_build_from_sabm(in, ua) == 1);
    assert(ua[0] == 0x01u && ua[1] == 0x63u && ua[2] == 0x51u);
    assert(!memcmp(ua + 3u, in + 3u, 20u));

    /* Unsupported address semantics, control, and LI forms fail closed. */
    make_sabm(in, 0x00u, 0x2Fu, 0u); /* EA clear */
    assert(gsm_ua_sabm_valid(in) == 0 && gsm_ua_build_from_sabm(in, ua) == 0);
    make_sabm(in, 0x05u, 0x2Fu, 0u); /* SAPI 1 */
    assert(gsm_ua_sabm_valid(in) == 0 && gsm_ua_build_from_sabm(in, ua) == 0);
    make_sabm(in, 0x81u, 0x2Fu, 0u); /* reserved/high address bits */
    assert(gsm_ua_sabm_valid(in) == 0 && gsm_ua_build_from_sabm(in, ua) == 0);
    make_sabm(in, 0x01u, 0x2Eu, 0u); /* not SABM */
    assert(gsm_ua_sabm_valid(in) == 0 && gsm_ua_build_from_sabm(in, ua) == 0);
    make_sabm(in, 0x01u, 0x73u, 0u); /* UA is not a request */
    assert(gsm_ua_sabm_valid(in) == 0 && gsm_ua_build_from_sabm(in, ua) == 0);

    make_sabm(in, 0x01u, 0x2Fu, 1u);
    in[2] |= 0x02u; /* segmented (M=1), unsupported by this fixed block */
    assert(gsm_ua_sabm_valid(in) == 0 && gsm_ua_build_from_sabm(in, ua) == 0);
    in[2] = 0x04u; /* EA=0 */
    assert(gsm_ua_sabm_valid(in) == 0 && gsm_ua_build_from_sabm(in, ua) == 0);
    make_sabm(in, 0x01u, 0x2Fu, 20u);
    in[2] = 0x55u; /* claims 21 information bytes, beyond the fixed block */
    assert(gsm_ua_sabm_valid(in) == 0 && gsm_ua_build_from_sabm(in, ua) == 0);
}

static void test_sdcch_schedule(void)
{
    uint32_t fn;

    assert(gsm_ua_next_sdcch8_block(7717u, &fn) == 1);
    assert(fn == 7752u);
    assert(gsm_ua_next_sdcch8_block(0u, &fn) == 1 && fn == 51u);
    assert(gsm_ua_next_sdcch8_block(GSM_UA_FN_MODULUS - 4u, &fn) == 1 &&
           fn == 0u);
    assert(gsm_ua_next_sdcch8_block(GSM_UA_FN_MODULUS, &fn) == 0);
    assert(gsm_ua_next_sdcch8_block_after(7752u, &fn) == 1 && fn == 7803u);
    assert(gsm_ua_next_sdcch8_block_after(GSM_UA_FN_MODULUS - 51u, &fn) == 1 &&
           fn == 0u);
    assert(gsm_ua_next_sdcch8_block_after(GSM_UA_FN_MODULUS, &fn) == 0);
    assert(gsm_ua_next_sdcch8_block_after(0u, NULL) == 0);
    /* Delayed network/storage replies and timer aborts arrive at every air
     * phase. Each result must be a real future subslot-0 opportunity, even
     * at the hyperframe wrap, not merely input+51 with an invalid phase. */
    for (unsigned phase=0u; phase<GSM_UA_SDCCH8_PERIOD; ++phase) {
        const uint32_t anchors[]={7752u+phase,GSM_UA_FN_MODULUS-51u+phase};
        for (unsigned i=0u;i<sizeof anchors/sizeof anchors[0];++i) {
            assert(gsm_ua_next_sdcch8_block_after(anchors[i],&fn));
            uint32_t delta=(fn+GSM_UA_FN_MODULUS-anchors[i])%GSM_UA_FN_MODULUS;
            assert(fn%GSM_UA_SDCCH8_PERIOD==0u && delta>0u &&
                   delta<=GSM_UA_SDCCH8_PERIOD);
        }
    }
}

static void test_lu_accept(void)
{
    static const uint8_t expected[23] = {
        0x03, 0x00, 0x1D, 0x05, 0x02, 0x02, 0xF8, 0x10,
        0x00, 0x01, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
    };
    static const uint8_t plmn[3] = { 0x02, 0xF8, 0x10 };
    uint8_t lu[23];
    uint8_t malformed[23];

    assert(gsm_ua_lu_request_valid(sabm) == 1);
    assert(gsm_ua_build_lu_accept(sabm, plmn, 1u, lu) == 1);
    assert(!memcmp(lu, expected, sizeof lu));

    memcpy(malformed, sabm, sizeof malformed);
    malformed[3] = 0x06u; /* Other MM message, still a generic SABM. */
    assert(gsm_ua_lu_request_valid(malformed) == 0);
    assert(gsm_ua_build_lu_accept(malformed, plmn, 1u, lu) == 0);
    memcpy(malformed, sabm, sizeof malformed);
    malformed[11] = 0x24u; /* Missing the Mobile Identity IE marker. */
    assert(gsm_ua_lu_request_valid(malformed) == 0);
    memcpy(malformed, sabm, sizeof malformed);
    malformed[2] = 0x45u; /* Truncated/non-fixed LU request. */
    assert(gsm_ua_lu_request_valid(malformed) == 0);
}

static void test_lu_request_classmark_6090(void)
{
    /* NME-3 5.13 A SEND_BLOCK, GSM 900 on the local test cell. */
    uint8_t request[GSM_UA_L2_BYTES];
    const uint8_t plmn[3] = { 0x05, 0xF5, 0x10 };
    uint8_t response[GSM_UA_L2_BYTES];
    memcpy(request, sabm, sizeof request);
    request[11] = 0x21;
    assert(gsm_ua_lu_request_valid(request));
    assert(gsm_ua_build_from_sabm(request, response));
    assert(!memcmp(response + 2, request + 2, 19));
    assert(gsm_ua_build_lu_accept(request, plmn, 1u, response));
    assert(!memcmp(response + 5, plmn, sizeof plmn));
    request[12] = 7;
    assert(!gsm_ua_lu_request_valid(request));
    request[12] = 8;
    request[11] = 0x22;
    assert(!gsm_ua_lu_request_valid(request));
}

static void test_lu_request_classmark_7110(void)
{
    /* Captured 7110 NSE-5 SABM (cosim air decode, fn=7973): identical
     * fixed layout, Mobile Station Classmark 1 = 0x33 (ES IND + A5/1,
     * RF power class 4) instead of the canned 0x23. */
    static const uint8_t sabm_7110[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x05, 0xF5,
        0x10, 0xFF, 0xFE, 0x33, 0x08, 0x59, 0x50, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    uint8_t malformed[23];

    assert(gsm_ua_sabm_valid(sabm_7110) == 1);
    assert(gsm_ua_lu_request_valid(sabm_7110) == 1);
    memcpy(malformed, sabm_7110, sizeof malformed);
    malformed[11] = 0x24u; /* Unobserved classmark value stays rejected. */
    assert(gsm_ua_lu_request_valid(malformed) == 0);
}

static void test_lu_request_classmark_5130(void)
{
    /* Captured 5130 NSK-1 SABM (cosim air decode; the BTS UA echoes its
     * info as ...FFFE 20 08595010...): identical fixed layout, Mobile
     * Station Classmark 1 = 0x20. Pre-fix the BTS drops the LU with
     * "REQUEST" and the phone never reaches location_update_accept. */
    static const uint8_t sabm_5130[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x05, 0xF5,
        0x10, 0xFF, 0xFE, 0x20, 0x08, 0x59, 0x50, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x01, 0x2B, 0x2B,
    };
    uint8_t lu_accept[GSM_UA_L2_BYTES];

    assert(gsm_ua_sabm_valid(sabm_5130) == 1);
    assert(gsm_ua_lu_request_valid(sabm_5130) == 1);
    assert(gsm_ua_build_lu_accept(sabm_5130,
                                  (const uint8_t *)"\x05\xF5\x10",
                                  0x0001u, lu_accept) == 1);
    assert(lu_accept[0] == 0x03u && lu_accept[3] == 0x05u &&
           lu_accept[4] == 0x02u);
}

static void test_lu_request_classmark_6150_dcs(void)
{
    /* Stock NSM-1 v5.23 SABM on ARFCN 512, echoed in UA at FN 2298. */
    static const uint8_t sabm_dcs[GSM_UA_L2_BYTES] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x05, 0xF5,
        0x10, 0xFF, 0xFE, 0x30, 0x08, 0x59, 0x50, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    const uint8_t plmn[3] = { 0x05, 0xF5, 0x10 };
    uint8_t lu_accept[GSM_UA_L2_BYTES];

    assert(gsm_ua_lu_request_valid(sabm_dcs) == 1);
    assert(gsm_ua_build_lu_accept(sabm_dcs, plmn, 1u, lu_accept) == 1);
    assert(!memcmp(lu_accept + 5, plmn, sizeof plmn));
}

static void test_rr_ack_and_release(void)
{
    static const uint8_t expected_release[23] = {
        0x03, 0x02, 0x0D, 0x06, 0x0D, 0x00,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B,
    };
    uint8_t ack[23] = { 0x03, 0x21, 0x01 };
    uint8_t release[23];
    uint8_t release_ack[23] = { 0x03, 0x41, 0x01 };
    uint8_t disc[23] = { 0x01, 0x53, 0x01 };
    uint8_t disc_ua[23];

    memset(ack + 3u, 0x2B, sizeof ack - 3u);
    assert(gsm_ua_rr_ack_valid(ack) == 1);
    assert(gsm_ua_build_rr_release(release) == 1);
    assert(!memcmp(release, expected_release, sizeof release));

    /* Wrong N(R), wrong N(S), another SAPI, and a non-fill information byte
     * are all rejected before the dedicated transaction can advance. */
    ack[1] = 0x01u; /* N(R)=0 */
    assert(gsm_ua_rr_ack_valid(ack) == 0);
    ack[1] = 0x23u; /* N(S)=1 */
    assert(gsm_ua_rr_ack_valid(ack) == 0);
    ack[1] = 0x21u;
    ack[0] = 0x07u; /* SAPI 1 */
    assert(gsm_ua_rr_ack_valid(ack) == 0);
    ack[0] = 0x03u;
    ack[22] = 0x00u; /* stale/partial transport, not a complete ACK */
    assert(gsm_ua_rr_ack_valid(ack) == 0);
    ack[22] = 0x2Bu;
    ack[2] = 0x05u; /* segmented/longer information field */
    assert(gsm_ua_rr_ack_valid(ack) == 0);

    memset(release_ack + 3u, 0x2B, sizeof release_ack - 3u);
    memset(disc + 3u, 0x2B, sizeof disc - 3u);
    assert(gsm_ua_rr_release_ack_valid(release_ack) == 1);
    assert(gsm_ua_disc_valid(disc) == 1);
    assert(gsm_ua_build_disc_ua(disc_ua) == 1);
    assert(disc_ua[0] == 0x01u && disc_ua[1] == 0x73u &&
           disc_ua[2] == 0x01u);
    for (unsigned i = 3u; i < sizeof disc_ua; ++i)
        assert(disc_ua[i] == 0x2Bu);

    /* Do not widen the protocol edge to generic LAPDm equivalents without
     * a physical trace proving them: the native fixed transport is exact. */
    release_ack[1] = 0x21u;
    assert(gsm_ua_rr_release_ack_valid(release_ack) == 0);
    release_ack[1] = 0x41u;
    release_ack[22] = 0x00u;
    assert(gsm_ua_rr_release_ack_valid(release_ack) == 0);
    disc[0] = 0x03u;
    disc[22] = 0x2Bu;
    assert(gsm_ua_disc_valid(disc) == 0);
    disc[0] = 0x01u;
    disc[1] = 0x43u;
    assert(gsm_ua_disc_valid(disc) == 0);
    disc[1] = 0x53u;
    disc[2] = 0x05u;
    assert(gsm_ua_disc_valid(disc) == 0);
}

static void test_tmsi_realloc_cmd(void)
{
    /* GSM 04.08 9.2.15b TMSI Reallocation Command: MM header (05 1A),
     * the cell LAI, and the allocated TMSI mobile identity
     * (LV 05 F4 + four TMSI octets), carried as a UI frame so the
     * release keeps N(S)=1. */
    static const uint8_t plmn[3] = { 0x02, 0xF8, 0x10 };
    static const uint8_t expected[23] = {
        0x03, 0x03, 0x35, 0x05, 0x1A, 0x02, 0xF8, 0x10,
        0x00, 0x01, 0x05, 0xF4, 0x12, 0x34, 0x56, 0x78,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
    };
    uint8_t cmd[23];
    uint8_t lu[23];
    uint8_t malformed[23];

    assert(gsm_ua_build_tmsi_realloc_cmd(plmn, 1u, 0x12345678u, cmd) == 1);
    assert(!memcmp(cmd, expected, sizeof cmd));

    /* Same LAI as the LU accept on the same cell: the DL pair is coherent,
     * so the handset cannot see a location-area change mid-transaction. */
    assert(gsm_ua_build_lu_accept(sabm, plmn, 1u, lu) == 1);
    assert(!memcmp(cmd + 5u, lu + 5u, 5u));

    /* Fail closed: no output on NULL sinks or NULL identity. */
    assert(gsm_ua_build_tmsi_realloc_cmd(plmn, 1u, 0x12345678u, 0) == 0);
    assert(gsm_ua_build_tmsi_realloc_cmd(0, 1u, 0x12345678u, cmd) == 0);

    /* A TMSI MI with a non-TMSI identity type is not encodable here. */
    memcpy(malformed, expected, sizeof malformed);
    malformed[11] = 0xF0u;
    assert(gsm_ua_tmsi_realloc_cmd_valid(malformed) == 0);
    assert(gsm_ua_tmsi_realloc_cmd_valid(expected) == 1);
    assert(gsm_ua_tmsi_realloc_cmd_valid(0) == 0);
}

static void test_tmsi_complete(void)
{
    /* TMSI Reallocation Complete: MS I-frame 05 1B acknowledging the
     * command above (N(S)=0, N(R)=1: only the accept consumed a BTS
     * sequence step). The BTS accepts and ignores it; anything else on
     * this edge must fail closed without touching BTS state. */
    uint8_t ok[23] = { 0x01, 0x20, 0x09, 0x05, 0x1Bu };
    uint8_t bad[23];

    memset(ok + 5u, 0x2B, sizeof ok - 5u);
    assert(gsm_ua_tmsi_complete_valid(ok) == 1);

    /* LU-accept-shaped network I-frames and RR supervisory frames are
     * not a Complete, even with a 05 1B tail. */
    memcpy(bad, ok, sizeof bad);
    bad[0] = 0x03u; /* network address: wrong direction */
    assert(gsm_ua_tmsi_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[1] = 0x21u; /* RR supervisory, not an I-frame */
    assert(gsm_ua_tmsi_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[2] = 0x0Du; /* LI claims more than the 2-octet Complete */
    assert(gsm_ua_tmsi_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[4] = 0x1Au; /* the command, not the Complete */
    assert(gsm_ua_tmsi_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[3] = 0x06u; /* RR protocol, not MM */
    assert(gsm_ua_tmsi_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[22] = 0x00u; /* stale/partial transport */
    assert(gsm_ua_tmsi_complete_valid(bad) == 0);
    assert(gsm_ua_tmsi_complete_valid(0) == 0);
}

static void test_ciphering_mode_cmd(void)
{
    /* GSM 04.08 9.2.9 Ciphering Mode Command between the LU accept and
     * the TMSI Reallocation Command: MM header (05 35) plus the
     * Ciphering Mode Setting octet (10.5.3.9).  Setting 0x00 starts no
     * ciphering and requests no IMEISV, so the air stays unciphered and
     * the Complete carries no Mobile Identity.  UI frame, like the TMSI
     * command, so the release keeps N(S)=1. */
    static const uint8_t expected[23] = {
        0x03, 0x03, 0x0D, 0x05, 0x35, 0x00,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B,
    };
    uint8_t cmd[23];
    uint8_t malformed[23];

    assert(gsm_ua_build_ciphering_mode_cmd(cmd) == 1);
    assert(!memcmp(cmd, expected, sizeof cmd));

    /* Fail closed: no output on a NULL sink. */
    assert(gsm_ua_build_ciphering_mode_cmd(0) == 0);

    /* Any Ciphering Mode Setting other than "no ciphering" is not
     * encodable here: the BTS never enables A5 on this path. */
    memcpy(malformed, expected, sizeof malformed);
    malformed[5] = 0x01u;
    assert(gsm_ua_ciphering_mode_cmd_valid(malformed) == 0);
    /* An I-frame cannot carry the command: it would consume an N(S)
     * step the release does not budget. */
    memcpy(malformed, expected, sizeof malformed);
    malformed[1] = 0x20u;
    assert(gsm_ua_ciphering_mode_cmd_valid(malformed) == 0);
    assert(gsm_ua_ciphering_mode_cmd_valid(expected) == 1);
    assert(gsm_ua_ciphering_mode_cmd_valid(0) == 0);
}

static void test_sms_ciphering_complete(void)
{
    uint8_t frame[GSM_UA_L2_BYTES] = { 0x01, 0x20, 0x09, 0x06, 0x32 };

    memset(frame + 5, 0x2B, sizeof frame - 5);
    assert(!gsm_ua_sms_ciphering_complete_valid(NULL));
    assert(!gsm_ua_ciphering_complete_valid(frame));
    for (unsigned control = 0; control < 256; ++control) {
        frame[1] = (uint8_t)control;
        assert(gsm_ua_sms_ciphering_complete_valid(frame) ==
               (control == 0x20 || control == 0x30));
    }
    frame[1] = 0x20;
    for (unsigned i = 0; i < sizeof frame; ++i) {
        frame[i] ^= 1;
        assert(!gsm_ua_sms_ciphering_complete_valid(frame));
        frame[i] ^= 1;
    }
    frame[3] = 0x05;
    frame[4] = 0x36;
    assert(!gsm_ua_sms_ciphering_complete_valid(frame));
    assert(gsm_ua_ciphering_complete_valid(frame));
}

static void test_ciphering_complete(void)
{
    /* Ciphering Mode Complete (GSM 04.08 9.2.10): MS I-frame 05 36
     * with no Mobile Identity (none was requested).  The BTS accepts
     * and ignores it, exactly like the TMSI Reallocation Complete;
     * anything else on this edge must fail closed without touching
     * BTS state. */
    uint8_t ok[23] = { 0x01, 0x20, 0x09, 0x05, 0x36u };
    uint8_t bad[23];

    memset(ok + 5u, 0x2B, sizeof ok - 5u);
    assert(gsm_ua_ciphering_complete_valid(ok) == 1);

    /* The command is not the Complete, even with matching framing. */
    memcpy(bad, ok, sizeof bad);
    bad[4] = 0x35u;
    assert(gsm_ua_ciphering_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[0] = 0x03u; /* network address: wrong direction */
    assert(gsm_ua_ciphering_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[1] = 0x21u; /* RR supervisory, not an I-frame */
    assert(gsm_ua_ciphering_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[2] = 0x0Du; /* LI claims more than the 2-octet Complete */
    assert(gsm_ua_ciphering_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[3] = 0x06u; /* RR protocol, not MM */
    assert(gsm_ua_ciphering_complete_valid(bad) == 0);
    memcpy(bad, ok, sizeof bad);
    bad[22] = 0x00u; /* stale/partial transport */
    assert(gsm_ua_ciphering_complete_valid(bad) == 0);
    /* The TMSI Reallocation Complete is a different message. */
    memcpy(bad, ok, sizeof bad);
    bad[4] = 0x1Bu;
    assert(gsm_ua_ciphering_complete_valid(bad) == 0);
    assert(gsm_ua_ciphering_complete_valid(0) == 0);
}

static void test_ciphering_order(void)
{
    /* GSM 04.08 order on the SDCCH/8 downlink: LU accept, then the
     * Ciphering Mode Command on the next block, then the TMSI
     * Reallocation Command on the block after that.  The release
     * orders itself after the TMSI block, hence after both Completes. */
    uint32_t accept_fn = 7752u;
    uint32_t cipher_fn = 0u;
    uint32_t tmsi_fn = 0u;

    assert(gsm_ua_next_sdcch8_block_after(accept_fn, &cipher_fn) == 1);
    assert(cipher_fn ==
           (uint32_t)((accept_fn + GSM_UA_SDCCH8_PERIOD) % GSM_UA_FN_MODULUS));
    assert(gsm_ua_next_sdcch8_block_after(cipher_fn, &tmsi_fn) == 1);
    assert(tmsi_fn ==
           (uint32_t)((cipher_fn + GSM_UA_SDCCH8_PERIOD) % GSM_UA_FN_MODULUS));
    assert(tmsi_fn ==
           (uint32_t)((accept_fn + 2u * GSM_UA_SDCCH8_PERIOD) %
                      GSM_UA_FN_MODULUS));
}

static void test_rr_release_followup(void)
{
    /* Channel Release after a TMSI exchange keeps N(S)=1 (the UI-framed
     * command consumed no sequence step) and acknowledges the Complete
     * with N(R)=1: 03 22 0D 06 0D 00 + fill.  The handset still answers
     * with the standard N(R)=2 acknowledgement, so the admit path is
     * untouched. */
    static const uint8_t expected[23] = {
        0x03, 0x22, 0x0D, 0x06, 0x0D, 0x00,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B,
    };
    uint8_t release[23];
    uint8_t legacy[23];

    assert(gsm_ua_build_rr_release_followup(release) == 1);
    assert(!memcmp(release, expected, sizeof release));
    assert(gsm_ua_build_rr_release_followup(0) == 0);

    /* Only the N(R) bit differs from the legacy release: the frame
     * stays admittable by the existing N(R)=2 edge. */
    assert(gsm_ua_build_rr_release(legacy) == 1);
    assert(legacy[1] == 0x02u && release[1] == 0x22u);
    assert(!memcmp(legacy + 2u, release + 2u, sizeof legacy - 2u));
}

static void test_rr_supervisory(void)
{
    uint8_t rr[GSM_UA_L2_BYTES];
    unsigned i;

    /* SAPI 0, N(R)=3, no poll: 01 61 01 + fill. */
    gsm_ua_build_rr_supervisory(rr, 0u, 3u, 0);
    assert(rr[0] == 0x01u && rr[1] == 0x61u && rr[2] == 0x01u);
    for (i = 3u; i < sizeof rr; ++i)
        assert(rr[i] == 0x2Bu);

    /* SAPI 3, N(R)=7, final: 0D F1 01 + fill. */
    gsm_ua_build_rr_supervisory(rr, 3u, 7u, 1);
    assert(rr[0] == 0x0Du && rr[1] == 0xF1u && rr[2] == 0x01u);
    for (i = 3u; i < sizeof rr; ++i)
        assert(rr[i] == 0x2Bu);

    gsm_ua_build_rr_supervisory(0, 0u, 0u, 0);
}

int main(void)
{
    test_fill_tail();
    test_ua_echo();
    test_ua_vectors_and_rejection();
    test_sdcch_schedule();
    test_lu_accept();
    test_lu_request_classmark_6090();
    test_lu_request_classmark_7110();
    test_lu_request_classmark_5130();
    test_lu_request_classmark_6150_dcs();
    test_rr_ack_and_release();
    test_tmsi_realloc_cmd();
    test_tmsi_complete();
    test_ciphering_mode_cmd();
    test_ciphering_complete();
    test_sms_ciphering_complete();
    test_ciphering_order();
    test_rr_release_followup();
    test_rr_supervisory();
    puts("gsm_ua: SABM echo and SDCCH/8 schedule PASS");
    return 0;
}
