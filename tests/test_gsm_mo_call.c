#include "gsm/l3/gsm_mo_call.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "test_gsm_mo_call_assignment_repost.h"

static void fill(uint8_t *frame)
{
    memset(frame, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
}

static void service_sabm_identity(uint8_t *frame, const uint8_t identity[8])
{
    static const uint8_t prefix[] = {
        0x05u, 0x24u, 0x01u, 0x03u, 0x23u, 0x18u, 0x01u, 0x08u,
    };
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x3fu;
    frame[2] = 0x41u;
    memcpy(frame + 3u, prefix, sizeof prefix);
    memcpy(frame + 11u, identity, 8u);
}

static void service_sabm(uint8_t *frame)
{
    static const uint8_t identity[] = {
        0x29u, 0x80u, 0x10u, 0x00u, 0x00u, 0x00u, 0x00u, 0x10u
    };
    service_sabm_identity(frame, identity);
}

static void assert_service_frame(const uint8_t frame[GSM_MO_CALL_FRAME_BYTES],
                                 int accepted)
{
    GsmMoCall call;
    GsmMoCallResult result;

    gsm_mo_call_init(&call);
    assert(gsm_mo_call_prepare(&call, frame, &result) == accepted);
    if (accepted) {
        assert(result.after == GSM_MO_CALL_WAIT_CIPHER_COMMAND &&
               result.outbound_valid);
    } else {
        assert(result.reason == GSM_MO_CALL_REASON_BAD_MESSAGE &&
               call.state == GSM_MO_CALL_READY);
    }
}

static void assert_service_identity(const uint8_t identity[8], int accepted)
{
    uint8_t frame[GSM_MO_CALL_FRAME_BYTES];

    service_sabm_identity(frame, identity);
    assert_service_frame(frame, accepted);
}

static void service_sabm_classmark(uint8_t *frame, const uint8_t cm[3],
                                   const uint8_t identity[8])
{
    static const uint8_t header[] = { 0x05u, 0x24u, 0x01u, 0x03u };

    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x3fu;
    frame[2] = 0x41u;
    memcpy(frame + 3u, header, sizeof header);
    memcpy(frame + 7u, cm, 3u);
    frame[10] = 0x08u;
    memcpy(frame + 11u, identity, 8u);
}

static void assert_service_classmark(const uint8_t cm[3],
                                     const uint8_t identity[8], int accepted)
{
    uint8_t frame[GSM_MO_CALL_FRAME_BYTES];

    service_sabm_classmark(frame, cm, identity);
    assert_service_frame(frame, accepted);
}

/* Classmark 2 advertises per-phone capabilities (GSM 04.08 10.5.1.6), so
 * any well-formed triple is accepted: 6110 v5.48 sends 23 18 01 while
 * GDB-captured 6150 v5.23 SABM sends 33 18 81 (ES IND + CM3 bits).
 * Only framing violations (spare-0 bit 8 of octet 3, of octet 4 when
 * octet-3 bits 8-6 are not 000, length octets) reject. */
static void test_service_classmark_variants(void)
{
    static const uint8_t cm_6110[] = { 0x23u, 0x18u, 0x01u };
    static const uint8_t cm_6150[] = { 0x33u, 0x18u, 0x81u };
    static const uint8_t cm_phase1[] = { 0x03u, 0x98u, 0x01u };
    static const uint8_t cm_spare3[] = { 0xa3u, 0x18u, 0x01u };
    static const uint8_t cm_spare4[] = { 0x23u, 0x98u, 0x01u };
    static const uint8_t id_6110[] = {
        0x29u, 0x80u, 0x10u, 0x00u, 0x00u, 0x00u, 0x00u, 0x10u
    };
    static const uint8_t id_6150[] = {
        0x59u, 0x50u, 0x10u, 0x00u, 0x00u, 0x00u, 0x00u, 0x10u
    }; /* IMSI 505010000000001, current SIM. */
    uint8_t bad_cm_length[GSM_MO_CALL_FRAME_BYTES];

    assert_service_classmark(cm_6110, id_6110, 1);
    assert_service_classmark(cm_6150, id_6150, 1);
    assert_service_classmark(cm_6110, id_6150, 1);
    assert_service_classmark(cm_6150, id_6110, 1);
    /* Phase-1 revision (octet-3 bits 8-6 = 000): octet-4 bit 8 is
     * ignored per the spec NOTE, so even with it set this accepts. */
    assert_service_classmark(cm_phase1, id_6150, 1);
    assert_service_classmark(cm_spare3, id_6150, 0);
    assert_service_classmark(cm_spare4, id_6150, 0);
    uint8_t even_id[GSM_MO_CALL_FRAME_BYTES];
    service_sabm_classmark(even_id, cm_6150, id_6150);
    even_id[11] &= 0xf7u;
    even_id[18] |= 0xf0u;
    assert_service_frame(even_id, 1);
    even_id[18] &= 0x0fu;
    assert_service_frame(even_id, 0);

    service_sabm_classmark(bad_cm_length, cm_6150, id_6150);
    bad_cm_length[6] = 0x02u; /* Classmark 2 LV length no longer matches. */
    assert_service_frame(bad_cm_length, 0);
}

static void cm_complete(uint8_t *frame)
{
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x20u; /* N(S)=0, N(R)=1 */
    frame[2] = 0x09u;
    frame[3] = 0x06u;
    frame[4] = 0x32u;
}

static void setup_12345(uint8_t *frame, uint8_t ti_pd)
{
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x22u; /* N(S)=1, N(R)=1 */
    frame[2] = 0x21u;
    frame[3] = ti_pd; /* handset transaction direction + transaction id */
    frame[4] = 0x05u; /* CC SETUP */
    frame[5] = 0x5eu;
    frame[6] = 0x04u;
    frame[7] = 0x81u;
    frame[8] = 0x21u;
    frame[9] = 0x43u;
    frame[10] = 0xf5u; /* semi-octets 5, F */
}

#include "test_gsm_mo_call_emergency.h"

/* Live 5110 v5.30 SETUP captured on the native SDCCH.  Its CC message type
 * carries the legal 0x40 flag (0x45), and the bearer-capability IE precedes
 * the called-party BCD IE. */
static void setup_stock_12345(uint8_t *frame)
{
    static const uint8_t info[] = {
        0x03u, 0x45u, 0x04u, 0x04u, 0x60u, 0x02u, 0x00u, 0x81u,
        0x5eu, 0x04u, 0x81u, 0x21u, 0x43u, 0xf5u, 0x15u, 0x01u, 0x01u
    };
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x22u; /* N(S)=1, N(R)=1 */
    frame[2] = 0x45u; /* 17-octet information, EA=1 */
    memcpy(frame + 3u, info, sizeof info);
}

/* Live 6110 v5.48 SETUP captured on the native SDCCH (national-format
 * dial 0412345678: even 10-digit BCD, no F filler).  Same framing as the
 * 5110 stock form above. */
static void setup_stock_national(uint8_t *frame)
{
    static const uint8_t info[] = {
        0x03u, 0x45u, 0x04u, 0x04u, 0x60u, 0x02u, 0x00u, 0x81u,
        0x5eu, 0x06u, 0x81u, 0x40u, 0x21u, 0x43u, 0x65u, 0x87u,
        0x15u, 0x01u, 0x01u
    };
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x22u; /* N(S)=1, N(R)=1 */
    frame[2] = 0x4du; /* 19-octet information, EA=1 */
    memcpy(frame + 3u, info, sizeof info);
}

static void rr_ack(uint8_t *frame, unsigned nr)
{
    fill(frame);
    frame[0] = 0x03u; /* mobile SAPI-0 RR address */
    frame[1] = (uint8_t)(0x01u | ((nr & 7u) << 5));
    frame[2] = 0x01u;
}

static void traffic_sabm(uint8_t *frame)
{
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x3fu;
    frame[2] = 0x01u;
}

static void assignment_complete(uint8_t *frame)
{
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x00u;
    frame[2] = 0x0du;
    frame[3] = 0x06u;
    frame[4] = 0x29u;
    frame[5] = 0x00u;
}

static void connect_ack(uint8_t *frame, uint8_t ti_pd)
{
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x22u; /* N(S)=1, N(R)=1 */
    frame[2] = 0x09u;
    frame[3] = ti_pd;
    frame[4] = 0x0fu;
}

static void connect_ack_control(uint8_t *frame, uint8_t control,
                                uint8_t ti_pd)
{
    connect_ack(frame, ti_pd);
    frame[1] = control;
}

static void disconnect_frame(uint8_t ti_pd, uint8_t control, uint8_t *frame)
{
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = control; /* handset N(S)=2, N(R)=1; P/F mirrors live form */
    frame[2] = 0x15u;
    frame[3] = ti_pd;
    frame[4] = 0x65u;
    frame[5] = 0x02u;
    frame[6] = 0xe0u;
    frame[7] = 0x90u;
}

static void release_complete_frame(uint8_t ti_pd, uint8_t control,
                                    uint8_t *frame)
{
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = control; /* 0x46 first response, 0x56 P=1 retry */
    frame[2] = 0x09u;
    frame[3] = ti_pd;
    frame[4] = 0x2au;
}

static void release_frame(uint8_t ti_pd, uint8_t control,
                          uint8_t *frame)
{
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = control;
    frame[2] = 0x09u;
    frame[3] = ti_pd;
    frame[4] = 0x2du;
}

static void assert_network_release_rejected_unchanged(
    GsmMoCall *call, const uint8_t *frame, GsmMoCallReason reason)
{
    GsmMoCall before;
    GsmMoCallResult result;

    assert(call && frame);
    before = *call;
    assert(!gsm_mo_call_prepare(call, frame, &result));
    assert(result.reason == reason);
    assert(call->state == before.state &&
           call->tx_ns == before.tx_ns && call->rx_ns == before.rx_ns &&
           call->source_sequence == before.source_sequence);
}

static void rr_release_poll(uint8_t *frame)
{
    fill(frame);
    frame[0] = 0x03u;
    frame[1] = 0x61u; /* RR, N(R)=3 */
    frame[2] = 0x01u;
}

static void disc_frame(uint8_t *frame)
{
    fill(frame);
    frame[0] = 0x01u;
    frame[1] = 0x53u;
    frame[2] = 0x01u;
}

#include "test_gsm_mo_call_held_clear.h"
#include "test_gsm_mo_call_csd.h"
#include "test_gsm_mo_call_ss.h"

/* A fresh handset DISCONNECT at the call's live counters must run the
 * normal DISCONNECT/RELEASE exchange: RELEASE prepared, delivery
 * admitted, tail in WAIT_RELEASE_COMPLETE.  type_byte selects the CC
 * message-type form: 0x65 (direction bit set) or the canonical base
 * 0x25 the stock 3310 emits. */
static void assert_handset_disconnect_clears(GsmMoCall *call,
                                             uint8_t type_byte)
{
    GsmMoCallResult result;
    uint8_t u[GSM_MO_CALL_FRAME_BYTES];
    uint8_t control = (uint8_t)(((call->tx_ns & 7u) << 5) |
                                ((call->rx_ns & 7u) << 1));
    unsigned tx = call->tx_ns, rx = call->rx_ns;

    disconnect_frame(0x93u, control, u);
    u[4] = type_byte;
    assert(gsm_mo_call_prepare(call, u, &result));
    assert(result.outbound_valid &&
           result.delivery == GSM_MO_CALL_DELIVERY_RELEASE &&
           result.after == GSM_MO_CALL_WAIT_RELEASE_DELIVERY);
    assert(gsm_mo_call_commit(call, &result));
    assert(call->state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY);
    assert(call->tx_ns == ((tx + 1u) & 7u) &&
           call->rx_ns == ((rx + 1u) & 7u));
    assert(gsm_mo_call_admit_physical_delivery(
               call, GSM_MO_CALL_DELIVERY_RELEASE,
               result.source_sequence));
    assert(call->state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE);
}

/* Handset-initiated clearing before answer: the handset's End key
 * sends DISCONNECT during proceeding, alerting dwell, or assignment.
 * Each state must clear instead of dropping the frame (the leg used
 * to stay up until the relay's offer expiry). */
static void test_handset_disconnect_preanswer(void)
{
    GsmMoCall call;
    GsmMoCallResult result;
    uint8_t u[GSM_MO_CALL_FRAME_BYTES];

    /* Proceeding: no ringing yet. */
    drive_to_proceeding(&call);
    assert_handset_disconnect_clears(&call, 0x65u);

    /* Alerting dwell: ringing in progress.  A non-DISCONNECT frame
     * remains out of order and leaves the call untouched. */
    drive_to_proceeding(&call);
    rr_ack(u, 2u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL);
    {
        GsmMoCall before = call;
        rr_ack(u, 2u);
        assert(!gsm_mo_call_prepare(&call, u, &result));
        assert(result.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);
        assert(!memcmp(&call, &before, sizeof call));
    }
    /* The canonical base form (no direction bit) the stock 3310
     * emits clears the same way. */
    assert_handset_disconnect_clears(&call, 0x25u);

    /* Assignment: bearer not yet admitted. */
    drive_to_proceeding(&call);
    rr_ack(u, 2u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(gsm_mo_call_admit_alerting_dwell(&call));
    assert(gsm_mo_call_prepare_assignment(&call, &result));
    assert(gsm_mo_call_commit(&call, &result));
    assert(call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
           !call.traffic_link_admitted);
    assert_handset_disconnect_clears(&call, 0x65u);

    /* Assignment admitted under MANUAL hold (the live held flow):
     * the withheld ASSIGNMENT COMPLETE is consumed, then the
     * handset's canonical DISCONNECT — first I-frame on the rebased
     * link — runs the FACCH-form RELEASE exchange, and the stock
     * 0x6A RELEASE COMPLETE form is admitted the same way. */
    drive_to_proceeding(&call);
    rr_ack(u, 2u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(gsm_mo_call_admit_alerting_dwell(&call));
    assert(gsm_mo_call_prepare_assignment(&call, &result));
    assert(gsm_mo_call_commit(&call, &result));
    call.answer_hold = 1u;
    traffic_sabm(u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(call.traffic_link_admitted && call.tx_ns == 0u &&
           call.rx_ns == 0u);
    assignment_complete(u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);
    {
        GsmMoCallResult dr;
        uint8_t ctl = (uint8_t)(((call.rx_ns & 7u) << 1) |
                                ((call.tx_ns & 7u) << 5));
        disconnect_frame(0x93u, ctl, u);
        u[4] = 0x25u;
        assert(gsm_mo_call_prepare(&call, u, &dr));
        assert(dr.outbound_valid &&
               dr.delivery == GSM_MO_CALL_DELIVERY_RELEASE &&
               dr.after == GSM_MO_CALL_WAIT_RELEASE_DELIVERY);
        assert(gsm_mo_call_commit(&call, &dr));
        assert(call.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY);
        assert(gsm_mo_call_admit_physical_delivery(
                   &call, GSM_MO_CALL_DELIVERY_RELEASE,
                   dr.source_sequence));
        assert(call.state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE);
        ctl = (uint8_t)(((call.tx_ns & 7u) << 5) |
                        ((call.rx_ns & 7u) << 1));
        release_complete_frame(0x93u, ctl, u);
        u[4] = 0x6au;
        assert(gsm_mo_call_prepare(&call, u, &dr));
        assert(dr.outbound_valid &&
               dr.delivery == GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE &&
               dr.after == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY);
    }
    printf("link-mo: handset disconnect pre-answer ok\n");
}

int main(void)
{
    test_held_network_clear_sequence();
    test_assignment_reply_on_both_bearers();
    test_emergency_setup();
    GsmMoCall call, before;
    GsmMoCallResult result;
    uint8_t u[GSM_MO_CALL_FRAME_BYTES];
    uint8_t frame[GSM_MO_CALL_FRAME_BYTES];
    static const uint8_t current_identity[] = {
        0x59u, 0x50u, 0x10u, 0x00u, 0x00u, 0x00u, 0x00u, 0x10u
    }; /* IMSI 505010000000001, current SIM. */
    static const uint8_t malformed_identity[] = {
        0x59u, 0x50u, 0x10u, 0x00u, 0x00u, 0x00u, 0x00u, 0xFAu
    };
    static const uint8_t mismatched_type[] = {
        0x5Cu, 0x50u, 0x10u, 0x00u, 0x00u, 0x00u, 0x00u, 0x10u
    }; /* TMSI type, not an IMSI CM SERVICE identity. */
    static const uint8_t mismatched_parity[] = {
        0x51u, 0x50u, 0x10u, 0x00u, 0x00u, 0x00u, 0x00u, 0x10u
    }; /* Even flag with no final GSM filler nibble. */
    uint8_t bad_length[GSM_MO_CALL_FRAME_BYTES];

    assert_service_identity(current_identity, 1);
    assert_service_identity(malformed_identity, 0);
    assert_service_identity(mismatched_type, 0);
    assert_service_identity(mismatched_parity, 0);
    service_sabm_identity(bad_length, current_identity);
    bad_length[10] = 0x07u; /* Mobile Identity LV length no longer matches. */
    assert_service_frame(bad_length, 0);
    test_service_classmark_variants();
    gsm_mo_call_init(&call);
    assert(call.state == GSM_MO_CALL_READY);
    assert(call.cipher_algorithm == GSM_MO_CALL_CIPHER_A5_0);
    assert(gsm_mo_call_configure_tch(&call, 1u, 5u, 1u));

    /* Initial SABM must contain the complete native CM SERVICE REQUEST. */
    service_sabm(u);
    before = call;
    assert(gsm_mo_call_prepare(&call, u, &result));
    assert(result.after == GSM_MO_CALL_WAIT_CIPHER_COMMAND &&
           result.outbound_valid && result.outbound[0] == 1u &&
           result.outbound[1] == 0x73u && result.outbound[2] == 0x41u &&
           !memcmp(result.outbound + 3u, u + 3u, 16u));
    assert(!memcmp(&call, &before, sizeof call));
    assert(gsm_mo_call_commit(&call, &result));

    /* CIPHERING MODE COMMAND is an acknowledged network I-frame. */
    assert(gsm_mo_call_prepare_ciphering(&call, &result));
    assert(result.outbound[1] == 0u && result.outbound[2] == 0x0du &&
           result.outbound[3] == 0x06u && result.outbound[4] == 0x35u &&
           result.outbound[5] == 0x00u);
    before = call;
    assert(!memcmp(&call, &before, sizeof call));
    assert(gsm_mo_call_commit(&call, &result));
    assert(call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE && call.tx_ns == 1u);

    cm_complete(u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(result.outbound_valid && result.outbound[1] == 0x21u &&
           result.outbound[3] == GSM_MO_CALL_FILL &&
           call.state == GSM_MO_CALL_WAIT_SETUP);

    /* Stock 8890 includes tag-only CLIR suppression before CC Capabilities. */
    const uint8_t clir_setup[GSM_MO_CALL_FRAME_BYTES] = {
        0x01, 0x32, 0x49, 0x03, 0x45, 0x04, 0x04, 0x60, 0x02, 0x00, 0x81,
        0x5e, 0x04, 0x81, 0x21, 0x43, 0xf5, 0xa1, 0x15, 0x01, 0x01, 0x2b, 0x2b,
    };
    assert(gsm_mo_call_prepare(&call, clir_setup, &result));
    assert(result.after == GSM_MO_CALL_WAIT_PROCEEDING_ACK && result.outbound_valid &&
           result.called_number_valid && !strcmp(result.called_number, "12345"));

    /* NME-3 5.13 A menu 4-1-5 Off requests CLIR on the same SETUP. */
    memcpy(u, clir_setup, sizeof clir_setup);
    u[17] = 0xa2u;
    assert(gsm_mo_call_prepare(&call, u, &result));
    assert(result.after == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
           result.called_number_valid && !strcmp(result.called_number, "12345"));
    u[2] += 4u;
    u[21] = 0xa1u; /* conflicting suppression at end of the message */
    assert(!gsm_mo_call_prepare(&call, u, &result));

    /* Native CC SETUP carries called-party BCD IE 0x5E = 12345. */
    setup_12345(u, 0x93u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(result.called_number_valid && result.called_number_len == 5u &&
           !strcmp(result.called_number, "12345") &&
           result.outbound[3] == 0x13u && result.outbound[4] == 0x02u &&
           call.cc_ti_pd_valid && call.cc_mobile_ti_pd == 0x93u &&
           call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);

    /* Pre-answer network clearing: the same DISCONNECT once SETUP fixed
     * the transaction identity.  Refused without identity (READY,
     * WAIT_SETUP) and once ACTIVE (the ACTIVE prepare owns that). */
    {
        GsmMoCall early, no_ti;
        GsmMoCallResult er;
        uint8_t expect[GSM_MO_CALL_FRAME_BYTES];
        gsm_mo_call_init(&no_ti);
        assert(!gsm_mo_call_prepare_network_disconnect_early(
                   &no_ti, &er) &&
               er.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);
        early = call;
        early.state = GSM_MO_CALL_WAIT_SETUP;
        early.cc_ti_pd_valid = 0u;
        assert(!gsm_mo_call_prepare_network_disconnect_early(
                   &early, &er) &&
               er.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);
        early = call;
        early.state = GSM_MO_CALL_ACTIVE;
        assert(!gsm_mo_call_prepare_network_disconnect_early(
                   &early, &er) &&
               er.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);
        /* Exact bytes from the live counters: I-frame N(S)=tx/N(R)=rx,
         * network TI/PD, base type 0x25, cause 16. */
        early = call;
        assert(gsm_mo_call_prepare_network_disconnect_early(
                   &early, &er) == 1 &&
               er.outbound_valid &&
               er.before == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
               er.after == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
               er.delivery == GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT);
        memset(expect, GSM_MO_CALL_FILL, sizeof expect);
        expect[0] = 0x03u;
        expect[1] = (uint8_t)(((early.tx_ns & 7u) << 1) |
                              ((early.rx_ns & 7u) << 5));
        expect[2] = 0x15u;
        expect[3] = (uint8_t)(early.cc_mobile_ti_pd ^ 0x80u);
        expect[4] = 0x25u;
        expect[5] = 0x02u;
        expect[6] = 0xe0u;
        expect[7] = 0x90u;
        assert(!memcmp(er.outbound, expect, sizeof expect));
        /* Non-mutating until commit; commit consumes the send slot. */
        assert(early.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
               early.cc_ti_pd_valid);
        assert(early.tx_ns == call.tx_ns && early.rx_ns == call.rx_ns);
        {
            unsigned tx = call.tx_ns;
            assert(gsm_mo_call_commit(&early, &er) == 1 &&
                   early.state ==
                       GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
                   early.tx_ns == (unsigned)((tx + 1u) & 7u));
            assert(!gsm_mo_call_admit_physical_delivery(
                       &early, GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT,
                       er.source_sequence - 1u));
            assert(gsm_mo_call_admit_physical_delivery(
                       &early, GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT,
                       er.source_sequence));
            assert(early.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE);
        }
    }

    /* The handset must acknowledge proceeding before alerting is sent. */
    rr_ack(u, 2u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(result.outbound[3] == 0x13u && result.outbound[4] == 0x01u &&
           call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL);
    assert(gsm_mo_call_prepare_assignment(&call, &result));
    assert(!gsm_mo_call_commit(&call, &result));
    assert(call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL);
    assert(!gsm_mo_call_build_connect(&call, frame));

    /* The physical adapter owns the approximately three-second dwell. */
    assert(gsm_mo_call_admit_alerting_dwell(&call));
    assert(gsm_mo_call_prepare_assignment(&call, &result));
    assert(result.outbound[3] == 0x06u && result.outbound[4] == 0x2eu &&
           result.outbound[5] == 0x09u && result.outbound[6] == 0xa0u &&
           result.outbound[7] == 0x01u);
    assert(gsm_mo_call_commit(&call, &result));
    assert(call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);

    /* Empty traffic SABM receives UA and rebases LAPDm sequence space. */
    traffic_sabm(u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(result.rebase_traffic && result.outbound[1] == 0x73u);
    assert(call.state == GSM_MO_CALL_WAIT_ASSIGNMENT && call.tx_ns == 0u &&
           call.rx_ns == 0u && call.traffic_link_admitted);

    assignment_complete(u);
    assert(gsm_mo_call_step(&call, u, &result));
    assert(result.outbound[1] == 0x20u && result.outbound[3] == 0x13u &&
           result.outbound[4] == 0x07u &&
           call.state == GSM_MO_CALL_WAIT_CONNECT_ACK);
    assert(gsm_mo_call_build_connect(&call, frame));
    assert(!memcmp(frame, result.outbound, sizeof frame));

    test_mo_assignment_repost_waiting_connect(&call);
    test_mo_connect_wait_clearing(&call);

    /* ACTIVE is committed only after physical CONNECT ACKNOWLEDGE. */
    connect_ack(u, 0x93u);
    before = call;
    assert(gsm_mo_call_prepare(&call, u, &result));
    assert(result.outbound_valid && result.after == GSM_MO_CALL_ACTIVE &&
           result.outbound[0] == 0x01u && result.outbound[1] == 0x41u &&
           result.outbound[2] == 0x01u &&
           result.outbound[3] == GSM_MO_CALL_FILL);
    assert(!memcmp(&call, &before, sizeof call));

    /* A handset T200 retry (CONNECT ACK control 0x32) gets RR/F=1 while
     * still leaving WAIT_CONNECT_ACK untouched until physical RR delivery. */
    {
        GsmMoCall retry_call = call;
        GsmMoCallResult retry_result;
        connect_ack_control(u, 0x32u, 0x93u);
        before = retry_call;
        assert(gsm_mo_call_prepare(&retry_call, u, &retry_result) &&
               retry_result.outbound_valid &&
               retry_result.outbound[0] == 0x01u &&
               retry_result.outbound[1] == 0x51u &&
               retry_result.outbound[2] == 0x01u &&
               !memcmp(&retry_call, &before, sizeof retry_call));
    }
    assert(gsm_mo_call_commit(&call, &result));
    assert(call.state == GSM_MO_CALL_ACTIVE);
    /* A repost of the CONNECT ACK N(S) re-acks: N(R) follows V(R), the
     * state does not move and a consumed N(S) is not consumed twice. */
    {
        unsigned up_ns = (unsigned)((u[1] >> 1) & 7u);
        unsigned up_pf = (unsigned)((u[1] >> 4) & 1u);
        unsigned rx_before = call.rx_ns;
        unsigned is_new = (up_ns == rx_before) ? 1u : 0u;
        unsigned expect_nr = (rx_before + is_new) & 7u;
        assert(gsm_mo_call_step(&call, u, &result) &&
               result.outbound_valid &&
               result.after == GSM_MO_CALL_ACTIVE &&
               result.delivery == GSM_MO_CALL_DELIVERY_RR_ACK &&
               result.outbound[0] == 0x01u &&
               result.outbound[1] ==
                   (uint8_t)(0x01u | (expect_nr << 5) | (up_pf << 4)) &&
               result.outbound[2] == 0x01u);
        assert(call.state == GSM_MO_CALL_ACTIVE && call.rx_ns == expect_nr);
    }

    /* Live 3310 voice-mode DTMF (I-frame, L3 `03 75 2C 31`): not a
     * DISCONNECT, but LAPDm still owes an RR ack or the handset V(A)
     * wedges behind it and a queued DISCONNECT never transmits. Runs on
     * a copy so later tests keep their counter expectations. */
    {
        GsmMoCall dtmf_call = call;
        uint8_t dtmf[GSM_MO_CALL_FRAME_BYTES];
        unsigned ack_nr;
        fill(dtmf);
        dtmf[0] = 0x01u;
        dtmf[1] = (uint8_t)(((dtmf_call.tx_ns & 7u) << 5) |
                            ((dtmf_call.rx_ns & 7u) << 1));
        dtmf[2] = 0x11u; /* length 4, EA set, M clear */
        dtmf[3] = dtmf_call.cc_mobile_ti_pd;
        dtmf[4] = 0x75u;
        dtmf[5] = 0x2cu;
        dtmf[6] = 0x31u;
        assert(gsm_mo_call_prepare(&dtmf_call, dtmf, &result));
        assert(result.outbound_valid &&
               result.after == GSM_MO_CALL_ACTIVE &&
               result.delivery == GSM_MO_CALL_DELIVERY_RR_ACK);
        ack_nr = (unsigned)(((dtmf_call.rx_ns & 7u) + 1u) & 7u);
        assert(result.outbound[0] == 0x01u &&
               result.outbound[1] == (uint8_t)(0x01u | (ack_nr << 5)) &&
               result.outbound[2] == 0x01u);
        assert(gsm_mo_call_commit(&dtmf_call, &result));
        assert(dtmf_call.state == GSM_MO_CALL_ACTIVE &&
               dtmf_call.rx_ns == ack_nr);
        /* Retransmission of the consumed N(S) re-acks without advancing. */
        assert(gsm_mo_call_prepare(&dtmf_call, dtmf, &result));
        assert(result.outbound_valid &&
               result.after == GSM_MO_CALL_ACTIVE &&
               result.delivery == GSM_MO_CALL_DELIVERY_RR_ACK &&
               result.outbound[1] == (uint8_t)(0x01u | (ack_nr << 5)));
        assert(gsm_mo_call_commit(&dtmf_call, &result));
        assert(dtmf_call.rx_ns == ack_nr);
    }

    /* Live stock 5110 form: TI/PD=03 and P/F=1 (01 34 ...).  The network
     * mirrors P/F and flips only the transaction direction (83). */
    {
        GsmMoCall live = call;
        live.cc_mobile_ti_pd = 0x03u;
        disconnect_frame(0x03u, 0x34u, u);
        assert(gsm_mo_call_prepare(&live, u, &result) &&
               result.outbound_valid && result.outbound[0] == 0x03u &&
               result.outbound[1] == 0x72u && result.outbound[2] == 0x09u &&
               result.outbound[3] == 0x83u && result.outbound[4] == 0x2du);
    }

    /* O2 network-initiated teardown mirrors the physical clear sequence:
     * DISCONNECT, handset RELEASE, RELEASE COMPLETE, Channel Release, then
     * DISC/UA.  Every network block remains behind its delivery token. */
    {
        GsmMoCall net = call;
        unsigned seq;
        assert(gsm_mo_call_prepare_network_disconnect(&net, &result) &&
               result.outbound[0] == 0x03u && result.outbound[1] == 0x42u &&
               result.outbound[2] == 0x15u && result.outbound[3] == 0x13u &&
               result.outbound[4] == 0x25u && result.outbound[5] == 0x02u &&
               result.outbound[6] == 0xe0u && result.outbound[7] == 0x90u &&
               result.delivery == GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT &&
               result.after == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY);
        seq = result.source_sequence;
        assert(gsm_mo_call_commit(&net, &result) && net.tx_ns == 2u && net.rx_ns == 2u);
        assert(!gsm_mo_call_admit_physical_delivery(
                   &net, GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT, seq - 1u));
        assert(gsm_mo_call_admit_physical_delivery(
                   &net, GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT, seq));
        assert(net.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE);

        /* NSE-1 first acknowledges the network I-frame with a supervisory RR
         * (`03 41 01`).  This is transport evidence only: the network does
         * not mirror it, consume CC N(S), or allocate a source sequence. */
        rr_ack(u, net.tx_ns);
        before = net;
        assert(gsm_mo_call_prepare(&net, u, &result) && result.supervisory &&
               !result.outbound_valid &&
               result.delivery == GSM_MO_CALL_DELIVERY_NONE &&
               result.source_sequence == net.source_sequence &&
               result.after == GSM_MO_CALL_WAIT_NETWORK_RELEASE);
        assert(!memcmp(&net, &before, sizeof net));
        assert(gsm_mo_call_commit(&net, &result));
        assert(!memcmp(&net, &before, sizeof net));
        rr_ack(u, (net.tx_ns + 1u) & 7u);
        assert_network_release_rejected_unchanged(
            &net, u, GSM_MO_CALL_REASON_BAD_SEQUENCE);
        rr_ack(u, net.tx_ns);
        u[1] = 0x05u; /* RNR/S-format, not RR. */
        assert_network_release_rejected_unchanged(
            &net, u, GSM_MO_CALL_REASON_BAD_CONTROL);

        /* The handset RELEASE must consume exactly the current receive and
         * transmit slots.  Rejections are pure: no state, LAPDm counter, or
         * source-sequence reservation may leak from malformed input. */
        release_frame(0x93u, 0x42u, u); /* wrong N(S), N(R)=2 */
        assert_network_release_rejected_unchanged(
            &net, u, GSM_MO_CALL_REASON_BAD_MESSAGE);
        release_frame(0x93u, 0x24u, u); /* wrong N(R), N(S)=2 */
        assert_network_release_rejected_unchanged(
            &net, u, GSM_MO_CALL_REASON_BAD_MESSAGE);
        release_frame(0x93u, 0x52u, u); /* P/F=1 but wrong N(S) */
        assert_network_release_rejected_unchanged(
            &net, u, GSM_MO_CALL_REASON_BAD_MESSAGE);
        release_frame(0x93u, 0x45u, u); /* unsupported non-I control shape */
        assert_network_release_rejected_unchanged(
            &net, u, GSM_MO_CALL_REASON_BAD_CONTROL);
        release_frame(0x13u, 0x44u, u); /* wrong transaction direction */
        assert_network_release_rejected_unchanged(
            &net, u, GSM_MO_CALL_REASON_BAD_MESSAGE);

        /* Stock NSE-1 encodes the mobile-send direction in octet bit 7
         * (0x40) of the RELEASE message type (0x6D).  The N(SD)=0 base 0x2D
         * form remains valid. */
        release_frame(0x93u, 0x44u, u);
        u[4] = 0x6du;
        assert(gsm_mo_call_prepare(&net, u, &result) &&
               result.delivery == GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE &&
               result.outbound[4] == 0x2au);
        u[4] = 0x6eu; /* Wrong CC base type must still fail closed. */
        assert_network_release_rejected_unchanged(
            &net, u, GSM_MO_CALL_REASON_BAD_MESSAGE);

        release_frame(0x93u, 0x44u, u);
        assert(gsm_mo_call_prepare(&net, u, &result) &&
               result.outbound[1] == 0x64u && result.outbound[2] == 0x09u &&
               result.outbound[3] == 0x13u && result.outbound[4] == 0x2au &&
               result.delivery == GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE &&
               result.after == GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY);
        seq = result.source_sequence;
        assert(gsm_mo_call_commit(&net, &result) && net.tx_ns == 3u && net.rx_ns == 3u);
        assert(!gsm_mo_call_admit_physical_delivery(
                   &net, GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE, seq - 1u));
        assert(gsm_mo_call_admit_physical_delivery(
                   &net, GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE, seq));
        assert(net.state == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE);
        /* RELEASE COMPLETE used N(S)=2. A stale N(S)=1 provokes REJ(3)
         * on the 3310. Channel Release must carry N(S)=3 and N(R)=3. */
        assert(gsm_mo_call_prepare_network_channel_release(&net, &result) &&
               result.outbound[0] == 0x03u && result.outbound[1] == 0x66u &&
               result.outbound[2] == 0x0du && result.outbound[3] == 0x06u &&
               result.outbound[4] == 0x0du && result.outbound[5] == 0x00u &&
               result.delivery == GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE);
        seq = result.source_sequence;
        assert(gsm_mo_call_commit(&net, &result));
        assert(gsm_mo_call_admit_physical_delivery(
                   &net, GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE, seq));
        assert(net.state == GSM_MO_CALL_WAIT_DISC);
        disc_frame(u);
        assert(gsm_mo_call_prepare(&net, u, &result) &&
               result.delivery == GSM_MO_CALL_DELIVERY_UA);
        seq = result.source_sequence;
        assert(gsm_mo_call_commit(&net, &result));
        assert(gsm_mo_call_admit_ua_delivery(&net, seq));
        assert(net.state == GSM_MO_CALL_RELEASED);
    }

    /* O2 handset-initiated teardown: every network action is held behind an
     * explicit physical-delivery ledger token. */
    disconnect_frame(0x93u, 0x24u, u);
    before = call;
    assert(gsm_mo_call_prepare(&call, u, &result) && result.outbound_valid &&
           result.after == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
           result.delivery == GSM_MO_CALL_DELIVERY_RELEASE &&
           result.outbound[0] == 0x03u && result.outbound[1] == 0x62u &&
           result.outbound[2] == 0x09u && result.outbound[3] == 0x13u &&
           result.outbound[4] == 0x2du &&
           !memcmp(&call, &before, sizeof call));
    {
        unsigned release_seq = result.source_sequence;
        assert(gsm_mo_call_commit(&call, &result));
        assert(call.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
               call.pending_delivery == GSM_MO_CALL_DELIVERY_RELEASE &&
               call.tx_ns == 2u && call.rx_ns == 3u);
        /* LAPDm checkpoint recovery at WAIT_RELEASE_DELIVERY: the NSE-1
         * T200-reposts DISCONNECT (duplicate consumed N(S)=2, P=1:
         * 0x54) while our RELEASE I-frame is unacknowledged.  The
         * handset may be in GSM 04.06 timer-recovery, where V(A)
         * advances ONLY on an F=1 RESPONSE: the network answers the
         * poll with RR response 01 71 01 (addr 0x01, N(R)=3, F=1),
         * still routed behind the RELEASE delivery token so the
         * teardown DL keeps its clean-span policy.  LAPDm counters
         * do not advance on a duplicate and the stale token dies. */
        {
            GsmMoCall poll = call;
            GsmMoCall poll_before = call;
            GsmMoCallResult poll_result;
            unsigned poll_seq, poll_seq2;
            disconnect_frame(0x93u, 0x54u, u);
            assert(gsm_mo_call_prepare(&poll, u, &poll_result) &&
                   poll_result.outbound_valid &&
                   poll_result.delivery == GSM_MO_CALL_DELIVERY_RELEASE &&
                   poll_result.after ==
                       GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
                   poll_result.outbound[0] == 0x01u &&
                   poll_result.outbound[1] == 0x71u &&
                   poll_result.outbound[2] == 0x01u &&
                   poll_result.outbound[3] == GSM_MO_CALL_FILL &&
                   !memcmp(&poll, &poll_before, sizeof poll));
            poll_seq = poll_result.source_sequence;
            assert(poll_seq != release_seq);
            assert(gsm_mo_call_commit(&poll, &poll_result));
            assert(poll.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
                   poll.tx_ns == 2u && poll.rx_ns == 3u &&
                   poll.pending_delivery ==
                       GSM_MO_CALL_DELIVERY_RELEASE &&
                   poll.pending_delivery_sequence == poll_seq);
            assert(!gsm_mo_call_admit_release_delivery(&poll,
                                                       release_seq));
            /* Recovery reposts until the F=1 response lands: a second
             * identical poll is answered with a fresh RR + token. */
            disconnect_frame(0x93u, 0x54u, u);
            assert(gsm_mo_call_prepare(&poll, u, &poll_result) &&
                   poll_result.outbound_valid &&
                   poll_result.delivery == GSM_MO_CALL_DELIVERY_RELEASE &&
                   poll_result.after ==
                       GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
                   poll_result.outbound[0] == 0x01u &&
                   poll_result.outbound[1] == 0x71u &&
                   poll_result.outbound[2] == 0x01u);
            poll_seq2 = poll_result.source_sequence;
            assert(poll_seq2 != poll_seq);
            assert(gsm_mo_call_commit(&poll, &poll_result));
            assert(poll.pending_delivery_sequence == poll_seq2);
            assert(!gsm_mo_call_admit_release_delivery(&poll, poll_seq));
            assert(gsm_mo_call_admit_release_delivery(&poll, poll_seq2));
            assert(poll.state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE);
        }
        /* The P=0 duplicate re-air takes the same path with F=0. */
        {
            GsmMoCall poll = call;
            GsmMoCallResult poll_result;
            disconnect_frame(0x93u, 0x44u, u);
            assert(gsm_mo_call_prepare(&poll, u, &poll_result) &&
                   poll_result.outbound_valid &&
                   poll_result.outbound[0] == 0x03u &&
                   poll_result.outbound[1] == 0x62u &&
                   poll_result.outbound[2] == 0x09u &&
                   poll_result.after ==
                       GSM_MO_CALL_WAIT_RELEASE_DELIVERY);
        }
        /* A poll the phone has not acknowledged (N(R)=1: our RELEASE
         * unseen) still fails closed until physical delivery. */
        {
            GsmMoCall unseen = call;
            GsmMoCall unseen_before = call;
            disconnect_frame(0x93u, 0x34u, u); /* N(S)=2, N(R)=1, P=1 */
            assert(!gsm_mo_call_prepare(&unseen, u, &result));
            assert(result.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER &&
                   !memcmp(&unseen, &unseen_before, sizeof unseen));
        }
        disconnect_frame(0x93u, 0x24u, u); /* restore the boundary fixture */
        /* WRD valid-RC accept: the handset RELEASE COMPLETE (N(S)=3,
         * N(R)=2: our RELEASE N(S)=1 acked) advances V(A) even though
         * our DL books still show RELEASE unacknowledged.  The network
         * answers with Channel Release behind a fresh delivery token;
         * the stale RELEASE token dies. */
        {
            GsmMoCall rc = call;
            GsmMoCall rc_before = call;
            GsmMoCallResult rc_result;
            unsigned rc_seq;
            release_complete_frame(0x93u, 0x46u, u);
            assert(gsm_mo_call_prepare(&rc, u, &rc_result) &&
                   rc_result.outbound_valid &&
                   rc_result.delivery ==
                       GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE &&
                   rc_result.after ==
                       GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
                   rc_result.outbound[0] == 0x03u &&
                   rc_result.outbound[1] == 0x84u &&
                   rc_result.outbound[2] == 0x0du &&
                   rc_result.outbound[3] == 0x06u &&
                   rc_result.outbound[4] == 0x0du &&
                   rc_result.outbound[5] == 0x00u &&
                   !memcmp(&rc, &rc_before, sizeof rc));
            rc_seq = rc_result.source_sequence;
            assert(rc_seq != release_seq);
            assert(gsm_mo_call_commit(&rc, &rc_result));
            assert(rc.state ==
                       GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
                   rc.tx_ns == 3u && rc.rx_ns == 4u &&
                   rc.pending_delivery ==
                       GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE &&
                   rc.pending_delivery_sequence == rc_seq);
            assert(!gsm_mo_call_admit_release_delivery(&rc, release_seq));
            assert(!gsm_mo_call_admit_channel_release_delivery(&rc,
                                                               release_seq));
            assert(gsm_mo_call_admit_channel_release_delivery(&rc, rc_seq));
            assert(rc.state == GSM_MO_CALL_WAIT_DISC);
        }
        /* A RELEASE COMPLETE that does not ack our RELEASE (N(R)=3)
         * still fails closed at WRD with no state, counter, or token
         * leak. */
        {
            GsmMoCall bad = call;
            GsmMoCall bad_before = call;
            release_complete_frame(0x93u, 0x66u, u); /* N(S)=3, N(R)=3 */
            assert(!gsm_mo_call_prepare(&bad, u, &result));
            assert(result.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER &&
                   !memcmp(&bad, &bad_before, sizeof bad));
        }
        /* Decoding another uplink before physical RELEASE delivery cannot
         * cross the boundary.  A stale/wrong ledger token is also rejected. */
        assert(!gsm_mo_call_step(&call, u, &result) &&
               result.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);
        assert(!gsm_mo_call_admit_release_delivery(&call, release_seq - 1u));
        assert(gsm_mo_call_admit_release_delivery(&call, release_seq));
        assert(call.state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE);

        /* LAPDm checkpoint recovery at WAIT_RELEASE_COMPLETE: the same
         * T200-reposted DISCONNECT poll steps back behind a fresh
         * RELEASE delivery token carrying the RR response (counters
         * unchanged); the stale token dies and RELEASE COMPLETE is
         * still accepted once the retransmitted delivery lands. */
        {
            GsmMoCall wrc = call;
            GsmMoCall wrc_before = call;
            GsmMoCallResult wrc_result;
            unsigned wrc_seq;
            disconnect_frame(0x93u, 0x54u, u);
            assert(gsm_mo_call_prepare(&wrc, u, &wrc_result) &&
                   wrc_result.outbound_valid &&
                   wrc_result.delivery == GSM_MO_CALL_DELIVERY_RELEASE &&
                   wrc_result.after ==
                       GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
                   wrc_result.outbound[0] == 0x01u &&
                   wrc_result.outbound[1] == 0x71u &&
                   wrc_result.outbound[2] == 0x01u &&
                   wrc_result.outbound[3] == GSM_MO_CALL_FILL &&
                   !memcmp(&wrc, &wrc_before, sizeof wrc));
            wrc_seq = wrc_result.source_sequence;
            assert(gsm_mo_call_commit(&wrc, &wrc_result));
            assert(wrc.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
                   wrc.tx_ns == 2u && wrc.rx_ns == 3u &&
                   wrc.pending_delivery ==
                       GSM_MO_CALL_DELIVERY_RELEASE &&
                   wrc.pending_delivery_sequence == wrc_seq);
            assert(gsm_mo_call_admit_release_delivery(&wrc, wrc_seq));
            assert(wrc.state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE);
            release_complete_frame(0x93u, 0x56u, u);
            assert(gsm_mo_call_prepare(&wrc, u, &wrc_result) &&
                   wrc_result.after ==
                       GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY);
        }

        /* The 0x56 Release Complete retry is accepted as the same first
         * handset I-frame. The numbered Channel Release sets the poll bit. */
        release_complete_frame(0x93u, 0x56u, u);
        assert(gsm_mo_call_prepare(&call, u, &result) && result.outbound_valid &&
               result.after == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
               result.delivery == GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE &&
               result.outbound[0] == 0x03u && result.outbound[1] == 0x94u &&
               result.outbound[2] == 0x0du && result.outbound[3] == 0x06u &&
               result.outbound[4] == 0x0du && result.outbound[5] == 0x00u);
        {
            unsigned channel_seq = result.source_sequence;
            assert(gsm_mo_call_commit(&call, &result));
            assert(call.state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
                   call.tx_ns == 3u && call.rx_ns == 4u);
            /* LAPDm checkpoint recovery: the NSE-1 T200-reposts RELEASE
             * COMPLETE (duplicate consumed N(S)=3, P=1: 0x56) while our
             * Channel Release is still undelivered (C2 DL burst loss).
             * The network repeats the outstanding numbered
             * frame (byte-identical); LAPDm counters do not advance on
             * a duplicate and the stale first-delivery token dies. */
            {
                GsmMoCall rtx = call;
                GsmMoCall rtx_before = call;
                GsmMoCallResult rtx_result;
                unsigned rtx_seq;
                uint8_t rtx_expect[GSM_MO_CALL_FRAME_BYTES];
                fill(rtx_expect);
                rtx_expect[0] = 0x03u;
                rtx_expect[1] = 0x94u;
                rtx_expect[2] = 0x0du;
                rtx_expect[3] = 0x06u;
                rtx_expect[4] = 0x0du;
                rtx_expect[5] = 0x00u;
                release_complete_frame(0x93u, 0x56u, u);
                assert(gsm_mo_call_prepare(&rtx, u, &rtx_result) &&
                       rtx_result.outbound_valid &&
                       rtx_result.delivery ==
                           GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE &&
                       rtx_result.after ==
                           GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
                       !memcmp(rtx_result.outbound, rtx_expect,
                               sizeof rtx_expect) &&
                       !memcmp(&rtx, &rtx_before, sizeof rtx));
                rtx_seq = rtx_result.source_sequence;
                assert(rtx_seq != channel_seq);
                assert(gsm_mo_call_commit(&rtx, &rtx_result));
                assert(rtx.state ==
                           GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
                       rtx.tx_ns == 3u && rtx.rx_ns == 4u &&
                       rtx.pending_delivery ==
                           GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE &&
                       rtx.pending_delivery_sequence == rtx_seq);
                assert(!gsm_mo_call_admit_channel_release_delivery(
                           &rtx, channel_seq));
                assert(gsm_mo_call_admit_channel_release_delivery(
                           &rtx, rtx_seq));
                assert(rtx.state == GSM_MO_CALL_WAIT_DISC);
            }
            /* A P=0 duplicate preserves both numbers with the poll bit clear. */
            {
                GsmMoCall rtx = call;
                GsmMoCallResult rtx_result;
                release_complete_frame(0x93u, 0x46u, u);
                assert(gsm_mo_call_prepare(&rtx, u, &rtx_result) &&
                       rtx_result.outbound_valid &&
                       rtx_result.outbound[0] == 0x03u &&
                       rtx_result.outbound[1] == 0x84u &&
                       rtx_result.outbound[2] == 0x0du &&
                       rtx_result.after ==
                           GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY);
            }
            /* Anything but the exact duplicate still fails closed with
             * no state, counter, or token leak. */
            {
                GsmMoCall bad = call;
                GsmMoCall bad_before = call;
                release_complete_frame(0x93u, 0x76u, u); /* N(R)=3 */
                assert(!gsm_mo_call_prepare(&bad, u, &result));
                assert(result.reason == GSM_MO_CALL_REASON_BAD_MESSAGE &&
                       !memcmp(&bad, &bad_before, sizeof bad));
                disc_frame(u);
                assert(!gsm_mo_call_prepare(&bad, u, &result));
                assert(result.reason == GSM_MO_CALL_REASON_BAD_CONTROL &&
                       !memcmp(&bad, &bad_before, sizeof bad));
            }
            assert(!gsm_mo_call_admit_channel_release_delivery(&call,
                                                                channel_seq - 1u));
            assert(gsm_mo_call_admit_channel_release_delivery(&call,
                                                               channel_seq));
            assert(call.state == GSM_MO_CALL_WAIT_DISC);
        }

        /* Optional handset RR is a supervisory no-op: it must not allocate a
         * source sequence or make RELEASED reachable. */
        rr_release_poll(u);
        assert(gsm_mo_call_prepare(&call, u, &result) && result.supervisory &&
               !result.outbound_valid && result.source_sequence == call.source_sequence &&
               result.after == GSM_MO_CALL_WAIT_DISC);
        assert(gsm_mo_call_commit(&call, &result) &&
               call.state == GSM_MO_CALL_WAIT_DISC);

        disc_frame(u);
        assert(gsm_mo_call_prepare(&call, u, &result) && result.outbound_valid &&
               result.delivery == GSM_MO_CALL_DELIVERY_UA &&
               result.after == GSM_MO_CALL_WAIT_UA_DELIVERY &&
               result.outbound[0] == 0x01u && result.outbound[1] == 0x73u &&
               result.outbound[2] == 0x01u);
        {
            unsigned ua_seq = result.source_sequence;
            assert(gsm_mo_call_commit(&call, &result));
            assert(call.state == GSM_MO_CALL_WAIT_UA_DELIVERY);
            /* No early RELEASED and no replay/stale delivery acceptance. */
            assert(!gsm_mo_call_admit_ua_delivery(&call, ua_seq - 1u));
            assert(call.state == GSM_MO_CALL_WAIT_UA_DELIVERY);
            /* Live 3310 T200 repost: our UA crossed a downlink the handset
             * DSP missed while exiting voice, so the phone reposts DISC.
             * Answer with a fresh UA (same bytes) instead of going mute;
             * the repost also re-arms the delivery token.  Runs on a copy
             * so the delivery-acceptance assertions below keep their
             * original token. */
            {
                GsmMoCall repost = call;
                disc_frame(u);
                assert(gsm_mo_call_prepare(&repost, u, &result) &&
                       result.outbound_valid &&
                       result.delivery == GSM_MO_CALL_DELIVERY_UA &&
                       result.after == GSM_MO_CALL_WAIT_UA_DELIVERY &&
                       result.outbound[0] == 0x01u &&
                       result.outbound[1] == 0x73u &&
                       result.outbound[2] == 0x01u);
                assert(gsm_mo_call_commit(&repost, &result));
                assert(repost.state == GSM_MO_CALL_WAIT_UA_DELIVERY);
                /* UA quiet guard: fires from WAIT_UA_DELIVERY after the
                 * scheduler's quiet period, fail-closed elsewhere. */
                assert(!gsm_mo_call_admit_ua_guard(0));
                {
                    GsmMoCall guarded = repost;
                    guarded.state = GSM_MO_CALL_WAIT_DISC;
                    assert(!gsm_mo_call_admit_ua_guard(&guarded));
                    assert(guarded.state == GSM_MO_CALL_WAIT_DISC);
                    guarded = repost;
                    assert(gsm_mo_call_admit_ua_guard(&guarded));
                    assert(guarded.state == GSM_MO_CALL_RELEASED);
                }
                assert(gsm_mo_call_admit_ua_delivery(&repost,
                                                     result.source_sequence));
                assert(repost.state == GSM_MO_CALL_RELEASED);
            }
            assert(gsm_mo_call_admit_ua_delivery(&call, ua_seq));
            assert(call.state == GSM_MO_CALL_RELEASED);
            assert(!gsm_mo_call_admit_ua_delivery(&call, ua_seq));
            assert(!gsm_mo_call_admit_ua_guard(&call));
        }
    }

    /* A5/1 is retained as an explicit pre-call policy for a future
     * authenticated/Kc-backed endpoint; it is never selected implicitly. */
    {
        GsmMoCall a5_1;
        gsm_mo_call_init(&a5_1);
        assert(gsm_mo_call_configure_tch(&a5_1, 1u, 5u, 1u));
        assert(gsm_mo_call_configure_ciphering(&a5_1,
                                               GSM_MO_CALL_CIPHER_A5_1));
        assert(!gsm_mo_call_configure_ciphering(&a5_1,
                                                (GsmMoCallCipherAlgorithm)2));
        service_sabm(u);
        assert(gsm_mo_call_step(&a5_1, u, &result));
        assert(gsm_mo_call_prepare_ciphering(&a5_1, &result) &&
               result.outbound[3] == 0x06u && result.outbound[4] == 0x35u &&
               result.outbound[5] == 0x01u);
        assert(!gsm_mo_call_configure_ciphering(&a5_1,
                                                GSM_MO_CALL_CIPHER_A5_0));
    }

    /* Regression for the stock 5110 SETUP layout (PD/TI=03, type=45,
     * bearer capability before called-party number). */
    {
        GsmMoCall stock, wait_setup, wait_proceeding;
        uint8_t bad[GSM_MO_CALL_FRAME_BYTES];

        gsm_mo_call_init(&stock);
        assert(gsm_mo_call_configure_called_number(&stock, "12345"));
        assert(gsm_mo_call_configure_tch(&stock, 1u, 5u, 1u));
        service_sabm(u);
        assert(gsm_mo_call_step(&stock, u, &result));
        assert(gsm_mo_call_prepare_ciphering(&stock, &result));
        assert(gsm_mo_call_commit(&stock, &result));
        cm_complete(u);
        assert(gsm_mo_call_step(&stock, u, &result));
        assert(stock.state == GSM_MO_CALL_WAIT_SETUP);

        setup_stock_12345(u);
        wait_setup = stock;
        assert(gsm_mo_call_step(&stock, u, &result));
        assert(result.called_number_valid &&
               !strcmp(result.called_number, "12345") &&
               result.outbound[3] == 0x83u && result.outbound[4] == 0x02u &&
               stock.cc_mobile_ti_pd == 0x03u);

        /* Stock mobile RR uses address 0x03.  Keep the pre-RR state to
         * ensure a direction-swapped 0x01 frame is rejected without
         * consuming the proceeding transaction. */
        wait_proceeding = stock;
        rr_ack(bad, 2u);
        bad[0] = 0x01u;
        assert(!gsm_mo_call_step(&wait_proceeding, bad, &result));
        assert(result.reason == GSM_MO_CALL_REASON_BAD_ADDRESS &&
               wait_proceeding.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);

        rr_ack(u, 2u);
        assert(gsm_mo_call_step(&stock, u, &result));
        assert(result.outbound_valid && result.outbound[0] == 0x03u &&
               result.outbound[1] == 0x44u && result.outbound[2] == 0x09u &&
               result.outbound[3] == 0x83u && result.outbound[4] == 0x01u &&
               stock.state == GSM_MO_CALL_WAIT_ALERTING_DWELL);

        /* Restore the SETUP fixture for the malformed-message cases below. */
        setup_stock_12345(u);
        memcpy(bad, u, sizeof bad);
        bad[3] = 0x05u; /* wrong protocol discriminator */
        assert(!gsm_mo_call_step(&wait_setup, bad, &result));
        memcpy(bad, u, sizeof bad);
        bad[4] = 0x46u; /* wrong CC message type (mask 0xBF) */
        wait_setup = stock;
        wait_setup.state = GSM_MO_CALL_WAIT_SETUP;
        assert(!gsm_mo_call_step(&wait_setup, bad, &result));
        memcpy(bad, u, sizeof bad);
        bad[14] = 0x31u; /* called number no longer 12345 */
        wait_setup = stock;
        wait_setup.state = GSM_MO_CALL_WAIT_SETUP;
        assert(!gsm_mo_call_step(&wait_setup, bad, &result));
    }

    test_segmented_csd_setup();
    test_modem_csd_setup();

    /* Strict malformed/fill and ordering rejection. */
    gsm_mo_call_init(&call);
    gsm_mo_call_configure_tch(&call, 1u, 5u, 1u);
    service_sabm(u);
    u[22] = 0u;
    assert(!gsm_mo_call_step(&call, u, &result) &&
           result.reason == GSM_MO_CALL_REASON_BAD_MESSAGE);
    service_sabm(u);
    assert(gsm_mo_call_step(&call, u, &result));
    cm_complete(u);
    assert(!gsm_mo_call_step(&call, u, &result));
    assert(result.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);

    /* Ordinary service accepts a valid number without a scenario pin. */
    {
        GsmMoCall live;
        gsm_mo_call_init(&live);
        assert(live.expected_called_number[0] == '\0');
        assert(gsm_mo_call_configure_tch(&live, 1u, 5u, 1u));
        service_sabm(u);
        assert(gsm_mo_call_step(&live, u, &result));
        assert(gsm_mo_call_prepare_ciphering(&live, &result));
        assert(gsm_mo_call_commit(&live, &result));
        cm_complete(u);
        assert(gsm_mo_call_step(&live, u, &result));
        setup_stock_national(u);
        assert(gsm_mo_call_step(&live, u, &result));
        assert(!strcmp(live.called_number, "0412345678"));
    }

    /* A scenario may restrict the number; configuration is READY-only. */
    {
        GsmMoCall nat;
        gsm_mo_call_init(&nat);
        assert(nat.expected_called_number[0] == '\0');
        assert(!gsm_mo_call_configure_called_number(&nat, ""));
        assert(!gsm_mo_call_configure_called_number(
                   &nat, "123456789012345678901"));
        assert(!gsm_mo_call_configure_called_number(&nat, "12a45"));
        assert(!gsm_mo_call_configure_called_number(&nat, 0));
        assert(!gsm_mo_call_configure_called_number(0, "12345"));
        assert(gsm_mo_call_configure_called_number(&nat, "0412345678"));
        assert(!strcmp(nat.expected_called_number, "0412345678"));
        assert(gsm_mo_call_configure_tch(&nat, 1u, 5u, 1u));
        service_sabm(u);
        assert(gsm_mo_call_step(&nat, u, &result));
        assert(!gsm_mo_call_configure_called_number(&nat, "12345"));
        assert(gsm_mo_call_prepare_ciphering(&nat, &result));
        assert(gsm_mo_call_commit(&nat, &result));
        cm_complete(u);
        assert(gsm_mo_call_step(&nat, u, &result));
        assert(nat.state == GSM_MO_CALL_WAIT_SETUP);

        /* The configured national SETUP advances with all ten digits. */
        setup_stock_national(u);
        assert(gsm_mo_call_step(&nat, u, &result));
        assert(result.called_number_valid && result.called_number_len == 10u &&
               !strcmp(result.called_number, "0412345678") &&
               !strcmp(nat.called_number, "0412345678") &&
               nat.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);

        /* A 12345 SETUP under the national configuration is rejected. */
        gsm_mo_call_init(&nat);
        assert(gsm_mo_call_configure_called_number(&nat, "0412345678"));
        assert(gsm_mo_call_configure_tch(&nat, 1u, 5u, 1u));
        service_sabm(u);
        assert(gsm_mo_call_step(&nat, u, &result));
        assert(gsm_mo_call_prepare_ciphering(&nat, &result));
        assert(gsm_mo_call_commit(&nat, &result));
        cm_complete(u);
        assert(gsm_mo_call_step(&nat, u, &result));
        setup_stock_12345(u);
        assert(!gsm_mo_call_step(&nat, u, &result));
        assert(result.reason == GSM_MO_CALL_REASON_BAD_MESSAGE &&
               nat.state == GSM_MO_CALL_WAIT_SETUP);

        /* Unrestricted service still rejects malformed BCD digits. */
        gsm_mo_call_init(&nat);
        assert(gsm_mo_call_configure_tch(&nat, 1u, 5u, 1u));
        service_sabm(u);
        assert(gsm_mo_call_step(&nat, u, &result));
        assert(gsm_mo_call_prepare_ciphering(&nat, &result));
        assert(gsm_mo_call_commit(&nat, &result));
        cm_complete(u);
        assert(gsm_mo_call_step(&nat, u, &result));
        setup_stock_national(u);
        u[14] = 0x4au;
        assert(!gsm_mo_call_step(&nat, u, &result));
        assert(result.reason == GSM_MO_CALL_REASON_BAD_MESSAGE &&
               nat.state == GSM_MO_CALL_WAIT_SETUP);
    }

    /* After timeout the link may be near a sequence wrap. Use its
     * current numbers and reserve exactly one new network frame. */
    {
        GsmMoCall timeout = { .state = GSM_MO_CALL_WAIT_RELEASE_COMPLETE,
                              .cc_ti_pd_valid = 1u, .tx_ns = 7u, .rx_ns = 5u };
        GsmMoCallResult cleared;
        assert(gsm_mo_call_prepare_timeout(&timeout,
                   GSM_CALL_TIMEOUT_RELEASE_EXHAUSTED, &cleared));
        assert(cleared.outbound[1] == 0xaeu && cleared.outbound[3] == 0x06u &&
               cleared.outbound[4] == 0x0du);
        assert(gsm_mo_call_commit_timeout(&timeout,
                   GSM_CALL_TIMEOUT_RELEASE_EXHAUSTED, &cleared));
        assert(timeout.tx_ns == 0u && timeout.rx_ns == 5u);
    }

    /* Only a pending Channel Release can expire under this guard. */
    {
        GsmMoCall guard, guard_before;
        int s;

        gsm_mo_call_init(&guard);
        guard.state = GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY;
        guard.source_sequence = 9u;
        guard.tx_ns = 3u;
        guard.rx_ns = 4u;
        guard.traffic_link_admitted = 1u;
        guard.pending_delivery = GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE;
        guard.pending_delivery_sequence = 9u;
        assert(gsm_mo_call_admit_channel_release_guard(&guard));
        assert(guard.state == GSM_MO_CALL_RELEASED &&
               guard.pending_delivery == GSM_MO_CALL_DELIVERY_NONE &&
               guard.pending_delivery_sequence == 0u &&
               guard.traffic_link_admitted == 0u &&
               guard.source_sequence == 9u && guard.tx_ns == 3u &&
               guard.rx_ns == 4u &&
               guard.reason == GSM_MO_CALL_REASON_NONE);

        /* No early release: NULL and every other state fail closed
         * with no state, counter, or token leak. */
        assert(!gsm_mo_call_admit_channel_release_guard(0));
        for (s = GSM_MO_CALL_READY; s <= GSM_MO_CALL_FAILED; ++s) {
            if (s == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY)
                continue;
            gsm_mo_call_init(&guard);
            guard.state = (GsmMoCallState)s;
            guard_before = guard;
            assert(!gsm_mo_call_admit_channel_release_guard(&guard));
            assert(!memcmp(&guard, &guard_before, sizeof guard));
        }
    }

    /* Stateless network CC info: TI flag inverted, type appended. */
    {
        uint8_t info[2];
        gsm_mo_call_network_info(info, 0x03u, 0x02u);
        assert(info[0] == 0x83u && info[1] == 0x02u);
        gsm_mo_call_network_info(info, 0x8Bu, 0x07u);
        assert(info[0] == 0x0Bu && info[1] == 0x07u);
        gsm_mo_call_network_info(0, 0x03u, 0x02u);
    }

    /* Same-timeslot assignment (live NSE-1, as in the MT leg): the handset
     * skips the TCH SABM/UA and completes on the SDCCH FACCH.  The L3
     * model must accept that N(S)=0/N(R)=0 ASSIGNMENT COMPLETE as the
     * traffic link instead of demanding a SABM first. */
    {
        GsmMoCall direct;
        GsmMoCallResult direct_result;
        gsm_mo_call_init(&direct);
        direct.state = GSM_MO_CALL_WAIT_ASSIGNMENT;
        direct.cc_ti_pd_valid = 1u;
        direct.cc_mobile_ti_pd = 0x93u;
        assert(!direct.traffic_link_admitted);
        assignment_complete(u);
        assert(gsm_mo_call_step(&direct, u, &direct_result));
        assert(direct.state == GSM_MO_CALL_WAIT_CONNECT_ACK &&
               direct.traffic_link_admitted && direct.tx_ns == 0u &&
               direct.rx_ns == 0u);
        assert(direct_result.outbound_valid &&
               direct_result.outbound[3] == 0x13u &&
               direct_result.outbound[4] == 0x07u);
    }

    /* Answer hold (MANUAL backend policy): assignment completes the
     * traffic link but the network CONNECT waits for the service's
     * remote answer instead of firing automatically. */
    {
        GsmMoCall held;
        GsmMoCallResult held_result;
        uint8_t frame[GSM_MO_CALL_FRAME_BYTES];
        gsm_mo_call_init(&held);
        assert(gsm_mo_call_configure_tch(&held, 1u, 5u, 1u));
        held.state = GSM_MO_CALL_WAIT_ASSIGNMENT;
        held.cc_ti_pd_valid = 1u;
        held.cc_mobile_ti_pd = 0x93u;
        held.answer_hold = 1u;
        assert(!held.traffic_link_admitted);
        assignment_complete(u);
        assert(gsm_mo_call_step(&held, u, &held_result));
        /* No CONNECT while held: the COMPLETE earns only the LAPDm RR
         * acknowledgement. */
        assert(held.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               held.traffic_link_admitted && held_result.outbound_valid &&
               held_result.outbound[0] == 0x01u &&
               held_result.outbound[1] == 0x21u &&
               held_result.outbound[2] == 0x01u);
        assert(!gsm_mo_call_build_connect(&held, frame));
        /* Releasing the hold emits the same CONNECT the unheld path
         * would have sent. */
        held.answer_hold = 0u;
        assert(gsm_mo_call_prepare_held_connect(&held, &held_result));
        assert(held_result.outbound_valid &&
               held_result.outbound[3] == 0x13u &&
               held_result.outbound[4] == 0x07u &&
               held_result.after == GSM_MO_CALL_WAIT_CONNECT_ACK);
        assert(gsm_mo_call_commit(&held, &held_result));
        assert(held.state == GSM_MO_CALL_WAIT_CONNECT_ACK);
        /* Emitting twice is refused: the call has moved on. */
        assert(!gsm_mo_call_prepare_held_connect(&held, &held_result));
        /* Wrong-state and bad-argument invocations are refused. */
        {
            GsmMoCall idle;
            gsm_mo_call_init(&idle);
            assert(!gsm_mo_call_prepare_held_connect(&idle, &held_result));
            assert(!gsm_mo_call_prepare_held_connect(&held, NULL));
            assert(!gsm_mo_call_prepare_held_connect(NULL, &held_result));
        }
    }

    /* Retuned-channel assignment under hold: SABM first admits nothing
     * user-visible, then the held assignment complete still withholds
     * CONNECT while admitting the bearer. */
    {
        GsmMoCall held2;
        GsmMoCallResult held2_result;
        gsm_mo_call_init(&held2);
        assert(gsm_mo_call_configure_tch(&held2, 1u, 5u, 1u));
        held2.state = GSM_MO_CALL_WAIT_ASSIGNMENT;
        held2.cc_ti_pd_valid = 1u;
        held2.cc_mobile_ti_pd = 0x93u;
        held2.answer_hold = 1u;
        traffic_sabm(u);
        assert(gsm_mo_call_step(&held2, u, &held2_result));
        assert(held2.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               held2.traffic_link_admitted);
        assignment_complete(u);
        assert(gsm_mo_call_step(&held2, u, &held2_result));
        assert(held2.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               held2_result.outbound_valid &&
               held2_result.outbound[0] == 0x01u &&
               held2_result.outbound[1] == 0x21u);
        held2.answer_hold = 0u;
        assert(gsm_mo_call_prepare_held_connect(&held2, &held2_result));
        assert(held2_result.outbound_valid &&
               held2_result.after == GSM_MO_CALL_WAIT_CONNECT_ACK);
        assert(gsm_mo_call_commit(&held2, &held2_result));
        assert(held2.state == GSM_MO_CALL_WAIT_CONNECT_ACK);
    }

    /* Held link stays live while the network CONNECT waits for the
     * service: supervisory RR acks and retransmitted ASSIGNMENT COMPLETEs
     * are absorbed, pre-answer clearing runs the DISCONNECT/RELEASE
     * exchange, and an early CONNECT ACK is rejected as out of order
     * rather than malformed. */
    {
        GsmMoCall live;
        GsmMoCallResult live_result;
        GsmMoCall live_before;
        gsm_mo_call_init(&live);
        assert(gsm_mo_call_configure_tch(&live, 1u, 5u, 1u));
        live.state = GSM_MO_CALL_WAIT_ASSIGNMENT;
        live.cc_ti_pd_valid = 1u;
        live.cc_mobile_ti_pd = 0x93u;
        live.answer_hold = 1u;
        assert(!live.traffic_link_admitted);
        assignment_complete(u);
        assert(gsm_mo_call_step(&live, u, &live_result));
        /* The COMPLETE is answered with an LAPDm RR acknowledgement
         * (GSM 04.06 section 5.5.2), not with CONNECT. */
        assert(live.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               live.traffic_link_admitted && live_result.outbound_valid &&
               live_result.delivery == GSM_MO_CALL_DELIVERY_NONE &&
               live.tx_ns == 0u && live.rx_ns == 1u);
        assert(live_result.outbound[0] == 0x01u &&
               live_result.outbound[1] == 0x21u &&
               live_result.outbound[2] == 0x01u);
        /* Supervisory RR ack for the withheld transmit slot absorbs. */
        rr_ack(u, 0u);
        assert(gsm_mo_call_step(&live, u, &live_result));
        assert(live.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               live.traffic_link_admitted && live.tx_ns == 0u &&
               live.rx_ns == 1u);
        /* A stale N(R) fails closed without consuming anything. */
        live_before = live;
        rr_ack(u, 1u);
        assert(!gsm_mo_call_step(&live, u, &live_result));
        assert(live_result.reason == GSM_MO_CALL_REASON_BAD_SEQUENCE);
        assert(live.state == live_before.state &&
               live.tx_ns == live_before.tx_ns &&
               live.rx_ns == live_before.rx_ns &&
               live.source_sequence == live_before.source_sequence);
        /* Retransmitted ASSIGNMENT COMPLETE is answered with a fresh
         * RR acknowledgement; the bearer and the hold are unchanged. */
        assignment_complete(u);
        assert(gsm_mo_call_step(&live, u, &live_result));
        assert(live.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               live.traffic_link_admitted && live_result.outbound_valid &&
               live_result.outbound[0] == 0x01u &&
               live_result.outbound[1] == 0x21u &&
               live_result.outbound[2] == 0x01u);
        /* An early CONNECT ACK is a valid CC message at the wrong time. */
        live_before = live;
        connect_ack(u, 0x93u);
        assert(!gsm_mo_call_step(&live, u, &live_result));
        assert(live_result.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);
        assert(live.state == live_before.state &&
               live.tx_ns == live_before.tx_ns &&
               live.rx_ns == live_before.rx_ns &&
               live.source_sequence == live_before.source_sequence);
        /* Pre-answer clearing: the fresh DISCONNECT (N(S)=1, N(R)=0)
         * consumes the next receive slot and RELEASE acknowledges it. */
        disconnect_frame(0x93u, 0x02u, u);
        assert(gsm_mo_call_step(&live, u, &live_result));
        assert(live.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
               live.tx_ns == 1u && live.rx_ns == 2u);
        assert(live_result.outbound_valid &&
               live_result.delivery == GSM_MO_CALL_DELIVERY_RELEASE);
        assert(live_result.outbound[1] == 0x40u &&
               live_result.outbound[3] == 0x13u &&
               live_result.outbound[4] == 0x2du);
        /* T200 DISCONNECT repost (same N(S), N(R) advanced past the
         * received RELEASE) answers with RR behind the RELEASE token,
         * exactly as on the ACTIVE exchange. */
        disconnect_frame(0x93u, 0x32u, u);
        assert(gsm_mo_call_step(&live, u, &live_result));
        assert(live.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
               live_result.delivery == GSM_MO_CALL_DELIVERY_RELEASE);
        assert(live_result.outbound[0] == 0x01u &&
               live_result.outbound[1] == 0x51u &&
               live_result.outbound[2] == 0x01u);
        /* RELEASE COMPLETE (N(S)=2, N(R)=1) advances to Channel Release. */
        release_complete_frame(0x93u, 0x24u, u);
        assert(gsm_mo_call_step(&live, u, &live_result));
        assert(live.state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
               live_result.delivery ==
                   GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE);
    }

    /* MANUAL hold suppresses the automatic ALERTING: the PROCEEDING
     * acknowledgement is absorbed and ringing waits for explicit
     * remote-progress admission. */
    {
        GsmMoCall ring;
        GsmMoCallResult ring_result;
        gsm_mo_call_init(&ring);
        assert(gsm_mo_call_configure_tch(&ring, 1u, 5u, 1u));
        ring.state = GSM_MO_CALL_WAIT_PROCEEDING_ACK;
        ring.cc_ti_pd_valid = 1u;
        ring.cc_mobile_ti_pd = 0x93u;
        ring.answer_hold = 1u;
        ring.tx_ns = 2u;
        ring.rx_ns = 1u;
        /* The PROCEEDING RR is consumed with nothing queued. */
        rr_ack(u, 2u);
        assert(gsm_mo_call_step(&ring, u, &ring_result));
        assert(ring.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
               !ring_result.outbound_valid &&
               ring.tx_ns == 2u && ring.rx_ns == 1u);
        /* A reposted RR absorbs the same way; a stale N(R) fails. */
        assert(gsm_mo_call_step(&ring, u, &ring_result));
        assert(ring.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
               !ring_result.outbound_valid);
        rr_ack(u, 3u);
        assert(!gsm_mo_call_step(&ring, u, &ring_result));
        assert(ring_result.reason == GSM_MO_CALL_REASON_BAD_SEQUENCE);
        assert(ring.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);
        /* The held ALERTING release builds the exact automatic bytes. */
        assert(gsm_mo_call_prepare_held_alerting(&ring, &ring_result));
        assert(ring_result.outbound_valid &&
               ring_result.outbound[0] == 0x03u &&
               ring_result.outbound[1] == 0x24u &&
               ring_result.outbound[2] == 0x09u &&
               ring_result.outbound[3] == 0x13u &&
               ring_result.outbound[4] == 0x01u &&
               ring_result.after == GSM_MO_CALL_WAIT_ALERTING_DWELL);
        assert(gsm_mo_call_commit(&ring, &ring_result));
        assert(ring.state == GSM_MO_CALL_WAIT_ALERTING_DWELL &&
               ring.tx_ns == 3u && ring.rx_ns == 1u);
        /* Emitting twice is refused: the call has moved on. */
        assert(!gsm_mo_call_prepare_held_alerting(&ring, &ring_result));
        assert(ring_result.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);
        /* Unheld and bad-argument invocations are refused. */
        {
            GsmMoCall idle;
            gsm_mo_call_init(&idle);
            assert(!gsm_mo_call_prepare_held_alerting(&idle,
                                                     &ring_result));
            assert(!gsm_mo_call_prepare_held_alerting(&ring, NULL));
            assert(!gsm_mo_call_prepare_held_alerting(NULL, &ring_result));
            ring.answer_hold = 0u;
            ring.state = GSM_MO_CALL_WAIT_PROCEEDING_ACK;
            assert(!gsm_mo_call_prepare_held_alerting(&ring,
                                                     &ring_result));
        }
    }

    /* Held CONNECT release also works from the retuned bearer: the RF
     * target promotion (COMPLETE stage) does not block the service
     * release, and the emitted CONNECT matches the unheld bytes.  A
     * mid-promotion stage still refuses it. */
    {
        GsmMoCall complete_held;
        GsmMoCallResult ch_result;
        gsm_mo_call_init(&complete_held);
        assert(gsm_mo_call_configure_tch(&complete_held, 1u, 5u, 1u));
        complete_held.state = GSM_MO_CALL_WAIT_ASSIGNMENT;
        complete_held.cc_ti_pd_valid = 1u;
        complete_held.cc_mobile_ti_pd = 0x93u;
        complete_held.traffic_link_admitted = 1u;
        complete_held.tx_ns = 0u;
        complete_held.rx_ns = 0u;
        complete_held.target_stage = GSM_MO_CALL_TARGET_STAGE_UA;
        complete_held.answer_hold = 0u;
        assert(!gsm_mo_call_prepare_held_connect(&complete_held,
                                                &ch_result));
        assert(ch_result.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);
        complete_held.target_stage = GSM_MO_CALL_TARGET_STAGE_COMPLETE;
        assert(gsm_mo_call_prepare_held_connect(&complete_held,
                                               &ch_result));
        assert(ch_result.outbound_valid &&
               ch_result.outbound[3] == 0x13u &&
               ch_result.outbound[4] == 0x07u &&
               ch_result.after == GSM_MO_CALL_WAIT_CONNECT_ACK);
        assert(gsm_mo_call_commit(&complete_held, &ch_result));
        assert(complete_held.state == GSM_MO_CALL_WAIT_CONNECT_ACK &&
               complete_held.tx_ns == 1u && complete_held.rx_ns == 1u);
    }

    test_mo_ss();
    test_handset_disconnect_preanswer();
    puts("gsm_mo_call: MO protocol FSM PASS");
    return 0;
}
