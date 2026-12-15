#include "gsm/l3/gsm_mt_call.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>

static void assert_fill(const uint8_t *f, unsigned from)
{
    for (unsigned i = from; i < GSM_MT_CALL_FRAME_BYTES; ++i)
        assert(f[i] == GSM_MT_CALL_FILL);
}

static void confirmed(uint8_t *u)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 1; u[1] = 0x20; u[2] = 0x2d;
    u[3] = 0x83; u[4] = 8;
    u[5] = 4; u[6] = 4; u[7] = 0x60; u[8] = 2; u[9] = 0;
    u[10] = 0x81; u[11] = 0x15; u[12] = 1; u[13] = 1;
}

static void alerting(uint8_t *u)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 1; u[1] = 0x22; u[2] = 9; u[3] = 0x83; u[4] = 0x41;
}

static void cm_complete(uint8_t *u)
{
    /* Handset Ciphering Mode Complete: third SDCCH I-frame, N(S)=2/N(R)=2. */
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 1; u[1] = 0x44; u[2] = 9; u[3] = 0x06; u[4] = 0x32;
}

static void assignment_complete(uint8_t *u)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 1; u[1] = 0x00; u[2] = 0x0d;
    u[3] = 0x06; u[4] = 0x29; u[5] = 0x00;
}

static void connect_frame(uint8_t *u, uint8_t control)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 1; u[1] = control; u[2] = 0x09;
    u[3] = 0x83; u[4] = 0x07;
}

static void status_frame(uint8_t *u, uint8_t control)
{
    /* Live ROM6 FACCH CC STATUS, cause 98, call state U10 active:
     * `01 {22,32} 19 83 7D 02 E0 E2 CA` (first send P=0, T200 retry P=1). */
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 0x01u; u[1] = control; u[2] = 0x19u;
    u[3] = 0x83u; u[4] = 0x7du; u[5] = 0x02u;
    u[6] = 0xe0u; u[7] = 0xe2u; u[8] = 0xcau;
}

static void disconnect_frame(uint8_t *u, uint8_t control)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 0x01u; u[1] = control; u[2] = 0x15u;
    u[3] = 0x83u; u[4] = 0x65u;
    u[5] = 0x02u; u[6] = 0xe0u; u[7] = 0x90u;
}

static void release_complete_frame(uint8_t *u, uint8_t control, uint8_t type)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 0x01u; u[1] = control; u[2] = 0x09u;
    u[3] = 0x83u; u[4] = type;
}

static void disc_frame(uint8_t *u)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 0x01u; u[1] = 0x53u; u[2] = 0x01u;
}

/* NSE-1 pre-answer reject: DISCONNECT cause 17.  Live in WAIT_CONNECT as
 * base type 0x25 (`01 02 15 83 25 02 E0 91`); the N(SD) toggle predicts
 * 0x65 for a pre-ALERTING (second-message) reject. */
static void disconnect17_frame(uint8_t *u, uint8_t control, uint8_t type)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 0x01u; u[1] = control; u[2] = 0x15u;
    u[3] = 0x83u; u[4] = type;
    u[5] = 0x02u; u[6] = 0xe0u; u[7] = 0x91u;
}

static void release_ms_frame(uint8_t *u, uint8_t control, uint8_t type)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 0x01u; u[1] = control; u[2] = 0x09u;
    u[3] = 0x83u; u[4] = type;
}

static void release_ms_cause_frame(uint8_t *u, uint8_t control)
{
    /* NSE-3 RELEASE with Cause 16: `01 {22,32} 19 83 2D 08 02 E0 90`. */
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = 0x01u; u[1] = control; u[2] = 0x19u;
    u[3] = 0x83u; u[4] = 0x2du;
    u[5] = 0x08u; u[6] = 0x02u; u[7] = 0xe0u; u[8] = 0x90u;
}

static void rr_ul_frame(uint8_t *u, uint8_t addr, uint8_t control)
{
    memset(u, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    u[0] = addr; u[1] = control; u[2] = 0x01u;
}

static void drive_to_wait_alerting(GsmMtCall *c)
{
    uint8_t u[GSM_MT_CALL_FRAME_BYTES];
    GsmMtCallResult r;
    gsm_mt_call_init(c);
    assert(gsm_mt_call_configure_tch(c, 1, 5, 1));
    assert(gsm_mt_call_admit_setup(c));
    confirmed(u);
    assert(gsm_mt_call_step(c, u, &r));
    assert(c->state == GSM_MT_CALL_WAIT_ALERTING);
}

static void test_required_a5_1(void)
{
    static const uint8_t command[] = {0x03, 0x00, 0x0d, 0x06, 0x35, 0x01};
    static const uint8_t cli[] = {0x03, 0x05, 0x5c, 0x02, 0x81, 0x21};
    uint8_t uplink[GSM_MT_CALL_FRAME_BYTES], frame[GSM_MT_CALL_FRAME_BYTES];
    GsmMtCall call;
    GsmMtCallResult result;

    gsm_mt_call_init(&call);
    assert(!gsm_mt_call_configure_ciphering(&call, 2));
    assert(gsm_mt_call_configure_ciphering(&call, 1));
    gsm_mt_call_set_no_cipher(&call, 1);
    assert(gsm_mt_call_configure_tch(&call, 1, 5, 1));
    assert(!gsm_mt_call_admit_setup(&call));
    assert(gsm_mt_call_build_ciphering_command(&call, frame));
    assert(memcmp(frame, command, sizeof command) == 0);
    assert(gsm_mt_call_admit_initial_cipher(&call));
    assert(!gsm_mt_call_configure_ciphering(&call, 0));

    assert(gsm_mt_call_build_setup_cli(frame, cli, sizeof cli));
    confirmed(uplink);
    assert(!gsm_mt_call_prepare_ciphered_setup(&call, uplink, frame, &result));
    cm_complete(uplink);
    assert(!gsm_mt_call_prepare_ciphered_setup(&call, uplink, frame, &result));
    uplink[1] = 0x20u;
    assert(gsm_mt_call_prepare_ciphered_setup(&call, uplink, frame, &result));
    assert(call.state == GSM_MT_CALL_WAIT_INITIAL_CIPHER);
    assert(result.outbound[1] == 0x22u);
    assert(memcmp(result.outbound + 3, cli, sizeof cli) == 0);
    assert(gsm_mt_call_commit(&call, &result));
    assert(call.state == GSM_MT_CALL_WAIT_CONFIRMED && call.tx_ns == 2 && call.rx_ns == 1);

    confirmed(uplink);
    uplink[1] = 0x42u;
    assert(gsm_mt_call_step(&call, uplink, &result));
    assert(result.outbound[1] == 0x41u);
    alerting(uplink);
    uplink[1] = 0x44u;
    assert(gsm_mt_call_step(&call, uplink, &result));
    assert(call.state == GSM_MT_CALL_WAIT_ASSIGNMENT);
    assert(result.outbound[1] == 0x64u && result.outbound[4] == 0x2eu);

    /* A checkpoint from the previous sequence may contain a clear SETUP
     * on a call configured for A5/1. Finish its original negotiation. */
    drive_to_wait_alerting(&call);
    call.cipher_algorithm = 1u;
    alerting(uplink);
    assert(gsm_mt_call_step(&call, uplink, &result));
    assert(call.state == GSM_MT_CALL_WAIT_CIPHER_COMPLETE);
    assert(result.outbound[1] == 0x42u && result.outbound[4] == 0x35u &&
           result.outbound[5] == 0x01u);
}

static void drive_to_wait_connect(GsmMtCall *c)
{
    uint8_t u[GSM_MT_CALL_FRAME_BYTES];
    GsmMtCallResult r;
    drive_to_wait_alerting(c);
    alerting(u);
    assert(gsm_mt_call_step(c, u, &r));
    cm_complete(u);
    assert(gsm_mt_call_step(c, u, &r));
    assert(gsm_mt_call_admit_traffic_link(c));
    assignment_complete(u);
    assert(gsm_mt_call_step(c, u, &r));
    assert(c->state == GSM_MT_CALL_WAIT_CONNECT);
}

static void drive_to_complete(GsmMtCall *c)
{
    uint8_t u[GSM_MT_CALL_FRAME_BYTES];
    GsmMtCallResult r;
    drive_to_wait_connect(c);
    connect_frame(u, 0x02u);
    assert(gsm_mt_call_prepare(c, u, &r) == 1 && r.outbound_valid &&
           r.before == GSM_MT_CALL_WAIT_CONNECT &&
           r.after == GSM_MT_CALL_COMPLETE);
    assert(gsm_mt_call_commit(c, &r) == 1 &&
           c->state == GSM_MT_CALL_COMPLETE && c->tx_ns == 1u &&
           c->rx_ns == 2u);
}

static void close_air_link(GsmMtCall *c)
{
    /* DISC/UA/RELEASED tail shared by every clearing path. */
    uint8_t u[GSM_MT_CALL_FRAME_BYTES];
    GsmMtCallResult r;
    assert(c->state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
    disc_frame(u);
    assert(gsm_mt_call_prepare(c, u, &r) == 1 && r.outbound_valid &&
           r.after == GSM_MT_CALL_WAIT_UA_DELIVERY);
    assert(gsm_mt_call_commit(c, &r) == 1);
    assert(gsm_mt_call_prepare(c, u, &r) == 1 && r.retransmit);
    assert(gsm_mt_call_commit(c, &r) == 1);
    assert(gsm_mt_call_admit_ua_delivery(c) == 1 &&
           c->state == GSM_MT_CALL_RELEASED);
}

/* RR's uplink N(SD) toggle is separate from LAPDm N(S)/N(R). STATUS can
 * change the former; all ordinary clearing must still retire the radio link. */
static void test_clearing_nsd(void)
{
    for (unsigned toggle = 0u; toggle <= 0x40u; toggle += 0x40u) {
        GsmMtCall c;
        GsmMtCallResult r;
        uint8_t u[GSM_MT_CALL_FRAME_BYTES];
        drive_to_complete(&c);
        status_frame(u, 0x24u);
        assert(gsm_mt_call_step(&c, u, &r) && r.supervisory &&
               c.state == GSM_MT_CALL_COMPLETE && c.rx_ns == 3u);
        disconnect_frame(u, 0x46u); /* wrong N(R), valid message */
        u[4] = (uint8_t)(0x25u | toggle);
        assert(!gsm_mt_call_prepare(&c, u, &r) &&
               r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE);
        u[1] = 0x26u;
        assert(gsm_mt_call_prepare(&c, u, &r) && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               r.clear_cause_valid && r.clear_cause == 16u &&
               c.state == GSM_MT_CALL_COMPLETE && c.rx_ns == 3u);
        assert(gsm_mt_call_commit(&c, &r) && c.tx_ns == 2u && c.rx_ns == 4u);
        release_complete_frame(u, 0x48u, (uint8_t)(0x2au | toggle));
        assert(gsm_mt_call_step(&c, u, &r) &&
               c.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
        close_air_link(&c);
        for (unsigned cause = 0u; cause < 2u; ++cause)
            for (unsigned pf = 0u; pf < 2u; ++pf) {
                drive_to_complete(&c);
                assert(gsm_mt_call_prepare_network_disconnect(&c, &r) &&
                       gsm_mt_call_commit(&c, &r));
                if (cause) release_ms_cause_frame(u, 0x44u);
                else release_ms_frame(u, 0x44u, 0x2du);
                u[4] = (uint8_t)(0x2du | toggle);
                u[1] |= (uint8_t)(pf << 4);
                u[4] |= 0x80u; /* Reserved bit is not N(SD). */
                assert(!gsm_mt_call_prepare(&c, u, &r) &&
                       r.reason == GSM_MT_CALL_REASON_BAD_MESSAGE);
                u[4] &= 0x7fu;
                assert(gsm_mt_call_prepare(&c, u, &r) && r.outbound_valid &&
                       r.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
                       c.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
                       ((r.outbound[1] >> 4) & 1u) == pf);
                assert(gsm_mt_call_commit(&c, &r));
                assert(gsm_mt_call_prepare_network_channel_release(&c, &r) &&
                       gsm_mt_call_commit(&c, &r));
                close_air_link(&c);
            }
    }
    puts("gsm_mt_call: both N(SD) clearing forms and full release tails PASS");
}

/* CC rejection must survive RR ciphering and traffic-assignment phases.
 * Native fast C-key capture: WAIT_CIPHER_COMPLETE, `01 44 15 83 25 02 E0 91`. */
static void test_setup_reject_phases(void)
{
    const GsmMtCallState phases[] = {
        GSM_MT_CALL_WAIT_CONFIRMED, GSM_MT_CALL_WAIT_ALERTING,
        GSM_MT_CALL_WAIT_CIPHER_COMPLETE, GSM_MT_CALL_WAIT_ASSIGNMENT,
        GSM_MT_CALL_WAIT_CONNECT
    };
    for (unsigned i = 0u; i < sizeof phases / sizeof phases[0]; ++i)
        for (unsigned toggle = 0u; toggle <= 0x40u; toggle += 0x40u) {
            GsmMtCall c;
            GsmMtCallResult r;
            uint8_t u[GSM_MT_CALL_FRAME_BYTES];
            gsm_mt_call_init(&c);
            assert(gsm_mt_call_configure_tch(&c, 1u, 5u, 1u));
            assert(gsm_mt_call_admit_setup(&c));
            if (i >= 1u) { confirmed(u); assert(gsm_mt_call_step(&c,u,&r)); }
            if (i >= 2u) { alerting(u); assert(gsm_mt_call_step(&c,u,&r)); }
            if (i >= 3u) { cm_complete(u); assert(gsm_mt_call_step(&c,u,&r)); }
            if (i >= 4u) {
                assert(gsm_mt_call_admit_traffic_link(&c));
                assignment_complete(u); assert(gsm_mt_call_step(&c,u,&r));
            }
            assert(c.state == phases[i]);
            disconnect17_frame(u,(uint8_t)((c.tx_ns << 5) | (c.rx_ns << 1)),
                               (uint8_t)(0x25u | toggle));
            u[1] ^= 0x20u;
            assert(!gsm_mt_call_prepare(&c,u,&r) &&
                   r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE);
            u[1] ^= 0x20u;
            assert(gsm_mt_call_prepare(&c,u,&r) && r.outbound_valid &&
                   r.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
                   r.clear_cause_valid && r.clear_cause == 17u && c.state == phases[i]);
            assert(gsm_mt_call_commit(&c,&r));
            if (phases[i] == GSM_MT_CALL_WAIT_CIPHER_COMPLETE) {
                /* Native late RR completion follows DISCONNECT. Its T200
                 * reposts must not block CC RELEASE COMPLETE behind it. */
                unsigned rx = c.rx_ns;
                cm_complete(u); u[1] = (uint8_t)((c.tx_ns << 5) | (rx << 1));
                assert(gsm_mt_call_prepare(&c,u,&r) && r.supervisory &&
                       r.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
                       r.outbound[0] == 0x01u && r.outbound[1] == 0x81u);
                assert(gsm_mt_call_commit(&c,&r) && c.rx_ns == rx+1u && c.tx_ns == 3u);
                u[1] |= 0x10u;
                assert(gsm_mt_call_prepare(&c,u,&r) && r.supervisory &&
                       r.outbound[1] == 0x91u);
                assert(gsm_mt_call_commit(&c,&r) && c.rx_ns == rx+1u);
            }
            release_complete_frame(u,(uint8_t)((c.tx_ns << 5) | (c.rx_ns << 1)),0x6au);
            assert(gsm_mt_call_step(&c,u,&r) && c.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
            close_air_link(&c);
            assert(c.clear_cause_valid && c.clear_cause == 17u);
        }
    puts("gsm_mt_call: reject through setup/RR phases and full release tails PASS");
}

static void test_network_clear_late_rr(void)
{
    GsmMtCall c;
    GsmMtCallResult r;
    uint8_t u[GSM_MT_CALL_FRAME_BYTES];
    drive_to_wait_alerting(&c);
    alerting(u); assert(gsm_mt_call_step(&c,u,&r));
    assert(gsm_mt_call_prepare_network_disconnect(&c,&r) && gsm_mt_call_commit(&c,&r));
    cm_complete(u); u[1] = 0x44u; /* N(R) has not acknowledged DISCONNECT. */
    assert(!gsm_mt_call_prepare(&c,u,&r) && r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE);
    u[1] = 0x64u;
    assert(gsm_mt_call_prepare(&c,u,&r) && r.supervisory &&
           r.after == GSM_MT_CALL_WAIT_NETWORK_RELEASE && r.outbound[1] == 0x61u);
    assert(gsm_mt_call_commit(&c,&r) && c.rx_ns == 3u && c.tx_ns == 3u);
    u[1] = 0x74u;
    assert(gsm_mt_call_prepare(&c,u,&r) && r.supervisory && r.outbound[1] == 0x71u);
    assert(gsm_mt_call_commit(&c,&r) && c.rx_ns == 3u);
    release_ms_frame(u,0x66u,0x6du);
    assert(gsm_mt_call_step(&c,u,&r) && c.state == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE);
    assert(gsm_mt_call_prepare_network_channel_release(&c,&r) && gsm_mt_call_commit(&c,&r));
    close_air_link(&c);
}

int main(void)
{
    test_required_a5_1();
    static const uint8_t setup[23] = {
        3,0,0x49,3,5,4,4,0x60,2,0,0x81,0x34,1,
        0x5c,6,0x81,0x21,0x43,0x65,0x87,0x09,0x2b,0x2b
    };
    static const uint8_t rr1[23] = {3,0x21,1,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b};
    static const uint8_t rr1_final[23] = {3,0x31,1,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b};
    static const uint8_t cipher_cmd[23] = {
        3,0x42,0x0d,0x06,0x35,0x00,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    static const uint8_t assignment[23] = {
        3,0x64,0x21,0x06,0x2e,0x09,0xa0,0x01,0x00,0x63,0x01,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    static const uint8_t connect_ack[23] = {
        3,0x40,0x09,0x03,0x0f,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    static const uint8_t connect_ack_final[23] = {
        3,0x50,0x09,0x03,0x0f,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    static const uint8_t late_connect_ack[23] = {
        3,0x20,0x09,0x03,0x0f,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    static const uint8_t late_sdcch_connect_ack[23] = {
        3,0x64,0x09,0x03,0x0f,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    static const uint8_t release[23] = {
        3,0x62,0x09,0x03,0x2d,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    static const uint8_t channel_release[23] = {
        3,0x84,0x0d,0x06,0x0d,0x00,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    static const uint8_t channel_release_final[23] = {
        3,0x94,0x0d,0x06,0x0d,0x00,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    static const uint8_t release_ua[23] = {
        1,0x73,1,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
        0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
    };
    uint8_t f[23], u[23], cli[] = {0x91,0x21,0x43,0x65};
    GsmMtCall c; GsmMtCallResult r;

    assert(gsm_mt_call_build_setup(f) && !memcmp(f, setup, 23));
    assert(gsm_mt_call_build_setup_cli(f, cli, sizeof cli));
    assert(f[0] == 3 && f[1] == 0 && f[2] == ((sizeof cli << 2) | 1));
    assert(!memcmp(f + 3, cli, sizeof cli)); assert_fill(f, 3 + sizeof cli);
    assert(gsm_mt_call_build_setup(f) && !memcmp(f, setup, 23));

    memset(&c, 0xa5, sizeof c); gsm_mt_call_init(&c);
    assert(c.state == GSM_MT_CALL_READY && c.source_sequence == 0 && c.tx_ns == 0 && c.rx_ns == 0);
    assert(gsm_mt_call_configure_tch(&c, 1, 5, 1));
    assert(gsm_mt_call_admit_setup(&c));
    confirmed(u);
    /* Wrong N(S)/N(R) are BAD_SEQUENCE, before any completion/duplicate state. */
    c.rx_ns = 1; assert(!gsm_mt_call_step(&c, u, &r) && r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE);
    c.rx_ns = 0; c.tx_ns = 0; assert(!gsm_mt_call_step(&c, u, &r) && r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE);
    c.tx_ns = 1;
    assert(gsm_mt_call_step(&c, u, &r) && r.outbound_valid && !memcmp(r.outbound, rr1, 23));
    /* Re-init is a safe reset to the initial path. */
    gsm_mt_call_init(&c); assert(c.state == GSM_MT_CALL_READY);
    assert(gsm_mt_call_configure_tch(&c, 1, 5, 1));
    assert(gsm_mt_call_admit_setup(&c)); confirmed(u);
    assert(gsm_mt_call_step(&c, u, &r) && !memcmp(r.outbound, rr1, 23));

    /* Strict LAPDm validation and diagnostics. */
    u[0] = 2; assert(!gsm_mt_call_step(&c, u, &r) && r.reason == GSM_MT_CALL_REASON_BAD_ADDRESS); u[0] = 1;
    u[1] = 0x10; assert(!gsm_mt_call_step(&c, u, &r) && r.reason == GSM_MT_CALL_REASON_BAD_CONTROL); u[1] = 0;
    u[2] = 0x49; assert(!gsm_mt_call_step(&c, u, &r) && r.reason == GSM_MT_CALL_REASON_BAD_LENGTH); u[2] = 0x2d;
    u[14] = 0; assert(!gsm_mt_call_step(&c, u, &r) && r.reason == GSM_MT_CALL_REASON_BAD_LENGTH); u[14] = GSM_MT_CALL_FILL;
    c.state = GSM_MT_CALL_WAIT_ALERTING; c.rx_ns = c.tx_ns = 1;
    alerting(u);
    u[1] = 0x32; assert(!gsm_mt_call_step(&c, u, &r) && r.reason == GSM_MT_CALL_REASON_BAD_CONTROL); /* P/F */
    u[1] = 0x20; assert(!gsm_mt_call_step(&c, u, &r) && r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE); /* N(S) */
    u[1] = 0x02; assert(!gsm_mt_call_step(&c, u, &r) && r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE); /* N(R) */
    u[1] = 0x22;
    /* ALERTING is answered by the A5/0 Ciphering Mode Command, N(S)=1/N(R)=2. */
    assert(gsm_mt_call_build_ciphering_command(&c, f) &&
           !memcmp(f, cipher_cmd, 23));
    assert(gsm_mt_call_step(&c, u, &r) &&
           !memcmp(r.outbound, cipher_cmd, 23) &&
           r.after == GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
           c.state == GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
           c.tx_ns == 2 && c.rx_ns == 2);
    /* A wrong L3 body in cipher-complete state is BAD_MESSAGE. */
    cm_complete(u); u[4] = 0x29u;
    assert(!gsm_mt_call_step(&c, u, &r) &&
           r.reason == GSM_MT_CALL_REASON_BAD_MESSAGE);
    /* Ciphering Mode Complete advances to Assignment, N(S)=2/N(R)=3. */
    cm_complete(u);
    assert(gsm_mt_call_step(&c, u, &r) &&
           !memcmp(r.outbound, assignment, 23) &&
           c.state == GSM_MT_CALL_WAIT_ASSIGNMENT &&
           c.tx_ns == 3 && c.rx_ns == 3);
    /* A sequenced but unexpected frame past ciphering is OUT_OF_ORDER. */
    u[1] = 0x66;
    assert(!gsm_mt_call_step(&c, u, &r) &&
           r.reason == GSM_MT_CALL_REASON_OUT_OF_ORDER);
    assert(!gsm_mt_call_build_setup_cli(f, NULL, 0));

    /* Endpoint admission and response preparation are separate: a queue
     * rejection must not advance either LAPDm sequence or MT state. */
    gsm_mt_call_init(&c);
    assert(gsm_mt_call_configure_tch(&c, 1, 5, 1));
    assert(gsm_mt_call_admit_setup(&c) == 1 &&
           c.state == GSM_MT_CALL_WAIT_CONFIRMED && c.source_sequence == 0 &&
           c.tx_ns == 1 && c.rx_ns == 0);
    confirmed(u);
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.after == GSM_MT_CALL_WAIT_ALERTING && c.state == GSM_MT_CALL_WAIT_CONFIRMED &&
           c.source_sequence == 0);
    /* Simulate failed physical admission by deliberately not committing. */
    assert(c.state == GSM_MT_CALL_WAIT_CONFIRMED && c.source_sequence == 0);
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_WAIT_ALERTING && c.source_sequence == 1);
    alerting(u);
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.after == GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
           !memcmp(r.outbound, cipher_cmd, 23) &&
           c.state == GSM_MT_CALL_WAIT_ALERTING);
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
           c.tx_ns == 2 && c.rx_ns == 2);
    cm_complete(u);
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.after == GSM_MT_CALL_WAIT_ASSIGNMENT &&
           !memcmp(r.outbound, assignment, 23) &&
           c.state == GSM_MT_CALL_WAIT_CIPHER_COMPLETE);
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_WAIT_ASSIGNMENT &&
           c.tx_ns == 3 && c.rx_ns == 3);
    assert(gsm_mt_call_admit_setup(&c) == 0);

    /* The traffic SABM/UA establishes a fresh LAPDm sequence space.  Only
     * that physical-link admission allows the real NSE-1 Assignment Complete
     * to advance the call; the response is an RR with N(R)=1 on FACCH. */
    assert(gsm_mt_call_admit_traffic_link(&c) == 1);
    assert(c.state == GSM_MT_CALL_WAIT_ASSIGNMENT &&
           c.traffic_link_admitted && c.tx_ns == 0 && c.rx_ns == 0);
    assert(gsm_mt_call_admit_traffic_link(&c) == 0);
    assignment_complete(u);
    u[4] = 0x2au;
    assert(!gsm_mt_call_prepare(&c, u, &r) &&
           r.reason == GSM_MT_CALL_REASON_BAD_MESSAGE);
    assignment_complete(u);
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.after == GSM_MT_CALL_WAIT_CONNECT &&
           !memcmp(r.outbound, rr1, sizeof rr1));
    assert(c.state == GSM_MT_CALL_WAIT_ASSIGNMENT && c.tx_ns == 0 &&
           c.rx_ns == 0);
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_WAIT_CONNECT && c.tx_ns == 0 &&
           c.rx_ns == 1);
    /* If the first RR is not captured, NSE-1 retransmits the same I-frame
     * with P=1.  The BTS responds in the same link state with RR/F=1 and
     * does not consume either I-frame sequence number again. */
    assignment_complete(u);
    u[1] = 0x10;
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.before == GSM_MT_CALL_WAIT_CONNECT &&
           r.after == GSM_MT_CALL_WAIT_CONNECT &&
           !memcmp(r.outbound, rr1_final, sizeof rr1_final));
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_WAIT_CONNECT && c.tx_ns == 0 &&
           c.rx_ns == 1);
    /* A real answered NSE-1 sends CC CONNECT as N(S)=1/N(R)=0.  The BTS
     * acknowledges both protocol layers with its first traffic-link I-frame:
     * CC CONNECT ACKNOWLEDGE, N(S)=0/N(R)=2. */
    connect_frame(u, 0x02u);
    u[4] = 0x08u;
    assert(!gsm_mt_call_prepare(&c, u, &r) &&
           r.reason == GSM_MT_CALL_REASON_BAD_MESSAGE);
    connect_frame(u, 0x02u);
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.before == GSM_MT_CALL_WAIT_CONNECT &&
           r.after == GSM_MT_CALL_COMPLETE &&
           !memcmp(r.outbound, connect_ack, sizeof connect_ack));
    assert(c.state == GSM_MT_CALL_WAIT_CONNECT && c.tx_ns == 0 &&
           c.rx_ns == 1);
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_COMPLETE && c.tx_ns == 1 &&
           c.rx_ns == 2);
    /* Live NSE-1 retries the same CONNECT as control 0x12 after T200.  The
     * BTS must repeat its already-consumed CONNECT ACK with F=1 while
     * preserving both LAPDm sequence counters. */
    connect_frame(u, 0x12u);
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.retransmit && r.before == GSM_MT_CALL_COMPLETE &&
           r.after == GSM_MT_CALL_COMPLETE &&
           !memcmp(r.outbound, connect_ack_final,
                   sizeof connect_ack_final));
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_COMPLETE && c.tx_ns == 1 &&
           c.rx_ns == 2);
    /* The long Navi hold produces this exact physical DISCONNECT with normal
     * clearing.  The network replies with its next I-frame, RELEASE, and
     * advances both LAPDm sequence spaces only after queue admission. */
    disconnect_frame(u, 0x24u);
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.before == GSM_MT_CALL_COMPLETE &&
           r.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
           !memcmp(r.outbound, release, sizeof release));
    assert(c.state == GSM_MT_CALL_COMPLETE && c.tx_ns == 1u &&
           c.rx_ns == 2u);
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
           c.tx_ns == 2u && c.rx_ns == 3u);
    /* The intact cause-16 path now records its exact clearing cause. */
    assert(r.clear_cause_valid && r.clear_cause == 16u);
    assert(c.clear_cause_valid && c.clear_cause == 16u);
    /* If the original 0x46 response is erased, NSE-1 retries the same
     * RELEASE COMPLETE as 0x56 (P=1).  It is the BTS's first consumed
     * I-frame and therefore advances once while Channel Release mirrors F. */
    {
        GsmMtCall retry = c;

        release_complete_frame(u, 0x56u, 0x2au);
        assert(gsm_mt_call_prepare(&retry, u, &r) == 1 &&
               r.outbound_valid && !r.retransmit &&
               r.before == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               r.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               !memcmp(r.outbound, channel_release_final,
                       sizeof channel_release_final));
        assert(gsm_mt_call_commit(&retry, &r) == 1 &&
               retry.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               retry.tx_ns == 3u && retry.rx_ns == 4u);
    }
    release_complete_frame(u, 0x46u, 0x2au);
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.before == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
           r.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
           !memcmp(r.outbound, channel_release, sizeof channel_release));
    assert(c.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE && c.tx_ns == 2u &&
           c.rx_ns == 3u);
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
           c.tx_ns == 3u && c.rx_ns == 4u);
    /* RR Channel Release is closed by the exact U-frame pair observed on
     * the live traffic link.  Malformed DISC never queues a response. */
    disc_frame(u);
    u[22] = 0x00u;
    assert(!gsm_mt_call_prepare(&c, u, &r) &&
           r.reason == GSM_MT_CALL_REASON_BAD_MESSAGE &&
           c.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
    disc_frame(u);
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
           r.before == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
           r.after == GSM_MT_CALL_WAIT_UA_DELIVERY &&
           !r.retransmit && !memcmp(r.outbound, release_ua,
                                    sizeof release_ua));
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
           c.tx_ns == 3u && c.rx_ns == 4u &&
           c.traffic_link_admitted);
    /* A repeated DISC replaces an on-air UA transaction and consumes no
     * I-frame sequence state. */
    assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.retransmit &&
           r.before == GSM_MT_CALL_WAIT_UA_DELIVERY &&
           r.after == GSM_MT_CALL_WAIT_UA_DELIVERY &&
           !memcmp(r.outbound, release_ua, sizeof release_ua));
    assert(gsm_mt_call_commit(&c, &r) == 1 &&
           c.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
           c.tx_ns == 3u && c.rx_ns == 4u);
    assert(gsm_mt_call_admit_ua_delivery(&c) == 1 &&
           c.state == GSM_MT_CALL_RELEASED &&
           !c.traffic_link_admitted);
    assert(gsm_mt_call_admit_ua_delivery(&c) == 0);
    /* The recorded cause survives the DISC/UA tail; init clears it. */
    assert(c.clear_cause_valid && c.clear_cause == 16u);
    gsm_mt_call_init(&c);
    assert(!c.clear_cause_valid && c.clear_cause == 0u);
    /* First clearing cause wins at commit level: a later cause-carrying
     * result cannot overwrite the recorded cause.  (No live transition
     * produces a second cause — each clearing leaves its pre-clearing
     * state — so this pins the guarantee with a fabricated result.) */
    {
        GsmMtCall fw;
        GsmMtCallResult first, second;
        gsm_mt_call_init(&fw);
        fw.state = GSM_MT_CALL_WAIT_CONNECT;
        fw.source_sequence = 7u;
        memset(&first, 0, sizeof first);
        first.before = GSM_MT_CALL_WAIT_CONNECT;
        first.after = GSM_MT_CALL_WAIT_RELEASE_COMPLETE;
        first.source_sequence = 8u;
        first.reason = GSM_MT_CALL_REASON_NONE;
        first.outbound_valid = 1u;
        first.clear_cause = 17u;
        first.clear_cause_valid = 1u;
        assert(gsm_mt_call_commit(&fw, &first) == 1 &&
               fw.clear_cause_valid && fw.clear_cause == 17u);
        memset(&second, 0, sizeof second);
        second.before = GSM_MT_CALL_WAIT_RELEASE_COMPLETE;
        second.after = GSM_MT_CALL_WAIT_CHANNEL_RELEASE;
        second.source_sequence = 9u;
        second.reason = GSM_MT_CALL_REASON_NONE;
        second.outbound_valid = 1u;
        second.clear_cause = 16u;
        second.clear_cause_valid = 1u;
        assert(gsm_mt_call_commit(&fw, &second) == 1 &&
               fw.clear_cause_valid && fw.clear_cause == 17u);
    }
    /* Stateless SETUP info: variable CLI over caller BCD. The 10-digit
     * vector must reproduce the fixed builder's L3 tail byte-for-byte. */
    {
        static const uint8_t bcd10[5] = { 0x21u, 0x43u, 0x65u, 0x87u, 0x09u };
        static const uint8_t tail10[8] = {
            0x5cu, 0x06u, 0x81u, 0x21u, 0x43u, 0x65u, 0x87u, 0x09u
        };
        static const uint8_t bcd3[2] = { 0x21u, 0xF3u };
        uint8_t info[GSM_MT_CALL_SETUP_INFO_MAX];
        uint8_t frame[GSM_MT_CALL_FRAME_BYTES];
        assert(gsm_mt_call_setup_info(info, bcd10, sizeof bcd10) == 18u);
        assert(!memcmp(info + 10, tail10, sizeof tail10));
        assert(gsm_mt_call_build_setup(frame) == 1);
        assert(!memcmp(frame + 3, info, 18u));
        assert(gsm_mt_call_setup_info(info, bcd3, sizeof bcd3) == 15u);
        assert(info[11] == 0x03u && info[13] == 0x21u && info[14] == 0xF3u);
        assert(gsm_mt_call_setup_info(info, bcd10, 11u) == 0u);
        assert(gsm_mt_call_setup_info(0, bcd10, sizeof bcd10) == 0u);
        assert(gsm_mt_call_setup_info(info, 0, 1u) == 0u);
    }
    /* Pre-answer user reject in WAIT_CONNECT: the live `01 02 15 83 25 02
     * E0 91` frame is consumed, RELEASE is queued, cause 17 is recorded,
     * and the reused RELEASE COMPLETE / Channel Release / DISC / UA tail
     * closes the call. */
    {
        static const uint8_t rel[23] = {
            3,0x40,0x09,0x03,0x2d,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        static const uint8_t rel_final[23] = {
            3,0x50,0x09,0x03,0x2d,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        static const uint8_t chrel[23] = {
            3,0x72,0x0d,0x06,0x0d,0x00,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        static const uint8_t chrel_p0[23] = {
            3,0x62,0x0d,0x06,0x0d,0x00,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        GsmMtCall rj;
        drive_to_wait_connect(&rj);
        assert(!rj.clear_cause_valid);
        /* Wrong-cause and wrong-message lookalikes stay rejected. */
        disconnect17_frame(u, 0x02u, 0x25u); u[7] = 0x90u; /* base, cause 16 */
        assert(!gsm_mt_call_prepare(&rj, u, &r) &&
               r.reason == GSM_MT_CALL_REASON_BAD_MESSAGE);
        disconnect17_frame(u, 0x02u, 0x25u); u[7] = 0x92u; /* cause 18 */
        assert(!gsm_mt_call_prepare(&rj, u, &r) &&
               r.reason == GSM_MT_CALL_REASON_BAD_MESSAGE);
        release_ms_frame(u, 0x02u, 0x2du);
        assert(!gsm_mt_call_prepare(&rj, u, &r) &&
               r.reason == GSM_MT_CALL_REASON_BAD_MESSAGE);
        assert(rj.state == GSM_MT_CALL_WAIT_CONNECT);
        disconnect17_frame(u, 0x02u, 0x25u);
        assert(gsm_mt_call_prepare(&rj, u, &r) == 1 && r.outbound_valid &&
               r.before == GSM_MT_CALL_WAIT_CONNECT &&
               r.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               !memcmp(r.outbound, rel, sizeof rel) &&
               r.clear_cause_valid && r.clear_cause == 17u);
        assert(gsm_mt_call_commit(&rj, &r) == 1 &&
               rj.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               rj.tx_ns == 1u && rj.rx_ns == 2u &&
               rj.clear_cause_valid && rj.clear_cause == 17u);
        /* Live pre-answer RELEASE COMPLETE is 0x6A (`01 24 09 83 6A`,
         * P=0 first response); Channel Release carries F=0. */
        release_complete_frame(u, 0x24u, 0x6au);
        assert(gsm_mt_call_prepare(&rj, u, &r) == 1 && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               !memcmp(r.outbound, chrel_p0, sizeof chrel_p0));
        assert(gsm_mt_call_commit(&rj, &r) == 1 &&
               rj.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               rj.tx_ns == 2u && rj.rx_ns == 3u);
        close_air_link(&rj);
        assert(rj.clear_cause_valid && rj.clear_cause == 17u);
        /* The T200 P=1 repost (`01 12 ...`) mirrors F=1 in RELEASE, and a
         * P=1 RELEASE COMPLETE retry (`01 34 09 83 6A`) mirrors F=1 in
         * Channel Release through the same tail. */
        drive_to_wait_connect(&rj);
        disconnect17_frame(u, 0x12u, 0x25u);
        assert(gsm_mt_call_prepare(&rj, u, &r) == 1 && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               !memcmp(r.outbound, rel_final, sizeof rel_final) &&
               r.clear_cause_valid && r.clear_cause == 17u);
        assert(gsm_mt_call_commit(&rj, &r) == 1 &&
               rj.clear_cause_valid && rj.clear_cause == 17u);
        release_complete_frame(u, 0x34u, 0x6au);
        assert(gsm_mt_call_prepare(&rj, u, &r) == 1 && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               !memcmp(r.outbound, chrel, sizeof chrel));
        assert(gsm_mt_call_commit(&rj, &r) == 1 &&
               rj.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
        close_air_link(&rj);
        assert(rj.clear_cause_valid && rj.clear_cause == 17u);
    }
    /* Pre-ALERTING reject: DISCONNECT-17 in WAIT_ALERTING takes the same
     * RELEASE tail on the SDCCH sequence space. */
    {
        static const uint8_t rel[23] = {
            3,0x42,0x09,0x03,0x2d,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        static const uint8_t chrel[23] = {
            3,0x64,0x0d,0x06,0x0d,0x00,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        GsmMtCall rj;
        drive_to_wait_alerting(&rj);
        /* Both N(SD) parities are accepted pre-ALERTING; the toggle
         * predicts N(SD)=1 for the second message. */
        disconnect17_frame(u, 0x22u, 0x25u);
        assert(gsm_mt_call_prepare(&rj, u, &r) == 1 &&
               r.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               r.clear_cause_valid && r.clear_cause == 17u);
        disconnect17_frame(u, 0x22u, 0x65u);
        assert(gsm_mt_call_prepare(&rj, u, &r) == 1 && r.outbound_valid &&
               r.before == GSM_MT_CALL_WAIT_ALERTING &&
               r.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               !memcmp(r.outbound, rel, sizeof rel) &&
               r.clear_cause_valid && r.clear_cause == 17u);
        assert(gsm_mt_call_commit(&rj, &r) == 1 &&
               rj.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               rj.tx_ns == 2u && rj.rx_ns == 2u &&
               rj.clear_cause_valid && rj.clear_cause == 17u);
        release_complete_frame(u, 0x44u, 0x2au);
        assert(gsm_mt_call_prepare(&rj, u, &r) == 1 && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               !memcmp(r.outbound, chrel, sizeof chrel));
        assert(gsm_mt_call_commit(&rj, &r) == 1 &&
               rj.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
        close_air_link(&rj);
        assert(rj.clear_cause_valid && rj.clear_cause == 17u);
    }
    /* T301 no-answer: the network originates DISCONNECT-19 in WAIT_CONNECT,
     * answers a supervisory RR without advancing, consumes the handset
     * RELEASE with RELEASE COMPLETE, then originates RR Channel Release
     * into the shared DISC/UA tail.  Cause 19 is recorded at origination. */
    {
        static const uint8_t disc19[23] = {
            3,0x20,0x15,0x03,0x25,0x02,0xe0,0x93,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b
        };
        static const uint8_t relcomp[23] = {
            3,0x42,0x09,0x03,0x2a,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        static const uint8_t chrel[23] = {
            3,0x44,0x0d,0x06,0x0d,0x00,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        GsmMtCall t;
        gsm_mt_call_init(&t);
        assert(!gsm_mt_call_prepare_t301_disconnect(&t, &r) &&
               r.reason == GSM_MT_CALL_REASON_OUT_OF_ORDER);
        assert(!gsm_mt_call_prepare_network_channel_release(&t, &r) &&
               r.reason == GSM_MT_CALL_REASON_OUT_OF_ORDER);
        drive_to_wait_connect(&t);
        assert(!gsm_mt_call_prepare_network_channel_release(&t, &r) &&
               r.reason == GSM_MT_CALL_REASON_OUT_OF_ORDER);
        assert(gsm_mt_call_prepare_t301_disconnect(&t, &r) == 1 &&
               r.outbound_valid &&
               r.before == GSM_MT_CALL_WAIT_CONNECT &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               !memcmp(r.outbound, disc19, sizeof disc19) &&
               r.clear_cause_valid && r.clear_cause == 19u);
        assert(t.state == GSM_MT_CALL_WAIT_CONNECT && t.tx_ns == 0u &&
               t.rx_ns == 1u && !t.clear_cause_valid);
        assert(gsm_mt_call_commit(&t, &r) == 1 &&
               t.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               t.tx_ns == 1u && t.rx_ns == 1u &&
               t.clear_cause_valid && t.clear_cause == 19u);
        /* A bare RR (N(R)=tx) is answered without advancing either space. */
        rr_ul_frame(u, 0x03u, 0x21u);
        assert(gsm_mt_call_prepare(&t, u, &r) == 1 && r.outbound_valid &&
               r.retransmit && r.supervisory &&
               r.before == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               !memcmp(r.outbound, rr1, sizeof rr1));
        assert(gsm_mt_call_commit(&t, &r) == 1 &&
               t.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               t.tx_ns == 1u && t.rx_ns == 1u &&
               t.clear_cause_valid && t.clear_cause == 19u);
        rr_ul_frame(u, 0x03u, 0x31u);
        assert(gsm_mt_call_prepare(&t, u, &r) == 1 &&
               !memcmp(r.outbound, rr1_final, sizeof rr1_final));
        assert(gsm_mt_call_commit(&t, &r) == 1);
        rr_ul_frame(u, 0x03u, 0x41u);
        assert(!gsm_mt_call_prepare(&t, u, &r) &&
               r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE);
        /* Wrong-sequence RELEASE is rejected; the exact RELEASE advances. */
        release_ms_frame(u, 0x20u, 0x2du);
        assert(!gsm_mt_call_prepare(&t, u, &r) &&
               r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE);
        release_ms_frame(u, 0x22u, 0x2du);
        assert(gsm_mt_call_prepare(&t, u, &r) == 1 && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               !memcmp(r.outbound, relcomp, sizeof relcomp) &&
               !r.clear_cause_valid);
        assert(gsm_mt_call_commit(&t, &r) == 1 &&
               t.state == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               t.tx_ns == 2u && t.rx_ns == 2u &&
               t.clear_cause_valid && t.clear_cause == 19u);
        /* Nothing is consumed while Channel Release origination pends. */
        release_complete_frame(u, 0x44u, 0x2au);
        assert(!gsm_mt_call_prepare(&t, u, &r) &&
               r.reason == GSM_MT_CALL_REASON_OUT_OF_ORDER);
        assert(gsm_mt_call_prepare_network_channel_release(&t, &r) == 1 &&
               r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               !memcmp(r.outbound, chrel, sizeof chrel));
        assert(gsm_mt_call_commit(&t, &r) == 1 &&
               t.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               t.tx_ns == 3u && t.rx_ns == 2u);
        close_air_link(&t);
        assert(t.clear_cause_valid && t.clear_cause == 19u);
        /* N(SD) belongs to RR, not the CC message type. A preceding
         * STATUS may change the uplink toggle without changing RELEASE. */
        drive_to_wait_connect(&t);
        assert(gsm_mt_call_prepare_t301_disconnect(&t, &r) == 1);
        assert(gsm_mt_call_commit(&t, &r) == 1);
        release_ms_frame(u, 0x22u, 0x6du);
        assert(gsm_mt_call_prepare(&t, u, &r) && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               !memcmp(r.outbound, relcomp, sizeof relcomp));
        assert(t.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE);
        release_ms_frame(u, 0x22u, 0x2du);
        assert(gsm_mt_call_prepare(&t, u, &r) == 1 && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               !memcmp(r.outbound, relcomp, sizeof relcomp));
        assert(gsm_mt_call_commit(&t, &r) == 1);
        /* NSE-3 RELEASE carries Cause 16 (P=0 first send, P=1 T200 retry
         * with F mirrored). Pre-fix: BAD_MESSAGE; post-fix: consumed. */
        {
            static const uint8_t relcomp_final[23] = {
                3,0x52,0x09,0x03,0x2a,
                0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
                0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
            };
            drive_to_wait_connect(&t);
            assert(gsm_mt_call_prepare_t301_disconnect(&t, &r) == 1);
            assert(gsm_mt_call_commit(&t, &r) == 1);
            release_ms_cause_frame(u, 0x22u);
            assert(gsm_mt_call_prepare(&t, u, &r) == 1 && r.outbound_valid &&
                   r.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
                   !memcmp(r.outbound, relcomp, sizeof relcomp));
            assert(gsm_mt_call_commit(&t, &r) == 1);
            drive_to_wait_connect(&t);
            assert(gsm_mt_call_prepare_t301_disconnect(&t, &r) == 1);
            assert(gsm_mt_call_commit(&t, &r) == 1);
            release_ms_cause_frame(u, 0x32u);
            assert(gsm_mt_call_prepare(&t, u, &r) == 1 && r.outbound_valid &&
                   r.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
                   !memcmp(r.outbound, relcomp_final, sizeof relcomp_final));
            assert(gsm_mt_call_commit(&t, &r) == 1);
            /* Fail-closed: any other cause value stays rejected. */
            drive_to_wait_connect(&t);
            assert(gsm_mt_call_prepare_t301_disconnect(&t, &r) == 1);
            assert(gsm_mt_call_commit(&t, &r) == 1);
            release_ms_cause_frame(u, 0x22u); u[8] = 0x91u;
            assert(!gsm_mt_call_prepare(&t, u, &r) &&
                   r.reason == GSM_MT_CALL_REASON_BAD_MESSAGE);
            assert(t.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE);
        }
    }
    /* Network clearing of the answered call: the poll boundary originates
     * normal CC DISCONNECT cause 16 in COMPLETE and awaits the handset
     * RELEASE in WAIT_NETWORK_RELEASE.  Refused outside COMPLETE,
     * non-mutating until commit, and cause 16 sticks for the call. */
    {
        static const uint8_t disc16[23] = {
            3,0x42,0x15,0x03,0x25,0x02,0xe0,0x90,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b
        };
        static const uint8_t relcomp16[23] = {
            3,0x64,0x09,0x03,0x2a,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        GsmMtCall t;
        GsmMtCall early;
        gsm_mt_call_init(&t);
        assert(!gsm_mt_call_prepare_network_disconnect(&t, &r) &&
               r.reason == GSM_MT_CALL_REASON_OUT_OF_ORDER);
        /* Pre-traffic setup states clear the same way once the
         * transaction exists: the frame carries the live counters. */
        gsm_mt_call_init(&early);
        early.state = GSM_MT_CALL_WAIT_ALERTING;
        early.tx_ns = 2u;
        early.rx_ns = 3u;
        assert(gsm_mt_call_prepare_network_disconnect(&early, &r) == 1 &&
               r.outbound_valid &&
               r.before == GSM_MT_CALL_WAIT_ALERTING &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               r.outbound[0] == 0x03u && r.outbound[1] == 0x64u &&
               r.outbound[2] == 0x15u && r.outbound[4] == 0x25u &&
               r.outbound[7] == 0x90u &&
               r.clear_cause == 16u && r.clear_cause_valid);
        assert(gsm_mt_call_commit(&early, &r) == 1 &&
               early.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               early.tx_ns == 3u && early.rx_ns == 3u);
        drive_to_complete(&t);
        assert(gsm_mt_call_prepare_network_disconnect(&t, &r) == 1 &&
               r.outbound_valid &&
               r.before == GSM_MT_CALL_COMPLETE &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               !memcmp(r.outbound, disc16, sizeof disc16) &&
               r.clear_cause_valid && r.clear_cause == 16u);
        /* Non-mutating until commit: state and sequences hold. */
        assert(t.state == GSM_MT_CALL_COMPLETE && t.tx_ns == 1u &&
               t.rx_ns == 2u && !t.clear_cause_valid);
        assert(gsm_mt_call_commit(&t, &r) == 1 &&
               t.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               t.tx_ns == 2u && t.rx_ns == 2u &&
               t.clear_cause_valid && t.clear_cause == 16u);
        /* A still-ringing call clears the same way: DISCONNECT-16
         * from WAIT_CONNECT (normal clearing, not T301's 19), with
         * the same tail. */
        drive_to_wait_connect(&t);
        assert(gsm_mt_call_prepare_network_disconnect(&t, &r) == 1 &&
               r.outbound_valid &&
               r.before == GSM_MT_CALL_WAIT_CONNECT &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               r.outbound[7] == 0x90u &&
               r.clear_cause_valid && r.clear_cause == 16u);
        assert(t.state == GSM_MT_CALL_WAIT_CONNECT && t.tx_ns == 0u &&
               t.rx_ns == 1u && !t.clear_cause_valid);
        assert(gsm_mt_call_commit(&t, &r) == 1 &&
               t.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               t.tx_ns == 1u && t.rx_ns == 1u &&
               t.clear_cause_valid && t.clear_cause == 16u);
        release_ms_frame(u, 0x22u, 0x2du);
        assert(gsm_mt_call_prepare(&t, u, &r) == 1 && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE);
        assert(gsm_mt_call_commit(&t, &r) == 1 &&
               t.state == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               t.clear_cause_valid && t.clear_cause == 16u);
        /* Restore the answered-call precondition for the wrong-sequence
         * checks below. */
        drive_to_complete(&t);
        assert(gsm_mt_call_prepare_network_disconnect(&t, &r) == 1);
        assert(gsm_mt_call_commit(&t, &r) == 1 &&
               t.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE);
        /* Handset RELEASE (N(S)=2, N(R)=2) advances with RELEASE
         * COMPLETE; a wrong-sequence RELEASE is rejected. */
        release_ms_frame(u, 0x42u, 0x2du);
        assert(!gsm_mt_call_prepare(&t, u, &r) &&
               r.reason == GSM_MT_CALL_REASON_BAD_SEQUENCE);
        release_ms_frame(u, 0x44u, 0x2du);
        assert(gsm_mt_call_prepare(&t, u, &r) == 1 && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               !memcmp(r.outbound, relcomp16, sizeof relcomp16) &&
               !r.clear_cause_valid);
        assert(gsm_mt_call_commit(&t, &r) == 1 &&
               t.state == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               t.tx_ns == 3u && t.rx_ns == 3u &&
               t.clear_cause_valid && t.clear_cause == 16u);
    }
    /* A rapid Answer on a 3310 can put CONNECT on the last SDCCH
     * I-frame, whose N(R) also acknowledges the Assignment Command. */
    drive_to_wait_alerting(&c);
    alerting(u);
    assert(gsm_mt_call_step(&c, u, &r));
    cm_complete(u);
    assert(gsm_mt_call_step(&c, u, &r));
    assert(c.state == GSM_MT_CALL_WAIT_ASSIGNMENT);
    {
        GsmMtCall old = c;
        connect_frame(u, 0x46u);
        assert(!gsm_mt_call_admit_assignment_connect(&c, u));
        connect_frame(u, 0x64u);
        assert(!gsm_mt_call_admit_assignment_connect(&c, u));
        connect_frame(u, 0x66u);
        u[3] = 0x03u;
        assert(!gsm_mt_call_admit_assignment_connect(&c, u));
        connect_frame(u, 0x66u);
        u[5] = 0x00u;
        assert(!gsm_mt_call_admit_assignment_connect(&c, u));
        assert(!memcmp(&c, &old, sizeof c));
    }
    connect_frame(u, 0x66u);
    assert(gsm_mt_call_admit_assignment_connect(&c, u));
    assert(!gsm_mt_call_admit_assignment_connect(&c, u));
    assert(c.connect_before_assignment && c.state == GSM_MT_CALL_WAIT_ASSIGNMENT &&
           !c.traffic_link_admitted && c.tx_ns == 3u && c.rx_ns == 4u);
    assignment_complete(u);
    assert(!gsm_mt_call_prepare(&c, u, &r));
    assert(gsm_mt_call_admit_traffic_link(&c));
    assert(c.tx_ns == 0u && c.rx_ns == 0u);
    assert(gsm_mt_call_step(&c, u, &r) && r.late_assignment &&
           !memcmp(r.outbound, late_connect_ack, sizeof late_connect_ack));
    assert(c.state == GSM_MT_CALL_COMPLETE && c.tx_ns == 1u && c.rx_ns == 1u);

    /* Repeating CONNECT under the new sequence space while acknowledging
     * the network CC reply only needs RR. Mirror the poll on a retry. */
    connect_frame(u, 0x26u);
    assert(!gsm_mt_call_prepare(&c, u, &r));
    connect_frame(u, 0x42u);
    assert(!gsm_mt_call_prepare(&c, u, &r));
    connect_frame(u, 0x22u);
    assert(gsm_mt_call_step(&c, u, &r) && r.supervisory && r.retransmit);
    assert(r.outbound[0] == 1u && r.outbound[1] == 0x41u && r.outbound[2] == 1u);
    assert(c.tx_ns == 1u && c.rx_ns == 2u);
    connect_frame(u, 0x32u);
    assert(gsm_mt_call_step(&c, u, &r) && r.supervisory && r.outbound[1] == 0x51u);
    assert(c.state == GSM_MT_CALL_COMPLETE && c.tx_ns == 1u && c.rx_ns == 2u);

    /* ROM6 late assignment: CONNECT is the next in-sequence SDCCH frame
     * after ALERTING and acknowledges the A5/0 command at LAPDm.  Preserve
     * it while Assignment establishes a fresh FACCH link, then combine the
     * Assignment Complete acknowledgement with CC CONNECT ACKNOWLEDGE. */
    drive_to_wait_alerting(&c);
    alerting(u);
    assert(gsm_mt_call_step(&c, u, &r) &&
           c.state == GSM_MT_CALL_WAIT_CIPHER_COMPLETE);
    connect_frame(u, 0x44u);
    assert(gsm_mt_call_prepare(&c, u, &r) && r.outbound_valid &&
           r.late_assignment &&
           r.before == GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
           r.after == GSM_MT_CALL_WAIT_LATE_ASSIGNMENT &&
           !memcmp(r.outbound, late_sdcch_connect_ack,
                   sizeof late_sdcch_connect_ack));
    assert(gsm_mt_call_commit(&c, &r) &&
           c.state == GSM_MT_CALL_WAIT_LATE_ASSIGNMENT &&
           c.connect_before_assignment && c.tx_ns == 3u && c.rx_ns == 3u);
    cm_complete(u); u[1] = 0x66u;
    assert(gsm_mt_call_prepare(&c, u, &r) &&
           r.after == GSM_MT_CALL_WAIT_ASSIGNMENT && r.late_assignment &&
           r.outbound[1] == 0x86u);
    assert(gsm_mt_call_commit(&c, &r) && c.tx_ns == 4u && c.rx_ns == 4u);
    assert(gsm_mt_call_admit_traffic_link(&c));
    assignment_complete(u);
    assert(gsm_mt_call_prepare(&c, u, &r) && r.outbound_valid &&
           r.late_assignment && r.before == GSM_MT_CALL_WAIT_ASSIGNMENT &&
           r.after == GSM_MT_CALL_COMPLETE &&
           !memcmp(r.outbound, late_connect_ack, sizeof late_connect_ack));
    assert(gsm_mt_call_commit(&c, &r) &&
           c.state == GSM_MT_CALL_COMPLETE && c.tx_ns == 1u && c.rx_ns == 1u);
    /* Live ROM6 dropping-call failure: in COMPLETE (late-assignment
     * sequence space tx=1/rx=1) the handset reports CC STATUS cause 98
     * as I N(S)=1/N(R)=1.  CC needs no action, but LAPDm still owes the
     * acknowledgement or the handset retransmits at T200 until the link
     * dies.  The RR response (address 0x01) consumes a new N(S),
     * re-acks a duplicate, and mirrors F; an out-of-window N(S) stays
     * rejected.  Mirrors the MO ACTIVE RR-ack precedent. */
    {
        static const uint8_t rr_status[23] = {
            1,0x41,1,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        static const uint8_t rr_status_final[23] = {
            1,0x51,1,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,
            0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b,0x2b
        };
        status_frame(u, 0x38u); /* N(S)=4: outside the receive window */
        assert(!gsm_mt_call_prepare(&c, u, &r) &&
               r.reason == GSM_MT_CALL_REASON_DUPLICATE);
        status_frame(u, 0x22u); /* first send, P=0 */
        assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
               r.supervisory && r.retransmit &&
               r.before == GSM_MT_CALL_COMPLETE &&
               r.after == GSM_MT_CALL_COMPLETE &&
               !memcmp(r.outbound, rr_status, sizeof rr_status));
        assert(gsm_mt_call_commit(&c, &r) == 1 &&
               c.state == GSM_MT_CALL_COMPLETE && c.tx_ns == 1u &&
               c.rx_ns == 2u);
        status_frame(u, 0x32u); /* T200 retry, P=1: re-ack, no consume */
        assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
               r.supervisory &&
               !memcmp(r.outbound, rr_status_final,
                       sizeof rr_status_final));
        assert(gsm_mt_call_commit(&c, &r) == 1 &&
               c.state == GSM_MT_CALL_COMPLETE && c.tx_ns == 1u &&
               c.rx_ns == 2u);
        /* The next in-sequence I-frame (DISCONNECT N(S)=2) still clears
         * normally after the STATUS consumption. */
        disconnect_frame(u, 0x24u);
        /* Native repeated-call capture: STATUS changes the MS N(SD)
         * toggle, so normal clearing now carries base type 0x25. */
        u[4] = 0x25u;
        assert(gsm_mt_call_prepare(&c, u, &r) == 1 && r.outbound_valid &&
               r.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               !memcmp(r.outbound, release, sizeof release));
        assert(gsm_mt_call_commit(&c, &r) == 1 &&
               c.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               c.tx_ns == 2u && c.rx_ns == 3u);
    }

    test_network_clear_late_rr();
    test_setup_reject_phases();
    test_clearing_nsd();
    puts("gsm_mt_call: protocol vectors PASS"); return 0;
}
