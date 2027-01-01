#include "harness/scenarios/gsm_live_peer.h"
#include "harness/scenarios/gsm_live_peer_link.h"
#include "harness/scenarios/gsm_live_peer_sms.h"

#include "harness/diagnostics/contract.h"
#include "harness/scenarios/gsm_call_adapter.h"
#include "harness/scenarios/gsm_mo_call_adapter.h"
#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "gsm/radio/gsm_radio_tch_audio.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/*
 * This is a coordinator boundary test.  It feeds one coherent physical
 * registration prelude and the exact CM-SERVICE SABM accepted by the real
 * MO-SMS adapter.  RF queueing and the other protocol owners are stubbed at
 * their host seams; no display, keypad, or firmware state is involved.
 */

static CobbaRfState g_rf;
/* Ports and the opaque owner refer to the same runtime, as in production. */
#define g_bts (g_rf.bts)
#define g_radio (g_rf.radio)
#define g_handset (g_rf.handset)
#define g_observer (g_rf.observer)
#define g_bts_on (g_rf.bts_on)
#define g_bts_phase_qs (g_rf.bts_phase_qs)
#define g_ctsi_oracle (g_rf.ctsi_oracle)
#define g_ctsi_bcch_sch (g_rf.ctsi_bcch_sch)
#define g_log_on (g_rf.log_on)
#define g_lcg (g_rf.lcg)
static unsigned call_p1_seen;

void gsm_call_p1_init(GsmCallP1Adapter *adapter,
                      GsmCallP1NextEvidence next, void *opaque)
{
    memset(adapter, 0, sizeof *adapter);
    adapter->next = next;
    adapter->next_opaque = opaque;
}

int gsm_call_p1_provision(GsmCallP1Adapter *adapter, const char *imsi)
{
    (void)imsi;
    if (!adapter)
        return 0;
    adapter->provisioned = 1u;
    return 1;
}

int gsm_call_p1_set_caller_number(GsmCallP1Adapter *adapter,
                                  const char *number)
{
    (void)adapter;
    return number && *number;
}

int gsm_call_p1_rearm(GsmCallP1Adapter *adapter)
{
    return adapter != NULL;
}

int gsm_call_p1_rearm_ledgers_clear(const GsmCallP1Adapter *adapter)
{
    return adapter != NULL;
}

int gsm_call_p1_retry_page(GsmCallP1Adapter *adapter)
{
    return adapter != NULL;
}

int gsm_call_p1_start_network_clear(GsmCallP1Adapter *adapter)
{
    return adapter != NULL;
}

int gsm_call_p1_service(GsmCallP1Adapter *adapter, unsigned budget)
{
    (void)budget;
    return adapter != NULL ? 0 : -1;
}

int gsm_call_p1_service_tick(GsmCallP1Adapter *adapter)
{
    return gsm_call_p1_service(adapter, 1u);
}

int gsm_call_p1_service_from_cobba(GsmCallP1Adapter *adapter,
                                   unsigned budget)
{
    return gsm_call_p1_service(adapter, budget);
}

int gsm_call_p1_service_native(GsmCallP1Adapter *adapter,
                               const NativeD2mReport *report)
{
    return adapter && report ? 0 : -1;
}

int gsm_call_p1_service_from_native(GsmCallP1Adapter *adapter,
                                    const NativeD2mReport *report)
{
    return gsm_call_p1_service_native(adapter, report);
}

void gsm_mo_call_p1_init(GsmMoCallP1Adapter *adapter,
                         unsigned alert_dwell_frames)
{
    (void)alert_dwell_frames;
    memset(adapter, 0, sizeof *adapter);
}

int gsm_mo_call_p1_arm(GsmMoCallP1Adapter *adapter)
{
    if (!adapter)
        return 0;
    adapter->armed = 1u;
    return 1;
}

int gsm_mo_call_p1_service_from_cobba(GsmMoCallP1Adapter *adapter,
                                      unsigned budget)
{
    (void)budget;
    return adapter != NULL ? 0 : -1;
}

/* Fixture emulation of the native observer seam: the cursor advances
 * past every sequenced report (even a malformed one) and stale or
 * unsequenced reports are refused — but nothing is ever retained or
 * acted on.  Diagnostic cursor only. */
static uint64_t g_native_last_sequence;

int gsm_mo_call_p1_service_native(GsmMoCallP1Adapter *adapter,
                                  const NativeD2mReport *report)
{
    if (!adapter || !report)
        return -1;
    if (!report->sequence || report->sequence <= g_native_last_sequence)
        return 0;
    g_native_last_sequence = report->sequence;
    return 0;
}

int gsm_mo_call_p1_service_from_native(GsmMoCallP1Adapter *adapter,
                                       const NativeD2mReport *report)
{
    return gsm_mo_call_p1_service_native(adapter, report);
}

static unsigned g_mo_emit_alerting_seen;
static uint32_t g_mo_emit_alerting_fn;
static unsigned g_mo_emit_connect_seen;
static uint32_t g_mo_emit_connect_fn;
static unsigned g_mo_net_clear_seen;
static uint32_t g_mo_net_clear_fn;

int gsm_mo_call_p1_start_network_clear(GsmMoCallP1Adapter *adapter,
                                       uint32_t uplink_fn)
{
    if (!adapter)
        return 0;
    /* Fixture emulation of the production contract: the clear left
     * the adapter, locally originated. */
    g_mo_net_clear_seen++;
    g_mo_net_clear_fn = uplink_fn;
    adapter->link_clear_local = 1u;
    return 1;
}

/* The prelude closure keeps the full MO adapter out; the hold is a plain
 * policy bit and the held CONNECT is covered against the real adapter in
 * tests/test_gsm_mo_call_adapter.c. */
int gsm_mo_call_p1_set_answer_hold(GsmMoCallP1Adapter *adapter, int on)
{
    if (!adapter)
        return 0;
    adapter->call.answer_hold = on ? 1u : 0u;
    return 1;
}

int gsm_mo_call_p1_emit_held_connect(GsmMoCallP1Adapter *adapter,
                                     uint32_t uplink_fn)
{
    if (!adapter)
        return 0;
    g_mo_emit_connect_seen++;
    g_mo_emit_connect_fn = uplink_fn;
    return 1;
}

int gsm_mo_call_p1_emit_held_alerting(GsmMoCallP1Adapter *adapter,
                                      uint32_t uplink_fn)
{
    if (!adapter)
        return 0;
    g_mo_emit_alerting_seen++;
    g_mo_emit_alerting_fn = uplink_fn;
    return 1;
}

int gsm_mo_call_p1_alerting_release_in_flight(
    const GsmMoCallP1Adapter *adapter)
{
    (void)adapter;
    return 0;
}

int gsm_mo_call_p1_connect_release_in_flight(
    const GsmMoCallP1Adapter *adapter)
{
    (void)adapter;
    return 0;
}

int gsm_mo_call_p1_rearm(GsmMoCallP1Adapter *adapter,
                         int bts_registered)
{
    (void)bts_registered;
    return adapter != NULL;
}

int gsm_mo_call_p1_can_rearm(const GsmMoCallP1Adapter *adapter,
                             int bts_registered)
{
    (void)bts_registered;
    return adapter != NULL;
}

int gsm_mo_call_p1_service_event(GsmMoCallP1Adapter *adapter,
                                 const CobbaRfP1Event *event)
{
    if (!adapter || !event)
        return -1;
    ++call_p1_seen;
    return event->type != COBBA_RF_P1_UL_BLOCK ||
           event->ul.lapdm.kind == GSM_UL_LAPDM_SABM;
}


int gsm_mt_sms_adapter_arm(GsmMtSmsAdapter *adapter, const char *imsi)
{
    (void)imsi;
    return adapter != NULL;
}

int gsm_mt_sms_adapter_poll(GsmMtSmsAdapter *adapter)
{
    return adapter != NULL ? 0 : -1;
}

int gsm_mt_sms_adapter_service_event(GsmMtSmsAdapter *adapter,
                                     const CobbaRfP1Event *event)
{
    return adapter && event ? 0 : -1;
}

int gsm_mt_sms_adapter_service_native(GsmMtSmsAdapter *adapter,
                                      const NativeD2mReport *report)
{
    return adapter && report ? 0 : -1;
}

int gsm_mt_sms_adapter_service_from_native(GsmMtSmsAdapter *adapter,
                                           const NativeD2mReport *report)
{
    return gsm_mt_sms_adapter_service_native(adapter, report);
}

const char *gsm_mt_sms_adapter_state_name(
    enum gsm_mt_sms_adapter_state state)
{
    (void)state;
    return "stub";
}

int gsm_mt_sms_adapter_established(const GsmMtSmsAdapter *adapter)
{
    return adapter != NULL;
}

int gsm_mt_sms_adapter_complete(const GsmMtSmsAdapter *adapter)
{
    return adapter != NULL && adapter->transaction_complete;
}

int gsm_mt_sms_adapter_yield_unanswered(GsmMtSmsAdapter *a)
{
    if (!a || !a->started || a->paging_response_seen || a->payload_started || a->pending.pending)
        return 0;
    a->assigned=0u; a->aborting=1u; a->abort_reason=GSM_MT_SMS_ABORT_MO_ACCESS;
    a->transaction_complete=1u; a->state=GSM_MT_SMS_ADAPTER_SMS_COMPLETE;
    return 1;
}

int gsm_radio_tch_audio_bind(GsmBtsState *bts, CobbaRadio *radio)
{
    return bts && radio;
}

int gsm_radio_tch_audio_set(GsmBtsState *bts, CobbaRadio *radio,
                            unsigned mode, int connected)
{
    (void)mode;
    (void)connected;
    return bts && radio;
}

int gsm_radio_tch_audio_set_fish_source(CobbaRadio *radio,
                                        const uint8_t *frames,
                                        unsigned frame_count)
{
    return radio && frames && frame_count;
}

void cobba_rf_tchfill_disable(CobbaRadio *radio)
{
    (void)radio;
}

void cobba_rf_tchfill_enable(CobbaRfOwner *o, unsigned tsc)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *observer = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    (void)bts;
    (void)radio;
    (void)handset;
    (void)observer;
    (void)bts_on;
    (void)bts_phase_qs;
    (void)ctsi_oracle;
    (void)ctsi_bcch_sch;
    (void)log_on;
    (void)lcg;
    (void)tsc;
}

void cobba_rf_contract_peek_state(CobbaRfOwner *o, CobbaRfContractState *out)
{
    const CobbaRfState *rf = o->state;
    (void)rf;
    if (out)
        memset(out, 0, sizeof *out);
}

void cobba_rf_native_channel_state(CobbaRadio *radio,
                                   CobbaRfNativeChannelState *out)
{
    (void)radio;
    if (out)
        memset(out, 0, sizeof *out);
}

int gsm_live_peer_retry_mt_call_page(GsmLivePeer *peer)
{
    (void)peer;
    return 0;
}

/* The actual MO-SMS adapter requires a producer baseline before arm(). */
void cobba_rf_p1_stream_baseline(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *observer = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked;
    (void)bts;
    (void)radio;
    (void)handset;
    (void)observer;
    (void)bts_on;
    (void)bts_phase_qs;
    (void)ctsi_oracle;
    (void)ctsi_bcch_sch;
    (void)log_on;
    (void)lcg;
    (void)bts_locked;
}

/* The isolated coordinator fixture does not link the RF trace owner.  Stale
 * cursor tracing is diagnostic-only, so keep the production path inert here. */
void cobba_rf_p1_stream_trace_stale(CobbaRfOwner *o, const CobbaRfP1Event *event, uint64_t peer_sequence)
{
    CobbaObserverState *observer = o->observer;
    const GsmBtsState *bts = o->bts;
    const CobbaRadio *radio = o->radio;
    const CobbaHandset *handset = o->handset;
    (void)observer;
    (void)bts;
    (void)radio;
    (void)handset;
    (void)event;
    (void)peer_sequence;
}

static void make_peer(GsmLivePeer *peer)
{
    static const uint8_t fish_frames[] = { 0x2au };
    GsmLivePeerRadioPort ports;
    GsmLivePeerConfig config;

    memset(&g_rf, 0, sizeof g_rf);
    memset(&g_bts, 0, sizeof g_bts);
    memset(&g_radio, 0, sizeof g_radio);
    memset(&g_handset, 0, sizeof g_handset);
    memset(&g_observer, 0, sizeof g_observer);
    memset(&ports, 0, sizeof ports);
    ports.opaque_owner = &g_rf;
    ports.bts = &g_bts;
    ports.radio = &g_radio;
    ports.handset = &g_handset;
    ports.observer = &g_observer;
    ports.bts_on = &g_bts_on;
    ports.bts_phase_qs = &g_bts_phase_qs;
    ports.ctsi_oracle = &g_ctsi_oracle;
    ports.ctsi_bcch_sch = &g_ctsi_bcch_sch;
    ports.log_on = &g_log_on;
    ports.lcg = &g_lcg;

    memset(&config, 0, sizeof config);
    config.ports = &ports;
    config.imsi = "234150999999999";
    config.smsc = "+61400000000";
    config.fish_frames = fish_frames;
    config.fish_frame_count = 1u;
    config.mo_call_alert_dwell_frames = 17u;
    assert(gsm_live_peer_init(peer, &config));
    /* Link endpoint bound the way bind() would: the intake addresses it
     * directly, the agent would produce into it. */
    gsm_link_endpoint_init(&peer->link_endpoint);
    gsm_link_endpoint_set_enabled(&peer->link_endpoint, 1);
    g_bts.link_port = &peer->link_endpoint;
    g_mo_emit_alerting_seen = g_mo_emit_connect_seen = 0u;
    g_mo_emit_alerting_fn = g_mo_emit_connect_fn = 0u;
    g_mo_net_clear_seen = 0u;
    g_mo_net_clear_fn = 0u;
    g_native_last_sequence = 0u;
}

/* Emulate an MO voice leg resting under MANUAL hold: the air leg
 * admitted SETUP/assignment and the service parked the automatic
 * ALERTING/CONNECT for the relay's real progress. */
static void emulate_mo_call_held(GsmLivePeer *peer)
{
    peer->state = GSM_LIVE_PEER_MO_CALL;
    peer->mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer->service_ops.answer_policy = GSM_LINK_ANSWER_MANUAL;
    peer->mo_call.call.answer_hold = 1u;
}

/* Inject an agent-side from_net record (what the worker's agent
 * would have delivered). */
static void inject_net(GsmLivePeer *peer, uint8_t kind,
                       const uint8_t *payload, unsigned payload_len)
{
    GsmLinkCtrlRecord rec;

    memset(&rec, 0, sizeof rec);
    rec.kind = kind;
    if (payload_len) {
        memcpy(rec.payload, payload, payload_len);
        rec.payload_len = (uint16_t)payload_len;
    }
    assert(gsm_link_ctrl_deliver(&peer->link_endpoint, &rec));
}

static void inject_mo_status(GsmLivePeer *peer, uint8_t bits)
{
    uint8_t payload[2] = { bits, 0u };

    inject_net(peer, GSM_LINK_CTRL_CALL_STATUS, payload, sizeof payload);
}

static NativeD2mReport native_report(uint64_t sequence, uint32_t fn)
{
    NativeD2mReport r;

    memset(&r, 0, sizeof r);
    r.sequence = sequence;
    r.fn = fn;
    r.fn_valid = 1u;
    return r;
}

static void set_live_assignment(const CobbaRfP1Event *event)
{
    GsmBtsRxAssignment *rx = &g_radio.rx_assignment;

    memset(rx, 0, sizeof *rx);
    rx->generation = event->assignment_generation;
    rx->config_epoch = event->config_epoch;
    rx->valid = rx->locked = rx->config_frozen = 1u;
    rx->channel_type = event->channel_type;
    rx->tn = event->tn;
    rx->subslot = event->subslot;
    rx->tsc = event->tsc;
    rx->arfcn = event->arfcn;
    rx->bsic = event->bsic;
    rx->source_seq = event->sequence + 100u;
    rx->transaction_seq = event->sequence + 200u;
    g_bts.epoch = event->config_epoch;
    g_bts.frozen = 1u;
    g_bts.assignment_generation = event->assignment_generation;
    g_bts.cfg.arfcn = event->arfcn;
    g_bts.cfg.bsic = event->bsic;
}

static void tuple(CobbaRfP1Event *event)
{
    event->assignment_generation = 7u;
    event->config_epoch = 11u;
    event->assignment_valid = 1u;
    event->config_valid = 1u;
    event->arfcn = 42u;
    event->bsic = 3u;
    event->channel_type = 8u;
    event->tn = 2u;
    event->subslot = 0u;
    event->tsc = 5u;
    event->arfcn_valid = 1u;
    event->bsic_valid = 1u;
    event->channel_type_valid = 1u;
    event->tn_valid = 1u;
    event->subslot_valid = 1u;
    event->tsc_valid = 1u;
}

static CobbaRfP1Event event(uint64_t sequence, CobbaRfP1EventType type,
                            uint32_t block_fn)
{
    CobbaRfP1Event out;

    memset(&out, 0, sizeof out);
    out.type = type;
    out.sequence = sequence;
    out.valid = 1u;
    out.decoded = type == COBBA_RF_P1_RACH ? 1u : 0u;
    out.block_fn = block_fn;
    tuple(&out);
    return out;
}

static void assignment_generation(CobbaRfP1Event *event, uint32_t generation)
{
    event->assignment_generation = generation;
    if (event->type == COBBA_RF_P1_UL_BLOCK)
        event->ul.meta.cfg_epoch = generation;
}

static CobbaRfP1Event sms_service_sabm(uint64_t sequence, uint32_t block_fn)
{
    static const uint8_t body[] = {
        0x05u, 0x24u, 0x04u, 0x03u, 0x23u, 0x18u, 0x01u, 0x08u,
        0x29u, 0x80u, 0x10u, 0x00u, 0x00u, 0x00u, 0x00u, 0x10u
    };
    CobbaRfP1Event out = event(sequence, COBBA_RF_P1_UL_BLOCK, block_fn);

    out.decoded = 1u;
    out.ul.decode_result = GSM_UL_DECODE_OK;
    out.ul.lapdm.sapi = 0u;
    out.ul.lapdm.kind = GSM_UL_LAPDM_SABM;
    out.ul.meta.block_fn = block_fn;
    out.ul.meta.cfg_epoch = out.assignment_generation;
    out.ul.meta.source_seq = sequence + 100u;
    out.ul.meta.arfcn = 42u;
    out.ul.meta.bsic = 3u;
    out.ul.meta.tn = 2u;
    out.ul.meta.subslot = 0u;
    out.ul.meta.tsc = 5u;
    out.ul.l2[0] = 0x01u;
    out.ul.l2[1] = 0x3fu;
    out.ul.l2[2] = 0x41u;
    memcpy(out.ul.l2 + 3u, body, sizeof body);
    for (unsigned i = 3u + sizeof body; i < GSM_UA_L2_BYTES; ++i)
        out.ul.l2[i] = 0x2bu;
    return out;
}

static CobbaRfP1Event call_service_sabm(uint64_t sequence, uint32_t block_fn)
{
    CobbaRfP1Event out = sms_service_sabm(sequence, block_fn);

    out.ul.l2[5] = 0x01u;
    return out;
}

static void drive_mo_call_start(GsmLivePeer *peer, uint64_t sequence,
                                uint32_t generation, uint32_t block_fn)
{
    CobbaRfP1Event e;

    e = event(sequence, COBBA_RF_P1_RACH, block_fn);
    assignment_generation(&e, generation);
    assert(gsm_live_peer_service_p1(peer, &e) == 1);
    e = event(sequence + 1u, COBBA_RF_P1_AGCH, block_fn + 50u);
    assignment_generation(&e, generation);
    assert(gsm_live_peer_service_p1(peer, &e) == 1);
    e = event(sequence + 2u, COBBA_RF_P1_ASSIGNMENT, block_fn + 100u);
    assignment_generation(&e, generation);
    assert(gsm_live_peer_service_p1(peer, &e) == 1);
    set_live_assignment(&e);
    e = call_service_sabm(sequence + 3u, block_fn + 200u);
    assignment_generation(&e, generation);
    assert(gsm_live_peer_service_p1(peer, &e) == 1);
    assert(peer->state == GSM_LIVE_PEER_MO_CALL);
    assert(peer->mo_owner == GSM_LIVE_PEER_MO_CALL_OWNER);
}

static void test_second_mo_call_after_finish(void)
{
    GsmLivePeer peer;
    GsmLivePeerStatus status;

    make_peer(&peer);
    drive_mo_call_start(&peer, 1u, 7u, 100u);

    peer.mo_call.assignment_generation = 7u;
    peer.mo_call.config_epoch = 11u;
    peer.mo_call.last_tx_source_sequence = 104u;
    peer.mo_call.call.state = GSM_MO_CALL_RELEASED;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    gsm_live_peer_status(&peer, &status);
    if (status.state != GSM_LIVE_PEER_READY) {
        fprintf(stderr,
                "first MO finish rejected: state=%s reason=%s "
                "adapter_state=%d pending=%u retry=%u sacch=%u\n",
                status.state_name, status.reason_name,
                (int)peer.mo_call.call.state,
                peer.mo_call.pending.pending, peer.mo_call.retry_valid,
                peer.mo_call.sacch_stream_on);
    }
    assert(status.state == GSM_LIVE_PEER_READY);
    assert(peer.mo_owner == GSM_LIVE_PEER_MO_NONE);

    drive_mo_call_start(&peer, 10u, 8u, 1000u);
    gsm_live_peer_status(&peer, &status);
    assert(status.state == GSM_LIVE_PEER_MO_CALL);
    assert(status.reason == GSM_LIVE_PEER_REASON_NONE);
    puts("mo-prelude: second MO call after finish ok");
}

static int start_ss(GsmLivePeer *peer)
{
    CobbaRfP1Event e = event(1u, COBBA_RF_P1_RACH, 100u);
    assert(gsm_live_peer_service_p1(peer, &e));
    e = event(2u, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_live_peer_service_p1(peer, &e));
    e = event(3u, COBBA_RF_P1_ASSIGNMENT, 200u);
    assert(gsm_live_peer_service_p1(peer, &e));
    set_live_assignment(&e);
    e = call_service_sabm(4u, 300u);
    e.ul.l2[5] = GSM_MO_SERVICE_SS;
    return gsm_live_peer_service_p1(peer, &e);
}

static void test_ss_follows_subscriber(void)
{
    GsmLivePeer peer;
    make_peer(&peer);
    assert(!start_ss(&peer)); /* mismatched IMSI */
    assert(peer.state == GSM_LIVE_PEER_READY && !peer.ss.completed);
    make_peer(&peer);
    strcpy(peer.imsi, "208010000000001");
    assert(start_ss(&peer));
    assert(peer.state == GSM_LIVE_PEER_SS && peer.mo_call.call.ss_enabled);
    assert(!peer.link_was_in_call && !gsm_live_peer_subscription(&peer));
    peer.mo_call.assignment_generation = 7u;
    peer.mo_call.config_epoch = 11u;
    peer.mo_call.last_tx_source_sequence = 104u;
    GsmMoSs *ss = &peer.mo_call.call.ss;
    ss->reply.operation = 12;
    ss->reply.service = 0x41;
    ss->reply.subscriber.waiting = 1;
    ss->sent = ss->reply.length = 21;
    peer.mo_call.call.state = GSM_MO_CALL_RELEASED;
    peer.mo_call.pending.pending = 1;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(!peer.ss.completed && !gsm_live_peer_subscription(&peer));
    peer.mo_call.pending.pending = 0;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_READY && peer.ss.completed == 1);
    assert(!peer.link_terminal_count && !peer.link_was_in_call);
    assert(gsm_live_peer_subscription(&peer) && gsm_live_peer_subscription(&peer)->waiting == 1);
    strcpy(peer.imsi, "208010000000002");
    assert(!gsm_live_peer_subscription(&peer));
    strcpy(peer.imsi, "208010000000001");
    assert(gsm_live_peer_subscription(&peer)->waiting == 1);
}

static void test_coherent_mo_sms_prelude(void)
{
    GsmLivePeer peer;
    GsmLivePeerStatus status;
    CobbaRfP1Event e;

    make_peer(&peer);
    e = event(1u, COBBA_RF_P1_RACH, 100u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(2u, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(3u, COBBA_RF_P1_ASSIGNMENT, 200u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    set_live_assignment(&e);
    e = sms_service_sabm(4u, 300u);
    assert(!e.native_config_valid && !e.native_config_epoch &&
           e.ul.meta.cfg_epoch == e.assignment_generation);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);

    gsm_live_peer_status(&peer, &status);
    assert(status.state == GSM_LIVE_PEER_MO_SMS);
    assert(status.reason == GSM_LIVE_PEER_REASON_NONE);
    assert(status.mo_sms_active);
    assert(peer.mo_owner == GSM_LIVE_PEER_MO_SMS_OWNER);
    assert(peer.mo_sms.sapi0_sabm_seen);
}

static void test_sms_recipient_and_loopback(void)
{
    GsmLivePeer peer;
    GsmLivePeerStatus status;
    const uint8_t raw[] = { 0x91u, 0x21u, 0x43u, 0xf5u };
    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MO_SMS;
    peer.mo_owner = GSM_LIVE_PEER_MO_SMS_OWNER;
    peer.mo_sms.armed = 1u;
    peer.mo_sms.state = GSM_MO_SMS_ADAPTER_COMPLETE;
    peer.mo_sms.sms.state = GSM_MO_SMS_COMPLETE;
    peer.mo_sms.sms.payload_kind = GSM_MO_SMS_SUBMIT;
    peer.mo_sms.sms.payload_valid = 1u;
    peer.mo_sms.sms.outcome = GSM_MO_SMS_OUTCOME_SUCCESS;
    GsmSmsSubmit *submit = &peer.mo_sms.sms.submit;
    submit->da_digits = 5u;
    submit->da_len = 3u;
    submit->da_toa = raw[0];
    submit->da[0] = 0xf1; /* A malformed address must not display a prefix. */
    gsm_live_peer_status(&peer, &status);
    assert(!status.mo_sms_recipient[0]);
    memcpy(submit->da, raw + 1, submit->da_len);
    submit->ud_len = 1u;
    submit->ud[0] = 'A';
    gsm_live_peer_status(&peer, &status);
    assert(!strcmp(status.mo_sms_recipient, "+12345"));

    peer.mo_sms.protocol_complete = peer.mo_sms.physical_complete = 1u;
    peer.mo_sms.assignment_generation = 7u;
    peer.mo_sms.config_epoch = 11u;
    g_bts_on = 1;
    g_bts.assignment_generation = 8u;
    g_bts.epoch = g_bts.lu_accept.cfg_epoch = 11u;
    g_bts.lu_accept.delivered = g_bts.lu_accept.history_valid = 1u;
    g_bts.lu_accept.seq = g_bts.lu_accept.source_seq = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) > 0);
    assert(peer.state == GSM_LIVE_PEER_MO_SMS_LOOPBACK);
    gsm_live_peer_status(&peer, &status);
    assert(!strcmp(status.sms_sender, "+12345"));
    assert(peer.mt_sms_originator_raw_len == sizeof raw);
    assert(!memcmp(peer.mt_sms_originator_raw, raw, sizeof raw));
}

static void test_local_nonplain_submissions_release_for_next_mo(void)
{
    static const struct {
        uint8_t dcs;
        uint8_t udh_len;
    } payloads[] = {{0x00u, 6u}, {0x04u, 7u}, {0x08u, 0u}};
    for (unsigned index = 0; index < sizeof payloads / sizeof payloads[0]; ++index) {
        GsmLivePeer peer;
        make_peer(&peer);
        peer.state = GSM_LIVE_PEER_MO_SMS;
        peer.mo_owner = GSM_LIVE_PEER_MO_SMS_OWNER;
        peer.mo_sms.armed = 1u;
        peer.mo_sms.state = GSM_MO_SMS_ADAPTER_COMPLETE;
        peer.mo_sms.sms.payload_valid = 1u;
        peer.mo_sms.sms.payload_kind = GSM_MO_SMS_SUBMIT;
        peer.mo_sms.sms.submit.dcs = payloads[index].dcs;
        peer.mo_sms.sms.submit.udh_len = payloads[index].udh_len;
        peer.mo_sms.assignment_generation = 7u;
        peer.mo_sms.config_epoch = 11u;
        peer.mo_sms.last_tx_source_sequence = 104u;
        peer.mo_sms.protocol_complete = 1u;

        assert(gsm_live_peer_poll(&peer, 1u) >= 0);
        assert(peer.state == GSM_LIVE_PEER_MO_SMS);
        peer.mo_sms.physical_complete = 1u;
        assert(gsm_live_peer_poll(&peer, 1u) > 0);
        assert(peer.state == GSM_LIVE_PEER_READY);
        assert(peer.mo_owner == GSM_LIVE_PEER_MO_NONE);
        assert(peer.assignment_floor == 7u && peer.config_epoch_floor == 11u);
        assert(peer.mo_sms.state == GSM_MO_SMS_ADAPTER_WAIT_RACH);
    }
}

static void test_fresh_mo_sms_after_stale_prelude(void)
{
    GsmLivePeer peer;
    GsmLivePeerStatus status;
    CobbaRfP1Event e;
    int accepted;

    make_peer(&peer);

    /* Cold native traces can leave the first registration tuple in the
     * coordinator before a later handset transaction starts.  Include the
     * invalid assignment marker seen in that trace; it is still a consumed
     * P1 record and therefore occupies one of the four prelude slots. */
    e = event(1u, COBBA_RF_P1_RACH, 100u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(2u, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(3u, COBBA_RF_P1_ASSIGNMENT, 200u);
    e.valid = 0u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(4u, COBBA_RF_P1_ASSIGNMENT, 200u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    set_live_assignment(&e);

    /* Keep the same config epoch but advance the physical assignment.  This
     * lets the new tuple pass cursor admission while exposing whether the
     * buffered prelude is refreshed before the SABM arrives. */
    e = event(5u, COBBA_RF_P1_RACH, 400u);
    assignment_generation(&e, 8u);
    assert(gsm_live_peer_service_p1(&peer, &e) >= 0);
    e = event(6u, COBBA_RF_P1_AGCH, 450u);
    assignment_generation(&e, 8u);
    assert(gsm_live_peer_service_p1(&peer, &e) >= 0);
    e = event(7u, COBBA_RF_P1_ASSIGNMENT, 500u);
    assignment_generation(&e, 8u);
    assert(gsm_live_peer_service_p1(&peer, &e) >= 0);
    /* A fresh P1 IA marker does not authorize SABM until the live BTS
     * assignment record carries the same generation and channel tuple. */
    e = sms_service_sabm(8u, 600u);
    assignment_generation(&e, 8u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 0);
    assert(peer.mo_owner == GSM_LIVE_PEER_MO_NONE);

    set_live_assignment(&e);
    e = sms_service_sabm(9u, 600u);
    assignment_generation(&e, 8u);
    e.arfcn = 43u;
    e.ul.meta.arfcn = 43u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0);
    assert(peer.mo_owner == GSM_LIVE_PEER_MO_NONE);

    e = sms_service_sabm(10u, 600u);
    assignment_generation(&e, 8u);

    /* Once the live receiver carries the buffered generation-8 assignment,
     * its tuple admits the causal SABM without a native epoch. */
    accepted = gsm_live_peer_service_p1(&peer, &e);
    if (accepted != 1) {
        gsm_live_peer_status(&peer, &status);
        fprintf(stderr,
                "fresh MO-SMS SABM rejected: accepted=%d state=%s reason=%s "
                "prelude=%u adapter_generation=%u sabm_seen=%u\n",
                accepted, status.state_name, status.reason_name,
                peer.mo_prelude_count, peer.mo_sms.assignment_generation,
                peer.mo_sms.sapi0_sabm_seen);
    }
    assert(accepted == 1);
    gsm_live_peer_status(&peer, &status);
    assert(status.state == GSM_LIVE_PEER_MO_SMS);
    assert(status.reason != GSM_LIVE_PEER_REASON_UNSUPPORTED_PAYLOAD);
    assert(status.reason != GSM_LIVE_PEER_REASON_NOT_ARMED);
    assert(peer.mo_sms.assignment_generation == 8u);
    assert(peer.mo_sms.sapi0_sabm_seen);
}

static void test_same_tuple_sabm_before_assignment_delivery(void)
{
    GsmLivePeer peer;
    CobbaRfP1Event e;

    make_peer(&peer);
    e = event(1u, COBBA_RF_P1_RACH, 100u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(2u, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(3u, COBBA_RF_P1_ASSIGNMENT, 200u);
    e.delivery_fn = 203u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    set_live_assignment(&e);

    /* Matching tuple alone is insufficient: this SABM is before the
     * assignment's delivered endpoint and must not arm an MO owner. */
    e = sms_service_sabm(4u, 202u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 0);
    assert(peer.mo_owner == GSM_LIVE_PEER_MO_NONE);

    e = sms_service_sabm(5u, 204u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    assert(peer.mo_owner == GSM_LIVE_PEER_MO_SMS_OWNER);
}

static void test_p1_cursor_after_producer_reset_boundary(void)
{
    GsmLivePeer peer;
    GsmLivePeerStatus status;
    CobbaRfP1Event e;

    make_peer(&peer);
    e = event(1u, COBBA_RF_P1_RACH, 1900u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(2u, COBBA_RF_P1_AGCH, 1903u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(3u, COBBA_RF_P1_ASSIGNMENT, 1903u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    set_live_assignment(&e);

    /* Advance the real peer cursor through the remainder of the pre-reset
     * producer stream.  The producer reset keeps its emit sequence; the
     * first post-reset completion therefore follows this watermark. */
    for (uint64_t sequence = 4u; sequence <= 9u; ++sequence) {
        e = event(sequence, COBBA_RF_P1_UL_BLOCK, 1955u +
                  (uint32_t)(sequence - 4u) * 51u);
        assert(gsm_live_peer_service_p1(&peer, &e) == 0);
        assert(peer.p1_sequence == sequence);
    }
    assert(peer.p1_sequence == 9u);

    /* A broken producer reset would replay its old RACH as sequence 1.  Let
     * the actual coordinator service path reject that stale record. */
    e = event(1u, COBBA_RF_P1_RACH, 1900u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 0);
    assert(peer.p1_sequence == 9u);
    gsm_live_peer_status(&peer, &status);
    assert(status.reason == GSM_LIVE_PEER_REASON_STALE_P1);

    /* Fresh post-reset records remain admissible with the preserved cursor. */
    e = event(10u, COBBA_RF_P1_RACH, 6444u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    assert(peer.p1_sequence == 10u);
    e = event(11u, COBBA_RF_P1_AGCH, 6448u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    assert(peer.p1_sequence == 11u);
    e = event(12u, COBBA_RF_P1_ASSIGNMENT, 6448u);
    assignment_generation(&e, 8u);
    e.delivery_fn = 6451u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    assert(peer.p1_sequence == 12u);
    set_live_assignment(&e);

    e = sms_service_sabm(13u, 6460u);
    assignment_generation(&e, 8u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    assert(peer.p1_sequence == 13u);
    gsm_live_peer_status(&peer, &status);
    assert(status.state == GSM_LIVE_PEER_MO_SMS);
    assert(status.reason == GSM_LIVE_PEER_REASON_NONE);
    assert(status.mo_sms_active);
    assert(peer.mo_owner == GSM_LIVE_PEER_MO_SMS_OWNER);
}

static void test_mo_call_after_higher_network_source(void)
{
    GsmLivePeer peer;
    CobbaRfP1Event e;

    make_peer(&peer);
    e = event(1u, COBBA_RF_P1_UL_BLOCK, 200u);
    e.decoded = 1u;
    e.ul.meta.source_seq = 189u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0);

    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer.mo_call.call.state = GSM_MO_CALL_RELEASED;
    peer.mo_call.assignment_generation = e.assignment_generation;
    peer.mo_call.config_epoch = e.config_epoch;
    peer.mo_call.last_tx_source_sequence = 198u;
    assert(gsm_live_peer_poll(&peer, 1u) == 1);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(peer.mo_call.next_tx_source_sequence == 198u);

    e = event(2u, COBBA_RF_P1_RACH, 300u);
    e.assignment_valid = 0u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(3u, COBBA_RF_P1_AGCH, 350u);
    e.assignment_valid = 0u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    e = event(4u, COBBA_RF_P1_ASSIGNMENT, 400u);
    assignment_generation(&e, 8u);
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    set_live_assignment(&e);

    /* A delayed uplink from the retired assignment cannot advance the
     * source watermark for its successor. */
    e = sms_service_sabm(5u, 450u);
    e.ul.meta.source_seq = 900u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0);
    assert(peer.reason == GSM_LIVE_PEER_REASON_ASSIGNMENT_FLOOR);

    e = sms_service_sabm(6u, 450u);
    assignment_generation(&e, 8u);
    e.ul.l2[5] = 0x01u;
    e.ul.meta.source_seq = 112u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 1);
    assert(peer.state == GSM_LIVE_PEER_MO_CALL);
    assert(peer.mo_call.next_tx_source_sequence == 198u);
    e.sequence++;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0);
    assert(peer.reason == GSM_LIVE_PEER_REASON_STALE_SOURCE);
}

static void test_xcch_cipher_cutover_source_domain(void)
{
    GsmLivePeer peer;
    CobbaRfP1Event e;

    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    call_p1_seen = 0u;
    e = event(1u, COBBA_RF_P1_UL_BLOCK, 9227u);
    e.decoded = 1u;
    e.ul.meta.source = GSM_UL_SOURCE_CODED_XCCH;
    e.ul.meta.source_seq = 71u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0 && call_p1_seen == 1u);

    e.sequence = 2u;
    e.block_fn = 9297u;
    e.ul.meta.source = GSM_UL_SOURCE_NATIVE;
    e.ul.meta.source_seq = 10u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0 && call_p1_seen == 2u);
    assert(peer.uplink_source_floor[GSM_UL_SOURCE_CODED_XCCH] == 71u);
    assert(peer.uplink_source_floor[GSM_UL_SOURCE_NATIVE] == 10u);

    ++e.sequence;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0 && call_p1_seen == 2u);
    assert(peer.reason == GSM_LIVE_PEER_REASON_STALE_SOURCE);
}

static void test_target_cookie_source_domain(void)
{
    GsmLivePeer peer;
    CobbaRfP1Event e;

    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer.p1_sequence = 35u;
    peer.uplink_source_floor[GSM_UL_SOURCE_NATIVE] = 65u;
    peer.source_floor = 80u;
    call_p1_seen = 0u;
    e = event(36u, COBBA_RF_P1_UL_BLOCK, 5006u);
    e.decoded = 1u;
    e.channel_type = 1u;
    e.target_generation = 8u;
    e.source_seq = e.transaction_seq = e.ul.meta.source_seq = 32u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0 && call_p1_seen == 1u);
    assert(peer.uplink_source_floor[GSM_UL_SOURCE_NATIVE] == 65u &&
           peer.source_floor == 80u);
    assert(peer.reason != GSM_LIVE_PEER_REASON_STALE_SOURCE);
    assert(gsm_live_peer_service_p1(&peer, &e) == 0 && call_p1_seen == 1u);
    e.sequence = 37u; e.block_fn = 5027u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0 && call_p1_seen == 2u);
    e.sequence = 38u; e.target_generation = 0u;
    assert(gsm_live_peer_service_p1(&peer, &e) == 0 && call_p1_seen == 2u);
    assert(peer.reason == GSM_LIVE_PEER_REASON_STALE_SOURCE);
}

/* Observation callbacks stay quiet: an echoed ALERTING plus a UL_BLOCK
 * event and native reports (valid or malformed) record only — no
 * withheld ALERTING leaves the adapter until the execution owner runs.
 * The RF clock is stopped here (rpf 0), so even the owner holds. */
static void test_mo_link_quiet_callbacks(void)
{
    GsmLivePeer peer;
    CobbaRfP1Event e;
    NativeD2mReport r;

    make_peer(&peer);
    emulate_mo_call_held(&peer);
    inject_mo_status(&peer, GSM_LINK_NOTIFY_ALERTING);
    assert(gsm_live_peer_link_drain(&peer) == 1u);
    assert(peer.link_mo_echo_bits & GSM_LINK_NOTIFY_ALERTING);
    /* Valid native report: recorded, nothing aired. */
    r = native_report(1u, 4300u);
    assert(gsm_live_peer_service_native(&peer, &r) >= 0);
    /* Malformed native report (no fn): recorded, nothing aired. */
    r = native_report(2u, 0u);
    r.fn_valid = 0u;
    assert(gsm_live_peer_service_native(&peer, &r) >= 0);
    assert(g_mo_emit_alerting_seen == 0u);
    assert(g_mo_emit_connect_seen == 0u);
    assert(g_mo_net_clear_seen == 0u);
    /* UL_BLOCK event service: the adapter consumes it, the hold stays
     * parked — the event is not an execution boundary. */
    e = event(3u, COBBA_RF_P1_UL_BLOCK, 4200u);
    assert(gsm_live_peer_service_p1(&peer, &e) >= 0);
    assert(g_mo_emit_alerting_seen == 0u);
    assert(peer.mo_call.call.answer_hold == 1u);
    assert(peer.state == GSM_LIVE_PEER_MO_CALL);
    puts("mo-prelude: observation callbacks stay quiet ok");
}

/* The execution owner applies pending ringing/answer/clear anchored on
 * the live BTS clock: start the clock and poll. */
static void test_mo_link_owner_applies(void)
{
    GsmLivePeer peer;
    CobbaRfP1Event e;

    /* anchor = (qs + phase) / rpf = 22000000 / 5000 */
    make_peer(&peer);
    g_radio.acquisition.rpf = 5000;
    g_bts.clock.qs = 22000000u;
    g_bts_phase_qs = 0u;
    emulate_mo_call_held(&peer);
    inject_mo_status(&peer,
                     (uint8_t)(GSM_LINK_NOTIFY_ALERTING |
                               GSM_LINK_NOTIFY_CONNECTED));
    assert(gsm_live_peer_link_drain(&peer) == 1u);
    /* CONNECT wins over ALERTING; the hold releases. */
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(g_mo_emit_connect_seen == 1u);
    assert(g_mo_emit_connect_fn == 4400u);
    assert(g_mo_emit_alerting_seen == 0u);
    assert(peer.mo_call.call.answer_hold == 0u);

    /* A later UL_BLOCK re-poll applies nothing new. */
    e = event(1u, COBBA_RF_P1_UL_BLOCK, 4500u);
    assert(gsm_live_peer_service_p1(&peer, &e) >= 0);
    assert(g_mo_emit_connect_seen == 1u);
    assert(peer.state == GSM_LIVE_PEER_MO_CALL);
    puts("mo-prelude: owner applies answer at poll ok");
}

/* Remote progress is scoped to the call generation: call A connects
 * (consuming its CONNECTED echo), finishes, and call B — whose party
 * delays answering — must not inherit the release. */
static void test_mo_echo_scoped_to_call(void)
{
    GsmLivePeer peer;

    /* Call A connects at the owner poll; the echo is consumed. */
    make_peer(&peer);
    g_radio.acquisition.rpf = 5000;
    g_bts.clock.qs = 22000000u;
    g_bts_phase_qs = 0u;
    emulate_mo_call_held(&peer);
    inject_mo_status(&peer, GSM_LINK_NOTIFY_CONNECTED);
    assert(gsm_live_peer_link_drain(&peer) == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(g_mo_emit_connect_seen == 1u);
    assert(peer.link_mo_echo_bits == 0u);

    /* Call A ends: the air leg closed for real (tail emulated). */
    peer.mo_call.call.state = GSM_MO_CALL_RELEASED;
    peer.mo_call.assignment_generation = 8u;
    peer.mo_call.config_epoch = 11u;
    peer.mo_call.native_config_epoch = 14u;
    peer.mo_call.last_tx_source_sequence = 100u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(peer.link_mo_echo_bits == 0u);

    /* Call B rings but the far party delays answering: only ALERTING
     * arrives, and no stale CONNECTED may release the hold early. */
    emulate_mo_call_held(&peer);
    inject_mo_status(&peer, GSM_LINK_NOTIFY_ALERTING);
    assert(gsm_live_peer_link_drain(&peer) == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(g_mo_emit_connect_seen == 1u);
    assert(g_mo_emit_alerting_seen == 1u);
    assert(peer.mo_call.call.answer_hold == 1u);
    puts("mo-prelude: echo scoped to call generation ok");
}

/* Observation invariance through the internet actions: identical
 * network inputs (ALERTING echo plus a remote CLEAR) and identical RF
 * inputs (one UL_BLOCK, one native report slot) drive identical call
 * progression and identical scheduled transmissions however the
 * private observer behaves — absent, enabled, delayed, or malformed.
 * The native contact leaves only the diagnostic cursor behind; with
 * CLEAR pending the owner applies the clear alone (priority over
 * ringing), anchored on the live BTS clock. */
static void test_mo_link_invariance(void)
{
    static const uint64_t want_cursor[4] = { 0u, 1u, 5u, 1u };
    unsigned f;

    for (f = 0u; f < 4u; f++) {
        GsmLivePeer peer;
        CobbaRfP1Event e;
        NativeD2mReport r;
        uint8_t clear_payload[3] = { 1u, 16u, 1u };

        make_peer(&peer);
        g_radio.acquisition.rpf = 0;
        g_bts.clock.qs = 0u;
        g_bts_phase_qs = 0u;
        emulate_mo_call_held(&peer);
        /* Same network inputs every flavor. */
        inject_mo_status(&peer, GSM_LINK_NOTIFY_ALERTING);
        inject_net(&peer, GSM_LINK_CTRL_CALL_CLEAR, clear_payload,
                   sizeof clear_payload);
        assert(gsm_live_peer_link_drain(&peer) == 2u);
        assert(peer.link_mo_echo_bits & GSM_LINK_NOTIFY_ALERTING);
        assert(peer.mo_call.link_clear_remote == 1u);
        /* Same RF slot, observer-flavored. */
        e = event(1u, COBBA_RF_P1_UL_BLOCK, 4200u);
        r = native_report(1u, 4300u);
        switch (f) {
        case 0:
            break;
        case 1:
            assert(gsm_live_peer_service_native(&peer, &r) >= 0);
            break;
        case 2:
            r.sequence = 5u;
            assert(gsm_live_peer_service_native(&peer, &r) >= 0);
            r.sequence = 1u;
            assert(gsm_live_peer_service_native(&peer, &r) >= 0);
            break;
        default:
            r.body[0] = 0x00u;
            assert(gsm_live_peer_service_native(&peer, &r) >= 0);
            break;
        }
        assert(gsm_live_peer_service_p1(&peer, &e) >= 0);
        /* Nothing applied without the clock, whatever was observed. */
        assert(g_mo_emit_alerting_seen == 0u);
        assert(g_mo_emit_connect_seen == 0u);
        assert(g_mo_net_clear_seen == 0u);
        assert(peer.link_mo_echo_bits & GSM_LINK_NOTIFY_ALERTING);
        /* Owner applies identically: CLEAR wins over ringing, same
         * anchor, same state, only the cursor remembers the flavor. */
        g_radio.acquisition.rpf = 5000;
        g_bts.clock.qs = 22000000u;
        g_bts_phase_qs = 0u;
        assert(gsm_live_peer_poll(&peer, 1u) >= 0);
        assert(g_mo_emit_alerting_seen == 0u);
        assert(g_mo_emit_connect_seen == 0u);
        assert(g_mo_net_clear_seen == 1u);
        assert(g_mo_net_clear_fn == 4400u);
        assert(peer.mo_call.link_clear_local == 1u);
        assert(peer.state == GSM_LIVE_PEER_MO_CALL);
        assert(g_native_last_sequence == want_cursor[f]);
    }
    puts("mo-prelude: invariance through internet actions ok");
}

/* Remote hangup starts the network clear at the owner poll, anchored
 * on the same clock; callbacks alone never clear. */
static void test_mo_link_owner_clears(void)
{
    GsmLivePeer peer;
    NativeD2mReport r;
    /* MO leg: payload[2] nonzero selects the MO adapter markers. */
    uint8_t clear_payload[3] = { 1u, 16u, 1u };

    make_peer(&peer);
    g_radio.acquisition.rpf = 5000;
    g_bts.clock.qs = 23000000u;
    g_bts_phase_qs = 0u;
    emulate_mo_call_held(&peer);
    inject_net(&peer, GSM_LINK_CTRL_CALL_CLEAR, clear_payload,
               sizeof clear_payload);
    assert(gsm_live_peer_link_drain(&peer) == 1u);
    assert(peer.mo_call.link_clear_remote == 1u);
    r = native_report(1u, 4600u);
    assert(gsm_live_peer_service_native(&peer, &r) >= 0);
    assert(g_mo_net_clear_seen == 0u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(g_mo_net_clear_seen == 1u);
    assert(g_mo_net_clear_fn == 4600u);
    assert(peer.mo_call.link_clear_local == 1u);
    puts("mo-prelude: owner applies clear at poll ok");
}


/* Exercise the real raw constructor through the coordinator; RF arm remains
 * the same fixture seam as the prelude tests. Physical raw exchange has its
 * separate adapter suite. A text-only request cannot preserve these bytes. */
static void test_raw_mt_sms_request(void)
{
    for (unsigned normative=0;normative<2u;++normative) {
        GsmLivePeer peer;
        GsmMtSmsConfig cfg={0};
        GsmSmsDeliver deliver={0};
        GsmSmsRpData rp;
        GsmMtSmsAdapter before;
        uint8_t tpdu[320], rpdu[320], ti;
        size_t length, rp_length;
        make_peer(&peer);
        cfg.smsc.digits=peer.smsc;
        cfg.cp_ti=3u; cfg.rp_mr=0x63u;
        cfg.cp_data_normative_iei=(uint8_t)normative;
        deliver.first_octet=0x44u;
        deliver.oa_digits=6u; deliver.oa_toa=0x81u; deliver.oa_len=3u;
        memcpy(deliver.oa,(uint8_t[]){0x07u,0x00u,0x10u},3u);
        deliver.pid=0u; deliver.dcs=8u;
        memcpy(deliver.scts,(uint8_t[]){0x62u,0x11u,0x42u,0x81u,0u,0u,0u},7u);
        deliver.udh_len=6u;
        memcpy(deliver.udh,(uint8_t[]){5u,0u,3u,0x7au,2u,1u},6u);
        deliver.ud_len=4u;
        memcpy(deliver.ud,(uint8_t[]){0x03u,0x94u,0x4fu,0x60u},4u);
        assert(gsm_sms_deliver_encode(&deliver,tpdu,sizeof tpdu,&length)==GSM_SMS_OK);
        before=peer.mt_sms;
        assert(!gsm_live_peer_request_mt_sms_tpdu(&peer,&cfg,tpdu,length-1u));
        assert(peer.state==GSM_LIVE_PEER_READY && !memcmp(&before,&peer.mt_sms,sizeof before));
        assert(gsm_live_peer_request_mt_sms_tpdu(&peer,&cfg,tpdu,length));
        assert(peer.state==GSM_LIVE_PEER_MT_SMS && !peer.mt_sms_sender[0] && !peer.mt_sms_text_len);
        assert(gsm_sms_cp_data_decode(peer.mt_sms.sms.cp,peer.mt_sms.sms.cp_len,
            &ti,rpdu,sizeof rpdu,&rp_length)==GSM_SMS_OK);
        assert(ti==3u && gsm_sms_rp_data_decode(rpdu,rp_length,&rp)==GSM_SMS_OK);
        assert(rp.mti==1u && rp.mr==0x63u && rp.ud_len==length && !memcmp(rp.ud,tpdu,length));
        before=peer.mt_sms;
        assert(!gsm_live_peer_request_mt_sms_tpdu(&peer,&cfg,tpdu,length));
        assert(peer.state==GSM_LIVE_PEER_MT_SMS && !memcmp(&before,&peer.mt_sms,sizeof before));
    }
    puts("live-peer raw MT request: original UCS2/UDH TPDU, compact/normative CP, busy/malformed invariance");
}

#include "test_live_peer_sms_mo.h"
#include "test_live_peer_sms_mt.h"

int main(void)
{
    test_internet_mo_sms_route();
    test_internet_mt_sms_gateway();
    test_local_mo_sms_cancel();
    test_raw_mt_sms_request();
    test_second_mo_call_after_finish();
    test_ss_follows_subscriber();
    test_coherent_mo_sms_prelude();
    test_sms_recipient_and_loopback();
    test_local_nonplain_submissions_release_for_next_mo();
    test_fresh_mo_sms_after_stale_prelude();
    test_same_tuple_sabm_before_assignment_delivery();
    test_p1_cursor_after_producer_reset_boundary();
    test_mo_call_after_higher_network_source();
    test_xcch_cipher_cutover_source_domain();
    test_target_cookie_source_domain();
    test_mo_link_quiet_callbacks();
    test_mo_link_owner_applies();
    test_mo_link_owner_clears();
    test_mo_echo_scoped_to_call();
    test_mo_link_invariance();
    puts("cosim live-peer MO prelude: ok");
    return 0;
}
