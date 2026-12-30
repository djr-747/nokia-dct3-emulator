/* Internet-leg MT routing into the real adapter (harness side).
 *
 * Bare-endpoint fixtures (no radio) keep the legacy hold/answer
 * path (see test_gsm_live_peer_link.c).  Here the peer has stub
 * radio ports, so an admitted PAGE must start the real MT adapter
 * with unknown CLI instead of holding an offer, and remote
 * withdraw/clear must release the adapter through the normal
 * handset-clear path.  Protocol/RF owners are stubbed at their host
 * seams exactly like test_cosim_live_peer_mo_prelude.c; no display,
 * keypad, or firmware state is involved.
 */
#include "harness/scenarios/gsm_live_peer.h"
#include "harness/scenarios/gsm_live_peer_link.h"

#include "harness/diagnostics/contract.h"
#include "harness/scenarios/gsm_call_adapter.h"
#include "harness/scenarios/gsm_mo_call_adapter.h"
#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "gsm/radio/gsm_radio_tch_audio.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static CobbaRfState g_rf;
static GsmBtsState g_bts;
static CobbaRadio g_radio;
static CobbaHandset g_handset;
static CobbaObserverState g_observer;
static int g_bts_on;
static uint32_t g_bts_phase_qs;
static int g_ctsi_oracle;
static int g_ctsi_bcch_sch;
static int g_log_on;
static uint32_t g_lcg;
static unsigned call_p1_seen;

static unsigned g_provision_seen;
static unsigned g_set_caller_seen;
static char g_set_caller_number[64];
static unsigned g_disconnects;
static unsigned g_network_notifies;
static unsigned g_decide_calls;
static GsmLinkDecision g_decide_answer;

/* ---- Adapter/RF stubs (same seams as the MO prelude fixture) ---- */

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
    g_provision_seen++;
    adapter->provisioned = 1u;
    return 1;
}

int gsm_call_p1_set_caller_number(GsmCallP1Adapter *adapter,
                                  const char *number)
{
    if (!adapter || !number || !*number)
        return 0;
    g_set_caller_seen++;
    memset(g_set_caller_number, 0, sizeof g_set_caller_number);
    strncpy(g_set_caller_number, number,
            sizeof g_set_caller_number - 1u);
    return 1;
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

static unsigned g_network_clear_seen;
static unsigned g_network_clear_fail;
static unsigned g_call_service_seen;

int gsm_call_p1_start_network_clear(GsmCallP1Adapter *adapter)
{
    if (!adapter)
        return 0;
    if (g_network_clear_fail)
        return 0;
    /* Fixture emulation of the production contract: the DISCONNECT
     * left the adapter, locally originated. */
    g_network_clear_seen++;
    adapter->link_clear_local = 1u;
    return 1;
}

int gsm_call_p1_service(GsmCallP1Adapter *adapter, unsigned budget)
{
    (void)budget;
    g_call_service_seen++;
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

int gsm_mo_call_p1_service_native(GsmMoCallP1Adapter *adapter,
                                  const NativeD2mReport *report)
{
    return adapter && report ? 0 : -1;
}

int gsm_mo_call_p1_service_from_native(GsmMoCallP1Adapter *adapter,
                                       const NativeD2mReport *report)
{
    return gsm_mo_call_p1_service_native(adapter, report);
}

int gsm_mo_call_p1_start_network_clear(GsmMoCallP1Adapter *adapter,
                                       uint32_t uplink_fn)
{
    (void)uplink_fn;
    return adapter != NULL;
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
    (void)adapter;
    (void)uplink_fn;
    return 0;
}

int gsm_mo_call_p1_emit_held_alerting(GsmMoCallP1Adapter *adapter,
                                      uint32_t uplink_fn)
{
    (void)adapter;
    (void)uplink_fn;
    return 0;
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

int gsm_mt_sms_adapter_init(GsmMtSmsAdapter *adapter,
                            const GsmMtSmsConfig *config)
{
    (void)config;
    if (!adapter)
        return 0;
    memset(adapter, 0, sizeof *adapter);
    return 1;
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

/* Voice-only fixture; physical SMS arbitration is tested independently. */
int gsm_mt_sms_adapter_yield_unanswered(GsmMtSmsAdapter *adapter)
{ (void)adapter; return 0; }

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

static unsigned g_retry_page_calls;

int gsm_live_peer_retry_mt_call_page(GsmLivePeer *peer)
{
    (void)peer;
    g_retry_page_calls++;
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


/* ---- Service stubs ---- */

static GsmLinkDecision decide_admit(void *ctx, const char *number)
{
    (void)ctx;
    (void)number;
    g_decide_calls++;
    return g_decide_answer;
}

static void notify_disconnected(void *ctx, int leg, int origin, int cause)
{
    (void)ctx;
    (void)leg;
    (void)origin;
    (void)cause;
    g_disconnects++;
}

static void notify_network_clear(void *ctx, int leg, int origin, int cause)
{
    (void)ctx;
    assert(!leg && origin == GSM_LINK_CLEAR_ORIGIN_HANDSET && cause == 16);
    ++g_network_notifies;
}

/* ---- Fixture ---- */

static GsmLivePeerRadioPort g_ports;

static void make_peer(GsmLivePeer *peer)
{
    static const uint8_t fish_frames[] = { 0x2au };
    GsmLivePeerConfig config;

    memset(&g_rf, 0, sizeof g_rf);
    memset(&g_bts, 0, sizeof g_bts);
    memset(&g_radio, 0, sizeof g_radio);
    memset(&g_handset, 0, sizeof g_handset);
    memset(&g_observer, 0, sizeof g_observer);
    memset(&g_ports, 0, sizeof g_ports);
    g_ports.opaque_owner = &g_rf;
    g_ports.bts = &g_bts;
    g_ports.radio = &g_radio;
    g_ports.handset = &g_handset;
    g_ports.observer = &g_observer;
    g_ports.bts_on = &g_bts_on;
    g_ports.bts_phase_qs = &g_bts_phase_qs;
    g_ports.ctsi_oracle = &g_ctsi_oracle;
    g_ports.ctsi_bcch_sch = &g_ctsi_bcch_sch;
    g_ports.log_on = &g_log_on;
    g_ports.lcg = &g_lcg;

    memset(&config, 0, sizeof config);
    config.ports = &g_ports;
    config.imsi = "234150999999999";
    config.smsc = "+61400000000";
    config.fish_frames = fish_frames;
    config.fish_frame_count = 1u;
    assert(gsm_live_peer_init(peer, &config));
    /* Link endpoint bound the way bind() would: intake addresses it
     * directly, the agent would produce into it. */
    gsm_link_endpoint_init(&peer->link_endpoint);
    gsm_link_endpoint_set_enabled(&peer->link_endpoint, 1);
    g_bts.link_port = &peer->link_endpoint;
    peer->service_ops.decide_mt_call = decide_admit;
    peer->service_ops.notify_disconnected = notify_disconnected;
    g_decide_answer = GSM_LINK_DECISION_ADMIT;
    g_decide_calls = 0u;
    g_disconnects = 0u;
    g_network_notifies = 0u;
    g_provision_seen = 0u;
    g_set_caller_seen = 0u;
    g_network_clear_seen = 0u;
    g_network_clear_fail = 0u;
    g_retry_page_calls = 0u;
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

static void inject_page(GsmLivePeer *peer, uint8_t offer)
{
    uint8_t payload[17];
    unsigned i;

    payload[0] = offer;
    for (i = 0u; i < 16u; i++)
        payload[1u + i] = (uint8_t)(0x30u + i);
    inject_net(peer, GSM_LINK_CTRL_PAGE, payload, sizeof payload);
}

static void drain(GsmLivePeer *peer)
{
    /* Drain-only: no owner/relay in this fixture (the intake under
     * test is the same function production calls). */
    (void)gsm_live_peer_link_drain(peer);
}

/* An admitted internet PAGE with radio attached starts the real MT
 * adapter with unknown CLI: no held offer, cli-less provision, the
 * link owns the leg. */
static void test_page_starts_adapter(void)
{
    GsmLivePeer peer;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(!peer.link_mt_offer_pending);
    assert(peer.link_mt_adapter_wanted == 1u);
    assert(g_decide_calls == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 1u);
    assert(!peer.link_mt_adapter_wanted);
    assert(g_provision_seen == 1u);
    assert(g_set_caller_seen == 0u);
    assert(peer.caller_number[0] == 0);
    printf("link-mt: page starts adapter cli-less ok\n");
}

/* A radio-path MT request with a real number still installs the CLI:
 * the shared start path is unchanged for non-NULL callers. */
static void test_radio_number_installs_cli(void)
{
    GsmLivePeer peer;
    GsmLivePeerMtCallRequest req;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    g_provision_seen = 0u;
    g_set_caller_seen = 0u;
    memset(&req, 0, sizeof req);
    req.caller_number = "700001";
    assert(gsm_live_peer_request_mt_call(&peer, &req));
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 0u);
    assert(g_provision_seen == 1u);
    assert(g_set_caller_seen == 1u);
    assert(!strcmp(g_set_caller_number, "700001"));
    printf("link-mt: radio CLI install unchanged ok\n");
}

/* While the adapter owns the single call slot, a second PAGE is
 * retained as a busy-out at the intake and flushed with cause 17 by
 * the drain itself rather than double-answering. */
static void test_page_busy_out(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(peer.link_mt_offer_pending == 0u);
    /* Flushed by the drain: the queue had room. */
    assert(peer.link_mt_busy_out_wanted == 0u);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload_len == 2u && rec.payload[1] == 17u);
    printf("link-mt: busy-out ok\n");
}

/* A full control queue retains the busy-out: the CLEAR is retried
 * every poll and delivered once the queue has room. */
static void test_page_busy_out_retained_on_backpressure(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;
    unsigned i;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    /* Fill to_net to capacity with filler the agent would drain. */
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_STATUS;
    rec.payload_len = 1u;
    for (i = 0u; i < 32u; i++)
        assert(gsm_link_ctrl_send(&peer.link_endpoint, &rec));
    assert(!gsm_link_ctrl_send(&peer.link_endpoint, &rec));
    assert(!gsm_live_peer_link_drain_pending(&peer));
    inject_page(&peer, 1u);
    assert(gsm_live_peer_link_drain_pending(&peer));
    assert(gsm_live_peer_link_drain_pending(&peer)); /* probing never consumes a page */
    drain(&peer);
    assert(gsm_live_peer_link_drain_pending(&peer)); /* CLEAR still owed */
    assert(peer.link_mt_busy_out_wanted == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    /* No room: still retained, still in the call. */
    assert(peer.link_mt_busy_out_wanted == 1u);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    /* Free one slot (the agent's side drains) and repoll: the CLEAR
     * lands at the tail with cause 17. */
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.link_mt_busy_out_wanted == 0u);
    assert(!gsm_live_peer_link_drain_pending(&peer));
    for (i = 0u; i < 31u; i++)
        assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload_len == 2u && rec.payload[1] == 17u);
    assert(!gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    printf("link-mt: busy-out retained on backpressure ok\n");
}

/* A handed-off offer that loses the slot race between intake and
 * poll is busied out rather than double-answering: the radio leg
 * claimed MT_CALL after the intake handed the PAGE off. */
static void test_adapter_handoff_failure_busies_out(void)
{
    GsmLivePeer peer;
    GsmLivePeerMtCallRequest req;
    GsmLinkCtrlRecord rec;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    memset(&req, 0, sizeof req);
    req.caller_number = "700002";
    assert(gsm_live_peer_request_mt_call(&peer, &req));
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 0u);
    /* Late-arriving handoff for an internet PAGE the intake already
     * admitted before the radio call won the slot. */
    peer.link_mt_adapter_wanted = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.link_mt_adapter_wanted == 0u);
    assert(peer.link_mt_busy_out_wanted == 0u);
    /* Delivered in the same poll: the queue had room. */
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 0u);
    assert(g_provision_seen == 1u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload_len == 2u && rec.payload[1] == 17u);
    printf("link-mt: handoff failure busies out ok\n");
}

/* A policy REJECT is retained, not lost, on a full control queue:
 * the CLEAR goes out once the agent drains room. */
static void test_reject_retained_on_backpressure(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;
    unsigned i;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    g_decide_answer = GSM_LINK_DECISION_REJECT;
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_STATUS;
    rec.payload_len = 1u;
    for (i = 0u; i < 32u; i++)
        assert(gsm_link_ctrl_send(&peer.link_endpoint, &rec));
    assert(!gsm_link_ctrl_send(&peer.link_endpoint, &rec));
    inject_page(&peer, 1u);
    drain(&peer);
    assert(g_decide_calls == 1u);
    assert(peer.link_mt_busy_out_wanted == 1u);
    assert(peer.link_mt_busy_cause == 17u);
    assert(!peer.link_mt_adapter_wanted);
    assert(!peer.link_mt_offer_pending);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    /* Still no room: retained, and the adapter never started. */
    assert(peer.link_mt_busy_out_wanted == 1u);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(g_provision_seen == 0u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.link_mt_busy_out_wanted == 0u);
    for (i = 0u; i < 31u; i++)
        assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload_len == 2u && rec.payload[1] == 17u);
    assert(!gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    printf("link-mt: reject retained on backpressure ok\n");
}

/* DEFER preserves the offer: nothing starts, and the operator can
 * still answer (radio: runs the adapter) or reject it. */
static void test_defer_preserves_offer(void)
{
    GsmLivePeer peer;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    g_decide_answer = GSM_LINK_DECISION_DEFER;
    inject_page(&peer, 1u);
    drain(&peer);
    assert(g_decide_calls == 1u);
    assert(peer.link_mt_offer_pending == 1u);
    assert(!peer.link_mt_adapter_wanted);
    assert(!peer.link_mt_busy_out_wanted);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    /* Still held: the poll must not start anything by itself. */
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(g_provision_seen == 0u);
    assert(peer.link_mt_offer_pending == 1u);
    /* Operator answer converts the held offer into the adapter
     * handoff on a radio peer. */
    assert(gsm_live_peer_link_answer_mt(&peer));
    assert(!peer.link_mt_offer_pending);
    assert(peer.link_mt_adapter_wanted == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 1u);
    assert(g_provision_seen == 1u);
    assert(peer.caller_number[0] == 0);
    printf("link-mt: defer preserves offer, answer runs adapter ok\n");
}

/* ... or the operator rejects the deferred offer instead. */
static void test_defer_then_operator_reject(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    g_decide_answer = GSM_LINK_DECISION_DEFER;
    inject_page(&peer, 1u);
    drain(&peer);
    assert(peer.link_mt_offer_pending == 1u);
    assert(gsm_live_peer_link_reject_mt(&peer, 21));
    assert(!peer.link_mt_offer_pending);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(g_provision_seen == 0u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload_len == 2u && rec.payload[1] == 21u);
    printf("link-mt: defer then operator reject ok\n");
}

/* PAGE then withdraw before the poll cancels the pending handoff:
 * the withdrawn call never starts. */
static void test_page_withdraw_before_poll(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(peer.link_mt_adapter_wanted == 1u);
    inject_page(&peer, 0u);
    drain(&peer);
    assert(peer.link_mt_adapter_wanted == 0u);
    assert(peer.link_mt_release_wanted == 0u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(g_provision_seen == 0u);
    assert(!gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    printf("link-mt: page withdraw before poll cancels handoff ok\n");
}

/* Withdraw while a busy-out is retained names the refused page, not
 * the active leg: the busy response is cancelled outright and the
 * link-owned call survives untouched.  Backpressure holds the busy
 * response back so the withdraw lands while it is still owed. */
static void test_withdraw_cancels_busy_out(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;
    unsigned i;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 1u);
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_STATUS;
    rec.payload_len = 1u;
    for (i = 0u; i < 32u; i++)
        assert(gsm_link_ctrl_send(&peer.link_endpoint, &rec));
    inject_page(&peer, 1u);
    drain(&peer);
    assert(peer.link_mt_busy_out_wanted == 1u);
    inject_page(&peer, 0u);
    drain(&peer);
    /* Busy response gone, active leg preserved: no release queued,
     * no CLEAR aired for either page. */
    assert(peer.link_mt_busy_out_wanted == 0u);
    assert(peer.link_mt_release_wanted == 0u);
    assert(g_network_clear_seen == 0u);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    for (i = 0u; i < 32u; i++) {
        assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
        assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
    }
    assert(!gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    printf("link-mt: withdraw cancels busy-out, leg survives ok\n");
}

/* PAGE then an MT-leg CLEAR before the poll clears the held offer
 * and cancels the handoff: answering afterwards refuses, and the
 * poll starts nothing. */
static void test_page_clear_before_poll(void)
{
    GsmLivePeer peer;
    uint8_t clear_payload[2] = { 1u, 16u };

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    g_decide_answer = GSM_LINK_DECISION_DEFER;
    inject_page(&peer, 1u);
    drain(&peer);
    assert(peer.link_mt_offer_pending == 1u);
    inject_net(&peer, GSM_LINK_CTRL_CALL_CLEAR, clear_payload,
               sizeof clear_payload);
    drain(&peer);
    assert(!peer.link_mt_offer_pending);
    assert(!peer.link_mt_adapter_wanted);
    assert(!peer.link_mt_release_wanted);
    assert(!gsm_live_peer_link_answer_mt(&peer));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(g_provision_seen == 0u);
    printf("link-mt: page clear before poll clears offer ok\n");
}

/* Remote withdraw while the adapter runs releases through the normal
 * handset-clear path (CLEAR posted for the agent to drop). */
static void test_withdraw_releases_adapter(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    /* The stub adapter collapses paging/assignment: the transaction is
     * admitted past assignment. */
    peer.mt_call.assigned = 1u;
    inject_page(&peer, 0u);
    drain(&peer);
    assert(peer.link_mt_release_wanted == 1u);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.link_mt_release_wanted == 0u);
    /* Genuine radio release ran first (network DISCONNECT originated
     * locally), then the handset-clear CLEAR for the forgotten call. */
    assert(g_network_clear_seen == 1u);
    assert(peer.mt_call.link_clear_local == 1u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    printf("link-mt: withdraw releases adapter ok\n");
}

/* Remote CLEAR of an active link call notifies, resets DL, and
 * releases the adapter. */
static void test_remote_clear_releases_adapter(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;
    GsmLinkVoiceFrame vf;
    uint8_t clear_payload[2] = { 1u, 16u };
    uint8_t dl_codec[GSM_TCH_FS_CODEC_BYTES];
    uint8_t kind = 0xffu;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    /* The stub adapter collapses paging/assignment: the transaction is
     * admitted past assignment. */
    peer.mt_call.assigned = 1u;
    /* Park one DL frame so the consumer-side reset is observable. */
    memset(&vf, 0, sizeof vf);
    vf.seq = 9u;
    vf.media_ts = 1440u;
    memset(vf.codec, 0x51u, sizeof vf.codec);
    assert(gsm_link_dl_deliver(&peer.link_endpoint, &vf));
    assert(gsm_link_dl_depth(&peer.link_endpoint) == 1u);
    inject_net(&peer, GSM_LINK_CTRL_CALL_CLEAR, clear_payload,
               sizeof clear_payload);
    drain(&peer);
    /* Remote bye: notified, DL dropped, release queued. */
    assert(g_disconnects == 1u);
    assert(gsm_link_dl_depth(&peer.link_endpoint) == 0u);
    assert(peer.link_mt_release_wanted == 1u);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    /* The DL queue stays empty: no stale audio for the next call. */
    assert(!gsm_link_dl_consume(&peer.link_endpoint, 9u, 0u, 0u,
                                dl_codec, &kind));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    /* Genuine radio release ran first, then the CLEAR. */
    assert(g_network_clear_seen == 1u);
    assert(peer.mt_call.link_clear_local == 1u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    printf("link-mt: remote clear releases adapter ok\n");
}

/* A release the adapter cannot yet accept is preserved, not lost:
 * a mid-assignment leg holds the request until the radio leg reaches
 * a resting point (or ends, which drops it as terminal). */
static void test_release_retained_until_accepted(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    /* The stub adapter collapses paging/assignment: the transaction is
     * admitted past assignment. */
    peer.mt_call.assigned = 1u;
    inject_page(&peer, 0u);
    drain(&peer);
    assert(peer.link_mt_release_wanted == 1u);
    /* Adapter refuses (not yet clearable): retained, nothing aired,
     * and no re-page fires while cancellation is pending. */
    g_network_clear_fail = 1u;
    {
        unsigned retries = g_retry_page_calls;
        assert(gsm_live_peer_poll(&peer, 1u) >= 0);
        assert(peer.link_mt_release_wanted == 1u);
        assert(g_network_clear_seen == 0u);
        assert(g_retry_page_calls == retries);
        assert(!gsm_link_ctrl_take(&peer.link_endpoint, &rec));
        assert(gsm_live_peer_poll(&peer, 1u) >= 0);
        assert(peer.link_mt_release_wanted == 1u);
        assert(g_retry_page_calls == retries);
    }
    /* Adapter accepts: the release runs and the flag clears. */
    g_network_clear_fail = 0u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.link_mt_release_wanted == 0u);
    assert(g_network_clear_seen == 1u);
    assert(g_retry_page_calls > 0u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    printf("link-mt: release retained until accepted ok\n");
}

/* Cancellation before any dedicated channel exists aborts the
 * transaction outright: nothing on air needs protocol teardown, so the
 * peer drops the half-started leg, stops paging it, and returns to
 * READY with a CLEAR posted for the relay. */
static void test_release_before_assignment_aborts(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 1u);
    assert(peer.mt_call.assigned == 0u);
    inject_page(&peer, 0u);
    drain(&peer);
    assert(peer.link_mt_release_wanted == 1u);
    {
        unsigned retries = g_retry_page_calls;
        assert(gsm_live_peer_poll(&peer, 1u) >= 0);
        /* Aborted, not cleared over the air: no adapter release ran,
         * no re-page fires, and the leg is READY for the next call. */
        assert(peer.link_mt_release_wanted == 0u);
        assert(g_network_clear_seen == 0u);
        assert(g_retry_page_calls == retries);
        assert(peer.state == GSM_LIVE_PEER_READY);
        assert(peer.link_mt_link_owned == 0u);
    }
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    /* A subsequent PAGE starts clean on the reset machinery. */
    inject_page(&peer, 1u);
    drain(&peer);
    assert(peer.link_mt_adapter_wanted == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(g_provision_seen == 2u);
    printf("link-mt: pre-assignment abort ok\n");
}

/* After a genuine release completes over the air, the peer returns to
 * READY and admits a subsequent internet call on the same machinery. */
static void test_release_then_readmit(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;

    memset(&peer, 0, sizeof peer);
    make_peer(&peer);
    inject_page(&peer, 1u);
    drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 1u);
    /* The stub adapter collapses paging/assignment: the transaction is
     * admitted past assignment. */
    peer.mt_call.assigned = 1u;
    inject_page(&peer, 0u);
    drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(g_network_clear_seen == 1u);
    /* The air leg now closes for real (handset RELEASE through the
     * existing tail); the fixture emulates the completed tail by
     * resting the adapter at IDLE/RELEASED with the tuple the air
     * leg admitted. */
    peer.mt_call.mt_call.state = GSM_MT_CALL_RELEASED;
    peer.mt_call.call.stage = GSM_CALL_IDLE;
    peer.mt_call.assignment_generation = 8u;
    peer.mt_call.config_epoch = 11u;
    peer.mt_call.native_config_epoch = 14u;
    peer.mt_call.last_tx_source_sequence = 100u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(peer.link_mt_link_owned == 0u);
    /* The completed locally-cleared call publishes its terminal and
     * notifies the service: release CLEAR first, terminal CLEAR next. */
    assert(g_disconnects == 1u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    /* A second internet PAGE starts a fresh adapter transaction. */
    inject_page(&peer, 1u);
    drain(&peer);
    assert(peer.link_mt_adapter_wanted == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.link_mt_link_owned == 1u);
    assert(g_provision_seen == 2u);
    assert(g_network_clear_seen == 1u);
    printf("link-mt: release then readmit ok\n");
}

static void test_network_clear_observer_is_distinct(void)
{
    GsmLivePeer peer;
    uint8_t clear[3] = { GSM_LINK_CLEAR_ORIGIN_HANDSET, 16u, 0u };
    make_peer(&peer);
    peer.service_ops.notify_network_clear = notify_network_clear;
    inject_page(&peer, 1u); drain(&peer);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    peer.mt_call.assigned = 1u;
    inject_net(&peer, GSM_LINK_CTRL_CALL_CLEAR, clear, sizeof clear); drain(&peer);
    assert(g_network_notifies == 1u && g_disconnects == 0u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0 && g_network_clear_seen == 1u);
    /* Scripted public adapter tail; actual radio completion has its own suite. */
    peer.mt_call.mt_call.state = GSM_MT_CALL_RELEASED;
    peer.mt_call.call.stage = GSM_CALL_IDLE;
    peer.mt_call.assignment_generation = 8u; peer.mt_call.config_epoch = 11u;
    peer.mt_call.last_tx_source_sequence = 100u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0 && peer.state == GSM_LIVE_PEER_READY);
    assert(g_network_notifies == 1u && g_disconnects == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(g_network_notifies == 1u && g_disconnects == 1u);
    puts("link-mt: network clear and completed radio release have distinct observers");
}

/* Exercise the same poll boundary as the linked cases, with a local
 * assigned TCH/F and one already published SACCH block. */
static void make_local_ring(GsmLivePeer *peer)
{
    make_peer(peer);
    assert(gsm_live_peer_link_unbind(peer));
    gsm_link_endpoint_set_enabled(&peer->link_endpoint, 0);
    peer->ports.bts = &g_rf.bts;
    peer->ports.radio = &g_rf.radio;
    peer->state = GSM_LIVE_PEER_MT_CALL;
    peer->link_was_in_call = 1u;
    peer->link_notify_mask = GSM_LINK_NOTIFY_ALERTING;
    peer->audio_bound = 1u;
    peer->audio_bound_mode = peer->audio_mode;
    GsmCallP1Adapter *a = &peer->mt_call;
    a->rf = &g_rf;
    a->call.stage = GSM_CALL_ALERTING;
    a->mt_call.state = GSM_MT_CALL_WAIT_CONNECT;
    a->provisioned = a->assigned = a->setup_queued = 1u;
    a->channel_type = 1u;
    a->t301_deadline_cycle = 100u;
    a->sacch_owner.state = a->rf;
    a->sacch_stream_on = 1u;
    a->sacch_anchor_source_seq = 1u;
    g_rf.bts.sacch_dl.pub.pending = 1u;
    g_rf.bts.clock.cycle = 99u;
    g_call_service_seen = 0u;
}

static void test_local_alerting_poll(void)
{
    GsmLivePeer peer;
    make_local_ring(&peer);
    /* The current tick is quiet, but an offer touching T301 is not. */
    assert(!gsm_live_peer_mt_wait_until(NULL, 99u));
    assert(!gsm_live_peer_mt_wait_until(&peer, 98u));
    assert(gsm_live_peer_mt_wait_until(&peer, 99u));
    assert(!gsm_live_peer_mt_wait_until(&peer, 100u));
    assert(!gsm_live_peer_mt_wait_until(&peer, UINT64_MAX));
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(g_call_service_seen == 0u);
    g_rf.bts.sacch_dl.pub.pending = 0u;
    g_rf.bts.sacch_dl.pub.air_pending = 1u;
    g_rf.bts.clock.cycle = 30u;
    assert(gsm_live_peer_mt_wait_until(&peer, 99u));
    assert(!gsm_live_peer_mt_wait_until(&peer, 100u));
    g_rf.bts.clock.cycle = 99u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(g_call_service_seen == 0u);
    /* The exact timeout and a retry of an expired timeout both run. */
    g_rf.bts.clock.cycle++;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(g_call_service_seen == 1u);
    g_rf.bts.clock.cycle++;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(g_call_service_seen == 2u);

#define MUST_SERVICE(change) do {                           \
        make_local_ring(&peer);                             \
        change;                                             \
        assert(!gsm_live_peer_mt_wait_until(&peer, 99u)); \
        (void)gsm_live_peer_poll(&peer, 1u);                \
        assert(g_call_service_seen == 1u);                  \
    } while (0)
    MUST_SERVICE(peer.mt_call.t301_deadline_cycle = 0u);
    MUST_SERVICE(peer.mt_call.repage_deadline_cycle = 101u);
    MUST_SERVICE(peer.mt_call.cc_guard_phase = 2u);
    MUST_SERVICE(peer.mt_call.release_guard_phase = 1u);
    MUST_SERVICE(peer.mt_call.assigned = 0u);
    MUST_SERVICE(peer.mt_call.sacch_owner.state = NULL);
    MUST_SERVICE(g_rf.bts.sacch_dl.pub.pending = 0u);
    MUST_SERVICE(peer.call_evidence_pending = 1u);
    MUST_SERVICE(peer.link_mt_release_wanted = 1u);
    MUST_SERVICE(peer.link_notify_mask = 0u);
    MUST_SERVICE(peer.link_mt_link_owned = 1u);
    MUST_SERVICE(g_rf.bts.link_port = &peer.link_endpoint);
    MUST_SERVICE(peer.sms_link.mo.routed = 1u);
    MUST_SERVICE(peer.audio_bound = 0u);
    MUST_SERVICE(peer.mt_call.mt_call.state = GSM_MT_CALL_COMPLETE);
    MUST_SERVICE(peer.mt_call.call.stage = GSM_CALL_CONNECT);
#undef MUST_SERVICE
}

static void test_local_setup_waits(void)
{
    GsmLivePeer peer;
    make_local_ring(&peer);
    GsmCallP1Adapter *a = &peer.mt_call;
    *a = (GsmCallP1Adapter){ .rf = &g_rf, .provisioned = 1u };
    peer.link_notify_mask = 0u;
    g_rf.bts.sacch_dl.pub.pending = 0u;
    a->call.stage = GSM_CALL_ARM_PAGE;
    a->mt_call.state = GSM_MT_CALL_READY;
    assert(gsm_live_peer_mt_wait_until(&peer, 99u) == UINT64_MAX);
    a->call.stage = GSM_CALL_RACH_IA;
    assert(!gsm_live_peer_mt_wait_until(&peer, 99u)); /* arm the repeat timer */
    a->repage_deadline_cycle = 200u;
    assert(gsm_live_peer_mt_wait_until(&peer, 199u) == 200u);
    assert(!gsm_live_peer_mt_wait_until(&peer, 200u));
    assert(!gsm_live_peer_mt_wait_until(&peer, 98u));
    peer.mt_call_retry_armed = 1u;
    assert(!gsm_live_peer_mt_wait_until(&peer, 99u));
    peer.mt_call_retry_armed = 0u;
    peer.call_evidence_pending = 1u;
    assert(!gsm_live_peer_mt_wait_until(&peer, 99u));
    peer.call_evidence_pending = 0u;
    a->call.stage = GSM_CALL_PAGING_RESPONSE;
    assert(!gsm_live_peer_mt_wait_until(&peer, 99u)); /* disarm the repeat timer */
    a->repage_deadline_cycle = 0u;
    assert(gsm_live_peer_mt_wait_until(&peer, 99u));
    a->call.stage = GSM_CALL_SETUP;
    a->got_agch = a->assigned = 1u;
    a->channel_type = 8u;
    a->sabm_seen = 1u;
    assert(gsm_live_peer_mt_wait_until(&peer, 99u));
    a->bts_ua_seen = 1u;
    assert(!gsm_live_peer_mt_wait_until(&peer, 99u)); /* queue or retry initial downlink */
    a->mt_call.state = GSM_MT_CALL_WAIT_INITIAL_CIPHER;
    assert(gsm_live_peer_mt_wait_until(&peer, 99u));
    a->setup_queue_attempted = a->setup_queued = 1u;
    a->call.stage = GSM_CALL_ALERTING;
    a->mt_call.state = GSM_MT_CALL_WAIT_CONFIRMED;
    assert(gsm_live_peer_mt_wait_until(&peer, 99u));
    a->mt_call.state = GSM_MT_CALL_WAIT_ALERTING;
    assert(gsm_live_peer_mt_wait_until(&peer, 99u));
    a->mt_call.state = GSM_MT_CALL_WAIT_ASSIGNMENT;
    a->link_alerting_observed = 1u;
    assert(!gsm_live_peer_mt_wait_until(&peer, 99u)); /* notification still pending */
    peer.link_notify_mask = GSM_LINK_NOTIFY_ALERTING;
    assert(gsm_live_peer_mt_wait_until(&peer, 99u));
    a->channel_type = 1u;
    a->sacch_stream_on = 1u;
    a->sacch_owner.state = a->rf;
    a->sacch_anchor_source_seq = 1u;
    a->bts_ua_seen = 0u;
    assert(!gsm_live_peer_mt_wait_until(&peer, 99u)); /* SACCH refill */
    g_rf.bts.sacch_dl.pub.pending = 1u;
    assert(gsm_live_peer_mt_wait_until(&peer, 99u));
    a->bts_ua_seen = 1u;
    assert(!gsm_live_peer_mt_wait_until(&peer, 99u)); /* admit the traffic link */
}

static void test_local_control_waits(void)
{
    GsmLivePeer peer;
    make_local_ring(&peer);
    GsmCallP1Adapter *a = &peer.mt_call;
    assert(!gsm_live_peer_mt_wait_until(NULL, 0u));
    assert(gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle) == 100u);
    a->t301_deadline_cycle = 0;
    a->call.stage = GSM_CALL_ACCEPT_WAIT;
    a->mt_call.state = GSM_MT_CALL_COMPLETE;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
    a->connect_ack.pending = 1u;
    assert(gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle) == UINT64_MAX);
    assert(!gsm_live_peer_mt_wait_until(&peer, UINT64_MAX));
    peer.call_evidence_pending = 1u;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
    peer.call_evidence_pending = 0u;
    g_rf.bts.sacch_dl.pub.pending = 0u;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
    g_rf.bts.sacch_dl.pub.air_pending = 1u;
    peer.link_mt_release_wanted = 1u;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
    peer.link_mt_release_wanted = 0u;
    a->connect_ack.pending = 0u;
    a->call.stage = GSM_CALL_TCH; /* The codec ledger can advance here. */
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));

    a->call.stage = GSM_CALL_RELEASE;
    a->mt_call.state = GSM_MT_CALL_WAIT_RELEASE_COMPLETE;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
    a->cc_guard_phase = 3u;
    a->cc_guard_since_cycle = 100u;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle)); /* rewound */
    const uint64_t cc = 100u + 30u * 13000000u;
    g_rf.bts.clock.cycle = cc - 1u;
    assert(gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle) == cc);
    g_rf.bts.clock.cycle = cc;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
    g_rf.bts.clock.cycle++;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle)); /* retry */

    a->call.stage = GSM_CALL_IDLE;
    a->cc_guard_phase = 0u;
    a->mt_call.state = GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE;
    a->release_guard_phase = GSM_MT_RELEASE_GUARD_ADMISSION;
    a->release_guard_since_cycle = cc;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle)); /* RR queue backpressure */
    a->mt_call.state = GSM_MT_CALL_WAIT_CHANNEL_RELEASE;
    a->channel_release.pending = 1u;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
    a->release_guard_phase = GSM_MT_RELEASE_GUARD_TRANSMIT;
    const uint64_t end = cc + 5u * 13000000u;
    assert(gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle) == end);
    a->channel_release.pending = 0u;
    a->sacch_stream_on = 0u;
    g_rf.bts.sacch_dl.pub.air_pending = 0u;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
    a->release_guard_phase = GSM_MT_RELEASE_GUARD_QUIET;
    assert(gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle) == end);
    a->mt_call.state = GSM_MT_CALL_WAIT_UA_DELIVERY;
    g_rf.bts.clock.cycle = end - 1u;
    assert(gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle) == end);
    g_rf.bts.clock.cycle = end;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
    g_rf.bts.clock.cycle = a->release_guard_since_cycle = UINT64_MAX - 1u;
    assert(!gsm_live_peer_mt_wait_until(&peer, g_rf.bts.clock.cycle));
}

static void test_local_sms_waits(void)
{
    GsmLivePeer peer;
    make_local_ring(&peer);
    peer.state = GSM_LIVE_PEER_MT_SMS;
    peer.link_was_in_call = peer.link_notify_mask = 0;
    GsmBtsState *bts = &g_rf.bts;
    bts->epoch = 3;
    bts->assignment_generation = 7;
    bts->clock.cycle = 12;
    bts->page = (GsmBtsPage){ .pending = 1, .seq = 42, .cfg_epoch = 3 };
    GsmMtSmsAdapter *mt = &peer.mt_sms;
    *mt = (GsmMtSmsAdapter){ .rf = &g_rf, .started = 1, .page_epoch = 3,
        .page_sequence = 42, .state = GSM_MT_SMS_ADAPTER_WAIT_PAGE };
    assert(!gsm_live_peer_sms_poll_quiet(NULL, 24));
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 11));
    assert(gsm_live_peer_sms_poll_quiet(&peer, 24));
    peer.link_mt_adapter_wanted = 1;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 24));
    peer.link_mt_adapter_wanted = 0;
    peer.sms_link.mt.active = 1;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 24));
    peer.sms_link.mt.active = 0;
    peer.state = GSM_LIVE_PEER_MO_SMS_LOOPBACK;
    mt->state = GSM_MT_SMS_ADAPTER_WAIT_RACH;
    mt->page_retry_armed = mt->page_seen = 1;
    assert(gsm_live_peer_sms_poll_quiet(&peer, 24));
    ++bts->page.seq;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 24));
    --bts->page.seq;
    bts->page.pending = 0;
    bts->page.air_pending = 1;
    assert(gsm_live_peer_sms_poll_quiet(&peer, 24));
    bts->page.air_pending = 0;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 24)); /* re-page */
    mt->assigned = 1;
    mt->assignment_generation = 7;
    mt->config_epoch = 3;
    mt->state = GSM_MT_SMS_ADAPTER_WAIT_UA;
    mt->paging_response_seen = 1;
    assert(gsm_live_peer_sms_poll_quiet(&peer, 24));
    mt->contention_ua_delivered = 1;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 24)); /* retry admission */
    mt->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK;
    mt->sms_i_retry_qs = 20;
    assert(gsm_live_peer_sms_poll_quiet(&peer, 239));
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 240));
    mt->aborting = 1;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 239));
    mt->aborting = 0;
    mt->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC;
    mt->release_deadline_cycle = 100;
    assert(gsm_live_peer_sms_poll_quiet(&peer, 99));
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 100));

    peer.state = GSM_LIVE_PEER_MO_SMS;
    GsmMoSmsAdapter *mo = &peer.mo_sms;
    *mo = (GsmMoSmsAdapter){ .rf = &g_rf, .armed = 1, .assigned = 1,
        .assignment_generation = 7, .config_epoch = 3,
        .state = GSM_MO_SMS_ADAPTER_WAIT_UL, .transaction_deadline_cycle = 120 };
    assert(gsm_live_peer_sms_poll_quiet(&peer, 119));
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 120));
    mo->rp_deadline_cycle = 60;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 60));
    mo->tx_ready = 1;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 59));
    mo->tx_ready = 0;
    mo->cancelled = 1;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 59));
    mo->cancelled = 0;
    mo->state = GSM_MO_SMS_ADAPTER_WAIT_TX_DELIVERY;
    GsmBtsSdcchDl *dl = &bts->sdcch_dl.pub;
    bts->sdcch_dl.valid = 1;
    *dl = (GsmBtsSdcchDl){ .pending = 1, .cfg_epoch = 3, .assignment_generation = 7,
        .source_seq = 21, .block_fn = 119, .provenance = 8, .delivered = 3 };
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 59));
    mo->pending = (GsmMoSmsAdapterPending){ .pending = 1, .source_seq = 21,
        .kind = GSM_MO_SMS_ADAPTER_PENDING_SMS, .block_fn = 119,
        .provenance = 8, .delivered_floor = 3 };
    assert(gsm_live_peer_sms_poll_quiet(&peer, 59));
    ++dl->invalidated;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 59));
    --dl->invalidated;
    ++dl->l2[1];
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 59));
    --dl->l2[1];
    ++dl->source_seq;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 59));
    --dl->source_seq;
    ++dl->delivered;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 59));
    --dl->delivered;
    ++bts->assignment_generation;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 59));
    --bts->assignment_generation;
    dl->pending = 0;
    assert(!gsm_live_peer_sms_poll_quiet(&peer, 59));
}

static void test_local_ready_wait(void)
{
    GsmLivePeer peer;
    make_local_ring(&peer);
    assert(!gsm_live_peer_ready_poll_quiet(&peer));
    peer.state = GSM_LIVE_PEER_READY;
    assert(!gsm_live_peer_ready_poll_quiet(&peer));
    peer.link_was_in_call = peer.link_notify_mask = 0;
    assert(gsm_live_peer_ready_poll_quiet(&peer));
    peer.link_mt_adapter_wanted = 1;
    assert(!gsm_live_peer_ready_poll_quiet(&peer));
    peer.link_mt_adapter_wanted = 0;
    peer.sms_link.terminal_count = 1;
    assert(!gsm_live_peer_ready_poll_quiet(&peer));
    peer.sms_link.terminal_count = 0;
    peer.audio_bound = 0;
    assert(!gsm_live_peer_ready_poll_quiet(&peer));
    peer.audio_bound = 1;
    assert(gsm_live_peer_ready_poll_quiet(&peer));
    peer.audio_connected = 1;
    assert(!gsm_live_peer_ready_poll_quiet(&peer));
}

static void test_local_access_wait(void)
{
    GsmLivePeer peer;
    make_peer(&peer);
    peer.ports.bts = &g_rf.bts;
    peer.ports.radio = &g_rf.radio;
    g_rf.bts.frozen = 1;
    g_rf.bts.epoch = 3u;
    g_rf.bts.assignment_generation = 7u;
    g_rf.radio.rx_assignment = (GsmBtsRxAssignment){
        .valid = 1, .locked = 1, .config_frozen = 1, .config_epoch = 3u,
        .generation = 7u, .source_seq = 2u, .transaction_seq = 1u, .channel_type = 8u };
    peer.mo_prelude[0] = (CobbaRfP1Event){ .type = COBBA_RF_P1_RACH,
        .valid = 1, .decoded = 1, .sequence = 1 };
    peer.mo_prelude[1] = (CobbaRfP1Event){ .type = COBBA_RF_P1_AGCH,
        .valid = 1, .sequence = 2 };
    peer.mo_prelude[2] = (CobbaRfP1Event){ .type = COBBA_RF_P1_ASSIGNMENT,
        .valid = 1, .sequence = 3, .assignment_generation = 7u, .config_epoch = 3u,
        .assignment_valid = 1, .config_valid = 1, .channel_type_valid = 1,
        .channel_type = 8u, .bsic_valid = 1, .arfcn_valid = 1, .tn_valid = 1,
        .subslot_valid = 1, .tsc_valid = 1 };
    peer.p1_sequence = 3;
    peer.mo_prelude_count = 2;
    assert(!gsm_live_peer_waiting_for_sabm(&peer));
    peer.mo_prelude_count = 3;
    assert(gsm_live_peer_waiting_for_sabm(&peer));
    ++peer.p1_sequence;
    assert(!gsm_live_peer_waiting_for_sabm(&peer));
    --peer.p1_sequence;
    peer.mo_owner = GSM_LIVE_PEER_MO_SMS_OWNER;
    assert(!gsm_live_peer_waiting_for_sabm(&peer));
    peer.mo_owner = GSM_LIVE_PEER_MO_NONE;
    ++g_rf.radio.rx_assignment.tn;
    assert(!gsm_live_peer_waiting_for_sabm(&peer));
    --g_rf.radio.rx_assignment.tn;
    ++g_rf.bts.epoch;
    assert(!gsm_live_peer_waiting_for_sabm(&peer));
}

int main(void)
{
    test_local_sms_waits();
    test_local_ready_wait();
    test_local_access_wait();
    test_local_alerting_poll();
    test_local_control_waits();
    test_local_setup_waits();
    test_page_starts_adapter();
    test_radio_number_installs_cli();
    test_page_busy_out();
    test_page_busy_out_retained_on_backpressure();
    test_adapter_handoff_failure_busies_out();
    test_reject_retained_on_backpressure();
    test_defer_preserves_offer();
    test_defer_then_operator_reject();
    test_page_withdraw_before_poll();
    test_page_clear_before_poll();
    test_withdraw_cancels_busy_out();
    test_withdraw_releases_adapter();
    test_remote_clear_releases_adapter();
    test_release_retained_until_accepted();
    test_release_before_assignment_aborts();
    test_release_then_readmit();
    test_network_clear_observer_is_distinct();
    printf("gsm_live_peer_link_mt: ALL MT ROUTING CHECKS PASSED\n");
    return 0;
}

/* These voice/action fixtures do not supply Internet MT SMS radio handling.
 * Keep that seam explicitly unavailable rather than inventing RP evidence. */
int gsm_live_peer_request_mt_sms_tpdu(GsmLivePeer *peer,
    const GsmMtSmsConfig *cfg, const uint8_t *tpdu, size_t length)
{ (void)peer; (void)cfg; (void)tpdu; (void)length; return 0; }
int gsm_mt_sms_handset_acked(const GsmMtSms *sms)
{ (void)sms; return 0; }
int gsm_mt_sms_handset_error(const GsmMtSms *sms, uint8_t *cause)
{ (void)sms; (void)cause; return 0; }
