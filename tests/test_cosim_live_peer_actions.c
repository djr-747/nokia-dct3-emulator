#include "cosim_console.h"
#include "gsm_live_peer_script.h"

#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/bts/gsm_link_endpoint.h"
#include "gsm/radio/radio_api.h"
#include "harness/diagnostics/contract.h"
#include "harness/scenarios/gsm_call_adapter.h"
#include "harness/scenarios/gsm_live_peer_link.h"
#include "harness/scenarios/gsm_mo_call_adapter.h"
#include "harness/scenarios/gsm_mo_sms_adapter.h"
#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "mad2/cobba.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/*
 * This is an action-boundary test.  The protocol adapters are stubbed at
 * their host seams so the test proves the real live-peer coordinator and GUI
 * action bridge without fabricating a P1/RF exchange.  The separate init
 * status assertion covers the default headless MO detector arm performed by
 * gsm_live_peer_init().
 */

static GsmMtSmsConfig captured_mt_sms;
static uint8_t captured_mt_text[GSM_SMS_MAX_SEPTETS];
static size_t captured_mt_text_len;
static CobbaRfContractState fake_contract;
static CobbaRfNativeChannelState fake_native;
static GsmBtsState *action_bts;
static CobbaRadio *action_radio;
static uint32_t *action_bts_phase_qs;
static unsigned retry_page_calls;
static unsigned mt_sms_retry_page_calls;
static unsigned mt_sms_rach_events;
static unsigned mo_tick_calls;
static unsigned audio_enable_calls;
static unsigned audio_disable_calls;
static unsigned audio_last_tsc;
static unsigned audio_last_mode;
static int audio_last_connected;

/* Service notify recording: the coordinator must edge-trigger each
 * milestone exactly once from observed adapter state. */
static unsigned notify_originate_calls;
static unsigned notify_alerting_calls;
static unsigned notify_connected_calls;
static unsigned notify_disconnected_calls;
static int notify_last_leg = -1;
static int notify_last_origin = -1;
static int notify_last_cause = -1;
static char notify_last_digits[22];

static void notify_originate_stub(void *ctx, const char *destination)
{
    (void)ctx;
    ++notify_originate_calls;
    if (destination) {
        unsigned i = 0u;
        while (i < sizeof notify_last_digits - 1u && destination[i])
            notify_last_digits[i] = destination[i], ++i;
        notify_last_digits[i] = '\0';
    }
}

static void notify_alerting_stub(void *ctx)
{
    (void)ctx;
    ++notify_alerting_calls;
}

static void notify_connected_stub(void *ctx)
{
    (void)ctx;
    ++notify_connected_calls;
}

static void notify_disconnected_stub(void *ctx, int leg_is_mo, int origin,
                                       int gsm_cause)
{
    (void)ctx;
    ++notify_disconnected_calls;
    notify_last_leg = leg_is_mo;
    notify_last_origin = origin;
    notify_last_cause = gsm_cause;
}

static void install_notify_ops(GsmLivePeer *peer)
{
    GsmLinkServiceOps ops;

    memset(&ops, 0, sizeof ops);
    ops.notify_mo_originate = notify_originate_stub;
    ops.notify_mt_alerting = notify_alerting_stub;
    ops.notify_connected = notify_connected_stub;
    ops.notify_disconnected = notify_disconnected_stub;
    assert(gsm_live_peer_set_service_ops(peer, &ops));
    notify_originate_calls = notify_alerting_calls = 0u;
    notify_connected_calls = notify_disconnected_calls = 0u;
    notify_last_leg = notify_last_origin = notify_last_cause = -1;
    notify_last_digits[0] = '\0';
}

/* The loopback handoff helper is an internal coordinator seam; keep this
 * focused closure independent of the private retry header. */
extern void gsm_live_peer_prepare_mt_sms_loopback_retry(GsmLivePeer *peer);

static void write_script_fixture(const char *contents, char *path,
                                 size_t path_cap)
{
    FILE *file;
    /* Scratch dir: never hardcode /tmp — the surrounding tmpfs flakes data
     * writes with EIO. Makefile exports TMPDIR=repo tmp/; fall back to "."
     * like test_dsp_drom_select.c. Assertions below are unchanged. */
    const char *tmpdir = getenv("TMPDIR");

    assert(path && path_cap);
    if (!tmpdir || !*tmpdir) tmpdir = ".";
    assert(snprintf(path, path_cap,
                    "%s/cosim-live-peer-script-%ld.txt", tmpdir,
                    (long)getpid()) > 0);
    file = fopen(path, "w");
    assert(file);
    assert(fputs(contents, file) >= 0);
    assert(fclose(file) == 0);
}

void gsm_call_p1_init(GsmCallP1Adapter *adapter,
                      GsmCallP1NextEvidence next, void *opaque)
{
    memset(adapter, 0, sizeof *adapter);
    adapter->next = next;
    adapter->next_opaque = opaque;
}

int gsm_call_p1_set_caller_number(GsmCallP1Adapter *adapter,
                                  const char *number)
{
    (void)adapter;
    return number && *number;
}

int gsm_call_p1_provision(GsmCallP1Adapter *adapter, const char *imsi)
{
    (void)imsi;
    if (!adapter)
        return 0;
    adapter->provisioned = 1u;
    return 1;
}

int gsm_call_p1_service(GsmCallP1Adapter *adapter, unsigned budget)
{
    (void)adapter;
    (void)budget;
    return 0;
}

static unsigned quiet_poll_ticks;
int gsm_call_p1_service_tick(GsmCallP1Adapter *adapter)
{
    ++quiet_poll_ticks;
    return gsm_call_p1_service(adapter, 1u);
}

/* Coordinator-accept tests below drive gsm_live_peer_service_native, whose
 * dispatch fans out to the adapter native entry points. Those are stubbed
 * here (consume nothing): the accept/reject gate plus the status reason are
 * the behavior under test, not adapter dispatch. */
int gsm_call_p1_service_native(GsmCallP1Adapter *adapter,
                               const NativeD2mReport *report)
{
    (void)adapter;
    (void)report;
    return 0;
}

int gsm_mt_sms_adapter_service_native(GsmMtSmsAdapter *adapter,
                                      const NativeD2mReport *report)
{
    (void)adapter;
    (void)report;
    return 0;
}

int gsm_mo_call_p1_service_native(GsmMoCallP1Adapter *adapter,
                                  const NativeD2mReport *report)
{
    (void)adapter;
    (void)report;
    return 0;
}

int gsm_mo_sms_adapter_service_native(GsmMoSmsAdapter *adapter,
                                       const NativeD2mReport *report)
{
    (void)adapter;
    (void)report;
    return 0;
}

int gsm_call_p1_retry_page(GsmCallP1Adapter *adapter)
{
    if (!adapter)
        return 0;
    ++retry_page_calls;
    adapter->call.stage = GSM_CALL_ARM_PAGE;
    return 1;
}

int gsm_call_p1_start_network_clear(GsmCallP1Adapter *adapter)
{
    (void)adapter;
    return 0;
}

int gsm_mt_sms_adapter_poll(GsmMtSmsAdapter *adapter)
{
    (void)adapter;
    return 0;
}

int gsm_mo_sms_adapter_poll(GsmMoSmsAdapter *adapter)
{
    (void)adapter;
    return 0;
}

int gsm_mo_sms_success(const GsmMoSms *sms)
{
    return sms != NULL;
}

void gsm_mo_call_p1_init(GsmMoCallP1Adapter *adapter,
                         unsigned alert_dwell_frames)
{
    memset(adapter, 0, sizeof *adapter);
    adapter->alert_dwell_frames = (uint16_t)alert_dwell_frames;
}

int gsm_mo_call_p1_arm(GsmMoCallP1Adapter *adapter)
{
    if (!adapter)
        return 0;
    adapter->armed = 1u;
    return 1;
}

/* The action target keeps the full MO adapter out of this small coordinator
 * closure.  Model the adapter's already-observed physical ledger transition
 * so the test proves that live-peer polling invokes the no-new-P1 tick seam;
 * tests/test_gsm_mo_call_adapter.c covers the real ledger and CONNECT path. */
int gsm_mo_call_p1_service_tick(GsmMoCallP1Adapter *adapter)
{
    ++mo_tick_calls;
    if (!adapter || adapter->call.state != GSM_MO_CALL_WAIT_ALERTING_DWELL ||
        !adapter->alerting_delivered || !adapter->assignment_result_pending ||
        adapter->pending.pending)
        return 0;
    adapter->assignment_result_pending = 0u;
    adapter->assignment_delivered = 1u;
    adapter->call.state = GSM_MO_CALL_WAIT_ASSIGNMENT;
    return 1;
}

int gsm_mo_call_p1_service_event(GsmMoCallP1Adapter *adapter,
                                 const CobbaRfP1Event *event)
{
    return adapter && event ? 0 : -1;
}

static unsigned answer_hold_sets;
static int answer_hold_last;
static unsigned emit_held_connect_calls;
static uint32_t emit_held_connect_fn;
static int emit_held_connect_result;
static unsigned emit_held_alerting_calls;
static uint32_t emit_held_alerting_fn;
static int emit_held_alerting_result;
static int connect_release_in_flight_result;
static int alerting_release_in_flight_result;

/* The action bridge keeps the full MO adapter out of this small coordinator
 * closure; the hold is a plain policy bit and the held CONNECT is covered
 * against the real L3 in tests/test_gsm_mo_call.c. */
int gsm_mo_call_p1_set_answer_hold(GsmMoCallP1Adapter *adapter, int on)
{
    (void)adapter;
    ++answer_hold_sets;
    answer_hold_last = on ? 1 : 0;
    return 1;
}

int gsm_mo_call_p1_emit_held_connect(GsmMoCallP1Adapter *adapter,
                                     uint32_t uplink_fn)
{
    (void)adapter;
    ++emit_held_connect_calls;
    emit_held_connect_fn = uplink_fn;
    return emit_held_connect_result;
}

int gsm_mo_call_p1_emit_held_alerting(GsmMoCallP1Adapter *adapter,
                                      uint32_t uplink_fn)
{
    (void)adapter;
    ++emit_held_alerting_calls;
    emit_held_alerting_fn = uplink_fn;
    return emit_held_alerting_result;
}

static unsigned start_network_clear_calls;
static uint32_t start_network_clear_fn;
static int start_network_clear_result;

int gsm_mo_call_p1_start_network_clear(GsmMoCallP1Adapter *adapter,
                                       uint32_t uplink_fn)
{
    (void)adapter;
    ++start_network_clear_calls;
    start_network_clear_fn = uplink_fn;
    return start_network_clear_result;
}

int gsm_mo_call_p1_connect_release_in_flight(
    const GsmMoCallP1Adapter *adapter)
{
    (void)adapter;
    return connect_release_in_flight_result;
}

int gsm_mo_call_p1_alerting_release_in_flight(
    const GsmMoCallP1Adapter *adapter)
{
    (void)adapter;
    return alerting_release_in_flight_result;
}

int gsm_mo_sms_adapter_init(GsmMoSmsAdapter *adapter)
{
    if (!adapter)
        return 0;
    memset(adapter, 0, sizeof *adapter);
    adapter->state = GSM_MO_SMS_ADAPTER_WAIT_RACH;
    return 1;
}

/* This GUI-action fixture does not provide an Internet SMS service. */
int gsm_mo_sms_adapter_service_sabm_valid(const uint8_t *l2)
{ (void)l2; return 0; }
int gsm_mt_sms_adapter_yield_unanswered(GsmMtSmsAdapter *adapter)
{ (void)adapter; return 0; }

int gsm_mo_sms_adapter_hold_result(GsmMoSmsAdapter *adapter)
{
    (void)adapter; return 0;
}
int gsm_mo_sms_adapter_resolve_result(GsmMoSmsAdapter *adapter,
    enum gsm_mo_sms_outcome outcome, uint8_t cause, uint32_t air_fn)
{
    (void)adapter; (void)outcome; (void)cause; (void)air_fn; return 0;
}

int gsm_mo_sms_adapter_protocol_complete(const GsmMoSmsAdapter *adapter)
{
    return adapter && adapter->protocol_complete;
}

int gsm_mo_sms_adapter_arm(GsmMoSmsAdapter *adapter)
{
    return adapter != NULL;
}

int gsm_mo_sms_adapter_service_event(GsmMoSmsAdapter *adapter,
                                     const CobbaRfP1Event *event)
{
    return adapter && event ? 0 : -1;
}

int gsm_mo_sms_adapter_physical_complete(const GsmMoSmsAdapter *adapter)
{
    return adapter && adapter->physical_complete;
}

int gsm_mt_sms_adapter_init(GsmMtSmsAdapter *adapter,
                            const GsmMtSmsConfig *config)
{
    if (!adapter || !config)
        return 0;
    memset(adapter, 0, sizeof *adapter);
    captured_mt_sms = *config;
    captured_mt_text_len = config->septet_count;
    if (captured_mt_text_len > sizeof captured_mt_text)
        captured_mt_text_len = sizeof captured_mt_text;
    if (captured_mt_text_len)
        memcpy(captured_mt_text, config->septets, captured_mt_text_len);
    return 1;
}

int gsm_mt_sms_adapter_arm(GsmMtSmsAdapter *adapter, const char *imsi)
{
    (void)imsi;
    if (!adapter)
        return 0;
    adapter->started = 1u;
    return 1;
}

int gsm_mt_sms_adapter_retry_page(GsmMtSmsAdapter *adapter,
                                  const char *imsi)
{
    if (!adapter || !imsi || !adapter->started ||
        !adapter->page_retry_armed || adapter->page_retry_count ||
        adapter->state != GSM_MT_SMS_ADAPTER_WAIT_RACH)
        return 0;
    ++mt_sms_retry_page_calls;
    adapter->page_seen = 0u;
    adapter->state = GSM_MT_SMS_ADAPTER_WAIT_PAGE;
    adapter->page_retry_count = 1u;
    return 1;
}

int gsm_mt_sms_adapter_service_event(GsmMtSmsAdapter *adapter,
                                     const CobbaRfP1Event *event)
{
    if (!adapter || !event)
        return -1;
    if (event->type == COBBA_RF_P1_PAGE && event->valid &&
        adapter->state == GSM_MT_SMS_ADAPTER_WAIT_PAGE) {
        adapter->page_seen = 1u;
        adapter->state = GSM_MT_SMS_ADAPTER_WAIT_RACH;
        return 1;
    }
    if (event->type != COBBA_RF_P1_RACH || !event->valid || !event->decoded)
        return 0;
    ++mt_sms_rach_events;
    adapter->rach_seen = 1u;
    adapter->state = GSM_MT_SMS_ADAPTER_WAIT_AGCH;
    return 1;
}

int gsm_mt_sms_adapter_complete(const GsmMtSmsAdapter *adapter)
{
    return adapter && adapter->transaction_complete;
}

void cobba_rf_contract_peek_state(CobbaRfOwner *o, CobbaRfContractState *out)
{
    const CobbaRfState *rf = o->state;
    (void)rf;
    if (out)
        *out = fake_contract;
}

void cobba_rf_native_channel_state(CobbaRadio *radio,
                                   CobbaRfNativeChannelState *out)
{
    (void)radio;
    if (out)
        *out = fake_native;
}

/* The isolated peer fixture does not link the RF trace owner.  Stale cursor
 * tracing is diagnostic-only, so keep this callback inert in the test. */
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

int gsm_radio_tch_audio_bind(GsmBtsState *bts, CobbaRadio *radio)
{
    return bts && radio;
}

int gsm_radio_tch_audio_set(GsmBtsState *bts, CobbaRadio *radio,
                            unsigned mode, int connected)
{
    audio_last_mode = mode;
    audio_last_connected = connected;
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
    ++audio_disable_calls;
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
    audio_last_tsc = tsc;
    ++audio_enable_calls;
}

static void make_peer(GsmLivePeer *peer)
{
    static CobbaRfState rf;
    static GsmBtsState bts;
    static CobbaRadio radio;
    static CobbaHandset handset;
    static CobbaObserverState observer;
    static int bts_on;
    static uint32_t bts_phase_qs;
    static int ctsi_oracle;
    static int ctsi_bcch_sch;
    static int log_on;
    static uint32_t lcg;
    static const uint8_t fish_frames[] = { 0x2au };
    GsmLivePeerRadioPort ports;
    GsmLivePeerConfig config;
    GsmLivePeerStatus status;

    memset(&ports, 0, sizeof ports);
    ports.opaque_owner = &rf;
    ports.bts = &bts;
    ports.radio = &radio;
    ports.handset = &handset;
    ports.observer = &observer;
    ports.bts_on = &bts_on;
    ports.bts_phase_qs = &bts_phase_qs;
    ports.ctsi_oracle = &ctsi_oracle;
    ports.ctsi_bcch_sch = &ctsi_bcch_sch;
    ports.log_on = &log_on;
    ports.lcg = &lcg;
    action_bts = &bts;
    action_radio = &radio;
    action_bts_phase_qs = &bts_phase_qs;

    memset(&config, 0, sizeof config);
    config.ports = &ports;
    config.imsi = "234150999999999";
    config.smsc = "+61400000000";
    config.fish_frames = fish_frames;
    config.fish_frame_count = 1u;
    config.mo_call_alert_dwell_frames = 17u;

    audio_enable_calls = audio_disable_calls = 0u;
    audio_last_connected = 0;
    assert(gsm_live_peer_init(peer, &config));
    gsm_live_peer_status(peer, &status);
    assert(status.initialized);
    assert(status.state == GSM_LIVE_PEER_READY);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_IDLE);
    assert(strcmp(status.progress_name, "idle") == 0);
    assert(!status.mt_call_clear_available);
    assert(strcmp(status.mt_call_clear_name, "unavailable") == 0);
    assert(status.mo_call_armed);
    assert(!status.mo_call_active);
    assert(!status.mo_sms_active);
}

static void test_mt_call_action(void)
{
    GsmLivePeer peer;
    GuiCosimAction action;
    GsmLivePeerStatus status;

    make_peer(&peer);
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61412345678",
           sizeof "+61412345678");

    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    gsm_live_peer_status(&peer, &status);
    assert(status.state == GSM_LIVE_PEER_MT_CALL);
    assert(status.request_pending);
    assert(status.payload_valid);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_QUEUED);
    assert(strcmp(status.progress_name, "queued") == 0);
    assert(strcmp(status.caller_number, "+61412345678") == 0);
    assert(status.mo_call_armed);

    /* Clear has no faithful network primitive until the handset physically
     * sends DISCONNECT.  It must leave the adapter untouched and report the
     * explicit wait instead of claiming a release was sent. */
    action.code = GUI_COSIM_ACTION_MT_CALL_CLEAR;
    assert(!gsm_live_peer_apply_gui_action(&peer, &action));
    gsm_live_peer_status(&peer, &status);
    assert(status.reason == GSM_LIVE_PEER_REASON_MT_CLEAR_UNAVAILABLE);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_QUEUED);
    assert(!status.mt_call_clear_available);
    assert(strcmp(status.mt_call_clear_name,
                  "await-handset-disconnect") == 0);

    /* These transitions are backed by adapter evidence fields: PAGE_AIR is
     * the physical page observation, while PAGING_RESPONSE follows a decoded
     * handset RACH. */
    peer.mt_call.call.stage = GSM_CALL_PAGE_AIR;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_ON_AIR);
    peer.mt_call.call.stage = GSM_CALL_PAGING_RESPONSE;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE);

    /* A second request is rejected by the coordinator while the first is
     * pending, so the GUI cannot silently replace an in-flight page. */
    action.code = GUI_COSIM_ACTION_MT_SMS_SEND;
    memcpy(action.sms_sender, "+61411111111", sizeof "+61411111111");
    memcpy(action.sms_text, "busy", sizeof "busy" - 1u);
    action.sms_text_len = sizeof "busy" - 1u;
    assert(!gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);
}

/* Service-routed MT clear: with a service interface and a bound endpoint
 * the host Clear click is accepted for routing (CALL_CLEAR queued) while
 * the local call stays up until the handset or the service releases it. */
static void test_mt_call_clear_routed_to_service(void)
{
    GsmLivePeer peer;
    GuiCosimAction action;
    GsmLinkCtrlRecord rec;

    make_peer(&peer);
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61412345678",
           sizeof "+61412345678");
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);

    /* No service installed: the legacy refusal stands. */
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_CLEAR;
    assert(!gsm_live_peer_apply_gui_action(&peer, &action));

    install_notify_ops(&peer);
    assert(gsm_live_peer_link_bind(&peer, 1));
    assert(action_bts->link_port == &peer.link_endpoint);
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    /* Routed, not released: the local transaction is untouched. */
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload_len == 2u &&
           rec.payload[0] == (uint8_t)GSM_LINK_CLEAR_ORIGIN_NETWORK &&
           rec.payload[1] == 0u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec) == 0);
    assert(gsm_live_peer_link_unbind(&peer));
    assert(action_bts->link_port == NULL);
}

/* Service notifies edge-trigger exactly once per milestone from observed
 * adapter state, and the terminal notify attributes the release. */
static void test_service_notifies_follow_observed_progress(void)
{
    GsmLivePeer peer;

    /* MT leg: decoded ALERTING, real CONNECT, remote hangup.  The alerting
     * notify follows the adapter's decoded-ALERTING observation, never a
     * downstream state inference. */
    make_peer(&peer);
    install_notify_ops(&peer);
    peer.state = GSM_LIVE_PEER_MT_CALL;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 0u && notify_connected_calls == 0u &&
           notify_disconnected_calls == 0u);
    /* A late L3 state alone never implies ALERTING was decoded. */
    peer.mt_call.mt_call.state = GSM_MT_CALL_WAIT_CIPHER_COMPLETE;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 0u);
    /* The adapter raises the observation on the ALERTING transition. */
    peer.mt_call.link_alerting_observed = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 1u);
    peer.mt_call.assigned = 1u;
    peer.mt_call.channel_type = 1u;
    peer.mt_call.mt_call.state = GSM_MT_CALL_COMPLETE;
    peer.mt_call.connect_ack.pending = 0u;
    peer.mt_call.sacch_stream_on = 1u;
    peer.mt_call.call.stage = GSM_CALL_CONNECT;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_connected_calls == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_connected_calls == 1u);
    /* Handset-observed hangup ends the call: the MT leg names the
     * endpoint, the origin says the handset hung up, and the recorded
     * CC cause travels separately. */
    peer.mt_call.link_clear_remote = 1u;
    peer.mt_call.mt_call.clear_cause = 16u;
    peer.mt_call.mt_call.clear_cause_valid = 1u;
    peer.state = GSM_LIVE_PEER_READY;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 1u);
    assert(notify_last_leg == 0);
    assert(notify_last_origin == GSM_LINK_CLEAR_ORIGIN_HANDSET);
    assert(notify_last_cause == 16);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 1u);

    /* MO leg: observed SETUP digits originate, unattributed end stays
     * unknown with no cause rather than inventing one. */
    make_peer(&peer);
    install_notify_ops(&peer);
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_originate_calls == 0u);
    memcpy(peer.mo_call.call.called_number, "700002",
           sizeof "700002");
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_originate_calls == 1u);
    assert(!strcmp(notify_last_digits, "700002"));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_originate_calls == 1u);
    peer.state = GSM_LIVE_PEER_READY;
    peer.mo_owner = GSM_LIVE_PEER_MO_NONE;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 1u);
    assert(notify_last_leg == 1);
    assert(notify_last_origin == GSM_LINK_CLEAR_ORIGIN_UNKNOWN);
    assert(notify_last_cause == 0);
}

/* MO completion preserves attribution across the finish rearm: the
 * adapter is reset before the coordinator reads the markers, so the
 * rearm must carry them through or every completed MO call reports
 * unattributed. */
static void test_mo_completion_preserves_attribution(void)
{
    GsmLivePeer peer;

    make_peer(&peer);
    install_notify_ops(&peer);
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    /* Handset hangup observed on the traffic link, then the call runs
     * to RELEASED with no milestone mask at all. */
    peer.mo_call.link_clear_remote = 1u;
    peer.mo_call.call.state = GSM_MO_CALL_RELEASED;
    peer.mo_call.pending.pending = 0u;
    peer.mo_call.retry_valid = 0u;
    peer.mo_call.sacch_stream_on = 0u;
    peer.mo_call.assignment_generation = 7u;
    peer.mo_call.config_epoch = 11u;
    peer.mo_call.last_tx_source_sequence = 100u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_READY);
    assert(notify_disconnected_calls == 1u);
    assert(notify_last_leg == 1);
    assert(notify_last_origin == GSM_LINK_CLEAR_ORIGIN_HANDSET);
    assert(notify_last_cause == 16);
}

/* A pre-alerting MT failure still notifies: the user reject never raised
 * a milestone, but the endpoint hung up with cause 17. */
static void test_pre_alerting_mt_failure_notifies(void)
{
    GsmLivePeer peer;

    make_peer(&peer);
    install_notify_ops(&peer);
    peer.state = GSM_LIVE_PEER_MT_CALL;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 0u);
    /* Cause-17 user reject before ALERTING: no milestone, markers set. */
    peer.mt_call.link_clear_remote = 1u;
    peer.mt_call.mt_call.clear_cause = 17u;
    peer.mt_call.mt_call.clear_cause_valid = 1u;
    peer.state = GSM_LIVE_PEER_READY;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 1u);
    assert(notify_last_leg == 0);
    assert(notify_last_origin == GSM_LINK_CLEAR_ORIGIN_HANDSET);
    assert(notify_last_cause == 17);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 1u);
}

/* MANUAL remote answer routes through the held CONNECT path, and only
 * there: AUTO policy or a cleared hold refuses so no second CONNECT
 * can air after the automatic one.  A failed release preserves the hold
 * for the retry; an answer already on the air is the release. */
static void test_service_remote_answer_routing(void)
{
    GsmLivePeer peer;
    unsigned hold_sets;

    make_peer(&peer);
    emit_held_connect_calls = 0u;
    emit_held_connect_result = 1;
    connect_release_in_flight_result = 0;
    /* Outside a MO call there is nothing to answer. */
    assert(!gsm_live_peer_service_remote_answer(&peer, 42u));
    assert(emit_held_connect_calls == 0u);
    /* AUTO_KEEP policy: the automatic CONNECT already fired. */
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_call.call.answer_hold = 1u;
    assert(!gsm_live_peer_service_remote_answer(&peer, 42u));
    assert(emit_held_connect_calls == 0u);
    /* MANUAL policy without a set hold: nothing to release. */
    peer.service_ops.answer_policy = GSM_LINK_ANSWER_MANUAL;
    peer.mo_call.call.answer_hold = 0u;
    assert(!gsm_live_peer_service_remote_answer(&peer, 42u));
    assert(emit_held_connect_calls == 0u);
    /* An answer already on the air need not air again. */
    connect_release_in_flight_result = 1;
    assert(gsm_live_peer_service_remote_answer(&peer, 42u));
    assert(emit_held_connect_calls == 0u);
    /* MANUAL policy with the hold set: the service releases it. */
    connect_release_in_flight_result = 0;
    peer.mo_call.call.answer_hold = 1u;
    hold_sets = answer_hold_sets;
    assert(gsm_live_peer_service_remote_answer(&peer, 42u));
    assert(emit_held_connect_calls == 1u);
    assert(emit_held_connect_fn == 42u);
    assert(answer_hold_sets == hold_sets + 1u && answer_hold_last == 0);
    /* A failed emit preserves the hold: clear then restore, no release. */
    emit_held_connect_result = 0;
    peer.mo_call.call.answer_hold = 1u;
    hold_sets = answer_hold_sets;
    assert(!gsm_live_peer_service_remote_answer(&peer, 43u));
    assert(emit_held_connect_calls == 2u);
    assert(answer_hold_sets == hold_sets + 2u && answer_hold_last == 1);
    /* The retry then releases on the same held call. */
    emit_held_connect_result = 1;
    assert(gsm_live_peer_service_remote_answer(&peer, 43u));
    assert(emit_held_connect_calls == 3u);
    assert(emit_held_connect_fn == 43u);
}

/* A full control queue preserves milestone events instead of dropping
 * them: the edge stays unmarked and the next poll retries it. */
static void test_notify_backpressure_preserves_and_retries(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec, fill;
    unsigned i;

    make_peer(&peer);
    install_notify_ops(&peer);
    assert(gsm_live_peer_link_bind(&peer, 1));
    memset(&fill, 0, sizeof fill);
    fill.kind = GSM_LINK_CTRL_CALL_STATUS;
    fill.payload[0] = 0xAAu;
    fill.payload_len = 1u;
    for (i = 0u; i < GSM_LINK_CTRL_QUEUE; ++i)
        assert(gsm_link_ctrl_send(&peer.link_endpoint, &fill));
    /* MT ALERTING edge: no callback and no bit while full. */
    peer.state = GSM_LIVE_PEER_MT_CALL;
    peer.mt_call.link_alerting_observed = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 0u);
    assert(!(peer.link_notify_mask & GSM_LINK_NOTIFY_ALERTING));
    /* Drain one slot: the next poll delivers exactly once. */
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 1u);
    assert(peer.link_notify_mask & GSM_LINK_NOTIFY_ALERTING);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 1u);
    /* The preserved edge is the ALERTING status record behind the filler. */
    for (i = 0u; i < GSM_LINK_CTRL_QUEUE - 1u; ++i)
        assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS &&
           rec.payload_len == 1u &&
           rec.payload[0] == (uint8_t)GSM_LINK_NOTIFY_ALERTING);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec) == 0);
    assert(gsm_live_peer_link_unbind(&peer));
}

/* A terminal queued behind a full control queue survives the next call:
 * the immutable pending record keeps its place, the new call's edges
 * wait behind it, and nothing is overwritten. */
static void test_terminal_survives_next_call(void)
{
    GsmLivePeer peer;
    GuiCosimAction action;
    GsmLinkCtrlRecord rec, fill;
    unsigned i;

    make_peer(&peer);
    install_notify_ops(&peer);
    assert(gsm_live_peer_link_bind(&peer, 1));
    memset(&fill, 0, sizeof fill);
    fill.kind = GSM_LINK_CTRL_CALL_STATUS;
    fill.payload[0] = 0xAAu;
    fill.payload_len = 1u;
    /* Call 1 ends with a handset hangup while the queue is full. */
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61411111111",
           sizeof "+61411111111");
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    for (i = 0u; i < GSM_LINK_CTRL_QUEUE; ++i)
        assert(gsm_link_ctrl_send(&peer.link_endpoint, &fill));
    peer.mt_call.link_clear_remote = 1u;
    peer.mt_call.mt_call.clear_cause = 16u;
    peer.mt_call.mt_call.clear_cause_valid = 1u;
    peer.mt_call.call.stage = GSM_CALL_IDLE;
    peer.mt_call.mt_call.state = GSM_MT_CALL_RELEASED;
    peer.mt_call.release.pending = 0u;
    peer.mt_call.channel_release.pending = 0u;
    peer.mt_call.release_ua.pending = 0u;
    peer.mt_call.connect_ack.pending = 0u;
    peer.mt_call.sacch_stream_on = 0u;
    peer.mt_call.assignment_generation = 7u;
    peer.mt_call.config_epoch = 11u;
    peer.mt_call.last_tx_source_sequence = 100u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_READY);
    assert(notify_disconnected_calls == 0u);
    /* Call 2 is admitted immediately (no deferral), but its alerting
     * edge waits behind call 1's terminal: nothing is overwritten. */
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61412222222",
           sizeof "+61412222222");
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);
    peer.mt_call.link_alerting_observed = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 0u);
    assert(notify_alerting_calls == 0u);
    /* Drain one slot: call 1's terminal fires first, exactly once. */
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 1u);
    assert(notify_last_leg == 0);
    assert(notify_last_origin == GSM_LINK_CLEAR_ORIGIN_HANDSET);
    assert(notify_last_cause == 16);
    /* Call 2's alerting follows in order behind it. */
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 1u);
    /* Drain and verify record order: filler, call-1 CLEAR, call-2 STATUS.
     * (Two takes already happened above, so QUEUE-2 fillers remain.) */
    for (i = 0u; i < GSM_LINK_CTRL_QUEUE - 2u; ++i)
        assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR &&
           rec.payload_len == 2u &&
           rec.payload[0] == (uint8_t)GSM_LINK_CLEAR_ORIGIN_HANDSET &&
           rec.payload[1] == 16u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS &&
           rec.payload_len == 1u &&
           rec.payload[0] == (uint8_t)GSM_LINK_NOTIFY_ALERTING);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec) == 0);
    assert(gsm_live_peer_link_unbind(&peer));
}

/* Two calls ending behind a full queue each keep a terminal slot;
 * a third page is deferred while the wait is full, then all drain
 * in order once the agent reads. */
static void test_two_pending_terminals_then_defer(void)
{
    GsmLivePeer peer;
    GuiCosimAction action;
    GsmLinkCtrlRecord rec, fill;
    unsigned i;

    make_peer(&peer);
    install_notify_ops(&peer);
    assert(gsm_live_peer_link_bind(&peer, 1));
    memset(&fill, 0, sizeof fill);
    fill.kind = GSM_LINK_CTRL_CALL_STATUS;
    fill.payload[0] = 0xAAu;
    fill.payload_len = 1u;
    for (i = 0u; i < GSM_LINK_CTRL_QUEUE; ++i)
        assert(gsm_link_ctrl_send(&peer.link_endpoint, &fill));
    /* Call 1 ends with a handset hangup: terminal waits in slot 0. */
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61411111111",
           sizeof "+61411111111");
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    peer.mt_call.link_clear_remote = 1u;
    peer.mt_call.mt_call.clear_cause = 16u;
    peer.mt_call.mt_call.clear_cause_valid = 1u;
    peer.mt_call.call.stage = GSM_CALL_IDLE;
    peer.mt_call.mt_call.state = GSM_MT_CALL_RELEASED;
    peer.mt_call.release.pending = 0u;
    peer.mt_call.channel_release.pending = 0u;
    peer.mt_call.release_ua.pending = 0u;
    peer.mt_call.connect_ack.pending = 0u;
    peer.mt_call.sacch_stream_on = 0u;
    peer.mt_call.assignment_generation = 7u;
    peer.mt_call.config_epoch = 11u;
    peer.mt_call.last_tx_source_sequence = 100u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_READY);
    assert(notify_disconnected_calls == 0u);
    assert(peer.link_terminal_count == 1u);
    /* Call 2 is admitted (one spare slot) and ends the same way. */
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61412222222",
           sizeof "+61412222222");
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    peer.mt_call.link_clear_remote = 1u;
    peer.mt_call.mt_call.clear_cause = 17u;
    peer.mt_call.mt_call.clear_cause_valid = 1u;
    peer.mt_call.call.stage = GSM_CALL_IDLE;
    peer.mt_call.mt_call.state = GSM_MT_CALL_RELEASED;
    peer.mt_call.assignment_generation = 8u;
    peer.mt_call.config_epoch = 11u;
    peer.mt_call.last_tx_source_sequence = 200u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_READY);
    assert(notify_disconnected_calls == 0u);
    assert(peer.link_terminal_count == 2u);
    /* Call 3 is deferred while the wait is full: nothing is lost. */
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61413333333",
           sizeof "+61413333333");
    assert(!gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_READY);
    assert(notify_disconnected_calls == 0u);
    assert(peer.link_terminal_count == 2u);
    /* Drain both in order: call-1 CLEAR, then call-2 CLEAR. */
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 1u);
    assert(notify_last_leg == 0);
    assert(notify_last_origin == GSM_LINK_CLEAR_ORIGIN_HANDSET);
    assert(notify_last_cause == 16);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 2u);
    assert(notify_last_cause == 17);
    for (i = 0u; i < GSM_LINK_CTRL_QUEUE - 2u; ++i)
        assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR &&
           rec.payload_len == 2u &&
           rec.payload[0] == (uint8_t)GSM_LINK_CLEAR_ORIGIN_HANDSET &&
           rec.payload[1] == 16u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR &&
           rec.payload_len == 2u &&
           rec.payload[0] == (uint8_t)GSM_LINK_CLEAR_ORIGIN_HANDSET &&
           rec.payload[1] == 17u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec) == 0);
    /* Admission reopens once the wait drains. */
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61413333333",
           sizeof "+61413333333");
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);
    assert(gsm_live_peer_link_unbind(&peer));
}

/* Each milestone edge preserves its own record shape on the bound
 * endpoint: originate digits, the status bit, and the split clear
 * origin and cause. */
static void test_notify_records_carry_progress(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;

    make_peer(&peer);
    install_notify_ops(&peer);
    assert(gsm_live_peer_link_bind(&peer, 1));
    /* MO originate digits. */
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    memcpy(peer.mo_call.call.called_number, "700002",
           sizeof "700002");
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_originate_calls == 1u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_ORIGINATE);
    assert(!strcmp((const char *)rec.payload, "700002"));
    /* Ending the originate-only call preserves its unattributed clear. */
    peer.state = GSM_LIVE_PEER_READY;
    peer.mo_owner = GSM_LIVE_PEER_MO_NONE;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 1u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR &&
           rec.payload_len == 2u &&
           rec.payload[0] == (uint8_t)GSM_LINK_CLEAR_ORIGIN_UNKNOWN &&
           rec.payload[1] == 0u);
    /* MT alerting, connected, and handset-clearing records. */
    peer.state = GSM_LIVE_PEER_MT_CALL;
    peer.mt_call.link_alerting_observed = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 1u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS &&
           rec.payload_len == 1u &&
           rec.payload[0] == (uint8_t)GSM_LINK_NOTIFY_ALERTING);
    peer.mt_call.assigned = 1u;
    peer.mt_call.channel_type = 1u;
    peer.mt_call.mt_call.state = GSM_MT_CALL_COMPLETE;
    peer.mt_call.connect_ack.pending = 0u;
    peer.mt_call.sacch_stream_on = 1u;
    peer.mt_call.call.stage = GSM_CALL_CONNECT;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_connected_calls == 1u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS &&
           rec.payload_len == 1u &&
           rec.payload[0] == (uint8_t)GSM_LINK_NOTIFY_CONNECTED);
    peer.mt_call.link_clear_remote = 1u;
    peer.mt_call.mt_call.clear_cause = 16u;
    peer.mt_call.mt_call.clear_cause_valid = 1u;
    peer.state = GSM_LIVE_PEER_READY;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 2u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR &&
           rec.payload_len == 2u &&
           rec.payload[0] == (uint8_t)GSM_LINK_CLEAR_ORIGIN_HANDSET &&
           rec.payload[1] == 16u);
    assert(gsm_link_ctrl_take(&peer.link_endpoint, &rec) == 0);
    assert(gsm_live_peer_link_unbind(&peer));
}

/* Consecutive MT calls re-arm every edge: the second page clears the
 * first call's markers, and each milestone fires exactly once per call. */
static void test_consecutive_calls_rearm_edges(void)
{
    GsmLivePeer peer;
    GuiCosimAction action;

    make_peer(&peer);
    install_notify_ops(&peer);
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61411111111",
           sizeof "+61411111111");
    /* Call 1 ends with a handset hangup and cause. */
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);
    peer.mt_call.link_alerting_observed = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 1u);
    peer.mt_call.link_clear_remote = 1u;
    peer.mt_call.mt_call.clear_cause = 16u;
    peer.mt_call.mt_call.clear_cause_valid = 1u;
    peer.mt_call.call.stage = GSM_CALL_IDLE;
    peer.mt_call.mt_call.state = GSM_MT_CALL_RELEASED;
    peer.mt_call.release.pending = 0u;
    peer.mt_call.channel_release.pending = 0u;
    peer.mt_call.release_ua.pending = 0u;
    peer.mt_call.connect_ack.pending = 0u;
    peer.mt_call.sacch_stream_on = 0u;
    peer.mt_call.assignment_generation = 7u;
    peer.mt_call.config_epoch = 11u;
    peer.mt_call.last_tx_source_sequence = 100u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_READY);
    assert(notify_disconnected_calls == 1u);
    assert(notify_last_origin == GSM_LINK_CLEAR_ORIGIN_HANDSET);
    assert(notify_last_cause == 16);
    /* Call 2: the fresh page clears the first call's markers, and the
     * alerting edge fires exactly once more. */
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61412222222",
           sizeof "+61412222222");
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(gsm_live_peer_state(&peer) == GSM_LIVE_PEER_MT_CALL);
    assert(peer.mt_call.link_clear_local == 0u &&
           peer.mt_call.link_clear_remote == 0u);
    assert(notify_alerting_calls == 1u);
    peer.mt_call.link_alerting_observed = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_alerting_calls == 2u);
    /* Call 2 ends unattributed: no stale marker leaks across.  The fresh
     * page resets the adapter tuple, so restate it for the finish. */
    peer.mt_call.call.stage = GSM_CALL_IDLE;
    peer.mt_call.mt_call.state = GSM_MT_CALL_RELEASED;
    peer.mt_call.assignment_generation = 8u;
    peer.mt_call.config_epoch = 11u;
    peer.mt_call.last_tx_source_sequence = 200u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(notify_disconnected_calls == 2u);
    assert(notify_last_origin == GSM_LINK_CLEAR_ORIGIN_UNKNOWN);
    assert(notify_last_cause == 0);
}

/* MANUAL remote ringing admits caller-side ringing explicitly: the
 * automatic ALERTING stays withheld until the service signals progress,
 * and the hold survives the release for the later CONNECT. */
static void test_service_remote_ringing_routing(void)
{
    GsmLivePeer peer;

    make_peer(&peer);
    emit_held_alerting_calls = 0u;
    emit_held_alerting_result = 1;
    alerting_release_in_flight_result = 0;
    /* Outside a MO call there is nothing to ring. */
    assert(!gsm_live_peer_service_remote_ringing(&peer, 42u));
    assert(emit_held_alerting_calls == 0u);
    /* AUTO_KEEP policy: ringing is automatic. */
    peer.state = GSM_LIVE_PEER_MO_CALL;
    assert(!gsm_live_peer_service_remote_ringing(&peer, 42u));
    assert(emit_held_alerting_calls == 0u);
    /* MANUAL policy: the service admits ringing explicitly. */
    peer.service_ops.answer_policy = GSM_LINK_ANSWER_MANUAL;
    assert(gsm_live_peer_service_remote_ringing(&peer, 42u));
    assert(emit_held_alerting_calls == 1u);
    assert(emit_held_alerting_fn == 42u);
    /* Already ringing: the admission stands, no second ALERTING. */
    alerting_release_in_flight_result = 1;
    assert(gsm_live_peer_service_remote_ringing(&peer, 43u));
    assert(emit_held_alerting_calls == 1u);
    /* A failed queue is retried, then observed as released. */
    alerting_release_in_flight_result = 0;
    emit_held_alerting_result = 0;
    assert(!gsm_live_peer_service_remote_ringing(&peer, 44u));
    assert(emit_held_alerting_calls == 2u);
    alerting_release_in_flight_result = 1;
    assert(gsm_live_peer_service_remote_ringing(&peer, 44u));
    assert(emit_held_alerting_calls == 2u);
}

/* Internet-leg remote hangup releases the radio leg on uplink: the
 * intake's link_clear_remote routes a wire CLEAR into the adapter's
 * network-clear entry on the event's fn. */
static void test_link_remote_clear_releases_radio(void)
{
    GsmLivePeer peer;
    CobbaRfP1Event ul;

    make_peer(&peer);
    start_network_clear_calls = 0u;
    start_network_clear_result = 1;
    action_radio->acquisition.rpf = 0;
    action_bts->clock.qs = 0u;
    *action_bts_phase_qs = 0u;
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer.mo_call.link_clear_remote = 0u;
    peer.mo_call.link_clear_local = 0u;

    memset(&ul, 0, sizeof ul);
    ul.type = COBBA_RF_P1_UL_BLOCK;
    ul.block_fn = 55u;

    /* No remote clear: nothing to release. */
    ul.sequence = peer.p1_sequence + 1u;
    assert(gsm_live_peer_service_p1(&peer, &ul) == 0);
    assert(start_network_clear_calls == 0u);

    /* Internet CLEAR observed: the event alone releases nothing — the
     * execution owner applies it, anchored on the live BTS clock. */
    peer.mo_call.link_clear_remote = 1u;
    ul.sequence = peer.p1_sequence + 1u;
    assert(gsm_live_peer_service_p1(&peer, &ul) == 0);
    assert(start_network_clear_calls == 0u);

    /* Start the clock: anchor = (qs + phase) / rpf = 275000 / 5000. */
    action_radio->acquisition.rpf = 5000;
    action_bts->clock.qs = 275000u;
    *action_bts_phase_qs = 0u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(start_network_clear_calls == 1u);
    assert(start_network_clear_fn == 55u);

    /* Locally-initiated release does not re-trigger. */
    peer.mo_call.link_clear_local = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(start_network_clear_calls == 1u);

    /* A stopped clock carries no anchor: the clear waits. */
    peer.mo_call.link_clear_local = 0u;
    action_radio->acquisition.rpf = 0;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(start_network_clear_calls == 1u);

    /* Scrub the clock and the marker for later tests. */
    action_bts->clock.qs = 0u;
    *action_bts_phase_qs = 0u;
    peer.mo_call.link_clear_remote = 0u;
    peer.mo_call.link_clear_local = 0u;
}

/* Internet-leg echo releases the MANUAL holds at the execution owner:
 * the intake records what the relay echoed, observation callbacks apply
 * nothing, and the owner's poll anchors the withheld ALERTING/CONNECT
 * on the live BTS clock. */
static void test_link_echo_releases_hold(void)
{
    GsmLivePeer peer;
    CobbaRfP1Event ul;
    unsigned hold_sets;

    make_peer(&peer);
    emit_held_connect_calls = 0u;
    emit_held_connect_result = 1;
    connect_release_in_flight_result = 0;
    emit_held_alerting_calls = 0u;
    emit_held_alerting_result = 1;
    alerting_release_in_flight_result = 0;
    action_radio->acquisition.rpf = 0;
    action_bts->clock.qs = 0u;
    *action_bts_phase_qs = 0u;
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer.service_ops.answer_policy = GSM_LINK_ANSWER_MANUAL;
    peer.mo_call.call.answer_hold = 1u;
    hold_sets = answer_hold_sets;

    memset(&ul, 0, sizeof ul);
    ul.type = COBBA_RF_P1_UL_BLOCK;
    ul.block_fn = 77u;

    /* No echo: the holds stay set, nothing airs. */
    ul.sequence = peer.p1_sequence + 1u;
    assert(gsm_live_peer_service_p1(&peer, &ul) == 0);
    assert(emit_held_alerting_calls == 0u);
    assert(emit_held_connect_calls == 0u);

    /* Ringing echo: the event applies nothing — the clock is stopped. */
    peer.link_mo_echo_bits = GSM_LINK_NOTIFY_ALERTING;
    ul.sequence = peer.p1_sequence + 1u;
    assert(gsm_live_peer_service_p1(&peer, &ul) == 0);
    assert(emit_held_alerting_calls == 0u);
    assert(emit_held_connect_calls == 0u);

    /* Start the clock: anchor = (qs + phase) / rpf = 385000 / 5000. */
    action_radio->acquisition.rpf = 5000;
    action_bts->clock.qs = 385000u;
    *action_bts_phase_qs = 0u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(emit_held_alerting_calls == 1u);
    assert(emit_held_alerting_fn == 77u);
    assert(emit_held_connect_calls == 0u);
    assert(answer_hold_sets == hold_sets);

    /* Connected echo releases CONNECT (ringing implied). */
    peer.link_mo_echo_bits |= GSM_LINK_NOTIFY_CONNECTED;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(emit_held_connect_calls == 1u);
    assert(emit_held_connect_fn == 77u);
    assert(answer_hold_sets == hold_sets + 1u);
    assert(answer_hold_last == 0);

    /* A stopped clock carries no anchor: further echoes wait. */
    action_radio->acquisition.rpf = 0;
    peer.link_mo_echo_bits = GSM_LINK_NOTIFY_ALERTING;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(emit_held_connect_calls == 1u);
    assert(emit_held_alerting_calls == 1u);

    /* Scrub the clock and the echo for later tests. */
    action_bts->clock.qs = 0u;
    *action_bts_phase_qs = 0u;
    peer.link_mo_echo_bits = 0u;
}

/* The intake records relay echoes per leg: an MO-leg CALL_STATUS sets
 * the echo bits and marks the MO leg link-owned (a radio MO leg never
 * carries relay progress).  The owner then owns release of a locally
 * ending leg. */
static void test_link_status_echo_marks_mo_leg_owned(void)
{
    GsmLivePeer peer;
    GsmLinkCtrlRecord rec;

    make_peer(&peer);
    assert(gsm_live_peer_link_bind(&peer, 1));
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    assert(peer.link_mo_link_owned == 0u);
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_STATUS;
    rec.payload[0] = (uint8_t)GSM_LINK_NOTIFY_ALERTING;
    rec.payload[1] = 0u;
    rec.payload_len = 2u;
    assert(gsm_link_ctrl_deliver(&peer.link_endpoint, &rec));
    /* The intake drains at the poll boundary (the caller owns the
     * drain; poll applies what the intake recorded). */
    gsm_live_peer_link_drain(&peer);
    assert(peer.link_mo_echo_bits & GSM_LINK_NOTIFY_ALERTING);
    assert(peer.link_mo_link_owned == 1u);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.link_mo_link_owned == 1u);
    /* An MT-leg echo must not mark the MO leg. */
    peer.link_mo_link_owned = 0u;
    peer.link_mo_echo_bits = 0u;
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_STATUS;
    rec.payload[0] = (uint8_t)GSM_LINK_NOTIFY_ALERTING;
    rec.payload[1] = 1u;
    rec.payload_len = 2u;
    assert(gsm_link_ctrl_deliver(&peer.link_endpoint, &rec));
    gsm_live_peer_link_drain(&peer);
    assert(peer.link_mo_link_owned == 0u);
    assert(peer.link_mt_echo_bits & GSM_LINK_NOTIFY_ALERTING);
    assert(gsm_live_peer_link_unbind(&peer));
}

static void test_mt_sms_action(void)
{
    GsmLivePeer peer;
    GuiCosimAction action;
    GsmLivePeerStatus status;

    make_peer(&peer);
    memset(&captured_mt_sms, 0, sizeof captured_mt_sms);
    memset(captured_mt_text, 0, sizeof captured_mt_text);
    captured_mt_text_len = 0u;
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_SMS_SEND;
    memcpy(action.sms_sender, "+61411111111", sizeof "+61411111111");
    action.sms_text[0] = 'A';
    action.sms_text[1] = 'B';
    action.sms_text[2] = (char)0xc3;
    action.sms_text_len = 3u;

    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    gsm_live_peer_status(&peer, &status);
    assert(status.state == GSM_LIVE_PEER_MT_SMS);
    assert(status.request_pending);
    assert(status.payload_valid);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_QUEUED);
    assert(strcmp(status.sms_sender, "+61411111111") == 0);
    assert(captured_mt_sms.originator.digits != NULL);
    assert(strcmp(captured_mt_sms.originator.digits, "+61411111111") == 0);
    assert(captured_mt_text_len == 3u);
    assert(captured_mt_text[0] == 'A');
    assert(captured_mt_text[1] == 'B');
    assert(captured_mt_text[2] == 0x43u);

    peer.mt_sms.page_seen = 1u;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_ON_AIR);
    peer.mt_sms.paging_response_seen = 1u;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE);
    peer.mt_sms.state = GSM_MT_SMS_ADAPTER_FAILED;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_FAILED);
}

static void test_mt_call_retry_after_rf_teardown(void)
{
    GsmLivePeer peer;
    GuiCosimAction action;

    make_peer(&peer);
    assert(peer.ports.bts_on);
    *peer.ports.bts_on = 1;
    memset(action_bts, 0, sizeof *action_bts);
    memset(action_radio, 0, sizeof *action_radio);
    memset(&fake_contract, 0, sizeof fake_contract);
    memset(&fake_native, 0, sizeof fake_native);
    retry_page_calls = 0u;
    action_bts->frozen = 1u;
    action_bts->cfg.bsic = 5u;

    /* The request starts while the real receiver/native tuple is occupied. */
    action_bts->assignment_generation = 41u;
    action_radio->rx_assignment.valid = 1u;
    action_radio->rx_assignment.generation = 41u;
    action_radio->native_channel.valid = 1u;
    action_radio->native_channel.generation = 51u;
    fake_native.valid = 1u;
    fake_native.generation = 51u;
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, "+61412345678",
           sizeof "+61412345678");
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(peer.mt_call_retry_armed);

    /* A later BTS generation transition retires the network assignment.
     * Leaving that assignment valid must continue to wait. */
    peer.mt_call.call.stage = GSM_CALL_RACH_IA;
    peer.mt_call.mt_call.state = GSM_MT_CALL_READY;
    fake_contract.rx_enabled = 0u;
    fake_contract.detector_synced = 0u;
    fake_contract.fcch_reference_valid = 0u;
    action_radio->acquisition.xcch_on = 0;
    action_radio->ccch_ready = 0;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(retry_page_calls == 0u);
    action_bts->assignment_generation = 42u;
    action_radio->rx_assignment.valid = 0u;
    /* Retry must not inspect or clear the handset's retained tune, RX arm,
     * or diagnostic contract. An outstanding network block still fences it. */
    action_bts->page.pending = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(retry_page_calls == 0u);
    action_bts->page.pending = 0u;
    action_bts->frozen = 0u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(retry_page_calls == 0u);
    action_bts->frozen = 1u;
    *peer.ports.bts_on = 0;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(retry_page_calls == 0u);
    *peer.ports.bts_on = 1;
    assert(gsm_live_peer_poll(&peer, 1u) == 1);
    assert(retry_page_calls == 1u && peer.mt_call_page_retry_count == 1u);
    assert(action_radio->native_channel.valid &&
           !action_radio->acquisition.xcch_on && !action_radio->ccch_ready &&
           !fake_contract.rx_enabled);
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(retry_page_calls == 1u);
}

static void test_mt_sms_retry_after_rf_teardown(void)
{
    GsmLivePeer peer;
    GuiCosimAction action;
    CobbaRfP1Event rach;
    GsmMtSms sms_before;
    uint8_t text_before[sizeof captured_mt_text];
    size_t text_len_before;

    make_peer(&peer);
    assert(peer.ports.bts_on);
    *peer.ports.bts_on = 1;
    memset(action_bts, 0, sizeof *action_bts);
    memset(action_radio, 0, sizeof *action_radio);
    memset(&fake_contract, 0, sizeof fake_contract);
    memset(&fake_native, 0, sizeof fake_native);
    mt_sms_retry_page_calls = 0u;
    mt_sms_rach_events = 0u;
    action_bts->frozen = 1u;
    action_bts->cfg.bsic = 5u;

    /* The SMS request starts while a dedicated assignment/native tuple is
     * still live; its later teardown is therefore eligible for one retry. */
    action_bts->assignment_generation = 41u;
    action_radio->rx_assignment.valid = 1u;
    action_radio->rx_assignment.generation = 41u;
    action_radio->native_channel.valid = 1u;
    action_radio->native_channel.generation = 51u;
    fake_native.valid = 1u;
    fake_native.generation = 51u;
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_SMS_SEND;
    memcpy(action.sms_sender, "+61411111111", sizeof "+61411111111");
    memcpy(action.sms_text, "ABC", 3u);
    action.sms_text_len = 3u;
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(peer.mt_sms.page_retry_armed &&
           peer.mt_sms.page_retry_assignment_generation_floor == 41u &&
           peer.mt_sms.page_retry_native_generation_floor == 0u);

    /* Model the first page as delivered without a handset RACH. */
    peer.mt_sms.page_seen = 1u;
    peer.mt_sms.state = GSM_MT_SMS_ADAPTER_WAIT_RACH;
    peer.mt_sms.pending.pending = 0u;
    peer.mt_sms.native_pending = 0u;
    text_len_before = captured_mt_text_len;
    memcpy(text_before, captured_mt_text, sizeof text_before);
    sms_before = peer.mt_sms.sms;

    /* A live network assignment still fences the retry. */
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mt_sms_retry_page_calls == 0u);
    action_bts->assignment_generation = 42u;
    action_radio->rx_assignment.valid = 0u;
    action_bts->release.air_pending = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mt_sms_retry_page_calls == 0u);
    action_bts->release.air_pending = 0u;
    *peer.ports.bts_on = 0;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mt_sms_retry_page_calls == 0u);
    *peer.ports.bts_on = 1;
    assert(gsm_live_peer_poll(&peer, 1u) == 1);
    assert(mt_sms_retry_page_calls == 1u &&
           peer.mt_sms.page_retry_count == 1u);
    assert(action_radio->native_channel.valid &&
           !action_radio->acquisition.xcch_on && !action_radio->ccch_ready &&
           !fake_contract.rx_enabled);
    assert(captured_mt_text_len == text_len_before &&
           !memcmp(captured_mt_text, text_before, sizeof text_before));
    assert(!memcmp(&peer.mt_sms.sms, &sms_before, sizeof sms_before));

    /* A real decoded RACH moves the SMS transaction forward and permanently
     * closes the pre-RACH retry window. */
    memset(&rach, 0, sizeof rach);
    rach.sequence = peer.p1_sequence + 1u;
    rach.type = COBBA_RF_P1_PAGE;
    rach.valid = 1u;
    assert(gsm_live_peer_service_p1(&peer, &rach) == 1);
    assert(peer.mt_sms.page_seen &&
           peer.mt_sms.state == GSM_MT_SMS_ADAPTER_WAIT_RACH);
    rach.sequence = peer.p1_sequence + 1u;
    rach.type = COBBA_RF_P1_RACH;
    rach.valid = 1u;
    rach.decoded = 1u;
    assert(gsm_live_peer_service_p1(&peer, &rach) == 1);
    assert(mt_sms_rach_events == 1u && peer.mt_sms.rach_seen &&
           peer.mt_sms.state == GSM_MT_SMS_ADAPTER_WAIT_AGCH);
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mt_sms_retry_page_calls == 1u);
}

static void test_mt_sms_loopback_retry_after_handoff(void)
{
    GsmLivePeer peer;

    make_peer(&peer);
    assert(peer.ports.bts_on);
    *peer.ports.bts_on = 1;
    memset(action_bts, 0, sizeof *action_bts);
    memset(action_radio, 0, sizeof *action_radio);
    memset(&fake_contract, 0, sizeof fake_contract);
    memset(&fake_native, 0, sizeof fake_native);
    mt_sms_retry_page_calls = 0u;
    action_bts->frozen = 1u;
    action_bts->cfg.bsic = 5u;

    /* The MO tuple is the only provenance for the handoff: current RF state
     * is already idle when the loopback MT adapter is created. */
    action_bts->assignment_generation = 42u;
    action_radio->native_channel.generation = 52u;
    peer.mo_sms.assignment_generation = 41u;
    peer.mo_sms.native_config_epoch = 51u;
    peer.state = GSM_LIVE_PEER_MO_SMS_LOOPBACK;
    peer.mt_sms.started = 1u;
    peer.mt_sms.page_seen = 1u;
    peer.mt_sms.state = GSM_MT_SMS_ADAPTER_WAIT_RACH;

    fake_native.generation = 52u;
    gsm_live_peer_prepare_mt_sms_loopback_retry(&peer);
    assert(peer.mt_sms.page_retry_armed &&
           peer.mt_sms.page_retry_assignment_generation_floor == 41u &&
           peer.mt_sms.page_retry_native_generation_floor == 0u);

    assert(gsm_live_peer_poll(&peer, 1u) == 1);
    assert(mt_sms_retry_page_calls == 1u &&
           peer.mt_sms.page_retry_count == 1u &&
           peer.mt_sms.state == GSM_MT_SMS_ADAPTER_WAIT_PAGE);
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(mt_sms_retry_page_calls == 1u);
}

static void test_mo_poll_advances_delivered_assignment(void)
{
    GsmLivePeer peer;

    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer.mo_call.call.state = GSM_MO_CALL_WAIT_ALERTING_DWELL;
    peer.mo_call.alerting_delivered = 1u;
    peer.mo_call.assignment_result_pending = 1u;
    peer.mo_call.pending.pending = 0u;
    mo_tick_calls = 0u;

    /* No P1 event is supplied here: the assignment ledger completed between
     * observer records, so poll must advance the adapter from physical state. */
    assert(gsm_live_peer_poll(&peer, 1u) == 1);
    assert(mo_tick_calls == 1u && peer.mo_call.assignment_delivered &&
           !peer.mo_call.assignment_result_pending &&
           peer.mo_call.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);
}

static void test_mo_ready_after_protocol_release(void)
{
    GsmLivePeer peer;

    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer.mo_call.assignment_generation = 41u;
    peer.mo_call.config_epoch = 7u;
    peer.mo_call.native_config_epoch = 51u;
    peer.mo_call.last_tx_source_sequence = 9u;

    /* An adapter still waiting for physical UA delivery owns the call. */
    peer.mo_call.call.state = GSM_MO_CALL_WAIT_UA_DELIVERY;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(peer.state == GSM_LIVE_PEER_MO_CALL);

    /* RELEASED is the adapter's physical completion boundary. It may come
     * from a FACCH UA or the link's quiet-release path; neither requires a
     * separate SDCCH DISC record or a private DSP observation. */
    peer.mo_call.call.state = GSM_MO_CALL_RELEASED;
    assert(gsm_live_peer_poll(&peer, 1u) == 1);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(peer.mo_owner == GSM_LIVE_PEER_MO_NONE && peer.mo_call.armed);
    assert(peer.assignment_floor == 41u && peer.config_epoch_floor == 7u &&
           peer.source_floor == 9u && peer.native_config_epoch_floor == 51u);
}

static void test_mo_release_waits_for_pending_work_and_fresh_tuple(void)
{
    GsmLivePeer peer;

    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer.mo_call.call.state = GSM_MO_CALL_RELEASED;
    peer.mo_call.assignment_generation = 41u;
    peer.mo_call.config_epoch = 7u;
    peer.mo_call.last_tx_source_sequence = 9u;
    peer.mo_call.pending.pending = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(peer.state == GSM_LIVE_PEER_MO_CALL);
    peer.mo_call.pending.pending = 0u;
    peer.mo_call.retry_valid = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    peer.mo_call.retry_valid = 0u;

    /* A released adapter cannot retire a reused assignment or another cell's
     * transaction. The native epoch deliberately remains unobserved (zero). */
    peer.assignment_floor = 41u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(peer.state == GSM_LIVE_PEER_MO_CALL);
    peer.assignment_floor = 40u;
    peer.config_epoch_floor = 8u;
    assert(gsm_live_peer_poll(&peer, 1u) == 0);
    assert(peer.state == GSM_LIVE_PEER_MO_CALL);
    peer.config_epoch_floor = 7u;
    assert(gsm_live_peer_poll(&peer, 1u) == 1);
    assert(peer.state == GSM_LIVE_PEER_READY);
    assert(peer.assignment_floor == 41u && peer.source_floor == 9u &&
           peer.native_config_epoch_floor == 0u);
}

static void test_snapshot_rejects_pending_mo_prelude(void)
{
    static CosimConsole console;
    GsmLivePeer peer;
    char reason[128];

    memset(&console, 0, sizeof console);
    make_peer(&peer);
    assert(!cosim_console_snapshot_busy(&console, &peer, reason,
                                        sizeof reason));
    peer.mo_prelude_count = 1u;
    assert(cosim_console_snapshot_busy(&console, &peer, reason,
                                       sizeof reason));
    assert(strcmp(reason, "pending MO prelude evidence") == 0);
    peer.mo_prelude_count = 0u;
    assert(!cosim_console_snapshot_busy(&console, &peer, reason,
                                        sizeof reason));
}

static void test_script_number_validation(void)
{
    GsmLivePeerScript script;
    char path[128];

    write_script_fixture("0 mt-call *61412345678\n", path, sizeof path);
    assert(!gsm_live_peer_script_load(&script, path));
    unlink(path);
    write_script_fixture("0 mt-sms +61412345678 hello\n", path, sizeof path);
    assert(gsm_live_peer_script_load(&script, path));
    assert(script.count == 1u);
    assert(strcmp(script.actions[0].number, "+61412345678") == 0);
    unlink(path);
    write_script_fixture("0 mt-call +\n", path, sizeof path);
    assert(!gsm_live_peer_script_load(&script, path));
    unlink(path);
}

static void test_script_matches_gui_call_admission(void)
{
    GsmLivePeer peer;
    GsmLivePeerScript script = {0};
    GuiCosimAction action = {0};

    make_peer(&peer);
    memset(&fake_contract, 0, sizeof fake_contract);
    memset(&action_bts->lu_accept, 0, sizeof action_bts->lu_accept);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    strcpy(action.called_number, "+61412345678");
    assert(gsm_live_peer_apply_gui_action(&peer, &action));
    assert(peer.state == GSM_LIVE_PEER_MT_CALL && peer.mt_call.provisioned);

    make_peer(&peer);
    script.count = 1u;
    script.actions[0].kind = GSM_LIVE_PEER_SCRIPT_MT_CALL;
    script.actions[0].cycle = 10u;
    strcpy(script.actions[0].number, action.called_number);
    gsm_live_peer_script_service(&script, &peer, 9u);
    assert(script.next == 0u && peer.state == GSM_LIVE_PEER_READY);
    gsm_live_peer_script_service(&script, &peer, 10u);
    assert(script.next == 1u && peer.state == GSM_LIVE_PEER_MT_CALL);
    assert(peer.mt_call.provisioned);
    assert(strcmp(peer.caller_number, action.called_number) == 0);
}

static int script_tpdu_expected;

static void test_script_mt_sms_tpdu(void)
{
    GsmLivePeer peer;
    GsmLivePeerScript script;
    char path[128];

    write_script_fixture("10 mt-sms-tpdu 4z\n", path, sizeof path);
    assert(!gsm_live_peer_script_load(&script, path));
    unlink(path);
    write_script_fixture("10 mt-sms-tpdu 4400\n", path, sizeof path);
    assert(!gsm_live_peer_script_load(&script, path));
    unlink(path);
    write_script_fixture(
        "10 mt-sms-tpdu 440491214300045280212130000008060504c34fc00242\n",
        path, sizeof path);
    assert(gsm_live_peer_script_load(&script, path));
    unlink(path);

    make_peer(&peer);
    script_tpdu_expected = 1;
    gsm_live_peer_script_service(&script, &peer, 9u);
    assert(script.next == 0u && script_tpdu_expected);
    gsm_live_peer_script_service(&script, &peer, 10u);
    assert(script.next == 0u && script_tpdu_expected);
    *peer.ports.bts_on = 1;
    action_bts->epoch = 1u;
    action_bts->lu_accept.cfg_epoch = 1u;
    action_bts->lu_accept.delivered = 1u;
    action_bts->lu_accept.history_valid = 1u;
    action_bts->lu_accept.seq = 1u;
    action_bts->lu_accept.source_seq = 1u;
    gsm_live_peer_script_service(&script, &peer, 11u);
    assert(script.next == 1u && !script_tpdu_expected);
}

static void test_script_rejection_is_retained(void)
{
    GsmLivePeer peer;
    GsmLivePeerScript script;

    make_peer(&peer);
    memset(&fake_contract, 0, sizeof fake_contract);
    fake_contract.bts_timeline = 1u;
    fake_contract.bts_locked = 1u;
    fake_contract.bts_cfg_frozen = 1u;
    fake_contract.serving_bsic_valid = 1u;
    action_bts->lu_accept.delivered = 1u;
    action_bts->lu_accept.history_valid = 1u;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    memset(&script, 0, sizeof script);
    script.count = 1u;
    script.actions[0].kind = GSM_LIVE_PEER_SCRIPT_MT_CALL;
    script.actions[0].cycle = 0u;
    strcpy(script.actions[0].number, "+61412345678");
    gsm_live_peer_script_service(&script, &peer, 0u);
    assert(script.next == 0u);
    assert(script.rejection_reported);
    assert(gsm_live_peer_script_busy(&script));
    gsm_live_peer_script_service(&script, &peer, 1u);
    assert(script.next == 0u);
}

/* Incoming speech starts at the delivered network CONNECT ACK, without
 * waiting for private codec/DSP observations. Its own traffic TSC is used. */
static void test_mt_call_audio_lifecycle(void)
{
    GsmLivePeer peer;
    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MT_CALL;
    peer.mt_call.assigned = 1u;
    peer.mt_call.channel_type = 1u;
    peer.mt_call.tsc = 5u;
    peer.mo_call.tsc = 2u;
    peer.mt_call.call.stage = GSM_CALL_ACCEPT_WAIT;
    peer.mt_call.mt_call.state = GSM_MT_CALL_COMPLETE;
    peer.mt_call.connect_ack.pending = 1u;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(!peer.audio_connected && !audio_enable_calls);

    peer.mt_call.connect_ack.pending = 0u;
    peer.mt_call.sacch_stream_on = 1u;
    peer.mt_call.call.stage = GSM_CALL_CONNECT;
    assert(!peer.mt_call.codec_voice_armed);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(peer.audio_connected && audio_last_connected);
    assert(audio_enable_calls == 1u && audio_last_tsc == 5u);
    assert(audio_last_mode == GSM_LIVE_PEER_AUDIO_FISH);
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(audio_enable_calls == 1u);
    assert(gsm_live_peer_set_audio_mode(&peer, GSM_LIVE_PEER_AUDIO_ECHO));
    assert(audio_last_mode == GSM_LIVE_PEER_AUDIO_ECHO);
    assert(gsm_live_peer_set_audio_mode(&peer, GSM_LIVE_PEER_AUDIO_FISH));
    assert(audio_last_mode == GSM_LIVE_PEER_AUDIO_FISH);
    assert(audio_enable_calls == 3u && audio_last_tsc == 5u);

    peer.mt_call.call.stage = GSM_CALL_RELEASE;
    peer.mt_call.mt_call.state = GSM_MT_CALL_WAIT_RELEASE_COMPLETE;
    assert(gsm_live_peer_poll(&peer, 1u) >= 0);
    assert(!peer.audio_connected && !audio_last_connected);
    assert(audio_disable_calls == 2u); /* initial bind, then release */
}

static void test_active_call_progress(void)
{
    GsmLivePeer peer;
    GsmLivePeerStatus status;
    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MO_CALL;
    peer.mo_owner = GSM_LIVE_PEER_MO_CALL_OWNER;
    peer.mo_call.call.state = GSM_MO_CALL_ACTIVE;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_ACTIVE);
    assert(strcmp(status.progress_name, "active") == 0);
    peer.mo_owner = 0;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress != GSM_LIVE_PEER_PROGRESS_ACTIVE);
    peer.state = GSM_LIVE_PEER_MT_CALL;
    peer.mt_call.call.stage = GSM_CALL_TCH;
    peer.mt_call.mt_call.state = GSM_MT_CALL_COMPLETE;
    peer.mt_call.connect_ack.pending = 1;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress != GSM_LIVE_PEER_PROGRESS_ACTIVE);
    peer.mt_call.connect_ack.pending = 0;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress == GSM_LIVE_PEER_PROGRESS_ACTIVE);
    peer.mt_call.call.stage = GSM_CALL_RELEASE;
    gsm_live_peer_status(&peer, &status);
    assert(status.progress != GSM_LIVE_PEER_PROGRESS_ACTIVE);
}

static void test_native_epoch_not_gating_accept(void)
{
    GsmLivePeer peer;
    GsmLivePeerStatus status;
    NativeD2mReport r;

    /* W1: handset-private op02 epoch must not gate coordinator acceptance.
     * A stale-but-nonzero native epoch and an epoch-zero report are both
     * accepted when the BTS tuple is current; staleness stays enforced by
     * assignment/config floors, the report sequence, and adapter exact-match.
     * Pre-fix, the stale case rejected with REASON_NATIVE_EPOCH. */
    make_peer(&peer);
    peer.state = GSM_LIVE_PEER_MT_CALL;
    peer.assignment_floor = 41u;
    peer.config_epoch_floor = 7u;
    peer.native_config_epoch_floor = 51u;
    peer.native_sequence = 100u;

    memset(&r, 0, sizeof r);
    r.sequence = 101u;
    r.assignment_generation = 42u; r.assignment_valid = 1u;
    r.config_epoch = 7u; r.config_valid = 1u;
    r.native_config_epoch = 5u; r.native_config_valid = 1u;
    r.arfcn = 1u; r.arfcn_valid = 1u;
    r.bsic = 5u; r.bsic_valid = 1u;
    r.channel_type = 1u; r.channel_type_valid = 1u;
    r.tn = 1u; r.tn_valid = 1u;
    r.subslot = 0u; r.subslot_valid = 1u;
    r.tsc = 5u; r.tsc_valid = 1u;
    (void)gsm_live_peer_service_native(&peer, &r);
    assert(peer.native_sequence == 101u);
    gsm_live_peer_status(&peer, &status);
    assert(status.reason != GSM_LIVE_PEER_REASON_NATIVE_EPOCH);

    memset(&r, 0, sizeof r);
    r.sequence = 102u;
    r.assignment_generation = 42u; r.assignment_valid = 1u;
    r.config_epoch = 7u; r.config_valid = 1u;
    r.native_config_epoch = 0u; r.native_config_valid = 0u;
    r.arfcn = 1u; r.arfcn_valid = 1u;
    r.bsic = 5u; r.bsic_valid = 1u;
    r.channel_type = 1u; r.channel_type_valid = 1u;
    r.tn = 1u; r.tn_valid = 1u;
    r.subslot = 0u; r.subslot_valid = 1u;
    r.tsc = 5u; r.tsc_valid = 1u;
    (void)gsm_live_peer_service_native(&peer, &r);
    assert(peer.native_sequence == 102u);
    gsm_live_peer_status(&peer, &status);
    assert(status.reason != GSM_LIVE_PEER_REASON_NATIVE_EPOCH);
}

#include "test_cosim_live_peer_audio.h"

int main(void)
{
    test_bts_busy_quiet_poll(0);
    test_bts_busy_quiet_poll(1);
    test_mo_busy_speech_poll(0);
    test_mo_busy_speech_poll(1);
    test_native_epoch_not_gating_accept();
    test_active_call_progress();
    test_script_matches_gui_call_admission();
    test_mt_call_audio_lifecycle();
    test_mt_call_action();
    test_mt_call_clear_routed_to_service();
    test_service_notifies_follow_observed_progress();
    test_mo_completion_preserves_attribution();
    test_pre_alerting_mt_failure_notifies();
    test_service_remote_answer_routing();
    test_service_remote_ringing_routing();
    test_link_echo_releases_hold();
    test_link_status_echo_marks_mo_leg_owned();
    test_link_remote_clear_releases_radio();
    test_notify_backpressure_preserves_and_retries();
    test_terminal_survives_next_call();
    test_two_pending_terminals_then_defer();
    test_notify_records_carry_progress();
    test_consecutive_calls_rearm_edges();
    test_mt_sms_action();
    test_mt_call_retry_after_rf_teardown();
    test_mt_sms_retry_after_rf_teardown();
    test_mt_sms_loopback_retry_after_handoff();
    test_mo_poll_advances_delivered_assignment();
    test_mo_ready_after_protocol_release();
    test_mo_release_waits_for_pending_work_and_fresh_tuple();
    test_snapshot_rejects_pending_mo_prelude();
    test_script_number_validation();
    test_script_mt_sms_tpdu();
    {
        GsmLivePeer peer = { 0 };
        GuiCosimAction action = { .code = GUI_COSIM_ACTION_SEND_SERVICE_SETTINGS };
        script_tpdu_expected = 2;
        assert(gsm_live_peer_apply_gui_action(&peer, &action));
        assert(!script_tpdu_expected);
    }
    test_script_rejection_is_retained();
    puts("cosim live-peer action bridge tests: ok");
    return 0;
}

/* Verify the script passes the original binary TPDU to the radio owner. */
int gsm_live_peer_request_mt_sms_tpdu(GsmLivePeer *peer,
    const GsmMtSmsConfig *cfg, const uint8_t *tpdu, size_t length)
{
    static const uint8_t raw[] = {
        0x44, 0x04, 0x91, 0x21, 0x43, 0x00, 0x04,
        0x52, 0x80, 0x21, 0x21, 0x30, 0x00, 0x00,
        0x08, 0x06, 0x05, 0x04, 0xc3, 0x4f, 0xc0, 0x02, 0x42
    };
    assert(script_tpdu_expected);
    assert(cfg->smsc.digits == peer->smsc);
    if (script_tpdu_expected == 2) {
        GsmSmsDeliver sms;
        static const uint8_t port_udh[] = { 0x06, 0x05, 0x04, 0xc3, 0x4f, 0xc0, 0x02 };
        static const uint8_t name_tail[] = { 'R', 'e', 't', 'r', 0, 1, 1, 1 };
        assert(gsm_sms_deliver_decode(tpdu, length, &sms) == GSM_SMS_OK);
        assert(sms.dcs == 0x04 && sms.ud_len == 133);
        assert(sms.udh_len == sizeof port_udh && !memcmp(sms.udh, port_udh, sizeof port_udh));
        assert(!memcmp(sms.ud + sms.ud_len - sizeof name_tail, name_tail, sizeof name_tail));
    } else {
        assert(length == sizeof raw && !memcmp(tpdu, raw, sizeof raw));
    }
    script_tpdu_expected = 0;
    return 1;
}
int gsm_mt_sms_handset_acked(const GsmMtSms *sms)
{ (void)sms; return 0; }
int gsm_mt_sms_handset_error(const GsmMtSms *sms, uint8_t *cause)
{ (void)sms; (void)cause; return 0; }
