/* In-browser radio peer and DSP selection. */
#include "web/cosim.h"
#ifdef DCT3_WEB_COSIM
#include "harness/scenarios/gsm_live_peer_machine.h"
#include "harness/scenarios/gsm_live_peer_sms.h"
#include "harness/p1_stream.h"
#include "harness/dsp_machine_init.h"
#include "harness/dsp_image_request.h"
#include "machine/dsp_cold_boot.h"
#include "machine/dsp_domain.h"
#include "gsm/radio/clocks.h"
#include "host/audio.h"
#include "host/tch_audio_fixture.h"
#include "hw/sim/sim.h"
#ifdef DCT3_WEB_HLE
#include "gsm/radio/gsm_radio_tch_audio.h"
#endif
#include <emscripten.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

void web_cosim_set_serial(const uint8_t *serial) {
    /* The ROM reads its serial from COBBA on first port access. Install the
     * identity of the final flash/EEPROM image before the first instruction. */
    if (serial) {
        uint16_t reg5, reg6;
        char value[8];
        rom6_cobba_regs(serial, &reg5, &reg6);
        snprintf(value, sizeof value, "0x%X", reg5);
        setenv("DSP54_COBBA_REG5", value, 1);
        snprintf(value, sizeof value, "0x%X", reg6);
        setenv("DSP54_COBBA_REG6", value, 1);
    } else {
        unsetenv("DSP54_COBBA_REG5");
        unsetenv("DSP54_COBBA_REG6");
    }
}

Dsp54ImageResolveError web_radio_machine_init(Dct3Machine *machine,
                                              const ModelProfile *profile) {
#ifdef DCT3_WEB_HLE
    if (setenv("HLE_COLD_BOOT", "1", 1))
        return DSP54_IMAGE_RESOLVE_INVALID_BINDING;
#endif
    const char *cold_boot = getenv("HLE_COLD_BOOT");
    web_cosim_set_serial(NULL);
    if (cold_boot && strcmp(cold_boot, "1") == 0) {
        /* HLE v2 uses the physical RF path from its first receive event. */
        if (unsetenv("DSP54_COSIM") || setenv("DSP54_RFMODEL", "1", 1) ||
            setenv("DSP54_RF_BTS", "1", 1))
            return DSP54_IMAGE_RESOLVE_INVALID_BINDING;
        Dsp54ImageRequest request;
        dsp54_image_request_from_env(profile, &request);
        const int modeled = dsp54_image_request_profile_only(&request);
        Dsp54ImageResolveError error = machine_init_with_image_request(
            machine, profile, modeled ? NULL : &request);
        if (error != DSP54_IMAGE_RESOLVE_OK)
            return error;
        int attached = modeled ? machine_attach_profile_dsp_cold_boot(machine)
                               : machine_attach_selected_dsp_cold_boot(machine);
        return attached == 0
            ? DSP54_IMAGE_RESOLVE_OK : DSP54_IMAGE_RESOLVE_UNSUPPORTED;
    }
    setenv("DSP54_COSIM", "1", 1);
#ifdef __EMSCRIPTEN_PTHREADS__
    setenv("DSP54_EXEC", "threaded", 0);
    setenv("DSP54_THREAD_SCHED", "parallel", 0);
    setenv("DSP54_THREAD_WINDOW", "64", 0);
#endif
    return dsp54_machine_init_from_env(machine, profile);
}

static GsmLivePeer g_web_peer;
static const Mad2 *web_handset;

/* The browser mounts its saved card after creating the peer. Address a new
 * transaction to that card and keep the same target through any retries. */
static int web_paging_target(char imsi[GSM_LIVE_PEER_IMSI_MAX + 1])
{
    if (!web_handset || !g_web_peer.initialized)
        return 0;
    char current[16];
    mad2_sim_current_imsi(web_handset, current);
    return tch_audio_fixture_live_peer_imsi(current, imsi, GSM_LIVE_PEER_IMSI_MAX + 1);
}

enum { WEB_SMS_QUEUE_CAP = 7, WEB_SMS_PORT_OCTETS = 7, WEB_SMS_CONCAT_OCTETS = 5 };

typedef struct WebSmsPart {
    char imsi[GSM_LIVE_PEER_IMSI_MAX + 1];
    size_t length;
    uint8_t bytes[GSM_SMS_MAX_TPDU_BYTES];
} WebSmsPart;

static struct {
    WebSmsPart parts[WEB_SMS_QUEUE_CAP];
    unsigned head, count;
    uint8_t concat_reference, rp_reference;
} g_web_sms;

#ifdef DCT3_WEB_HLE
/* The single-threaded peer borrows one clip for one call. The browser
 * may finish a download after a release or reboot. Use a fresh token
 * for each outbound voice SETUP, including redials of the same number. */
static uint8_t *call_clip;
static unsigned next_mo_id, mo_id;

static void release_call_clip(GsmLivePeer *peer)
{
    if (call_clip && gsm_radio_tch_audio_set_fish_source(peer->ports.radio,
                                                         peer->fish_frames,
                                                         peer->fish_frame_count)) {
        free(call_clip);
        call_clip = NULL;
    }
}

static void web_voice_session(GsmLivePeer *peer)
{
    const GsmMoCall *call = &peer->mo_call.call;
    if (peer->state == GSM_LIVE_PEER_MO_CALL && !call->emergency &&
        call->called_number[0] && !call->csd_bearer[0] &&
        call->state >= GSM_MO_CALL_WAIT_PROCEEDING_ACK && call->state <= GSM_MO_CALL_ACTIVE) {
        if (!mo_id) {
            if (++next_mo_id == 0)
                ++next_mo_id;
            mo_id = next_mo_id;
        }
    } else {
        mo_id = 0;
        if (call_clip && peer->state != GSM_LIVE_PEER_MT_CALL)
            release_call_clip(peer);
    }
}

/* Single-threaded browser observer. Count events already delivered to the
 * peer. Reading the panel never drains a queue, advances time or changes RF. */
static struct {
    unsigned pages, rach, grants, assignments, uplink, ua, facch, sacch, traffic;
    unsigned uplink_speech;
} air;

static void web_radio_event(const CobbaRfP1Event *event)
{
    if (!event->valid)
        return;
    switch (event->type) {
    case COBBA_RF_P1_PAGE:        ++air.pages;       break;
    case COBBA_RF_P1_RACH:        ++air.rach;        break;
    case COBBA_RF_P1_AGCH:        ++air.grants;      break;
    case COBBA_RF_P1_ASSIGNMENT:  ++air.assignments; break;
    case COBBA_RF_P1_UL_BLOCK:    ++air.uplink;      break;
    case COBBA_RF_P1_UA:          ++air.ua;          break;
    case COBBA_RF_P1_FACCH_DL:    ++air.facch;       break;
    case COBBA_RF_P1_SACCH_DL:    ++air.sacch;       break;
    case COBBA_RF_P1_TRAFFIC_SVC: ++air.traffic;     break;
    }
}

/* Generate a portable copy for the browser's SIM library. Only the new
 * card is mounted, after the user applies the change and reboots. */
EMSCRIPTEN_KEEPALIVE
size_t dct3_web_sim_network(const char *network, const uint8_t spn[17],
                             uint8_t *out, size_t capacity)
{
    uint8_t plmn[3];
    if (!web_handset || !network || (*network && !mad2_plmn_parse(network, plmn)))
        return 0;
    return sim_save_network(&web_handset->sim.card, *network ? plmn : NULL, spn, out, capacity);
}

static void web_network_name(const uint8_t plmn[3], char out[8])
{
    snprintf(out, 8, "%x%x%x-%x%x", plmn[0] & 15, plmn[0] >> 4, plmn[1] & 15,
             plmn[2] & 15, plmn[2] >> 4);
    if ((plmn[1] >> 4) < 10) {
        out[6] = (char)('0' + (plmn[1] >> 4));
        out[7] = '\0';
    }
}

/* The panel sees network codes and the provider label. Subscriber numbers,
 * authentication keys and message contents stay out of the status string. */
EMSCRIPTEN_KEEPALIVE
const char *dct3_web_radio_status(void)
{
    static char out[1024];
    const GsmLivePeerRadioPort *port = &g_web_peer.ports;
    if (!g_web_peer.initialized || !port->bts || !port->bts_phase_qs)
        return "{}";
    const GsmBtsState *bts = port->bts;
    char network[8], home[8], provider[17] = {0};
    uint8_t plmn[3];
    mad2_sim_current_plmn(web_handset, plmn);
    web_network_name(bts->cfg.plmn, network);
    web_network_name(plmn, home);
    size_t length;
    const uint8_t *spn = sim_file_data(&web_handset->sim.card, 0x7F20, 0x6F46, &length);
    if (length == 17 && spn[0] != 0xff) {
        for (unsigned i = 0; i < 16 && spn[i + 1] != 0xff; ++i) {
            uint8_t c = spn[i + 1];
            provider[i] = c >= ' ' && c < 127 && c != '"' && c != '\\' ? (char)c : '?';
        }
    }
    GsmQs now = { .qs = bts->clock.qs + *port->bts_phase_qs };
    const GsmBtsRegistrationAuth *auth = &bts->registration_auth;
    const uint32_t generation = port->radio->rx_assignment.valid
        ? port->radio->rx_assignment.generation : 0u;
    const uint64_t frame = now.qs / GSM_QS_PER_FRAME;
    GsmLivePeerStatus state;
    gsm_live_peer_status(&g_web_peer, &state);
    int n = snprintf(out, sizeof out,
        "{\"arfcn\":%u,\"bsic\":%u,\"cell\":%u,\"lac\":%u,"
        "\"plmn\":\"%s\",\"home\":\"%s\",\"provider\":\"%s\","
        "\"cellInfo\":%d,\"broadcast\":%d,"
        "\"fn\":%u,\"tn\":%u,\"registered\":%d,"
        "\"cipherMode\":\"A5/%u\",\"authenticated\":%d,\"authRejected\":%d,"
        "\"cipherUplink\":%d,\"cipherDownlink\":%d,"
        "\"moCall\":%u,\"callAudio\":%d,"
        "\"state\":\"%s\",\"progress\":\"%s\",\"reason\":\"%s\","
        "\"connected\":%u,\"queued\":%u,\"pages\":%u,\"rach\":%u,"
        "\"grants\":%u,\"assignments\":%u,\"uplink\":%u,\"ua\":%u,"
        "\"facch\":%u,\"sacch\":%u,\"traffic\":%u,\"speech\":%u}",
        bts->cfg.arfcn, bts->cfg.bsic, bts->cfg.cid, bts->cfg.lac,
        network, home, provider, gsm_bts_cbch_enabled(bts), !bts->cbch_disabled,
        air_qs_to_fn(now).fn, air_qs_to_tn(now).tn,
        !!gsm_bts_lu_accept_current(&bts->lu_accept, bts->epoch),
        (unsigned)auth->enabled, auth->phase == GSM_BTS_AUTH_ACTIVE,
        auth->phase == GSM_BTS_AUTH_REJECTED,
        !!gsm_bts_cipher_key(bts, generation, frame, 1),
        !!gsm_bts_cipher_key(bts, generation, frame, 0),
        mo_id, call_clip != NULL,
        state.state_name, state.progress_name, state.reason_name,
        (unsigned)g_web_peer.audio_connected, g_web_sms.count, air.pages, air.rach,
        air.grants, air.assignments, air.uplink, air.ua, air.facch, air.sacch,
        air.traffic, air.uplink_speech);
    return n > 0 && (size_t)n < sizeof out ? out : "{}";
}
#endif

static void web_sms_step(const CobbaRfState *rf)
{
    if (!g_web_sms.count || gsm_live_peer_state(&g_web_peer) != GSM_LIVE_PEER_READY ||
        g_web_peer.mo_owner != GSM_LIVE_PEER_MO_NONE ||
        !gsm_bts_lu_accept_current(&rf->bts.lu_accept, rf->bts.epoch))
        return;
    const WebSmsPart *part = &g_web_sms.parts[g_web_sms.head];
    memcpy(g_web_peer.imsi, part->imsi, sizeof g_web_peer.imsi);
    const GsmMtSmsConfig config = {
        .smsc = { .digits = g_web_peer.smsc }, .rp_mr = g_web_sms.rp_reference,
    };
    if (gsm_live_peer_request_mt_sms_tpdu(&g_web_peer, &config, part->bytes, part->length)) {
        g_web_sms.head = (g_web_sms.head + 1u) % WEB_SMS_QUEUE_CAP;
        --g_web_sms.count;
        ++g_web_sms.rp_reference;
    }
}

/* Queue the complete delivery so a full queue cannot publish half a message. */
static int web_sms_queue(Dct3Machine *machine, const char *originator,
                         const uint8_t *data, size_t length, int binary,
                         uint16_t destination, uint16_t source)
{
    if (!g_web_peer.initialized || !originator || !data || !length ||
        length > WEB_SMS_QUEUE_CAP * GSM_SMS_MAX_SEPTETS ||
        dsp_domain_sync_reason(machine, DSP_SYNC_SERVICE_CONFIGURATION) != 0)
        return 0;
    char target[GSM_LIVE_PEER_IMSI_MAX + 1] = {0};
    if (!web_paging_target(target))
        return 0;
    GsmSmsDeliver deliver = {0};
    const GsmMtSmsAddress sender = { .digits = originator };
    if (gsm_mt_sms_deliver_set_originator(&deliver, &sender) != GSM_SMS_OK)
        return 0;
    if (binary) {
        deliver.dcs = 0xf5u;
        const uint8_t ports[] = {6u, 5u, 4u, (uint8_t)(destination >> 8),
            (uint8_t)destination, (uint8_t)(source >> 8), (uint8_t)source};
        memcpy(deliver.udh, ports, sizeof ports);
        deliver.udh_len = sizeof ports;
    }

    const size_t single = binary ? GSM_SMS_MAX_UD_BYTES - WEB_SMS_PORT_OCTETS :
                                   GSM_SMS_MAX_SEPTETS;
    const bool multipart = length > single;
    size_t capacity = single;
    if (multipart) {
        deliver.udh_len = (uint8_t)(WEB_SMS_CONCAT_OCTETS + (binary ? WEB_SMS_PORT_OCTETS : 1u));
        deliver.udh[0] = deliver.udh_len - 1u;
        const unsigned offset = deliver.udh_len - WEB_SMS_CONCAT_OCTETS;
        const uint8_t concat[] = {0u, 3u, g_web_sms.concat_reference, 0u, 0u};
        memcpy(deliver.udh + offset, concat, sizeof concat);
        capacity = binary ? GSM_SMS_MAX_UD_BYTES - deliver.udh_len :
                           GSM_SMS_MAX_SEPTETS - (deliver.udh_len * 8u + 6u) / 7u;
    }

    uint8_t sizes[WEB_SMS_QUEUE_CAP];
    unsigned count = 0;
    for (size_t offset = 0; offset < length;) {
        if (count == WEB_SMS_QUEUE_CAP - g_web_sms.count)
            return 0;
        size_t chunk = length - offset;
        if (chunk > capacity) {
            chunk = capacity;
            if (!binary && data[offset + chunk - 1u] == 0x1bu)
                --chunk;
        }
        sizes[count++] = (uint8_t)chunk;
        offset += chunk;
    }
    for (size_t offset = 0, i = 0; i < count; offset += sizes[i++]) {
        deliver.first_octet = (deliver.udh_len ? 0x40u : 0u) | (i + 1u == count ? 4u : 0u);
        if (multipart) {
            deliver.udh[deliver.udh_len - 2u] = (uint8_t)count;
            deliver.udh[deliver.udh_len - 1u] = (uint8_t)(i + 1u);
        }
        deliver.ud_len = sizes[i];
        memcpy(deliver.ud, data + offset, deliver.ud_len);
        WebSmsPart *part = &g_web_sms.parts[
            (g_web_sms.head + g_web_sms.count + i) % WEB_SMS_QUEUE_CAP];
        memcpy(part->imsi, target, sizeof part->imsi);
        if (gsm_sms_deliver_encode(&deliver, part->bytes, sizeof part->bytes,
                                   &part->length) != GSM_SMS_OK)
            return 0;
    }
    g_web_sms.count += count;
    if (multipart)
        ++g_web_sms.concat_reference;
    return 1;
}

int web_peer_incoming_text(Dct3Machine *machine, const char *originator, const char *text)
{
    static const char extension[] = "^{}\\[~]|";
    static const uint8_t extension_code[] = {0x14, 0x28, 0x29, 0x2f, 0x3c, 0x3d, 0x3e, 0x40};
    uint8_t septets[WEB_SMS_QUEUE_CAP * GSM_SMS_MAX_SEPTETS];
    size_t count = 0;
    if (!text || !*text)
        text = "Hello from Noks";
    for (; *text; ++text) {
        const unsigned char ascii = (unsigned char)*text;
        const char *escape = strchr(extension, ascii);
        if (count + (escape ? 2u : 1u) > sizeof septets)
            return 0;
        if (escape) {
            septets[count++] = 0x1bu;
            septets[count++] = extension_code[escape - extension];
        } else if (ascii == '@' || ascii == '$' || ascii == '_') {
            septets[count++] = ascii == '@' ? 0u : ascii == '$' ? 2u : 0x11u;
        } else {
            septets[count++] = ((ascii >= 0x20u && ascii <= 0x7eu && ascii != '`') ||
                                ascii == '\n' || ascii == '\r') ? ascii : ' ';
        }
    }
    return web_sms_queue(machine, originator, septets, count, 0, 0, 0);
}

int web_peer_incoming_binary(Dct3Machine *machine, const char *originator,
                             const uint8_t *data, size_t length,
                             uint16_t destination, uint16_t source)
{
    return web_sms_queue(machine, originator, data, length, 1, destination, source);
}

static void web_peer_tick(void *opaque, Dct3Machine *machine, uint64_t rtc,
                          uint64_t steps) {
    GsmLivePeer *peer = opaque;
    CobbaRfState *rf = &machine->cobba_rf;
    (void)rtc;
    (void)steps;
    if (cobba_rf_p1_has_work(&rf->bts, &rf->radio)) {
        CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
        CobbaRfP1Event event;
        for (unsigned i = 0; i < 16 && cobba_rf_p1_stream_pop(&owner, &event) > 0; ++i) {
#ifdef DCT3_WEB_HLE
            web_radio_event(&event);
#endif
            gsm_live_peer_service_p1(peer, &event);
        }
    }
    gsm_live_peer_poll(peer, 1u);
#ifdef DCT3_WEB_HLE
    web_voice_session(peer);
#endif
    web_sms_step(rf);
    GsmBtsTchFsUlFrame frame;
    for (unsigned i = 0; i < 16 && cobba_rf_tx_ul_take_tch_fs(&rf->bts, &frame) > 0; ++i) {
#ifdef DCT3_WEB_HLE
        ++air.uplink_speech;
#endif
        /* The browser peer plays its downlink fixture; retire completed uplink frames. */
    }
}

#ifdef __EMSCRIPTEN_PTHREADS__
static void web_codec_frame(void *ctx, Dct3Machine *machine, uint64_t cycle,
                            uint32_t rate, int16_t sample) {
    (void)ctx;
    emu_audio_mix_codec_frame(&machine->mad2, cycle, rate, sample);
}
#endif

int web_peer_init(Dct3Machine *machine) {
    if (!web_bind_mu4(machine))
        return 0;
    /* Pick the mode once per boot. Never downgrade a failed challenge. */
    const char *mode = getenv("GSM_BTS_CIPHER");
    const char *cbch = getenv("GSM_BTS_CBCH");
    machine->cobba_rf.bts.cbch_disabled = cbch && strcmp(cbch, "0") == 0;
    GsmBtsRegistrationAuth *auth = &machine->cobba_rf.bts.registration_auth;
    if (mode && strcmp(mode, "A5/0") == 0) {
        *auth = (GsmBtsRegistrationAuth){0};
    } else {
        uint8_t challenge[16];
        if ((mode && strcmp(mode, "A5/1") != 0) ||
            getentropy(challenge, sizeof challenge) != 0)
            return 0;
        gsm_live_peer_test_auth(auth, challenge);
    }
    GsmLivePeerConfig config = {0};
    GsmLivePeerRadioPort ports;
    char imsi[GSM_LIVE_PEER_IMSI_MAX + 1], smsc[GSM_LIVE_PEER_NUMBER_MAX + 2];
    if (!gsm_live_peer_configure_machine(&config, &ports, machine, imsi, sizeof imsi,
                                         smsc, sizeof smsc))
        return 0;
    config.mo_call_alert_dwell_frames = 1;
    if (!gsm_live_peer_init(&g_web_peer, &config))
        return 0;
    web_handset = &machine->mad2;
    memset(&g_web_sms, 0, sizeof g_web_sms);
#ifdef DCT3_WEB_HLE
    /* A reboot has just rebound the radio to the configured fixture. */
    free(call_clip);
    call_clip = NULL;
    mo_id = 0;
    memset(&air, 0, sizeof air);
    web_rf_scope_bind(machine);
#endif
#ifdef __EMSCRIPTEN_PTHREADS__
    dsp_domain_set_codec_pcm_consumer(machine, web_codec_frame, NULL);
#endif
    if (machine_active_dsp(machine)->inspect_event)
        machine->native_d2m.poll_enabled = 1;
    else
        dsp_domain_set_service(machine, web_peer_tick, &g_web_peer);
    return 1;
}

void web_peer_step_event(Dct3Machine *machine)
{
    const DspOps *dsp = machine_active_dsp(machine);
    if (!dsp || !dsp->inspect_event)
        return;
    NativeD2mReport report;
    for (unsigned i = 0; i < 16 && native_d2m_observer_pop(machine, &report) > 0; ++i)
        gsm_live_peer_service_native(&g_web_peer, &report);
    web_peer_tick(&g_web_peer, machine, machine->mad2.rtc_mono, machine->mad2.mcu_steps);
}

int web_peer_incoming_call(const char *number) {
    GsmLivePeerMtCallRequest request = { .caller_number = number };
    if (g_web_peer.state == GSM_LIVE_PEER_READY &&
        g_web_peer.mo_owner == GSM_LIVE_PEER_MO_NONE &&
        !web_paging_target(g_web_peer.imsi))
        return 0;
    return gsm_live_peer_request_mt_call(&g_web_peer, &request);
}

#ifdef DCT3_WEB_HLE
/* Raw GSM 06.10 frames, 33 bytes each. The existing peer arms TCH/F only
 * after CONNECT. Neither the ringtone nor the browser mixer owns this clip. */
static int set_call_clip(GsmLivePeer *peer, const uint8_t *frames, unsigned bytes)
{
    const unsigned stride = TCH_AUDIO_FIXTURE_FRAME_BYTES;
    if (!frames || !bytes || bytes % stride || bytes / stride > TCH_AUDIO_FIXTURE_MAX_FRAMES ||
        !peer->initialized || call_clip)
        return 0;
    for (unsigned i = 0; i < bytes; i += stride)
        if ((frames[i] & 0xf0u) != 0xd0u)
            return 0;
    uint8_t *copy = malloc(bytes);
    if (!copy)
        return 0;
    memcpy(copy, frames, bytes);
    if (!gsm_radio_tch_audio_set_fish_source(peer->ports.radio, copy, bytes / stride)) {
        free(copy);
        return 0;
    }
    call_clip = copy;
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_outgoing_call_audio(unsigned id, const uint8_t *frames, unsigned bytes)
{
    return id && id == mo_id && g_web_peer.state == GSM_LIVE_PEER_MO_CALL &&
           set_call_clip(&g_web_peer, frames, bytes);
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_incoming_call_audio(const char *number, const uint8_t *frames,
                                 unsigned bytes)
{
    GsmLivePeer *peer = &g_web_peer;
    if (!number || !*number || peer->state != GSM_LIVE_PEER_READY ||
        peer->mo_owner != GSM_LIVE_PEER_MO_NONE || peer->audio_connected ||
        g_web_sms.count || !set_call_clip(peer, frames, bytes))
        return 0;
    if (web_peer_incoming_call(number))
        return 1;
    release_call_clip(peer);
    return 0;
}
#endif

/* Reports the BTS speech bearer after the handset has answered. */
EMSCRIPTEN_KEEPALIVE
int dct3_web_call_connected(void) { return g_web_peer.audio_connected; }
#endif
