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
#include "dsp/c54x/mu4/board.h"
#include "gsm/radio/clocks.h"
#include "models/sha1.h"
#include "host/audio.h"
#include <emscripten.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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

/* The optional 5510 board runs the user's U101 image even with GSM in
 * HLE. Retain only the immutable seed across boots in this module. */
typedef struct {
    uint8_t resident[21578], factory[953344];
} WebMu4Seed;
static WebMu4Seed *mu4_seed;
static Mu4Board *mu4_board;

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_install(const uint8_t *resident, size_t n, const uint8_t *factory, size_t m)
{
    /* The browser verifies SHA-256 before crossing into WASM. Independently
     * check the stock SHA-1s here, including for direct module callers. */
    if (!resident || !factory || n != sizeof mu4_seed->resident || m != sizeof mu4_seed->factory)
        return 0;
    char digest[41];
    dct3_sha1_hex(resident, n, digest);
    if (strcmp(digest, "67be8568bcb3e46ed699eb9170607fa2032e942e"))
        return 0;
    dct3_sha1_hex(factory, m, digest);
    const int revision = !strcmp(digest, "ece1cd828dddb6e8e84c4e30c077934090b27de0") ? 61 :
                         !strcmp(digest, "117be1ebd587584ff785274069ab93ba3b711fc8") ? 60 : 0;
    if (!revision)
        return 0;
    if (!mu4_seed)
        mu4_seed = malloc(sizeof *mu4_seed);
    if (!mu4_seed)
        return 0;
    memcpy(mu4_seed->resident, resident, n);
    memcpy(mu4_seed->factory, factory, m);
    return revision;
}

static int web_bind_mu4(Dct3Machine *machine)
{
    /* A cold boot has discarded the previous backend. A warm reset has
     * joined it, so replace its binding before freeing the old board. */
    Mu4Board *next = NULL;
    if (mu4_seed && machine->mad2.model == model_by_name("5510")) {
        const DspOps *ops = machine_active_dsp(machine);
        if (!ops || !ops->mu4_attach || dsp_domain_sync(machine))
            return 0;
        next = mu4_board_create(mu4_seed->resident, sizeof mu4_seed->resident,
                                mu4_seed->factory, sizeof mu4_seed->factory, GSM_MCU_HZ);
        if (!next || !ops->mu4_attach(machine_dsp_ctx(&machine->mad2, ops), next)) {
            mu4_board_destroy(next);
            return 0;
        }
    }
    mu4_board_destroy(mu4_board);
    mu4_board = next;
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_attached(void) { return mu4_board != NULL; }

static GsmLivePeer g_web_peer;

enum { WEB_SMS_QUEUE_CAP = 7, WEB_SMS_PORT_OCTETS = 7, WEB_SMS_CONCAT_OCTETS = 5 };

typedef struct WebSmsPart {
    size_t length;
    uint8_t bytes[GSM_SMS_MAX_TPDU_BYTES];
} WebSmsPart;

static struct {
    WebSmsPart parts[WEB_SMS_QUEUE_CAP];
    unsigned head, count;
    uint8_t concat_reference, rp_reference;
} g_web_sms;

#ifdef DCT3_WEB_HLE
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

/* Export only the cell configuration, clock, counters and enum names. Neither
 * phone numbers nor user-supplied message contents enter the status string. */
EMSCRIPTEN_KEEPALIVE
const char *dct3_web_radio_status(void)
{
    static char out[768];
    const GsmLivePeerRadioPort *port = &g_web_peer.ports;
    if (!g_web_peer.initialized || !port->bts || !port->bts_phase_qs)
        return "{}";
    const GsmBtsState *bts = port->bts;
    GsmQs now = { .qs = bts->clock.qs + *port->bts_phase_qs };
    GsmLivePeerStatus state;
    gsm_live_peer_status(&g_web_peer, &state);
    int n = snprintf(out, sizeof out,
        "{\"arfcn\":%u,\"bsic\":%u,\"cell\":%u,\"lac\":%u,"
        "\"fn\":%u,\"tn\":%u,\"registered\":%d,"
        "\"state\":\"%s\",\"progress\":\"%s\",\"reason\":\"%s\","
        "\"connected\":%u,\"queued\":%u,\"pages\":%u,\"rach\":%u,"
        "\"grants\":%u,\"assignments\":%u,\"uplink\":%u,\"ua\":%u,"
        "\"facch\":%u,\"sacch\":%u,\"traffic\":%u,\"speech\":%u}",
        bts->cfg.arfcn, bts->cfg.bsic, bts->cfg.cid, bts->cfg.lac,
        air_qs_to_fn(now).fn, air_qs_to_tn(now).tn,
        !!gsm_bts_lu_accept_current(&bts->lu_accept, bts->epoch),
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
    GsmLivePeerConfig config = {0};
    GsmLivePeerRadioPort ports;
    char imsi[GSM_LIVE_PEER_IMSI_MAX + 1], smsc[GSM_LIVE_PEER_NUMBER_MAX + 2];
    if (!gsm_live_peer_configure_machine(&config, &ports, machine, imsi, sizeof imsi,
                                         smsc, sizeof smsc))
        return 0;
    config.mo_call_alert_dwell_frames = 1;
    if (!gsm_live_peer_init(&g_web_peer, &config))
        return 0;
    memset(&g_web_sms, 0, sizeof g_web_sms);
#ifdef DCT3_WEB_HLE
    memset(&air, 0, sizeof air);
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
    return gsm_live_peer_request_mt_call(&g_web_peer, &request);
}

/* Reports the BTS speech bearer after the handset has answered. */
EMSCRIPTEN_KEEPALIVE
int dct3_web_call_connected(void) { return g_web_peer.audio_connected; }
#endif
