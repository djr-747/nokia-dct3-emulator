/* Translate value-only GUI actions at the live-peer protocol boundary. */
#include "cosim_console.h"

#include <string.h>

static int send_service_settings(GsmLivePeer *peer)
{
    /* WSP push from tools/otasettings.mjs with name Retr, home http://a.com,
     * proxy 127.0.0.1, ISDN dial 123, and 9600 bps. Fits in one binary SMS. */
    static const uint8_t settings[] = {
        0x01, 0x06, 0x2c, 0x1f, 0x2a, 0x61, 0x70, 0x70, 0x6c, 0x69, 0x63, 0x61,
        0x74, 0x69, 0x6f, 0x6e, 0x2f, 0x78, 0x2d, 0x77, 0x61, 0x70, 0x2d, 0x70,
        0x72, 0x6f, 0x76, 0x2e, 0x62, 0x72, 0x6f, 0x77, 0x73, 0x65, 0x72, 0x2d,
        0x73, 0x65, 0x74, 0x74, 0x69, 0x6e, 0x67, 0x73, 0x00, 0x81, 0xea, 0x01,
        0x01, 0x6a, 0x00, 0x45, 0xc6, 0x06, 0x01, 0x87, 0x12, 0x45, 0x01, 0x87,
        0x13, 0x11, 0x03, 0x31, 0x32, 0x37, 0x2e, 0x30, 0x2e, 0x30, 0x2e, 0x31,
        0x00, 0x01, 0x87, 0x16, 0x77, 0x01, 0x87, 0x14, 0x61, 0x01, 0x87, 0x21,
        0x11, 0x03, 0x31, 0x32, 0x33, 0x00, 0x01, 0x87, 0x28, 0x73, 0x01, 0x87,
        0x29, 0x6b, 0x01, 0x01, 0x86, 0x07, 0x11, 0x03, 0x68, 0x74, 0x74, 0x70,
        0x3a, 0x2f, 0x2f, 0x61, 0x2e, 0x63, 0x6f, 0x6d, 0x00, 0x01, 0xc6, 0x08,
        0x01, 0x87, 0x15, 0x11, 0x03, 0x52, 0x65, 0x74, 0x72, 0x00, 0x01, 0x01,
        0x01,
    };
    GsmSmsDeliver sms = {
        .first_octet = 0x44,
        .oa_digits = 12, .oa_toa = 0x91, .oa_len = 6,
        .oa = { 0x44, 0x77, 0x00, 0x09, 0x10, 0x32 },
        .dcs = 0x04, .scts = { 0x62, 0x11, 0x92 },
        .udh_len = 7, .udh = { 0x06, 0x05, 0x04, 0xc3, 0x4f, 0xc0, 0x02 },
        .ud_len = sizeof settings,
    };
    GsmMtSmsConfig config = { .smsc = { .digits = peer->smsc } };
    uint8_t tpdu[GSM_SMS_MAX_TPDU_BYTES];
    size_t length;

    memcpy(sms.ud, settings, sizeof settings);
    if (gsm_sms_deliver_encode(&sms, tpdu, sizeof tpdu, &length) != GSM_SMS_OK)
        return 0;
    return gsm_live_peer_request_mt_sms_tpdu(peer, &config, tpdu, length);
}

int gsm_live_peer_apply_gui_action(GsmLivePeer *peer,
                                   const GuiCosimAction *action)
{
    GsmLivePeerMtCallRequest call_request;
    GsmLivePeerMtSmsRequest sms_request;
    uint8_t text[GSM_SMS_MAX_SEPTETS];
    size_t text_len;

    if (!peer || !action)
        return 0;
    switch (action->code) {
    case GUI_COSIM_ACTION_MT_CALL_PAGE:
        call_request.caller_number = action->called_number;
        return gsm_live_peer_request_mt_call(peer, &call_request);
    case GUI_COSIM_ACTION_MT_SMS_SEND:
        text_len = action->sms_text_len;
        if (text_len > sizeof text)
            text_len = sizeof text;
        for (size_t i = 0u; i < text_len; ++i)
            text[i] = (uint8_t)((unsigned char)action->sms_text[i] & 0x7Fu);
        memset(&sms_request, 0, sizeof sms_request);
        sms_request.sender = action->sms_sender[0]
            ? action->sms_sender : "12345";
        sms_request.septets = text;
        sms_request.septet_count = text_len;
        return gsm_live_peer_request_mt_sms(peer, &sms_request);
    case GUI_COSIM_ACTION_SEND_SERVICE_SETTINGS:
        return send_service_settings(peer);
    case GUI_COSIM_ACTION_AUDIO_MODE:
        return gsm_live_peer_set_audio_mode(
            peer, action->audio_mode == GUI_COSIM_AUDIO_ECHO
                ? GSM_LIVE_PEER_AUDIO_ECHO : GSM_LIVE_PEER_AUDIO_FISH);
    case GUI_COSIM_ACTION_MT_CALL_CLEAR:
        return gsm_live_peer_request_mt_call_clear(peer);
    default:
        return 0;
    }
}
