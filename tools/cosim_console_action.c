/* Translate value-only GUI actions at the live-peer protocol boundary. */
#include "cosim_console.h"

#include <string.h>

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
