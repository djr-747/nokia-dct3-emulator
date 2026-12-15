#ifndef DCT3_GSM_LIVE_PEER_SCRIPT_H
#define DCT3_GSM_LIVE_PEER_SCRIPT_H

#include <stddef.h>
#include <stdint.h>

#include "harness/scenarios/gsm_live_peer.h"

#define GSM_LIVE_PEER_SCRIPT_MAX_ACTIONS 32u
#define GSM_LIVE_PEER_SCRIPT_LINE_MAX    512u

typedef enum {
    GSM_LIVE_PEER_SCRIPT_MT_CALL = 0,
    GSM_LIVE_PEER_SCRIPT_MT_SMS,
    GSM_LIVE_PEER_SCRIPT_AUDIO,
    GSM_LIVE_PEER_SCRIPT_STATUS,
    GSM_LIVE_PEER_SCRIPT_MT_SMS_TPDU,
    GSM_LIVE_PEER_SCRIPT_MT_CLEAR
} GsmLivePeerScriptKind;

typedef struct {
    uint64_t cycle;
    GsmLivePeerScriptKind kind;
    char number[GSM_LIVE_PEER_NUMBER_MAX + 2u];
    uint8_t payload[GSM_SMS_MAX_TPDU_BYTES];
    size_t payload_len;
    GsmLivePeerAudioMode audio_mode;
} GsmLivePeerScriptAction;

typedef struct {
    GsmLivePeerScriptAction actions[GSM_LIVE_PEER_SCRIPT_MAX_ACTIONS];
    unsigned count;
    unsigned next;
    uint8_t last_status_valid;
    /* A rejected due action remains at `next`; suppress duplicate logs until
     * the peer accepts it or the script is reset. */
    uint8_t rejection_reported;
    GsmLivePeerState last_state;
    GsmLivePeerReason last_reason;
    GsmLivePeerAudioMode last_audio_mode;
    GsmMoCallState last_mo_call_state;
    uint8_t last_mo_call_pending_kind;
    enum gsm_mt_sms_adapter_state last_mt_sms_state;
    GsmCallStage last_mt_call_stage;
    GsmMtCallState last_mt_call_state;
} GsmLivePeerScript;

void gsm_live_peer_script_init(GsmLivePeerScript *script);
void gsm_live_peer_script_reset(GsmLivePeerScript *script);
/* Resolve the optional native script path at the application edge.  Release
 * builds intentionally keep this developer-only input disabled. */
const char *gsm_live_peer_script_env_path(void);
/* Return -1 when unset/unsupported, otherwise the explicit 0/1 peer policy. */
int gsm_live_peer_script_env_peer_override(void);
unsigned gsm_live_peer_script_count(const GsmLivePeerScript *script);
int gsm_live_peer_script_load(GsmLivePeerScript *script, const char *path);
int gsm_live_peer_script_busy(const GsmLivePeerScript *script);
void gsm_live_peer_script_service(GsmLivePeerScript *script,
                                  GsmLivePeer *peer, uint64_t cycle);
void gsm_live_peer_script_report(GsmLivePeerScript *script,
                                 const GsmLivePeer *peer, uint64_t cycle);

#endif /* DCT3_GSM_LIVE_PEER_SCRIPT_H */
