#include "gsm_live_peer_script.h"

#include "harness/scenarios/gsm_live_peer_sms.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Native-only live-peer input. Cycle values are emulated 13 MHz rtc_mono
 * cycles, not ARM instruction steps. */
const char *gsm_live_peer_script_env_path(void)
{
#ifdef DCT3_RELEASE
    /* Match boot_trace's release accessor: the script is a developer-only
     * input and must stay disabled in the packaged GUI build. */
    return NULL;
#else
    return getenv("GSM_LIVE_PEER_SCRIPT");
#endif
}

int gsm_live_peer_script_env_peer_override(void)
{
#ifdef DCT3_RELEASE
    /* Packaged GUI builds retain their historical peer policy. */
    return -1;
#else
    const char *value = getenv("GSM_LIVE_PEER");
    if (!value || !*value)
        return -1;
    if (!strcmp(value, "0"))
        return 0;
    if (!strcmp(value, "1"))
        return 1;
    return -1;
#endif
}

void gsm_live_peer_script_init(GsmLivePeerScript *script)
{
    if (script)
        memset(script, 0, sizeof *script);
}

void gsm_live_peer_script_reset(GsmLivePeerScript *script)
{
    if (!script)
        return;
    script->next = 0u;
    script->last_status_valid = 0u;
    script->rejection_reported = 0u;
}

unsigned gsm_live_peer_script_count(const GsmLivePeerScript *script)
{
    return script ? script->count : 0u;
}

static char *gsm_live_peer_script_trim(char *s)
{
    char *end;
    if (!s) return NULL;
    while (*s && isspace((unsigned char)*s)) ++s;
    end = s + strlen(s);
    while (end > s && isspace((unsigned char)end[-1])) *--end = '\0';
    return s;
}

static char *gsm_live_peer_script_word(char **cursor)
{
    char *start, *p;
    if (!cursor || !*cursor) return NULL;
    p = *cursor;
    while (*p && isspace((unsigned char)*p)) ++p;
    if (!*p) { *cursor = p; return NULL; }
    start = p;
    while (*p && !isspace((unsigned char)*p)) ++p;
    if (*p) *p++ = '\0';
    *cursor = p;
    return start;
}

static int gsm_live_peer_script_cycle(const char *s, uint64_t *out)
{
    char *end = NULL;
    unsigned long long value;
    if (!s || !*s || !out || *s == '-') return 0;
    errno = 0;
    value = strtoull(s, &end, 0);
    if (errno == ERANGE || end == s || !end || *end) return 0;
    *out = (uint64_t)value;
    return 1;
}

static int gsm_live_peer_script_number(char *dst, size_t cap, const char *src)
{
    size_t n, start;
    if (!dst || !cap || !src || !*src) return 0;
    n = strlen(src);
    if (n + 1u > cap) return 0;
    start = src[0] == '+' ? 1u : 0u;
    if (start == n || n - start > GSM_LIVE_PEER_NUMBER_MAX)
        return 0;
    for (size_t i = start; i < n; ++i) {
        if (src[i] < '0' || src[i] > '9')
            return 0;
    }
    memcpy(dst, src, n + 1u);
    return 1;
}

static int hex_digit(unsigned char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    c = (unsigned char)tolower(c);
    return c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

static int parse_tpdu(GsmLivePeerScriptAction *action, const char *hex)
{
    size_t length = hex ? strlen(hex) : 0u;
    if (!length || length % 2u || length / 2u > sizeof action->payload)
        return 0;

    action->payload_len = length / 2u;
    for (size_t i = 0; i < action->payload_len; ++i) {
        int hi = hex_digit((unsigned char)hex[2u * i]);
        int lo = hex_digit((unsigned char)hex[2u * i + 1u]);
        if (hi < 0 || lo < 0)
            return 0;
        action->payload[i] = (uint8_t)((hi << 4) | lo);
    }
    return gsm_sms_mt_tpdu_validate(action->payload, action->payload_len) ==
           GSM_SMS_OK;
}

int gsm_live_peer_script_load(GsmLivePeerScript *script,
                                            const char *path)
{
    FILE *file;
    char line[GSM_LIVE_PEER_SCRIPT_LINE_MAX];
    uint64_t previous_cycle = 0u;
    unsigned line_no = 0u;
    int have_previous = 0;

    if (!script) return 0;
    memset(script, 0, sizeof *script);
    if (!path || !*path) return 1;
    file = fopen(path, "r");
    if (!file) {
        fprintf(stderr, "[gsm-live-script] cannot open %s: %s\n",
                path, strerror(errno));
        return 0;
    }
    while (fgets(line, sizeof line, file)) {
        char *cursor, *cycle_word, *command, *arg, *comment, *text;
        GsmLivePeerScriptAction *action;
        uint64_t cycle;
        int bad = 0;

        ++line_no;
        if (!strchr(line, '\n') && !feof(file)) { bad = 1; goto line_bad; }
        comment = strchr(line, '#');
        if (comment) *comment = '\0';
        cursor = gsm_live_peer_script_trim(line);
        if (!*cursor) continue;
        cycle_word = gsm_live_peer_script_word(&cursor);
        command = gsm_live_peer_script_word(&cursor);
        if (!gsm_live_peer_script_cycle(cycle_word, &cycle) || !command ||
            (have_previous && cycle < previous_cycle) ||
            script->count == GSM_LIVE_PEER_SCRIPT_MAX_ACTIONS) {
            bad = 1; goto line_bad;
        }
        action = &script->actions[script->count];
        memset(action, 0, sizeof *action);
        action->cycle = cycle;
        arg = gsm_live_peer_script_word(&cursor);
        if (!strcmp(command, "mt-call")) {
            action->kind = GSM_LIVE_PEER_SCRIPT_MT_CALL;
            bad = !gsm_live_peer_script_number(action->number,
                                            sizeof action->number, arg) ||
                  *gsm_live_peer_script_trim(cursor);
        } else if (!strcmp(command, "mt-clear")) {
            action->kind = GSM_LIVE_PEER_SCRIPT_MT_CLEAR;
            bad = arg != NULL || *gsm_live_peer_script_trim(cursor);
        } else if (!strcmp(command, "mt-sms")) {
            action->kind = GSM_LIVE_PEER_SCRIPT_MT_SMS;
            text = gsm_live_peer_script_trim(cursor);
            action->payload_len = text ? strlen(text) : 0u;
            bad = !gsm_live_peer_script_number(action->number,
                                            sizeof action->number, arg) ||
                  !action->payload_len ||
                  action->payload_len > GSM_SMS_MAX_SEPTETS;
            for (size_t i = 0u; !bad && i < action->payload_len; ++i) {
                if ((unsigned char)text[i] > 0x7Fu) { bad = 1; break; }
                action->payload[i] = (uint8_t)(unsigned char)text[i];
            }
        } else if (!strcmp(command, "mt-sms-tpdu")) {
            action->kind = GSM_LIVE_PEER_SCRIPT_MT_SMS_TPDU;
            bad = *gsm_live_peer_script_trim(cursor) || !parse_tpdu(action, arg);
        } else if (!strcmp(command, "audio")) {
            action->kind = GSM_LIVE_PEER_SCRIPT_AUDIO;
            bad = !arg || *gsm_live_peer_script_trim(cursor);
            if (!bad && !strcmp(arg, "fish"))
                action->audio_mode = GSM_LIVE_PEER_AUDIO_FISH;
            else if (!bad && !strcmp(arg, "echo"))
                action->audio_mode = GSM_LIVE_PEER_AUDIO_ECHO;
            else if (!bad)
                bad = 1;
        } else if (!strcmp(command, "status")) {
            action->kind = GSM_LIVE_PEER_SCRIPT_STATUS;
            bad = arg != NULL || *gsm_live_peer_script_trim(cursor);
        } else {
            bad = 1;
        }
        if (bad) {
line_bad:
            fprintf(stderr, "[gsm-live-script] malformed line %u\n", line_no);
            fclose(file);
            return 0;
        }
        previous_cycle = cycle;
        have_previous = 1;
        ++script->count;
    }
    if (ferror(file)) {
        fprintf(stderr, "[gsm-live-script] read failed for %s: %s\n",
                path, strerror(errno));
        fclose(file);
        return 0;
    }
    fclose(file);
    return 1;
}

int gsm_live_peer_script_busy(const GsmLivePeerScript *script)
{
    return script && script->next < script->count;
}

/* A READY coordinator state only means that no live-peer transaction owns
 * the adapters.  MT injection also needs the handset's actual serving
 * transaction to have reached the physical BTS boundary.  Keep this gate
 * model-neutral: it observes RF lock/BSIC plus the BTS LU-accept ledger and
 * never reads MMI/screen state or consumes either native event stream. */
void gsm_live_peer_script_report(
    GsmLivePeerScript *script, const GsmLivePeer *peer, uint64_t cycle)
{
    GsmLivePeerStatus status;
    if (!script || !peer || !script->count) return;
    /* Avoid materializing the full snapshot on unchanged instructions. */
    const GsmMoCallP1Adapter *mo_call = &peer->mo_call;
    const GsmCallP1Adapter *mt_call = &peer->mt_call;
    const uint8_t pending_kind = mo_call->pending.pending ? mo_call->pending.kind : 0u;
    if (script->last_status_valid && script->last_state == peer->state &&
        script->last_reason == peer->reason &&
        script->last_audio_mode == peer->audio_mode &&
        script->last_mo_call_state == mo_call->call.state &&
        script->last_mo_call_pending_kind == pending_kind &&
        script->last_mt_call_stage == mt_call->call.stage &&
        script->last_mt_call_state == mt_call->mt_call.state &&
        script->last_mt_sms_state == peer->mt_sms.state)
        return;
    gsm_live_peer_status(peer, &status);
    printf("[gsm-live-script] peer cycle=%llu state=%s reason=%s audio=%s "
           "protocol=%u physical=%u loopback=%u mo_call_active=%u mt_sms_state=%u "
           "mo_call_state=%s mo_pending=%u mo_pending_fn=%u mt_call_stage=%s mt_call_state=%u\n",
           (unsigned long long)cycle,
           status.state_name ? status.state_name : "unknown",
           status.reason_name ? status.reason_name : "unknown",
           status.audio_mode_name ? status.audio_mode_name : "unknown",
           status.protocol_complete, status.physical_complete,
           status.loopback_pending, status.mo_call_active,
           (unsigned)peer->mt_sms.state,
           gsm_mo_call_state_name(mo_call->call.state),
           (unsigned)pending_kind, pending_kind ? mo_call->pending.block_fn : 0u,
           gsm_call_stage_name(mt_call->call.stage), (unsigned)mt_call->mt_call.state);
    script->last_status_valid = 1u;
    script->last_state = status.state;
    script->last_reason = status.reason;
    script->last_audio_mode = status.audio_mode;
    script->last_mo_call_state = mo_call->call.state;
    script->last_mo_call_pending_kind = pending_kind;
    script->last_mt_call_stage = mt_call->call.stage;
    script->last_mt_call_state = mt_call->mt_call.state;
    script->last_mt_sms_state = peer->mt_sms.state;
}

void gsm_live_peer_script_service(
    GsmLivePeerScript *script, GsmLivePeer *peer, uint64_t cycle)
{
    while (script && peer && script->next < script->count &&
           cycle >= script->actions[script->next].cycle) {
        GsmLivePeerScriptAction *action = &script->actions[script->next];
        GsmLivePeerStatus status;
        int accepted;
        if ((action->kind == GSM_LIVE_PEER_SCRIPT_MT_CALL ||
             action->kind == GSM_LIVE_PEER_SCRIPT_MT_SMS) &&
            gsm_live_peer_state(peer) != GSM_LIVE_PEER_READY)
            break;
        if (action->kind == GSM_LIVE_PEER_SCRIPT_MT_SMS_TPDU &&
            !gsm_live_peer_mt_sms_radio_ready(peer))
            break;
        if (action->kind == GSM_LIVE_PEER_SCRIPT_AUDIO &&
            gsm_live_peer_state(peer) != GSM_LIVE_PEER_READY &&
            gsm_live_peer_state(peer) != GSM_LIVE_PEER_MO_CALL &&
            gsm_live_peer_state(peer) != GSM_LIVE_PEER_MT_CALL)
            break;
        if (action->kind == GSM_LIVE_PEER_SCRIPT_MT_CALL) {
            GsmLivePeerMtCallRequest request = { action->number };
            accepted = gsm_live_peer_request_mt_call(peer, &request);
        } else if (action->kind == GSM_LIVE_PEER_SCRIPT_MT_SMS) {
            GsmLivePeerMtSmsRequest request = {
                .sender = action->number, .smsc = NULL,
                .septets = action->payload, .septet_count = action->payload_len,
                .cp_ti = 0u, .cp_data_normative_iei = 0u, .rp_mr = 0u,
                .scts = { 0u }
            };
            accepted = gsm_live_peer_request_mt_sms(peer, &request);
        } else if (action->kind == GSM_LIVE_PEER_SCRIPT_MT_SMS_TPDU) {
            GsmMtSmsConfig config = { .smsc = { .digits = peer->smsc } };
            accepted = gsm_live_peer_request_mt_sms_tpdu(
                peer, &config, action->payload, action->payload_len);
        } else if (action->kind == GSM_LIVE_PEER_SCRIPT_AUDIO) {
            accepted = gsm_live_peer_set_audio_mode(peer, action->audio_mode);
        } else if (action->kind == GSM_LIVE_PEER_SCRIPT_MT_CLEAR) {
            accepted = !gsm_live_peer_service_present(peer) &&
                gsm_live_peer_state(peer) == GSM_LIVE_PEER_MT_CALL &&
                gsm_call_p1_start_network_clear(&peer->mt_call);
        } else {
            accepted = 1;
        }
        memset(&status, 0, sizeof status);
        gsm_live_peer_status(peer, &status);
        if (accepted || !script->rejection_reported) {
            printf("[gsm-live-script] action=%u target=%llu cycle=%llu "
                   "accepted=%d state=%s reason=%s protocol=%u physical=%u "
                   "loopback=%u mo_call_active=%u%s\n", (unsigned)action->kind,
                   (unsigned long long)action->cycle, (unsigned long long)cycle,
                   accepted,
                   status.state_name ? status.state_name : "unknown",
                   status.reason_name ? status.reason_name : "unknown",
                   status.protocol_complete, status.physical_complete,
                   status.loopback_pending, status.mo_call_active,
                   accepted ? "" : " retained");
        }
        if (!accepted) {
            /* Preserve ordered host input at the protocol boundary.  A
             * rejection may be transient (for example, a peer owner still
             * retiring), so consuming it would silently lose the request. */
            if (!script->rejection_reported)
                fprintf(stderr,
                        "[gsm-live-script] action=%u rejected; retained for retry\n",
                        (unsigned)action->kind);
            script->rejection_reported = 1u;
            break;
        }
        script->rejection_reported = 0u;
        ++script->next;
        gsm_live_peer_script_report(script, peer, cycle);
    }
}
